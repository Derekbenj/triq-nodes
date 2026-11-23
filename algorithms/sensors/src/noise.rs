//! The random numbers a sensor's errors are made of, and the error processes themselves.
//!
//! Each process is defined in continuous time and stepped exactly over whatever time it is
//! given, so its statistics in seconds are the same however often its sensor reads. A process
//! of `N` axes errs on each independently.
//!
//! Every process draws from a stream of its own: the stream that the sensor's seed and the
//! process choose of ChaCha8. So the same seed gives the same errors on every run, and no two
//! processes, in one sensor or in sensors of different kinds, draw the same numbers.
use rand_chacha::ChaCha8Rng;
use rand_chacha::rand_core::{RngCore, SeedableRng};
use std::f64::consts::TAU;

/// The error processes of every sensor here. Each is the number of its stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Process {
    AccelerometerBias = 1,
    AccelerometerWalk,
    AccelerometerNoise,
    GyroscopeBias,
    GyroscopeWalk,
    GyroscopeNoise,
    BarometerBias,
    BarometerWalk,
    BarometerNoise,
    MagnetometerError,
    GnssPositionError,
    GnssVelocityNoise,
}

/// The random numbers of one error process.
#[derive(Debug, Clone)]
pub struct Stream(ChaCha8Rng);

impl Stream {
    pub fn new(seed: u64, process: Process) -> Self {
        let mut numbers = ChaCha8Rng::seed_from_u64(seed);
        numbers.set_stream(process as u64);
        Self(numbers)
    }

    /// A number from the standard normal distribution, mean 0 and variance 1, by Box and
    /// Muller's transform: √(-2 ln u₁)·cos 2πu₂ is normal when u₁ and u₂ are uniform from 0 to 1.
    pub fn normal(&mut self) -> f64 {
        // From above 0 to 1, so that the logarithm is finite.
        let u1 = 1.0 - self.unit();
        let u2 = self.unit();
        (-2.0 * u1.ln()).sqrt() * (TAU * u2).cos()
    }

    /// A number drawn uniformly from -1 to 1.
    fn uniform(&mut self) -> f64 {
        2.0 * self.unit() - 1.0
    }

    /// A number drawn uniformly from 0 to 1, not 1 itself: 53 random bits, all an f64 holds.
    fn unit(&mut self) -> f64 {
        (self.0.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// An error drawn afresh for every sample, unrelated to any other.
///
/// It is given by its density N, in the reading's units per √Hz. A sample is taken to be the
/// mean of the noise over the period it covers, 1/hz, as a sensor whose filter passes only what
/// changes slower than its rate. Then its variance is N²·hz: the mean of white noise of density
/// N over a time T has variance N²/T. So N is the density of a sensor sampled at hz, and the
/// Allan deviation of its readings averaged over a second. A density taken as one-sided over a
/// band of hz/2, as a datasheet may give it, makes a σ √2 less than the same number does here.
#[derive(Debug, Clone)]
pub struct WhiteNoise<const N: usize> {
    /// The standard deviation of one sample.
    sigma: f64,
    stream: Stream,
}

impl<const N: usize> WhiteNoise<N> {
    /// Noise of `density` in a sensor that reads `hz` times a second.
    pub fn new(density: f64, hz: f64, stream: Stream) -> Self {
        Self { sigma: density * hz.sqrt(), stream }
    }

    pub fn sample(&mut self) -> [f64; N] {
        std::array::from_fn(|_| self.sigma * self.stream.normal())
    }
}

/// An error that wanders with nothing to pull it back: a Wiener process. It starts at 0.
///
/// It is given by its density q, in the reading's units per √s. Over a time Δt it moves by a
/// normal number of variance q²·Δt, unrelated to its moves at other times, and so after a time t
/// it is a normal number of variance q²·t.
#[derive(Debug, Clone)]
pub struct RandomWalk<const N: usize> {
    density: f64,
    value: [f64; N],
    stream: Stream,
}

impl<const N: usize> RandomWalk<N> {
    pub fn new(density: f64, stream: Stream) -> Self {
        Self { density, value: [0.0; N], stream }
    }

    /// Where it is `dt` seconds on.
    pub fn step(&mut self, dt: f64) -> [f64; N] {
        let spread = self.density * dt.sqrt();
        for value in &mut self.value {
            *value += spread * self.stream.normal();
        }
        self.value
    }
}

/// An error that wanders and is pulled back to 0: a first-order Gauss–Markov process.
///
/// It is given by its steady standard deviation σ on each axis and its time constant τ, in
/// seconds. As a stochastic differential equation, dx = -x/τ dt + σ√(2/τ) dW. Over a time Δt
/// its pull back leaves e^(-Δt/τ) of where it was, and the noise it gathers meanwhile is normal
/// with variance (2σ²/τ)∫₀^Δt e^(-2s/τ) ds = σ²(1 - e^(-2Δt/τ)). So, exactly for any Δt,
///
/// ```text
/// x ← e^(-Δt/τ)·x + σ·√(1 - e^(-2Δt/τ))·n,    n a standard normal number,
/// ```
///
/// which leaves a variance of σ² as it is, and two values Δt apart e^(-Δt/τ) alike. It starts
/// steady: its first value is drawn from where it settles, a normal number of variance σ².
#[derive(Debug, Clone)]
pub struct GaussMarkov<const N: usize> {
    sigma: [f64; N],
    time_constant: f64,
    value: [f64; N],
    stream: Stream,
}

impl<const N: usize> GaussMarkov<N> {
    pub fn new(sigma: [f64; N], time_constant: f64, mut stream: Stream) -> Self {
        let value = sigma.map(|sigma| sigma * stream.normal());
        Self { sigma, time_constant, value, stream }
    }

    /// Where it is `dt` seconds on.
    pub fn step(&mut self, dt: f64) -> [f64; N] {
        let kept = (-dt / self.time_constant).exp();
        // 1 - e^(-2Δt/τ), without losing its digits when Δt is far less than τ.
        let gathered = (-(-2.0 * dt / self.time_constant).exp_m1()).sqrt();
        for (value, sigma) in self.value.iter_mut().zip(self.sigma) {
            *value = kept * *value + sigma * gathered * self.stream.normal();
        }
        self.value
    }
}

/// A bias that a sensor has from the moment it starts and keeps: on each axis, a number drawn
/// uniformly from `-range` to `range`.
pub fn constant_bias<const N: usize>(range: f64, mut stream: Stream) -> [f64; N] {
    std::array::from_fn(|_| range * stream.uniform())
}
