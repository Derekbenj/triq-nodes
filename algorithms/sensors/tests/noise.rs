//! The random numbers, and the error processes made of them. Each process is defined in
//! continuous time, so that its statistics in seconds are the same however often it is stepped.
//!
//! A statistic is checked against what it must be to within five of its standard errors, which
//! are worked out beside each test from the number of samples. A process that is right passes
//! with all but certainty; one whose σ is off by √2 is tens of standard errors out.
use std::f64::consts::E;
use triq_algorithm_sensors::noise::{GaussMarkov, Process, RandomWalk, Stream, WhiteNoise, constant_bias};

/// `estimate` is within five standard errors of `expected`.
fn near(what: &str, estimate: f64, expected: f64, standard_error: f64) {
    let allowed = 5.0 * standard_error;
    assert!((estimate - expected).abs() <= allowed, "{what} is {estimate}, not {expected} ± {allowed}");
}

/// The mean of the squares: the variance of numbers whose mean is known to be 0.
fn mean_square(values: &[f64]) -> f64 {
    values.iter().map(|value| value * value).sum::<f64>() / values.len() as f64
}

/// How alike each number is to the one `lag` after it, for numbers whose mean is 0: 1 when
/// they are the same, 0 when they are unrelated.
fn correlation(values: &[f64], lag: usize) -> f64 {
    let products: f64 = values.iter().zip(&values[lag..]).map(|(a, b)| a * b).sum();
    products / (values.len() - lag) as f64 / mean_square(values)
}

/// How alike two runs of numbers with mean 0 are, from -1 to 1.
fn correlation_between(a: &[f64], b: &[f64]) -> f64 {
    let products: f64 = a.iter().zip(b).map(|(a, b)| a * b).sum();
    products / a.len() as f64 / (mean_square(a) * mean_square(b)).sqrt()
}

/// One axis of samples of three.
fn axis(samples: &[[f64; 3]], axis: usize) -> Vec<f64> {
    samples.iter().map(|sample| sample[axis]).collect()
}

fn normals(seed: u64, process: Process, count: usize) -> Vec<f64> {
    let mut stream = Stream::new(seed, process);
    (0..count).map(|_| stream.normal()).collect()
}

#[test]
fn a_stream_is_the_same_for_the_same_seed_and_process() {
    let first = normals(7, Process::AccelerometerNoise, 1000);
    assert_eq!(first, normals(7, Process::AccelerometerNoise, 1000));
}

#[test]
fn streams_of_other_seeds_and_of_other_processes_are_unrelated() {
    // Two runs of n unrelated normal numbers have a correlation of 0, with a standard error of 1/√n.
    let count = 10_000;
    let processes = [
        Process::AccelerometerBias,
        Process::AccelerometerWalk,
        Process::AccelerometerNoise,
        Process::GyroscopeBias,
        Process::GyroscopeWalk,
        Process::GyroscopeNoise,
        Process::BarometerBias,
        Process::BarometerWalk,
        Process::BarometerNoise,
        Process::MagnetometerError,
        Process::GnssPositionError,
        Process::GnssVelocityNoise,
    ];
    let streams: Vec<Vec<f64>> = processes.iter().map(|process| normals(7, *process, count)).collect();
    for (i, a) in streams.iter().enumerate() {
        for (j, b) in streams.iter().enumerate().skip(i + 1) {
            let what = format!("the correlation of {:?} and {:?}", processes[i], processes[j]);
            near(&what, correlation_between(a, b), 0.0, 1.0 / (count as f64).sqrt());
        }
    }
    let other_seed = normals(8, Process::AccelerometerNoise, count);
    let what = "the correlation of seeds 7 and 8";
    near(what, correlation_between(&streams[2], &other_seed), 0.0, 1.0 / (count as f64).sqrt());
}

#[test]
fn a_stream_draws_from_the_standard_normal_distribution() {
    let count = 100_000;
    let values = normals(1, Process::GyroscopeNoise, count);
    let n = count as f64;
    // The mean of n standard normal numbers has a standard error of 1/√n, and their mean square
    // one of √(2/n).
    near("the mean", values.iter().sum::<f64>() / n, 0.0, 1.0 / n.sqrt());
    near("the mean square", mean_square(&values), 1.0, (2.0 / n).sqrt());
    // The share beyond k standard deviations is erfc(k/√2): 0.317 311, 0.045 500 and 0.002 700
    // (Abramowitz and Stegun, table 26.1). A share p of n has a standard error of √(p(1 - p)/n).
    for (k, share) in [(1.0, 0.317_311), (2.0, 0.045_500), (3.0, 0.002_700)] {
        let beyond = values.iter().filter(|value| value.abs() > k).count() as f64 / n;
        near(&format!("the share beyond {k}σ"), beyond, share, (share * (1.0 - share) / n).sqrt());
    }
    // And it has no more than a few beyond 5σ, where the share is 5.7e-7.
    assert!(values.iter().filter(|value| value.abs() > 5.0).count() <= 2);
}

#[test]
fn white_noise_has_the_variance_its_density_gives_at_any_rate() {
    // A sample is the mean of the noise over its period 1/hz, and so has a variance of N²·hz:
    // with N = 0.01, 0.04 at 400 Hz and 0.0025 at 25 Hz. Each axis of n samples has a mean
    // square with a standard error of σ²·√(2/n), and a correlation with the next sample of 0, ± 1/√n.
    let (density, count) = (0.01, 20_000);
    let n = count as f64;
    for hz in [400.0, 25.0] {
        let mut noise = WhiteNoise::<3>::new(density, hz, Stream::new(1, Process::AccelerometerNoise));
        let samples: Vec<[f64; 3]> = (0..count).map(|_| noise.sample()).collect();
        let variance = density * density * hz;
        for axis in (0..3).map(|index| self::axis(&samples, index)) {
            near(&format!("the variance at {hz} Hz"), mean_square(&axis), variance, variance * (2.0 / n).sqrt());
            near(&format!("the correlation at {hz} Hz"), correlation(&axis, 1), 0.0, 1.0 / n.sqrt());
        }
    }
}

#[test]
fn a_random_walk_starts_at_0_and_wanders_as_far_in_a_second_at_any_rate() {
    // Over Δt a walk of density q moves by a normal number of variance q²·Δt, and its moves over
    // separate seconds are unrelated: over 2000 seconds, the mean square of its moves is q² with
    // a standard error of q²·√(2/2000) on each axis.
    let (density, seconds) = (0.5, 2000);
    for hz in [400.0, 10.0] {
        let mut walk = RandomWalk::<3>::new(density, Stream::new(2, Process::AccelerometerWalk));
        let mut at_each_second = vec![walk.step(0.0)];
        assert_eq!(at_each_second[0], [0.0; 3]);
        for _ in 0..seconds {
            let mut value = [0.0; 3];
            for _ in 0..hz as usize {
                value = walk.step(1.0 / hz);
            }
            at_each_second.push(value);
        }
        let moves: Vec<[f64; 3]> =
            at_each_second.windows(2).map(|pair| std::array::from_fn(|axis| pair[1][axis] - pair[0][axis])).collect();
        let variance = density * density;
        for axis in (0..3).map(|index| axis(&moves, index)) {
            let what = format!("the variance of a second's move at {hz} Hz");
            near(&what, mean_square(&axis), variance, variance * (2.0 / seconds as f64).sqrt());
        }
    }
}

/// The standard errors of the mean square, and of the correlation at a lag of `lag` samples, of
/// `count` samples of a first-order Gauss–Markov process whose samples are each `rho` alike to
/// the next: (σ²·√(2(1 + ρ²)/(n(1 - ρ²))), relative to σ², and Bartlett's
/// √((1/n)((1 + ρ²)(1 - ρ^2k)/(1 - ρ²) - 2kρ^2k)) (Box, Jenkins and Reinsel, Time Series
/// Analysis, on the autocorrelations of a first-order autoregressive process).
fn gauss_markov_errors(rho: f64, lag: usize, count: usize) -> (f64, f64) {
    let (n, k, rho2) = (count as f64, lag as f64, rho * rho);
    let variance = (2.0 * (1.0 + rho2) / (n * (1.0 - rho2))).sqrt();
    let rho2k = rho2.powf(k);
    let correlation = (((1.0 + rho2) * (1.0 - rho2k) / (1.0 - rho2) - 2.0 * k * rho2k) / n).sqrt();
    (variance, correlation)
}

#[test]
fn a_gauss_markov_error_has_its_steady_variance_and_its_time_constant_at_any_rate() {
    // Over 1000 s, its variance is σ² on each axis, and its samples τ apart are e^-1 alike: at
    // 400 Hz that is 40 samples apart, and at 30 Hz 3.
    let (sigma, time_constant) = ([1.0, 2.0, 3.0], 0.1);
    for hz in [400.0, 30.0] {
        let mut error = GaussMarkov::new(sigma, time_constant, Stream::new(3, Process::MagnetometerError));
        let count = (1000.0 * hz) as usize;
        let samples: Vec<[f64; 3]> = (0..count).map(|_| error.step(1.0 / hz)).collect();
        let lag = (time_constant * hz).round() as usize;
        let rho = (-1.0 / (hz * time_constant)).exp();
        let (variance_error, correlation_error) = gauss_markov_errors(rho, lag, count);
        for (index, sigma) in sigma.into_iter().enumerate() {
            let values = axis(&samples, index);
            let variance = sigma * sigma;
            let what = format!("the variance of axis {index} at {hz} Hz");
            near(&what, mean_square(&values), variance, variance * variance_error);
            let what = format!("the correlation of axis {index} at {hz} Hz, τ apart");
            near(&what, correlation(&values, lag), 1.0 / E, correlation_error);
        }
    }
}

#[test]
fn a_gauss_markov_error_is_steady_from_its_start() {
    // Its first value is drawn from where it settles, a normal number of variance σ² on each
    // axis: over 4000 seeds the mean square has a standard error of σ²·√(2/4000).
    let (sigma, count) = ([1.0, 2.0, 3.0], 4000);
    let starts: Vec<[f64; 3]> = (0..count)
        .map(|seed| GaussMarkov::new(sigma, 1100.0, Stream::new(seed, Process::GnssPositionError)).step(0.0))
        .collect();
    for (index, sigma) in sigma.into_iter().enumerate() {
        let variance = sigma * sigma;
        let what = format!("the variance of axis {index} at the start");
        near(&what, mean_square(&axis(&starts, index)), variance, variance * (2.0 / count as f64).sqrt());
    }
}

#[test]
fn a_constant_bias_is_drawn_uniformly_from_its_range() {
    // A number drawn uniformly from -r to r has a variance of r²/3, and n of them a mean square
    // with a standard error of r²·√(4/(45n)), from the fourth moment r⁴/5.
    let (range, seeds) = (0.6, 4000);
    let biases: Vec<f64> = (0..seeds)
        .flat_map(|seed| constant_bias::<3>(range, Stream::new(seed, Process::AccelerometerBias)))
        .collect();
    let n = biases.len() as f64;
    assert!(biases.iter().all(|bias| (-range..=range).contains(bias)));
    near("the mean", biases.iter().sum::<f64>() / n, 0.0, range / (3.0 * n).sqrt());
    near("the variance", mean_square(&biases), range * range / 3.0, range * range * (4.0 / (45.0 * n)).sqrt());
    // It reaches both ends: none of 12 000 within a hundredth of the range of an end has a
    // probability of (1 - 1/200)^12000, about e^-60.
    let largest = biases.iter().copied().fold(f64::MIN, f64::max);
    let smallest = biases.iter().copied().fold(f64::MAX, f64::min);
    assert!(largest > 0.99 * range && smallest < -0.99 * range, "from {smallest} to {largest}");
}

#[test]
fn a_process_of_size_0_is_exactly_0() {
    let stream = |process| Stream::new(9, process);
    let mut noise = WhiteNoise::<3>::new(0.0, 400.0, stream(Process::GyroscopeNoise));
    let mut walk = RandomWalk::<1>::new(0.0, stream(Process::BarometerWalk));
    let mut error = GaussMarkov::new([0.0; 3], 0.5, stream(Process::MagnetometerError));
    for _ in 0..100 {
        assert_eq!(noise.sample(), [0.0; 3]);
        assert_eq!(walk.step(0.01), [0.0]);
        assert_eq!(error.step(0.01), [0.0; 3]);
    }
    assert_eq!(constant_bias::<3>(0.0, stream(Process::GyroscopeBias)), [0.0; 3]);
}
