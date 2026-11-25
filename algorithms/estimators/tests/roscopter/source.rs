//! A source of readings: the truth of a known motion, and what each sensor reads of it, exactly
//! or with errors made as this workspace's sensors make theirs, from seeded generators of its own.
use glam::{DMat3, DQuat, DVec3};
use nalgebra::SVector;
use std::f64::consts::{PI, TAU};
use triq_algorithm_estimators::measurements::PressureAnchor;
use triq_algorithm_estimators::{Answer, Roscopter, RoscopterSettings};
use triq_message_types::{Barometer, EstimatorStatus, Gnss, Imu, Magnetometer, Motion, fixes};
use triq_models::earth::{self, GRAVITY, Origin, Place};

/// The date the sensors' magnetic field is taken on: the estimator's default, and the
/// magnetometer node's.
pub const DATE: f64 = 2025.0;

/// How a body is and moves at one moment.
#[derive(Debug, Clone, Copy)]
pub struct Truth {
    pub time: f64,
    /// From the world's origin, north, east and down.
    pub position: DVec3,
    /// Along the world's axes.
    pub velocity: DVec3,
    /// Turns the body's axes into the world's.
    pub attitude: DQuat,
    /// Along the world's axes.
    pub acceleration: DVec3,
    /// About the body's own axes.
    pub rates: DVec3,
}

/// The turn of a body rolled, pitched and yawed by these: yaw about down, then pitch about the
/// new right, then roll about the new front.
pub fn attitude(roll: f64, pitch: f64, yaw: f64) -> DQuat {
    DQuat::from_rotation_z(yaw) * DQuat::from_rotation_y(pitch) * DQuat::from_rotation_x(roll)
}

impl Truth {
    pub fn still(position: DVec3, attitude: DQuat) -> Self {
        Self { time: 0.0, position, velocity: DVec3::ZERO, attitude, acceleration: DVec3::ZERO, rates: DVec3::ZERO }
    }

    /// Roll, pitch and yaw, from where the body's axes point: its front is turned by yaw and
    /// pitch to (cos ψ cos θ, sin ψ cos θ, −sin θ), and its right and down have sin φ cos θ and
    /// cos φ cos θ of the world's down.
    pub fn angles(&self) -> DVec3 {
        let DMat3 { x_axis: front, y_axis: right, z_axis: down } = DMat3::from_quat(self.attitude);
        DVec3::new(right.z.atan2(down.z), (-front.z).atan2(front.x.hypot(front.y)), front.y.atan2(front.x))
    }

    /// The twelve states the filter keeps, for a gyroscope whose bias is `bias`.
    pub fn state(&self, bias: DVec3) -> SVector<f64, 12> {
        let velocity = self.attitude.inverse() * self.velocity;
        let parts = [self.position, velocity, self.angles(), bias];
        SVector::from_iterator(parts.into_iter().flat_map(|part| part.to_array()))
    }
}

/// The body's acceleration along the world's axes, and its rates about its own, at a time.
pub type Schedule = Box<dyn Fn(f64) -> (DVec3, DVec3)>;

/// A motion: a start, and how it accelerates and turns from there.
///
/// It integrates besides the specific force and the rates the body has felt, so that an IMU
/// reading can be their mean over its interval, as an `Imu` reading is.
pub struct Flight {
    pub truth: Truth,
    schedule: Schedule,
    felt: DVec3,
    turned: DVec3,
    since: f64,
}

/// What a flight integrates: the body's motion, and what it has felt and turned through.
#[derive(Clone, Copy)]
struct Moving {
    position: DVec3,
    velocity: DVec3,
    attitude: DQuat,
    felt: DVec3,
    turned: DVec3,
}

impl Moving {
    fn plus(self, rate: Moving, h: f64) -> Moving {
        Moving {
            position: self.position + rate.position * h,
            velocity: self.velocity + rate.velocity * h,
            attitude: self.attitude + rate.attitude * h,
            felt: self.felt + rate.felt * h,
            turned: self.turned + rate.turned * h,
        }
    }
}

impl Flight {
    pub fn new(start: Truth, schedule: impl Fn(f64) -> (DVec3, DVec3) + 'static) -> Self {
        let since = start.time;
        Self { truth: start, schedule: Box::new(schedule), felt: DVec3::ZERO, turned: DVec3::ZERO, since }
    }

    pub fn still(start: Truth) -> Self {
        Self::new(start, |_| (DVec3::ZERO, DVec3::ZERO))
    }

    /// Go on to `time`, by RK4 in steps of no more than a millisecond.
    pub fn to(&mut self, time: f64) {
        let steps = ((time - self.truth.time) / 1e-3).ceil().max(1.0) as usize;
        let h = (time - self.truth.time) / steps as f64;
        let rate = |t: f64, state: Moving| {
            let (acceleration, rates) = (self.schedule)(t);
            let specific_force = state.attitude.normalize().inverse() * (acceleration - DVec3::new(0.0, 0.0, GRAVITY));
            Moving {
                position: state.velocity,
                velocity: acceleration,
                attitude: state.attitude * DQuat::from_xyzw(rates.x, rates.y, rates.z, 0.0) * 0.5,
                felt: specific_force,
                turned: rates,
            }
        };
        let Truth { position, velocity, attitude, .. } = self.truth;
        let mut state = Moving { position, velocity, attitude, felt: self.felt, turned: self.turned };
        let mut t = self.truth.time;
        for _ in 0..steps {
            let k1 = rate(t, state);
            let k2 = rate(t + h / 2.0, state.plus(k1, h / 2.0));
            let k3 = rate(t + h / 2.0, state.plus(k2, h / 2.0));
            let k4 = rate(t + h, state.plus(k3, h));
            state = state.plus(k1, h / 6.0).plus(k2, h / 3.0).plus(k3, h / 3.0).plus(k4, h / 6.0);
            state.attitude = state.attitude.normalize();
            t += h;
        }
        let (acceleration, rates) = (self.schedule)(time);
        (self.felt, self.turned) = (state.felt, state.turned);
        let (position, velocity, attitude) = (state.position, state.velocity, state.attitude);
        self.truth = Truth { time, position, velocity, attitude, acceleration, rates };
    }

    /// The means of the specific force and of the rates the body has felt since the last time
    /// this was asked, or what it feels now if no time has passed.
    pub fn means(&mut self) -> (DVec3, DVec3) {
        let span = self.truth.time - self.since;
        let means = if span > 0.0 {
            (self.felt / span, self.turned / span)
        } else {
            let truth = self.truth;
            (truth.attitude.inverse() * (truth.acceleration - DVec3::new(0.0, 0.0, GRAVITY)), truth.rates)
        };
        (self.felt, self.turned, self.since) = (DVec3::ZERO, DVec3::ZERO, self.truth.time);
        means
    }
}

/// From rest, from 2 s it eases over 2 s into accelerating every way and turning about every
/// axis: up to 1 m/s² and 0.3 rad/s, in waves of a few seconds. It goes up and down by no more
/// than 4 m, so that the barometer's model holds.
pub fn manoeuvring(start: Truth) -> Flight {
    Flight::new(start, |t| {
        let x = ((t - 2.0) / 2.0).clamp(0.0, 1.0);
        let ease = x * x * (3.0 - 2.0 * x);
        let s = t - 2.0;
        let acceleration = DVec3::new((0.5 * s).sin(), 0.8 * (0.3 * s + 1.0).sin(), -0.3 * (0.4 * s).cos());
        let rates = DVec3::new(0.3 * (0.9 * s).sin(), 0.25 * (0.7 * s + 0.5).sin(), 0.2 * (0.35 * s).sin());
        (acceleration * ease, rates * ease)
    })
}

/// From rest, from 2 s it eases over 2 s into accelerating every way, up to 1 m/s², and swaying
/// about every axis: its roll, pitch and yaw go back and forth by 0.3, 0.25 and 0.6 rad, in waves
/// of a few seconds, at up to 0.3 rad/s. Its angles are set and its rates follow from them, so
/// that it never tumbles however long it flies, where [`manoeuvring`]'s rates are set, and in
/// minutes turn it to where its angles fail. It drifts north and east at a metre or two a
/// second, and stays within 4 m of the height it starts at, so that the barometer's model holds.
pub fn swaying(start: Truth) -> Flight {
    let [roll, pitch, yaw] = start.angles().to_array();
    Flight::new(start, move |t| {
        let x = ((t - 2.0) / 2.0).clamp(0.0, 1.0);
        let (ease, easing) = (x * x * (3.0 - 2.0 * x), 3.0 * x * (1.0 - x));
        let s = t - 2.0;
        // Down at 0.75·sin(0.4 s) m/s once eased in: up and down by 1.9 m about where it was.
        let down = 0.75 * (easing * (0.4 * s).sin() + 0.4 * ease * (0.4 * s).cos());
        let acceleration = DVec3::new((0.5 * s).sin() * ease, 0.8 * (0.3 * s + 1.0).sin() * ease, down);
        let sway = DVec3::new(0.3 * (0.9 * s).sin(), 0.25 * (0.7 * s).sin(), 0.6 * (0.35 * s).sin());
        let sway_rate = DVec3::new(0.27 * (0.9 * s).cos(), 0.175 * (0.7 * s).cos(), 0.21 * (0.35 * s).cos());
        let angles = DVec3::new(roll, pitch, yaw) + sway * ease;
        let change = sway * easing + sway_rate * ease;
        // The body's rates for angles that change at `change`: each turn about its own axis as
        // it lies when it is made.
        let (sin_roll, cos_roll) = angles.x.sin_cos();
        let (sin_pitch, cos_pitch) = angles.y.sin_cos();
        let rates = DVec3::new(
            change.x - change.z * sin_pitch,
            change.y * cos_roll + change.z * cos_pitch * sin_roll,
            change.z * cos_pitch * cos_roll - change.y * sin_roll,
        );
        (acceleration, rates)
    })
}

/// Flying level along its front, `speed` m/s, as it starts.
pub fn cruising(start: Truth, speed: f64) -> Flight {
    let yaw = start.angles().z;
    Flight::still(Truth { velocity: DVec3::new(yaw.cos(), yaw.sin(), 0.0) * speed, ..start })
}

/// Turning right at `rate` rad/s at `speed` m/s from where it starts, banked as a coordinated turn
/// is, atan(speed·rate/g), so that the accelerometer reads level.
pub fn circling(start: Truth, speed: f64, rate: f64) -> Flight {
    let bank = (speed * rate / GRAVITY).atan();
    let yaw = start.angles().z;
    let velocity = DVec3::new(yaw.cos(), yaw.sin(), 0.0) * speed;
    let since = start.time;
    let start = Truth { velocity, attitude: attitude(bank, 0.0, yaw), ..start };
    Flight::new(start, move |t| {
        let heading = yaw + rate * (t - since);
        let toward = DVec3::new(-heading.sin(), heading.cos(), 0.0) * speed * rate;
        (toward, DVec3::new(0.0, bank.sin() * rate, bank.cos() * rate))
    })
}

/// Rising at 1 m/s from where it starts, and accelerating upward at `acceleration` m/s².
pub fn climbing(start: Truth, acceleration: f64) -> Flight {
    let start = Truth { velocity: DVec3::new(0.0, 0.0, -1.0), ..start };
    Flight::new(start, move |_| (DVec3::new(0.0, 0.0, -acceleration), DVec3::ZERO))
}

/// Flying level along its front at `speed` m/s, and from 2 s easing over 2 s into turning right at
/// `rate` rad/s, banked as a coordinated turn is, atan(speed·rate/g), so that the accelerometer
/// reads level: its specific force is along the body's down. Its angles are set and its rates
/// follow from them.
pub fn turning(start: Truth, speed: f64, rate: f64) -> Flight {
    let yaw = start.angles().z;
    let start = Truth { velocity: DVec3::new(yaw.cos(), yaw.sin(), 0.0) * speed, ..start };
    Flight::new(start, move |t| {
        let x = ((t - 2.0) / 2.0).clamp(0.0, 1.0);
        let (ease, easing) = (x * x * (3.0 - 2.0 * x), 3.0 * x * (1.0 - x));
        // The yaw has turned by the rate times the time eased: 2·(x³ − x⁴/2) seconds over the
        // two of easing, and a second for each after.
        let eased = 2.0 * (x.powi(3) - x.powi(4) / 2.0) + (t - 4.0).max(0.0);
        let (turn, turning) = (rate * ease, rate * easing);
        let heading = yaw + rate * eased;
        let lean = speed / GRAVITY;
        let bank = (lean * turn).atan();
        let banking = lean * turning / (1.0 + (lean * turn).powi(2));
        let toward = DVec3::new(-heading.sin(), heading.cos(), 0.0) * speed * turn;
        (toward, DVec3::new(banking, turn * bank.sin(), turn * bank.cos()))
    })
}

/// From rest, from 2 s it eases over 2 s into accelerating every way, up to 2 m/s², and turning
/// about every axis at up to 1.4 rad/s, the rates changing at up to 1.8 rad/s²: in waves of a
/// few seconds, for no more than a minute, before its set rates tumble it.
pub fn tossing(start: Truth) -> Flight {
    Flight::new(start, |t| {
        let x = ((t - 2.0) / 2.0).clamp(0.0, 1.0);
        let ease = x * x * (3.0 - 2.0 * x);
        let s = t - 2.0;
        let acceleration = DVec3::new(2.0 * (1.1 * s).sin(), 1.5 * (0.9 * s + 1.0).sin(), -(1.3 * s).sin());
        let rates = DVec3::new(0.9 * (2.0 * s).sin(), 0.9 * (1.7 * s + 1.0).sin(), 0.6 * (1.3 * s).sin());
        (acceleration * ease, rates * ease)
    })
}

/// Normal numbers from a seed: SplitMix64 for uniform ones, and the Box–Muller transform.
pub struct Normal {
    state: u64,
}

impl Normal {
    pub fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    /// From (0, 1].
    fn uniform(&mut self) -> f64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        ((z >> 11) + 1) as f64 / (1u64 << 53) as f64
    }

    /// Of mean 0 and deviation 1.
    pub fn next(&mut self) -> f64 {
        (-2.0 * self.uniform().ln()).sqrt() * (TAU * self.uniform()).cos()
    }

    pub fn three(&mut self) -> DVec3 {
        DVec3::new(self.next(), self.next(), self.next())
    }

    /// Three numbers each drawn evenly from −`range` to `range`.
    pub fn within(&mut self, range: f64) -> DVec3 {
        DVec3::new(self.uniform(), self.uniform(), self.uniform()).map(|unit| range * (2.0 * unit - 1.0))
    }
}

/// How each of a body's sensors errs, in the four ways the sensors crate makes errors: white
/// noise, a new error each reading of a deviation; a bias drawn once, evenly from minus its range
/// to its range; a bias that walks, of a density per √s; and an error that wanders and is pulled
/// back, a first-order Gauss–Markov process of a steady deviation and a time constant. Each is
/// stepped exactly over the time since its sensor's last reading, as the sensors crate steps it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Errors {
    /// m/s², each reading.
    pub accelerometer_noise: f64,
    pub accelerometer_bias_range: f64,
    pub accelerometer_bias_walk: f64,
    /// rad/s, each reading.
    pub gyroscope_noise: f64,
    pub gyroscope_bias_range: f64,
    pub gyroscope_bias_walk: f64,
    /// Metres north and east, each reading.
    pub gnss_position_noise: f64,
    /// Metres of altitude, each reading: for an estimator that reads the altitude all the way.
    pub gnss_altitude_noise: f64,
    /// The steady deviation of the receiver's wandering error on north and east each, and on
    /// down, in metres, and its time constant.
    pub gnss_horizontal_sigma: f64,
    pub gnss_vertical_sigma: f64,
    pub gnss_error_time_constant: f64,
    /// m/s north, east and down, each reading.
    pub gnss_velocity_noise: DVec3,
    /// Pascals, each reading.
    pub barometer_noise: f64,
    pub barometer_bias_range: f64,
    pub barometer_bias_walk: f64,
    /// Tesla on each axis, each reading.
    pub magnetometer_noise: f64,
    /// The steady deviation of the magnetometer's wandering error on each axis, and its time
    /// constant.
    pub magnetometer_sigma: f64,
    pub magnetometer_time_constant: f64,
}

impl Errors {
    /// None at all: every reading is the truth.
    pub const NONE: Self = Self {
        accelerometer_noise: 0.0,
        accelerometer_bias_range: 0.0,
        accelerometer_bias_walk: 0.0,
        gyroscope_noise: 0.0,
        gyroscope_bias_range: 0.0,
        gyroscope_bias_walk: 0.0,
        gnss_position_noise: 0.0,
        gnss_altitude_noise: 0.0,
        gnss_horizontal_sigma: 0.0,
        gnss_vertical_sigma: 0.0,
        gnss_error_time_constant: 1.0,
        gnss_velocity_noise: DVec3::ZERO,
        barometer_noise: 0.0,
        barometer_bias_range: 0.0,
        barometer_bias_walk: 0.0,
        magnetometer_noise: 0.0,
        magnetometer_sigma: 0.0,
        magnetometer_time_constant: 1.0,
    };

    /// The sensors crate's at its defaults (`algorithms/sensors/src/{imu,gnss,barometer,
    /// magnetometer}.rs`), with the IMU read at `hz`: its white noises are densities, whose
    /// deviation each reading is the density times √hz, at 400 Hz for the IMU, 10 for the
    /// receiver and 100 for the barometer. Its receiver has no white noise on where it is.
    pub fn sensors_crates(hz: f64) -> Self {
        Self {
            accelerometer_noise: 0.01 * hz.sqrt(),
            accelerometer_bias_range: 0.05,
            accelerometer_bias_walk: 2e-4,
            gyroscope_noise: 0.00113 * hz.sqrt(),
            gyroscope_bias_range: 0.005,
            gyroscope_bias_walk: 2e-5,
            gnss_position_noise: 0.0,
            gnss_altitude_noise: 0.0,
            gnss_horizontal_sigma: 1.5575,
            gnss_vertical_sigma: 2.9666,
            gnss_error_time_constant: 1100.0,
            gnss_velocity_noise: DVec3::splat(0.003_162_3 * 10f64.sqrt()),
            barometer_noise: 0.4 * 100f64.sqrt(),
            barometer_bias_range: 500.0,
            barometer_bias_walk: 1.0,
            magnetometer_noise: 0.0,
            magnetometer_sigma: 1.2141e-7,
            magnetometer_time_constant: 1.0 / 7.0,
        }
    }

    /// What the estimator's settings say its sensors do, with the IMU read at `hz`: the noises
    /// and the slow errors they name, the magnetometer's as the white noise they take it for, and
    /// biases of the gyroscope and the accelerometer of the deviations they give, drawn evenly.
    /// They name no walk of the accelerometer's bias, nor a bias of the barometer, which its
    /// anchor would take out.
    pub fn as_settings_say(settings: &RoscopterSettings, hz: f64) -> Self {
        Self {
            accelerometer_noise: settings.accelerometer_noise * hz.sqrt(),
            accelerometer_bias_range: settings.accelerometer_bias_deviation * 3f64.sqrt(),
            gyroscope_noise: settings.gyroscope_noise * hz.sqrt(),
            // Evenly from −r to r has the deviation r/√3.
            gyroscope_bias_range: settings.bias_deviation * 3f64.sqrt(),
            gyroscope_bias_walk: settings.gyroscope_bias_walk,
            gnss_position_noise: settings.gnss_position_noise,
            gnss_horizontal_sigma: settings.gnss_horizontal_sigma,
            gnss_vertical_sigma: settings.gnss_vertical_sigma,
            gnss_error_time_constant: settings.gnss_error_time_constant,
            gnss_velocity_noise: DVec3::from_array(settings.gnss_velocity_noise),
            barometer_noise: settings.barometer_noise,
            barometer_bias_walk: settings.barometer_bias_walk,
            magnetometer_noise: settings.magnetometer_noise,
            ..Self::NONE
        }
    }
}

/// An error that wanders and is pulled back to nothing, on three axes: over Δt,
/// x ← e^(−Δt/τ)·x + σ·√(1 − e^(−2Δt/τ))·n, which keeps its variance at σ². It starts steady:
/// at its first reading it is drawn from the normal of variance σ².
struct Wandering {
    sigma: DVec3,
    time_constant: f64,
    value: DVec3,
    at: Option<f64>,
}

impl Wandering {
    fn new(sigma: DVec3, time_constant: f64) -> Self {
        Self { sigma, time_constant, value: DVec3::ZERO, at: None }
    }

    /// Its value at `time`, stepped from where it last was. A time before that, which a test may
    /// give, does not move it.
    fn at(&mut self, time: f64, normal: &mut Normal) -> DVec3 {
        let kept = self.at.map_or(0.0, |at| (-(time - at).max(0.0) / self.time_constant).exp());
        self.value = self.value * kept + self.sigma * (1.0 - kept * kept).sqrt() * normal.three();
        self.at = Some(time);
        self.value
    }
}

/// A bias that walks, on three axes, from nothing: over Δt it moves by q·√Δt·n.
struct Walking {
    density: f64,
    value: DVec3,
    at: Option<f64>,
}

impl Walking {
    fn new(density: f64) -> Self {
        Self { density, value: DVec3::ZERO, at: None }
    }

    /// Its value at `time`. A time before the last, which a test may give, does not move it.
    fn at(&mut self, time: f64, normal: &mut Normal) -> DVec3 {
        let since = self.at.map_or(0.0, |at| (time - at).max(0.0));
        self.value += self.density * since.sqrt() * normal.three();
        self.at = Some(time);
        self.value
    }
}

/// The sensors of one body: what each reads of the truth, each with its errors drawn from a
/// stream of its own.
pub struct Sensors {
    pub origin: Origin,
    /// The earth's field at the origin on [`DATE`], north, east and down, in tesla.
    pub field: DVec3,
    pub errors: Errors,
    /// What the gyroscope reads when the body does not turn, but for its walk. Drawn as `errors`
    /// say, and a test may set it.
    pub gyroscope_bias: DVec3,
    pub accelerometer_bias: DVec3,
    pub barometer_bias: f64,
    /// Where the receiver puts the body besides where it is and its own errors, north, east and
    /// down: a test may move it.
    pub gnss_offset: DVec3,
    /// The weather: the air's pressure is the standard air's times this at every height, as it
    /// is for a column of air whose pressure at sea level is that much higher.
    pub weather: f64,
    gnss_error: Wandering,
    magnetometer_error: Wandering,
    barometer_walk: Walking,
    accelerometer_walk: Walking,
    gyroscope_walk: Walking,
    /// The streams of the IMU, the receiver, the barometer and the magnetometer.
    streams: [Normal; 4],
    /// The stream of the altitude's own noise: its own, so that a receiver with none reads as it
    /// did before there was any.
    altitude: Normal,
}

impl Sensors {
    pub fn exact(origin: Origin) -> Self {
        Self::noisy(origin, Errors::NONE, 0)
    }

    pub fn noisy(origin: Origin, errors: Errors, seed: u64) -> Self {
        let field = earth::magnetic_field(Place::from(origin), DATE).unwrap();
        let mut streams = [0, 1, 2, 3].map(|sensor| Normal::new(4 * seed + sensor));
        let (horizontal, vertical) = (errors.gnss_horizontal_sigma, errors.gnss_vertical_sigma);
        Self {
            origin,
            field,
            errors,
            gyroscope_bias: streams[0].within(errors.gyroscope_bias_range),
            accelerometer_bias: streams[0].within(errors.accelerometer_bias_range),
            barometer_bias: streams[2].within(errors.barometer_bias_range).x,
            gnss_offset: DVec3::ZERO,
            weather: 1.0,
            gnss_error: Wandering::new(DVec3::new(horizontal, horizontal, vertical), errors.gnss_error_time_constant),
            magnetometer_error: Wandering::new(
                DVec3::splat(errors.magnetometer_sigma),
                errors.magnetometer_time_constant,
            ),
            barometer_walk: Walking::new(errors.barometer_bias_walk),
            accelerometer_walk: Walking::new(errors.accelerometer_bias_walk),
            gyroscope_walk: Walking::new(errors.gyroscope_bias_walk),
            streams,
            altitude: Normal::new(u64::MAX - seed),
        }
    }

    /// What the gyroscope reads now when the body does not turn: its bias and its walk so far.
    pub fn gyroscope_bias_now(&self) -> DVec3 {
        self.gyroscope_bias + self.gyroscope_walk.value
    }

    /// The accelerometer reads the acceleration less gravity's, turned into the body: what it
    /// feels now. For a body whose specific force and rates do not change.
    pub fn imu(&mut self, truth: &Truth) -> Imu {
        let specific_force = truth.attitude.inverse() * (truth.acceleration - DVec3::new(0.0, 0.0, GRAVITY));
        self.imu_of(truth.time, specific_force, truth.rates)
    }

    /// An IMU reading of `time`, of a specific force and rates the body felt, with the IMU's errors.
    pub fn imu_of(&mut self, time: f64, specific_force: DVec3, rates: DVec3) -> Imu {
        let Errors { accelerometer_noise, gyroscope_noise, .. } = self.errors;
        let imu = &mut self.streams[0];
        let accelerometer = self.accelerometer_bias + self.accelerometer_walk.at(time, imu);
        let gyroscope = self.gyroscope_bias + self.gyroscope_walk.at(time, imu);
        let acceleration = specific_force + accelerometer + accelerometer_noise * imu.three();
        let angular_rate = rates + gyroscope + gyroscope_noise * imu.three();
        Imu { time, acceleration: acceleration.to_array(), angular_rate: angular_rate.to_array() }
    }

    pub fn gnss(&mut self, truth: &Truth) -> Gnss {
        let gnss = &mut self.streams[1];
        let wandered = self.gnss_error.at(truth.time, gnss);
        let mut white = self.errors.gnss_position_noise * DVec3::new(gnss.next(), gnss.next(), 0.0);
        white.z = self.errors.gnss_altitude_noise * self.altitude.next();
        let place = self.origin.place(truth.position + self.gnss_offset + wandered + white).unwrap();
        let velocity = truth.velocity + self.errors.gnss_velocity_noise * gnss.three();
        Gnss {
            time: truth.time,
            latitude: place.latitude,
            longitude: place.longitude,
            altitude: place.altitude,
            velocity: velocity.to_array(),
            fix: fixes::FULL,
        }
    }

    /// The pressure the barometer reads but for its white noise: the air's, with the weather, and
    /// its bias and walk so far.
    fn pressure_without_noise(&self, truth: &Truth) -> f64 {
        let air = earth::air(self.origin.altitude - truth.position.z).unwrap();
        air.pressure * self.weather + self.barometer_bias + self.barometer_walk.value.x
    }

    pub fn barometer(&mut self, truth: &Truth) -> Barometer {
        let barometer = &mut self.streams[2];
        self.barometer_walk.at(truth.time, barometer);
        let noise = self.errors.barometer_noise * barometer.next();
        let air = earth::air(self.origin.altitude - truth.position.z).unwrap();
        Barometer {
            time: truth.time,
            pressure: self.pressure_without_noise(truth) + noise,
            temperature: air.temperature,
        }
    }

    pub fn magnetometer(&mut self, truth: &Truth) -> Magnetometer {
        let magnetometer = &mut self.streams[3];
        let wandered = self.magnetometer_error.at(truth.time, magnetometer);
        let white = self.errors.magnetometer_noise * magnetometer.three();
        let field = truth.attitude.inverse() * self.field + wandered + white;
        Magnetometer { time: truth.time, field: field.to_array() }
    }

    /// Where the receiver's own account puts the body at the truth's time: where it is, moved as
    /// a test moved it, and the receiver's wandering error, stepped to that time, but not its
    /// white noise. A wandering error stepped through a time between two fixes wanders to the
    /// second as it would have without it.
    pub fn receivers_account(&mut self, truth: &Truth) -> DVec3 {
        truth.position + self.gnss_offset + self.gnss_error.at(truth.time, &mut self.streams[1])
    }

    /// The down at which an estimator's barometer model, anchored at `anchor`, expects the
    /// pressure the barometer reads but for its white noise, as of its last reading: the
    /// barometer's own account of down. The model is the standard air's curve, scaled so that
    /// the anchor's pressure is where it was anchored.
    pub fn barometers_account(&self, truth: &Truth, anchor: &PressureAnchor) -> f64 {
        let anchored = self.origin.altitude - anchor.down;
        let scale = anchor.pressure / earth::air(anchored).unwrap().pressure;
        let height = earth::pressure_altitude(self.pressure_without_noise(truth) / scale).unwrap();
        self.origin.altitude - height
    }
}

/// What `estimator` answers `imu` with: a reading that is a number, of a time the last was not.
pub fn answer(estimator: &mut Roscopter, imu: &Imu) -> Answer {
    estimator.step(imu).unwrap().unwrap()
}

/// When a sensor reads, as the sensors crate's own clock has it (`algorithms/sensors/src/riding.rs`,
/// written again here, since this source does not depend on that crate): on a grid of its period
/// from its first reading, at the first of the world's steps at or after each time of the grid,
/// with a microsecond's slack for the rounding of times. A world that goes back starts the grid
/// again.
#[derive(Debug, Clone, Copy)]
struct Grid {
    hz: f64,
    /// The time of the first reading, and of the last; and how many periods after the first the
    /// last was.
    start: f64,
    last: f64,
    periods: f64,
}

impl Grid {
    /// Whether a sensor of `hz` on `grid` reads at the world's step of `time`.
    fn reads(grid: &mut Option<Grid>, hz: f64, time: f64) -> bool {
        match grid {
            Some(grid) if time >= grid.last => {
                let periods = ((time - grid.start + 1e-6) * grid.hz).floor();
                if periods <= grid.periods {
                    return false;
                }
                (grid.last, grid.periods) = (time, periods);
                true
            }
            _ => {
                *grid = Some(Grid { hz, start: time, last: time, periods: 0.0 });
                true
            }
        }
    }
}

/// An estimator flying with a body's sensors on a world that steps `hz` times a second: the IMU
/// at `imu_hz`, every step unless a test says otherwise, each reading the mean over its interval,
/// and ROSflight's others on the world's steps, the fix at 10 Hz, the barometer at 100 and the
/// magnetometer at 50, each given to the estimator before the IMU reading of its time.
pub struct Run {
    pub estimator: Roscopter,
    pub sensors: Sensors,
    pub flight: Flight,
    pub hz: u64,
    pub imu_hz: f64,
    imu_grid: Option<Grid>,
    /// The next step of the world, from 0 at the flight's start.
    pub tick: u64,
    /// Whether the receiver gives fixes, the barometer pressures, and the magnetometer fields.
    pub fixes: bool,
    pub pressures: bool,
    pub fields: bool,
    /// Whether the IMU's readings reach the estimator. Lost, each is still the mean over its own
    /// interval: the one after them is the mean over its own alone.
    pub imu: bool,
    /// Seconds from a fix's time to when it reaches the estimator, as the sensors crate's
    /// receiver's `latency` has it: it is given at the first of the world's steps that late.
    pub gnss_latency: f64,
    /// Fixes read and not yet given, each with when it is due.
    late_fixes: Vec<(f64, Gnss)>,
}

impl Run {
    pub fn new(settings: RoscopterSettings, sensors: Sensors, flight: Flight, hz: u64) -> Self {
        Self::on_a_world(settings, sensors, flight, hz, hz as f64)
    }

    /// A run on a world of `hz` steps a second whose IMU reads at `imu_hz`, on the steps its
    /// clock says.
    pub fn on_a_world(settings: RoscopterSettings, sensors: Sensors, flight: Flight, hz: u64, imu_hz: f64) -> Self {
        let estimator = Roscopter::new(settings).unwrap();
        Self {
            estimator,
            sensors,
            flight,
            hz,
            imu_hz,
            imu_grid: None,
            tick: 0,
            fixes: true,
            pressures: true,
            fields: true,
            imu: true,
            gnss_latency: 0.0,
            late_fixes: Vec::new(),
        }
    }

    /// The time of the world's step `tick`.
    pub fn time(&self, tick: u64) -> f64 {
        tick as f64 / self.hz as f64
    }

    /// The world's steps up to the next IMU reading, and the others due with them: the
    /// estimator's answer to the IMU reading. Each reading of a run is a number, of a time the
    /// last was not.
    pub fn step(&mut self) -> Answer {
        self.try_step().unwrap().unwrap()
    }

    /// The world's steps up to the next IMU reading, and the others due with them: what the
    /// estimator makes of the IMU reading.
    pub fn try_step(&mut self) -> Result<Option<Answer>, String> {
        loop {
            let (tick, hz) = (self.tick, self.hz);
            self.flight.to(self.time(tick));
            let truth = self.flight.truth;
            if self.fields && tick % (hz / 50) == 0 {
                let reading = self.sensors.magnetometer(&truth);
                self.estimator.magnetometer(&reading);
            }
            if self.pressures && tick % (hz / 100) == 0 {
                let reading = self.sensors.barometer(&truth);
                self.estimator.barometer(&reading);
            }
            if self.fixes && tick % (hz / 10) == 0 {
                let reading = self.sensors.gnss(&truth);
                self.late_fixes.push((truth.time + self.gnss_latency, reading));
            }
            let due = self.late_fixes.partition_point(|(due, _)| *due <= truth.time + 1e-9);
            for (_, reading) in self.late_fixes.drain(..due) {
                self.estimator.gnss(&reading);
            }
            self.tick += 1;
            if Grid::reads(&mut self.imu_grid, self.imu_hz, truth.time) {
                return self.read_imu();
            }
        }
    }

    /// The IMU's reading now, of the means since its last, and what the estimator makes of it.
    fn read_imu(&mut self) -> Result<Option<Answer>, String> {
        let (specific_force, rates) = self.flight.means();
        let reading = self.sensors.imu_of(self.flight.truth.time, specific_force, rates);
        if !self.imu {
            return Ok(None);
        }
        self.estimator.step(&reading)
    }

    /// One IMU reading `seconds` after the last, between the world's steps, as an IMU's clock that
    /// slipped would give: the mean over those seconds, and the estimator's answer. The next
    /// reading is the mean over the time since this one.
    pub fn read_imu_after(&mut self, seconds: f64) -> Answer {
        self.flight.to(self.flight.truth.time + seconds);
        self.read_imu().unwrap().unwrap()
    }

    /// Lose the IMU's next `readings` readings, while the other sensors read on.
    pub fn lose_imu_readings(&mut self, readings: u64) {
        self.imu = false;
        for _ in 0..readings {
            self.try_step().unwrap();
        }
        self.imu = true;
    }

    /// Fly on until it has found itself, which it must within `seconds` of the flight's start.
    pub fn find(&mut self, seconds: f64) {
        while self.step().estimate.is_none() {
            assert!(self.flight.truth.time < seconds, "it has not found itself in {seconds} s");
        }
    }

    /// Fly on for `seconds` of the world's steps: the truth and the answer at each IMU reading.
    pub fn fly(&mut self, seconds: f64) -> Vec<(Truth, Answer)> {
        let end = self.tick + (seconds * self.hz as f64).round() as u64;
        let mut flown = Vec::new();
        while self.tick < end {
            let answer = self.step();
            flown.push((self.flight.truth, answer));
        }
        flown
    }

    /// Fly on for `seconds`: the truth and the estimate at each IMU reading once it has found
    /// itself, with the status that goes with it.
    pub fn estimates(&mut self, seconds: f64) -> Vec<(Truth, Motion, EstimatorStatus)> {
        self.fly(seconds)
            .into_iter()
            .filter_map(|(truth, answer)| answer.estimate.map(|motion| (truth, motion, answer.status)))
            .collect()
    }

    /// The estimator's error against the truth: its state less the truth's, the angles the short way.
    pub fn error(&self) -> SVector<f64, 12> {
        let filter = self.estimator.filter().expect("the estimator has found itself");
        let truth = self.flight.truth.state(self.sensors.gyroscope_bias_now());
        // Of the vehicle's twelve: the two slow errors after them are the sensors', not its.
        wrapped(filter.state().fixed_rows::<12>(0) - truth)
    }

    /// The normalised estimation error squared, eᵀP⁻¹e, of its error against the truth with the
    /// covariance it reports: for an estimator that is as sure as it should be, a draw of χ² with
    /// twelve degrees of freedom, whose mean is 12.
    pub fn nees(&self) -> f64 {
        let error = self.error();
        let covariance = self.estimator.covariance().expect("the estimator has found itself");
        error.dot(&covariance.cholesky().unwrap().solve(&error))
    }

    /// The filter's error against the sensors' own accounts of where the body is: north and east
    /// against the receiver's, down against the barometer's, and the rest against the truth.
    pub fn own_error(&mut self) -> SVector<f64, 12> {
        let mut error = self.error();
        let truth = self.flight.truth;
        let state = self.estimator.filter().unwrap().state();
        let receivers = self.sensors.receivers_account(&truth);
        let anchor = self.estimator.anchor().unwrap();
        (error[0], error[1]) = (state[0] - receivers.x, state[1] - receivers.y);
        error[2] = state[2] - self.sensors.barometers_account(&truth, anchor);
        error
    }

    /// The normalised estimation error squared of the filter's own covariance against its error
    /// from the sensors' own accounts.
    pub fn own_nees(&mut self) -> f64 {
        let error = self.own_error();
        let covariance = self.estimator.filter().unwrap().covariance().fixed_view::<12, 12>(0, 0).into_owned();
        error.dot(&covariance.cholesky().unwrap().solve(&error))
    }
}

/// Roll, pitch and yaw of a difference of states, the short way round.
fn wrapped(mut error: SVector<f64, 12>) -> SVector<f64, 12> {
    for angle in 6..9 {
        error[angle] = (error[angle] + PI).rem_euclid(TAU) - PI;
    }
    error
}
