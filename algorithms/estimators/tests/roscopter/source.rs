//! A source of readings: the truth of a known motion, and what each sensor reads of it, exactly
//! or with noise from a seeded generator of its own.
use glam::{DMat3, DQuat, DVec3};
use nalgebra::SVector;
use std::f64::consts::{PI, TAU};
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
/// reading can be their mean over its interval, as a sensor that reads what changes over its
/// interval and filters out the rest gives it, and as a physics engine's specific force, from
/// the change of velocity over its step, is.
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
}

/// How noisy the sensors are: each a deviation of one reading.
pub struct Noise {
    pub accelerometer: f64,
    pub gyroscope: f64,
    pub gnss_position: f64,
    pub gnss_altitude: f64,
    pub gnss_velocity: DVec3,
    pub barometer: f64,
    pub magnetometer: f64,
    pub normal: Normal,
}

impl Noise {
    /// The noise the estimator's settings say its sensors have, with an IMU that reads `hz`
    /// times a second, and a fix's altitude off by `gnss_altitude` metres.
    pub fn as_settings_say(settings: &RoscopterSettings, hz: f64, gnss_altitude: f64, seed: u64) -> Self {
        Self {
            accelerometer: settings.accelerometer_noise * hz.sqrt(),
            gyroscope: settings.gyroscope_noise * hz.sqrt(),
            gnss_position: settings.gnss_position_noise,
            gnss_altitude,
            gnss_velocity: DVec3::from_array(settings.gnss_velocity_noise),
            barometer: settings.barometer_noise,
            magnetometer: settings.magnetometer_noise,
            normal: Normal::new(seed),
        }
    }
}

/// The sensors of one body: what each reads of the truth.
pub struct Sensors {
    pub origin: Origin,
    /// The earth's field at the origin on [`DATE`], north, east and down, in tesla.
    pub field: DVec3,
    pub gyroscope_bias: DVec3,
    pub barometer_bias: f64,
    /// Where the receiver puts the body besides where it is, north, east and down.
    pub gnss_offset: DVec3,
    /// The weather: the air's pressure is the standard air's times this at every height, as it
    /// is for a column of air whose pressure at sea level is that much higher.
    pub weather: f64,
    pub noise: Option<Noise>,
}

impl Sensors {
    pub fn exact(origin: Origin) -> Self {
        let field = earth::magnetic_field(Place::from(origin), DATE).unwrap();
        Self {
            origin,
            field,
            gyroscope_bias: DVec3::ZERO,
            barometer_bias: 0.0,
            gnss_offset: DVec3::ZERO,
            weather: 1.0,
            noise: None,
        }
    }

    pub fn noisy(origin: Origin, noise: Noise) -> Self {
        Self { noise: Some(noise), ..Self::exact(origin) }
    }

    /// `deviation` times a draw, or nothing when the sensors are exact.
    fn error(&mut self, deviation: impl Fn(&Noise) -> f64) -> f64 {
        self.noise.as_mut().map_or(0.0, |noise| deviation(noise) * noise.normal.next())
    }

    fn errors(&mut self, deviation: impl Fn(&Noise) -> DVec3) -> DVec3 {
        self.noise.as_mut().map_or(DVec3::ZERO, |noise| deviation(noise) * noise.normal.three())
    }

    /// The accelerometer reads the acceleration less gravity's, turned into the body: what it
    /// feels now. For a body whose specific force and rates do not change.
    pub fn imu(&mut self, truth: &Truth) -> Imu {
        let specific_force = truth.attitude.inverse() * (truth.acceleration - DVec3::new(0.0, 0.0, GRAVITY));
        self.imu_of(truth.time, specific_force, truth.rates)
    }

    /// An IMU reading of `time`, of a specific force and rates the body felt, with the IMU's errors.
    pub fn imu_of(&mut self, time: f64, specific_force: DVec3, rates: DVec3) -> Imu {
        let acceleration = specific_force + self.errors(|noise| DVec3::splat(noise.accelerometer));
        let angular_rate = rates + self.gyroscope_bias + self.errors(|noise| DVec3::splat(noise.gyroscope));
        Imu { time, acceleration: acceleration.to_array(), angular_rate: angular_rate.to_array() }
    }

    pub fn gnss(&mut self, truth: &Truth) -> Gnss {
        let error = DVec3::new(
            self.error(|noise| noise.gnss_position),
            self.error(|noise| noise.gnss_position),
            self.error(|noise| noise.gnss_altitude),
        );
        let place = self.origin.place(truth.position + self.gnss_offset + error).unwrap();
        let velocity = truth.velocity + self.errors(|noise| noise.gnss_velocity);
        Gnss {
            time: truth.time,
            latitude: place.latitude,
            longitude: place.longitude,
            altitude: place.altitude,
            velocity: velocity.to_array(),
            fix: fixes::FULL,
        }
    }

    pub fn barometer(&mut self, truth: &Truth) -> Barometer {
        let air = earth::air(self.origin.altitude - truth.position.z).unwrap();
        let error = self.error(|noise| noise.barometer);
        Barometer {
            time: truth.time,
            pressure: air.pressure * self.weather + self.barometer_bias + error,
            temperature: air.temperature,
        }
    }

    pub fn magnetometer(&mut self, truth: &Truth) -> Magnetometer {
        let field = truth.attitude.inverse() * self.field + self.errors(|noise| DVec3::splat(noise.magnetometer));
        Magnetometer { time: truth.time, field: field.to_array() }
    }
}

/// What `estimator` answers `imu` with: a reading that is a number, of a time the last was not.
pub fn answer(estimator: &mut Roscopter, imu: &Imu) -> Answer {
    estimator.step(imu).unwrap().unwrap()
}

/// An estimator flying with a body's sensors: the IMU at `hz`, each reading the mean over its
/// interval, and ROSflight's others on the IMU's ticks, the fix at 10 Hz, the barometer at 100
/// and the magnetometer at 50, each given to the estimator before the IMU reading of its time.
pub struct Run {
    pub estimator: Roscopter,
    pub sensors: Sensors,
    pub flight: Flight,
    pub hz: u64,
    /// The next IMU reading's number, from 0 at the flight's start.
    pub tick: u64,
    /// Whether the receiver gives fixes.
    pub fixes: bool,
}

impl Run {
    pub fn new(settings: RoscopterSettings, sensors: Sensors, flight: Flight, hz: u64) -> Self {
        Self { estimator: Roscopter::new(settings).unwrap(), sensors, flight, hz, tick: 0, fixes: true }
    }

    /// The time of IMU reading `tick`.
    pub fn time(&self, tick: u64) -> f64 {
        tick as f64 / self.hz as f64
    }

    /// One IMU reading, and the others due with it: the estimator's answer. Each reading of a run
    /// is a number, of a time the last was not.
    pub fn step(&mut self) -> Answer {
        self.try_step().unwrap().unwrap()
    }

    /// One IMU reading, and the others due with it: what the estimator makes of it.
    pub fn try_step(&mut self) -> Result<Option<Answer>, String> {
        let (tick, hz) = (self.tick, self.hz);
        self.flight.to(self.time(tick));
        let truth = self.flight.truth;
        if tick % (hz / 50) == 0 {
            let reading = self.sensors.magnetometer(&truth);
            self.estimator.magnetometer(&reading);
        }
        if tick % (hz / 100) == 0 {
            let reading = self.sensors.barometer(&truth);
            self.estimator.barometer(&reading);
        }
        if self.fixes && tick % (hz / 10) == 0 {
            let reading = self.sensors.gnss(&truth);
            self.estimator.gnss(&reading);
        }
        let (specific_force, rates) = self.flight.means();
        let reading = self.sensors.imu_of(truth.time, specific_force, rates);
        self.tick += 1;
        self.estimator.step(&reading)
    }

    /// Fly on for `seconds`: the truth and the answer at each IMU reading.
    pub fn fly(&mut self, seconds: f64) -> Vec<(Truth, Answer)> {
        let ticks = (seconds * self.hz as f64).round() as u64;
        (0..ticks)
            .map(|_| {
                let answer = self.step();
                (self.flight.truth, answer)
            })
            .collect()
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
        let mut error = filter.state() - self.flight.truth.state(self.sensors.gyroscope_bias);
        for angle in 6..9 {
            error[angle] = (error[angle] + PI).rem_euclid(TAU) - PI;
        }
        error
    }

    /// The normalised estimation error squared, eᵀP⁻¹e: for a filter whose covariance is right,
    /// a draw of χ² with twelve degrees of freedom, whose mean is 12.
    pub fn nees(&self) -> f64 {
        let error = self.error();
        let covariance = self.estimator.filter().unwrap().covariance();
        error.dot(&covariance.cholesky().unwrap().solve(&error))
    }
}
