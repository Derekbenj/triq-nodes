//! ROScopter's estimator as a plain struct: it finds itself from its first readings, then
//! predicts with each IMU reading and corrects with each fix, pressure and field at the time it
//! was read.
//!
//! It runs on the IMU. Readings of the other sensors are held until the IMU reading that reaches
//! their time, and then put in, in time order, each at its own time: the filter predicts to it
//! with that IMU reading, corrects, and goes on to the IMU reading's time. At one time the
//! magnetometer goes first, then the barometer, then the fix, as ROScopter has them.
mod node;

pub use node::{RoscopterNode, RoscopterPorts};

use crate::corrections::{self, Frame, SensorNoise};
use crate::filter::{Filter, ProcessNoise};
use crate::model::{ANGLES, GYRO_BIAS, ImuReading, PITCH, ROLL, State, VELOCITY, YAW, rotation};
use crate::readings::{Reading, Refused};
use crate::starting::{Start, StartSettings, Starting};
use nalgebra::{UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use triq_message_types::{Barometer, EstimatorStatus, Gnss, Imu, Magnetometer, Motion, fixes};
use triq_models::earth::{self, Origin, Place};

/// The longest step the filter predicts across, in seconds of the readings' time. A longer gap
/// means readings were lost, and the estimator starts again.
const LONGEST_STEP: f64 = 0.1;

/// How far ahead of the IMU reading it waits behind a reading of another sensor may be held, in
/// seconds. The sensors read a body at the same times and send at once, so the IMU readings up
/// to a reading come with it; one further ahead is left over from a world that started again, and
/// would otherwise be put in when the new world's time reached it. It is refused.
const FURTHEST_AHEAD: f64 = 0.1;

/// The estimator's settings: where it is on the earth, how it starts, and how noisy its sensors
/// and its model are.
///
/// Every noise is a standard deviation in the unit of what it is the noise of, but for the IMU's
/// and the process's, which are densities: a deviation per √Hz or per √s. The defaults are
/// ROScopter's `params/estimator.yaml`, converted where its units are not these, as each says.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct RoscopterSettings {
    /// Where on the earth the world's origin is: the satellite receiver's own setting, so that
    /// a fix and the estimate are measured from the same place.
    pub origin: Origin,
    /// The decimal year whose magnetic field at the origin gives the declination.
    pub date: f64,
    /// The magnetic declination in radians, positive east of north. Left out, or `null`, it is
    /// the field's at the origin on `date`.
    pub declination: Option<f64>,
    /// How many barometer readings it averages, at least, to calibrate the barometer as it starts.
    pub pressure_readings: u32,
    /// How far a reading may be from what the filter expects, in standard deviations of its
    /// innovation, √(νᵀS⁻¹ν). One further is refused.
    pub gate: f64,
    /// The accelerometer's white noise: m/s² per √Hz.
    pub accelerometer_noise: f64,
    /// The gyroscope's white noise: rad/s per √Hz.
    pub gyroscope_noise: f64,
    /// How far each state wanders in a second that its motion does not say, per √s, in the
    /// state's own unit: position north, east and down, velocity along the body, roll, pitch and
    /// yaw, and the gyroscope's bias.
    pub process_noise: [f64; 12],
    /// A fix's north and east, in metres.
    pub gnss_position_noise: f64,
    /// A fix's velocity north, east and down, in m/s.
    pub gnss_velocity_noise: [f64; 3],
    /// Pascals.
    pub barometer_noise: f64,
    /// Tesla, along each of the magnetometer's axes.
    pub magnetometer_noise: f64,
    /// Radians: the heading's noise besides what the field's makes of it.
    pub heading_noise: f64,
    /// How far each state may be from the truth when it has found itself, in the state's unit.
    pub starting_deviation: [f64; 12],
}

/// ROScopter predicts at 400 Hz and adds a variance each step, scaled by dt². The same variance
/// in each step of 1/400 s, as a density, is the variance over that 1/400 s.
const ROSCOPTERS_STEP: f64 = 1.0 / 400.0;

impl Default for RoscopterSettings {
    fn default() -> Self {
        // `pos_process_noise` twice, `alt_process_noise`, `vel_horizontal_process_noise` twice,
        // `vel_vertical_process_noise`, `roll`, `pitch` and `yaw_process_noise` and
        // `bias_process_noise` three times: variances per step.
        let process = [9e-7, 9e-7, 1e-3, 1e-3, 1e-3, 1e-3, 1e-4, 1e-4, 1e-4, 1e-12, 1e-12, 1e-12];
        let tilt = 0.005f64.sqrt();
        Self {
            origin: Origin::default(),
            // The magnetometer's own default: WMM2025's epoch.
            date: 2025.0,
            declination: None,
            // `baro_calibration_count`.
            pressure_readings: 100,
            gate: 10.0,
            // `accel_process_noise` and `gyro_process_noise`, which is in degrees, are each the
            // deviation of one reading at 400 Hz: as densities, that times √(1/400 s).
            accelerometer_noise: 0.24525 * ROSCOPTERS_STEP.sqrt(),
            gyroscope_noise: 0.13f64.to_radians() * ROSCOPTERS_STEP.sqrt(),
            process_noise: process.map(|variance: f64| (variance * ROSCOPTERS_STEP).sqrt()),
            // `sigma_n_gps`, `sigma_e_gps`, `sigma_vn_gps`, `sigma_ve_gps` and `sigma_vd_gps`.
            gnss_position_noise: 0.01,
            gnss_velocity_noise: [0.007, 0.007, 0.01],
            // `sigma_static_press`.
            barometer_noise: 10.0,
            // `sigma_mag`, 0.004 of the field: ROScopter divides the reading by its length before
            // its noise (`estimator_continuous_discrete.cpp:170`, `:345`). The field at the
            // default origin on the default date is 50.624 µT.
            magnetometer_noise: 0.004 * 50.624e-6,
            // `sigma_tilt_mag`.
            heading_noise: 0.0035,
            // The square roots of the `*_initial_cov`.
            starting_deviation: [0.01, 0.01, 0.01, 0.01, 0.01, 0.01, tilt, tilt, 1.0, 0.01, 0.01, 0.01],
        }
    }
}

impl RoscopterSettings {
    /// Why these settings make no estimator, if they do not.
    pub fn check(&self) -> Result<(), String> {
        self.origin.check()?;
        if self.pressure_readings == 0 {
            return Err("pressure_readings is 0: it must be 1 or more".into());
        }
        if self.gate.is_nan() || self.gate <= 0.0 {
            return Err(format!("gate is {}: it must be more than 0 standard deviations", self.gate));
        }
        let mut noises = vec![
            ("accelerometer_noise".to_string(), self.accelerometer_noise),
            ("gyroscope_noise".to_string(), self.gyroscope_noise),
            ("gnss_position_noise".to_string(), self.gnss_position_noise),
            ("barometer_noise".to_string(), self.barometer_noise),
            ("magnetometer_noise".to_string(), self.magnetometer_noise),
            ("heading_noise".to_string(), self.heading_noise),
        ];
        let indexed = |name: &str, values: &[f64]| -> Vec<(String, f64)> {
            values.iter().enumerate().map(|(index, value)| (format!("{name}[{index}]"), *value)).collect()
        };
        noises.extend(indexed("gnss_velocity_noise", &self.gnss_velocity_noise));
        noises.extend(indexed("process_noise", &self.process_noise));
        for (name, value) in noises {
            if !(value.is_finite() && value >= 0.0) {
                return Err(format!("{name} is {value}: it must be 0 or more"));
            }
        }
        for (name, value) in indexed("starting_deviation", &self.starting_deviation) {
            if !(value.is_finite() && value > 0.0) {
                return Err(format!("{name} is {value}: it must be more than 0"));
            }
        }
        if let Some(declination) = self.declination
            && (declination.is_nan() || declination.abs() > PI)
        {
            return Err(format!("declination is {declination} rad: it must be from -π to π"));
        }
        earth::magnetic_field(Place::from(self.origin), self.date)
            .map(|_| ())
            .map_err(|problem| format!("date is {}: {problem}", self.date))
    }

    /// The process noise as the filter takes it: variances per second.
    pub fn process(&self) -> ProcessNoise {
        ProcessNoise {
            states: State::from(self.process_noise.map(|deviation| deviation * deviation)),
            accelerometer: self.accelerometer_noise * self.accelerometer_noise,
            gyroscope: self.gyroscope_noise * self.gyroscope_noise,
        }
    }

    /// The noise of the sensors besides the IMU, and the gate, as the corrections take them.
    pub fn sensors(&self) -> SensorNoise {
        SensorNoise {
            gnss_position: self.gnss_position_noise,
            gnss_velocity: self.gnss_velocity_noise,
            barometer: self.barometer_noise,
            magnetometer: self.magnetometer_noise,
            heading: self.heading_noise,
            gate: self.gate,
        }
    }

    /// The declination: the setting's, or the field's at the origin on `date`. For settings that
    /// have been checked.
    pub fn declination(&self) -> Result<f64, String> {
        match self.declination {
            Some(declination) => Ok(declination),
            None => earth::magnetic_field(Place::from(self.origin), self.date).map(earth::declination),
        }
    }
}

/// What it answers an IMU reading with.
#[derive(Debug, Clone, PartialEq)]
pub struct Answer {
    /// With every IMU reading it takes, from the first, so that whoever hears it knows it is
    /// there and what it refuses. Until it has found itself it is `located: false`, its gyroscope
    /// bias zero, and its variances infinite: it knows nothing of the state yet.
    pub status: EstimatorStatus,
    /// How the vehicle moves, once it has found itself.
    pub estimate: Option<Motion>,
    /// What it did, or could not do, that whoever runs it should hear of: that it started again,
    /// and why, or why it cannot find itself.
    pub notes: Vec<String>,
}

/// ROScopter's estimator: it handles the time and order of readings, and leaves what each is to
/// the modules it is made of.
#[derive(Debug, Clone)]
pub struct Roscopter {
    settings: RoscopterSettings,
    declination: f64,
    noise: ProcessNoise,
    sensors: SensorNoise,
    /// The time it has reached: of the last IMU reading, or of a correction made since.
    clock: Option<f64>,
    phase: Phase,
    /// Readings of the other sensors, in time order, waiting for an IMU reading that reaches them.
    held: Vec<Reading>,
    /// The time of the last reading of each kind taken, to pass over one that comes twice: the
    /// magnetometer's, the barometer's and the receiver's.
    last: [Option<f64>; 3],
    refused: Refused,
}

#[derive(Debug, Clone)]
enum Phase {
    Starting(Starting),
    Located(Box<Start>),
}

impl Roscopter {
    pub fn new(settings: RoscopterSettings) -> Result<Self, String> {
        settings.check()?;
        Ok(Self {
            declination: settings.declination()?,
            noise: settings.process(),
            sensors: settings.sensors(),
            settings,
            clock: None,
            phase: Phase::Starting(Starting::default()),
            held: Vec::new(),
            last: [None; 3],
            refused: Refused::default(),
        })
    }

    /// New settings. They take effect from the next reading, but for a new origin, which starts
    /// the estimator again: what it knows is measured from the old one.
    pub fn set_settings(&mut self, settings: RoscopterSettings) -> Result<(), String> {
        settings.check()?;
        if settings.origin != self.settings.origin {
            self.phase = Phase::Starting(Starting::default());
        }
        self.declination = settings.declination()?;
        self.noise = settings.process();
        self.sensors = settings.sensors();
        self.settings = settings;
        Ok(())
    }

    /// The filter, once it has found itself.
    pub fn filter(&self) -> Option<&Filter> {
        match &self.phase {
            Phase::Located(start) => Some(&start.filter),
            Phase::Starting(_) => None,
        }
    }

    /// Hold a satellite fix for the IMU reading that reaches its time. One without a height,
    /// whose `fix` is not [`fixes::FULL`], is passed over, as ROScopter passes it over.
    pub fn gnss(&mut self, reading: &Gnss) {
        if reading.fix == fixes::FULL {
            self.hold(Reading::Gnss(*reading));
        }
    }

    /// Hold a barometer reading for the IMU reading that reaches its time.
    pub fn barometer(&mut self, reading: &Barometer) {
        self.hold(Reading::Barometer(*reading));
    }

    /// Hold a magnetometer reading for the IMU reading that reaches its time.
    pub fn magnetometer(&mut self, reading: &Magnetometer) {
        self.hold(Reading::Magnetometer(*reading));
    }

    /// Hold a reading in time order. One that cannot be a reading is refused; one of the same
    /// time as the last of its kind is passed over.
    fn hold(&mut self, reading: Reading) {
        let kind = reading.kind();
        if !reading.is_usable() {
            self.refused.one(kind);
            return;
        }
        let last = &mut self.last[kind as usize];
        if *last == Some(reading.time()) {
            return;
        }
        *last = Some(reading.time());
        let place = self.held.partition_point(|held| (held.time(), held.kind()) <= (reading.time(), kind));
        self.held.insert(place, reading);
    }

    /// Take an IMU reading: put in every reading held up to its time, and move on to it. Its
    /// answer has a status, and once it has found itself the estimate at the reading's time.
    ///
    /// The first IMU reading, and one more than [`LONGEST_STEP`] after the last or before it,
    /// start the estimator again: it finds itself again from the readings of that time on. One
    /// of the same time as the last is passed over, with no answer. One that is not a number is
    /// refused, changes nothing, and has no answer: the error says why.
    pub fn step(&mut self, imu: &Imu) -> Result<Option<Answer>, String> {
        let numbers = [imu.time].into_iter().chain(imu.acceleration).chain(imu.angular_rate);
        if !numbers.into_iter().all(f64::is_finite) {
            return Err(format!("the IMU reading {imu:?} is not a number, and is refused"));
        }
        let time = imu.time;
        if self.clock == Some(time) {
            return Ok(None);
        }
        let reading =
            ImuReading { specific_force: Vector3::from(imu.acceleration), rates: Vector3::from(imu.angular_rate) };
        if !self.clock.is_some_and(|clock| time > clock && time - clock <= LONGEST_STEP) {
            self.phase = Phase::Starting(Starting::default());
            self.clock = Some(time);
        }
        let reached = self.held.partition_point(|held| held.time() <= time);
        for held in self.held.drain(..reached).collect::<Vec<_>>() {
            if self.put_in(&held, &reading).is_err() {
                self.refused.one(held.kind());
            }
        }
        let beyond = self.held.partition_point(|held| held.time() <= time + FURTHEST_AHEAD);
        for held in self.held.drain(beyond..).collect::<Vec<_>>() {
            self.refused.one(held.kind());
        }
        let mut notes: Vec<String> = self.move_to(time, &reading).err().into_iter().collect();
        if let Phase::Starting(starting) = &mut self.phase {
            starting.imu(&reading);
            let start = StartSettings {
                origin: &self.settings.origin,
                pressure_readings: self.settings.pressure_readings,
                deviation: &self.settings.starting_deviation,
                declination: self.declination,
            };
            match starting.found(&start) {
                Ok(Some(start)) => self.phase = Phase::Located(Box::new(start)),
                Ok(None) => {}
                Err(why) => notes.push(format!("it cannot find itself yet: {why}")),
            }
        }
        Ok(Some(self.answer(imu, notes)))
    }

    /// Put in a held reading at its time: while starting, into the starting averages; once
    /// located, as a correction, with the filter predicted to the reading's time with `reading`.
    ///
    /// A reading older than the time the filter has reached cannot be put in where it belongs.
    /// A refused reading leaves the filter as it was: the prediction to its time is kept only
    /// with its correction.
    fn put_in(&mut self, held: &Reading, reading: &ImuReading) -> Result<(), String> {
        let time = held.time();
        let clock = self.clock.unwrap_or(time);
        if time < clock {
            return Err(format!("a reading of {time} s is older than the {clock} s the estimator has reached"));
        }
        match &mut self.phase {
            Phase::Starting(starting) => starting.take(held, &self.settings.origin),
            Phase::Located(start) => {
                let mut moved = start.filter.clone();
                if time > clock {
                    moved.predict(reading, time - clock, &self.noise)?;
                }
                let frame =
                    Frame { origin: &self.settings.origin, anchor: &start.anchor, declination: self.declination };
                corrections::put_in(&mut moved, held, &frame, &self.sensors)
                    .map_err(|refusal| format!("{refusal:?}"))?;
                start.filter = moved;
                self.clock = Some(time);
                Ok(())
            }
        }
    }

    /// Move on to the IMU reading's `time`, after the clock: once located, predict to it with
    /// `reading`. A prediction the filter cannot make starts the estimator again, and says why.
    fn move_to(&mut self, time: f64, reading: &ImuReading) -> Result<(), String> {
        let dt = time - self.clock.unwrap_or(time);
        self.clock = Some(time);
        if let Phase::Located(start) = &mut self.phase
            && dt > 0.0
            && let Err(problem) = start.filter.predict(reading, dt, &self.noise)
        {
            self.phase = Phase::Starting(Starting::default());
            return Err(format!("the filter could not go on to {time} s, and starts again: {problem}"));
        }
        Ok(())
    }

    /// The answer to the IMU reading `imu`: the status, and the estimate once located.
    fn answer(&self, imu: &Imu, notes: Vec<String>) -> Answer {
        let Origin { latitude, longitude, altitude } = self.settings.origin;
        let mut status = EstimatorStatus {
            time: imu.time,
            gyro_bias: [0.0; 3],
            origin: [latitude, longitude, altitude],
            variance: [f64::INFINITY; 12],
            rejected_gnss: self.refused.gnss,
            rejected_barometer: self.refused.barometer,
            rejected_magnetometer: self.refused.magnetometer,
            located: false,
        };
        let Some(filter) = self.filter() else {
            return Answer { status, estimate: None, notes };
        };
        let state = filter.state();
        let angles = state.fixed_rows::<3>(ANGLES).into_owned();
        let bias = state.fixed_rows::<3>(GYRO_BIAS).into_owned();
        let velocity = rotation(&angles) * state.fixed_rows::<3>(VELOCITY);
        let attitude = UnitQuaternion::from_euler_angles(state[ROLL], state[PITCH], state[YAW]);
        let motion = Motion {
            time: imu.time,
            position: [state[0], state[1], state[2]],
            velocity: velocity.into(),
            attitude: [attitude.i, attitude.j, attitude.k, attitude.w],
            rates: (Vector3::from(imu.angular_rate) - bias).into(),
            specific_force: imu.acceleration,
        };
        status.gyro_bias = bias.into();
        status.variance = filter.covariance().diagonal().into();
        status.located = true;
        Answer { status, estimate: Some(motion), notes }
    }
}
