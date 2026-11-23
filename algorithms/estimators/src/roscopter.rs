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

use crate::filter::{Filter, ProcessNoise};
use crate::measurements::{self, PressureAnchor};
use crate::model::{ANGLES, Covariance, GYRO_BIAS, ImuReading, PITCH, ROLL, State, VELOCITY, YAW, rotation, wrapped};
use nalgebra::{SMatrix, SVector, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use triq_message_types::{Barometer, EstimatorStatus, Gnss, Imu, Magnetometer, Motion, fixes};
use triq_models::earth::{self, Origin, Place};

/// The longest step the filter predicts across, in seconds of the readings' time. A longer gap
/// means readings were lost, and the estimator starts again.
///
/// A reading of another sensor held more than this ahead of the IMU reading it waits behind is
/// refused. The sensors read a body at the same times and send at once, so the IMU readings up
/// to a reading come with it; one that far ahead is left over from a world that started again,
/// and would otherwise be put in when the new world's time reached it.
const LONGEST_STEP: f64 = 0.1;

/// The estimator's settings: where it is on the earth, how it starts, and how noisy its sensors
/// and its model are.
///
/// Every noise is a standard deviation, in the unit of what it is the noise of. The defaults are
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
            // The middle of the five years WMM2025 holds for.
            date: 2027.5,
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
            // `sigma_mag`: 0.004 in gauss, the unit `convert_to_gauss` turns readings into.
            magnetometer_noise: 0.004e-4,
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
        self.declination().map(|_| ())
    }

    /// The process noise as the filter takes it: variances per second.
    pub fn process(&self) -> ProcessNoise {
        ProcessNoise {
            states: State::from(self.process_noise.map(|deviation| deviation * deviation)),
            accelerometer: self.accelerometer_noise * self.accelerometer_noise,
            gyroscope: self.gyroscope_noise * self.gyroscope_noise,
        }
    }

    /// The declination these settings give, if they make an estimator.
    fn declination(&self) -> Result<f64, String> {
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
        match self.declination {
            Some(declination) if declination.abs() <= PI => Ok(declination),
            Some(declination) => Err(format!("declination is {declination} rad: it must be from -π to π")),
            None => earth::magnetic_field(Place::from(self.origin), self.date)
                .map(earth::declination)
                .map_err(|problem| format!("date is {}: {problem}", self.date)),
        }
    }
}

/// What it sends for an IMU reading once it has found itself.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Estimate {
    pub motion: Motion,
    pub status: EstimatorStatus,
}

/// ROScopter's estimator.
#[derive(Debug, Clone)]
pub struct Roscopter {
    settings: RoscopterSettings,
    declination: f64,
    noise: ProcessNoise,
    /// The time it has reached: of the last IMU reading, or of a correction made since.
    clock: Option<f64>,
    phase: Phase,
    /// Readings of the other sensors, in time order, waiting for an IMU reading that reaches them.
    held: Vec<Held>,
    /// The time of the last reading of each kind taken, to pass over one that comes twice.
    last: [Option<f64>; 3],
    /// How many readings of each kind it has refused.
    refused: [u64; 3],
}

#[derive(Debug, Clone)]
enum Phase {
    Starting(Starting),
    Located { filter: Box<Filter>, anchor: PressureAnchor },
}

impl Roscopter {
    pub fn new(settings: RoscopterSettings) -> Result<Self, String> {
        let declination = settings.declination()?;
        Ok(Self {
            noise: settings.process(),
            settings,
            declination,
            clock: None,
            phase: Phase::Starting(Starting::default()),
            held: Vec::new(),
            last: [None; 3],
            refused: [0; 3],
        })
    }

    /// New settings. They take effect from the next reading, but for a new origin, which starts
    /// the estimator again: what it knows is measured from the old one.
    pub fn set_settings(&mut self, settings: RoscopterSettings) -> Result<(), String> {
        let declination = settings.declination()?;
        if settings.origin != self.settings.origin {
            self.phase = Phase::Starting(Starting::default());
        }
        self.noise = settings.process();
        self.declination = declination;
        self.settings = settings;
        Ok(())
    }

    /// The filter, once it has found itself.
    pub fn filter(&self) -> Option<&Filter> {
        match &self.phase {
            Phase::Located { filter, .. } => Some(filter),
            Phase::Starting(_) => None,
        }
    }

    /// Hold a satellite fix for the IMU reading that reaches its time. One without a height,
    /// whose `fix` is not [`fixes::FULL`], is passed over, as ROScopter passes it over.
    pub fn gnss(&mut self, reading: &Gnss) {
        if reading.fix == fixes::FULL {
            self.hold(Held::Gnss(*reading));
        }
    }

    /// Hold a barometer reading for the IMU reading that reaches its time.
    pub fn barometer(&mut self, reading: &Barometer) {
        self.hold(Held::Barometer(*reading));
    }

    /// Hold a magnetometer reading for the IMU reading that reaches its time.
    pub fn magnetometer(&mut self, reading: &Magnetometer) {
        self.hold(Held::Magnetometer(*reading));
    }

    /// Hold a reading in time order. One that is not a number is refused; one of the same time
    /// as the last of its kind is passed over.
    fn hold(&mut self, reading: Held) {
        let kind = reading.kind();
        if !reading.is_finite() {
            self.refused[kind as usize] += 1;
            return;
        }
        if self.last[kind as usize] == Some(reading.time()) {
            return;
        }
        self.last[kind as usize] = Some(reading.time());
        let place = self.held.partition_point(|held| (held.time(), held.kind()) <= (reading.time(), kind));
        self.held.insert(place, reading);
    }

    /// Take an IMU reading: put in every reading held up to its time, and move on to it. Once it
    /// has found itself, the estimate at the reading's time.
    ///
    /// The first IMU reading, and one more than [`LONGEST_STEP`] after the last or before it,
    /// start the estimator again: it finds itself again from the readings of that time on. One
    /// of the same time as the last is passed over. An error says why a reading gave no
    /// estimate: it was not a number, and changed nothing; or the filter could not go on, and
    /// started again.
    pub fn step(&mut self, imu: &Imu) -> Result<Option<Estimate>, String> {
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
            self.put_in(&held, &reading);
        }
        let beyond = self.held.partition_point(|held| held.time() <= time + LONGEST_STEP);
        for held in self.held.drain(beyond..).collect::<Vec<_>>() {
            self.refused[held.kind() as usize] += 1;
        }
        let moved = self.move_to(time, &reading);
        if let Phase::Starting(starting) = &mut self.phase {
            starting.imu(&reading);
            if let Some((filter, anchor)) = starting.found(&self.settings, self.declination) {
                self.phase = Phase::Located { filter: Box::new(filter), anchor };
            }
        }
        moved.map(|()| self.estimate(imu))
    }

    /// Put in a held reading at its time: while starting, into the starting averages; once
    /// located, as a correction, with the filter predicted to the reading's time with `reading`.
    ///
    /// A reading older than the time the filter has reached cannot be put in where it belongs,
    /// and is refused, as is one the correction refuses. A refused reading leaves the filter as
    /// it was: the prediction to its time is kept only with its correction.
    fn put_in(&mut self, held: &Held, reading: &ImuReading) {
        let time = held.time();
        let clock = self.clock.unwrap_or(time);
        let taken = time >= clock
            && match &mut self.phase {
                Phase::Starting(starting) => starting.take(held, &self.settings.origin),
                Phase::Located { filter, anchor } => {
                    let mut moved = filter.as_ref().clone();
                    let predicted = time == clock || moved.predict(reading, time - clock, &self.noise).is_ok();
                    let corrected = predicted && correct(&mut moved, anchor, held, &self.settings, self.declination);
                    if corrected {
                        **filter = moved;
                        self.clock = Some(time);
                    }
                    corrected
                }
            };
        if !taken {
            self.refused[held.kind() as usize] += 1;
        }
    }

    /// Move on to the IMU reading's `time`, after the clock: once located, predict to it with
    /// `reading`. A prediction the filter cannot make starts the estimator again, and says why.
    fn move_to(&mut self, time: f64, reading: &ImuReading) -> Result<(), String> {
        let dt = time - self.clock.unwrap_or(time);
        self.clock = Some(time);
        if let Phase::Located { filter, .. } = &mut self.phase
            && dt > 0.0
            && let Err(problem) = filter.predict(reading, dt, &self.noise)
        {
            self.phase = Phase::Starting(Starting::default());
            return Err(format!("the filter could not go on to {time} s, and starts again: {problem}"));
        }
        Ok(())
    }

    /// The estimate at the IMU reading `imu`, once located.
    fn estimate(&self, imu: &Imu) -> Option<Estimate> {
        let filter = self.filter()?;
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
        let Origin { latitude, longitude, altitude } = self.settings.origin;
        let status = EstimatorStatus {
            time: imu.time,
            gyro_bias: bias.into(),
            origin: [latitude, longitude, altitude],
            variance: filter.covariance().diagonal().into(),
            rejected_gnss: self.refused[Kind::Gnss as usize],
            rejected_barometer: self.refused[Kind::Barometer as usize],
            rejected_magnetometer: self.refused[Kind::Magnetometer as usize],
            located: true,
        };
        Some(Estimate { motion, status })
    }
}

/// Correct the filter with a held reading: whether it was put in.
fn correct(
    filter: &mut Filter,
    anchor: &PressureAnchor,
    held: &Held,
    settings: &RoscopterSettings,
    declination: f64,
) -> bool {
    let gate = settings.gate;
    let corrected = match held {
        Held::Gnss(fix) => {
            let place = Place { latitude: fix.latitude, longitude: fix.longitude, altitude: fix.altitude };
            let Ok(position) = settings.origin.position(place) else {
                return false;
            };
            let [north, east, down] = fix.velocity;
            let reading = SVector::<f64, 5>::new(position.x, position.y, north, east, down);
            let expected = measurements::gnss(filter.state());
            let position = settings.gnss_position_noise;
            let [north, east, down] = settings.gnss_velocity_noise;
            let deviations = SVector::<f64, 5>::new(position, position, north, east, down);
            let noise = SMatrix::<f64, 5, 5>::from_diagonal(&deviations.component_mul(&deviations));
            filter.correct(&(reading - expected.reading), &expected.jacobian, &noise, gate)
        }
        Held::Barometer(barometer) => {
            let expected = measurements::pressure(filter.state(), anchor);
            let innovation = SVector::<f64, 1>::new(barometer.pressure - expected.reading[0]);
            let noise = SMatrix::<f64, 1, 1>::new(settings.barometer_noise.powi(2));
            filter.correct(&innovation, &expected.jacobian, &noise, gate)
        }
        Held::Magnetometer(magnetometer) => {
            let Ok(heading) = measurements::heading(filter.state(), &Vector3::from(magnetometer.field), declination)
            else {
                return false;
            };
            // The short way round, from the state's yaw to the compass's.
            let innovation = SVector::<f64, 1>::new(wrapped(heading.heading - filter.state()[YAW]));
            let field = settings.magnetometer_noise * heading.field_sensitivity;
            let noise = SMatrix::<f64, 1, 1>::new(field * field + settings.heading_noise.powi(2));
            filter.correct(&innovation, &heading.jacobian, &noise, gate)
        }
    };
    corrected.is_ok()
}

/// A reading of one of the sensors besides the IMU, held until the IMU reading that reaches it.
#[derive(Debug, Clone, Copy)]
enum Held {
    Gnss(Gnss),
    Barometer(Barometer),
    Magnetometer(Magnetometer),
}

/// The kinds of held reading, in the order ROScopter puts in readings of one time.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Kind {
    Magnetometer,
    Barometer,
    Gnss,
}

impl Held {
    fn time(&self) -> f64 {
        match self {
            Self::Gnss(reading) => reading.time,
            Self::Barometer(reading) => reading.time,
            Self::Magnetometer(reading) => reading.time,
        }
    }

    fn kind(&self) -> Kind {
        match self {
            Self::Gnss(_) => Kind::Gnss,
            Self::Barometer(_) => Kind::Barometer,
            Self::Magnetometer(_) => Kind::Magnetometer,
        }
    }

    /// Whether every number of it is finite. A pressure must be more than nothing besides.
    fn is_finite(&self) -> bool {
        match self {
            Self::Gnss(fix) => [fix.time, fix.latitude, fix.longitude, fix.altitude]
                .into_iter()
                .chain(fix.velocity)
                .all(f64::is_finite),
            Self::Barometer(barometer) => {
                barometer.pressure > 0.0
                    && [barometer.time, barometer.pressure, barometer.temperature].into_iter().all(f64::is_finite)
            }
            Self::Magnetometer(magnetometer) => {
                [magnetometer.time].into_iter().chain(magnetometer.field).all(f64::is_finite)
            }
        }
    }
}

/// What the estimator gathers while it starts: the mean of every reading since it started, and
/// the newest fix's north and east.
///
/// It assumes that the vehicle is still while it starts. Then the accelerometer reads gravity
/// alone, which gives roll and pitch; the gyroscope reads its bias; and the velocity is zero.
#[derive(Debug, Clone, Default)]
struct Starting {
    readings: u32,
    specific_force: Vector3<f64>,
    rates: Vector3<f64>,
    fixes: u32,
    north_east: (f64, f64),
    altitude: f64,
    pressures: u32,
    pressure: f64,
    fields: u32,
    field: Vector3<f64>,
}

impl Starting {
    fn imu(&mut self, reading: &ImuReading) {
        self.readings += 1;
        self.specific_force += reading.specific_force;
        self.rates += reading.rates;
    }

    /// Add a held reading to the averages: whether it was. A fix that is no place from the
    /// origin, or is above the standard air, is not.
    fn take(&mut self, held: &Held, origin: &Origin) -> bool {
        match held {
            Held::Gnss(fix) => {
                let place = Place { latitude: fix.latitude, longitude: fix.longitude, altitude: fix.altitude };
                let Ok(position) = origin.position(place) else {
                    return false;
                };
                if earth::air(fix.altitude).is_err() {
                    return false;
                }
                self.fixes += 1;
                self.north_east = (position.x, position.y);
                self.altitude += fix.altitude;
            }
            Held::Barometer(barometer) => {
                self.pressures += 1;
                self.pressure += barometer.pressure;
            }
            Held::Magnetometer(magnetometer) => {
                self.fields += 1;
                self.field += Vector3::from(magnetometer.field);
            }
        }
        true
    }

    /// The filter, and where the barometer is calibrated, once there are an IMU reading, a fix, a
    /// field and enough pressures, and the field gives a heading.
    ///
    /// North and east are the newest fix's. Down is the origin's altitude less the fixes' mean
    /// altitude, and the barometer's mean pressure is anchored there, with the standard air's
    /// slope at that altitude. Roll and pitch are those that turn gravity into the mean specific
    /// force, the yaw is the compass's from the mean field with them, and the gyroscope's bias
    /// is its mean reading. The covariance is the settings' `starting_deviation`, squared.
    fn found(&self, settings: &RoscopterSettings, declination: f64) -> Option<(Filter, PressureAnchor)> {
        let ready = self.readings > 0 && self.fixes > 0 && self.fields > 0;
        if !ready || self.pressures < settings.pressure_readings {
            return None;
        }
        let force = self.specific_force / f64::from(self.readings);
        // Still, the accelerometer reads g·(sin θ, −sin φ cos θ, −cos φ cos θ).
        let roll = (-force.y).atan2(-force.z);
        let pitch = force.x.atan2(force.y.hypot(force.z));
        let field = self.field / f64::from(self.fields);
        let yaw = measurements::compass(&field, roll, pitch, declination).ok()?;
        let altitude = self.altitude / f64::from(self.fixes);
        let down = settings.origin.altitude - altitude;
        let slope = earth::air(altitude).ok()?.pressure_slope;
        let (north, east) = self.north_east;
        let bias = self.rates / f64::from(self.readings);
        let state = State::from_iterator(
            [north, east, down, 0.0, 0.0, 0.0, roll, pitch, yaw].into_iter().chain(bias.iter().copied()),
        );
        let variances = settings.starting_deviation.map(|deviation| deviation * deviation);
        let filter = Filter::new(state, Covariance::from_diagonal(&State::from(variances))).ok()?;
        let anchor = PressureAnchor { pressure: self.pressure / f64::from(self.pressures), down, slope };
        Some((filter, anchor))
    }
}
