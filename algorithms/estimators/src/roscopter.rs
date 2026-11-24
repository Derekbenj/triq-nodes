//! ROScopter's estimator as a plain struct: it finds itself from its first readings, then
//! predicts with each IMU reading and corrects with each fix, pressure and field at the time it
//! was read.
//!
//! It runs on the IMU. Readings of the other sensors are held until the IMU reading that reaches
//! their time, and then put in, in time order, each at its own time: the filter predicts to it,
//! corrects, and goes on to the IMU reading's time. At one time the magnetometer goes first, then
//! the barometer, then the fix, as ROScopter has them.
//!
//! An IMU reading stands for the IMU's usual interval before it, the shortest it has had. Past
//! that the interval is a gap, where readings were lost: the reading before it is held across the
//! gap, as if the lost readings had all been it. Every prediction is made in steps no longer than
//! the usual interval, so the covariance grows across a gap as it does for any prediction.
mod node;

pub use node::{RoscopterNode, RoscopterPorts};

use crate::corrections::{self, Frame, SensorNoise};
use crate::filter::{Filter, ProcessNoise};
use crate::model::{ANGLES, GYRO_BIAS, ImuReading, PITCH, ROLL, State, VELOCITY, YAW, rotation};
use crate::readings::{Kind, Reading, Refused};
use crate::starting::{Start, StartSettings, Starting};
use nalgebra::{Rotation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use triq_message_types::{Barometer, EstimatorStatus, Gnss, Imu, Magnetometer, Motion, fixes};
use triq_models::earth::{self, Origin, Place};

/// How far ahead of the newest IMU reading heard a reading of another sensor may be held, in
/// seconds. The sensors read a body at the same times and send at once, so the IMU readings up
/// to a reading come with it; one further ahead of every IMU reading heard is left over from a
/// world that started again, and would otherwise be put in when the new world's time reached it.
/// It is refused.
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
    /// Seconds without an IMU reading it predicts across. A longer gap starts it again.
    pub longest_gap: f64,
    /// Seconds for which every fix, or every field, may be refused before the estimator takes the
    /// newest for where it is and how it moves, or for its heading: the filter, not the sensor, is
    /// then the one that is wrong.
    pub lost_after: f64,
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
    /// A fix's altitude, in metres. Only the start uses it: down is anchored at the fixes' mean.
    pub gnss_altitude_noise: f64,
    /// A fix's velocity north, east and down, in m/s.
    pub gnss_velocity_noise: [f64; 3],
    /// Pascals.
    pub barometer_noise: f64,
    /// Tesla, along each of the magnetometer's axes.
    pub magnetometer_noise: f64,
    /// Radians: the heading's noise besides what the field's makes of it.
    pub heading_noise: f64,
    /// Radians: how far the roll and the pitch it starts with may be off.
    pub tilt_deviation: f64,
    /// Radians: how far the heading it starts with may be off, besides what the tilt's error makes
    /// of the compass.
    pub heading_deviation: f64,
    /// Rad/s: how far the gyroscope's bias may be from zero, about each axis, when it starts.
    pub bias_deviation: f64,
}

/// ROScopter adds a variance each step of its estimator's timer and scales it by dt². Its timer
/// is 390 Hz in `estimator.yaml`; the defaults are converted at 400 Hz, the IMU's rate here, as a
/// density with that variance over each step of 1/400 s.
const ROSCOPTERS_STEP: f64 = 1.0 / 400.0;

impl Default for RoscopterSettings {
    fn default() -> Self {
        // `pos_process_noise` twice, `alt_process_noise`, `vel_horizontal_process_noise` twice,
        // `vel_vertical_process_noise`, `roll`, `pitch` and `yaw_process_noise` and
        // `bias_process_noise` three times: variances per step.
        let process = [9e-7, 9e-7, 1e-3, 1e-3, 1e-3, 1e-3, 1e-4, 1e-4, 1e-4, 1e-12, 1e-12, 1e-12];
        Self {
            origin: Origin::default(),
            // The magnetometer's own default: WMM2025's epoch.
            date: 2025.0,
            declination: None,
            // `baro_calibration_count`.
            pressure_readings: 100,
            gate: 10.0,
            // A second: what a held reading misses of a vehicle at a steady speed is little in
            // that time, and past it a fix would have come and gone.
            longest_gap: 1.0,
            // PX4 takes a fix for its position after 5 s to 7 s of refusing them.
            lost_after: 5.0,
            // `accel_process_noise` and `gyro_process_noise`, which is in degrees, are each the
            // deviation of one reading at 400 Hz: as densities, that times √(1/400 s).
            accelerometer_noise: 0.24525 * ROSCOPTERS_STEP.sqrt(),
            gyroscope_noise: 0.13f64.to_radians() * ROSCOPTERS_STEP.sqrt(),
            process_noise: process.map(|variance: f64| (variance * ROSCOPTERS_STEP).sqrt()),
            // `sigma_n_gps`, `sigma_e_gps`, `sigma_h_gps`, `sigma_vn_gps`, `sigma_ve_gps` and
            // `sigma_vd_gps`.
            gnss_position_noise: 0.01,
            gnss_altitude_noise: 0.03,
            gnss_velocity_noise: [0.007, 0.007, 0.01],
            // `sigma_static_press`.
            barometer_noise: 10.0,
            // `sigma_mag`, 0.004 of the field: ROScopter divides the reading by its length before
            // its noise (`estimator_continuous_discrete.cpp:170`, `:345`). The field at the
            // default origin on the default date is 50.624 µT.
            magnetometer_noise: 0.004 * 50.624e-6,
            // `sigma_tilt_mag`.
            heading_noise: 0.0035,
            // Still, the start's tilt is good to a few milliradians. A vehicle that turns or
            // accelerates steadily is matched by the means it starts from; one whose acceleration
            // changes by 2 m/s² over the second they span leans 0.02 rad, about 1°, from them.
            tilt_deviation: 0.02,
            // `psi_initial_cov` 1 and `bias_x_initial_cov` 1e-4, square-rooted.
            heading_deviation: 1.0,
            bias_deviation: 0.01,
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
        let mut positive = vec![
            ("gate".to_string(), self.gate),
            ("longest_gap".to_string(), self.longest_gap),
            ("lost_after".to_string(), self.lost_after),
            ("gnss_altitude_noise".to_string(), self.gnss_altitude_noise),
            ("tilt_deviation".to_string(), self.tilt_deviation),
            ("heading_deviation".to_string(), self.heading_deviation),
            ("bias_deviation".to_string(), self.bias_deviation),
            ("gnss_position_noise".to_string(), self.gnss_position_noise),
        ];
        let indexed = |name: &str, values: &[f64]| -> Vec<(String, f64)> {
            values.iter().enumerate().map(|(index, value)| (format!("{name}[{index}]"), *value)).collect()
        };
        positive.extend(indexed("gnss_velocity_noise", &self.gnss_velocity_noise));
        for (name, value) in positive {
            if !(value.is_finite() && value > 0.0) {
                return Err(format!("{name} is {value}: it must be more than 0"));
            }
        }
        let mut noises = vec![
            ("accelerometer_noise".to_string(), self.accelerometer_noise),
            ("gyroscope_noise".to_string(), self.gyroscope_noise),
            ("barometer_noise".to_string(), self.barometer_noise),
            ("magnetometer_noise".to_string(), self.magnetometer_noise),
            ("heading_noise".to_string(), self.heading_noise),
        ];
        noises.extend(indexed("process_noise", &self.process_noise));
        for (name, value) in noises {
            if !(value.is_finite() && value >= 0.0) {
                return Err(format!("{name} is {value}: it must be 0 or more"));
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

    /// The earth's field at the origin on `date`, north, east and down in tesla, turned about
    /// down to the declination when the settings give one. For settings that have been checked.
    pub fn field(&self) -> Result<Vector3<f64>, String> {
        let field = earth::magnetic_field(Place::from(self.origin), self.date)?;
        let turn = self.declination()? - earth::declination(field);
        Ok(Rotation3::from_axis_angle(&Vector3::z_axis(), turn) * Vector3::new(field.x, field.y, field.z))
    }

    /// What a start needs, with the declination and the field worked out.
    fn start(&self, declination: f64, field: Vector3<f64>) -> StartSettings<'_> {
        StartSettings {
            origin: &self.origin,
            pressure_readings: self.pressure_readings,
            declination,
            field,
            gnss_position: self.gnss_position_noise,
            gnss_altitude: self.gnss_altitude_noise,
            gnss_velocity: self.gnss_velocity_noise,
            barometer: self.barometer_noise,
            tilt: self.tilt_deviation,
            heading: self.heading_deviation,
            bias: self.bias_deviation,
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
    /// and why; that it took a fix or a heading as the truth; or why it cannot find itself.
    pub notes: Vec<String>,
}

/// ROScopter's estimator: it handles the time and order of readings, and leaves what each is to
/// the modules it is made of.
#[derive(Debug, Clone)]
pub struct Roscopter {
    settings: RoscopterSettings,
    declination: f64,
    /// The earth's field at the origin, as the declination turns it.
    field: Vector3<f64>,
    noise: ProcessNoise,
    sensors: SensorNoise,
    /// The time it has reached: of the last IMU reading, or of a correction made since.
    clock: Option<f64>,
    /// The last IMU reading, held across a gap.
    last: Option<ImuReading>,
    /// The IMU's usual interval: the shortest it has had, in seconds.
    usual: Option<f64>,
    /// The time of the newest IMU reading heard, stepped to or not.
    newest: Option<f64>,
    phase: Phase,
    /// Readings of the other sensors, in time order, waiting for an IMU reading that reaches them.
    held: Vec<Reading>,
    /// The time of the last reading of each kind taken, to pass over one that comes twice: the
    /// magnetometer's, the barometer's and the receiver's, at each kind's place in [`Kind`].
    taken: [Option<f64>; 3],
    refused: Refused,
    /// Since when every fix, and every field, has been refused, if each has.
    refusing_fixes: Option<f64>,
    refusing_fields: Option<f64>,
}

#[derive(Debug, Clone)]
enum Phase {
    Starting(Box<Starting>),
    Located(Box<Start>),
}

/// How the time from the clock to an IMU reading is crossed: the reading before it over a gap,
/// and the reading itself over the usual interval at its end.
struct Interval {
    /// Where the gap ends, and the reading's own interval begins.
    gap_ends: f64,
    before: ImuReading,
    reading: ImuReading,
    usual: f64,
}

impl Roscopter {
    pub fn new(settings: RoscopterSettings) -> Result<Self, String> {
        settings.check()?;
        Ok(Self {
            declination: settings.declination()?,
            field: settings.field()?,
            noise: settings.process(),
            sensors: settings.sensors(),
            settings,
            clock: None,
            last: None,
            usual: None,
            newest: None,
            phase: Phase::Starting(Box::default()),
            held: Vec::new(),
            taken: [None; 3],
            refused: Refused::default(),
            refusing_fixes: None,
            refusing_fields: None,
        })
    }

    /// New settings. They take effect from the next reading, but for a new origin, which starts
    /// the estimator again: what it knows is measured from the old one.
    pub fn set_settings(&mut self, settings: RoscopterSettings) -> Result<(), String> {
        settings.check()?;
        if settings.origin != self.settings.origin {
            self.start_again();
        }
        self.declination = settings.declination()?;
        self.field = settings.field()?;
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

    /// Hear of an IMU reading before stepping to it, as a node that takes several at once does: a
    /// reading of another sensor held up to [`FURTHEST_AHEAD`] past it is not refused while the
    /// estimator steps through the readings before it.
    pub fn heard(&mut self, imu: &Imu) {
        if imu.time.is_finite() {
            self.newest = Some(self.newest.map_or(imu.time, |newest| newest.max(imu.time)));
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
        let taken = &mut self.taken[kind as usize];
        if *taken == Some(reading.time()) {
            return;
        }
        *taken = Some(reading.time());
        let place = self.held.partition_point(|held| (held.time(), held.kind()) <= (reading.time(), kind));
        self.held.insert(place, reading);
    }

    /// Start again: find itself again from the readings of this time on. What it refused stays
    /// counted, and what it holds stays held.
    fn start_again(&mut self) {
        self.phase = Phase::Starting(Box::default());
        (self.refusing_fixes, self.refusing_fields) = (None, None);
    }

    /// Take an IMU reading: put in every reading held up to its time, and move on to it. Its
    /// answer has a status, and once it has found itself the estimate at the reading's time.
    ///
    /// Time that goes back is another world: the estimator starts again as a new one, and drops
    /// what it held. The first IMU reading starts it, and so does one more than `longest_gap`
    /// after the last. One of the same time as the last is passed over, with no answer. One that
    /// is not a number is refused, changes nothing, and has no answer: the error says why.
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
        let mut notes = Vec::new();
        match self.clock {
            Some(clock) if time < clock => {
                *self = Self::new(self.settings.clone())?;
                self.clock = Some(time);
            }
            Some(clock) if time - clock > self.settings.longest_gap => {
                notes.push(format!(
                    "no IMU reading for {} s, longer than the longest gap of {} s: it starts again",
                    time - clock,
                    self.settings.longest_gap
                ));
                self.start_again();
                self.clock = Some(time);
            }
            Some(clock) => self.usual = Some(self.usual.map_or(time - clock, |usual| usual.min(time - clock))),
            None => self.clock = Some(time),
        }
        let interval = self.interval(time, &reading);
        let reached = self.held.partition_point(|held| held.time() <= time);
        for held in self.held.drain(..reached).collect::<Vec<_>>() {
            match self.put_in(&held, &interval) {
                Ok(note) => notes.extend(note),
                Err(_) => self.refused.one(held.kind()),
            }
        }
        let newest = self.newest.map_or(time, |newest| newest.max(time));
        self.newest = Some(newest);
        let beyond = self.held.partition_point(|held| held.time() <= newest + FURTHEST_AHEAD);
        for held in self.held.drain(beyond..).collect::<Vec<_>>() {
            self.refused.one(held.kind());
        }
        notes.extend(self.move_to(time, &interval).err());
        self.last = Some(reading);
        if let Phase::Starting(starting) = &mut self.phase {
            starting.imu(&reading);
            match starting.found(time, &self.settings.start(self.declination, self.field)) {
                Ok(Some(start)) => self.phase = Phase::Located(Box::new(start)),
                Ok(None) => {}
                Err(why) => notes.push(format!("it cannot find itself yet: {why}")),
            }
        }
        Ok(Some(self.answer(imu, notes)))
    }

    /// How to cross from the clock to the IMU reading of `time`.
    fn interval(&self, time: f64, reading: &ImuReading) -> Interval {
        let usual = self.usual.unwrap_or(0.0);
        let gap_ends = match (self.clock, self.last) {
            (Some(clock), Some(_)) if time - clock > usual * (1.0 + 1e-6) => time - usual,
            _ => self.clock.unwrap_or(time),
        };
        Interval { gap_ends, before: self.last.unwrap_or(*reading), reading: *reading, usual }
    }

    /// Put in a held reading at its time: while starting, into what the start gathers; once
    /// located, as a correction, with the filter predicted to the reading's time.
    ///
    /// A reading older than the time the filter has reached cannot be put in where it belongs.
    /// A refused reading leaves the filter as it was: the prediction to its time is kept only
    /// with its correction. When every fix, or every field, has been refused for `lost_after`,
    /// the newest is taken for the truth, and the note says so.
    fn put_in(&mut self, held: &Reading, interval: &Interval) -> Result<Option<String>, String> {
        let time = held.time();
        let clock = self.clock.unwrap_or(time);
        if time < clock {
            return Err(format!("a reading of {time} s is older than the {clock} s the estimator has reached"));
        }
        let start = match &mut self.phase {
            Phase::Starting(starting) => return starting.take(held, &self.settings.origin).map(|()| None),
            Phase::Located(start) => start,
        };
        let mut moved = start.filter.clone();
        advance(&mut moved, clock, time, interval, &self.noise)?;
        let frame = Frame { origin: &self.settings.origin, anchor: &start.anchor, declination: self.declination };
        let refusing = match held.kind() {
            Kind::Gnss => &mut self.refusing_fixes,
            Kind::Magnetometer => &mut self.refusing_fields,
            Kind::Barometer => &mut None,
        };
        let refusal = match corrections::put_in(&mut moved, held, &frame, &self.sensors) {
            Ok(()) => {
                *refusing = None;
                (start.filter, self.clock) = (moved, Some(time));
                return Ok(None);
            }
            Err(refusal) => format!("{refusal:?}"),
        };
        let since = *refusing.get_or_insert(time);
        if time - since < self.settings.lost_after {
            return Err(refusal);
        }
        let note = match held {
            Reading::Gnss(fix) => {
                corrections::take_fix(&mut moved, fix, &self.settings.origin, &self.sensors)?;
                "it takes the fix for where it is and how it moves"
            }
            Reading::Magnetometer(field) => {
                corrections::take_heading(&mut moved, field, self.declination, self.settings.heading_deviation)?;
                "it takes the compass's heading for its own"
            }
            Reading::Barometer(_) => return Err(refusal),
        };
        *refusing = None;
        (start.filter, self.clock) = (moved, Some(time));
        Ok(Some(format!("every {kind:?} reading since {since} s was refused, to {time} s: {note}", kind = held.kind())))
    }

    /// Move on to the IMU reading's time: once located, predict to it. A prediction the filter
    /// cannot make starts the estimator again, and says why.
    fn move_to(&mut self, time: f64, interval: &Interval) -> Result<(), String> {
        let clock = self.clock.unwrap_or(time);
        self.clock = Some(time);
        if let Phase::Located(start) = &mut self.phase
            && let Err(problem) = advance(&mut start.filter, clock, time, interval, &self.noise)
        {
            self.start_again();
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

/// Predict `filter` from `from` to `to`, within `interval`: the reading before it held up to
/// where the gap ends, and the reading itself after, each in steps no longer than the usual
/// interval.
fn advance(filter: &mut Filter, from: f64, to: f64, interval: &Interval, noise: &ProcessNoise) -> Result<(), String> {
    let split = interval.gap_ends.clamp(from, to);
    for (start, end, reading) in [(from, split, &interval.before), (split, to, &interval.reading)] {
        if end <= start {
            continue;
        }
        let steps = if interval.usual > 0.0 { ((end - start) / interval.usual - 1e-6).ceil().max(1.0) } else { 1.0 };
        for _ in 0..steps as usize {
            filter.predict(reading, (end - start) / steps, noise)?;
        }
    }
    Ok(())
}
