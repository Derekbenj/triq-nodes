//! How an estimator finds itself: what it gathers while it starts, and the filter and the
//! barometer's anchor it starts from.
//!
//! The vehicle may be moving, turning and climbing when it starts. Every mean it starts from is
//! over one window of time, from a fix to the first fix after the window has its pressures, so
//! that each tells of the same motion. Where it is and how it moves come from the newest fix,
//! carried to the start's time by the fix's velocity. Its attitude comes from two pairs of
//! vectors, each known in the body's axes and in the world's, by TRIAD: the specific force, which
//! the accelerometer reads in the body and the fixes' change of velocity, less gravity, gives in
//! the world; and the magnetic field, which the magnetometer reads and the earth's model gives.
//! Each body reading is first turned into the body's axes at the start, by what the gyroscope says
//! the body turned since it, so that the means of a turning body are of its axes at the start.
//! Its gyroscope's bias is taken to be zero, since a gyroscope's mean reading is its bias only if
//! the vehicle is not turning. Its covariance is what the noise of every reading it was made
//! from, and the bias, make of it.
use crate::filter::{Considered, Filter};
use crate::gap::Usual;
use crate::measurements::PressureAnchor;
use crate::model::{
    ANGLES, BAROMETER_ERROR, Covariance, Down, GYRO_BIAS, ImuReading, PITCH_LIMIT, POSITION, RECEIVER_ERROR, STATES,
    State, VELOCITY, angles, euler_rates,
};
use crate::readings::Reading;
use nalgebra::{Matrix2, Matrix3, Rotation3, SMatrix, SVector, Vector3};
use triq_models::earth::{self, GRAVITY, Origin, Place};

/// How far short of the filter's pitch limit a start must be: one at the limit would be taken past
/// it by the rounding of its first step, start again and do it again, and one just short of it by
/// a vehicle that pitched a little more. 5° is a pitch rate's worth at the limit for a tenth of a
/// second at 1 rad/s.
pub const START_PITCH_MARGIN: f64 = 5.0 * std::f64::consts::PI / 180.0;

/// What a start needs, and how noisy what it starts from is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StartSettings<'a> {
    /// What the estimator has its down from.
    pub down: Down,
    pub origin: &'a Origin,
    /// How many pressures it averages, at least.
    pub pressure_readings: u32,
    /// Radians, positive east of north.
    pub declination: f64,
    /// The earth's field at the origin, north, east and down, in tesla, turned to `declination`.
    pub field: Vector3<f64>,
    /// The deviation of a fix's own white noise on north and east, in metres.
    pub gnss_position: f64,
    /// The steady deviation of the receiver's slow error down, in metres: what the altitude the
    /// barometer is anchored at is off by.
    pub gnss_vertical: f64,
    /// The deviation of a fix's velocity north, east and down, in m/s.
    pub gnss_velocity: [f64; 3],
    /// The deviation of a pressure, in pascals.
    pub barometer: f64,
    /// How fast the barometer's bias walks, in Pa per √s.
    pub barometer_walk: f64,
    /// The accelerometer's white noise, in m/s² per √Hz, and the gyroscope's, in rad/s per √Hz.
    pub accelerometer: f64,
    pub gyroscope: f64,
    /// The deviation of the accelerometer's bias on each axis, in m/s².
    pub accelerometer_bias: f64,
    /// The deviation of a field on each of the magnetometer's axes, in tesla.
    pub magnetometer: f64,
    /// The deviation of the gyroscope's bias about each axis, in rad/s.
    pub bias: f64,
}

/// The filter an estimator starts with, and where its barometer is calibrated.
#[derive(Debug, Clone, PartialEq)]
pub struct Start {
    pub filter: Filter,
    pub anchor: PressureAnchor,
}

/// A fix as a start takes it.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Fix {
    time: f64,
    /// Metres from the origin.
    north: f64,
    east: f64,
    /// Metres above sea level.
    altitude: f64,
    /// North, east and down, in m/s.
    velocity: Vector3<f64>,
}

/// What an estimator gathers while it starts.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Starting {
    /// The time of the last IMU reading, and the time since which the IMU's readings have come
    /// without a gap: a window begins only at a fix they cover.
    last_imu: Option<f64>,
    unbroken: Option<f64>,
    /// The latest pressure and field, each with its time: a window that begins at a fix of their
    /// time has them, since ROScopter's order puts them in before the fix of their time.
    latest_pressure: Option<(f64, f64)>,
    latest_field: Option<(f64, Vector3<f64>)>,
    window: Option<Window>,
    /// A fix has been taken since the last IMU reading: a start is made at the IMU reading after
    /// a fix, so that the fix it ends with is no more than one IMU reading old.
    fresh: bool,
}

/// The readings of one window of time: from a fix, once every kind of reading has been heard, to
/// the first fix after the window has its pressures. Each with its time.
#[derive(Debug, Clone, PartialEq)]
struct Window {
    /// The first where the window begins, and the newest last.
    fixes: Vec<Fix>,
    pressures: Vec<(f64, f64)>,
    /// The IMU readings after the first fix: each is the mean over the time since the one before.
    imu: Vec<(f64, ImuReading)>,
    fields: Vec<(f64, Vector3<f64>)>,
}

impl Starting {
    /// Hear an IMU reading of `time`, with the IMU's `usual` interval before it. A gap since the
    /// one before ends the window: its means would miss what the gap held, and they begin again at
    /// the next fix after the reading, which covers the usual interval alone.
    pub fn imu(&mut self, time: f64, reading: &ImuReading, usual: &Usual) {
        if let (Some(last), Some(interval)) = (self.last_imu, usual.interval())
            && usual.gap(time - last)
        {
            (self.window, self.unbroken) = (None, Some(time - interval));
        }
        self.last_imu = Some(time);
        self.unbroken.get_or_insert(time);
        if let Some(window) = &mut self.window {
            window.imu.push((time, *reading));
        }
    }

    /// Add a reading to what it gathers. A fix that is no place from the origin, or is above the
    /// standard air, is refused, and says why. A window begins with the first fix once every kind
    /// of reading has been heard, if the IMU's readings since it come without a gap; it has the
    /// pressure and the field of its fix's time, which come before it.
    pub fn take(&mut self, reading: &Reading, origin: &Origin) -> Result<(), String> {
        match reading {
            Reading::Gnss(fix) => {
                let place = Place { latitude: fix.latitude, longitude: fix.longitude, altitude: fix.altitude };
                let position = origin.position(place)?;
                earth::air(fix.altitude)?;
                let velocity = Vector3::from(fix.velocity);
                let fix = Fix { time: fix.time, north: position.x, east: position.y, altitude: fix.altitude, velocity };
                self.fresh = true;
                let covered = self.unbroken.is_some_and(|unbroken| fix.time >= unbroken);
                match (&mut self.window, covered, self.latest_pressure, self.latest_field) {
                    (Some(window), ..) => window.fixes.push(fix),
                    (None, true, Some(pressure), Some(field)) => {
                        let window = Window { pressures: vec![pressure], fields: vec![field], ..Window::from(fix) };
                        self.window = Some(window.since(fix.time));
                    }
                    (None, ..) => {}
                }
            }
            Reading::Barometer(barometer) => {
                let pressure = (barometer.time, barometer.pressure);
                self.latest_pressure = Some(pressure);
                if let Some(window) = &mut self.window {
                    window.pressures.push(pressure);
                }
            }
            Reading::Magnetometer(magnetometer) => {
                let field = (magnetometer.time, Vector3::from(magnetometer.field));
                self.latest_field = Some(field);
                if let Some(window) = &mut self.window {
                    window.fields.push(field);
                }
            }
        }
        Ok(())
    }

    /// The start at the IMU reading of `time`, if the window ends with a fix taken since the IMU
    /// reading before: its first fix after it has its pressures. A window ends whether it makes a
    /// start or not; when it makes none, it says why, and its means begin again from that fix.
    pub fn found(&mut self, time: f64, settings: &StartSettings) -> Result<Option<Start>, String> {
        let fresh = std::mem::take(&mut self.fresh);
        let Some(window) = &self.window else { return Ok(None) };
        let pressures = settings.pressure_readings as usize;
        let enough = window.pressures.len() >= pressures && window.fixes.len() >= 2;
        if !fresh || !enough || window.imu.is_empty() || window.fields.is_empty() {
            return Ok(None);
        }
        let newest = window.fixes[window.fixes.len() - 1];
        let start = window.start(time, settings);
        self.window = start.is_err().then(|| window.since(newest.time));
        start.map(Some)
    }
}

impl From<Fix> for Window {
    fn from(fix: Fix) -> Self {
        Self { fixes: vec![fix], pressures: Vec::new(), imu: Vec::new(), fields: Vec::new() }
    }
}

impl Window {
    /// A window of this one's readings from `time` on, to begin again from its fix of that time:
    /// the pressures and fields of that time and after, and the IMU readings after.
    fn since(&self, time: f64) -> Self {
        fn from<T: Copy>(readings: &[(f64, T)], time: f64) -> Vec<(f64, T)> {
            readings.iter().filter(|(at, _)| *at >= time).copied().collect()
        }
        Self {
            fixes: self.fixes.iter().filter(|fix| fix.time >= time).copied().collect(),
            pressures: from(&self.pressures, time),
            imu: self.imu.iter().filter(|(at, _)| *at > time).copied().collect(),
            fields: from(&self.fields, time),
        }
    }

    /// The start at `time`, from this window's readings.
    ///
    /// - North and east are the newest fix's, carried to `time` by its velocity, and the velocity
    ///   is the fix's, turned into the body's axes.
    /// - The attitude is TRIAD's (Black, 1964), from the IMU's mean specific force and the mean
    ///   field, each reading turned into the body's axes at `time`, against the fixes' change of
    ///   velocity over the window, less gravity, and the earth's field. The specific force is the
    ///   more precise, and is matched exactly; the field gives the turn about it.
    /// - Down is the fixes' mean down, carried to `time` by a line fitted to their velocities
    ///   down, and the barometer is anchored at its mean pressure, at the fixes' mean down carried
    ///   to the pressures' times.
    /// - The bias is zero.
    ///
    /// A window that ran more than twice as long as its pressures and its first two fixes needed
    /// makes no start, since a sensor stalled in it; nor does one that falls with less than half a
    /// g of specific force, which gives no tilt; nor a field along the specific force, which gives
    /// no heading; nor a pitch within [`START_PITCH_MARGIN`] of the filter's limit.
    fn start(&self, time: f64, settings: &StartSettings) -> Result<Start, String> {
        let (first, newest) = (self.fixes[0], self.fixes[self.fixes.len() - 1]);
        let span = newest.time - first.time;
        let pressures_needed = self.pressures[settings.pressure_readings as usize - 1].0 - first.time;
        let needed = pressures_needed.max(self.fixes[1].time - first.time);
        if span > 2.0 * needed {
            return Err(format!(
                "its means ran from {} s to {} s, more than twice the {needed} s its pressures and fixes needed: \
                 they begin again",
                first.time, newest.time
            ));
        }
        let (body_force, field, imu_span) = self.turned(first.time, time);
        let world_force = (newest.velocity - first.velocity) / span - Vector3::new(0.0, 0.0, GRAVITY);
        let least = body_force.norm().min(world_force.norm());
        if least.is_nan() || least < GRAVITY / 2.0 {
            return Err(format!(
                "the mean specific force is {least} m/s², less than half a g: falling, it gives no tilt"
            ));
        }
        let attitude = triad((&body_force, &field), (&world_force, &settings.field))?;
        let angles = angles(&attitude);
        let most = PITCH_LIMIT - START_PITCH_MARGIN;
        if angles.y.abs() > most {
            return Err(format!(
                "its pitch is {:.1}°, within {:.0}° of the filter's limit of {:.0}°: it starts only at a pitch of \
                 {:.0}° or less, and waits",
                angles.y.to_degrees(),
                START_PITCH_MARGIN.to_degrees(),
                PITCH_LIMIT.to_degrees(),
                most.to_degrees()
            ));
        }
        let velocity = newest.velocity;
        let along = attitude.transpose() * velocity;
        let late = time - newest.time;
        let (anchor, down, [from_barometers, from_receivers]) = self.anchor(time, settings)?;
        let state = State::from_iterator(
            [newest.north + velocity.x * late, newest.east + velocity.y * late, down]
                .into_iter()
                .chain(along.iter().copied())
                .chain(angles.iter().copied())
                .chain([0.0; 3])
                .chain([0.0; 2]),
        );
        let fields = self.fields.len();
        let errors = Errors { span, imu_span, late, down: from_barometers, carried: from_receivers, fields };
        let (covariance, by_force) = errors.covariance(&attitude, &along, &body_force, &field, settings);
        // The accelerometer's bias is in the mean specific force it started from.
        let bias = Considered::new(Matrix3::identity() * settings.accelerometer_bias.powi(2), by_force);
        Ok(Start { filter: Filter::considering(state, covariance, bias)?, anchor })
    }

    /// The IMU's mean specific force and the mean field over the window, from `from` to `time`,
    /// each reading turned into the body's axes at `time` by what the gyroscope says the body
    /// turned from the reading to then; and the time the IMU's readings span.
    ///
    /// An IMU reading is the mean over the time since the one before, along the axes the body had
    /// half way through it. A field is read at its time. Over a time in which the body turns at ω,
    /// its axes at the end are its axes at the start turned by ω·dt, and a vector fixed in the
    /// world is, in them, the vector turned back by that.
    fn turned(&self, from: f64, time: f64) -> (Vector3<f64>, Vector3<f64>, f64) {
        let back = |reading: &ImuReading, seconds: f64| Rotation3::from_scaled_axis(-reading.rates * seconds);
        // Newest first: how the axes at the end of each reading's interval turn into the axes at
        // `time`, and where the interval begins.
        let mut turn = Rotation3::identity();
        let mut intervals = Vec::with_capacity(self.imu.len());
        for (index, (end, reading)) in self.imu.iter().enumerate().rev() {
            let begins = if index == 0 { from } else { self.imu[index - 1].0 };
            intervals.push((begins, *end, *reading, turn));
            turn *= back(reading, end - begins);
        }
        let mut force = Vector3::zeros();
        for (begins, end, reading, turn) in &intervals {
            force += turn * back(reading, (end - begins) / 2.0) * reading.specific_force * (end - begins);
        }
        let mut field = Vector3::zeros();
        for (at, reading) in &self.fields {
            // The interval the field was read in; one read where the window begins is at the
            // start of the oldest.
            let turned = match intervals.iter().find(|(begins, end, _, _)| begins < at && at <= end) {
                Some((_, end, imu, turn)) => turn * back(imu, end - at),
                None => turn,
            };
            field += turned * reading;
        }
        let span = time - from;
        (force / span, field / self.fields.len() as f64, span)
    }

    /// The barometer's anchor, the start's down at `time`, and the variance of that down against
    /// the barometer's account of it.
    ///
    /// The fixes give down at their times as the origin's altitude less theirs, and its rate as
    /// their velocity down. A line fitted to the velocities, c + a·(t − t̄) about their mean time,
    /// carries their mean down to any time t: by c·(t − t̄) + a·((t − t̄)² − v)/2, v the variance of
    /// their times, which is right for a vehicle that climbs at a steady acceleration. The mean
    /// pressure is that of the barometer at its pressures' mean down; the start's down is the
    /// fixes' carried to `time`. A pressure is taken where the standard air's slope there says.
    ///
    /// The barometer's account of down is off from the truth by what the fixes' altitude is off by,
    /// the receiver's slow error, and by the mean pressure's noise, σ/√N over the slope: 4 Pa/√101
    /// is 0.038 m at the default origin. The start's down is off from that account by the mean
    /// pressure's noise and the walk since, which the account has and the start does not, and by
    /// the fitted line's errors carrying it from the pressures to `time`, of the fixes' velocity
    /// noise: σ²/n in c, and σ²/Σ(t − t̄)² in a.
    ///
    /// The start's down is off from the receiver's account of down at `time` by the fitted line's
    /// errors carrying the fixes' mean down there, and by the mean of the fixes' own noise.
    fn anchor(&self, time: f64, settings: &StartSettings) -> Result<(PressureAnchor, f64, [f64; 2]), String> {
        let fixes = self.fixes.len() as f64;
        let fix_time = self.fixes.iter().map(|fix| fix.time).sum::<f64>() / fixes;
        let spread = self.fixes.iter().map(|fix| (fix.time - fix_time).powi(2)).sum::<f64>();
        let climb = self.fixes.iter().map(|fix| fix.velocity.z).sum::<f64>() / fixes;
        let steepening =
            self.fixes.iter().map(|fix| (fix.time - fix_time) * (fix.velocity.z - climb)).sum::<f64>() / spread;
        // How far the mean down at some times is from the fixes' mean down, for times whose mean is
        // `time` and the mean of whose squares from the fixes' mean time is `square`.
        let carried = |time: f64, square: f64| climb * (time - fix_time) + steepening * (square - spread / fixes) / 2.0;
        let fixes_down = settings.origin.altitude - self.fixes.iter().map(|fix| fix.altitude).sum::<f64>() / fixes;
        let count = self.pressures.len() as f64;
        let pressure_time = self.pressures.iter().map(|(time, _)| time).sum::<f64>() / count;
        let pressure_square = self.pressures.iter().map(|(time, _)| (time - fix_time).powi(2)).sum::<f64>() / count;
        let anchored = fixes_down + carried(pressure_time, pressure_square);
        let slope = earth::air(settings.origin.altitude - anchored)?.pressure_slope;
        let mean_pressure = (settings.barometer / (count.sqrt() * slope)).powi(2);
        let (first, last) = (self.pressures[0].0, self.pressures[self.pressures.len() - 1].0);
        let anchor = PressureAnchor {
            pressure: self.pressures.iter().map(|(_, pressure)| pressure).sum::<f64>() / count,
            down: anchored,
            slope,
            time: last - (last - first) / 3.0,
            variance: settings.gnss_vertical.powi(2) + mean_pressure,
        };
        let down = fixes_down + carried(time, (time - fix_time).powi(2));
        let vertical = settings.gnss_velocity[2];
        let line = (time - pressure_time).powi(2) / fixes
            + (((time - fix_time).powi(2) - pressure_square) / 2.0).powi(2) / spread;
        let walked = (settings.barometer_walk / slope).powi(2) * (time - anchor.time);
        let carried =
            (time - fix_time).powi(2) / fixes + (((time - fix_time).powi(2) - spread / fixes) / 2.0).powi(2) / spread;
        let from_receivers = vertical * vertical * carried + settings.gnss_position.powi(2) / fixes;
        Ok((anchor, down, [mean_pressure + walked + vertical * vertical * line, from_receivers]))
    }
}

/// What a start's errors come from, beside its settings' noises.
struct Errors {
    /// Seconds from the window's first fix to its newest, and to the start.
    span: f64,
    imu_span: f64,
    /// Seconds from the newest fix to the start.
    late: f64,
    /// The variance of down against the barometer's account, and against the receiver's, in m².
    down: f64,
    carried: f64,
    /// How many fields the window has.
    fields: usize,
}

/// The errors a start is made of, each independent of the rest, at their places among them.
type Sources = SVector<f64, SOURCES>;

/// The newest fix's north and east, two.
const FIX_POSITION: usize = 0;
/// Down's, against the barometer's account.
const DOWN: usize = 2;
/// The newest fix's velocity north, east and down, and the first's.
const NEWEST_VELOCITY: usize = 3;
const FIRST_VELOCITY: usize = 6;
/// The body's mean specific force's, on its three axes: the accelerometer's noise, and its bias.
const MEAN_FORCE: usize = 9;
/// The mean field's, on the magnetometer's three axes.
const MEAN_FIELD: usize = 12;
/// The gyroscope's bias about each axis.
const BIAS: usize = 15;
/// What the gyroscope's white noise turned the readings by, about each axis.
const TURNING: usize = 18;
/// The receiver's slow error down, where its altitude is read on; and what the start's down is off
/// from the receiver's account by.
const RECEIVER_DOWN: usize = 21;
const CARRIED: usize = 22;
const SOURCES: usize = 23;

impl Errors {
    /// The covariance of the start, J·E·Jᵀ, for E the variances of the errors it is made of and J
    /// how its state follows each, at the `attitude` with the body's velocity `along`, from the
    /// body's mean specific force `force` and mean field `field`; and how it follows an error in
    /// the mean specific force, as the accelerometer's bias is.
    ///
    /// The attitude's error, as a turn of the body's axes, R̂ = R·exp([δθ]×), is TRIAD's for errors
    /// Δ in the specific force, the world's turned into the body's axes less the body's, and in the
    /// field (see [`triad_slopes`]); the bias's, which turns the readings by b times their age, b·T/2
    /// on the whole over the window; and what the gyroscope's white noise turned them by, of
    /// variance N²·T/3 a side, the mean of a walk over T. Δ has the fixes' velocity noises over
    /// the window's span, for the newest's and the first's change of velocity, and the IMU's noise
    /// over its span, N²/T. The angles follow δθ as S·δθ; the body's velocity, Rᵀ·v, as
    /// Rᵀ·δv + [v]×·δθ, so it goes with the tilt through the newest fix's velocity, which both are
    /// made of.
    fn covariance(
        &self,
        attitude: &Matrix3<f64>,
        along: &Vector3<f64>,
        force: &Vector3<f64>,
        field: &Vector3<f64>,
        settings: &StartSettings,
    ) -> (Covariance, SMatrix<f64, STATES, 3>) {
        let [north, east, vertical] = settings.gnss_velocity.map(|deviation| deviation * deviation);
        let fix_velocity = Vector3::new(north, east, vertical);
        let imu = settings.accelerometer.powi(2) / self.imu_span;
        let turning = settings.gyroscope.powi(2) * self.imu_span / 3.0;
        let mut variances = Sources::zeros();
        variances.fixed_rows_mut::<2>(FIX_POSITION).fill(settings.gnss_position.powi(2));
        variances[DOWN] = self.down;
        variances.fixed_rows_mut::<3>(NEWEST_VELOCITY).copy_from(&fix_velocity);
        variances.fixed_rows_mut::<3>(FIRST_VELOCITY).copy_from(&fix_velocity);
        variances.fixed_rows_mut::<3>(MEAN_FORCE).fill(imu);
        variances.fixed_rows_mut::<3>(MEAN_FIELD).fill(settings.magnetometer.powi(2) / self.fields as f64);
        variances.fixed_rows_mut::<3>(BIAS).fill(settings.bias.powi(2));
        variances.fixed_rows_mut::<3>(TURNING).fill(turning);
        let (by_force, by_field) = triad_slopes(force, field);
        let to_body = attitude.transpose() / self.span;
        // How the turn δθ follows each source.
        let mut turn = SMatrix::<f64, 3, SOURCES>::zeros();
        turn.fixed_view_mut::<3, 3>(0, NEWEST_VELOCITY).copy_from(&(by_force * to_body));
        turn.fixed_view_mut::<3, 3>(0, FIRST_VELOCITY).copy_from(&(-by_force * to_body));
        turn.fixed_view_mut::<3, 3>(0, MEAN_FORCE).copy_from(&-by_force);
        turn.fixed_view_mut::<3, 3>(0, MEAN_FIELD).copy_from(&by_field);
        turn.fixed_view_mut::<3, 3>(0, BIAS).copy_from(&(-Matrix3::identity() * self.imu_span / 2.0));
        turn.fixed_view_mut::<3, 3>(0, TURNING).copy_from(&Matrix3::identity());
        let mut follows = SMatrix::<f64, STATES, SOURCES>::zeros();
        follows.fixed_view_mut::<2, 2>(POSITION, FIX_POSITION).copy_from(&Matrix2::identity());
        follows.fixed_view_mut::<2, 2>(POSITION, NEWEST_VELOCITY).copy_from(&(Matrix2::identity() * self.late));
        match settings.down {
            // Down is the barometer's account, and the two slow errors are not used: each starts at
            // nothing, as sure as a filter may be.
            Down::Barometer => {
                follows[(POSITION + 2, DOWN)] = 1.0;
                (variances[RECEIVER_DOWN], variances[CARRIED]) = (1e-12, 1e-12);
                (follows[(BAROMETER_ERROR, RECEIVER_DOWN)], follows[(RECEIVER_ERROR, CARRIED)]) = (1.0, 1.0);
            }
            // Down is the truth. The start's down is the receiver's account of it: off by all of
            // the receiver's slow error, which is taken for nothing, and by what the fixes' own
            // noise and the line that carries them to the start make of it. The barometer's account
            // is `down` from the start's down, so its error, taken for nothing too, is off by all
            // that the start's down is, the other way, and by that.
            Down::Both => {
                variances[RECEIVER_DOWN] = settings.gnss_vertical.powi(2);
                variances[CARRIED] = self.carried;
                for (state, by) in [(POSITION + 2, 1.0), (BAROMETER_ERROR, -1.0)] {
                    (follows[(state, RECEIVER_DOWN)], follows[(state, CARRIED)]) = (by, by);
                }
                follows[(RECEIVER_ERROR, RECEIVER_DOWN)] = -1.0;
                follows[(BAROMETER_ERROR, DOWN)] = 1.0;
            }
        }
        let mut velocity = along.cross_matrix() * turn;
        let mut by_fix = velocity.fixed_view_mut::<3, 3>(0, NEWEST_VELOCITY);
        by_fix += attitude.transpose();
        follows.fixed_view_mut::<3, SOURCES>(VELOCITY, 0).copy_from(&velocity);
        follows.fixed_view_mut::<3, SOURCES>(ANGLES, 0).copy_from(&(euler_rates(&angles(attitude)) * turn));
        follows.fixed_view_mut::<3, 3>(GYRO_BIAS, BIAS).copy_from(&Matrix3::identity());
        let covariance = follows * SMatrix::<f64, SOURCES, SOURCES>::from_diagonal(&variances) * follows.transpose();
        ((covariance + covariance.transpose()) * 0.5, follows.fixed_columns::<3>(MEAN_FORCE).into_owned())
    }
}

/// The turn from the body's axes to the world's that takes the first of `body` to the first of
/// `world` exactly, and the second as near as it can: TRIAD. Each pair makes a triad of axes, the
/// first along the first vector and the second square to both, and the turn takes one triad to
/// the other. Two vectors along one line, or one of nothing, make no triad.
pub fn triad(
    body: (&Vector3<f64>, &Vector3<f64>),
    world: (&Vector3<f64>, &Vector3<f64>),
) -> Result<Matrix3<f64>, String> {
    let axes = |(first, second): (&Vector3<f64>, &Vector3<f64>)| -> Result<Matrix3<f64>, String> {
        let across = first.cross(second);
        let length = across.norm();
        if length.is_nan() || length <= 1e-6 * first.norm() * second.norm() {
            return Err(format!("the field {second:?} is along the specific force {first:?}: they give no attitude"));
        }
        let along = first.normalize();
        let across = across.normalize();
        Ok(Matrix3::from_columns(&[along, across, along.cross(&across)]))
    };
    Ok(axes(world)? * axes(body)?.transpose())
}

/// How the attitude TRIAD finds follows small errors in its vectors, with the body's specific
/// force `force` and field `field`: as a turn δθ of the body's axes, R̂ = R·exp([δθ]×), its slope
/// in Δ, the world's specific force's error turned into the body's axes less the body's, Rᵀ·ε_w − ε_b,
/// and its slope in the body field's error ε_m.
///
/// The specific force is matched exactly, so the body's axes turn square to it by f̂ × Δ/|f|. The
/// turn about it is the one that lays the field in the plane of the two: with t the unit vector
/// along f × m and m⊥ the field square to f, it is −((m·f̂)·(t·Δ)/|f| + t·ε_m)/|m⊥|, the first part
/// the tilt's, which the field's dip magnifies, and the second the field's own.
pub fn triad_slopes(force: &Vector3<f64>, field: &Vector3<f64>) -> (Matrix3<f64>, Matrix3<f64>) {
    let along = force.normalize();
    let across = force.cross(field).normalize();
    let square = (field - along * field.dot(&along)).norm();
    let magnitude = force.norm();
    let by_force =
        along.cross_matrix() / magnitude - along * across.transpose() * (field.dot(&along) / (magnitude * square));
    let by_field = -along * across.transpose() / square;
    (by_force, by_field)
}
