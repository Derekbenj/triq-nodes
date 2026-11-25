//! ROScopter's estimator as a plain struct: it finds itself from its first readings, then
//! predicts with each IMU reading and corrects with each fix, pressure and field at the time it
//! was read.
//!
//! It is two kinds of estimator, by what says where down is ([`Down`]). ROScopter's own has its
//! down from the barometer alone, anchored at the receiver's altitude where it starts. The other
//! reads the receiver's altitude all the way, and keeps the slow error of each as a state: its
//! down is the truth as well as the two together know it. Everything else is the same.
//!
//! It runs on the IMU. Readings of the other sensors are held until the IMU reading that reaches
//! their time, and then put in, in time order, each at its own time: the filter predicts to it,
//! corrects, and goes on to the IMU reading's time. At one time the magnetometer goes first, then
//! the barometer, then the fix, as ROScopter has them.
//!
//! An IMU reading is the mean over the time since the one before it. An interval of more than
//! twice the IMU's usual one is a gap, of readings that were never sent, which [`gap`](crate::gap)
//! crosses.
mod node;

pub use node::{GpsHeightNode, RoscopterNode, RoscopterPorts};

use crate::corrections::{self, Frame, SensorNoise};
use crate::filter::Filter;
use crate::gap::{self, Crossing, Usual};
use crate::lockout::LockOut;
use crate::measurements::PressureAnchor;
use crate::model::{
    ANGLES, BAROMETER_ERROR, Down, ImuReading, POSITION, Reported, State, VELOCITY, YAW, rotation, wrapped,
};
use crate::readings::{Held, Reading};
use crate::report;
use crate::settings::Settings;
use crate::starting::{Start, Starting};
use crate::waiting::{Late, Silent};
use nalgebra::Vector3;
use triq_message_types::{Barometer, EstimatorStatus, Gnss, Imu, Magnetometer, Motion, fixes};
use triq_models::earth::Origin;

/// ROScopter's estimator takes the settings every estimator of this filter shares, and has none
/// of its own.
pub type RoscopterSettings = Settings;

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
    /// and why; that it took a fix or a heading as the truth, or anchored its barometer again; that
    /// a sensor's readings all come too late to be put in; or why it cannot find itself, and what
    /// it waits for.
    pub notes: Vec<String>,
}

/// ROScopter's estimator: it handles the time and order of readings, and leaves what each is to
/// the modules it is made of.
#[derive(Debug, Clone)]
pub struct Roscopter {
    /// What it has its down from.
    down: Down,
    settings: RoscopterSettings,
    declination: f64,
    /// The earth's field at the origin, as the declination turns it.
    field: Vector3<f64>,
    sensors: SensorNoise,
    /// The time it has reached, once it has had an IMU reading: of the last, or of a correction
    /// made since.
    clock: Option<f64>,
    /// The last IMU reading, held across a gap, and the seconds it stood for.
    last: Option<(ImuReading, f64)>,
    /// The IMU's usual interval.
    usual: Usual,
    phase: Phase,
    held: Held,
    lockout: LockOut,
    late: Late,
    /// What it has heard while it cannot find itself.
    silent: Silent,
}

#[derive(Debug, Clone)]
enum Phase {
    Starting(Box<Starting>),
    Located(Box<Start>),
}

/// What became of a reading put in.
enum Put {
    /// Gathered by the start, or corrected by.
    In,
    Refused,
    /// The lock-out's way back was taken with it, as the note says.
    Back(String),
}

impl Roscopter {
    /// ROScopter's own: its down is the barometer's account.
    pub fn new(settings: RoscopterSettings) -> Result<Self, String> {
        Self::with_down(Down::Barometer, settings)
    }

    /// The estimator that has its down from `down`.
    pub fn with_down(down: Down, settings: RoscopterSettings) -> Result<Self, String> {
        settings.check()?;
        Ok(Self {
            down,
            declination: settings.declination()?,
            field: settings.field()?,
            sensors: settings.sensors(),
            settings,
            clock: None,
            last: None,
            usual: Usual::default(),
            phase: Phase::Starting(Box::default()),
            held: Held::default(),
            lockout: LockOut::default(),
            late: Late::default(),
            silent: Silent::default(),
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
        self.sensors = settings.sensors();
        self.settings = settings;
        Ok(())
    }

    /// The filter, once it has found itself. Its covariance is of its error against the
    /// receiver's own account of north and east; and of down against the barometer's own account,
    /// or against the truth where it has its down from the receiver too.
    pub fn filter(&self) -> Option<&Filter> {
        self.located().map(|start| &start.filter)
    }

    /// Where its barometer was calibrated, once it has found itself.
    pub fn anchor(&self) -> Option<&PressureAnchor> {
        self.located().map(|start| &start.anchor)
    }

    /// The covariance of its estimate's error against the truth, once it has found itself: the
    /// filter's own, and what the accounts it is measured against are themselves off by at the
    /// time it has reached.
    pub fn covariance(&self) -> Option<Reported> {
        let (start, time) = (self.located()?, self.clock?);
        Some(self.settings.accounts_as(self.down, &start.anchor).covariance(&start.filter, time))
    }

    fn located(&self) -> Option<&Start> {
        match &self.phase {
            Phase::Located(start) => Some(start),
            Phase::Starting(_) => None,
        }
    }

    /// Hear of an IMU reading before stepping to it, as a node that takes several at once does:
    /// see [`Held::heard`].
    pub fn heard(&mut self, imu: &Imu) {
        self.held.heard(imu.time);
    }

    /// Hold a satellite fix for the IMU reading that reaches its time. One without a height,
    /// whose `fix` is not [`fixes::FULL`], is passed over, as ROScopter passes it over.
    pub fn gnss(&mut self, reading: &Gnss) {
        if reading.fix == fixes::FULL {
            self.held.hold(Reading::Gnss(*reading));
        }
    }

    /// Hold a barometer reading for the IMU reading that reaches its time.
    pub fn barometer(&mut self, reading: &Barometer) {
        self.held.hold(Reading::Barometer(*reading));
    }

    /// Hold a magnetometer reading for the IMU reading that reaches its time.
    pub fn magnetometer(&mut self, reading: &Magnetometer) {
        self.held.hold(Reading::Magnetometer(*reading));
    }

    /// Start again: find itself again from the readings of this time on. What it refused stays
    /// counted, and what it holds stays held.
    fn start_again(&mut self) {
        self.phase = Phase::Starting(Box::default());
        self.lockout = LockOut::default();
        self.silent = Silent::default();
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
        let mut interval = None;
        // The time reached before this reading, and from which it is crossed.
        let mut reached = match self.clock {
            Some(clock) if time < clock => {
                *self = Self::new(self.settings.clone())?;
                time
            }
            Some(clock) if gap::longer(time - clock, self.settings.longest_gap) => {
                notes.push(format!(
                    "no IMU reading for {} s, longer than the longest gap of {} s: it starts again",
                    time - clock,
                    self.settings.longest_gap
                ));
                self.start_again();
                time
            }
            Some(clock) => {
                interval = Some(time - clock);
                clock
            }
            None => time,
        };
        if let Phase::Starting(starting) = &mut self.phase {
            starting.imu(time, &reading, &self.usual);
        }
        let crossing = Crossing::new(reached, self.last, &self.usual, time, reading);
        if let Some(interval) = interval {
            self.usual.add(interval);
        }
        for held in self.held.reached(time) {
            let kind = held.kind();
            self.silent.heard(kind, held.time());
            if held.time() < reached {
                self.held.refused.one(kind);
                notes.extend(self.late.late(kind, held.time(), self.settings.lost_after));
                continue;
            }
            self.late.in_time(kind);
            match self.put_in(&held, &mut reached, &crossing) {
                Put::In => {}
                Put::Refused => self.held.refused.one(held.kind()),
                Put::Back(note) => notes.push(note),
            }
        }
        notes.extend(self.move_to(reached, time, &crossing).err());
        (self.clock, self.last) = (Some(time), Some((reading, crossing.span(time))));
        if let Phase::Starting(starting) = &mut self.phase {
            match starting.found(time, &self.settings.start_as(self.down, self.declination, self.field)) {
                Ok(Some(start)) => self.phase = Phase::Located(Box::new(start)),
                Ok(None) => notes.extend(self.silent.waiting(time, self.settings.lost_after)),
                Err(why) => notes.push(format!("it cannot find itself yet: {why}")),
            }
        }
        Ok(Some(self.answer(imu, notes)))
    }

    /// Put in a held reading at its time, no older than the time `reached`: while starting, into
    /// what the start gathers; once located, as a correction, with the filter predicted to the
    /// reading's time, which it then has reached.
    ///
    /// A refused reading leaves the filter as it was: the prediction to its time is kept only with
    /// its correction. When every reading of a kind has been refused for `lost_after`, the
    /// lock-out's way back is taken (see [`lockout`](crate::lockout)), and the note says so.
    fn put_in(&mut self, held: &Reading, reached: &mut f64, crossing: &Crossing) -> Put {
        let time = held.time();
        let start = match &mut self.phase {
            Phase::Starting(starting) => {
                return if starting.take(held, &self.settings.origin).is_ok() { Put::In } else { Put::Refused };
            }
            Phase::Located(start) => start,
        };
        let process = self.settings.process_as(self.down, start.anchor.slope);
        let mut moved = start.filter.clone();
        if crossing.advance(&mut moved, *reached, time, &process).is_err() {
            return Put::Refused;
        }
        let frame = Frame {
            origin: &self.settings.origin,
            anchor: &start.anchor,
            declination: self.declination,
            field: &self.field,
            down: self.down,
        };
        let kind = held.kind();
        if corrections::put_in(&mut moved, held, &frame, &self.sensors).is_ok() {
            self.lockout.taken(kind);
            (start.filter, *reached) = (moved, time);
            return Put::In;
        }
        let Some(since) = self.lockout.refused(held, self.settings.lost_after) else { return Put::Refused };
        let taken = match (held, self.down) {
            (Reading::Gnss(fix), Down::Barometer) => take_fix(&mut moved, fix, &self.settings.origin, &self.sensors),
            (Reading::Gnss(fix), Down::Both) => {
                take_fix_with_altitude(&mut moved, fix, &self.settings.origin, &self.sensors)
            }
            (Reading::Magnetometer(field), _) => {
                take_heading(&mut moved, field, &self.field, self.declination, &self.sensors)
            }
            (Reading::Barometer(_), down) => {
                let pressures = self.lockout.newest_pressures(self.settings.pressure_readings as usize);
                let altitude = self.settings.origin.altitude;
                match down {
                    Down::Barometer => {
                        anchor_again(&mut moved, &mut start.anchor, pressures, time, altitude, &self.sensors)
                    }
                    Down::Both => take_pressures(&mut moved, &start.anchor, pressures, time, altitude, &self.sensors),
                }
            }
        };
        let Ok(note) = taken else { return Put::Refused };
        self.lockout.taken(kind);
        (start.filter, *reached) = (moved, time);
        Put::Back(format!("every {kind:?} reading since {since} s was refused, to {time} s: {note}"))
    }

    /// Move on from the time `reached` to the IMU reading's: once located, predict to it. A
    /// prediction the filter cannot make starts the estimator again, and says why.
    fn move_to(&mut self, reached: f64, time: f64, crossing: &Crossing) -> Result<(), String> {
        if let Phase::Located(start) = &mut self.phase
            && let process = self.settings.process_as(self.down, start.anchor.slope)
            && let Err(problem) = crossing.advance(&mut start.filter, reached, time, &process)
        {
            self.start_again();
            return Err(format!("the filter could not go on to {time} s, and starts again: {problem}"));
        }
        Ok(())
    }

    /// The answer to the IMU reading `imu`: the status, and the estimate once located.
    fn answer(&self, imu: &Imu, notes: Vec<String>) -> Answer {
        let covariance = self.covariance();
        let filter = self.filter();
        let status =
            report::status(imu.time, &self.settings.origin, &self.held.refused, filter.zip(covariance.as_ref()));
        let estimate = filter.map(|filter| report::motion(filter, imu));
        Answer { status, estimate, notes }
    }
}

/// The lock-out's way back for fixes: take `fix` for where the vehicle is and how it moves, and
/// say how far that moved the estimate.
fn take_fix(filter: &mut Filter, fix: &Gnss, origin: &Origin, noise: &SensorNoise) -> Result<String, String> {
    let before = *filter.state();
    corrections::take_fix(filter, fix, origin, noise)?;
    let world = |state: &State| rotation(&state.fixed_rows::<3>(ANGLES).into_owned()) * state.fixed_rows::<3>(VELOCITY);
    let after = filter.state();
    let moved_by = (after.fixed_rows::<2>(POSITION) - before.fixed_rows::<2>(POSITION)).norm();
    let sped_by = (world(after) - world(&before)).norm();
    Ok(format!("it takes the fix for where it is and how it moves, {moved_by:.2} m and {sped_by:.2} m/s away"))
}

/// The same where the receiver's altitude is read too: the fix is taken for how high it is as
/// well, and the note says how far that moved down.
fn take_fix_with_altitude(
    filter: &mut Filter,
    fix: &Gnss,
    origin: &Origin,
    noise: &SensorNoise,
) -> Result<String, String> {
    let before = filter.state()[POSITION + 2];
    let mut taken = filter.clone();
    let note = take_fix(&mut taken, fix, origin, noise)?;
    corrections::take_fix_with_altitude(filter, fix, origin, noise)?;
    let lower = filter.state()[POSITION + 2] - before;
    let way = if lower > 0.0 { "below" } else { "above" };
    Ok(format!("{note}, and for how high it is, {:.2} m {way} where it had itself", lower.abs()))
}

/// The lock-out's way back for fields: take the compass's heading for the yaw, the earth's
/// `field` and the `declination` where it is, and say how far that turned it.
fn take_heading(
    filter: &mut Filter,
    magnetometer: &Magnetometer,
    field: &Vector3<f64>,
    declination: f64,
    noise: &SensorNoise,
) -> Result<String, String> {
    let before = filter.state()[YAW];
    corrections::take_heading(filter, magnetometer, field, declination, noise)?;
    let turned_by = wrapped(filter.state()[YAW] - before);
    Ok(format!("it takes the compass's heading for its own, {turned_by:.3} rad from its yaw"))
}

/// The lock-out's way back for pressures: anchor the barometer again at `pressures`, under an
/// origin `altitude` metres above the sea, and say how far its pressure moved.
fn anchor_again(
    filter: &mut Filter,
    anchor: &mut PressureAnchor,
    pressures: &[(f64, f64)],
    time: f64,
    altitude: f64,
    noise: &SensorNoise,
) -> Result<String, String> {
    let anchored = corrections::anchor_again(filter, anchor, pressures, time, altitude, noise)?;
    let changed = anchored.pressure - anchor.pressure;
    *anchor = anchored;
    Ok(format!("the weather has changed: it anchors the barometer again, {changed:.0} Pa from before"))
}

/// The lock-out's way back for pressures where the barometer's error is a state: take that error
/// from `pressures`, and say how far it moved.
fn take_pressures(
    filter: &mut Filter,
    anchor: &PressureAnchor,
    pressures: &[(f64, f64)],
    time: f64,
    altitude: f64,
    noise: &SensorNoise,
) -> Result<String, String> {
    let before = filter.state()[BAROMETER_ERROR];
    corrections::take_pressures(filter, anchor, pressures, time, altitude, noise)?;
    let moved_by = filter.state()[BAROMETER_ERROR] - before;
    Ok(format!(
        "the weather has changed, or its height: it takes what the barometer is off by from its pressures, \
         {moved_by:.2} m from before"
    ))
}
