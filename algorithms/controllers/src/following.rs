//! What every node here does with time: it answers each estimate with `dt` from the estimates'
//! own times, and follows the newest of what it is told until that is stale.
//!
//! An estimate of the same moment as the last, as two sources of one body would send, is passed
//! over. One whose time is not a number is refused. Time that goes back, as when the world
//! starts again, a gap of more than [`LONGEST_STEP`], or nothing to follow, starts the node's
//! loops again.
use triq_message_types::{AttitudeCommand, ControlCommand, Trajectory};

/// The longest step the loops take, in seconds of the estimates' time.
pub(crate) const LONGEST_STEP: f64 = 0.1;

/// What a node is told to follow.
pub(crate) trait Told: Copy {
    /// Whether to follow it at all.
    fn valid(&self) -> bool;
}

impl Told for ControlCommand {
    fn valid(&self) -> bool {
        self.valid
    }
}

impl Told for AttitudeCommand {
    fn valid(&self) -> bool {
        self.valid
    }
}

/// A path manager stops sending when there is nothing to follow: each one it sends is meant.
impl Told for Trajectory {
    fn valid(&self) -> bool {
        true
    }
}

/// The newest of what a node was told, and the time of the last estimate it answered.
pub(crate) struct Following<T> {
    /// Seconds of the estimates' time that what it is told is followed for. 0 follows it until
    /// something newer comes.
    timeout: f64,
    told: Option<Newest<T>>,
    /// The time of the estimate the loops last stepped to, or were started at.
    last: Option<f64>,
}

/// What a node was told, and the time of the first estimate it was taken for.
struct Newest<T> {
    told: T,
    since: Option<f64>,
}

/// What a node is to do with an estimate.
pub(crate) enum Moment<T> {
    /// It is of the same moment as the last: nothing.
    Again,
    /// Its loops start again from it, and it is not answered.
    Start,
    /// Answer it, following `told`, `dt` seconds after the last estimate answered. Once it is
    /// answered, the node says so with [`Following::answered`].
    Step { dt: f64, told: T },
}

impl<T: Told> Following<T> {
    pub(crate) fn new(timeout: f64) -> Self {
        Self { timeout, told: None, last: None }
    }

    pub(crate) fn set_timeout(&mut self, timeout: f64) {
        self.timeout = timeout;
    }

    /// Follow `told` from the next estimate on, in place of anything older.
    pub(crate) fn hear(&mut self, told: T) {
        self.told = Some(Newest { told, since: None });
    }

    /// What to do with an estimate of `time`. A start is taken here; a step only when the node
    /// says it [`answered`](Self::answered), so that a step it refuses changes nothing.
    pub(crate) fn moment(&mut self, time: f64) -> Result<Moment<T>, String> {
        if !time.is_finite() {
            return Err(format!("an estimate's time is {time}: it must be a number"));
        }
        if self.last == Some(time) {
            return Ok(Moment::Again);
        }
        let dt = self.last.map(|last| time - last).filter(|dt| *dt > 0.0 && *dt <= LONGEST_STEP);
        match (dt, self.following(time)) {
            (Some(dt), Some(told)) => Ok(Moment::Step { dt, told }),
            _ => {
                self.last = Some(time);
                Ok(Moment::Start)
            }
        }
    }

    /// The estimate of `time` was answered.
    pub(crate) fn answered(&mut self, time: f64) {
        self.last = Some(time);
    }

    /// What to follow at `time`: the newest, if it is valid and not stale. What is not is let
    /// go of for good: something older than the world's clock, which started again, is stale
    /// for ever, though the clock runs on past when it came.
    fn following(&mut self, time: f64) -> Option<T> {
        let Newest { told, since } = self.told.as_mut()?;
        let age = time - *since.get_or_insert(time);
        let fresh = self.timeout == 0.0 || (0.0..=self.timeout).contains(&age);
        if !(fresh && told.valid()) {
            self.told = None;
            return None;
        }
        Some(*told)
    }
}
