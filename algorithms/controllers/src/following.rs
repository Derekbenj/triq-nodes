//! What every node here does with time, and with what it is told: it answers each estimate with
//! `dt` from the estimates' own times, and follows the newest of what it is told.
//!
//! An end is said, and a failure is a silence. What says the flying is over, a trajectory that has
//! landed or a command that is not valid, is a goodbye, and is said for as long as it is true: the
//! node lets go at once, and while the newest it was told says so, whatever its age, it answers
//! every estimate with a goodbye of its own for whoever follows it, if it has one, and otherwise
//! sends nothing. What stops coming without one has failed with the vehicle in the air. Once it
//! is `timeout` seconds old, counted in the estimates' time from the first estimate after it, the
//! node holds in its place what its arithmetic holds, says so once, and answers every estimate
//! until something new comes. A `timeout` of 0 follows what it is told until something newer
//! comes.
//!
//! A node drives it so: each time it runs, it takes the newest of what it follows waiting for it,
//! if any, and hears it ([`Following::hear`]); then it answers every estimate waiting, in order
//! ([`Following::answer`]), sending what each answer has; and last it says what there is to say,
//! [`Following::take_news`] before any refusal of the answers, as its error.
//!
//! An estimate of the same moment as the last, as two sources of one body would send, is passed
//! over. One whose time is not a number is refused. Time that goes back, as when the world starts
//! again, a gap of more than [`LONGEST_STEP`], or nothing to follow, starts the node's loops again.
//! What it was told before the world started again is let go of for good, neither followed nor
//! held, though the new clock runs on past when it came.
use triq_message_types::{AttitudeCommand, ControlCommand, Motion, Trajectory};

/// The longest step the loops take, in seconds of the estimates' time.
pub(crate) const LONGEST_STEP: f64 = 0.1;

/// What a node is told to follow: a trajectory, or a command.
pub trait Told: Copy {
    /// What it is called, as the node's input is.
    const NAME: &'static str;

    /// Whether it says the flying is over.
    fn goodbye(&self) -> bool;
}

/// The last a path manager sends, once it has landed, says so.
impl Told for Trajectory {
    const NAME: &'static str = "trajectory";

    fn goodbye(&self) -> bool {
        self.landed
    }
}

impl Told for ControlCommand {
    const NAME: &'static str = "command";

    fn goodbye(&self) -> bool {
        !self.valid
    }
}

impl Told for AttitudeCommand {
    const NAME: &'static str = "attitude";

    fn goodbye(&self) -> bool {
        !self.valid
    }
}

/// The arithmetic of a node that follows what it is told.
pub trait Follows {
    /// What it follows.
    type Told: Told;
    /// What it sends.
    type Answer;
    /// What it holds when what it follows stops coming, as the node says it.
    const HOLDS: &'static str;

    /// Clear every loop: what each learned, and its history.
    fn start_again(&mut self);

    /// The answer for a body that moves as `motion` does, `dt` seconds after the last step, to
    /// follow `told`; or why there is none, which changes nothing.
    fn follow(&mut self, motion: &Motion, told: &Self::Told, dt: f64) -> Result<Self::Answer, String>;

    /// What to follow in place of `last`, which stopped coming with no goodbye, for a body that
    /// moves as `motion` does.
    fn hold(&self, motion: &Motion, last: &Self::Told) -> Self::Told;

    /// What it sends, with the estimate's `time`, for each estimate while it is told goodbye: a
    /// goodbye of its own for whoever follows it, or nothing.
    fn farewell(time: f64) -> Option<Self::Answer>;
}

/// A node's arithmetic, the newest of what it was told, and the time of the last estimate it
/// answered.
pub struct Following<A: Follows> {
    arithmetic: A,
    /// Seconds of the estimates' time that what it is told is followed for. 0 follows it until
    /// something newer comes.
    timeout: f64,
    told: Option<Newest<A::Told>>,
    /// The time of the estimate the loops last stepped to, or were started at.
    last: Option<f64>,
    /// That what it followed stopped coming and it holds, until it is said.
    news: Option<String>,
}

/// What a node was told, and the time of the first estimate it was taken for.
struct Newest<T> {
    told: T,
    since: Option<f64>,
    /// It stopped coming, and is held.
    held: bool,
}

/// What a node does at an estimate's moment.
enum Doing<T> {
    Nothing,
    Goodbye,
    Follow(T),
    Hold(T),
}

impl<A: Follows> Following<A> {
    pub fn new(arithmetic: A, timeout: f64) -> Self {
        Self { arithmetic, timeout, told: None, last: None, news: None }
    }

    /// New arithmetic, as new settings make it, and their timeout. Its loops start from nothing;
    /// what it follows and the time stay.
    pub fn set(&mut self, arithmetic: A, timeout: f64) {
        (self.arithmetic, self.timeout) = (arithmetic, timeout);
    }

    /// Follow `told` from the next estimate on, in place of anything older.
    pub fn hear(&mut self, told: A::Told) {
        self.told = Some(Newest { told, since: None, held: false });
    }

    /// What to send for `estimate`, if anything. A step the arithmetic refuses changes nothing
    /// here, and the reason is the error.
    pub fn answer(&mut self, estimate: &Motion) -> Result<Option<A::Answer>, String> {
        let time = estimate.time;
        if !time.is_finite() {
            return Err(format!("an estimate's time is {time}: it must be a number"));
        }
        if self.last == Some(time) {
            return Ok(None);
        }
        let dt = self.last.map(|last| time - last).filter(|dt| *dt > 0.0 && *dt <= LONGEST_STEP);
        let told = match self.doing(time) {
            Doing::Goodbye => {
                self.start_again(time);
                return Ok(A::farewell(time));
            }
            Doing::Nothing => None,
            Doing::Follow(told) => Some(told),
            Doing::Hold(last) => Some(self.arithmetic.hold(estimate, &last)),
        };
        match (dt, told) {
            (Some(dt), Some(told)) => {
                let answer = self.arithmetic.follow(estimate, &told, dt)?;
                self.last = Some(time);
                Ok(Some(answer))
            }
            _ => {
                self.start_again(time);
                Ok(None)
            }
        }
    }

    /// That what it followed stopped coming with no goodbye, and what it holds: said once, when
    /// it began to hold. Taken, it is not said again.
    pub fn take_news(&mut self) -> Option<String> {
        self.news.take()
    }

    fn start_again(&mut self, time: f64) {
        self.arithmetic.start_again();
        self.last = Some(time);
    }

    /// What to do at `time`. A goodbye stays true, whatever its age, until something newer comes.
    /// What came before the world started again is let go of, unless it is followed until
    /// something newer comes.
    fn doing(&mut self, time: f64) -> Doing<A::Told> {
        let Some(newest) = &mut self.told else { return Doing::Nothing };
        let told = newest.told;
        if told.goodbye() {
            return Doing::Goodbye;
        }
        let age = time - *newest.since.get_or_insert(time);
        if self.timeout == 0.0 || (0.0..=self.timeout).contains(&age) {
            return Doing::Follow(told);
        }
        if age < 0.0 {
            self.told = None;
            return Doing::Nothing;
        }
        if !newest.held {
            newest.held = true;
            let (what, timeout, holds) = (<A::Told as Told>::NAME, self.timeout, A::HOLDS);
            self.news = Some(format!(
                "its {what} stopped coming with no goodbye, {timeout} s ago: from {time} s it holds {holds}, \
                 until one comes again"
            ));
        }
        Doing::Hold(told)
    }
}
