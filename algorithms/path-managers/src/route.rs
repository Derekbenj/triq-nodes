//! The route a path manager flies: from a mission and what it is told to do, to where the vehicle
//! should be at each moment of the estimates' time.
//!
//! It is always on its way to a goal, or staying at one: the height it takes off to, a waypoint,
//! where it was told to hold, above where it started, or the ground. On its way it brakes from
//! what it was sending, which takes no time from rest, and then flies one leg, from where the
//! brake stops. A leg takes the time it takes, and a stay begins the moment its leg ends, whether
//! or not the vehicle has kept up: keeping up is the follower's work. So what it sends goes on by
//! the estimates' time alone, and never jumps in position or velocity. A leg that ends short of its
//! goal heads on for it from where it ends, at rest.
//!
//! A takeoff from where the vehicle stands is the one thing that follows the estimate: while the
//! vehicle has not moved, its takeoff is over where the estimate has it, and no lower ([`Rise`]).
//!
//! A brake keeps the profile and limits of what it brakes out of, so that it always starts from a
//! state they made; the leg after it is planned with the settings of the moment.
//!
//! What it is told is its [`Action`]. A change of action, or a new mission, brakes from the last
//! trajectory it sent, at that trajectory's time.
//!
//! The ground is not a place to hold: it holds and flies no lower than `min_height` above the
//! ground. A mission with a waypoint lower is refused when it is heard; whatever a leg or a stay
//! is planned for lower, as under settings that came after the mission, is planned at that
//! height, and so a hold or a return from lower climbs there first, straight up. A leg ends no
//! lower, and stops there by itself; a brake from it goes on further than its own stop, so where
//! a brake would come down lower, there is none: the leg is let finish, and what it is told is done
//! from its end. Landing is the one way down.
mod node;

pub use node::{ManagerNode, ManagerPorts};

use crate::{Error, Leg, Limits, Pose, Profile, nearest_heading};
use glam::{DQuat, DVec3};
use serde::{Deserialize, Serialize};
use triq_message_types::{Mission, Motion, Navigation, Trajectory, Waypoint, phases};

/// Seconds: an estimate older than the last by this or more is of another world, which started
/// again; one older by less, or of the same time, is passed over. The followers and controllers
/// keep the same rule (`triq-algorithm-controllers`, `src/following.rs`, `ANOTHER_WORLD`).
const ANOTHER_WORLD: f64 = 1.0;

/// The most hand-overs from one step to the next for one estimate. A route behind its timetable
/// by more, as one whose laps take a millisecond after a gap of minutes in the estimates, catches
/// up over the estimates that follow.
const HAND_OVERS: usize = 100_000;

/// What a path manager is told to do: a setting. It says what the route is to be doing; see
/// [`Route::set`] for when each is done. As JSON it is `"fly"`, `"hold"`, `"go_on"`, `"return"` or
/// `"land"`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Action {
    /// Fly the mission: from a hold, a return or a landing, on to the waypoint it was flying to
    /// or staying at, by way of the height it takes off to if it is lower.
    #[default]
    Fly,
    /// Hold where it is, braking first.
    Hold,
    /// Fly the mission, and go on now from a hold at a waypoint or at the height it took off to.
    GoOn,
    /// Return above where it started, at the height it is at, and hold there.
    Return,
    /// Land where it is, and then say it has landed, until told to fly.
    Land,
}

impl Action {
    fn flies(self) -> bool {
        matches!(self, Action::Fly | Action::GoOn)
    }
}

/// A path manager's settings. They are replaced whole: what a message of settings leaves out is
/// its default.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct RouteSettings {
    /// Which kind of leg it flies.
    pub profile: Profile,
    /// What every leg keeps within.
    pub limits: Limits,
    /// What it is told to do.
    pub action: Action,
    /// Metres down of the ground, flat, which it takes off from and lands on.
    pub ground: f64,
    /// Metres above the ground: lower than this, it climbs here first, straight up, and holds.
    pub takeoff_height: f64,
    /// Metres per second: the fastest it climbs there.
    pub takeoff_speed: f64,
    /// Seconds it stays there before it flies on.
    pub takeoff_hold_seconds: f64,
    /// Metres per second: the fastest it comes down when it lands.
    pub landing_speed: f64,
    /// Metres below the ground it comes down to when it lands, so that a vehicle whose estimate of
    /// its height reads up to this much low still comes down to the ground; and where, once it has
    /// landed, it says it is at rest.
    pub landing_depth: f64,
    /// It has landed once its reference has reached the ground and the vehicle has moved slower
    /// than this, in metres per second, for `settle_seconds`.
    pub settle_speed: f64,
    pub settle_seconds: f64,
    /// Metres above the ground: the lowest it holds or flies at. Only a landing goes lower.
    pub min_height: f64,
    /// Metres above the ground the vehicle is when the route first hears of it, if that is known:
    /// none for one that stands on it, or as high as its centre rests; 20 for one put 20 m up.
    /// Given, the route takes the estimate's height to be off by a constant, what makes it this
    /// high there, and measures every height from there: an estimate's height is off by metres
    /// where a vehicle starts, as its receiver's altitude is, and moves far less than that in a
    /// flight. A new value is learned from the next estimate. Not given, the estimate's height
    /// is taken as it is.
    pub start_height: Option<f64>,
    /// Seconds over which it lets go of what it learned where the vehicle started, if it does:
    /// t seconds on it takes the estimate's height to be off by e^(−t/memory) of what it was off
    /// by there. What an estimate's height is off by wanders, and what it was says less of it as
    /// time goes on: whoever estimates it knows how long that takes. Not given, what was learned
    /// is kept for good.
    pub start_memory: Option<f64>,
}

impl Default for RouteSettings {
    fn default() -> Self {
        // flightstack's takeoff (`TakeoffConfig`, `mission.rs:253-262`), and its landing:
        // `landing_speed` (`:205`), 0.5 m below the ground (`:917-925`), settled at 0.1 m/s for a
        // second (`:927-935`, `:1088`). The world's origin is on its ground.
        Self {
            profile: Profile::default(),
            limits: Limits::default(),
            action: Action::default(),
            ground: 0.0,
            takeoff_height: 2.0,
            takeoff_speed: 0.5,
            takeoff_hold_seconds: 1.0,
            landing_speed: 0.4,
            landing_depth: 0.5,
            settle_speed: 0.1,
            settle_seconds: 1.0,
            // Chosen here, as neither reference has one, for clearance: the reference quad's centre
            // rests 0.1 m up, so half a metre is 0.4 m clear of resting, four times the tenth of a
            // metre of noise an estimate of height has. The ground's effect on its rotors there is
            // under 1% of their thrust, as it would be lower too.
            min_height: 0.5,
            start_height: None,
            start_memory: None,
        }
    }
}

impl RouteSettings {
    /// Why these settings make no route, if they do not.
    pub fn check(&self) -> Result<(), String> {
        self.profile.check().map_err(|error| error.to_string())?;
        self.limits.check().map_err(|error| error.to_string())?;
        if !self.ground.is_finite() {
            return Err(format!("ground is {}: it must be a finite number", self.ground));
        }
        if let Some(height) = self.start_height.filter(|height| !(height.is_finite() && *height >= 0.0)) {
            return Err(format!("start_height is {height}: it must be 0 or more, or not given"));
        }
        if let Some(memory) = self.start_memory.filter(|memory| !(memory.is_finite() && *memory > 0.0)) {
            return Err(format!("start_memory is {memory} s: it must be more than zero, or not given"));
        }
        let more = [
            ("takeoff_height", self.takeoff_height),
            ("takeoff_speed", self.takeoff_speed),
            ("landing_speed", self.landing_speed),
            ("settle_speed", self.settle_speed),
            ("min_height", self.min_height),
        ];
        if let Some((name, value)) = more.into_iter().find(|(_, value)| !(value.is_finite() && *value > 0.0)) {
            return Err(format!("{name} is {value}: it must be a number more than zero"));
        }
        if self.takeoff_height < self.min_height {
            let (takeoff, least) = (self.takeoff_height, self.min_height);
            return Err(format!("takeoff_height is {takeoff} m: it must be no lower than min_height, {least} m"));
        }
        let some = [
            ("takeoff_hold_seconds", self.takeoff_hold_seconds),
            ("landing_depth", self.landing_depth),
            ("settle_seconds", self.settle_seconds),
        ];
        if let Some((name, value)) = some.into_iter().find(|(_, value)| !(value.is_finite() && *value >= 0.0)) {
            return Err(format!("{name} is {value}: it must be 0 or more"));
        }
        Ok(())
    }
}

/// Why a mission cannot be flown. Its waypoints are numbered from 0.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Refusal {
    /// It has no waypoints.
    Empty,
    /// A number of a waypoint's is not finite.
    NotFinite { waypoint: usize },
    /// A waypoint's speed is zero or less.
    Speed { waypoint: usize, speed: f64 },
    /// A waypoint holds for less than no time.
    Hold { waypoint: usize, seconds: f64 },
    /// The leg to a waypoint cannot be made: from the one before it, or from where the route is.
    Leg { waypoint: usize, error: Error },
    /// It repeats, and would go round in no time: its waypoints are all one place, facing one
    /// way, with no holds.
    NoTime,
    /// A waypoint is `height` metres above the ground, lower than `min_height`, `least`.
    Low { waypoint: usize, height: f64, least: f64 },
}

impl std::fmt::Display for Refusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Refusal::Empty => f.write_str("the mission has no waypoints"),
            Refusal::NotFinite { waypoint } => write!(f, "waypoint {waypoint} has a number that is not finite"),
            Refusal::Speed { waypoint, speed } => {
                write!(f, "waypoint {waypoint}'s speed is {speed}: it must be more than zero")
            }
            Refusal::Hold { waypoint, seconds } => {
                write!(f, "waypoint {waypoint} holds for {seconds} s: it must be 0 or more")
            }
            Refusal::Leg { waypoint, error } => write!(f, "the leg to waypoint {waypoint} cannot be made: {error}"),
            Refusal::NoTime => f.write_str(
                "it repeats, and goes round in no time: its waypoints are all one place, facing one way, with no holds",
            ),
            Refusal::Low { waypoint, height, least } => write!(
                f,
                "waypoint {waypoint} is {height} m above the ground, lower than min_height, {least} m, which it holds \
                 and flies no lower than: to come down, land, with the action \"land\""
            ),
        }
    }
}

impl std::error::Error for Refusal {}

/// The mission a path manager flies, stepped with the estimates it hears.
#[derive(Debug, Clone)]
pub struct Route {
    settings: RouteSettings,
    mission: Heard,
    /// The waypoint of the mission it is flying to or staying at, or flies on to when it is told
    /// to fly again.
    waypoint: usize,
    /// Where it began to send from: where it returns to.
    home: Pose,
    /// What it is doing; none while it is silent, or landed.
    doing: Option<Doing>,
    /// What it sent last. Once it has landed, it is what it says for every estimate, until it sets
    /// off again, and its yaw goes on from there.
    sent: Option<Trajectory>,
    /// The time of the last estimate it took.
    last: Option<f64>,
    /// While it lands: since when the vehicle has been slower than `settle_speed`, its reference
    /// on or below the ground.
    settled: Option<f64>,
    /// Told to land while it was silent: it lands from where the next estimate has the vehicle.
    land: bool,
    /// The takeoff it woke to, while that is the leg it flies.
    rise: Option<Rise>,
    /// How far down of where the vehicle was its estimate had it where it was told how high the
    /// vehicle started, and the estimate's time then: what it takes from every estimate's down,
    /// and adds to what it sends, less what it has let go of since. None until it has learned it,
    /// and while it is told nothing of where it starts.
    reads_low: Option<(f64, f64)>,
}

/// A takeoff from where the vehicle stands when the route wakes.
///
/// An estimate wanders while its vehicle stands on the ground, by a barometer's walk and a
/// receiver's slow error, a tenth of a metre in a second, and a leg that starts as gently as a
/// takeoff's climbs slower than that for its first seconds. Measured from where the estimate was
/// when it began, the takeoff is then under its vehicle, which is asked for less than its weight
/// and stands until the takeoff comes past, its loops meanwhile learning an error the ground holds
/// it to. So while the vehicle has not moved, slower than `settle_speed`, its takeoff is moved to
/// where the estimate has it: over it, and raised to it wherever the leg is lower, so that the
/// vehicle is asked to rise as the leg rises, from where it is. What it is moved by is `off` where
/// the leg starts and less as the leg goes on, nothing where it ends: the takeoff ends where its
/// leg does. Once the vehicle moves, `off` is what it was: but a vehicle that is still again
/// under way, as one whose estimate wandered up past the leg and which was set down again, has
/// its takeoff raised to it again. It stays over where the vehicle first moved.
///
/// It is only ever raised, and by no more than the estimate is above the leg, so a vehicle that
/// follows what it is sent exactly is sent the leg as it was planned.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Rise {
    /// The down the takeoff's leg starts at, and the down it ends at.
    start: f64,
    top: f64,
    off: DVec3,
    /// The vehicle has not yet moved.
    stands: bool,
}

impl Rise {
    /// `trajectory`, of the takeoff's leg, as it is for a vehicle that `estimate` has moving so.
    fn carried(&mut self, estimate: &Motion, trajectory: Trajectory, settle_speed: f64) -> Trajectory {
        // How much of its climb the leg has made, and how fast that changes: each as the leg's
        // own down is of the whole climb.
        let climb = self.top - self.start;
        let part = |of: [f64; 3]| if climb == 0.0 { 0.0 } else { of[2] / climb };
        let done = part([0.0, 0.0, trajectory.position[2] - self.start]).clamp(0.0, 1.0);
        let still = DVec3::from(estimate.velocity).length() < settle_speed && done < 1.0;
        self.stands &= still;
        if still {
            // What would put the takeoff where the estimate has the vehicle, now: over it while
            // it has never moved, and no lower than it whenever it is still.
            let to_it = (DVec3::from(estimate.position) - DVec3::from(trajectory.position)) / (1.0 - done);
            if self.stands {
                (self.off.x, self.off.y) = (to_it.x, to_it.y);
            }
            self.off.z = self.off.z.min(to_it.z);
        }
        let moved = |of: [f64; 3], by: f64| (DVec3::from(of) + self.off * by).to_array();
        Trajectory {
            position: moved(trajectory.position, 1.0 - done),
            velocity: moved(trajectory.velocity, -part(trajectory.velocity)),
            acceleration: moved(trajectory.acceleration, -part(trajectory.acceleration)),
            jerk: moved(trajectory.jerk, -part(trajectory.jerk)),
            snap: moved(trajectory.snap, -part(trajectory.snap)),
            ..trajectory
        }
    }
}

/// The mission it has heard, and flies when it is told to fly; none heard yet has no waypoints
/// and no revision.
#[derive(Debug, Clone, Default, PartialEq)]
struct Heard {
    waypoints: Vec<Waypoint>,
    repeat: bool,
    revision: Option<u64>,
}

#[derive(Debug, Clone)]
struct Doing {
    goal: Goal,
    step: Step,
}

/// What it is on its way to or staying at.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Goal {
    /// The height it takes off to, above where it was.
    Takeoff,
    /// The waypoint the mission is at, `Route::waypoint`.
    Waypoint,
    /// Where it was told to hold.
    Here,
    /// Above where it started.
    Home,
    /// Below the ground under it.
    Ground,
    /// Where it was when the way on could not be made, and why.
    Stuck(Error),
}

/// The profile and limits a leg or a brake was planned with: what a brake out of it brakes with.
#[derive(Debug, Clone, Copy)]
struct Planned {
    profile: Profile,
    limits: Limits,
}

#[derive(Debug, Clone)]
enum Step {
    /// Braking from what it was sending, as that was planned, and then on a leg from where the
    /// brake stops, since `began`, in seconds of the estimates' time. A leg is boxed, as it is
    /// large, so that a stay does not take its room. The leg ends at its goal, or, `short`, short of
    /// it: a return from lower than `min_height` climbs first, and a leg let finish ends where it was
    /// going before.
    Going { brake: Box<Leg>, braked: Planned, leg: Box<Leg>, planned: Planned, began: f64, short: bool },
    /// At rest at its goal since `since`.
    Staying { at: Pose, since: f64 },
}

/// What follows a step that ends: a stay where its leg ended, the way on to `goal` from where a leg
/// short of it ended, or a waypoint, from a stay.
enum Next {
    Stay(Pose),
    On { goal: Goal, from: Pose },
    Waypoint { number: usize, from: Pose },
}

/// How it comes to rest before it heads anywhere.
enum Stop {
    /// A brake, planned as what it brakes out of was; boxed, as a leg is large.
    Brake(Box<Leg>, Planned),
    /// None: the leg in flight is let finish, and ends here.
    Finish(Pose),
}

impl Stop {
    /// Where it comes to rest.
    fn rests(&self) -> Pose {
        match self {
            Stop::Brake(brake, _) => brake.finish(),
            Stop::Finish(end) => *end,
        }
    }
}

/// How an estimate's time stands to the last's.
enum Age {
    Later,
    PassedOver,
    AnotherWorld,
}

impl Route {
    /// A route that is silent until it hears a mission.
    pub fn new(settings: RouteSettings) -> Result<Self, String> {
        settings.check()?;
        Ok(Self::silent(settings))
    }

    fn silent(settings: RouteSettings) -> Self {
        Self {
            settings,
            mission: Heard::default(),
            waypoint: 0,
            home: Pose::default(),
            doing: None,
            sent: None,
            last: None,
            settled: None,
            land: false,
            rise: None,
            reads_low: None,
        }
    }

    /// New settings, checked as settings, alone, which replace all of the old: if refused, nothing
    /// changes. Then what it is told is done, from the last trajectory sent and at its time, and
    /// what is planned lower than their `min_height`, but for a landing, is planned again at that
    /// height: a stay there climbs. `hold`, `return` and `land` are done when the action changes to
    /// them; silent, as a path manager made again in the air is, `land` is done from the next
    /// estimate, and `hold` and `return` change nothing. `fly` and `go_on` set off for the mission
    /// from a hold, a return or a landing, and from a hold where the way on could not be made,
    /// where they try again. `go_on` also goes on now from a stay of the mission, every time
    /// settings arrive that say it, even when it was the action before. A new profile or new limits
    /// apply to what is planned after them; the leg being flown goes on as it was.
    pub fn set(&mut self, settings: RouteSettings) -> Result<(), String> {
        settings.check()?;
        let was = self.settings.action;
        let mut next = self.clone();
        // Told anew how high the vehicle is, it learns that from the next estimate.
        if settings.start_height != self.settings.start_height {
            next.reads_low = None;
        }
        next.settings = settings;
        let cannot = |error: Error| format!("{:?} cannot be done from where it is: {error}", settings.action);
        next.act(was).map_err(cannot)?;
        next.lift().map_err(cannot)?;
        *self = next;
        Ok(())
    }

    /// The first waypoint of the mission it is told to fly that is lower than `min_height` above
    /// the ground, as settings that came after the mission may make one; it flies it at that
    /// height. None while it is told to hold, return or land.
    pub fn low(&self) -> Option<Refusal> {
        if !self.settings.action.flies() {
            return None;
        }
        high_enough(&self.mission.waypoints, &self.settings).err()
    }

    /// A mission heard. One that cannot be flown is refused and changes nothing: a waypoint lower
    /// than `min_height` is refused, and each leg from one waypoint to the next, and round to the
    /// first if it repeats, is tried as it would be flown now. One with the revision, the
    /// waypoints and the repeat it already has is that mission again, and changes nothing either.
    /// A new one is flown from its first waypoint: at once, braking from the last trajectory sent,
    /// while it is told to fly; once it has taken off, while it is taking off or holding at the
    /// height it took off to; and when it is told to fly, while it holds, returns, lands or is
    /// silent.
    pub fn hear(&mut self, waypoints: &[Waypoint], mission: Mission) -> Result<(), Refusal> {
        check(waypoints)?;
        high_enough(waypoints, &self.settings)?;
        let heard = Heard { waypoints: waypoints.to_vec(), repeat: mission.repeat, revision: Some(mission.revision) };
        if heard == self.mission {
            return Ok(());
        }
        self.try_legs(&heard)?;
        let mut next = self.clone();
        (next.mission, next.waypoint) = (heard, 0);
        if let (Some(doing), Some(from)) = (&next.doing, next.sent)
            && next.settings.action.flies()
            && doing.goal != Goal::Takeoff
        {
            next.set_off(&from, from.time).map_err(|error| Refusal::Leg { waypoint: 0, error })?;
        }
        *self = next;
        Ok(())
    }

    /// What to send for an estimate: where the vehicle should be and what the route is doing, both
    /// at the estimate's time; nothing before it has flown a mission. Once it has landed it says so,
    /// with `LANDED` and a trajectory that says it has `landed`, at rest where its landing ends,
    /// `landing_depth` under the ground, for every estimate until it is told to fly again; no other
    /// trajectory says so. An estimate whose time,
    /// position, velocity or attitude is not a number is refused. One of the time of the last, or
    /// less than a second before it, is passed over: nothing is sent for it, and nothing changes.
    /// One a second or more before it is of another world, which started again: the route starts
    /// again, silent and with no mission.
    ///
    /// Told how high the vehicle starts, `start_height`, it takes the first estimate's height to be
    /// that, and every estimate's height to be off by as much as that one's was, or by what is left
    /// of that after its `start_memory`: what it sends is for the estimate as it reads, so that
    /// whoever follows it on that estimate is where the route means.
    pub fn step(&mut self, estimate: &Motion) -> Result<Option<(Trajectory, Navigation)>, String> {
        check_estimate(estimate)?;
        match self.age(estimate.time) {
            Age::PassedOver => return Ok(None),
            Age::AnotherWorld => *self = Self::silent(self.settings),
            Age::Later => {}
        }
        self.last = Some(estimate.time);
        let [north, east, down] = estimate.position;
        let low = match self.settings.start_height {
            Some(height) => {
                let learned = (down - (self.settings.ground - height), estimate.time);
                let (low, at) = *self.reads_low.get_or_insert(learned);
                // What it learned says less of the estimate as time goes on.
                self.settings.start_memory.map_or(low, |memory| low * (-(estimate.time - at) / memory).exp())
            }
            None => 0.0,
        };
        let sent = self.answer(&Motion { position: [north, east, down - low], ..*estimate })?;
        Ok(sent.map(|(trajectory, navigation)| {
            let [north, east, down] = trajectory.position;
            (Trajectory { position: [north, east, down + low], ..trajectory }, navigation)
        }))
    }

    /// What to send for an estimate later than the last, its height as the route takes it.
    fn answer(&mut self, estimate: &Motion) -> Result<Option<(Trajectory, Navigation)>, String> {
        let time = estimate.time;
        if self.doing.is_none() && !self.wake(estimate)? {
            return Ok(self.landed(time));
        }
        self.catch_up(time);
        let Some(doing) = &self.doing else { return Ok(None) };
        let mut trajectory = Trajectory { time, ..doing.sample(time).map_err(|error| error.to_string())? };
        match &mut self.rise {
            Some(rise) if matches!(doing.step, Step::Going { .. }) => {
                trajectory = rise.carried(estimate, trajectory, self.settings.settle_speed);
            }
            _ => self.rise = None,
        }
        let mut navigation = Navigation { time, phase: doing.phase(), waypoint: doing.waypoint(self.waypoint) };
        if self.has_landed(estimate, &trajectory) {
            // At rest where its landing ends, under the ground: it says so from now on. Whoever
            // follows it presses a vehicle on the ground onto it, and brings one in the air down, as
            // far as the landing's depth reaches, before it sees for itself that it is down.
            let Trajectory { position: [north, east, _], yaw, .. } = trajectory;
            let position = [north, east, self.settings.ground + self.settings.landing_depth];
            trajectory = Trajectory { time, position, yaw, landed: true, ..Trajectory::default() };
            navigation.phase = phases::LANDED;
            (self.doing, self.settled) = (None, None);
        }
        self.sent = Some(trajectory);
        Ok(Some((trajectory, navigation)))
    }

    /// What it says for an estimate of `time` once it has landed, and has not set off again: that
    /// it has landed, at rest where it did. Nothing before it has flown.
    fn landed(&self, time: f64) -> Option<(Trajectory, Navigation)> {
        let landed = self.sent.filter(|sent| sent.landed)?;
        Some((Trajectory { time, ..landed }, Navigation { time, phase: phases::LANDED, waypoint: -1 }))
    }

    /// Why it holds where it is, if it does because the way on could not be made. Told to fly, it
    /// tries again.
    pub fn stuck(&self) -> Option<Error> {
        match self.doing.as_ref()?.goal {
            Goal::Stuck(error) => Some(error),
            _ => None,
        }
    }

    fn age(&self, time: f64) -> Age {
        match self.last {
            Some(last) if last - time >= ANOTHER_WORLD => Age::AnotherWorld,
            Some(last) if time <= last => Age::PassedOver,
            _ => Age::Later,
        }
    }

    /// Begins to send, from the vehicle as the estimate has it, which is where it returns to: if it
    /// is told to fly and has a mission, setting off for it, and if it was told to land while it was
    /// silent, landing. Whether it began.
    fn wake(&mut self, estimate: &Motion) -> Result<bool, String> {
        let flies = self.settings.action.flies() && !self.mission.waypoints.is_empty();
        if !(flies || self.land) {
            return Ok(false);
        }
        let cannot = |error: Error| format!("it cannot set off from the estimate: {error}");
        let facing = heading(estimate.attitude);
        let yaw = match self.sent {
            Some(last) => nearest_heading(last.yaw, facing).map_err(cannot)?,
            None => facing,
        };
        let (time, position, velocity) = (estimate.time, estimate.position, estimate.velocity);
        let from = Trajectory { time, position, velocity, yaw, ..Trajectory::default() };
        self.home = Pose { position, yaw };
        let began = if flies { self.set_off(&from, time) } else { self.head_for(Goal::Ground, &from, time) };
        began.map_err(cannot)?;
        self.land = false;
        // A takeoff from where the vehicle stands is where the estimate has it, while it stands.
        let stands = DVec3::from(velocity).length() < self.settings.settle_speed;
        if let Some(Doing { goal: Goal::Takeoff, step: Step::Going { brake, leg, .. } }) = &self.doing
            && stands
        {
            let (start, top) = (brake.finish().position[2], leg.finish().position[2]);
            self.rise = Some(Rise { start, top, off: DVec3::ZERO, stands: true });
        }
        Ok(true)
    }

    /// Does what it is now told, having been told `was` before, as `set` says. The arms are
    /// tried in order.
    fn act(&mut self, was: Action) -> Result<(), Error> {
        let told = self.settings.action;
        let (Some(doing), Some(from)) = (&self.doing, self.sent) else {
            // Silent, the next estimate sets off if it is told to fly and has a mission, and lands
            // if it has been told since to land; landed, it stays so until it is told to fly.
            self.land = self.sent.is_none() && told == Action::Land && (was != Action::Land || self.land);
            return Ok(());
        };
        let (goal, staying, at) = (doing.goal, matches!(doing.step, Step::Staying { .. }), from.time);
        match told {
            Action::Hold | Action::Return | Action::Land if told == was => Ok(()),
            Action::Hold => self.head_for(Goal::Here, &from, at),
            Action::Return => self.head_for(Goal::Home, &from, at),
            Action::Land => self.head_for(Goal::Ground, &from, at),
            Action::Fly | Action::GoOn if !was.flies() || matches!(goal, Goal::Stuck(_)) => self.set_off(&from, at),
            Action::GoOn if staying => self.go_on(goal, &from, at),
            Action::Fly | Action::GoOn => Ok(()),
        }
    }

    /// Goes on now from a stay of the mission: from the takeoff's to the waypoint the mission is
    /// at, and from a waypoint's to the next, if there is one.
    fn go_on(&mut self, goal: Goal, from: &Trajectory, at: f64) -> Result<(), Error> {
        let number = match goal {
            Goal::Takeoff => self.waypoint,
            Goal::Waypoint => match self.after(self.waypoint) {
                Some(number) => number,
                None => return Ok(()),
            },
            _ => return Ok(()),
        };
        self.waypoint = number;
        self.head_for(Goal::Waypoint, from, at)
    }

    /// Sets off from `from` for the waypoint the mission is at: lower than the height it takes off
    /// to, by way of that height, straight up.
    fn set_off(&mut self, from: &Trajectory, at: f64) -> Result<(), Error> {
        let stop = self.stop(from, at)?;
        let lower = stop.rests().position[2] > self.settings.ground - self.settings.takeoff_height;
        self.go(if lower { Goal::Takeoff } else { Goal::Waypoint }, stop, at)
    }

    /// Heads from `from` for `goal`, from `at`: it comes to rest, and then a leg from there.
    fn head_for(&mut self, goal: Goal, from: &Trajectory, at: f64) -> Result<(), Error> {
        let stop = self.stop(from, at)?;
        self.go(goal, stop, at)
    }

    /// How it comes to rest from `from`, which was sent at `at`: a brake, planned as what was sent
    /// then was. Where that brake would take it down to lower than `min_height`, and the leg in
    /// flight ends no lower, as every leg but a landing's does, there is none: the leg is let
    /// finish. A brake from a climb, as from a takeoff low, goes up, and is taken.
    fn stop(&self, from: &Trajectory, at: f64) -> Result<Stop, Error> {
        let (braked, ends) = match self.doing.as_ref().map(|doing| &doing.step) {
            Some(Step::Going { brake, braked, leg, planned, began, .. }) => {
                (if at - began < brake.duration() { *braked } else { *planned }, Some(leg.finish()))
            }
            // At rest, or from the estimate before it sent anything.
            _ => (Planned { profile: self.settings.profile, limits: self.settings.limits }, None),
        };
        let brake = Leg::brake(braked.profile, from, braked.limits)?;
        let down = brake.finish().position[2];
        if let Some(end) = ends
            && down > self.least()
            && down > from.position[2]
            && end.position[2] <= self.least()
        {
            return Ok(Stop::Finish(end));
        }
        Ok(Stop::Brake(Box::new(brake), braked))
    }

    /// Heads for `goal` from where it comes to rest, from `at`: on a leg from where a brake stops,
    /// planned with the settings of the moment; or, the leg in flight let finish, from its end.
    fn go(&mut self, goal: Goal, stop: Stop, at: f64) -> Result<(), Error> {
        let (brake, braked) = match stop {
            Stop::Brake(brake, braked) => (brake, braked),
            Stop::Finish(_) => {
                if let Some(Doing { goal: heading, step: Step::Going { short, .. } }) = &mut self.doing {
                    (*heading, *short) = (goal, true);
                }
                return Ok(());
            }
        };
        self.rise = None;
        let start = brake.finish();
        // From lower than min_height, a return climbs there first, straight up, as a hold does.
        let short = goal == Goal::Home && start.position[2] > self.least();
        let (finish, limits) = self.target(if short { Goal::Here } else { goal }, start);
        let profile = self.settings.profile;
        let leg = Leg::new(profile, start, finish, limits)?;
        let (leg, planned) = (Box::new(leg), Planned { profile, limits });
        self.doing = Some(Doing { goal, step: Step::Going { brake, braked, leg, planned, began: at, short } });
        Ok(())
    }

    /// Plans again at `min_height` what is planned lower: where the leg being flown ends, or the
    /// stay, unless it is a landing's. The settings are those of the moment.
    fn lift(&mut self) -> Result<(), Error> {
        let (Some(doing), Some(from)) = (&self.doing, self.sent) else { return Ok(()) };
        let planned = match &doing.step {
            Step::Going { leg, .. } => leg.finish(),
            Step::Staying { at, .. } => *at,
        };
        let goal = doing.goal;
        if goal == Goal::Ground || planned.position[2] <= self.least() {
            return Ok(());
        }
        self.head_for(goal, &from, from.time)
    }

    /// The down of `min_height` above the ground: it holds and flies no lower.
    fn least(&self) -> f64 {
        self.settings.ground - self.settings.min_height
    }

    /// Where a leg to `goal` from `start` ends, and the limits it keeps. Nothing but a landing ends
    /// lower than `min_height`, which a waypoint may be under settings that came after its mission:
    /// from lower, a hold climbs there straight up, as a takeoff does, at no more than its speed.
    fn target(&self, goal: Goal, start: Pose) -> (Pose, Limits) {
        let RouteSettings { limits, ground, .. } = self.settings;
        let [north, east, down] = start.position;
        let slower = |speed: f64| Limits { max_speed: limits.max_speed.min(speed), ..limits };
        let (finish, limits) = match goal {
            Goal::Takeoff => {
                let height = ground - self.settings.takeoff_height;
                (Pose { position: [north, east, height], ..start }, slower(self.settings.takeoff_speed))
            }
            // A route has a mission whenever it heads for a waypoint of one.
            Goal::Waypoint => match self.mission.waypoints.get(self.waypoint) {
                Some(waypoint) => self.toward(waypoint),
                None => (start, limits),
            },
            Goal::Here | Goal::Stuck(_) => (start, slower(self.settings.takeoff_speed)),
            Goal::Home => {
                let [north, east, _] = self.home.position;
                (Pose { position: [north, east, down], yaw: self.home.yaw }, limits)
            }
            Goal::Ground => {
                let below = ground + self.settings.landing_depth;
                return (Pose { position: [north, east, below], ..start }, slower(self.settings.landing_speed));
            }
        };
        let [north, east, down] = finish.position;
        (Pose { position: [north, east, down.min(self.least())], ..finish }, limits)
    }

    /// Where a leg to `waypoint` ends, and the limits it keeps: no faster than its speed.
    fn toward(&self, waypoint: &Waypoint) -> (Pose, Limits) {
        let limits = Limits { max_speed: self.settings.limits.max_speed.min(waypoint.speed), ..self.settings.limits };
        (Pose { position: waypoint.position, yaw: waypoint.yaw }, limits)
    }

    /// Why `heard` cannot be flown as the route would fly it now, if it cannot: a leg from one
    /// waypoint to the next, or round to the first if it repeats, that cannot be made, by the
    /// waypoint it goes to; or a lap that takes no time.
    fn try_legs(&self, heard: &Heard) -> Result<(), Refusal> {
        let waypoints = &heard.waypoints;
        let legs = if heard.repeat { waypoints.len() } else { waypoints.len() - 1 };
        let mut lap = 0.0;
        for number in 0..legs {
            let (from, to) = (&waypoints[number], (number + 1) % waypoints.len());
            let (finish, limits) = self.toward(&waypoints[to]);
            let start = Pose { position: from.position, yaw: from.yaw };
            let leg = Leg::new(self.settings.profile, start, finish, limits)
                .map_err(|error| Refusal::Leg { waypoint: to, error })?;
            lap += leg.duration() + waypoints[to].hold_seconds;
        }
        if heard.repeat && lap == 0.0 && !waypoints.iter().any(|waypoint| waypoint.hold_forever) {
            return Err(Refusal::NoTime);
        }
        Ok(())
    }

    /// Hands over from each step that has ended by `time` to the next, at the moment it ended. If
    /// the way on cannot be made, it holds where it is, stuck, until it is told to fly again.
    fn catch_up(&mut self, time: f64) {
        for _ in 0..HAND_OVERS {
            let Some((end, next)) = self.ends().filter(|(end, _)| *end <= time) else { return };
            match next {
                Next::Stay(at) => {
                    if let Some(doing) = &mut self.doing {
                        doing.step = Step::Staying { at, since: end };
                    }
                }
                Next::On { goal, from } => {
                    if !self.hand_over(goal, from, end) {
                        return;
                    }
                }
                Next::Waypoint { number, from } => {
                    self.waypoint = number;
                    if !self.hand_over(Goal::Waypoint, from, end) {
                        return;
                    }
                }
            }
        }
    }

    /// Heads from `from`, at rest, for `goal`, from `end`: whether it could. If it cannot, it holds
    /// where it is, stuck.
    fn hand_over(&mut self, goal: Goal, from: Pose, end: f64) -> bool {
        let Err(error) = self.head_for(goal, &from.at_rest(), end) else { return true };
        if let Some(doing) = &mut self.doing {
            doing.goal = Goal::Stuck(error);
        }
        false
    }

    /// When the step it is on ends, and what follows it; none for a stay that lasts until it is
    /// told otherwise: where it was told to hold, above where it started, on the ground, where it
    /// is stuck, and at a waypoint that holds until told to go on or has none after it.
    fn ends(&self) -> Option<(f64, Next)> {
        let doing = self.doing.as_ref()?;
        match &doing.step {
            Step::Going { brake, leg, began, short, .. } => {
                let (end, at) = (began + brake.duration() + leg.duration(), leg.finish());
                Some((end, if *short { Next::On { goal: doing.goal, from: at } } else { Next::Stay(at) }))
            }
            Step::Staying { at, since } => {
                let (hold, number) = match doing.goal {
                    Goal::Takeoff => (self.settings.takeoff_hold_seconds, self.waypoint),
                    Goal::Waypoint => {
                        let waypoint = self.mission.waypoints.get(self.waypoint)?;
                        if waypoint.hold_forever {
                            return None;
                        }
                        (waypoint.hold_seconds, self.after(self.waypoint)?)
                    }
                    _ => return None,
                };
                Some((since + hold, Next::Waypoint { number, from: *at }))
            }
        }
    }

    /// The waypoint after waypoint `number`: the next, or after the last the first again if the
    /// mission repeats.
    fn after(&self, number: usize) -> Option<usize> {
        if number + 1 < self.mission.waypoints.len() { Some(number + 1) } else { self.mission.repeat.then_some(0) }
    }

    /// Whether it has landed: landing, with its reference, `trajectory`, on or below the ground,
    /// and the vehicle slower than `settle_speed`, for `settle_seconds` since it was first so. A
    /// vehicle that hovers, as one whose follower has failed does, is as slow as one that stands,
    /// and nothing here tells them apart: whoever follows it sees for itself whether the ground
    /// carries the vehicle before it lets go.
    fn has_landed(&mut self, estimate: &Motion, trajectory: &Trajectory) -> bool {
        let RouteSettings { ground, settle_speed, .. } = self.settings;
        let landing = self.doing.as_ref().is_some_and(|doing| doing.goal == Goal::Ground);
        let down = trajectory.position[2] >= ground;
        let slow = DVec3::from(estimate.velocity).length() < settle_speed;
        if !(landing && down && slow) {
            self.settled = None;
            return false;
        }
        let since = *self.settled.get_or_insert(estimate.time);
        estimate.time - since >= self.settings.settle_seconds
    }
}

impl Doing {
    /// Where to be at `time`, a time of its step's or later.
    fn sample(&self, time: f64) -> Result<Trajectory, Error> {
        match &self.step {
            Step::Going { brake, leg, began, .. } => {
                let elapsed = time - began;
                if elapsed < brake.duration() { brake.sample(elapsed) } else { leg.sample(elapsed - brake.duration()) }
            }
            Step::Staying { at, .. } => Ok(at.at_rest()),
        }
    }

    fn phase(&self) -> u32 {
        let going = matches!(self.step, Step::Going { .. });
        match self.goal {
            Goal::Takeoff if going => phases::TAKING_OFF,
            Goal::Takeoff => phases::TAKEOFF_HOLDING,
            Goal::Waypoint if going => phases::FLYING,
            Goal::Home if going => phases::RETURNING,
            Goal::Waypoint | Goal::Here | Goal::Home | Goal::Stuck(_) => phases::HOLDING,
            Goal::Ground => phases::LANDING,
        }
    }

    /// The number of the waypoint it is flying to or staying at, `number`; -1 for none.
    fn waypoint(&self, number: usize) -> i32 {
        match self.goal {
            Goal::Waypoint => i32::try_from(number).unwrap_or(i32::MAX),
            _ => -1,
        }
    }
}

/// Why a mission cannot be flown, if one of its waypoints cannot be: the first that cannot, by
/// its first reason.
fn check(waypoints: &[Waypoint]) -> Result<(), Refusal> {
    if waypoints.is_empty() {
        return Err(Refusal::Empty);
    }
    for (number, waypoint) in waypoints.iter().enumerate() {
        let numbers = waypoint.position.iter().chain([&waypoint.yaw, &waypoint.speed, &waypoint.hold_seconds]);
        if !numbers.copied().all(f64::is_finite) {
            return Err(Refusal::NotFinite { waypoint: number });
        }
        if waypoint.speed <= 0.0 {
            return Err(Refusal::Speed { waypoint: number, speed: waypoint.speed });
        }
        if waypoint.hold_seconds < 0.0 {
            return Err(Refusal::Hold { waypoint: number, seconds: waypoint.hold_seconds });
        }
    }
    Ok(())
}

/// Why a mission cannot be flown under `settings`, if a waypoint of it is lower than their
/// `min_height` above their ground: the first that is.
fn high_enough(waypoints: &[Waypoint], settings: &RouteSettings) -> Result<(), Refusal> {
    let least = settings.min_height;
    for (number, waypoint) in waypoints.iter().enumerate() {
        let height = settings.ground - waypoint.position[2];
        if height < least {
            return Err(Refusal::Low { waypoint: number, height, least });
        }
    }
    Ok(())
}

/// Why an estimate cannot be taken, if its time, position, velocity or attitude is not a number.
fn check_estimate(estimate: &Motion) -> Result<(), String> {
    let time = estimate.time;
    if !time.is_finite() {
        return Err(format!("an estimate's time is {time}: it must be a number"));
    }
    let numbers = estimate.position.iter().chain(&estimate.velocity).chain(&estimate.attitude);
    if !numbers.copied().all(f64::is_finite) {
        return Err("an estimate's position, velocity or attitude is not a finite number".into());
    }
    Ok(())
}

/// Which way a body faces, seen from above: where its front points, in radians from north,
/// positive to the right, from -π to π. It is not defined when the front points straight up or
/// down.
fn heading(attitude: [f64; 4]) -> f64 {
    let front = DQuat::from_array(attitude) * DVec3::X;
    front.y.atan2(front.x)
}
