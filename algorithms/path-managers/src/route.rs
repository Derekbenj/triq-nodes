//! The route a path manager flies: from a mission and what it is told to do, to where the vehicle
//! should be at each moment of the estimates' time.
//!
//! It is always on its way to a goal, or staying at one: the height it takes off to, a waypoint,
//! where it was told to hold, above where it started, or the ground. On its way it brakes from
//! what it was sending and then flies one leg, from where the brake stops; the brake takes no time
//! from rest. A leg takes the time it takes, and a stay begins the moment its leg ends, whether or
//! not the vehicle has kept up: keeping up is the follower's work. So what it sends goes on by
//! the estimates' time alone, and never jumps in position or velocity.
//!
//! What it is told is its [`Action`], which says what it is to be doing. A change of action, or
//! a new mission, brakes from the last trajectory it sent, at that trajectory's time.
mod node;

pub use node::{ManagerNode, ManagerPorts};

use crate::{Error, Leg, Limits, Pose, Profile, nearest_heading};
use glam::{DQuat, DVec3};
use serde::{Deserialize, Serialize};
use triq_message_types::{Mission, Motion, Navigation, Trajectory, Waypoint, phases};

/// Metres: an estimate no higher than this above the ground is on it. flightstack lands within
/// as much (`mission.rs:10`), for the bias an estimate of height keeps after touchdown. A
/// multirotor 0.2 m tall rests with its centre 0.1 m above the ground.
pub const ON_THE_GROUND: f64 = 0.2;

/// Seconds: a lap of a repeating mission shorter than this is not flown again. One that takes
/// no time, its waypoints all one place with no holds, would go round for ever within one
/// estimate.
const SHORTEST_LAP: f64 = 1e-3;

/// The most hand-overs from one step to the next for one estimate. A route behind its timetable
/// by more, as one whose laps take a millisecond after a gap of minutes in the estimates, catches
/// up over the estimates that follow.
const HAND_OVERS: usize = 100_000;

/// What a path manager is told to do: a setting. It is done when the setting changes to it, from
/// the last trajectory sent, and `go_on` every time settings arrive that say it. As JSON it is
/// `"fly"`, `"hold"`, `"go_on"`, `"return"` or `"land"`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Action {
    /// Fly the mission: from a hold, a return or a landing, on to the waypoint it was flying to
    /// or staying at, taking off first if the vehicle is on the ground.
    #[default]
    Fly,
    /// Hold where it is, braking first.
    Hold,
    /// Fly the mission, and go on now from a hold at a waypoint or at the height it took off to.
    GoOn,
    /// Return above where it started, at the height it is at, and hold there.
    Return,
    /// Land where it is, and then send nothing.
    Land,
}

impl Action {
    fn flies(self) -> bool {
        matches!(self, Action::Fly | Action::GoOn)
    }
}

/// A path manager's settings.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct RouteSettings {
    /// Which kind of leg it flies. A change applies from the next leg.
    pub profile: Profile,
    /// What every leg keeps within. A change applies from the next leg.
    pub limits: Limits,
    pub action: Action,
    /// Metres down of the ground, flat, which it lands on and takes off from.
    pub ground: f64,
    /// Metres it climbs above where it stands, when a mission begins on the ground.
    pub takeoff_height: f64,
    /// Seconds it stays at that height before it flies to the first waypoint.
    pub takeoff_hold_seconds: f64,
}

impl Default for RouteSettings {
    fn default() -> Self {
        // flightstack's takeoff (`TakeoffConfig`, and ROScopter's `multirotor.yaml`): 2 m up and
        // a second held. The world's origin is on its ground.
        Self {
            profile: Profile::default(),
            limits: Limits::default(),
            action: Action::default(),
            ground: 0.0,
            takeoff_height: 2.0,
            takeoff_hold_seconds: 1.0,
        }
    }
}

impl RouteSettings {
    /// Why these settings make no route, if they do not.
    pub fn check(&self) -> Result<(), String> {
        self.profile.check().map_err(|error| error.to_string())?;
        self.limits.check().map_err(|error| error.to_string())?;
        let (ground, height, hold) = (self.ground, self.takeoff_height, self.takeoff_hold_seconds);
        if !ground.is_finite() {
            return Err(format!("ground is {ground}: it must be a finite number"));
        }
        if !(height.is_finite() && height > 0.0) {
            return Err(format!("takeoff_height is {height}: it must be a number more than zero"));
        }
        if !(hold.is_finite() && hold >= 0.0) {
            return Err(format!("takeoff_hold_seconds is {hold}: it must be 0 or more"));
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
    /// The way from where the route is to its first waypoint cannot be made.
    Leg(Error),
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
            Refusal::Leg(error) => write!(f, "its first leg cannot be made: {error}"),
        }
    }
}

impl std::error::Error for Refusal {}

/// The mission a path manager flies, stepped with the estimates it hears.
#[derive(Debug, Clone)]
pub struct Route {
    settings: RouteSettings,
    mission: Flown,
    /// The waypoint of the mission it is flying to or staying at, or flies on to when it is told
    /// to fly again.
    waypoint: usize,
    /// Where it began to send from: where it returns to.
    home: Pose,
    /// What it is doing; none while it is silent.
    doing: Option<Doing>,
    /// What it sent last. While it is silent after landing it is kept, so that its yaw goes on
    /// from there when it sets off again.
    sent: Option<Trajectory>,
    /// The time of the last estimate, and whether the vehicle was on the ground.
    heard: Option<(f64, bool)>,
}

/// A mission as it was heard; none heard yet has no waypoints and no revision.
#[derive(Debug, Clone, Default)]
struct Flown {
    waypoints: Vec<Waypoint>,
    repeat: bool,
    revision: Option<u64>,
}

#[derive(Debug, Clone)]
struct Doing {
    goal: Goal,
    step: Step,
    /// When it last set off for the first waypoint: when its lap began.
    lap: f64,
}

/// What it is on its way to or staying at.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Goal {
    /// The height it takes off to, above where it stood.
    Takeoff,
    /// A waypoint of the mission, by its number.
    Waypoint(usize, Waypoint),
    /// Where it was told to hold.
    Here,
    /// Above where it started.
    Home,
    /// The ground below it.
    Ground,
}

#[derive(Debug, Clone)]
enum Step {
    /// Braking from what it was sending, and then on a leg from where the brake stops, since
    /// `began`, in seconds of the estimates' time. A leg is large, and a stay small.
    Going { brake: Box<Leg>, leg: Box<Leg>, began: f64 },
    /// At rest at its goal since `since`.
    Staying { at: Pose, since: f64 },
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
            mission: Flown::default(),
            waypoint: 0,
            home: Pose::default(),
            doing: None,
            sent: None,
            heard: None,
        }
    }

    /// New settings, checked: if refused, nothing changes. A new action is done from the last
    /// trajectory sent, at its time, and `go_on` is done again even when it was the action before.
    /// The leg being flown goes on as it was planned; a new profile or new limits apply from the
    /// next leg, and from any brake.
    pub fn set(&mut self, settings: RouteSettings) -> Result<(), String> {
        settings.check()?;
        let was = self.settings.action;
        let mut next = self.clone();
        next.settings = settings;
        if settings.action != was || settings.action == Action::GoOn {
            next.act(was).map_err(|error| format!("{:?} cannot be done from where it is: {error}", settings.action))?;
        }
        *self = next;
        Ok(())
    }

    /// A mission heard. One that cannot be flown is refused and changes nothing. One of the
    /// revision it already has is that mission again, and changes nothing either. A new one is
    /// flown from its first waypoint: at once, braking from the last trajectory sent, while it is
    /// told to fly; once it has taken off, while it is taking off; and when it is told to fly
    /// again, while it holds, returns or lands, or is silent.
    pub fn hear(&mut self, waypoints: &[Waypoint], mission: Mission) -> Result<(), Refusal> {
        check(waypoints)?;
        if self.mission.revision == Some(mission.revision) {
            return Ok(());
        }
        let mut next = self.clone();
        next.mission =
            Flown { waypoints: waypoints.to_vec(), repeat: mission.repeat, revision: Some(mission.revision) };
        next.waypoint = 0;
        if let (Some(doing), Some(from), Some(first)) = (&next.doing, next.sent, next.goal_at(0))
            && next.settings.action.flies()
            && doing.goal != Goal::Takeoff
        {
            next.head_for(first, &from, from.time).map_err(Refusal::Leg)?;
        }
        *self = next;
        Ok(())
    }

    /// What to send for an estimate: where the vehicle should be and what the route is doing, both
    /// at the estimate's time; nothing while it is silent. An estimate whose time, position,
    /// velocity or attitude is not a number is refused, and changes nothing. One of a time before
    /// the last starts the route again, silent and with no mission, as the world has.
    pub fn step(&mut self, estimate: &Motion) -> Result<Option<(Trajectory, Navigation)>, String> {
        let time = estimate.time;
        if !time.is_finite() {
            return Err(format!("an estimate's time is {time}: it must be a number"));
        }
        let numbers = estimate.position.iter().chain(&estimate.velocity).chain(&estimate.attitude);
        if !numbers.copied().all(f64::is_finite) {
            return Err("an estimate's position, velocity or attitude is not a finite number".into());
        }
        if self.heard.is_some_and(|(last, _)| time < last) {
            *self = Self::silent(self.settings);
        }
        let on_ground = estimate.position[2] >= self.settings.ground - ON_THE_GROUND;
        self.heard = Some((time, on_ground));
        if self.doing.is_none() {
            if !self.settings.action.flies() || self.mission.waypoints.is_empty() {
                return Ok(None);
            }
            self.start(estimate).map_err(|error| format!("it cannot set off from the estimate: {error}"))?;
        }
        self.catch_up(time).map_err(|error| format!("it holds where it is, as the way on cannot be made: {error}"))?;
        let Some(doing) = &self.doing else { return Ok(None) };
        if let (Goal::Ground, Step::Staying { at, .. }, true) = (doing.goal, &doing.step, on_ground) {
            let landed = Trajectory { time, ..at.at_rest() };
            (self.doing, self.sent) = (None, Some(landed));
            return Ok(Some((landed, Navigation { time, phase: phases::LANDED, waypoint: -1 })));
        }
        let trajectory = match &doing.step {
            Step::Going { brake, leg, began } => {
                let elapsed = time - began;
                if elapsed < brake.duration() { brake.sample(elapsed) } else { leg.sample(elapsed - brake.duration()) }
            }
            Step::Staying { at, .. } => Ok(at.at_rest()),
        };
        let trajectory = Trajectory { time, ..trajectory.map_err(|error| error.to_string())? };
        let navigation = Navigation { time, phase: doing.phase(), waypoint: doing.waypoint() };
        self.sent = Some(trajectory);
        Ok(Some((trajectory, navigation)))
    }

    /// Begins to send, from the vehicle as the estimate has it, which is where it returns to.
    fn start(&mut self, estimate: &Motion) -> Result<(), Error> {
        let facing = heading(estimate.attitude);
        let yaw = match self.sent {
            Some(last) => nearest_heading(last.yaw, facing)?,
            None => facing,
        };
        let from = Trajectory {
            time: estimate.time,
            position: estimate.position,
            velocity: estimate.velocity,
            yaw,
            ..Trajectory::default()
        };
        self.home = Pose { position: estimate.position, yaw };
        self.set_off(&from, estimate.time)
    }

    /// Sets off from `from` for the waypoint the mission is at, taking off first if the vehicle
    /// is on the ground.
    fn set_off(&mut self, from: &Trajectory, at: f64) -> Result<(), Error> {
        let on_ground = self.heard.is_some_and(|(_, on_ground)| on_ground);
        match self.goal_at(self.waypoint) {
            Some(_) if on_ground => self.head_for(Goal::Takeoff, from, at),
            Some(goal) => self.head_for(goal, from, at),
            None => Ok(()),
        }
    }

    /// Does what it is now told, having been told `was` before.
    fn act(&mut self, was: Action) -> Result<(), Error> {
        let (Some(doing), Some(from)) = (&self.doing, self.sent) else {
            // Silent: the next estimate sets off, if it is told to fly and has a mission.
            return Ok(());
        };
        let staying = matches!(doing.step, Step::Staying { .. });
        let at = from.time;
        match (self.settings.action, doing.goal) {
            (Action::Hold, _) => self.head_for(Goal::Here, &from, at),
            (Action::Return, _) => self.head_for(Goal::Home, &from, at),
            (Action::Land, _) => self.head_for(Goal::Ground, &from, at),
            (Action::Fly | Action::GoOn, _) if !was.flies() => self.set_off(&from, at),
            (Action::GoOn, Goal::Takeoff | Goal::Waypoint(..)) if staying => match self.after_stay(at) {
                Some(goal) => self.head_for(goal, &from, at),
                None => Ok(()),
            },
            (Action::Fly | Action::GoOn, _) => Ok(()),
        }
    }

    /// Heads from `from` for `goal`, from `at`: a brake, and then a leg from where it stops.
    fn head_for(&mut self, goal: Goal, from: &Trajectory, at: f64) -> Result<(), Error> {
        let RouteSettings { profile, limits, .. } = self.settings;
        let brake = Leg::brake(profile, from, limits)?;
        let start = brake.finish();
        let [north, east, down] = start.position;
        let (finish, limits) = match goal {
            Goal::Takeoff => (Pose { position: [north, east, down - self.settings.takeoff_height], ..start }, limits),
            Goal::Waypoint(_, waypoint) => {
                let limits = Limits { max_speed: limits.max_speed.min(waypoint.speed), ..limits };
                (Pose { position: waypoint.position, yaw: waypoint.yaw }, limits)
            }
            Goal::Here => (start, limits),
            Goal::Home => {
                let [north, east, _] = self.home.position;
                (Pose { position: [north, east, down], yaw: self.home.yaw }, limits)
            }
            Goal::Ground => (Pose { position: [north, east, self.settings.ground], ..start }, limits),
        };
        let leg = Leg::new(profile, start, finish, limits)?;
        let lap = match (goal, &self.doing) {
            (Goal::Waypoint(0, _), _) | (_, None) => at,
            (_, Some(doing)) => doing.lap,
        };
        if let Goal::Waypoint(number, _) = goal {
            self.waypoint = number;
        }
        self.doing =
            Some(Doing { goal, step: Step::Going { brake: Box::new(brake), leg: Box::new(leg), began: at }, lap });
        Ok(())
    }

    /// Hands over from each step that has ended by `time` to the next, at the moment it ended. If
    /// the way on cannot be made, it stays where it is, holding.
    fn catch_up(&mut self, time: f64) -> Result<(), Error> {
        for _ in 0..HAND_OVERS {
            let Some(end) = self.ends().filter(|end| *end <= time) else { break };
            if let Err(error) = self.hand_over(end) {
                if let Some(doing) = &mut self.doing {
                    doing.goal = Goal::Here;
                }
                return Err(error);
            }
        }
        Ok(())
    }

    /// When the step it is on ends; none for a stay that lasts until it is told otherwise.
    fn ends(&self) -> Option<f64> {
        let doing = self.doing.as_ref()?;
        match &doing.step {
            Step::Going { brake, leg, began } => Some(began + brake.duration() + leg.duration()),
            Step::Staying { since, .. } => {
                let hold = match doing.goal {
                    Goal::Takeoff => self.settings.takeoff_hold_seconds,
                    Goal::Waypoint(_, waypoint) if !waypoint.hold_forever => waypoint.hold_seconds,
                    _ => return None,
                };
                let end = since + hold;
                self.after_stay(end).map(|_| end)
            }
        }
    }

    fn hand_over(&mut self, end: f64) -> Result<(), Error> {
        let Some(doing) = &mut self.doing else { return Ok(()) };
        match &doing.step {
            Step::Going { leg, .. } => {
                doing.step = Step::Staying { at: leg.finish(), since: end };
                Ok(())
            }
            Step::Staying { at, .. } => {
                let here = at.at_rest();
                match self.after_stay(end) {
                    Some(goal) => self.head_for(goal, &here, end),
                    None => Ok(()),
                }
            }
        }
    }

    /// What follows its stay, if it ends at `end`: after the takeoff, the waypoint the mission is
    /// at; after a waypoint, the next; after the last, the first again if the mission repeats and
    /// its lap took time. Nothing follows a stay anywhere else.
    fn after_stay(&self, end: f64) -> Option<Goal> {
        let doing = self.doing.as_ref()?;
        match doing.goal {
            Goal::Takeoff => self.goal_at(self.waypoint),
            Goal::Waypoint(number, _) if number + 1 < self.mission.waypoints.len() => self.goal_at(number + 1),
            Goal::Waypoint(..) if self.mission.repeat && end - doing.lap >= SHORTEST_LAP => self.goal_at(0),
            _ => None,
        }
    }

    /// Waypoint `number` of the mission as a goal, if the mission has it.
    fn goal_at(&self, number: usize) -> Option<Goal> {
        self.mission.waypoints.get(number).map(|waypoint| Goal::Waypoint(number, *waypoint))
    }
}

impl Doing {
    fn phase(&self) -> u32 {
        let going = matches!(self.step, Step::Going { .. });
        match self.goal {
            Goal::Takeoff if going => phases::TAKING_OFF,
            Goal::Takeoff => phases::TAKEOFF_HOLDING,
            Goal::Waypoint(..) if going => phases::FLYING,
            Goal::Home if going => phases::RETURNING,
            Goal::Waypoint(..) | Goal::Here | Goal::Home => phases::HOLDING,
            Goal::Ground => phases::LANDING,
        }
    }

    /// The number of the waypoint it is flying to or staying at; -1 for none.
    fn waypoint(&self) -> i32 {
        match self.goal {
            Goal::Waypoint(number, _) => i32::try_from(number).unwrap_or(i32::MAX),
            _ => -1,
        }
    }
}

/// Why a mission cannot be flown, if it cannot: the first waypoint that cannot be flown, by its
/// first reason.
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

/// Which way a body faces, seen from above: where its front points, in radians from north,
/// positive to the right, from -π to π. It is not defined when the front points straight up or
/// down.
fn heading(attitude: [f64; 4]) -> f64 {
    let front = DQuat::from_array(attitude) * DVec3::X;
    front.y.atan2(front.x)
}
