//! Where a vehicle is to fly: its mission, and the path through it from moment to moment.
//!
//! Positions are metres along the world's axes, north, east and down, so a height of two
//! metres is a down of -2. A yaw is radians, and positive turns to the right, seen from above.
use triq::prelude::*;

/// One place a mission goes to. A mission is a list of these, `[Waypoint]`, with a
/// [`Mission`] beside them.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Waypoint")]
pub struct Waypoint {
    pub position: [f64; 3],
    /// Which way to face on arriving.
    pub yaw: f64,
    /// Metres per second: the fastest to fly on the way here. More than zero.
    pub speed: f64,
    /// How long to stay before going on.
    pub hold_seconds: f64,
    /// Stay until told to go on.
    pub hold_forever: bool,
}

/// What a mission is, beside its waypoints.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Mission")]
pub struct Mission {
    /// Counts the changes to the mission. One with the revision, the waypoints and the `repeat`
    /// of the last heard is that mission again, and changes nothing. Any other is a new mission:
    /// other waypoints under any revision, as from a planner that started again and counts from
    /// the start, or the same waypoints under another revision, higher or lower, which says to
    /// fly them again.
    pub revision: u64,
    /// After the last waypoint, go to the first again.
    pub repeat: bool,
}

/// Where a vehicle should be at one moment, and how that is changing.
///
/// Velocity is how fast position changes, acceleration how fast velocity does, and so on to
/// snap; yaw rate and yaw acceleration are the same for yaw. A path that is not smooth enough
/// to have a jerk or a snap leaves them zero.
///
/// A path manager sends one for every motion it hears, from its first mission on: on its way,
/// staying where a mission left it, or landed. It sends none before its first mission.
///
/// Whoever follows it must tell an end from a failure. A manager that has landed says so
/// (`landed`), and goes on saying so for every motion it hears until it flies again, so that
/// whoever follows it hears it however late it comes to listen. A manager judges a landing by
/// how the vehicle moves, and a vehicle that hovers moves as one that stands. So it takes two
/// to end a flight: whoever follows a trajectory that says `landed` lets go once it sees for
/// itself that the ground carries the vehicle, which stays still though less lift than its
/// weight is asked of it. Until then it follows the trajectory, which is at rest where the
/// landing ends, under the ground: a vehicle on the ground is pressed onto it, and one still
/// in the air is brought down.
///
/// A manager that goes quiet has not landed: it has failed, or been paused, with the vehicle
/// in the air. Whoever follows it then holds the place it was last told, at rest, for as long
/// as it takes.
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Trajectory")]
pub struct Trajectory {
    /// The time of the motion this was worked out from.
    pub time: f64,
    pub position: [f64; 3],
    pub velocity: [f64; 3],
    pub acceleration: [f64; 3],
    pub jerk: [f64; 3],
    pub snap: [f64; 3],
    /// Not wrapped: it goes on past a half turn, so that it never jumps.
    pub yaw: f64,
    pub yaw_rate: f64,
    pub yaw_acceleration: f64,
    /// The path manager takes the vehicle to have landed, until one comes that does not say so.
    pub landed: bool,
}

/// What a path manager is doing: the numbers [`Navigation::phase`] may be.
pub mod phases {
    /// There is no mission.
    pub const IDLE: u32 = 0;
    /// On the way to a waypoint.
    pub const FLYING: u32 = 1;
    /// Staying at a waypoint.
    pub const HOLDING: u32 = 2;
    /// On the way home.
    pub const RETURNING: u32 = 3;
    /// Coming down to the ground.
    pub const LANDING: u32 = 4;
    /// On the ground, with nothing more to do.
    pub const LANDED: u32 = 5;
    /// Not in command of the vehicle.
    pub const WAITING: u32 = 6;
    /// Climbing from the ground to the height it takes off to.
    pub const TAKING_OFF: u32 = 7;
    /// Staying at the height it took off to, before the first waypoint.
    pub const TAKEOFF_HOLDING: u32 = 8;

    const NAMES: [&str; 9] =
        ["idle", "flying", "holding", "returning", "landing", "landed", "waiting", "taking off", "takeoff holding"];

    /// What a phase is called; `None` for a number that is no phase.
    pub fn name(phase: u32) -> Option<&'static str> {
        NAMES.get(phase as usize).copied()
    }
}

/// What a path manager is doing.
#[derive(Debug, Clone, Copy, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Navigation")]
pub struct Navigation {
    /// The time of the motion this was worked out from.
    pub time: f64,
    /// One of [`phases`].
    pub phase: u32,
    /// Which waypoint of the mission it is flying to or staying at, counted from 0; -1 for none.
    pub waypoint: i32,
}

impl Default for Navigation {
    fn default() -> Self {
        Self { time: 0.0, phase: phases::IDLE, waypoint: -1 }
    }
}
