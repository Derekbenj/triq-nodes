//! Controllers of a multirotor, and the followers that tell them where to fly, as triq nodes.
//!
//! A controller hears how the vehicle moves, as a `Motion`, and what it is to hold, and sends
//! the force and torque to hold it with. A follower hears how the vehicle moves and where it
//! should be, as a `Trajectory`, and tells a controller what to hold. Each takes the truth from
//! a body or an estimate from an estimator alike. There are two tracks, and a game controller,
//! or a signal to tune a loop with, may take the first follower's place:
//!
//! ```text
//! trajectory ─▶ trajectory_follower ─▶ command ─▶ controller_cascade ─▶ wrench
//! trajectory ─▶ flatness_follower ───▶ attitude ─▶ controller_quaternion ─▶ wrench
//! controller ─▶ velocity_commander ──▶ command ─▶ controller_cascade ─▶ wrench
//!                signal_generator ────▶ command ─▶ controller_cascade ─▶ wrench
//! ```
//!
//! And a game controller may fly over a mission: the follower's commands go through
//! `pilot_override`, which passes them on until a stick is moved.
//!
//! ```text
//! trajectory ─▶ trajectory_follower ─▶ command ─▶ pilot_override ─▶ command ─▶ controller_cascade
//!                                    controller ─▶
//! ```
//!
//! [`offer`] puts this crate's kinds of node on a program's runtime:
//!
//! - `controller_cascade`, [`CascadeNode`]: hears `estimate` and `command`, sends `wrench`.
//! - `trajectory_follower`, [`FollowerNode`]: hears `estimate` and `trajectory`, sends `command`.
//! - `flatness_follower`, [`FlatnessNode`]: hears `estimate` and `trajectory`, sends `attitude`.
//! - `controller_quaternion`, [`QuaternionNode`]: hears `estimate` and `attitude`, sends
//!   `wrench`.
//! - `velocity_commander`, [`PilotNode`]: hears `estimate` and a game `controller`, sends
//!   `command`.
//! - `pilot_override`, [`OverrideNode`]: hears `estimate`, a game `controller` and a `mission`'s
//!   commands, sends `command`: the mission's, or its own while a stick is moved.
//! - `signal_generator`, [`SignalNode`]: hears `estimate`, for its time, sends `command`.
//!
//! The arithmetic is in plain structs: [`Pid`] is one loop, [`Cascade`] ROScopter's chain of
//! them, [`Follower`] ROScopter's trajectory follower, [`FlatnessFollower`] the attitude a
//! trajectory asks for, [`QuaternionController`] an attitude held with no Euler angles,
//! [`Pilot`] a quadcopter flown by hand, [`Override`] one flown by hand over a mission, and
//! [`SignalGenerator`] a known signal to tune a loop with. [`Following`] is what the two followers and the two controllers do with time and with what
//! they are told: it follows the newest, lets go when told goodbye once it sees for itself that the
//! flying is over, and holds when it stops coming.
mod cascade;
mod flatness;
mod follower;
mod following;
mod overriding;
mod pid;
mod pilot;
mod position;
mod quaternion;
mod signal;

pub use cascade::{Cascade, CascadeNode, CascadePorts, CascadeSettings};
pub use flatness::{FlatnessFollower, FlatnessNode, FlatnessPorts, FlatnessSettings, attitude_reference};
pub use follower::{Follower, FollowerNode, FollowerPorts, FollowerSettings};
pub use following::{Following, Follows, Told};
pub use overriding::{Override, OverrideNode, OverridePorts, OverrideSettings};
pub use pid::{Pid, PidGains};
pub use pilot::{Pilot, PilotNode, PilotPorts, PilotSettings};
pub use quaternion::{QuaternionController, QuaternionNode, QuaternionPorts, QuaternionSettings};
pub use signal::{SignalGenerator, SignalNode, SignalPorts, SignalSettings, Waveform};

/// The kind of node a [`Cascade`] is.
pub const CASCADE: &str = "controller_cascade";
/// The kind of node a [`Follower`] is.
pub const TRAJECTORY_FOLLOWER: &str = "trajectory_follower";
/// The kind of node a [`FlatnessFollower`] is.
pub const FLATNESS_FOLLOWER: &str = "flatness_follower";
/// The kind of node a [`QuaternionController`] is.
pub const QUATERNION: &str = "controller_quaternion";
/// The kind of node a [`Pilot`] is.
pub const VELOCITY_COMMANDER: &str = "velocity_commander";
/// The kind of node an [`Override`] is.
pub const PILOT_OVERRIDE: &str = "pilot_override";
/// The kind of node a [`SignalGenerator`] is.
pub const SIGNAL_GENERATOR: &str = "signal_generator";

/// Offer this crate's kinds of node on `runtime`. The runtime runs each on the thread it is
/// placed on: nothing here needs a thread of the program's.
pub fn offer(runtime: &triq::Runtime) -> triq::Result {
    runtime.register::<CascadeNode>(CASCADE)?;
    runtime.register::<FollowerNode>(TRAJECTORY_FOLLOWER)?;
    runtime.register::<FlatnessNode>(FLATNESS_FOLLOWER)?;
    runtime.register::<QuaternionNode>(QUATERNION)?;
    runtime.register::<PilotNode>(VELOCITY_COMMANDER)?;
    runtime.register::<OverrideNode>(PILOT_OVERRIDE)?;
    runtime.register::<SignalNode>(SIGNAL_GENERATOR)
}
