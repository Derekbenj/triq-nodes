//! Controllers of a multirotor, and the followers that tell them where to fly, as triq nodes.
//!
//! A controller hears how the vehicle moves, as a `Motion`, and what it is to hold, and sends
//! the force and torque to hold it with. It takes the truth from a body or an estimate from
//! an estimator alike.
//!
//! [`Pid`] is one loop, and [`Cascade`] ROScopter's chain of them.
mod cascade;
mod pid;

pub use cascade::{Cascade, CascadeSettings};
pub use pid::{Pid, PidGains};
