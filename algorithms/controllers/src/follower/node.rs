//! The trajectory follower as a node: it hears how the vehicle moves and where it should be, and
//! sends the cascade what to hold.
//!
//! It runs when either input has something. It takes the newest trajectory, then answers every
//! estimate waiting, in order, with `dt` from the estimates' own times, as `following.rs` says.
//! With no trajectory to follow it sends nothing, and the cascade after it lets go in turn.
use super::{Follower, FollowerSettings};
use crate::following::{Following, Moment};
use triq::prelude::*;
use triq_message_types::{ControlCommand, Motion, Trajectory};

#[derive(Ports)]
pub struct FollowerPorts {
    /// How the vehicle moves: a body's truth, or an estimator's estimate.
    pub estimate: Input<Motion>,
    pub trajectory: Input<Trajectory>,
    /// For each estimate answered, with its time: roll, pitch, yaw rate and thrust, in the mode
    /// `ATTITUDE_YAW_RATE_THRUST`.
    pub command: Output<ControlCommand>,
}

pub struct FollowerNode {
    follower: Follower,
    following: Following<Trajectory>,
}

impl FollowerNode {
    /// The command for one estimate, if there is one to send.
    fn answer(&mut self, estimate: &Motion) -> std::result::Result<Option<ControlCommand>, String> {
        match self.following.moment(estimate.time)? {
            Moment::Again => Ok(None),
            Moment::Start => {
                self.follower.reset();
                Ok(None)
            }
            Moment::Step { dt, told } => {
                let command = self.follower.step(estimate, &told, dt)?;
                self.following.answered(estimate.time);
                Ok(Some(command))
            }
        }
    }
}

impl Node for FollowerNode {
    type Ports = FollowerPorts;
    type Params = FollowerSettings;

    fn new(settings: FollowerSettings) -> triq::Result<Self> {
        let following = Following::new(settings.timeout);
        let follower = Follower::new(settings).map_err(Error::Mismatch)?;
        Ok(Self { follower, following })
    }

    fn run(&mut self, ports: &mut FollowerPorts) -> triq::Result {
        if let Some(trajectory) = ports.trajectory.latest()? {
            self.following.hear(*trajectory);
        }
        let mut refused = None;
        while let Some(estimate) = ports.estimate.recv()? {
            match self.answer(&estimate) {
                Ok(Some(command)) => _ = ports.command.send(command)?,
                Ok(None) => {}
                Err(problem) => refused = Some(problem),
            }
        }
        refused.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }

    /// The loops start again with the new settings; the trajectory and the time stay.
    fn set_params(&mut self, settings: FollowerSettings) -> triq::Result {
        let timeout = settings.timeout;
        self.follower = Follower::new(settings).map_err(Error::Mismatch)?;
        self.following.set_timeout(timeout);
        Ok(())
    }
}
