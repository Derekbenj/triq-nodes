//! The trajectory follower as a node: it hears how the vehicle moves and where it should be, and
//! sends the cascade what to hold.
//!
//! It runs when either input has something. It takes the newest trajectory, then answers every
//! estimate waiting, in order, with `dt` from the estimates' own times, as `following.rs` says.
//! Told the vehicle has landed, it follows that until it sees the ground carry the vehicle, and
//! then tells the cascade, for every estimate, that there is nothing to hold. When its
//! trajectories stop coming, it holds the place and yaw it was told last, at rest, and says so on
//! the node, once.
use super::{Follower, FollowerSettings};
use crate::Following;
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
    following: Following<Follower>,
}

impl Node for FollowerNode {
    type Ports = FollowerPorts;
    type Params = FollowerSettings;

    fn new(settings: FollowerSettings) -> triq::Result<Self> {
        let timeout = settings.timeout;
        let follower = Follower::new(settings).map_err(Error::Mismatch)?;
        Ok(Self { following: Following::new(follower, timeout) })
    }

    fn run(&mut self, ports: &mut FollowerPorts) -> triq::Result {
        if let Some(trajectory) = ports.trajectory.latest()? {
            self.following.hear(*trajectory);
        }
        let mut said = None;
        while let Some(estimate) = ports.estimate.recv()? {
            match self.following.answer(&estimate) {
                Ok(Some(command)) => _ = ports.command.send(command)?,
                Ok(None) => {}
                Err(problem) => said = Some(problem),
            }
        }
        // That it holds is said once, and before a refusal, which is said again if it recurs.
        said = self.following.take_news().or(said);
        said.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }

    /// The loops start again with the new settings; what it follows and the time stay.
    fn set_params(&mut self, settings: FollowerSettings) -> triq::Result {
        let timeout = settings.timeout;
        self.following.set(Follower::new(settings).map_err(Error::Mismatch)?, timeout);
        Ok(())
    }
}
