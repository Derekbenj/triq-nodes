//! The flatness follower as a node: it hears how the vehicle moves and where it should be, and
//! sends the quaternion controller the attitude to hold.
//!
//! It runs when either input has something. It takes the newest trajectory, then answers every
//! estimate waiting, in order, with `dt` from the estimates' own times, as `following.rs` says.
//! With no trajectory to follow, or one it cannot fly, it sends nothing, and the controller after
//! it lets go in turn.
use super::{FlatnessFollower, FlatnessSettings};
use crate::following::{Following, Moment};
use triq::prelude::*;
use triq_message_types::{AttitudeCommand, Motion, Trajectory};

#[derive(Ports)]
pub struct FlatnessPorts {
    /// How the vehicle moves: a body's truth, or an estimator's estimate.
    pub estimate: Input<Motion>,
    pub trajectory: Input<Trajectory>,
    /// For each estimate answered, with its time.
    pub attitude: Output<AttitudeCommand>,
}

pub struct FlatnessNode {
    follower: FlatnessFollower,
    following: Following<Trajectory>,
}

impl FlatnessNode {
    /// The command for one estimate, if there is one to send.
    fn answer(&mut self, estimate: &Motion) -> std::result::Result<Option<AttitudeCommand>, String> {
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

impl Node for FlatnessNode {
    type Ports = FlatnessPorts;
    type Params = FlatnessSettings;

    fn new(settings: FlatnessSettings) -> triq::Result<Self> {
        let following = Following::new(settings.timeout);
        let follower = FlatnessFollower::new(settings).map_err(Error::Mismatch)?;
        Ok(Self { follower, following })
    }

    fn run(&mut self, ports: &mut FlatnessPorts) -> triq::Result {
        if let Some(trajectory) = ports.trajectory.latest()? {
            self.following.hear(*trajectory);
        }
        let mut refused = None;
        while let Some(estimate) = ports.estimate.recv()? {
            match self.answer(&estimate) {
                Ok(Some(command)) => _ = ports.attitude.send(command)?,
                Ok(None) => {}
                Err(problem) => refused = Some(problem),
            }
        }
        refused.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }

    /// The loops start again with the new settings; the trajectory and the time stay.
    fn set_params(&mut self, settings: FlatnessSettings) -> triq::Result {
        let timeout = settings.timeout;
        self.follower = FlatnessFollower::new(settings).map_err(Error::Mismatch)?;
        self.following.set_timeout(timeout);
        Ok(())
    }
}
