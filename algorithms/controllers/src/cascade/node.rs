//! The cascade as a node: it hears how the vehicle moves and what to hold, and sends the wrench
//! to hold it with.
//!
//! It runs when either input has something. It takes the newest command, then answers every
//! estimate waiting, in order, with `dt` from the estimates' own times. What it cannot answer it
//! does not: the body it drives stops its rotors by itself when it hears nothing.
//!
//! An estimate of the same moment as the last, as two sources of one body would send, is passed
//! over. One whose time is not a number is refused. Time that goes back, as when the world
//! starts again, or a gap of more than [`LONGEST_STEP`], starts the loops again.
use super::{Cascade, CascadeSettings};
use triq::prelude::*;
use triq_message_types::{ControlCommand, Motion, Wrench};

/// The longest step the loops take, in seconds of the estimates' time.
const LONGEST_STEP: f64 = 0.1;

#[derive(Ports)]
pub struct CascadePorts {
    /// How the vehicle moves: a body's truth, or an estimator's estimate.
    pub estimate: Input<Motion>,
    pub command: Input<ControlCommand>,
    /// For each estimate answered, with its time.
    pub wrench: Output<Wrench>,
}

pub struct CascadeNode {
    cascade: Cascade,
    timeout: f64,
    command: Option<Following>,
    /// The time of the estimate the loops last stepped to, or were started at.
    last: Option<f64>,
}

/// A command, and the time of the first estimate it was taken for.
struct Following {
    command: ControlCommand,
    since: Option<f64>,
}

impl CascadeNode {
    /// The wrench for one estimate, if there is one to send.
    fn answer(&mut self, estimate: &Motion) -> std::result::Result<Option<Wrench>, String> {
        let time = estimate.time;
        if !time.is_finite() {
            return Err(format!("an estimate's time is {time}: it must be a number"));
        }
        if self.last == Some(time) {
            return Ok(None);
        }
        let dt = self.last.map(|last| time - last).filter(|dt| *dt > 0.0 && *dt <= LONGEST_STEP);
        let command = self.following(time);
        let (Some(dt), Some(command)) = (dt, command) else {
            self.cascade.reset();
            self.last = Some(time);
            return Ok(None);
        };
        let wrench = self.cascade.step(estimate, &command, dt)?;
        self.last = Some(time);
        Ok(Some(wrench))
    }

    /// The command to follow at `time`: the newest, if it is valid and not stale. One that is
    /// not is let go of for good: a command older than the world's clock, which started again,
    /// is stale for ever, though the clock runs on past when it came.
    fn following(&mut self, time: f64) -> Option<ControlCommand> {
        let Following { command, since } = self.command.as_mut()?;
        let age = time - *since.get_or_insert(time);
        let fresh = self.timeout == 0.0 || (0.0..=self.timeout).contains(&age);
        if !(fresh && command.valid) {
            self.command = None;
            return None;
        }
        Some(*command)
    }
}

impl Node for CascadeNode {
    type Ports = CascadePorts;
    type Params = CascadeSettings;

    fn new(settings: CascadeSettings) -> triq::Result<Self> {
        let timeout = settings.timeout;
        let cascade = Cascade::new(settings).map_err(Error::Mismatch)?;
        Ok(Self { cascade, timeout, command: None, last: None })
    }

    fn run(&mut self, ports: &mut CascadePorts) -> triq::Result {
        if let Some(command) = ports.command.latest()? {
            self.command = Some(Following { command: *command, since: None });
        }
        let mut refused = None;
        while let Some(estimate) = ports.estimate.recv()? {
            match self.answer(&estimate) {
                Ok(Some(wrench)) => _ = ports.wrench.send(wrench)?,
                Ok(None) => {}
                Err(problem) => refused = Some(problem),
            }
        }
        refused.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }

    /// The loops start again with the new settings; the command and the time stay.
    fn set_params(&mut self, settings: CascadeSettings) -> triq::Result {
        let timeout = settings.timeout;
        self.cascade = Cascade::new(settings).map_err(Error::Mismatch)?;
        self.timeout = timeout;
        Ok(())
    }
}
