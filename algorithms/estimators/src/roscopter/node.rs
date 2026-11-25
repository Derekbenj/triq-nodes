//! The estimator as a node: it hears the four sensors, and for each IMU reading sends a status,
//! and an estimate once it has found itself.
//!
//! It runs when any input has something, and does its work when an IMU reading has come: it
//! takes every IMU reading waiting, then every reading of the other sensors, and steps through
//! the IMU readings in order. Readings of the other sensors with no IMU reading to go with wait
//! in their inputs. What the estimator says should be heard of, an IMU reading it refused, a start
//! again, a way back taken or why it cannot find itself, is reported as the node's error: every
//! note of a run, in order. So is how many IMU readings were lost before it could take them, which
//! it crosses as a gap: its input keeps as many as the IMU's output does, and a node the machine
//! did not run in time loses the oldest.
use super::{Answer, Roscopter, RoscopterSettings};
use crate::model::Down;
use triq::prelude::*;
use triq_message_types::{Barometer, EstimatorStatus, Gnss, Imu, Magnetometer, Motion};

#[derive(Ports)]
pub struct RoscopterPorts {
    pub imu: Input<Imu>,
    pub gnss: Input<Gnss>,
    pub barometer: Input<Barometer>,
    pub magnetometer: Input<Magnetometer>,
    /// How the vehicle moves, with each IMU reading's time: what a controller hears in place of
    /// a body's `state`, and so open to as many as that is.
    #[port(subscribers = 32)]
    pub estimate: Output<Motion>,
    /// With each IMU reading, from the first.
    pub status: Output<EstimatorStatus>,
}

pub struct RoscopterNode {
    estimator: Roscopter,
    /// How many IMU readings its input had lost when it last looked.
    lost: u64,
}

impl Node for RoscopterNode {
    type Ports = RoscopterPorts;
    type Params = RoscopterSettings;

    fn new(settings: RoscopterSettings) -> triq::Result<Self> {
        Ok(Self { estimator: Roscopter::new(settings).map_err(Error::Mismatch)?, lost: 0 })
    }

    fn run(&mut self, ports: &mut RoscopterPorts) -> triq::Result {
        let mut readings = Vec::new();
        while let Some(reading) = ports.imu.recv()? {
            readings.push(*reading);
        }
        if readings.is_empty() {
            return Ok(());
        }
        let mut heard = Vec::new();
        let lost = ports.imu.lost();
        if lost > self.lost {
            heard.push(format!(
                "{} IMU readings were lost before the node could take them: it was not run in time",
                lost - self.lost
            ));
            self.lost = lost;
        }
        for reading in &readings {
            self.estimator.heard(reading);
        }
        while let Some(reading) = ports.gnss.recv()? {
            self.estimator.gnss(&reading);
        }
        while let Some(reading) = ports.barometer.recv()? {
            self.estimator.barometer(&reading);
        }
        while let Some(reading) = ports.magnetometer.recv()? {
            self.estimator.magnetometer(&reading);
        }
        for reading in &readings {
            match self.estimator.step(reading) {
                Ok(Some(Answer { status, estimate, notes })) => {
                    if let Some(motion) = estimate {
                        ports.estimate.send(motion)?;
                    }
                    ports.status.send(status)?;
                    heard.extend(notes);
                }
                Ok(None) => {}
                Err(refusal) => heard.push(refusal),
            }
        }
        if heard.is_empty() { Ok(()) } else { Err(Error::Other(heard.join("; "))) }
    }

    /// New settings take effect from the next reading; a new origin starts the estimator again.
    fn set_params(&mut self, settings: RoscopterSettings) -> triq::Result {
        self.estimator.set_settings(settings).map_err(Error::Mismatch)
    }
}

/// The estimator that reads the GPS's altitude too, as a node: the same ports and settings, and
/// the same work on them.
pub struct GpsHeightNode(RoscopterNode);

impl Node for GpsHeightNode {
    type Ports = RoscopterPorts;
    type Params = RoscopterSettings;

    fn new(settings: RoscopterSettings) -> triq::Result<Self> {
        let estimator = Roscopter::with_down(Down::Both, settings).map_err(Error::Mismatch)?;
        Ok(Self(RoscopterNode { estimator, lost: 0 }))
    }

    fn run(&mut self, ports: &mut RoscopterPorts) -> triq::Result {
        self.0.run(ports)
    }

    fn set_params(&mut self, settings: RoscopterSettings) -> triq::Result {
        self.0.set_params(settings)
    }
}
