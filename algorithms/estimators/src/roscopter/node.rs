//! The estimator as a node: it hears the four sensors, and for each IMU reading, once it has
//! found itself, sends an estimate and a status.
//!
//! It runs when any input has something, and does its work when an IMU reading has come: it
//! takes every IMU reading waiting, then every reading of the other sensors, and steps through
//! the IMU readings in order. Readings of the other sensors with no IMU reading to go with wait
//! in their inputs. An IMU reading that is not a number is refused, and so is reported as the
//! node's error, since the status has no count of them.
use super::{Estimate, Roscopter, RoscopterSettings};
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
    /// With each estimate.
    pub status: Output<EstimatorStatus>,
}

pub struct RoscopterNode {
    estimator: Roscopter,
}

impl Node for RoscopterNode {
    type Ports = RoscopterPorts;
    type Params = RoscopterSettings;

    fn new(settings: RoscopterSettings) -> triq::Result<Self> {
        Ok(Self { estimator: Roscopter::new(settings).map_err(Error::Mismatch)? })
    }

    fn run(&mut self, ports: &mut RoscopterPorts) -> triq::Result {
        let mut readings = Vec::new();
        while let Some(reading) = ports.imu.recv()? {
            readings.push(*reading);
        }
        if readings.is_empty() {
            return Ok(());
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
        let mut problem = None;
        for reading in &readings {
            match self.estimator.step(reading) {
                Ok(Some(Estimate { motion, status })) => {
                    ports.estimate.send(motion)?;
                    ports.status.send(status)?;
                }
                Ok(None) => {}
                Err(reason) => problem = Some(reason),
            }
        }
        problem.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }

    /// New settings take effect from the next reading; a new origin starts the estimator again.
    fn set_params(&mut self, settings: RoscopterSettings) -> triq::Result {
        self.estimator.set_settings(settings).map_err(Error::Mismatch)
    }
}
