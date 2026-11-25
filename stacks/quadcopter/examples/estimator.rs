//! What the estimator of a quadcopter on its estimate costs: the time it takes to answer one IMU
//! reading, `cargo run --release -p triq-stack-quadcopter --example estimator`.
//!
//! The quadcopter's four sensors, each with the settings its group gives it, read a body standing
//! still and level on the ground at 400 Hz, and its estimator hears them as its node does. Once it
//! has found itself, each IMU reading it steps to is timed, with the fixes, pressures and fields
//! it puts in on the way: a minute of them. Built without `--release`, the workspace's own profile
//! optimises the estimator and nalgebra all the same; with
//! `--config 'profile.dev.package.triq-algorithm-estimators.opt-level=0' --config
//! 'profile.dev.package.nalgebra.opt-level=0'` it does not.
use std::time::Instant;
use triq_algorithm_estimators::Roscopter;
use triq_algorithm_sensors::{Barometer, Gnss, Imu, Magnetometer};
use triq_message_types::{Motion, Mounts};
use triq_models::earth::GRAVITY;
use triq_stack_quadcopter::Quadcopter;

fn main() -> Result<(), String> {
    let quadcopter = Quadcopter::default();
    let mut imu = Imu::new(quadcopter.imu)?;
    let mut gnss = Gnss::new(quadcopter.gnss)?;
    let mut barometer = Barometer::new(quadcopter.barometer)?;
    let mut magnetometer = Magnetometer::new(quadcopter.magnetometer)?;
    let mut estimator = Roscopter::new(quadcopter.estimator()?)?;
    let mut times = Vec::new();
    for step in 0..400 * 61 {
        let time = f64::from(step) / 400.0;
        // Its centre rests 0.1 m up, and it feels the ground hold it up against gravity.
        let mount = Motion { time, position: [0.0, 0.0, -0.1], specific_force: [0.0, 0.0, -GRAVITY], ..Motion::ORIGIN };
        let mounts = Mounts::new(&[mount]);
        let Some(reading) = imu.read(&mounts)? else { continue };
        estimator.heard(&reading);
        gnss.read(&mounts)?.iter().for_each(|fix| estimator.gnss(fix));
        barometer.read(&mounts)?.iter().for_each(|pressure| estimator.barometer(pressure));
        magnetometer.read(&mounts)?.iter().for_each(|field| estimator.magnetometer(field));
        let started = Instant::now();
        let answer = estimator.step(&reading)?;
        let took = started.elapsed().as_secs_f64() * 1e6;
        if answer.is_some_and(|answer| answer.estimate.is_some()) && time >= 1.0 {
            times.push(took);
        }
    }
    times.sort_by(f64::total_cmp);
    let at = |share: f64| times[((times.len() - 1) as f64 * share).round() as usize];
    let mean = times.iter().sum::<f64>() / times.len() as f64;
    println!(
        "{} IMU readings: {mean:.1} µs each on the whole, the median {:.1} µs, p99 {:.1}, most {:.1}",
        times.len(),
        at(0.5),
        at(0.99),
        at(1.0)
    );
    Ok(())
}
