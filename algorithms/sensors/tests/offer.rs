//! The sensors as nodes, on a runtime the program made, offered as the crate offers it: an
//! attached node sends a body's mounts, and another hears what each sensor reads.
use serde_json::{Value, json};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_algorithm_sensors::{BAROMETER, GNSS, IMU, MAGNETOMETER};
use triq_message_types::{Barometer, Gnss, Imu, Magnetometer, Motion, Mounts, fixes};
use triq_models::earth::{self, Origin};

#[derive(Ports)]
struct Body {
    /// Room for every mounts a test sends at once.
    #[port(queue = 64)]
    mounts: Output<Mounts>,
}

#[derive(Ports)]
struct Listener {
    imu: Input<Imu>,
    gnss: Input<Gnss>,
    barometer: Input<Barometer>,
    magnetometer: Input<Magnetometer>,
}

#[derive(Ports)]
struct Late {
    /// Not read until its test says.
    imu: Input<Imu>,
}

/// The time of step `n` of a world of 400 steps a second.
fn step(n: u32) -> f64 {
    f64::from(n) * (1.0 / 400.0)
}

/// A body with one mount, at rest at the origin at step `n`: sent as fast as they go, so that
/// no wall clock could give these times.
fn at(n: u32) -> Mounts {
    Mounts::new(&[Motion { time: step(n), specific_force: [0.0, 0.0, -9.81], ..Motion::ORIGIN }])
}

/// Each kind of sensor with no errors, and its settings, at `hz`.
fn perfect() -> [(&'static str, Value); 4] {
    [
        (
            IMU,
            json!({
                "hz": 100.0,
                "accelerometer_bias_range": 0.0, "accelerometer_bias_walk": 0.0, "accelerometer_noise_density": 0.0,
                "gyroscope_bias_range": 0.0, "gyroscope_bias_walk": 0.0, "gyroscope_noise_density": 0.0,
            }),
        ),
        (GNSS, json!({ "hz": 10.0, "horizontal_sigma": 0.0, "vertical_sigma": 0.0, "velocity_noise_density": 0.0 })),
        (BAROMETER, json!({ "hz": 50.0, "bias_range": 0.0, "bias_walk": 0.0, "noise_density": 0.0 })),
        (MAGNETOMETER, json!({ "hz": 20.0, "error_sigma": 0.0 })),
    ]
}

/// A runtime with a node of every kind, of the settings given, each named as its kind and wired
/// to an attached body and listener.
fn started(name: &str, kinds: [(&str, Value); 4]) -> triq::Result<(Runtime, Body, Listener)> {
    let rt = Runtime::builder(&format!("{name}{}", std::process::id())).start()?;
    triq_algorithm_sensors::offer(&rt)?;
    for (kind, settings) in kinds.iter().cloned() {
        rt.spawn_kind(kind, kind, Placement::Dedicated, settings)?;
    }
    let (body, listener): (Body, Listener) = (rt.attach("body")?, rt.attach("listener")?);
    for (kind, _) in kinds {
        rt.connect("body/mounts", &format!("{kind}/mounts"))?;
        rt.connect(&format!("{kind}/reading"), &format!("listener/{kind}"))?;
    }
    Ok((rt, body, listener))
}

/// The next `count` samples to come to `input`, within five seconds.
fn next<T: triq::Payload + Copy>(input: &Input<T>, count: usize) -> triq::Result<Vec<T>> {
    let deadline = Instant::now() + Duration::from_secs(5);
    let mut heard = Vec::new();
    while heard.len() < count {
        match input.recv()? {
            Some(sample) => heard.push(*sample),
            None => {
                assert!(Instant::now() < deadline, "{} of {count} within five seconds", heard.len());
                std::thread::sleep(Duration::from_millis(1));
            }
        }
    }
    Ok(heard)
}

/// The node's last error, once it has one that says `what`, within five seconds.
fn reported(rt: &Runtime, node: &str, what: &str) -> String {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let problem = rt.inventory().nodes.into_iter().find(|n| n.name == node).and_then(|n| n.last_error);
        if let Some(problem) = problem.filter(|problem| problem.contains(what)) {
            return problem;
        }
        assert!(Instant::now() < deadline, "{node} reported nothing about {what} within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn every_kind_is_offered_and_reads_the_mounts_at_its_rate_with_their_times() -> triq::Result {
    let (rt, body, listener) = started("sensors", perfect())?;
    let offered: Vec<String> = rt.inventory().factories.into_iter().map(|factory| factory.kind).collect();
    assert_eq!(offered, [BAROMETER, GNSS, IMU, MAGNETOMETER]);
    for n in 0..=40 {
        body.mounts.send(at(n))?;
    }
    // A tenth of a second of a world of 400 Hz: the IMU at 100 Hz reads every fourth step, the
    // barometer at 50 Hz every eighth, the magnetometer at 20 Hz every twentieth, and the receiver
    // at 10 Hz every fortieth.
    let times = |every: u32, count: u32| (0..count).map(|k| step(every * k)).collect::<Vec<f64>>();
    let imu = next(&listener.imu, 11)?;
    assert_eq!(imu.iter().map(|reading| reading.time).collect::<Vec<_>>(), times(4, 11));
    assert!(imu.iter().all(|reading| reading.acceleration == [0.0, 0.0, -9.81] && reading.angular_rate == [0.0; 3]));
    let barometer = next(&listener.barometer, 6)?;
    assert_eq!(barometer.iter().map(|reading| reading.time).collect::<Vec<_>>(), times(8, 6));
    let pressure = earth::air(Origin::default().altitude).map_err(Error::Other)?.pressure;
    assert!(barometer.iter().all(|reading| reading.pressure == pressure));
    let magnetometer = next(&listener.magnetometer, 3)?;
    assert_eq!(magnetometer.iter().map(|reading| reading.time).collect::<Vec<_>>(), times(20, 3));
    let gnss = next(&listener.gnss, 2)?;
    assert_eq!(gnss.iter().map(|reading| reading.time).collect::<Vec<_>>(), times(40, 2));
    let origin = Origin::default();
    for reading in gnss {
        let place = (reading.latitude, reading.longitude, reading.altitude, reading.fix);
        assert_eq!(place, (origin.latitude, origin.longitude, origin.altitude, fixes::FULL));
    }
    Ok(())
}

#[test]
fn an_imus_readings_wait_for_whoever_is_late_to_hear_them() -> triq::Result {
    // Whoever integrates an IMU's readings needs every one: one lost is time it must cross with
    // the reading before. A node kept from running for half a second by a busy machine is 200
    // readings behind an IMU of 400 Hz, and an output keeps 32 for each input unless it says
    // otherwise. The IMU's keeps 256.
    let mut kinds = perfect();
    kinds[0].1["hz"] = json!(400.0);
    let (rt, body, listener) = started("sensors-wait", kinds)?;
    let late: Late = rt.attach("late")?;
    rt.connect("imu/reading", "late/imu")?;
    // Twenty-five mounts at a time, few enough to wait for a listener that keeps up; once it has
    // heard their readings the IMU has sent them, to the one that is late as well.
    for batch in 0..8 {
        for n in 0..25 {
            body.mounts.send(at(batch * 25 + n))?;
        }
        next(&listener.imu, 25)?;
    }
    let mut waiting = Vec::new();
    while let Some(reading) = late.imu.recv()? {
        waiting.push(reading.time);
    }
    assert_eq!(waiting, (0..200).map(step).collect::<Vec<f64>>());
    Ok(())
}

#[test]
fn readings_that_fall_due_together_are_all_sent_in_order() -> triq::Result {
    // A receiver at 10 Hz with a latency of a quarter second, longer than its period, and mounts
    // at 0, 0.1 and 0.2 s, then none until 1 s: the three readings fall due together at 1 s and
    // are all sent, oldest first. The one read at 1 s follows at 1.25 s.
    let mut kinds = perfect();
    kinds[1].1["latency"] = json!(0.25);
    let (_rt, body, listener) = started("sensors-late", kinds)?;
    for n in [0, 40, 80, 400, 500] {
        body.mounts.send(at(n))?;
    }
    let gnss = next(&listener.gnss, 4)?;
    assert_eq!(gnss.iter().map(|reading| reading.time).collect::<Vec<_>>(), [step(0), step(40), step(80), step(400)]);
    Ok(())
}

#[test]
fn a_mount_the_body_does_not_have_is_reported_on_the_node_and_nothing_is_sent() -> triq::Result {
    let mut kinds = perfect();
    for (_, settings) in &mut kinds {
        settings["mount"] = json!(3);
    }
    let (rt, body, listener) = started("sensors-mount", kinds)?;
    body.mounts.send(at(0))?;
    for kind in [IMU, GNSS, BAROMETER, MAGNETOMETER] {
        reported(&rt, kind, "mount 3");
    }
    assert!(listener.imu.recv()?.is_none() && listener.gnss.recv()?.is_none());
    assert!(listener.barometer.recv()?.is_none() && listener.magnetometer.recv()?.is_none());
    Ok(())
}

#[test]
fn a_setting_that_is_none_or_settings_that_make_no_sensor_are_refused() -> triq::Result {
    let rt = Runtime::builder(&format!("sensors-settings{}", std::process::id())).start()?;
    triq_algorithm_sensors::offer(&rt)?;
    for kind in [IMU, GNSS, BAROMETER, MAGNETOMETER] {
        assert!(rt.spawn_kind(kind, "misspelt", Placement::Dedicated, json!({ "mont": 1 })).is_err(), "{kind}");
        assert!(rt.spawn_kind(kind, "slow", Placement::Dedicated, json!({ "hz": -1.0 })).is_err(), "{kind}");
    }
    Ok(())
}

#[test]
fn new_settings_start_a_sensor_again_and_bad_ones_leave_the_old() -> triq::Result {
    let (rt, body, listener) = started("sensors-again", perfect())?;
    // At 100 Hz the IMU reads steps 0 and 4 of the first five.
    for n in 0..=4 {
        body.mounts.send(at(n))?;
    }
    let first = next(&listener.imu, 2)?;
    assert_eq!(first.iter().map(|reading| reading.time).collect::<Vec<_>>(), [step(0), step(4)]);
    // Refused, the IMU keeps its 100 Hz. At 200 Hz, it starts again: it reads the first mounts it
    // hears, step 5, and from there every second step, where the old one would read only step 8.
    assert!(rt.set_params(IMU, json!({ "hz": 0.0 })).is_err());
    let mut faster = perfect()[0].1.clone();
    faster["hz"] = json!(200.0);
    rt.set_params(IMU, faster)?;
    for n in 5..=9 {
        body.mounts.send(at(n))?;
    }
    let again = next(&listener.imu, 3)?;
    assert_eq!(again.iter().map(|reading| reading.time).collect::<Vec<_>>(), [step(5), step(7), step(9)]);
    Ok(())
}
