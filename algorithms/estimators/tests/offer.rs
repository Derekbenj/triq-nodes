//! The estimator as a node, on a runtime the program made, offered as the crate offers it: an
//! attached node sends it a still body's readings, and another hears its estimates and status.
use serde_json::{Value, json};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_algorithm_estimators::{GPS_HEIGHT, ROSCOPTER};
use triq_message_types::{Barometer, EstimatorStatus, Gnss, Imu, Magnetometer, Motion, fixes};
use triq_models::earth::{self, GRAVITY, Origin, Place};

#[derive(Ports)]
struct Body {
    /// Room for half a second at 400 Hz, so that a backlog of that much waits whole.
    #[port(queue = 256)]
    imu: Output<Imu>,
    gnss: Output<Gnss>,
    barometer: Output<Barometer>,
    magnetometer: Output<Magnetometer>,
}

#[derive(Ports)]
struct Listener {
    estimate: Input<Motion>,
    status: Input<EstimatorStatus>,
}

/// Readings 1/64 s apart in their own time, from 1 s: sent as fast as they go, so that no wall
/// clock could give these times. Each time's are sent together, the IMU's last.
fn at(n: u32) -> f64 {
    1.0 + f64::from(n) / 64.0
}

/// Four pressures to calibrate with, so that it finds itself with the fourth.
fn settings() -> Value {
    json!({ "pressure_readings": 4 })
}

/// What a body at rest at the world's origin, level and facing north, reads at `time`.
fn read(body: &Body, time: f64) -> triq::Result {
    read_with_a_fix(body, time, 0.0)
}

/// The same, with a receiver that has it `above` metres over the origin.
fn read_with_a_fix(body: &Body, time: f64, above: f64) -> triq::Result {
    let origin = Origin::default();
    let field = earth::magnetic_field(Place::from(origin), 2025.0).map_err(Error::Other)?;
    let air = earth::air(origin.altitude).map_err(Error::Other)?;
    body.barometer.send(Barometer { time, pressure: air.pressure, temperature: air.temperature })?;
    body.gnss.send(Gnss {
        time,
        latitude: origin.latitude,
        longitude: origin.longitude,
        altitude: origin.altitude + above,
        velocity: [0.0; 3],
        fix: fixes::FULL,
    })?;
    body.magnetometer.send(Magnetometer { time, field: field.to_array() })?;
    body.imu.send(Imu { time, acceleration: [0.0, 0.0, -GRAVITY], angular_rate: [0.0; 3] })?;
    Ok(())
}

fn started(name: &str, settings: Value) -> triq::Result<(Runtime, Body, Listener)> {
    started_as(ROSCOPTER, name, settings)
}

/// An estimator of `kind` on a runtime of its own, wired to a body and a listener.
fn started_as(kind: &str, name: &str, settings: Value) -> triq::Result<(Runtime, Body, Listener)> {
    let rt = Runtime::builder(&format!("{name}{}", std::process::id())).start()?;
    triq_algorithm_estimators::offer(&rt)?;
    rt.spawn_kind(kind, "estimator", Placement::Dedicated, settings)?;
    let (body, listener) = (rt.attach("body")?, rt.attach("listener")?);
    for sensor in ["imu", "gnss", "barometer", "magnetometer"] {
        rt.connect(&format!("body/{sensor}"), &format!("estimator/{sensor}"))?;
    }
    rt.connect("estimator/estimate", "listener/estimate")?;
    rt.connect("estimator/status", "listener/status")?;
    Ok((rt, body, listener))
}

/// The next estimate heard, and the status of its time, within five seconds. Statuses of the
/// readings before it, which had no estimate, are passed over.
fn next(listener: &Listener) -> triq::Result<(Motion, EstimatorStatus)> {
    let deadline = Instant::now() + Duration::from_secs(5);
    let estimate = loop {
        if let Some(sample) = listener.estimate.recv()? {
            break *sample;
        }
        assert!(Instant::now() < deadline, "no estimate within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    };
    loop {
        let status = next_status(listener)?;
        if status.time == estimate.time {
            return Ok((estimate, status));
        }
    }
}

/// The next status heard, within five seconds.
fn next_status(listener: &Listener) -> triq::Result<EstimatorStatus> {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        if let Some(sample) = listener.status.recv()? {
            return Ok(*sample);
        }
        assert!(Instant::now() < deadline, "no status within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// Wait until the node has taken `count` IMU readings: whatever it sends for them is sent.
fn wait_until_taken(rt: &Runtime, count: u64) {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let taken: u64 = rt
            .inventory()
            .nodes
            .into_iter()
            .filter(|node| node.name == "estimator")
            .flat_map(|node| node.inputs)
            .filter(|input| input.port.name == "imu")
            .flat_map(|input| input.sources)
            .map(|source| source.received)
            .sum();
        if taken >= count {
            return;
        }
        assert!(Instant::now() < deadline, "the node took {taken} IMU readings of {count} within five seconds");
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn it_sends_a_status_for_each_imu_reading_and_an_estimate_once_it_has_found_itself() -> triq::Result {
    let (rt, body, listener) = started("estimator", settings())?;
    assert!(rt.inventory().factories.iter().any(|factory| factory.kind == ROSCOPTER));
    for n in 0..3 {
        read(&body, at(n))?;
    }
    for n in 0..3 {
        let status = next_status(&listener)?;
        assert_eq!((status.time, status.located), (at(n), false));
    }
    wait_until_taken(&rt, 3);
    assert!(listener.estimate.recv()?.is_none());
    // With its fourth pressure it has found itself: where the body is, still and level.
    for n in 3..8 {
        read(&body, at(n))?;
    }
    for n in 3..8 {
        let (estimate, status) = next(&listener)?;
        assert_eq!((estimate.time, status.time), (at(n), at(n)));
        assert!(estimate.position.iter().chain(&estimate.velocity).all(|value| value.abs() < 1e-9), "{estimate:?}");
        assert!(status.located);
        let Origin { latitude, longitude, altitude } = Origin::default();
        assert_eq!(status.origin, [latitude, longitude, altitude]);
    }
    Ok(())
}

/// What a still body reads at 400 Hz, at reading `tick` from 1 s: the IMU every time, the
/// barometer every fourth, the magnetometer every eighth and the receiver every fortieth.
fn read_at(body: &Body, tick: u32) -> triq::Result {
    let time = 1.0 + f64::from(tick) / 400.0;
    let origin = Origin::default();
    let field = earth::magnetic_field(Place::from(origin), 2025.0).map_err(Error::Other)?;
    let air = earth::air(origin.altitude).map_err(Error::Other)?;
    if tick.is_multiple_of(8) {
        body.magnetometer.send(Magnetometer { time, field: field.to_array() })?;
    }
    if tick.is_multiple_of(4) {
        body.barometer.send(Barometer { time, pressure: air.pressure, temperature: air.temperature })?;
    }
    if tick.is_multiple_of(40) {
        let (latitude, longitude, altitude) = (origin.latitude, origin.longitude, origin.altitude);
        body.gnss.send(Gnss { time, latitude, longitude, altitude, velocity: [0.0; 3], fix: fixes::FULL })?;
    }
    body.imu.send(Imu { time, acceleration: [0.0, 0.0, -GRAVITY], angular_rate: [0.0; 3] })?;
    Ok(())
}

#[test]
fn a_backlog_of_half_a_second_is_taken_whole_and_no_reading_refused() -> triq::Result {
    // Found and going, the node is held for half a second of the readings' time, which wait in
    // its inputs: the IMU's keeps all 200, the others the newest 32. When it runs again it takes
    // them all, the IMU's first, and steps through them: the readings of the others up to the
    // newest IMU reading heard, half a second past the first it steps to, are put in at their
    // times, and none is refused.
    let (rt, body, listener) = started("estimator-backlog", json!({ "pressure_readings": 10 }))?;
    // A second of readings, a tenth of a second at a time, each taken before the next is sent.
    for tick in 0..400 {
        read_at(&body, tick)?;
        if tick % 40 == 39 {
            status_of(&listener, tick)?;
        }
    }
    rt.pause("estimator")?;
    for tick in 400..600 {
        read_at(&body, tick)?;
    }
    rt.resume("estimator")?;
    let status = status_of(&listener, 599)?;
    assert!(status.located);
    assert_eq!((status.rejected_gnss, status.rejected_barometer, status.rejected_magnetometer), (0, 0, 0));
    Ok(())
}

/// The status of the reading `read_at` sent at `tick`, within five seconds; those before it are
/// passed over.
fn status_of(listener: &Listener, tick: u32) -> triq::Result<EstimatorStatus> {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let status = next_status(listener)?;
        if status.time == 1.0 + f64::from(tick) / 400.0 {
            return Ok(status);
        }
        assert!(Instant::now() < deadline, "no status of {tick} within five seconds");
    }
}

#[test]
fn an_imu_reading_that_is_not_a_number_is_refused_and_reported() -> triq::Result {
    let (rt, body, listener) = started("estimator-nan", settings())?;
    for n in 0..4 {
        read(&body, at(n))?;
    }
    assert_eq!(next(&listener)?.0.time, at(3));
    body.imu.send(Imu { time: f64::NAN, acceleration: [0.0, 0.0, -GRAVITY], angular_rate: [0.0; 3] })?;
    read(&body, at(4))?;
    // The reading after it is answered as if it had not come.
    assert_eq!(next(&listener)?.0.time, at(4));
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let node = rt.inventory().nodes.into_iter().find(|node| node.name == "estimator").expect("the node is there");
        if node.last_error.as_deref().is_some_and(|problem| problem.contains("not a number")) {
            return Ok(());
        }
        assert!(Instant::now() < deadline, "no error about the reading within five seconds: {:?}", node.last_error);
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn settings_are_refused_when_misspelt_or_wrong_and_new_ones_take_effect() -> triq::Result {
    let rt = Runtime::builder(&format!("estimator-settings{}", std::process::id())).start()?;
    triq_algorithm_estimators::offer(&rt)?;
    assert!(rt.spawn_kind(ROSCOPTER, "misspelt", Placement::Dedicated, json!({ "pressure_reading": 4 })).is_err());
    assert!(rt.spawn_kind(ROSCOPTER, "wrong", Placement::Dedicated, json!({ "gate": -1.0 })).is_err());
    drop(rt);
    let (rt, body, listener) = started("estimator-new", settings())?;
    for n in 0..4 {
        read(&body, at(n))?;
    }
    assert_eq!(next(&listener)?.0.time, at(3));
    assert!(rt.set_params("estimator", json!({ "pressure_readings": 0 })).is_err());
    // A new origin starts it again: four more pressures before it has found itself.
    let elsewhere =
        json!({ "pressure_readings": 4, "origin": { "latitude": 40.0, "longitude": -111.0, "altitude": 1387.0 } });
    rt.set_params("estimator", elsewhere)?;
    for n in 4..7 {
        read(&body, at(n))?;
    }
    wait_until_taken(&rt, 7);
    assert!(listener.estimate.recv()?.is_none());
    read(&body, at(7))?;
    let (_, status) = next(&listener)?;
    assert_eq!((status.time, status.origin), (at(7), [40.0, -111.0, 1387.0]));
    Ok(())
}

#[test]
fn every_note_of_a_run_is_reported() -> triq::Result {
    // Found and going, the node is held while an IMU reading that is not a number comes, and then
    // one half a second after the last, past the longest gap. The run that takes both reports
    // both, the refusal and the start again, in order.
    let (rt, body, listener) = started("estimator-notes", settings())?;
    for n in 0..4 {
        read(&body, at(n))?;
    }
    assert_eq!(next(&listener)?.0.time, at(3));
    rt.pause("estimator")?;
    let still = Imu { time: at(3) + 0.5, acceleration: [0.0, 0.0, -GRAVITY], angular_rate: [0.0; 3] };
    body.imu.send(Imu { time: f64::NAN, ..still })?;
    body.imu.send(still)?;
    rt.resume("estimator")?;
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let node = rt.inventory().nodes.into_iter().find(|node| node.name == "estimator").expect("the node is there");
        let error = node.last_error.unwrap_or_default();
        if let (Some(refused), Some(again)) = (error.find("not a number"), error.find("longest gap")) {
            assert!(refused < again, "{error}");
            return Ok(());
        }
        assert!(Instant::now() < deadline, "not both notes within five seconds: {error}");
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn imu_readings_lost_before_it_could_take_them_are_said() -> triq::Result {
    // Found and going, the node is held while 300 IMU readings are sent, more than the 256 its
    // input keeps: the 44 oldest are overwritten before it hears them. When it runs again it says
    // how many were lost, and crosses them as a gap.
    let (rt, body, listener) = started("estimator-lost", json!({ "pressure_readings": 10 }))?;
    for tick in 0..400 {
        read_at(&body, tick)?;
        if tick % 40 == 39 {
            status_of(&listener, tick)?;
        }
    }
    rt.pause("estimator")?;
    for tick in 400..700 {
        let time = 1.0 + f64::from(tick) / 400.0;
        body.imu.send(Imu { time, acceleration: [0.0, 0.0, -GRAVITY], angular_rate: [0.0; 3] })?;
    }
    rt.resume("estimator")?;
    assert!(status_of(&listener, 699)?.located);
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let node = rt.inventory().nodes.into_iter().find(|node| node.name == "estimator").expect("the node is there");
        let error = node.last_error.unwrap_or_default();
        if error.contains("44 IMU readings") && error.contains("lost") {
            return Ok(());
        }
        assert!(Instant::now() < deadline, "not said within five seconds: {error}");
        std::thread::sleep(Duration::from_millis(1));
    }
}

/// The estimate's down once a still body has read sixteen times, the last eight with a receiver
/// that has it a centimetre higher than before, for an estimator of `kind`.
fn down_with_a_centimetre_more_altitude(kind: &str, name: &str) -> triq::Result<f64> {
    let (_rt, body, listener) = started_as(kind, name, settings())?;
    for n in 0..16 {
        read_with_a_fix(&body, at(n), if n < 8 { 0.0 } else { 0.01 })?;
    }
    let mut down = 0.0;
    for _ in 3..16 {
        down = next(&listener)?.0.position[2];
    }
    Ok(down)
}

#[test]
fn either_kind_stands_where_the_other_does_and_one_of_them_reads_the_receivers_altitude() -> triq::Result {
    // The same ports, the same settings, the same readings: the barometer's say the body has not
    // moved, and the receiver's that it is a centimetre higher. ROScopter's own does not read the
    // altitude, and stays. The other does, and rises by a part of the centimetre, since the
    // barometer says otherwise.
    let roscopters = down_with_a_centimetre_more_altitude(ROSCOPTER, "barometers")?;
    let gps_height = down_with_a_centimetre_more_altitude(GPS_HEIGHT, "gpsheight")?;
    assert!(roscopters.abs() < 1e-9, "{roscopters} m");
    assert!(gps_height < -1e-3 && gps_height > -0.01, "{gps_height} m");
    Ok(())
}
