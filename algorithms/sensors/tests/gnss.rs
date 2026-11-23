//! The satellite receiver: where its mount is on the earth and how fast it goes, with its errors
//! and without, when its readings are sent, and what it refuses.
use glam::{DQuat, DVec3};
use serde_json::json;
use std::f64::consts::{E, FRAC_PI_2};
use triq_algorithm_sensors::{Gnss, GnssSettings};
use triq_message_types::{self as wire, fixes};
use triq_models::earth::{Origin, Place};

/// Settings with no errors at all.
fn perfect() -> GnssSettings {
    GnssSettings { horizontal_sigma: 0.0, vertical_sigma: 0.0, velocity_noise_density: 0.0, ..GnssSettings::default() }
}

/// A mount at `position` going at `velocity`, north, east and down, at `time`.
fn moving(time: f64, position: DVec3, velocity: DVec3) -> wire::Motion {
    wire::Motion { time, position: position.to_array(), velocity: velocity.to_array(), ..wire::Motion::ORIGIN }
}

/// The mounts of a body with one mount, still at the origin at `time`.
fn still(time: f64) -> wire::Mounts {
    wire::Mounts::new(&[moving(time, DVec3::ZERO, DVec3::ZERO)])
}

/// The time of step `n` of a world of `hz` steps a second.
fn step(n: u32, hz: f64) -> f64 {
    f64::from(n) * (1.0 / hz)
}

/// What `gnss` sends over `seconds` of a world of `world` steps a second, with the step each was
/// sent at, for a mount still at the origin.
fn run(gnss: &mut Gnss, world: f64, seconds: f64) -> Result<Vec<(u32, wire::Gnss)>, String> {
    let mut sent = Vec::new();
    for n in 0..=(seconds * world).round() as u32 {
        sent.extend(gnss.read(&still(step(n, world)))?.into_iter().map(|reading| (n, reading)));
    }
    Ok(sent)
}

/// Where each reading puts the mount, from the default origin, in metres north, east and down.
fn positions(sent: &[(u32, wire::Gnss)]) -> Result<Vec<DVec3>, String> {
    let origin = Origin::default();
    let place = |reading: &wire::Gnss| Place {
        latitude: reading.latitude,
        longitude: reading.longitude,
        altitude: reading.altitude,
    };
    sent.iter().map(|(_, reading)| origin.position(place(reading))).collect()
}

#[test]
fn with_no_errors_a_receiver_reads_the_place_the_earth_gives_its_mount_and_its_velocity() -> Result<(), String> {
    // A kilometre to the north-east of the origin and 100 m up, going 5 m/s north, 2 m/s west and
    // 1 m/s down: at 1487 m, and where the earth's flat map puts it.
    let away = 1000.0 / 2.0_f64.sqrt();
    let position = DVec3::new(away, away, -100.0);
    let velocity = DVec3::new(5.0, -2.0, 1.0);
    let mut gnss = Gnss::new(perfect())?;
    let sent = gnss.read(&wire::Mounts::new(&[moving(7.0, position, velocity)]))?;
    let place = Origin::default().place(position)?;
    let expected = wire::Gnss {
        time: 7.0,
        latitude: place.latitude,
        longitude: place.longitude,
        altitude: 1487.0,
        velocity: [5.0, -2.0, 1.0],
        fix: fixes::FULL,
    };
    assert_eq!(sent, [expected]);
    // North moves the latitude and east the longitude, each by 707 m over the length of a degree
    // there, worked by hand from WGS84's radii at 40.25° and 1387 m: 111 064 m of latitude, and
    // 85 105 m of longitude. That is 0.006 367° and 0.008 309°.
    assert!((place.latitude - Origin::default().latitude - 0.006_367).abs() < 0.000_001, "{place:?}");
    assert!((place.longitude - Origin::default().longitude - 0.008_309).abs() < 0.000_001, "{place:?}");
    Ok(())
}

#[test]
fn the_velocity_and_its_noise_are_along_north_east_and_down_whichever_way_the_mount_faces() -> Result<(), String> {
    // A receiver measures how fast it goes over the earth, and knows nothing of which way its
    // mount faces. So two receivers of one seed read the same, facing north or east; ROSflight's
    // adds its noise along the body's axes and turns it, and they would not.
    let velocity = DVec3::new(5.0, 0.0, 0.0);
    let facing = |attitude: DQuat, time: f64| {
        let mount = wire::Motion { attitude: attitude.to_array(), ..moving(time, DVec3::ZERO, velocity) };
        wire::Mounts::new(&[mount])
    };
    let (mut north, mut east) = (Gnss::new(GnssSettings::default())?, Gnss::new(GnssSettings::default())?);
    for n in 0..=40 {
        let (time, east_turn) = (step(n, 400.0), DQuat::from_rotation_z(FRAC_PI_2));
        assert_eq!(north.read(&facing(DQuat::IDENTITY, time))?, east.read(&facing(east_turn, time))?);
    }
    Ok(())
}

#[test]
fn the_place_the_earth_cannot_give_is_reported_and_not_read() -> Result<(), String> {
    // 6000 km north of the default origin is past the pole.
    let mut gnss = Gnss::new(perfect())?;
    let past_the_pole = wire::Mounts::new(&[moving(0.0, DVec3::new(6.0e6, 0.0, 0.0), DVec3::ZERO)]);
    let problem = gnss.read(&past_the_pole).err().ok_or("a place past the pole was read")?;
    assert!(problem.contains("pole"), "{problem}");
    Ok(())
}

/// `estimate` is within five standard errors of `expected`.
fn near(what: &str, estimate: f64, expected: f64, standard_error: f64) {
    let allowed = 5.0 * standard_error;
    assert!((estimate - expected).abs() <= allowed, "{what} is {estimate}, not {expected} ± {allowed}");
}

fn mean_square(values: &[f64]) -> f64 {
    values.iter().map(|value| value * value).sum::<f64>() / values.len() as f64
}

/// How alike each number is to the one `lag` after it, for numbers whose mean is 0.
fn correlation(values: &[f64], lag: usize) -> f64 {
    let products: f64 = values.iter().zip(&values[lag..]).map(|(a, b)| a * b).sum();
    products / (values.len() - lag) as f64 / mean_square(values)
}

#[test]
fn its_position_error_has_its_steady_variance_and_its_time_constant_at_any_rate() -> Result<(), String> {
    // A steady σ of 2 m north and east each, and 3 m down, and a time constant of 1 s, over 4000 s of
    // a world of 20 steps a second. Readings τ apart are e^-1 alike: at 10 Hz, 10 readings apart,
    // and at 2 Hz, 2. The standard errors are those of a first-order autoregressive process whose
    // readings are ρ = e^(-1/(hz·τ)) alike: σ²·√(2(1 + ρ²)/(n(1 - ρ²))) for the variance, and
    // Bartlett's for the correlation at a lag of k, √((1/n)((1 + ρ²)(1 - ρ^2k)/(1 - ρ²) - 2kρ^2k)).
    let time_constant = 1.0;
    let settings =
        GnssSettings { horizontal_sigma: 2.0, vertical_sigma: 3.0, error_time_constant: time_constant, ..perfect() };
    for hz in [10.0, 2.0] {
        let errors = positions(&run(&mut Gnss::new(GnssSettings { hz, ..settings })?, 20.0, 4000.0)?)?;
        let (n, lag) = (errors.len() as f64, (hz * time_constant).round() as usize);
        let (rho2, k) = ((-2.0 / (hz * time_constant)).exp(), lag as f64);
        let variance_error = (2.0 * (1.0 + rho2) / (n * (1.0 - rho2))).sqrt();
        let rho2k = rho2.powf(k);
        let correlation_error = (((1.0 + rho2) * (1.0 - rho2k) / (1.0 - rho2) - 2.0 * k * rho2k) / n).sqrt();
        for (axis, sigma) in [(0, 2.0), (1, 2.0), (2, 3.0)] {
            let values: Vec<f64> = errors.iter().map(|error| error[axis]).collect();
            let what = format!("the variance of axis {axis} at {hz} Hz");
            near(&what, mean_square(&values) / (sigma * sigma), 1.0, variance_error);
            let what = format!("the correlation of axis {axis} at {hz} Hz, τ apart");
            near(&what, correlation(&values, lag), 1.0 / E, correlation_error);
        }
    }
    Ok(())
}

#[test]
fn its_velocity_noise_has_the_variance_its_density_gives_at_its_rate() -> Result<(), String> {
    // A density of 0.1 m/s per √Hz gives a variance of N²·hz a reading: 0.1 (m/s)² at 10 Hz and
    // 0.05 at 5 Hz. Of n readings the mean square has a standard error of σ²·√(2/n).
    let settings = GnssSettings { velocity_noise_density: 0.1, ..perfect() };
    for hz in [10.0, 5.0] {
        let sent = run(&mut Gnss::new(GnssSettings { hz, ..settings })?, 20.0, 10_000.0 / hz)?;
        let variance = 0.01 * hz;
        for axis in 0..3 {
            let values: Vec<f64> = sent.iter().map(|(_, reading)| reading.velocity[axis]).collect();
            let what = format!("the variance of axis {axis} at {hz} Hz");
            near(&what, mean_square(&values), variance, variance * (2.0 / values.len() as f64).sqrt());
        }
    }
    Ok(())
}

#[test]
fn the_same_seed_reads_the_same_and_another_seed_does_not() -> Result<(), String> {
    let read = |seed| run(&mut Gnss::new(GnssSettings { seed, ..GnssSettings::default() })?, 400.0, 1.0);
    assert_eq!(read(1)?, read(1)?);
    assert_ne!(read(1)?, read(2)?);
    Ok(())
}

#[test]
fn a_receiver_reads_at_its_own_rate_and_sends_at_once_with_no_latency() -> Result<(), String> {
    // At its default 10 Hz on a world of 400 Hz: every fortieth step, each sent at the step it
    // was read at.
    let sent = run(&mut Gnss::new(GnssSettings::default())?, 400.0, 1.0)?;
    let expected: Vec<(u32, f64)> = (0..=10).map(|n| (40 * n, step(40 * n, 400.0))).collect();
    assert_eq!(sent.iter().map(|(n, reading)| (*n, reading.time)).collect::<Vec<_>>(), expected);
    Ok(())
}

#[test]
fn with_a_latency_readings_are_sent_that_much_later_in_order_with_the_time_they_were_read_at() -> Result<(), String> {
    // A quarter of a second, more than the tenth between readings: on a world of 400 Hz, the
    // reading of step 40n is sent at step 40n + 100, and keeps its own time.
    let mut gnss = Gnss::new(GnssSettings { latency: 0.25, ..GnssSettings::default() })?;
    let sent = run(&mut gnss, 400.0, 2.0)?;
    let expected: Vec<(u32, f64)> = (0..=17).map(|n| (40 * n + 100, step(40 * n, 400.0))).collect();
    assert_eq!(sent.iter().map(|(n, reading)| (*n, reading.time)).collect::<Vec<_>>(), expected);
    // What is sent late is what would have been sent at once.
    let at_once = run(&mut Gnss::new(GnssSettings::default())?, 400.0, 2.0)?;
    assert!(sent.iter().zip(&at_once).all(|((_, late), (_, now))| late == now));
    Ok(())
}

#[test]
fn a_latency_that_is_not_a_whole_number_of_steps_is_sent_at_the_first_step_after_it() -> Result<(), String> {
    // 11 ms on a world of 400 Hz is 4.4 steps: each reading is sent 5 steps after it was read.
    let mut gnss = Gnss::new(GnssSettings { latency: 0.011, ..GnssSettings::default() })?;
    let sent = run(&mut gnss, 400.0, 1.0)?;
    let expected: Vec<(u32, f64)> = (0..=9).map(|n| (40 * n + 5, step(40 * n, 400.0))).collect();
    assert_eq!(sent.iter().map(|(n, reading)| (*n, reading.time)).collect::<Vec<_>>(), expected);
    Ok(())
}

#[test]
fn a_latency_of_a_whole_number_of_steps_is_sent_at_that_step_however_the_times_round() -> Result<(), String> {
    // 50 ms on a world of 400 Hz is 20 steps. In floating point, the time of step 40 and 0.05
    // add up to a hair more than the time of step 60, and so at several other steps: the
    // reading is sent at step 60 all the same, not a step late.
    let mut gnss = Gnss::new(GnssSettings { latency: 0.05, ..GnssSettings::default() })?;
    assert!(step(40, 400.0) + 0.05 > step(60, 400.0));
    let sent = run(&mut gnss, 400.0, 10.0)?;
    let expected: Vec<(u32, f64)> = (0..100).map(|n| (40 * n + 20, step(40 * n, 400.0))).collect();
    assert_eq!(sent.iter().map(|(n, reading)| (*n, reading.time)).collect::<Vec<_>>(), expected);
    Ok(())
}

#[test]
fn readings_held_across_a_gap_in_the_mounts_are_all_sent_in_order_when_it_ends() -> Result<(), String> {
    // With a latency of 0.25 s, mounts at 0, 0.1 and 0.2 s, and then none until 1 s: the three
    // readings come together, oldest first, followed by the one read at 1 s when it is due.
    let mut gnss = Gnss::new(GnssSettings { latency: 0.25, ..perfect() })?;
    for time in [0.0, 0.1, 0.2] {
        assert!(gnss.read(&still(time))?.is_empty());
    }
    let times = |sent: Vec<wire::Gnss>| sent.iter().map(|reading| reading.time).collect::<Vec<f64>>();
    assert_eq!(times(gnss.read(&still(1.0))?), [0.0, 0.1, 0.2]);
    assert_eq!(times(gnss.read(&still(1.25))?), [1.0]);
    Ok(())
}

#[test]
fn time_that_goes_back_starts_the_receiver_again_and_what_it_held_is_dropped() -> Result<(), String> {
    // With a latency of 0.25 s, readings of the last quarter second are still held when the world
    // starts again. They are of a world that is gone: the new one sends only its own, as a new
    // receiver of the same seed does.
    let settings = GnssSettings { latency: 0.25, ..GnssSettings::default() };
    let mut gnss = Gnss::new(settings)?;
    let first = run(&mut gnss, 400.0, 1.0)?;
    assert_eq!(first.last().map(|(_, reading)| reading.time), Some(step(280, 400.0)));
    let again = run(&mut gnss, 400.0, 1.0)?;
    assert_eq!(again, first);
    Ok(())
}

#[test]
fn a_missing_mount_and_a_mount_that_is_not_finite_are_reported_and_not_read() -> Result<(), String> {
    let mut gnss = Gnss::new(GnssSettings { mount: 1, ..perfect() })?;
    let problem = gnss.read(&still(0.0)).err().ok_or("a body without mount 1 was read")?;
    assert!(problem.contains("mount 1"), "{problem}");
    let mut gnss = Gnss::new(perfect())?;
    let broken = wire::Mounts::new(&[moving(0.0, DVec3::ZERO, DVec3::new(0.0, f64::NAN, 0.0))]);
    let problem = gnss.read(&broken).err().ok_or("a mount that is not finite was read")?;
    assert!(problem.contains("finite"), "{problem}");
    // It changed nothing: the next mounts are its first reading.
    assert_eq!(gnss.read(&still(0.0))?.len(), 1);
    Ok(())
}

#[test]
fn the_defaults_are_the_references_numbers_at_its_rate() {
    // ROSflight's standalone_sim_params.yaml, for its receiver at 10 Hz: its position error steps
    // as x ← e^(-kT)·x + T·s·n, with k = 1/1100 /s, T = 1/10 s, and s = 0.21 north and east and
    // 0.4 down. That is a Gauss–Markov error of time constant 1/k and steady σ = T·s/√(1 - e^(-2kT)):
    // 1.557 m and 2.967 m. Its velocity noise is 0.01 m/s a reading, which is N·√10.
    let defaults = GnssSettings::default();
    assert_eq!((defaults.mount, defaults.hz, defaults.seed), (0, 10.0, 0));
    assert_eq!((defaults.origin, defaults.latency), (Origin::default(), 0.0));
    let (k, period): (f64, f64) = (1.0 / 1100.0, 0.1);
    let steady = |s: f64| period * s / (1.0 - (-2.0 * k * period).exp()).sqrt();
    assert!((defaults.horizontal_sigma - steady(0.21)).abs() < 1e-4, "{} m", defaults.horizontal_sigma);
    assert!((defaults.vertical_sigma - steady(0.4)).abs() < 1e-4, "{} m", defaults.vertical_sigma);
    assert_eq!(defaults.error_time_constant, 1100.0);
    assert!((defaults.velocity_noise_density * 10.0_f64.sqrt() - 0.01).abs() < 1e-6);
}

#[test]
fn settings_left_out_keep_their_defaults_and_a_setting_that_is_none_is_refused() {
    let given: GnssSettings = serde_json::from_value(json!({ "latency": 0.2 })).expect("these are settings");
    assert_eq!(given, GnssSettings { latency: 0.2, ..GnssSettings::default() });
    assert!(serde_json::from_value::<GnssSettings>(json!({ "delay": 0.2 })).is_err());
}

#[test]
fn a_latency_of_up_to_a_second_is_taken() -> Result<(), String> {
    // A receiver's own latency is some tens to a few hundred milliseconds. A second is more than
    // any, and so a receiver holds no more than a second of its readings.
    Gnss::new(GnssSettings { latency: 1.0, ..GnssSettings::default() })?;
    Ok(())
}

#[test]
fn settings_that_make_no_receiver_are_refused_by_name() {
    let at_a_pole = Origin { latitude: -90.0, ..Origin::default() };
    let refused = [
        ("hz", GnssSettings { hz: f64::NAN, ..GnssSettings::default() }),
        ("mount", GnssSettings { mount: 100, ..GnssSettings::default() }),
        ("horizontal_sigma", GnssSettings { horizontal_sigma: -1.0, ..GnssSettings::default() }),
        ("vertical_sigma", GnssSettings { vertical_sigma: f64::INFINITY, ..GnssSettings::default() }),
        ("error_time_constant", GnssSettings { error_time_constant: -1.0, ..GnssSettings::default() }),
        ("velocity_noise_density", GnssSettings { velocity_noise_density: -0.1, ..GnssSettings::default() }),
        ("latency", GnssSettings { latency: -0.1, ..GnssSettings::default() }),
        ("latency", GnssSettings { latency: f64::NAN, ..GnssSettings::default() }),
        ("latency", GnssSettings { latency: 1.001, ..GnssSettings::default() }),
        ("pole", GnssSettings { origin: at_a_pole, ..GnssSettings::default() }),
    ];
    for (name, settings) in refused {
        match Gnss::new(settings) {
            Ok(_) => panic!("{settings:?} made a receiver"),
            Err(problem) => assert!(problem.contains(name), "{problem} does not name {name}"),
        }
    }
}
