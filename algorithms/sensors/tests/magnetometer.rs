//! The magnetometer: the earth's field at the world's origin, along its mount's axes, with its
//! error and without, and what it refuses.
use glam::{DQuat, DVec3};
use serde_json::json;
use std::f64::consts::{E, FRAC_PI_2};
use triq_algorithm_sensors::{Magnetometer, MagnetometerSettings};
use triq_message_types as wire;
use triq_models::earth::{self, Origin, Place};

/// Settings with no error at all.
fn perfect() -> MagnetometerSettings {
    MagnetometerSettings { error_sigma: 0.0, ..MagnetometerSettings::default() }
}

/// The mounts of a body with one mount, facing as `attitude` turns it, at `time`.
fn mounts(time: f64, attitude: DQuat) -> wire::Mounts {
    wire::Mounts::new(&[wire::Motion { time, attitude: attitude.to_array(), ..wire::Motion::ORIGIN }])
}

/// The time of step `n` of a world of 400 steps a second.
fn step(n: u32) -> f64 {
    f64::from(n) * (1.0 / 400.0)
}

/// The earth's field at `origin` on `date`: north, east and down, in tesla.
fn field(origin: Origin, date: f64) -> Result<DVec3, String> {
    earth::magnetic_field(Place::from(origin), date)
}

fn read(settings: MagnetometerSettings, attitude: DQuat) -> Result<DVec3, String> {
    let reading = Magnetometer::new(settings)?.read(&mounts(0.0, attitude))?.ok_or("no reading")?;
    Ok(DVec3::from_array(reading.field))
}

/// `a` and `b` are the same field, but for rounding in the turn.
fn same(a: DVec3, b: DVec3) -> bool {
    (a - b).length() < 1e-9 * b.length()
}

#[test]
fn with_no_error_a_mount_facing_north_and_level_reads_the_field_north_east_and_down() -> Result<(), String> {
    let reading = Magnetometer::new(perfect())?.read(&mounts(1.5, DQuat::IDENTITY))?.ok_or("no reading")?;
    assert_eq!(reading.time, 1.5);
    let expected = field(Origin::default(), 2025.0)?;
    assert!(same(DVec3::from_array(reading.field), expected), "{:?}, not {expected}", reading.field);
    // At Provo the field is about 50 µT, dipping some 65° below level and pointing 10° to 11°
    // east of north (NOAA's calculator, for 2025).
    let field = DVec3::from_array(reading.field);
    assert!((45e-6..55e-6).contains(&field.length()), "{field}");
    assert!((60f64..70.0).contains(&earth::inclination(field).to_degrees()), "{field}");
    assert!((10f64..12.0).contains(&earth::declination(field).to_degrees()), "{field}");
    Ok(())
}

#[test]
fn with_no_error_a_mount_turned_reads_the_field_along_its_own_axes() -> Result<(), String> {
    let north_east_down = field(Origin::default(), 2025.0)?;
    let DVec3 { x: north, y: east, z: down } = north_east_down;
    // Facing east, its front is east, its right south and its down down.
    let facing_east = read(perfect(), DQuat::from_rotation_z(FRAC_PI_2))?;
    assert!(same(facing_east, DVec3::new(east, -north, down)), "{facing_east}");
    // Pitched up facing north, its front is up, its right east and its down north.
    let pitched_up = read(perfect(), DQuat::from_rotation_y(FRAC_PI_2))?;
    assert!(same(pitched_up, DVec3::new(-down, east, north)), "{pitched_up}");
    Ok(())
}

#[test]
fn the_field_is_the_one_at_the_origin_on_the_date() -> Result<(), String> {
    // South of the equator the field points up; and it moves year by year.
    let south = Origin { latitude: -40.0, longitude: 175.0, altitude: 0.0 };
    let reading = read(MagnetometerSettings { origin: south, ..perfect() }, DQuat::IDENTITY)?;
    assert!(same(reading, field(south, 2025.0)?) && reading.z < 0.0, "{reading}");
    let reading = read(MagnetometerSettings { date: 2029.5, ..perfect() }, DQuat::IDENTITY)?;
    assert!(same(reading, field(Origin::default(), 2029.5)?), "{reading}");
    assert!((reading - field(Origin::default(), 2025.0)?).length() > 1e-8);
    Ok(())
}

#[test]
fn an_attitude_that_is_not_quite_of_length_1_is_taken_as_the_turn_it_is() -> Result<(), String> {
    let facing_east = DQuat::from_rotation_z(FRAC_PI_2);
    let long = DQuat::from_array(facing_east.to_array().map(|part| part * 1.001));
    assert!(same(read(perfect(), long)?, read(perfect(), facing_east)?));
    Ok(())
}

/// The fields `magnetometer` reads of a mount facing north at the origin over `seconds` of a
/// world of 400 steps a second, less the earth's field there.
fn errors(magnetometer: &mut Magnetometer, seconds: f64) -> Result<Vec<[f64; 3]>, String> {
    let truth = field(Origin::default(), 2025.0)?;
    let mut errors = Vec::new();
    for n in 0..=(seconds * 400.0).round() as u32 {
        if let Some(reading) = magnetometer.read(&mounts(step(n), DQuat::IDENTITY))? {
            errors.push((DVec3::from_array(reading.field) - truth).to_array());
        }
    }
    Ok(errors)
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
fn its_error_has_its_steady_variance_and_its_time_constant_at_any_rate() -> Result<(), String> {
    // A steady σ of 200 nT and a time constant of 0.2 s, over 1000 s. Readings τ apart are e^-1
    // alike: at 50 Hz, 10 readings apart, and at 10 Hz, 2. The standard errors are those of a
    // first-order autoregressive process whose readings are ρ = e^(-1/(hz·τ)) alike: σ²·√(2(1 +
    // ρ²)/(n(1 - ρ²))) for the variance, and Bartlett's for the correlation at a lag of k,
    // √((1/n)((1 + ρ²)(1 - ρ^2k)/(1 - ρ²) - 2kρ^2k)).
    let (sigma, time_constant) = (200e-9, 0.2);
    let settings = MagnetometerSettings { error_sigma: sigma, error_time_constant: time_constant, ..perfect() };
    for hz in [50.0, 10.0] {
        let errors = errors(&mut Magnetometer::new(MagnetometerSettings { hz, ..settings })?, 1000.0)?;
        let (n, lag) = (errors.len() as f64, (hz * time_constant).round() as usize);
        let (rho2, k) = ((-2.0 / (hz * time_constant)).exp(), lag as f64);
        let variance_error = (2.0 * (1.0 + rho2) / (n * (1.0 - rho2))).sqrt();
        let rho2k = rho2.powf(k);
        let correlation_error = (((1.0 + rho2) * (1.0 - rho2k) / (1.0 - rho2) - 2.0 * k * rho2k) / n).sqrt();
        for axis in 0..3 {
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
fn its_first_reading_has_its_error_already() -> Result<(), String> {
    // ROSflight's sends its error before it steps it, and its error starts at 0: its first
    // reading is exact. This one's error starts steady.
    let first = errors(&mut Magnetometer::new(MagnetometerSettings::default())?, 0.0)?;
    assert!(first[0].iter().all(|error| *error != 0.0), "{first:?}");
    Ok(())
}

#[test]
fn the_same_seed_reads_the_same_and_another_seed_does_not() -> Result<(), String> {
    let read =
        |seed| errors(&mut Magnetometer::new(MagnetometerSettings { seed, ..MagnetometerSettings::default() })?, 0.5);
    assert_eq!(read(1)?, read(1)?);
    assert_ne!(read(1)?, read(2)?);
    Ok(())
}

#[test]
fn a_magnetometer_reads_at_its_own_rate_and_time_that_goes_back_starts_it_again() -> Result<(), String> {
    // At its default 50 Hz on a world of 400 Hz, every eighth step. When the world starts again,
    // it reads as it did the first time.
    let mut magnetometer = Magnetometer::new(MagnetometerSettings::default())?;
    let read = |magnetometer: &mut Magnetometer| -> Result<Vec<wire::Magnetometer>, String> {
        let mut readings = Vec::new();
        for n in 0..=80 {
            readings.extend(magnetometer.read(&mounts(step(n), DQuat::IDENTITY))?);
        }
        Ok(readings)
    };
    let first = read(&mut magnetometer)?;
    let times: Vec<f64> = first.iter().map(|reading| reading.time).collect();
    assert_eq!(times, (0..=10).map(|n| step(8 * n)).collect::<Vec<f64>>());
    assert_eq!(first, read(&mut magnetometer)?);
    Ok(())
}

#[test]
fn a_missing_mount_a_mount_that_is_not_finite_and_one_that_faces_no_way_are_reported_and_not_read() -> Result<(), String>
{
    let mut magnetometer = Magnetometer::new(MagnetometerSettings { mount: 3, ..perfect() })?;
    let problem = magnetometer.read(&mounts(0.0, DQuat::IDENTITY)).err().ok_or("a body without mount 3 was read")?;
    assert!(problem.contains("mount 3"), "{problem}");
    let mut magnetometer = Magnetometer::new(perfect())?;
    let broken = wire::Mounts::new(&[wire::Motion { attitude: [0.0, 0.0, f64::NAN, 1.0], ..wire::Motion::ORIGIN }]);
    let problem = magnetometer.read(&broken).err().ok_or("a mount that is not finite was read")?;
    assert!(problem.contains("finite"), "{problem}");
    let nowhere = wire::Mounts::new(&[wire::Motion { attitude: [0.0; 4], ..wire::Motion::ORIGIN }]);
    let problem = magnetometer.read(&nowhere).err().ok_or("a mount that faces no way was read")?;
    assert!(problem.contains("attitude"), "{problem}");
    // Neither changed anything: the next mounts are its first reading.
    assert!(magnetometer.read(&mounts(0.0, DQuat::IDENTITY))?.is_some());
    Ok(())
}

#[test]
fn an_attitude_whose_length_is_not_a_finite_number_more_than_0_is_refused() -> Result<(), String> {
    // 1e200 squared is past the largest f64, and 1e-200 squared is less than the smallest: the
    // length of one is infinite and of the other 0, and neither can be made a turn.
    let mut magnetometer = Magnetometer::new(perfect())?;
    for attitude in [[0.0, 0.0, 0.0, 1e200], [0.0, 0.0, 0.0, 1e-200], [1e200, 1e200, 0.0, 0.0]] {
        let refused = wire::Mounts::new(&[wire::Motion { attitude, ..wire::Motion::ORIGIN }]);
        let problem = magnetometer.read(&refused).err().ok_or(format!("the attitude {attitude:?} was read"))?;
        assert!(problem.contains("attitude"), "{problem}");
    }
    Ok(())
}

#[test]
fn the_defaults_are_the_references_numbers_at_its_rate() {
    // ROSflight's standalone_sim_params.yaml, for its magnetometer at 50 Hz: its error steps as
    // x ← e^(-kT)·x + T·s·n, with k = 7 /s, T = 1/50 s and s = 3e-6 T. That is a Gauss–Markov
    // error of time constant 1/k and steady σ = T·s/√(1 - e^(-2kT)), 121.4 nT.
    let defaults = MagnetometerSettings::default();
    assert_eq!((defaults.mount, defaults.hz, defaults.seed), (0, 50.0, 0));
    assert_eq!((defaults.origin, defaults.date), (Origin::default(), 2025.0));
    let (k, period, s): (f64, f64, f64) = (7.0, 1.0 / 50.0, 3e-6);
    let steady = period * s / (1.0 - (-2.0 * k * period).exp()).sqrt();
    assert!((defaults.error_sigma - steady).abs() < 1e-11, "{} T, not {steady} T", defaults.error_sigma);
    assert!((defaults.error_time_constant - 1.0 / k).abs() < 1e-15);
}

#[test]
fn settings_left_out_keep_their_defaults_and_a_setting_that_is_none_is_refused() {
    let given: MagnetometerSettings = serde_json::from_value(json!({ "date": 2027.25 })).expect("these are settings");
    assert_eq!(given, MagnetometerSettings { date: 2027.25, ..MagnetometerSettings::default() });
    assert!(serde_json::from_value::<MagnetometerSettings>(json!({ "year": 2027.0 })).is_err());
}

#[test]
fn settings_that_make_no_magnetometer_are_refused_by_name() {
    let at_a_pole = Origin { latitude: 90.0, ..Origin::default() };
    let refused = [
        ("hz", MagnetometerSettings { hz: 0.0, ..MagnetometerSettings::default() }),
        ("mount", MagnetometerSettings { mount: 8, ..MagnetometerSettings::default() }),
        ("date", MagnetometerSettings { date: 2031.0, ..MagnetometerSettings::default() }),
        ("date", MagnetometerSettings { date: f64::NAN, ..MagnetometerSettings::default() }),
        ("error_sigma", MagnetometerSettings { error_sigma: -1e-7, ..MagnetometerSettings::default() }),
        ("error_time_constant", MagnetometerSettings { error_time_constant: 0.0, ..MagnetometerSettings::default() }),
        ("pole", MagnetometerSettings { origin: at_a_pole, ..MagnetometerSettings::default() }),
    ];
    for (name, settings) in refused {
        match Magnetometer::new(settings) {
            Ok(_) => panic!("{settings:?} made a magnetometer"),
            Err(problem) => assert!(problem.contains(name), "{problem} does not name {name}"),
        }
    }
}
