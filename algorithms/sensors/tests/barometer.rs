//! The barometer: the standard air's pressure at its mount's altitude, with its errors and
//! without, and what it refuses.
use serde_json::json;
use triq_algorithm_sensors::{Barometer, BarometerSettings};
use triq_message_types as wire;
use triq_models::earth::{self, Origin};

/// Settings with no errors at all.
fn perfect() -> BarometerSettings {
    BarometerSettings { bias_range: 0.0, bias_walk: 0.0, noise_density: 0.0, ..BarometerSettings::default() }
}

/// The mounts of a body with one mount, `up` metres above the world's origin at `time`.
fn mounts(time: f64, up: f64) -> wire::Mounts {
    wire::Mounts::new(&[wire::Motion { time, position: [10.0, -20.0, -up], ..wire::Motion::ORIGIN }])
}

/// The time of step `n` of a world of 400 steps a second.
fn step(n: u32) -> f64 {
    f64::from(n) * (1.0 / 400.0)
}

/// The pressures `barometer` reads of a mount still at the origin over `seconds` of a world of
/// 400 steps a second, less the standard air's there.
fn errors(barometer: &mut Barometer, seconds: f64) -> Result<Vec<f64>, String> {
    let truth = earth::air(Origin::default().altitude)?.pressure;
    let mut errors = Vec::new();
    for n in 0..=(seconds * 400.0).round() as u32 {
        errors.extend(barometer.read(&mounts(step(n), 0.0))?.map(|reading| reading.pressure - truth));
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

#[test]
fn with_no_errors_a_barometer_reads_the_standard_air_at_its_altitude() -> Result<(), String> {
    // 100 m above the default origin, 1487 m above sea level: the standard's temperature there is
    // 288.15 - 0.0065·1487 = 278.4845 K, and its pressure 101 325·(278.4845/288.15)^5.255 876
    // = 84 690.98 Pa, worked by hand from the standard's constants.
    let reading = Barometer::new(perfect())?.read(&mounts(3.0, 100.0))?.ok_or("no reading")?;
    assert_eq!(reading.time, 3.0);
    assert!((reading.temperature - 278.4845).abs() < 1e-9, "{} K", reading.temperature);
    assert!((reading.pressure - 84_690.98).abs() < 0.01, "{} Pa", reading.pressure);
    assert_eq!(reading.pressure, earth::air(1487.0)?.pressure);
    Ok(())
}

#[test]
fn the_altitude_is_the_origins_less_the_mounts_down() -> Result<(), String> {
    // With the origin at sea level, a mount at the origin reads the standard's sea level, and one
    // 1000 m down, below sea level, reads the air 1000 m below it.
    let at_sea_level = BarometerSettings { origin: Origin { altitude: 0.0, ..Origin::default() }, ..perfect() };
    let reading = Barometer::new(at_sea_level)?.read(&mounts(0.0, 0.0))?.ok_or("no reading")?;
    assert_eq!((reading.pressure, reading.temperature), (101_325.0, 288.15));
    let reading = Barometer::new(at_sea_level)?.read(&mounts(0.0, -1000.0))?.ok_or("no reading")?;
    assert_eq!(reading.pressure, earth::air(-1000.0)?.pressure);
    Ok(())
}

#[test]
fn air_the_standard_does_not_hold_is_reported_and_not_read() -> Result<(), String> {
    // 10 km above the default origin is 11 387 m, past the troposphere.
    let mut barometer = Barometer::new(perfect())?;
    let problem = barometer.read(&mounts(0.0, 10_000.0)).err().ok_or("air past the troposphere was read")?;
    assert!(problem.contains("troposphere"), "{problem}");
    Ok(())
}

#[test]
fn a_constant_bias_is_the_same_in_every_reading_within_its_range_and_at_every_rate() -> Result<(), String> {
    let settings = BarometerSettings { bias_range: 500.0, ..perfect() };
    let fast = errors(&mut Barometer::new(settings)?, 1.0)?;
    let slow = errors(&mut Barometer::new(BarometerSettings { hz: 10.0, ..settings })?, 1.0)?;
    assert!(fast[0] != 0.0 && fast[0].abs() <= 500.0, "{} Pa", fast[0]);
    assert!(fast.iter().chain(&slow).all(|bias| (bias - fast[0]).abs() < 1e-9));
    Ok(())
}

#[test]
fn white_noise_has_the_variance_its_density_gives_at_the_barometers_rate() -> Result<(), String> {
    // A density of 0.4 Pa per √Hz gives a variance of N²·hz a reading: 16 Pa² at 100 Hz and 64 at
    // 400 Hz. Of n readings the mean square has a standard error of σ²·√(2/n).
    let settings = BarometerSettings { noise_density: 0.4, ..perfect() };
    for hz in [100.0, 400.0] {
        let errors = errors(&mut Barometer::new(BarometerSettings { hz, ..settings })?, 20_000.0 / hz)?;
        let variance = 0.16 * hz;
        let what = format!("the variance at {hz} Hz");
        near(&what, mean_square(&errors), variance, variance * (2.0 / errors.len() as f64).sqrt());
    }
    Ok(())
}

#[test]
fn a_walking_bias_wanders_as_far_in_a_second_at_any_rate() -> Result<(), String> {
    // A density of 1 Pa per √s moves the bias by a normal number of variance 1 Pa² each second.
    // Over 2000 seconds, the mean square of those moves has a standard error of √(2/2000).
    let settings = BarometerSettings { bias_walk: 1.0, ..perfect() };
    let seconds = 2000;
    for hz in [100.0, 4.0] {
        let errors = errors(&mut Barometer::new(BarometerSettings { hz, ..settings })?, f64::from(seconds))?;
        let each_second: Vec<f64> = errors.into_iter().step_by(hz as usize).collect();
        assert_eq!(each_second.len(), seconds as usize + 1);
        let moves: Vec<f64> = each_second.windows(2).map(|pair| pair[1] - pair[0]).collect();
        let what = format!("the variance of a second's move at {hz} Hz");
        near(&what, mean_square(&moves), 1.0, (2.0 / moves.len() as f64).sqrt());
    }
    Ok(())
}

#[test]
fn the_same_seed_reads_the_same_and_another_seed_does_not() -> Result<(), String> {
    let read = |seed| errors(&mut Barometer::new(BarometerSettings { seed, ..BarometerSettings::default() })?, 0.5);
    assert_eq!(read(1)?, read(1)?);
    assert_ne!(read(1)?, read(2)?);
    Ok(())
}

#[test]
fn a_barometer_reads_at_its_own_rate_and_time_that_goes_back_starts_it_again() -> Result<(), String> {
    // At its default 100 Hz on a world of 400 Hz, every fourth step. When the world starts again,
    // it reads as it did the first time.
    let mut barometer = Barometer::new(BarometerSettings::default())?;
    let mut first = Vec::new();
    for n in 0..=40 {
        first.extend(barometer.read(&mounts(step(n), 0.0))?);
    }
    let times: Vec<f64> = first.iter().map(|reading| reading.time).collect();
    assert_eq!(times, (0..=10).map(|n| step(4 * n)).collect::<Vec<f64>>());
    let mut again = Vec::new();
    for n in 0..=40 {
        again.extend(barometer.read(&mounts(step(n), 0.0))?);
    }
    assert_eq!(first, again);
    Ok(())
}

#[test]
fn a_missing_mount_and_a_mount_that_is_not_finite_are_reported_and_not_read() -> Result<(), String> {
    let mut barometer = Barometer::new(BarometerSettings { mount: 1, ..perfect() })?;
    let problem = barometer.read(&mounts(0.0, 0.0)).err().ok_or("a body without mount 1 was read")?;
    assert!(problem.contains("mount 1"), "{problem}");
    let mut barometer = Barometer::new(perfect())?;
    let broken = wire::Mounts::new(&[wire::Motion { position: [0.0, 0.0, f64::NAN], ..wire::Motion::ORIGIN }]);
    let problem = barometer.read(&broken).err().ok_or("a mount that is not finite was read")?;
    assert!(problem.contains("finite"), "{problem}");
    // It changed nothing: the next mounts are its first reading.
    assert!(barometer.read(&mounts(0.0, 0.0))?.is_some());
    Ok(())
}

#[test]
fn the_defaults_are_the_references_numbers_at_its_rate() {
    // ROSflight's standalone_sim_params.yaml, for its barometer at 100 Hz: per reading, white
    // noise of σ 4 Pa, which is N·√100, and a bias walk of 0.1 Pa, which is q·√(1/100); a bias
    // range of 500 Pa. Its origin is the one an estimator is given by default.
    let defaults = BarometerSettings::default();
    assert_eq!((defaults.mount, defaults.hz, defaults.seed, defaults.origin), (0, 100.0, 0, Origin::default()));
    assert!((defaults.noise_density * 10.0 - 4.0).abs() < 1e-12);
    assert!((defaults.bias_walk / 10.0 - 0.1).abs() < 1e-15);
    assert_eq!(defaults.bias_range, 500.0);
}

#[test]
fn settings_left_out_keep_their_defaults_and_a_setting_that_is_none_is_refused() {
    let given: BarometerSettings =
        serde_json::from_value(json!({ "origin": { "altitude": 10.0 } })).expect("these are settings");
    let origin = Origin { altitude: 10.0, ..Origin::default() };
    assert_eq!(given, BarometerSettings { origin, ..BarometerSettings::default() });
    assert!(serde_json::from_value::<BarometerSettings>(json!({ "nosie": 1.0 })).is_err());
}

#[test]
fn settings_that_make_no_barometer_are_refused_by_name() {
    let high = Origin { altitude: 20_000.0, ..Origin::default() };
    let refused = [
        ("hz", BarometerSettings { hz: -100.0, ..BarometerSettings::default() }),
        ("mount", BarometerSettings { mount: 9, ..BarometerSettings::default() }),
        ("bias_range", BarometerSettings { bias_range: -1.0, ..BarometerSettings::default() }),
        ("bias_walk", BarometerSettings { bias_walk: f64::NAN, ..BarometerSettings::default() }),
        ("noise_density", BarometerSettings { noise_density: -0.4, ..BarometerSettings::default() }),
        ("altitude", BarometerSettings { origin: high, ..BarometerSettings::default() }),
    ];
    for (name, settings) in refused {
        match Barometer::new(settings) {
            Ok(_) => panic!("{settings:?} made a barometer"),
            Err(problem) => assert!(problem.contains(name), "{problem} does not name {name}"),
        }
    }
}
