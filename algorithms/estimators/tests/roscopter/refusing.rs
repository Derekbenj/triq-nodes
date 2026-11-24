//! What the estimator refuses rather than guesses: readings that are not numbers, an outlier,
//! a pitch where its angles fail, and settings that make no estimator.
use crate::source::{Flight, Run, Sensors, Truth, answer, attitude};
use glam::DVec3;
use nalgebra::SMatrix;
use serde_json::json;
use triq_algorithm_estimators::measurements;
use triq_algorithm_estimators::{Roscopter, RoscopterSettings};
use triq_message_types::{Barometer, Gnss, Imu, Magnetometer, fixes};
use triq_models::earth::{self, Origin, Place};

fn standing() -> Truth {
    Truth::still(DVec3::new(3.0, 2.0, -1.0), attitude(0.0, 0.0, 0.7))
}

/// A run at rest that has found itself and gone on to 3 s, and the truth of 3 s.
fn found() -> (Run, Truth) {
    let mut run =
        Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), 400);
    run.fly(3.0);
    (run, Truth { time: 3.0, ..standing() })
}

fn same_filter(a: &Roscopter, b: &Roscopter) -> bool {
    let (a, b) = (a.filter().unwrap(), b.filter().unwrap());
    a.state() == b.state() && a.covariance() == b.covariance()
}

#[test]
fn readings_that_are_not_numbers_are_refused_counted_and_change_nothing() {
    let (mut run, truth) = found();
    let mut without = run.estimator.clone();
    let (fix, pressure, field) =
        (run.sensors.gnss(&truth), run.sensors.barometer(&truth), run.sensors.magnetometer(&truth));
    run.estimator.gnss(&Gnss { latitude: f64::NAN, ..fix });
    run.estimator.gnss(&Gnss { time: 3.0 - 1e-6, velocity: [0.0, f64::INFINITY, 0.0], ..fix });
    run.estimator.barometer(&Barometer { pressure: f64::NAN, ..pressure });
    run.estimator.barometer(&Barometer { time: 3.0 - 1e-6, pressure: 0.0, ..pressure });
    run.estimator.barometer(&Barometer { time: 3.0 - 2e-6, temperature: f64::NAN, ..pressure });
    run.estimator.magnetometer(&Magnetometer { field: [field.field[0], f64::NAN, field.field[2]], ..field });
    let imu = run.sensors.imu(&truth);
    let status = answer(&mut run.estimator, &imu).status;
    answer(&mut without, &imu);
    assert_eq!((status.rejected_gnss, status.rejected_barometer, status.rejected_magnetometer), (2, 3, 1));
    assert!(same_filter(&run.estimator, &without));
}

#[test]
fn an_imu_reading_that_is_not_a_number_is_refused_with_its_reason_and_changes_nothing() {
    let (mut run, truth) = found();
    let mut without = run.estimator.clone();
    let imu = run.sensors.imu(&truth);
    for broken in [Imu { time: f64::NAN, ..imu }, Imu { acceleration: [0.0, f64::INFINITY, 0.0], ..imu }] {
        let refusal = run.estimator.step(&broken).unwrap_err();
        assert!(refusal.contains("not a number"), "{refusal}");
    }
    assert_eq!(run.estimator.step(&imu), without.step(&imu));
    assert!(same_filter(&run.estimator, &without));
}

#[test]
fn a_fix_500_m_away_is_refused_counted_and_changes_nothing() {
    // The filter expects the fix's north within √(P + R), with R = 1e-4 m² and P less: about a
    // centimetre. 500 m off is tens of thousands of standard deviations, far past the gate of 10.
    let (mut run, truth) = found();
    let mut without = run.estimator.clone();
    let away = Truth { position: truth.position + DVec3::new(500.0, 0.0, 0.0), ..truth };
    run.estimator.gnss(&run.sensors.gnss(&away));
    let imu = run.sensors.imu(&truth);
    assert_eq!(answer(&mut run.estimator, &imu).status.rejected_gnss, 1);
    answer(&mut without, &imu);
    assert!(same_filter(&run.estimator, &without));
}

#[test]
fn by_default_a_fix_5_deviations_off_is_taken_and_one_11_off_is_refused() {
    // The gate is 10 deviations of the innovation: √(νᵀ·S⁻¹·ν), with S = H·P·Hᵀ + R. A fix that
    // is only d north of the truth is d·√((S⁻¹)₀₀) deviations off.
    let (run, truth) = found();
    let filter = run.estimator.filter().unwrap();
    let settings = RoscopterSettings::default();
    let jacobian = measurements::gnss(filter.state()).jacobian;
    let (p, [n, e, d]) = (settings.gnss_position_noise, settings.gnss_velocity_noise);
    let noise = SMatrix::<f64, 5, 5>::from_diagonal(&nalgebra::vector![p * p, p * p, n * n, e * e, d * d]);
    let innovation = jacobian * filter.covariance() * jacobian.transpose() + noise;
    let deviation = 1.0 / innovation.try_inverse().unwrap()[(0, 0)].sqrt();
    for (deviations, refused) in [(5.0, 0), (11.0, 1)] {
        let mut run = found().0;
        let away = Truth { position: truth.position + DVec3::new(deviations * deviation, 0.0, 0.0), ..truth };
        run.estimator.gnss(&run.sensors.gnss(&away));
        let imu = run.sensors.imu(&truth);
        assert_eq!(answer(&mut run.estimator, &imu).status.rejected_gnss, refused, "{deviations} deviations");
    }
}

#[test]
fn a_fix_without_a_height_is_passed_over_and_one_that_is_no_place_is_refused() {
    let (mut run, truth) = found();
    let mut without = run.estimator.clone();
    let away = Truth { position: truth.position + DVec3::new(100.0, 0.0, 0.0), ..truth };
    let fix = run.sensors.gnss(&away);
    run.estimator.gnss(&Gnss { fix: fixes::FLAT, ..fix });
    run.estimator.gnss(&Gnss { time: 3.0 - 1e-6, latitude: 95.0, fix: fixes::FULL, ..fix });
    let imu = run.sensors.imu(&truth);
    assert_eq!(answer(&mut run.estimator, &imu).status.rejected_gnss, 1);
    answer(&mut without, &imu);
    assert!(same_filter(&run.estimator, &without));
}

#[test]
fn pitching_past_80_degrees_starts_it_again_and_says_why() {
    // From 2 s the body pitches up at 1 rad/s, as it reads exactly. The estimate follows it to
    // 80°, at 2 + 1.396 s, where the filter's angles would grow past what it works to: the
    // estimator starts again, says why, and sends nothing until it has found itself again.
    let pitching = |t: f64| (DVec3::ZERO, DVec3::new(0.0, if t >= 2.0 { 1.0 } else { 0.0 }, 0.0));
    let mut run = Run::new(
        RoscopterSettings::default(),
        Sensors::exact(Origin::default()),
        Flight::new(standing(), pitching),
        400,
    );
    run.fly(2.0);
    let limit = 2.0 + 80f64.to_radians();
    loop {
        let time = run.time(run.tick);
        let answer = run.step();
        if let Some(estimate) = answer.estimate {
            assert!(time <= limit + 1e-9, "an estimate at {time} s");
            assert!(estimate.attitude.iter().all(|value| value.is_finite()));
            continue;
        }
        assert!((time - limit).abs() < 2.0 / 400.0, "it started again at {time} s");
        let why = answer.notes.join("; ");
        assert!(why.contains("pitch") && why.contains("80"), "{why}");
        break;
    }
    assert!(run.fly(0.5).iter().all(|(_, answer)| answer.estimate.is_none()));
}

#[test]
fn new_settings_take_effect_but_a_new_origin_starts_it_again() {
    let (mut run, truth) = found();
    let tighter = RoscopterSettings { gate: 5.0, ..RoscopterSettings::default() };
    run.estimator.set_settings(tighter.clone()).unwrap();
    assert!(answer(&mut run.estimator, &run.sensors.imu(&truth)).estimate.is_some());
    let moved = RoscopterSettings { origin: Origin { latitude: 40.0, ..Origin::default() }, ..tighter };
    run.estimator.set_settings(moved).unwrap();
    let next = run.sensors.imu(&Truth { time: 3.0025, ..truth });
    assert_eq!(answer(&mut run.estimator, &next).estimate, None);
    assert!(run.estimator.filter().is_none());
    // Bad settings are refused, and the old ones stay.
    assert!(run.estimator.set_settings(RoscopterSettings { gate: -1.0, ..RoscopterSettings::default() }).is_err());
}

#[test]
fn the_defaults_agree_with_the_sensors_and_with_roscopters_units() {
    let settings = RoscopterSettings::default();
    // The same origin as the receiver's, and the same date as the magnetometer's field.
    assert_eq!(settings.origin, triq_algorithm_sensors::GnssSettings::default().origin);
    let magnetometer = triq_algorithm_sensors::MagnetometerSettings::default();
    assert_eq!((settings.origin, settings.date), (magnetometer.origin, magnetometer.date));
    // ROScopter divides the field by its length before it gives it `sigma_mag`, 0.004: a
    // fraction of the field, 50.6 µT at the origin on that date.
    let field = earth::magnetic_field(Place::from(settings.origin), settings.date).unwrap().length();
    assert!(
        (settings.magnetometer_noise / (0.004 * field) - 1.0).abs() < 1e-3,
        "{} against {}",
        settings.magnetometer_noise,
        0.004 * field
    );
}

#[test]
fn each_states_process_noise_is_its_own() {
    // Twelve different deviations become twelve variances, each the square of its own: vertical
    // velocity's is not horizontal velocity's, as ROScopter's is (`estimator_ekf.cpp:783`).
    let process_noise = std::array::from_fn(|state| (state + 1) as f64);
    let settings = RoscopterSettings { process_noise, ..RoscopterSettings::default() };
    let states = settings.process().states;
    for (state, deviation) in process_noise.into_iter().enumerate() {
        assert_eq!(states[state], deviation * deviation, "state {state}");
    }
}

#[test]
fn settings_that_make_no_estimator_are_refused_by_name() {
    let misspelt = serde_json::from_value::<RoscopterSettings>(json!({ "gaet": 5.0 }));
    assert!(misspelt.unwrap_err().to_string().contains("gaet"));
    let partial: RoscopterSettings = serde_json::from_value(json!({ "gate": 5.0 })).unwrap();
    assert_eq!(partial, RoscopterSettings { gate: 5.0, ..RoscopterSettings::default() });
    assert_eq!(RoscopterSettings::default().check(), Ok(()));
    let mut process = RoscopterSettings::default();
    process.process_noise[3] = f64::NAN;
    let mut velocity = RoscopterSettings::default();
    velocity.gnss_velocity_noise[2] = -0.1;
    let bad = [
        (RoscopterSettings { pressure_readings: 0, ..Default::default() }, "pressure_readings"),
        (RoscopterSettings { gate: 0.0, ..Default::default() }, "gate"),
        (RoscopterSettings { accelerometer_noise: -1.0, ..Default::default() }, "accelerometer_noise"),
        (RoscopterSettings { magnetometer_noise: f64::INFINITY, ..Default::default() }, "magnetometer_noise"),
        (process, "process_noise[3]"),
        (RoscopterSettings { tilt_deviation: 0.0, ..Default::default() }, "tilt_deviation"),
        (RoscopterSettings { heading_deviation: f64::NAN, ..Default::default() }, "heading_deviation"),
        (RoscopterSettings { bias_deviation: -0.01, ..Default::default() }, "bias_deviation"),
        (RoscopterSettings { longest_gap: 0.0, ..Default::default() }, "longest_gap"),
        (RoscopterSettings { lost_after: -1.0, ..Default::default() }, "lost_after"),
        (RoscopterSettings { gnss_altitude_noise: 0.0, ..Default::default() }, "gnss_altitude_noise"),
        (velocity, "gnss_velocity_noise[2]"),
        (RoscopterSettings { date: 2031.0, ..Default::default() }, "2031"),
        (RoscopterSettings { date: 2031.0, declination: Some(0.1), ..Default::default() }, "2031"),
        (RoscopterSettings { declination: Some(4.0), ..Default::default() }, "declination"),
        (RoscopterSettings { origin: Origin { latitude: 90.0, ..Origin::default() }, ..Default::default() }, "pole"),
    ];
    for (settings, name) in bad {
        let problem = settings.check().unwrap_err();
        assert!(problem.contains(name), "{name}: {problem}");
        assert!(Roscopter::new(settings).is_err());
    }
}
