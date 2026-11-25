//! What the estimator refuses rather than guesses: readings that are not numbers, an outlier,
//! a pitch where its angles fail, and settings that make no estimator.
use crate::source::{Flight, Run, Sensors, Truth, answer, attitude};
use glam::DVec3;
use nalgebra::SMatrix;
use serde_json::json;
use triq_algorithm_estimators::measurements;
use triq_algorithm_estimators::{Roscopter, RoscopterSettings};
use triq_message_types::{Barometer, Gnss, Imu, Magnetometer, fixes};
use triq_models::earth::Origin;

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
fn the_defaults_are_this_workspaces_sensors_at_their_defaults() {
    use triq_algorithm_sensors::{BarometerSettings, GnssSettings, ImuSettings, MagnetometerSettings};
    let settings = RoscopterSettings::default();
    let (imu, gnss) = (ImuSettings::default(), GnssSettings::default());
    let (barometer, magnetometer) = (BarometerSettings::default(), MagnetometerSettings::default());
    // The same origin as the receiver's, and the same date as the magnetometer's field.
    assert_eq!(settings.origin, gnss.origin);
    assert_eq!((settings.origin, settings.date), (magnetometer.origin, magnetometer.date));
    // The IMU's densities, and the walk of the gyroscope's bias; its bias drawn evenly from
    // ±0.005 rad/s, whose deviation is that over √3.
    assert_eq!((settings.accelerometer_noise, settings.gyroscope_noise), (0.01, 0.00113));
    assert_eq!((imu.accelerometer_noise_density, imu.gyroscope_noise_density), (0.01, 0.00113));
    assert_eq!((settings.gyroscope_bias_walk, imu.gyroscope_bias_walk), (2e-5, 2e-5));
    assert!((settings.bias_deviation - imu.gyroscope_bias_range / 3f64.sqrt()).abs() < 1e-12);
    // The accelerometer's bias, drawn evenly from ±0.05 m/s².
    assert!((settings.accelerometer_bias_deviation - imu.accelerometer_bias_range / 3f64.sqrt()).abs() < 1e-12);
    assert_eq!(imu.accelerometer_bias_range, 0.05);
    // The receiver's slow error, and its velocity's noise a reading at 10 Hz: 0.0031623 m/s per
    // √Hz, times √10.
    let receivers = (gnss.horizontal_sigma, gnss.vertical_sigma, gnss.error_time_constant);
    assert_eq!((settings.gnss_horizontal_sigma, settings.gnss_vertical_sigma), (1.5575, 2.9666));
    assert_eq!(
        (settings.gnss_horizontal_sigma, settings.gnss_vertical_sigma, settings.gnss_error_time_constant),
        receivers
    );
    for noise in settings.gnss_velocity_noise {
        assert!((noise - gnss.velocity_noise_density * gnss.hz.sqrt()).abs() < 1e-6 && (noise - 0.01).abs() < 1e-6);
    }
    // The barometer's white noise a reading at 100 Hz, 0.4 Pa per √Hz times √100, and its walk.
    assert!((settings.barometer_noise - barometer.noise_density * barometer.hz.sqrt()).abs() < 1e-12);
    assert_eq!((settings.barometer_noise, settings.barometer_bias_walk, barometer.bias_walk), (4.0, 1.0, 1.0));
    // The magnetometer's error wanders, of steady deviation σ and time constant τ: read at f, its
    // readings are alike from one to the next by e^(−1/(τ·f)) = 0.87. Its spectrum at the slow
    // end is 2σ²τ, which white noise of a deviation r a reading at f has when r²/f is that:
    // r = σ·√(2τ·f) = 1.2141e-7·√(2·50/7) = 4.589e-7 T.
    let (sigma, time_constant, hz) = (magnetometer.error_sigma, magnetometer.error_time_constant, magnetometer.hz);
    assert!((settings.magnetometer_noise - sigma * (2.0 * time_constant * hz).sqrt()).abs() < 1e-11);
    assert!((settings.magnetometer_noise - 4.589e-7).abs() < 1e-10, "{}", settings.magnetometer_noise);
    // Nothing besides the field moves the heading.
    assert_eq!(settings.heading_noise, 0.0);
}

#[test]
fn the_process_noise_is_how_fast_the_receiver_the_barometer_and_the_gyroscope_wander() {
    // A Gauss–Markov error of steady σ and time constant τ moves as σ·√(2/τ) per √s: the
    // receiver's, north and east, 1.5575·√(2/1100) = 0.0664 m/√s. The barometer's bias walks at
    // 1 Pa/√s, which is 1/10.5 m/√s of down where the slope is −10.5 Pa/m. The gyroscope's bias
    // walks at its own density. Velocity and attitude move as the IMU says, and nothing else.
    let settings = RoscopterSettings {
        gnss_horizontal_sigma: 2.0,
        gnss_vertical_sigma: 3.0,
        gnss_error_time_constant: 800.0,
        barometer_bias_walk: 1.5,
        gyroscope_bias_walk: 3e-5,
        ..RoscopterSettings::default()
    };
    let noise = settings.process(-10.5);
    let walks = [2.0 * 2.0 * 2.0 / 800.0, 2.0 * 2.0 * 2.0 / 800.0, (1.5f64 / 10.5).powi(2)];
    let expected = walks.into_iter().chain([0.0; 6]).chain([9e-10; 3]);
    for (state, variance) in expected.enumerate() {
        assert!((noise.states[state] - variance).abs() < 1e-15, "state {state}: {}", noise.states[state]);
    }
    assert_eq!((noise.accelerometer, noise.gyroscope), (0.01f64.powi(2), 0.00113f64.powi(2)));
    // What a reading held across a gap may miss: the reference vehicle's legs keep their jerk under
    // 20 m/s³, and its tilt turns at up to their snap over g, 100/9.81 rad/s².
    assert_eq!((noise.jerk, noise.angular_acceleration), (20.0 * 20.0, 10.0 * 10.0));
    let receivers = RoscopterSettings::default().process(-10.5).states[0].sqrt();
    assert!((receivers - 0.0664).abs() < 1e-4, "{receivers}");
}

#[test]
fn settings_that_make_no_estimator_are_refused_by_name() {
    let misspelt = serde_json::from_value::<RoscopterSettings>(json!({ "gaet": 5.0 }));
    assert!(misspelt.unwrap_err().to_string().contains("gaet"));
    let partial: RoscopterSettings = serde_json::from_value(json!({ "gate": 5.0 })).unwrap();
    assert_eq!(partial, RoscopterSettings { gate: 5.0, ..RoscopterSettings::default() });
    assert_eq!(RoscopterSettings::default().check(), Ok(()));
    let mut velocity = RoscopterSettings::default();
    velocity.gnss_velocity_noise[2] = -0.1;
    let bad = [
        (RoscopterSettings { pressure_readings: 0, ..Default::default() }, "pressure_readings"),
        (RoscopterSettings { gate: 0.0, ..Default::default() }, "gate"),
        (RoscopterSettings { accelerometer_noise: -1.0, ..Default::default() }, "accelerometer_noise"),
        (RoscopterSettings { magnetometer_noise: f64::INFINITY, ..Default::default() }, "magnetometer_noise"),
        (RoscopterSettings { gnss_position_noise: 0.0, ..Default::default() }, "gnss_position_noise"),
        (RoscopterSettings { gyroscope_bias_walk: f64::NAN, ..Default::default() }, "gyroscope_bias_walk"),
        (RoscopterSettings { jerk: -1.0, ..Default::default() }, "jerk"),
        (RoscopterSettings { angular_acceleration: f64::INFINITY, ..Default::default() }, "angular_acceleration"),
        (RoscopterSettings { barometer_bias_walk: -1.0, ..Default::default() }, "barometer_bias_walk"),
        (RoscopterSettings { gnss_horizontal_sigma: -1.0, ..Default::default() }, "gnss_horizontal_sigma"),
        (RoscopterSettings { gnss_vertical_sigma: f64::INFINITY, ..Default::default() }, "gnss_vertical_sigma"),
        (RoscopterSettings { gnss_error_time_constant: 0.0, ..Default::default() }, "gnss_error_time_constant"),
        (RoscopterSettings { bias_deviation: -0.01, ..Default::default() }, "bias_deviation"),
        (RoscopterSettings { longest_gap: 0.0, ..Default::default() }, "longest_gap"),
        (RoscopterSettings { lost_after: -1.0, ..Default::default() }, "lost_after"),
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

#[test]
fn another_estimators_settings_have_these_nested_beside_their_own() {
    // A second estimator of this filter, with a setting of its own, has these as a field: a name
    // that is neither its nor theirs is refused, and theirs keep their defaults.
    #[derive(Debug, Default, serde::Deserialize)]
    #[serde(default, deny_unknown_fields)]
    struct Another {
        estimator: RoscopterSettings,
        history: f64,
    }
    let another: Another = serde_json::from_value(json!({ "estimator": { "gate": 5.0 }, "history": 2.0 })).unwrap();
    assert_eq!((another.estimator, another.history), (RoscopterSettings { gate: 5.0, ..Default::default() }, 2.0));
    let misspelt = serde_json::from_value::<Another>(json!({ "estimator": { "gaet": 5.0 } }));
    assert!(misspelt.unwrap_err().to_string().contains("gaet"));
}
