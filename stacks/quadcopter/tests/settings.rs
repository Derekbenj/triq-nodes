//! The settings of a quadcopter on its estimate that must agree, made to agree in one place: the
//! estimator's are worked out from its four sensors', and the path manager's heights from how far
//! their account of its height may be off.
use triq_algorithm_estimators::RoscopterSettings;
use triq_algorithm_path_managers::RouteSettings;
use triq_models::earth::Origin;
use triq_stack_quadcopter::Quadcopter;

/// Whether `a` and `b` are the same number but for the last digits of rounding.
fn alike(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-12 * a.abs().max(b.abs())
}

#[test]
fn at_the_crates_defaults_the_estimator_is_given_its_own_defaults() {
    let given = Quadcopter::default().estimator().expect("the default sensors make an estimator");
    let own = RoscopterSettings::default();
    // The receiver's default velocity noise is 0.01/√10 m/s per √Hz to five figures, 0.0031623,
    // which read at 10 Hz is a deviation of 0.0100001 m/s a reading where the estimator's own
    // default is 0.01; and the magnetometer's 1.2141e-7·√(2·50/7) is 1.2141e-7·√(2·(1/7)·50) but
    // for rounding. Every other number is the same.
    let [north, east, down] = given.gnss_velocity_noise;
    assert!([north, east, down].iter().all(|noise| (noise - 0.01).abs() < 1e-6), "{:?}", given.gnss_velocity_noise);
    assert!(
        alike(given.magnetometer_noise, own.magnetometer_noise),
        "{} {}",
        given.magnetometer_noise,
        own.magnetometer_noise
    );
    let rounded = RoscopterSettings {
        gnss_velocity_noise: own.gnss_velocity_noise,
        magnetometer_noise: own.magnetometer_noise,
        ..given
    };
    assert_eq!(rounded, own);
}

#[test]
fn the_estimator_follows_each_setting_of_its_sensors_that_it_must_agree_with() {
    let estimator = |change: fn(&mut Quadcopter)| {
        let mut quadcopter = Quadcopter::default();
        change(&mut quadcopter);
        quadcopter.estimator().expect("the changed sensors make an estimator")
    };
    let elsewhere = Origin { latitude: 47.37, longitude: 8.54, altitude: 408.0 };
    let moved = estimator(|quadcopter| {
        let elsewhere = Origin { latitude: 47.37, longitude: 8.54, altitude: 408.0 };
        (quadcopter.gnss.origin, quadcopter.barometer.origin, quadcopter.magnetometer.origin) =
            (elsewhere, elsewhere, elsewhere);
    });
    assert_eq!(moved, RoscopterSettings { origin: elsewhere, ..estimator(|_| {}) });
    assert_eq!(estimator(|quadcopter| quadcopter.magnetometer.date = 2027.5).date, 2027.5);
    // The IMU's densities and walk are the estimator's as they are.
    assert_eq!(estimator(|quadcopter| quadcopter.imu.accelerometer_noise_density = 0.02).accelerometer_noise, 0.02);
    assert_eq!(estimator(|quadcopter| quadcopter.imu.gyroscope_noise_density = 0.002).gyroscope_noise, 0.002);
    assert_eq!(estimator(|quadcopter| quadcopter.imu.gyroscope_bias_walk = 1e-4).gyroscope_bias_walk, 1e-4);
    // A bias drawn evenly from -r to r has a deviation of r/√3: 0.25 rad/s uncalibrated, 0.144.
    let bias = estimator(|quadcopter| quadcopter.imu.gyroscope_bias_range = 0.25).bias_deviation;
    assert!(alike(bias, 0.25 / 3f64.sqrt()), "{bias}");
    // The receiver's slow error is the estimator's as it is.
    assert_eq!(estimator(|quadcopter| quadcopter.gnss.horizontal_sigma = 3.0).gnss_horizontal_sigma, 3.0);
    assert_eq!(estimator(|quadcopter| quadcopter.gnss.vertical_sigma = 5.0).gnss_vertical_sigma, 5.0);
    assert_eq!(estimator(|quadcopter| quadcopter.gnss.error_time_constant = 300.0).gnss_error_time_constant, 300.0);
    // A white noise's density N read f times a second is a deviation of N·√f a reading: the
    // receiver's 0.01 m/s per √Hz at 25 Hz is 0.05 m/s; the barometer's 0.4 Pa per √Hz at 25 Hz,
    // 2 Pa, and 0.8 Pa per √Hz at 100 Hz, 8 Pa.
    let velocity = estimator(|quadcopter| (quadcopter.gnss.velocity_noise_density, quadcopter.gnss.hz) = (0.01, 25.0));
    assert!(velocity.gnss_velocity_noise.iter().all(|noise| alike(*noise, 0.05)), "{:?}", velocity.gnss_velocity_noise);
    assert!(alike(estimator(|quadcopter| quadcopter.barometer.hz = 25.0).barometer_noise, 2.0));
    assert!(alike(estimator(|quadcopter| quadcopter.barometer.noise_density = 0.8).barometer_noise, 8.0));
    assert_eq!(estimator(|quadcopter| quadcopter.barometer.bias_walk = 3.0).barometer_bias_walk, 3.0);
    // The magnetometer's error, of deviation σ and time constant τ, read at f, is the white noise
    // σ·√(2τ·f): 2e-7 T over 0.1 s at 50 Hz is 2e-7·√10; 1.2141e-7 T over 1/7 s at 100 Hz,
    // 1.2141e-7·√(200/7).
    let field = estimator(|quadcopter| {
        (quadcopter.magnetometer.error_sigma, quadcopter.magnetometer.error_time_constant) = (2e-7, 0.1)
    });
    assert!(alike(field.magnetometer_noise, 2e-7 * 10f64.sqrt()), "{}", field.magnetometer_noise);
    let faster = estimator(|quadcopter| quadcopter.magnetometer.hz = 100.0).magnetometer_noise;
    assert!(alike(faster, 1.2141e-7 * (200.0 / 7.0f64).sqrt()), "{faster}");
    // What the estimator has no setting for leaves it as it was: the seeds, the mounts, the IMU's
    // rate, the accelerometer's bias, and the barometer's constant bias, which its anchor takes out.
    let unchanged = estimator(|quadcopter| {
        (quadcopter.imu.mount, quadcopter.gnss.mount, quadcopter.barometer.mount, quadcopter.magnetometer.mount) =
            (1, 2, 3, 4);
        (quadcopter.imu.seed, quadcopter.gnss.seed, quadcopter.barometer.seed, quadcopter.magnetometer.seed) =
            (1, 2, 3, 4);
        (quadcopter.imu.hz, quadcopter.imu.accelerometer_bias_range, quadcopter.barometer.bias_range) =
            (200.0, 0.6, 100.0);
    });
    assert_eq!(unchanged, estimator(|_| {}));
}

#[test]
fn sensors_that_disagree_on_where_the_world_is_or_a_late_receiver_make_no_quadcopter_and_say_why() {
    let elsewhere = Origin { latitude: 47.37, longitude: 8.54, altitude: 408.0 };
    let refused = |change: &dyn Fn(&mut Quadcopter)| {
        let mut quadcopter = Quadcopter::default();
        change(&mut quadcopter);
        let why = quadcopter.estimator().expect_err("the sensors make no estimator");
        assert!(quadcopter.on_estimate().is_err(), "{why}");
        why
    };
    assert!(refused(&|quadcopter| quadcopter.barometer.origin = elsewhere).contains("the barometer's"));
    assert!(refused(&|quadcopter| quadcopter.magnetometer.origin = elsewhere).contains("the magnetometer's"));
    assert!(refused(&|quadcopter| quadcopter.gnss.latency = 0.1).contains("latency is 0.1 s"));
    // A gyroscope with no bias leaves the estimator's starting deviation of it at none, which it
    // refuses: it must be more than 0.
    assert!(refused(&|quadcopter| quadcopter.imu.gyroscope_bias_range = 0.0).contains("bias_deviation"));
}

#[test]
fn the_margin_is_three_deviations_of_the_heights_error_over_ten_minutes() {
    // The receiver's vertical error where the barometer is anchored, 2.9666 m, and the
    // barometer's walk of 1 Pa/√s for 600 s over the standard air's slope at 1387 m. There the
    // air is 279.13 K and 85 735 Pa, ρ = pM/(RT) = 85735 × 0.0289644/(8.31432 × 279.1345) =
    // 1.07000 kg/m³, and the slope ρ·g₀ = 10.4931 Pa/m: 3·√(2.9666² + 600/10.4931²) = 11.325 m.
    let margin = Quadcopter::default().height_margin().expect("the default sensors give a margin");
    assert!((margin - 11.325).abs() < 0.001, "{margin}");
    let mut quadcopter = Quadcopter::default();
    // With no walk, three deviations of the receiver's alone; with no vertical error, the walk's.
    quadcopter.barometer.bias_walk = 0.0;
    assert!((quadcopter.height_margin().unwrap() - 3.0 * 2.9666).abs() < 1e-9);
    (quadcopter.barometer.bias_walk, quadcopter.gnss.vertical_sigma) = (1.0, 0.0);
    assert!((quadcopter.height_margin().unwrap() - 3.0 * 600f64.sqrt() / 10.4931).abs() < 1e-3);
}

#[test]
fn on_its_estimate_the_manager_keeps_clear_of_the_ground_by_the_margin_and_is_otherwise_the_quadcopters() {
    let quadcopter = Quadcopter::default();
    let margin = quadcopter.height_margin().unwrap();
    let manager = quadcopter.manager_on_estimate().unwrap();
    let own = RouteSettings::default();
    assert_eq!(
        manager,
        RouteSettings {
            min_height: own.min_height + margin,
            takeoff_height: own.takeoff_height + margin,
            landing_depth: own.landing_depth + margin,
            ..own
        }
    );
    // Some 11.8 m, 13.3 m and 11.8 m: no less than the margin.
    assert!([manager.min_height, manager.takeoff_height, manager.landing_depth].iter().all(|height| *height >= margin));
    // The quadcopter on the truth keeps the manager's own.
    assert_eq!(quadcopter.manager, own);
}
