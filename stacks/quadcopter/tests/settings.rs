//! The settings of a quadcopter that must agree, made to agree in one place: the follower's and
//! the cascade's vehicle numbers are worked out from the body's model, the one description of the
//! airframe; on its estimate, the estimator's are worked out from its four sensors', and the path
//! manager's heights from how far their account of its height may be off.
use triq_algorithm_controllers::{CascadeSettings, FollowerSettings};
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
    // So has the accelerometer's, which the filter counts and does not estimate: 0.6 m/s², 0.346.
    let bias = estimator(|quadcopter| quadcopter.imu.accelerometer_bias_range = 0.6).accelerometer_bias_deviation;
    assert!(alike(bias, 0.6 / 3f64.sqrt()), "{bias}");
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
    // rate, and the barometer's constant bias, which its anchor takes out.
    let unchanged = estimator(|quadcopter| {
        (quadcopter.imu.mount, quadcopter.gnss.mount, quadcopter.barometer.mount, quadcopter.magnetometer.mount) =
            (1, 2, 3, 4);
        (quadcopter.imu.seed, quadcopter.gnss.seed, quadcopter.barometer.seed, quadcopter.magnetometer.seed) =
            (1, 2, 3, 4);
        (quadcopter.imu.hz, quadcopter.barometer.bias_range) = (200.0, 100.0);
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
fn the_margin_is_four_deviations_of_how_far_its_height_strays_in_its_flight_and_never_more_than_the_receivers() {
    // The path manager measures heights from where the vehicle started: what its estimate's
    // height is off by there is taken out, and let go of over the estimator's memory of it,
    // 3038 s. What is left is how far the height strays from what is so expected of it, by the
    // barometer's walk and the receiver's wander as the estimator weighs them: 1.691 m ten
    // minutes on (`height_error_after`). Four of that is 6.763 m. How many deviations, and how
    // long a flight, are the quadcopter's own to say; however long the flight, it is no more
    // than four of the receiver's own 2.9666 m, 11.866 m.
    let quadcopter = Quadcopter::default();
    assert_eq!((quadcopter.height_deviations, quadcopter.flight_seconds), (4.0, 600.0));
    let margin = quadcopter.height_margin().expect("the default sensors give a margin");
    assert!((margin - 6.763).abs() < 2e-3, "{margin}");
    let estimator = quadcopter.estimator().unwrap();
    let strays = estimator.height_error_after(600.0).unwrap();
    assert!((margin - 4.0 * strays).abs() < 1e-12, "{margin} against four of {strays}");
    let three = Quadcopter { height_deviations: 3.0, ..Quadcopter::default() };
    assert!((three.height_margin().unwrap() - 3.0 * strays).abs() < 1e-12);
    let half_an_hour = Quadcopter { flight_seconds: 1800.0, ..Quadcopter::default() };
    assert!((half_an_hour.height_margin().unwrap() - 4.0 * 2.441).abs() < 0.01);
    let however_long = Quadcopter { flight_seconds: f64::INFINITY, ..Quadcopter::default() };
    assert!((however_long.height_margin().unwrap() - 4.0 * 2.9666).abs() < 1e-12);
    // A barometer that walks more lets it stray further, and so does a receiver that wanders more.
    let mut walking = Quadcopter::default();
    walking.barometer.bias_walk = 2.0;
    assert!(walking.height_margin().unwrap() > margin + 1.0);
    let mut wandering = Quadcopter::default();
    wandering.gnss.vertical_sigma = 6.0;
    assert!(wandering.height_margin().unwrap() > margin + 1.0);
    for none in [0.0, -1.0, f64::NAN] {
        let refused = Quadcopter { height_deviations: none, ..Quadcopter::default() }.height_margin().unwrap_err();
        assert!(refused.contains("height_deviations"), "{refused}");
        let refused = Quadcopter { flight_seconds: none, ..Quadcopter::default() }.height_margin().unwrap_err();
        assert!(refused.contains("flight_seconds"), "{refused}");
    }
}

#[test]
fn on_its_estimate_the_manager_is_told_where_its_body_starts_and_keeps_clear_of_the_ground_by_the_margin() {
    let quadcopter = Quadcopter::default();
    let margin = quadcopter.height_margin().unwrap();
    let manager = quadcopter.manager_on_estimate().unwrap();
    let own = RouteSettings::default();
    // The reference quadcopter's box is 0.2 m high: standing, its centre is 0.1 m up.
    let rests = manager.start_height.expect("it is told where its body starts");
    assert!((rests - 0.1).abs() < 1e-12, "{rests}");
    // And it is told how long what it learns there is worth: the estimator's memory.
    let memory = manager.start_memory.expect("it is told how long to remember where it started");
    assert_eq!(memory, quadcopter.estimator().unwrap().height_memory().unwrap());
    assert!((memory - 3038.0).abs() < 1.0, "{memory} s");
    assert_eq!(
        manager,
        RouteSettings {
            min_height: own.min_height + margin,
            takeoff_height: own.takeoff_height + margin,
            landing_depth: own.landing_depth + margin,
            start_height: Some(rests),
            start_memory: Some(memory),
            ..own
        }
    );
    // Some 7.3 m, 8.8 m and 7.3 m: no less than the margin.
    assert!([manager.min_height, manager.takeoff_height, manager.landing_depth].iter().all(|height| *height >= margin));
    // A body put 20 m up starts there, and one put in the ground where it rests on it.
    let put = |down: f64| {
        let mut quadcopter = Quadcopter::default();
        quadcopter.body.position = [3.0, 4.0, down];
        quadcopter.manager_on_estimate().unwrap().start_height
    };
    assert_eq!(put(-20.0), Some(20.0));
    assert_eq!(put(5.0), Some(rests));
    // With a barometer whose bias does not walk, the estimate's height does not move from where
    // it started: what the manager learns there it keeps.
    let mut still = Quadcopter::default();
    still.barometer.bias_walk = 0.0;
    assert_eq!(still.manager_on_estimate().unwrap().start_memory, None);
    // The quadcopter on the truth keeps the manager's own, and is told nothing of where it starts.
    assert_eq!(quadcopter.manager, own);
}

#[test]
fn at_the_default_airframe_the_follower_and_the_cascade_are_given_their_crates_defaults() {
    // But for the drag of the body's rotors, 0.05 s/m, which the follower feeds forward and its
    // own crate, which knows no body, leaves at nothing.
    let quadcopter = Quadcopter::default();
    assert_eq!(quadcopter.follower(), FollowerSettings { induced_drag: 0.05, ..FollowerSettings::default() });
    assert_eq!(quadcopter.cascade().expect("the default airframe is flown"), CascadeSettings::default());
}

#[test]
fn the_follower_and_the_cascade_follow_the_airframe_and_keep_their_own_gains_and_limits() {
    let mut quadcopter = Quadcopter::default();
    // Half as heavy again, with rotors that drag more: both hear of the mass, the follower of the
    // drag, and nothing else of theirs changes.
    (quadcopter.body.model.mass, quadcopter.body.model.induced_drag) = (5.25, 0.08);
    let own = FollowerSettings::default();
    assert_eq!(quadcopter.follower(), FollowerSettings { mass: 5.25, induced_drag: 0.08, ..own });
    assert_eq!(quadcopter.cascade().unwrap(), CascadeSettings { mass: 5.25, ..CascadeSettings::default() });
    // What a person gives the follower and the cascade besides is kept.
    (quadcopter.follower.timeout, quadcopter.cascade.max_angle) = (0.25, [0.3; 2]);
    assert_eq!(quadcopter.follower().timeout, 0.25);
    assert_eq!(quadcopter.cascade().unwrap().max_angle, [0.3; 2]);
    assert_eq!((quadcopter.follower.mass, quadcopter.cascade.mass), (3.5, 3.5), "what it was given is not changed");
}

#[test]
fn the_cascades_torque_about_down_is_no_more_than_the_rotors_reaction_makes_of_its_least_thrust() {
    // The least thrust the cascade asks is the weight times min_throttle over
    // equilibrium_throttle, 0.4/0.65, and the rotors' reaction turns a newton of thrust into
    // torque_constant/thrust_constant = 0.018707 N m about down: for the default 3.5 kg,
    // 0.018707 × 3.5 × 9.81 × 0.4/0.65 = 0.3953 N m, and the cascade's own 0.39 stands.
    let about_down = |change: fn(&mut Quadcopter)| {
        let mut quadcopter = Quadcopter::default();
        change(&mut quadcopter);
        quadcopter.cascade().expect("the airframe is flown").max_torque
    };
    assert_eq!(about_down(|_| {}), [10.0, 10.0, 0.39]);
    // Half as heavy, half the thrust and half the torque: 0.1976 N m. About the front and the
    // right, where the allocation raises the rotors' thrust to make what is asked, it stays.
    let lighter = about_down(|quadcopter| quadcopter.body.model.mass = 1.75);
    assert_eq!(lighter[..2], [10.0, 10.0]);
    assert!((lighter[2] - 0.19763).abs() < 1e-5, "{lighter:?}");
    // Twice as heavy, the rotors could make more, and what it was given stands.
    assert_eq!(about_down(|quadcopter| quadcopter.body.model.mass = 7.0), [10.0, 10.0, 0.39]);
    // Given less, it keeps less.
    assert_eq!(about_down(|quadcopter| quadcopter.cascade.max_torque = [5.0, 5.0, 0.2]), [5.0, 5.0, 0.2]);
    // A rotor whose reaction is half as strong makes half the torque: 0.1976 N m.
    let weaker = about_down(|quadcopter| quadcopter.body.model.torque_constant /= 2.0);
    assert!((weaker[2] - 0.19763).abs() < 1e-5, "{weaker:?}");
}

#[test]
fn an_airframe_its_rotors_cannot_fly_makes_no_quadcopter_of_either_kind_and_says_why() {
    let refused = |change: fn(&mut Quadcopter)| {
        let mut quadcopter = Quadcopter::default();
        change(&mut quadcopter);
        let why = quadcopter.cascade().expect_err("the airframe is not flown");
        assert!(quadcopter.on_truth().is_err() && quadcopter.on_estimate().is_err(), "{why}");
        why
    };
    // The four rotors make 4 × 5.7075e-5 × 793.49² = 143.74 N at their top speed. The cascade
    // asks up to the weight times max_throttle over equilibrium_throttle, 0.85/0.65: 11.5 kg is
    // 112.8 N, and 147.5 N at the most; 15 kg is heavier than they lift at all.
    let heavy = refused(|quadcopter| quadcopter.body.model.mass = 11.5);
    assert!(heavy.contains("147.5") && heavy.contains("143.7"), "{heavy}");
    assert!(refused(|quadcopter| quadcopter.body.model.mass = 15.0).contains("143.7"));
    // 11 kg is 141.1 N at the most, and flown.
    let mut flown = Quadcopter::default();
    flown.body.model.mass = 11.0;
    assert_eq!(flown.cascade().unwrap().mass, 11.0);
    // An airframe its own model refuses is refused with the model's reason.
    assert!(refused(|quadcopter| quadcopter.body.model.mass = 0.0).contains("mass"));
    assert!(refused(|quadcopter| quadcopter.body.model.rotors.clear()).contains("rotor"));
}
