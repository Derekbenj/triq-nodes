//! How the estimator finds itself: what it waits for, and where it starts.
use crate::source::{Flight, Run, Sensors, Truth, attitude};
use glam::{DQuat, DVec3};
use triq_algorithm_estimators::model::Covariance;
use triq_algorithm_estimators::{Roscopter, RoscopterSettings};
use triq_message_types::Gnss;
use triq_models::earth::{self, GRAVITY, Origin};

/// 30 m north, 20 m west and 5 m above the origin, facing 0.7 rad east of north, still.
fn standing() -> Truth {
    Truth::still(DVec3::new(30.0, -20.0, -5.0), attitude(0.0, 0.0, 0.7))
}

fn exact(truth: Truth, hz: u64) -> Run {
    Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(truth), hz)
}

#[test]
fn a_status_goes_with_every_reading_and_an_estimate_once_it_has_a_fix_a_field_and_a_hundred_pressures() {
    // From 0 s the barometer reads every 0.01 s, so its hundredth reading is at 0.99 s. The field
    // came at 0 s, and the fixes come every 0.1 s: it finds itself with the IMU reading of the
    // first fix after that, at 1 s, so that the fix it starts from is as new as it can be. From
    // then on every IMU reading has an estimate. Every one, from the first, has a status with its
    // time: until then not located, with no bias and no variance it can name.
    let mut run = exact(standing(), 400);
    let flown = run.fly(2.0);
    let first = flown.iter().position(|(_, answer)| answer.estimate.is_some()).unwrap();
    assert_eq!(flown[first].0.time, 1.0);
    for (truth, answer) in &flown[..first] {
        assert_eq!(answer.status.time, truth.time);
        assert!(!answer.status.located);
        assert_eq!(answer.status.gyro_bias, [0.0; 3]);
        assert_eq!(answer.status.variance, [f64::INFINITY; 12]);
    }
    for (truth, answer) in &flown[first..] {
        let estimate = answer.estimate.expect("an estimate for every IMU reading once it has found itself");
        assert_eq!((estimate.time, answer.status.time), (truth.time, truth.time));
        assert!(answer.status.located);
        assert!(answer.notes.is_empty(), "{:?}", answer.notes);
    }
}

#[test]
fn while_it_starts_its_status_counts_what_it_refuses() {
    let mut run = exact(standing(), 400);
    run.fly(0.5);
    let fix = run.sensors.gnss(&Truth { time: 0.5, ..standing() });
    run.estimator.gnss(&Gnss { latitude: f64::NAN, ..fix });
    let answer = run.step();
    assert_eq!((answer.status.rejected_gnss, answer.status.located), (1, false));
}

#[test]
fn standing_pitched_past_80_degrees_it_cannot_find_itself_and_says_why() {
    let steep = Truth::still(DVec3::new(3.0, 4.0, 0.0), attitude(0.0, 85f64.to_radians(), 0.0));
    let mut run = exact(steep, 400);
    let flown = run.fly(1.5);
    assert!(flown.iter().all(|(_, answer)| answer.estimate.is_none()));
    let notes: Vec<&String> = flown.iter().flat_map(|(_, answer)| &answer.notes).collect();
    assert!(notes.iter().any(|note| note.contains("pitch") && note.contains("80")), "{notes:?}");
}

#[test]
fn without_a_fix_or_a_field_it_does_not_find_itself_until_one_comes() {
    for missing in ["fix", "field"] {
        let mut estimator = Roscopter::new(RoscopterSettings::default()).unwrap();
        let mut sensors = Sensors::exact(Origin::default());
        let mut truth = standing();
        // Two seconds of every other reading: two hundred pressures, and no estimate.
        for tick in 0..800 {
            truth.time = tick as f64 / 400.0;
            if tick % 4 == 0 {
                estimator.barometer(&sensors.barometer(&truth));
            }
            if missing != "fix" && tick % 40 == 0 {
                estimator.gnss(&sensors.gnss(&truth));
            }
            if missing != "field" && tick % 8 == 0 {
                estimator.magnetometer(&sensors.magnetometer(&truth));
            }
            let answer = estimator.step(&sensors.imu(&truth)).unwrap().unwrap();
            assert!(answer.estimate.is_none(), "{missing} missing at {} s", truth.time);
        }
        // The missing one comes, and with the next fix it finds itself: the first fix and that
        // one give the specific force in the world.
        for time in [2.0, 2.0025, 2.005, 2.0075, 2.01] {
            truth.time = time;
            if time == 2.0 || time == 2.01 {
                estimator.gnss(&sensors.gnss(&truth));
                estimator.magnetometer(&sensors.magnetometer(&truth));
            }
            let found = estimator.step(&sensors.imu(&truth)).unwrap().unwrap().estimate.is_some();
            assert_eq!(found, missing == "field" || time == 2.01, "{missing} came at 2 s, at {time} s");
        }
    }
}

#[test]
fn still_and_level_with_exact_readings_the_estimate_is_the_truth_and_the_covariance_shrinks() {
    // Told that its receiver has no slow error and that no bias walks, it has nothing that makes
    // it less sure as time goes on, and every reading makes it surer: every variance ends below
    // where it started, down's too, since pressures tell it the barometer's account better and
    // better. With the defaults the estimate is the same truth.
    let exact_settings = RoscopterSettings {
        gnss_horizontal_sigma: 0.0,
        gnss_vertical_sigma: 0.0,
        barometer_bias_walk: 0.0,
        gyroscope_bias_walk: 0.0,
        ..RoscopterSettings::default()
    };
    for settings in [exact_settings.clone(), RoscopterSettings::default()] {
        let mut run = Run::new(settings.clone(), Sensors::exact(Origin::default()), Flight::still(standing()), 400);
        let estimates = run.estimates(30.0);
        for (truth, motion, status) in &estimates {
            assert!((DVec3::from_array(motion.position) - truth.position).abs().max_element() < 1e-9, "{motion:?}");
            assert!(DVec3::from_array(motion.velocity).abs().max_element() < 1e-12, "{motion:?}");
            assert!(DQuat::from_array(motion.attitude).angle_between(truth.attitude) < 1e-9, "{motion:?}");
            assert_eq!(motion.rates, [0.0; 3]);
            assert!((DVec3::from_array(motion.specific_force) - DVec3::new(0.0, 0.0, -GRAVITY)).length() < 1e-12);
            let Origin { latitude, longitude, altitude } = Origin::default();
            assert_eq!(status.origin, [latitude, longitude, altitude]);
            assert_eq!(status.gyro_bias, [0.0; 3]);
            assert_eq!((status.rejected_gnss, status.rejected_barometer, status.rejected_magnetometer), (0, 0, 0));
        }
        if settings == exact_settings {
            let (first, last) = (estimates[0].2.variance, estimates[estimates.len() - 1].2.variance);
            for state in 0..12 {
                assert!(last[state] < first[state], "state {state}: {} then {}", first[state], last[state]);
            }
        }
    }
}

#[test]
fn it_reports_the_filters_variances_and_what_the_receiver_and_the_barometer_are_off_by() {
    // The filter's covariance is of its error against the receiver's and the barometer's own
    // accounts of where the vehicle is. What it reports adds what those are off by: on north and
    // east the receiver's steady variance, 1.5575² m²; on down the barometer's, which is the
    // receiver's steady vertical variance where it was anchored, 2.9666² m²; the mean of its
    // pressures, 101 of 4 Pa from 0 s to the start at 1 s, over the standard air's slope 5 m
    // above the origin; and its bias's walk of 1 Pa/√s since, a pascal over the slope for each
    // √s. The mean of pressures read evenly over a span is as far from the walk's value at the
    // last of them as the walk goes in a third of the span, so the walk is from 1 − 1/3 s.
    //
    // At the start the filter is as unsure of down as the mean pressure and that walk make it,
    // and as the fixes' mean climb, carried for half a second, makes it, 0.01/√11 m/s: but that
    // is a twentieth of a percent of it.
    let mut run = exact(standing(), 400);
    let estimates = run.estimates(30.0);
    let slope = earth::air(Origin::default().altitude + 5.0).unwrap().pressure_slope;
    let (pressures, walk) = (16.0 / (101.0 * slope * slope), 1.0 / (slope * slope));
    let starting = estimates[0].2.variance[2] - 2.9666f64.powi(2) - pressures - walk * (1.0 - 2.0 / 3.0);
    let own = pressures + walk * (1.0 - 2.0 / 3.0);
    assert!((starting / own - 1.0).abs() < 1e-3, "{starting} against {own}");
    let (truth, _, status) = estimates[estimates.len() - 1];
    let covariance = run.estimator.filter().unwrap().covariance();
    let down = 2.9666f64.powi(2) + pressures + walk * (truth.time - 2.0 / 3.0);
    let besides = [1.5575f64.powi(2), 1.5575f64.powi(2), down].into_iter().chain([0.0; 9]);
    for (state, besides) in besides.enumerate() {
        let reported = status.variance[state];
        assert!((reported - covariance[(state, state)] - besides).abs() < 1e-9, "state {state}: {reported}");
    }
    let reported = run.estimator.covariance().unwrap();
    assert_eq!(reported.diagonal().as_slice(), status.variance.as_slice());
    let apart = reported - covariance;
    assert_eq!(apart, Covariance::from_diagonal(&apart.diagonal()));
}

#[test]
fn pressures_make_down_as_sure_as_their_noise_and_the_walk_of_the_barometers_bias_let_them() {
    // The filter's down is the barometer's account, which wanders as its bias walks, 1 Pa/√s over
    // the slope, q² = (1/10.49)² m²/s 5 m above the origin; each pressure, 100 a second, tells it
    // to R = (4 Pa/10.49)². For a walk seen so, the variance before a reading is
    // P⁻ = (q²·dt + √(q⁴·dt² + 4·q²·dt·R))/2, and after it P⁻ − q²·dt: 3.59e-3 m². The velocity
    // the fixes give adds dt²·P_v a step, 3e-9 against q²·dt's 9e-5. Half a minute on, after the
    // pressure of 29.99 s, down's variance is that: not the anchor's, nor held to anything.
    let mut run = exact(standing(), 400);
    let estimates = run.estimates(29.9925);
    assert!((estimates[estimates.len() - 1].0.time - 29.99).abs() < 1e-9);
    let slope = earth::air(Origin::default().altitude + 5.0).unwrap().pressure_slope;
    let (walk, noise, dt) = ((1.0 / slope).powi(2), (4.0 / slope).powi(2), 0.01);
    let before = (walk * dt + ((walk * dt).powi(2) + 4.0 * walk * dt * noise).sqrt()) / 2.0;
    let down = run.estimator.filter().unwrap().covariance()[(2, 2)];
    assert!((down / (before - walk * dt) - 1.0).abs() < 1e-2, "{down} against {}", before - walk * dt);
}

#[test]
fn standing_on_a_slope_it_starts_with_the_tilt_its_accelerometer_reads() {
    // Rolled 0.1 rad, pitched −0.15 rad and facing −2.5 rad: the accelerometer reads gravity
    // turned into the body, which gives the tilt, and the compass is levelled with it.
    let sloped = Truth::still(DVec3::new(3.0, 4.0, 0.0), attitude(0.1, -0.15, -2.5));
    let mut run = exact(sloped, 400);
    let (truth, motion, _) = run.estimates(1.0025)[0];
    let estimated = DQuat::from_array(motion.attitude);
    // Within what an angle between two quaternions resolves, √(2ε) = 2e-8 rad.
    assert!(estimated.angle_between(truth.attitude) < 1e-7, "{estimated} against {}", truth.attitude);
}

#[test]
fn it_starts_from_the_mean_of_the_fields_it_has_read() {
    // The field it reads while it starts is turned 0.1 rad about down one way and the other in
    // turn, as near a motor whose current comes and goes: their mean is along the earth's, and
    // the heading it starts with is the truth's to within the one turn of fifty that a count of
    // them that is odd leaves over, 2 mrad. From the last of them it would be 0.1 rad off.
    let mut run = exact(standing(), 400);
    let earths = run.sensors.field;
    let first = loop {
        let turned = if (run.tick / 8).is_multiple_of(2) { 0.1 } else { -0.1 };
        run.sensors.field = DQuat::from_rotation_z(turned) * earths;
        if let Some(estimate) = run.step().estimate {
            break estimate;
        }
    };
    let off = DQuat::from_array(first.attitude).angle_between(run.flight.truth.attitude);
    assert!(off < 2.1e-3, "{off}");
}

#[test]
fn it_starts_with_no_bias_and_finds_a_constant_one() {
    // The vehicle may be turning as it starts, so the gyroscope's mean reading is not taken for
    // its bias: the bias starts at zero. A constant one of 0.004 rad/s about each axis, within the
    // ±0.005 of this workspace's calibrated gyroscope, is found within 2% in 30 s.
    let bias = DVec3::new(0.004, -0.004, 0.004);
    let mut run = exact(standing(), 400);
    run.sensors.gyroscope_bias = bias;
    let estimates = run.estimates(31.0);
    assert_eq!(estimates[0].2.gyro_bias, [0.0; 3]);
    let found = DVec3::from_array(estimates[estimates.len() - 1].2.gyro_bias);
    assert!((found - bias).abs().max_element() < 8e-5, "{found} against {bias}");
}

#[test]
fn starting_in_a_turn_banked_27_degrees_it_is_right_from_the_first_and_refuses_no_fix() {
    // At 10 m/s turning at 0.5 rad/s, a coordinated turn banks atan(5/9.81) = 27°, and the
    // accelerometer reads level: its specific force is along the body's down. The fixes' change
    // of velocity says how the world sees that force, and the start takes its attitude from the
    // two, as means over the second since the first fix. The mean of a vector that turns at r for
    // T is the middle one's, short by (rT)²/24 across the turn, and so is the attitude: 0.25/24 =
    // 0.010 rad. Read exactly, it starts within that and a millimetre of where the fix puts it,
    // every fix is taken, and the corrections take the start's error out: from 9 s on it is
    // within 0.1 mrad, a third of a percent of what it started with. What the step itself leaves
    // of a steady turn, of the order of the rate cubed times dt³/12 a step, is 7e-8 rad a second.
    let (speed, rate) = (10.0f64, 0.5f64);
    let bank = (speed * rate / GRAVITY).atan();
    let start = Truth { velocity: DVec3::new(speed, 0.0, 0.0), ..Truth::still(DVec3::ZERO, attitude(bank, 0.0, 0.0)) };
    let turning = Flight::new(start, move |t| {
        let heading = rate * t;
        let toward = DVec3::new(-heading.sin(), heading.cos(), 0.0) * speed * rate;
        (toward, DVec3::new(0.0, bank.sin() * rate, bank.cos() * rate))
    });
    let mut run = Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), turning, 400);
    let estimates = run.estimates(11.0);
    let (truth, first, _) = estimates[0];
    let bound = (rate * 1.0f64).powi(2) / 24.0;
    assert!((DVec3::from_array(first.position) - truth.position).length() < 1e-3, "{first:?}\n{truth:?}");
    assert!(DQuat::from_array(first.attitude).angle_between(truth.attitude) < bound, "{first:?}\n{truth:?}");
    for (truth, motion, status) in &estimates {
        assert!((DVec3::from_array(motion.position) - truth.position).length() < 0.02, "{motion:?}\n{truth:?}");
        if truth.time >= 9.0 {
            assert!(DQuat::from_array(motion.attitude).angle_between(truth.attitude) < 1e-4, "{motion:?}\n{truth:?}");
        }
        assert_eq!(status.rejected_gnss, 0);
    }
}

#[test]
fn moving_at_5_m_s_it_starts_with_the_fixs_velocity_and_refuses_no_fix() {
    // Flying north at 5 m/s, level, as it starts. Its velocity is the newest fix's, and where it
    // is the fix's carried on to the start's time: the estimate is the truth from the first, and
    // stays it, every fix taken.
    let cruising = Truth { velocity: DVec3::new(5.0, 0.0, 0.0), ..standing() };
    let mut run = exact(cruising, 400);
    let estimates = run.estimates(11.0);
    let (truth, first, _) = estimates[0];
    assert!((DVec3::from_array(first.velocity) - truth.velocity).length() < 1e-9, "{first:?}");
    for (truth, motion, status) in &estimates {
        assert!((DVec3::from_array(motion.position) - truth.position).length() < 1e-6, "{motion:?}\n{truth:?}");
        assert!((DVec3::from_array(motion.velocity) - truth.velocity).length() < 1e-9, "{motion:?}");
        assert_eq!(status.rejected_gnss, 0);
    }
}

#[test]
fn its_down_is_the_origins_altitude_less_the_fixes_mean_and_its_north_and_east_the_newest_fixs() {
    // 10 m above the origin. Its fixes while it starts, at 0, 0.1, ... 0.9 s, put it 0.4 m above
    // and below that in turn, and 0.2 m north and south: their mean altitude is the truth, and
    // the newest, the tenth, is 0.2 m south.
    // Ninety pressures, so that it finds itself at the fix of 0.9 s, the tenth.
    let settings = RoscopterSettings { pressure_readings: 90, ..RoscopterSettings::default() };
    let mut estimator = Roscopter::new(settings).unwrap();
    let mut sensors = Sensors::exact(Origin::default());
    let mut truth = Truth::still(DVec3::new(0.0, 0.0, -10.0), attitude(0.0, 0.0, 0.0));
    let mut first = None;
    for tick in 0..400 {
        truth.time = tick as f64 / 400.0;
        if tick % 40 == 0 {
            let off = if tick % 80 == 0 { 1.0 } else { -1.0 };
            let place = Origin::default().place(truth.position + DVec3::new(0.2 * off, 0.0, -0.4 * off)).unwrap();
            let fix = sensors.gnss(&truth);
            estimator.gnss(&Gnss {
                latitude: place.latitude,
                longitude: place.longitude,
                altitude: place.altitude,
                ..fix
            });
        }
        if tick % 4 == 0 {
            estimator.barometer(&sensors.barometer(&truth));
        }
        if tick % 8 == 0 {
            estimator.magnetometer(&sensors.magnetometer(&truth));
        }
        first = first.or(estimator.step(&sensors.imu(&truth)).unwrap().unwrap().estimate);
    }
    let position = first.unwrap().position;
    assert!((position[0] + 0.2).abs() < 1e-9 && position[1].abs() < 1e-9, "{position:?}");
    assert!((position[2] + 10.0).abs() < 1e-9, "{position:?}");
}

#[test]
fn with_the_weather_5_hpa_off_and_a_barometer_bias_down_stays_right_through_a_climb() {
    // The air's pressure at every height is the standard's times w = 1 + 500/101 325, as for a
    // sea-level pressure 5 hPa high, and the barometer reads 300 Pa low besides. Its pressures
    // are taken for changes of height from where it starts, 300 m above the origin, with the
    // air's slope there: the origin's is 3% steeper, and would put it 1.2 m low at the hold.
    //
    // It climbs 40 m in 40 s, from 2 s, and holds there for a minute. The fix's vertical velocity
    // is set to say nothing, so that down is the barometer's and the IMU's. At the hold the
    // barometer says the body is (w − 1)·40 m = 0.197 m higher than it is, from the weather; and
    // 0.079 m lower, from the air's slope at the start, which is steeper than its mean over the
    // climb by 0.0099% a metre: ½·9.9e-5·40² m. In all 0.118 m higher. The estimate is between
    // that and the IMU's, which is exact.
    let mut settings = RoscopterSettings::default();
    settings.gnss_velocity_noise[2] = 1e3;
    let mut sensors = Sensors::exact(Origin::default());
    sensors.weather = 1.0 + 500.0 / 101_325.0;
    sensors.barometer_bias = -300.0;
    let climb = |t: f64| {
        // Up at 2·sin²(π(t − 2)/40) m/s: 40 m in all.
        let s = t - 2.0;
        let up = if (0.0..40.0).contains(&s) {
            2.0 * std::f64::consts::PI / 40.0 * (2.0 * std::f64::consts::PI * s / 40.0).sin()
        } else {
            0.0
        };
        (DVec3::new(0.0, 0.0, -up), DVec3::ZERO)
    };
    let start = Truth::still(DVec3::new(0.0, 0.0, -300.0), attitude(0.0, 0.0, 1.0));
    let mut run = Run::new(settings, sensors, Flight::new(start, climb), 200);
    let estimates = run.estimates(102.0);
    let (first_truth, first, _) = estimates[0];
    assert!((first.position[2] - first_truth.position.z).abs() < 1e-9);
    let (truth, last, status) = estimates[estimates.len() - 1];
    assert!((truth.position.z + 340.0).abs() < 1e-6, "the climb: {}", truth.position.z);
    assert!((last.position[2] - truth.position.z).abs() < 0.15, "{} against {}", last.position[2], truth.position.z);
    assert_eq!(status.rejected_barometer, 0);
}
