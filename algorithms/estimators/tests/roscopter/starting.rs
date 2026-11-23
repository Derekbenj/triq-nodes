//! How the estimator finds itself: what it waits for, and where it starts.
use crate::source::{Flight, Run, Sensors, Truth, attitude};
use glam::{DQuat, DVec3};
use triq_algorithm_estimators::{Roscopter, RoscopterSettings};
use triq_models::earth::{GRAVITY, Origin};

/// 30 m north, 20 m west and 5 m above the origin, facing 0.7 rad east of north, still.
fn standing() -> Truth {
    Truth::still(DVec3::new(30.0, -20.0, -5.0), attitude(0.0, 0.0, 0.7))
}

fn exact(truth: Truth, hz: u64) -> Run {
    Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(truth), hz)
}

#[test]
fn nothing_is_sent_until_it_has_a_fix_a_field_and_a_hundred_pressures() {
    // From 0 s the barometer reads every 0.01 s, so its hundredth reading is at 0.99 s. The fix
    // and the field came at 0 s. With the IMU reading of 0.99 s it has found itself, and from then
    // on every IMU reading has an estimate and a status, with the reading's time.
    let mut run = exact(standing(), 400);
    let flown = run.fly(2.0);
    let first = flown.iter().position(|(_, estimate)| estimate.is_some()).unwrap();
    assert_eq!(flown[first].0.time, 0.99);
    for (truth, estimate) in &flown[first..] {
        let estimate = estimate.expect("an estimate for every IMU reading once it has found itself");
        assert_eq!((estimate.motion.time, estimate.status.time), (truth.time, truth.time));
        assert!(estimate.status.located);
    }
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
            assert_eq!(estimator.step(&sensors.imu(&truth)), Ok(None), "{missing} missing at {} s", truth.time);
        }
        truth.time = 2.0;
        match missing {
            "fix" => estimator.gnss(&sensors.gnss(&truth)),
            _ => estimator.magnetometer(&sensors.magnetometer(&truth)),
        }
        assert!(estimator.step(&sensors.imu(&truth)).unwrap().is_some(), "{missing} came at 2 s");
    }
}

#[test]
fn still_and_level_with_exact_readings_the_estimate_is_the_truth_and_the_covariance_shrinks() {
    let mut run = exact(standing(), 400);
    let flown = run.fly(30.0);
    let estimates: Vec<_> = flown.iter().filter_map(|(truth, estimate)| estimate.map(|e| (truth, e))).collect();
    for (truth, estimate) in &estimates {
        let motion = estimate.motion;
        assert!((DVec3::from_array(motion.position) - truth.position).abs().max_element() < 1e-9, "{motion:?}");
        assert!(DVec3::from_array(motion.velocity).abs().max_element() < 1e-12, "{motion:?}");
        assert!(DQuat::from_array(motion.attitude).angle_between(truth.attitude) < 1e-9, "{motion:?}");
        assert_eq!(motion.rates, [0.0; 3]);
        assert_eq!(motion.specific_force, [0.0, 0.0, -GRAVITY]);
        let status = estimate.status;
        let Origin { latitude, longitude, altitude } = Origin::default();
        assert_eq!(status.origin, [latitude, longitude, altitude]);
        assert_eq!(status.gyro_bias, [0.0; 3]);
        assert_eq!((status.rejected_gnss, status.rejected_barometer, status.rejected_magnetometer), (0, 0, 0));
    }
    // Every variance but down's ends below where it started, and so does their sum. The
    // barometer reads to 10 Pa, about a metre, a hundred times a second, and holds down's within
    // a few centimetres against the process noise that grows it.
    let (first, last) = (estimates[0].1.status.variance, estimates[estimates.len() - 1].1.status.variance);
    assert!(last.iter().sum::<f64>() < first.iter().sum::<f64>(), "{first:?}\n{last:?}");
    for state in (0..12).filter(|state| *state != 2) {
        assert!(last[state] < first[state], "state {state}: {} then {}", first[state], last[state]);
    }
    assert!(last[2] < 1e-3, "{}", last[2]);
    assert_eq!(last.as_slice(), run.estimator.filter().unwrap().covariance().diagonal().as_slice());
}

#[test]
fn standing_on_a_slope_it_starts_with_the_tilt_its_accelerometer_reads() {
    // Rolled 0.1 rad, pitched −0.15 rad and facing −2.5 rad: the accelerometer reads gravity
    // turned into the body, which gives the tilt, and the compass is levelled with it.
    let sloped = Truth::still(DVec3::new(3.0, 4.0, 0.0), attitude(0.1, -0.15, -2.5));
    let mut run = exact(sloped, 400);
    let flown = run.fly(1.0);
    let (truth, estimate) = flown.iter().find(|(_, estimate)| estimate.is_some()).unwrap();
    let estimated = DQuat::from_array(estimate.unwrap().motion.attitude);
    assert!(estimated.angle_between(truth.attitude) < 1e-12, "{estimated} against {}", truth.attitude);
}

#[test]
fn a_constant_gyroscope_bias_is_its_mean_reading_while_it_starts() {
    // Still, the gyroscope reads its bias alone. The estimate's rates are the reading less it,
    // and the attitude does not drift with it.
    let bias = DVec3::new(0.02, -0.03, 0.05);
    let mut run = exact(standing(), 400);
    run.sensors.gyroscope_bias = bias;
    let flown = run.fly(10.0);
    for (truth, estimate) in flown.iter().filter_map(|(truth, estimate)| estimate.map(|e| (truth, e))) {
        assert!((DVec3::from_array(estimate.status.gyro_bias) - bias).abs().max_element() < 1e-15);
        assert!(DVec3::from_array(estimate.motion.rates).abs().max_element() < 1e-15);
        assert!(DQuat::from_array(estimate.motion.attitude).angle_between(truth.attitude) < 1e-12);
    }
}

#[test]
fn its_down_is_the_origins_altitude_less_the_fixes_mean_and_its_north_and_east_the_newest_fixs() {
    // 10 m above the origin. Its fixes while it starts, at 0, 0.1, ... 0.9 s, put it 0.4 m above
    // and below that in turn, and 0.2 m north and south: their mean altitude is the truth, and
    // the newest, the tenth, is 0.2 m south.
    let mut estimator = Roscopter::new(RoscopterSettings::default()).unwrap();
    let mut sensors = Sensors::exact(Origin::default());
    let mut truth = Truth::still(DVec3::new(0.0, 0.0, -10.0), attitude(0.0, 0.0, 0.0));
    let mut first = None;
    for tick in 0..400 {
        truth.time = tick as f64 / 400.0;
        if tick % 40 == 0 {
            let off = if tick % 80 == 0 { 1.0 } else { -1.0 };
            let place = Origin::default().place(truth.position + DVec3::new(0.2 * off, 0.0, -0.4 * off)).unwrap();
            let fix = sensors.gnss(&truth);
            estimator.gnss(&triq_message_types::Gnss {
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
        first = first.or(estimator.step(&sensors.imu(&truth)).unwrap());
    }
    let position = first.unwrap().motion.position;
    assert!((position[0] + 0.2).abs() < 1e-9 && position[1].abs() < 1e-9, "{position:?}");
    assert!((position[2] + 10.0).abs() < 1e-9, "{position:?}");
}

#[test]
fn with_the_weather_5_hpa_off_and_a_barometer_bias_down_stays_right_through_a_climb() {
    // The air's pressure at every height is the standard's times w = 1 + 500/101 325, as for a
    // sea-level pressure 5 hPa high, and the barometer reads 300 Pa low besides. Its pressures
    // are taken for changes of height from where it starts, 10 m above the origin.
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
    let start = Truth::still(DVec3::new(0.0, 0.0, -10.0), attitude(0.0, 0.0, 1.0));
    let mut run = Run::new(settings, sensors, Flight::new(start, climb), 200);
    let flown = run.fly(102.0);
    let (first_truth, first) = flown.iter().find(|(_, estimate)| estimate.is_some()).unwrap();
    assert!((first.unwrap().motion.position[2] - first_truth.position.z).abs() < 1e-9);
    let (truth, last) = flown.last().unwrap();
    assert!((truth.position.z + 50.0).abs() < 1e-6, "the climb: {}", truth.position.z);
    let last = last.unwrap();
    assert!(
        (last.motion.position[2] - truth.position.z).abs() < 0.15,
        "{} against {}",
        last.motion.position[2],
        truth.position.z
    );
    assert_eq!(last.status.rejected_barometer, 0);
}
