//! When readings are put in: each at its own time, and what the time between IMU readings does.
use crate::source::{Errors, Flight, Run, Sensors, Truth, answer, attitude};
use glam::DVec3;
use nalgebra::Vector3;
use std::f64::consts::PI;
use triq_algorithm_estimators::corrections;
use triq_algorithm_estimators::model::ImuReading;
use triq_algorithm_estimators::{Roscopter, RoscopterSettings};
use triq_message_types::Gnss;
use triq_models::earth::Origin;

fn standing() -> Truth {
    Truth::still(DVec3::new(3.0, 2.0, -1.0), attitude(0.0, 0.0, 0.7))
}

/// A run at rest that has found itself and gone on to 3 s.
fn found() -> Run {
    let mut run =
        Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), 400);
    run.fly(3.0);
    run
}

fn same_filter(a: &Roscopter, b: &Roscopter) -> bool {
    let (a, b) = (a.filter().unwrap(), b.filter().unwrap());
    a.state() == b.state() && a.covariance() == b.covariance()
}

#[test]
fn a_fix_between_imu_readings_is_put_in_at_its_time() {
    // The body speeds up smoothly from 2 s to 6 s to 20 m/s east, and flies on. Its fixes come
    // half way between IMU readings, 1/800 s after one, when it is 2.5 cm short of where it is at
    // the next. Put in at its own time, each agrees with the estimate, and from ten seconds on at
    // the same speed the estimate is the truth to a tenth of a millimetre. Put in at the next IMU
    // reading's time instead, each would pull it back by a part of 2.5 cm.
    let speeding = |t: f64| {
        let s = t - 2.0;
        let east = if (0.0..4.0).contains(&s) { 20.0 * PI / 4.0 / 2.0 * (PI * s / 4.0).sin() } else { 0.0 };
        (DVec3::new(0.0, east, 0.0), DVec3::ZERO)
    };
    let mut estimator = Roscopter::new(RoscopterSettings::default()).unwrap();
    let mut sensors = Sensors::exact(Origin::default());
    let mut flight = Flight::new(standing(), speeding);
    for tick in 0..400 * 16 {
        let time = tick as f64 / 400.0;
        if tick % 40 == 0 {
            flight.to(time - 1.0 / 800.0);
            if tick > 0 {
                estimator.gnss(&sensors.gnss(&flight.truth));
            }
        }
        flight.to(time);
        let truth = flight.truth;
        if tick % 4 == 0 {
            estimator.barometer(&sensors.barometer(&truth));
        }
        if tick % 8 == 0 {
            estimator.magnetometer(&sensors.magnetometer(&truth));
        }
        let answer = answer(&mut estimator, &sensors.imu(&truth));
        if time >= 15.0 {
            assert!((truth.velocity.y - 20.0).abs() < 1e-9, "{truth:?}");
            let position = DVec3::from_array(answer.estimate.unwrap().position);
            assert!((position - truth.position).length() < 1e-4, "at {time} s: {position} against {}", truth.position);
        }
    }
}

#[test]
fn a_reading_after_the_imu_reading_of_its_time_is_put_in_at_that_time() {
    // A fix of 3 s that comes after the IMU reading of 3 s is put in with the next IMU reading, at
    // 3 s, before the filter goes on: as if it had come before.
    let mut run = found();
    let mut late = run.estimator.clone();
    let truth = Truth { time: 3.0, ..standing() };
    let (fix, imu) = (moved(run.sensors.gnss(&truth)), run.sensors.imu(&truth));
    let next = run.sensors.imu(&Truth { time: 3.0025, ..truth });
    run.estimator.gnss(&fix);
    answer(&mut run.estimator, &imu);
    answer(&mut run.estimator, &next);
    answer(&mut late, &imu);
    late.gnss(&fix);
    answer(&mut late, &next);
    assert!(same_filter(&run.estimator, &late));
}

/// A fix 1.1 cm north of where it was read, a deviation of what the filter expects of it, so
/// that putting it in changes the state and the gate lets it in.
fn moved(fix: Gnss) -> Gnss {
    Gnss { latitude: fix.latitude + 1e-7, ..fix }
}

#[test]
fn readings_of_one_time_are_put_in_the_field_first_and_the_fix_after() {
    // At 3 s a field read facing 0.01 rad further east and a fix 1.1 cm north come together. As
    // ROScopter has it, the magnetometer goes before the receiver: the estimator's filter is its
    // own predicted to 3 s, corrected by the heading, then by the fix. Each correction moves the
    // state the other is worked out at, so the other order is another filter.
    let mut run = found();
    let settings = RoscopterSettings::default();
    let mut twin = run.estimator.filter().unwrap().clone();
    let truth = Truth { time: 3.0, ..standing() };
    let fix = moved(run.sensors.gnss(&truth));
    let field = run.sensors.magnetometer(&Truth { attitude: attitude(0.0, 0.0, 0.71), ..truth });
    let imu = run.sensors.imu(&truth);
    run.estimator.gnss(&fix);
    run.estimator.magnetometer(&field);
    answer(&mut run.estimator, &imu);
    let reading =
        ImuReading { specific_force: Vector3::from(imu.acceleration), rates: Vector3::from(imu.angular_rate) };
    let noise = settings.process(run.estimator.anchor().unwrap().slope);
    twin.predict(&reading, 3.0 - run.time(1199), &noise).unwrap();
    let (noise, declination) = (settings.sensors(), settings.declination().unwrap());
    let mut other = twin.clone();
    corrections::heading(&mut twin, &field, declination, &noise).unwrap();
    corrections::gnss(&mut twin, &fix, &settings.origin, &noise).unwrap();
    corrections::gnss(&mut other, &fix, &settings.origin, &noise).unwrap();
    corrections::heading(&mut other, &field, declination, &noise).unwrap();
    let filter = run.estimator.filter().unwrap();
    assert_eq!((filter.state(), filter.covariance()), (twin.state(), twin.covariance()));
    // Apart by 6e-5 in the state: far more than rounding.
    let apart = (other.state() - twin.state()).amax();
    assert!(apart > 1e-6, "{apart}");
}

#[test]
fn time_going_back_starts_it_again_as_a_new_estimator() {
    // At 3 s the world starts again from 0.5 s. That IMU reading starts the estimator again as a
    // new one: what it had refused is forgotten, and a pressure it held from the old world, of
    // 3.05 s, is dropped. It finds itself again at the first fix after its hundredth pressure
    // from then, at 1.5 s.
    let mut run = found();
    let fix = run.sensors.gnss(&Truth { time: 3.0, ..standing() });
    run.estimator.gnss(&Gnss { latitude: f64::NAN, ..fix });
    run.estimator.barometer(&run.sensors.barometer(&Truth { time: 3.05, ..standing() }));
    run.tick = 200;
    let flown = run.fly(2.0);
    assert!(flown[0].1.estimate.is_none());
    assert_eq!((flown[0].1.status.rejected_gnss, flown[0].1.status.rejected_barometer), (0, 0));
    let first = flown.iter().position(|(_, answer)| answer.estimate.is_some()).unwrap();
    assert!((flown[first].0.time - 1.5).abs() < 1e-12, "{}", flown[first].0.time);
    assert_eq!(flown.last().unwrap().1.status.rejected_barometer, 0);
}

#[test]
fn a_gap_up_to_the_longest_is_predicted_through_and_a_longer_one_starts_it_again() {
    // At 256 Hz, whose times are exact in binary. A gap of the longest, 1 s exactly, without IMU
    // readings or anything else, and it goes on at once. Then one of 1 + 1/256 s, and it starts
    // again, says why, and finds itself again once it has a hundred pressures from then, which at
    // 128 Hz take 99/128 s.
    let mut run =
        Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), 256);
    run.fly(3.0);
    run.tick += 255;
    let answer = run.step();
    assert!(answer.estimate.is_some() && answer.notes.is_empty(), "{:?}", answer.notes);
    run.tick += 256;
    let after = run.time(run.tick);
    let flown = run.fly(2.0);
    assert!(flown[0].1.estimate.is_none());
    assert!(flown[0].1.notes.iter().any(|note| note.contains("longest gap")), "{:?}", flown[0].1.notes);
    let first = flown.iter().position(|(_, answer)| answer.estimate.is_some()).unwrap();
    assert!(flown[first].0.time >= after + 99.0 / 128.0, "{} after the gap at {after}", flown[first].0.time);
}

#[test]
fn a_gap_is_crossed_with_the_reading_before_it_held() {
    // Still, read exactly, until 2.9975 s; then nothing until a reading of 3.2 s that feels
    // 1 m/s² forward. The reading before the gap, still, is held across it, and the new one over
    // its own interval, 1/400 s, at the gap's end: the velocity gains 1 m/s² for 1/400 s, and
    // nothing for the 0.2 s before. Taken for the whole gap, it would gain 0.2 m/s.
    let mut run = found();
    let still = run.sensors.imu(&Truth { time: 3.2, ..standing() });
    let mut forward = still;
    forward.acceleration[0] += 1.0;
    let estimate = answer(&mut run.estimator, &forward).estimate.unwrap();
    let gained = DVec3::from_array(estimate.velocity).length();
    assert!((gained - 1.0 / 400.0).abs() < 1e-6, "{gained} m/s");
}

#[test]
fn a_reading_from_inside_a_gap_longer_than_the_longest_is_refused_as_it_starts_again() {
    // The IMU's readings stop at 2.9975 s and come again at 4.25 s, which starts the estimator
    // again. A pressure of 3.1 s, from before it started again, is not one of the readings it
    // starts from: it is refused, and counted.
    let mut run = found();
    run.estimator.barometer(&run.sensors.barometer(&Truth { time: 3.1, ..standing() }));
    run.tick = 1700;
    assert_eq!(run.step().status.rejected_barometer, 1);
}

#[test]
fn a_fifth_of_a_second_without_the_imu_at_5_m_s_is_predicted_through() {
    // Flying north at 5 m/s with sensors as noisy as the settings say, and the filter's error taken
    // against where the receiver and the barometer put it, as its covariance is. At 10 s the IMU's readings
    // stop for 0.2 s while the others go on; they are held, and put in at their times when it
    // comes again, the filter predicted to each with the last IMU reading held.
    //
    // Holding one reading for 0.2 s holds its error too: 0.2 m/s² for the accelerometer and
    // 0.0226 rad/s for the gyroscope, one deviation at 400 Hz. Four of them, over the gap, are
    // 0.16 m/s and 0.018 rad, and half the first times 0.2 s is 0.016 m: the estimate comes again
    // at once, within that of the truth besides four of the deviations it had before, and no fix
    // is refused, after or within the gap.
    let settings = RoscopterSettings::default();
    let errors = Errors::as_settings_say(&settings, 400.0);
    let cruising = Truth { velocity: DVec3::new(5.0, 0.0, 0.0), ..standing() };
    let mut run = Run::new(settings, Sensors::noisy(Origin::default(), errors, 7), Flight::still(cruising), 400);
    run.fly(10.0);
    let before = run.estimator.filter().unwrap().covariance().diagonal();
    for tick in 4000..4080u64 {
        run.flight.to(run.time(tick));
        let truth = run.flight.truth;
        if tick % 8 == 0 {
            let reading = run.sensors.magnetometer(&truth);
            run.estimator.magnetometer(&reading);
        }
        if tick % 4 == 0 {
            let reading = run.sensors.barometer(&truth);
            run.estimator.barometer(&reading);
        }
        if tick % 40 == 0 {
            let reading = run.sensors.gnss(&truth);
            run.estimator.gnss(&reading);
        }
    }
    run.tick = 4080;
    let answer = run.step();
    assert!(answer.estimate.is_some() && answer.notes.is_empty(), "{:?}", answer.notes);
    let error = run.own_error();
    let deviation = |state: usize| 4.0 * before[state].sqrt();
    for state in 0..3 {
        assert!(error[state].abs() < 0.016 + deviation(state), "position {state}: {}", error[state]);
        assert!(error[3 + state].abs() < 0.16 + deviation(3 + state), "velocity {state}: {}", error[3 + state]);
        assert!(error[6 + state].abs() < 0.018 + deviation(6 + state), "angle {state}: {}", error[6 + state]);
    }
    let flown = run.fly(5.0);
    assert_eq!(flown.last().unwrap().1.status.rejected_gnss, 0);
}

#[test]
fn readings_of_the_same_time_as_the_last_of_their_kind_are_passed_over() {
    // An IMU reading twice gives no second estimate and changes nothing. A fix twice is put in
    // once, and its second is not counted as refused.
    let mut run = found();
    let mut twice = run.estimator.clone();
    let truth = Truth { time: 3.0, ..standing() };
    let (fix, imu) = (moved(run.sensors.gnss(&truth)), run.sensors.imu(&truth));
    run.estimator.gnss(&fix);
    twice.gnss(&fix);
    twice.gnss(&fix);
    assert!(answer(&mut run.estimator, &imu).estimate.is_some());
    let estimate = answer(&mut twice, &imu);
    assert!(same_filter(&run.estimator, &twice));
    assert_eq!(twice.step(&imu), Ok(None));
    assert!(same_filter(&run.estimator, &twice));
    assert_eq!(estimate.status.rejected_gnss, 0);
}

#[test]
fn a_reading_older_than_the_time_it_has_reached_is_refused_and_counted() {
    // After the IMU reading of 2.9975 s, a fix of 2.95 s cannot be put in where it belongs.
    let mut run = found();
    let mut without = run.estimator.clone();
    let late = moved(run.sensors.gnss(&Truth { time: 2.95, ..standing() }));
    let imu = run.sensors.imu(&Truth { time: 3.0, ..standing() });
    run.estimator.gnss(&late);
    let estimate = answer(&mut run.estimator, &imu);
    answer(&mut without, &imu);
    assert_eq!(estimate.status.rejected_gnss, 1);
    assert!(same_filter(&run.estimator, &without));
}

#[test]
fn a_reading_ahead_of_the_imu_reading_stepped_to_but_not_of_the_newest_heard_is_kept() {
    // A node that wakes to a backlog hears its IMU readings up to 3.2 s, and a fix of 3.15 s,
    // before it steps from 3 s: the fix waits for the IMU reading of its time, and is put in.
    let mut run = found();
    let truth = Truth { time: 3.15, ..standing() };
    run.estimator.heard(&run.sensors.imu(&Truth { time: 3.2, ..truth }));
    run.estimator.gnss(&run.sensors.gnss(&truth));
    for tick in 1200..=1280 {
        let imu = run.sensors.imu(&Truth { time: run.time(tick), ..truth });
        let status = answer(&mut run.estimator, &imu).status;
        assert_eq!(status.rejected_gnss, 0, "at {} s", imu.time);
    }
}

#[test]
fn a_reading_more_than_a_tenth_of_a_second_ahead_of_the_imu_is_refused_and_counted() {
    // A pressure of 3.125 s with the IMU reading of 3 s, an eighth of a second ahead: it is from
    // a world that started again, not this one. One of 3.1 s waits for its IMU reading.
    let mut run = found();
    let truth = Truth { time: 3.0, ..standing() };
    let (far, near) = (Truth { time: 3.125, ..truth }, Truth { time: 3.1, ..truth });
    let (far, near) = (run.sensors.barometer(&far), run.sensors.barometer(&near));
    run.estimator.barometer(&far);
    run.estimator.barometer(&near);
    let imu = run.sensors.imu(&truth);
    assert_eq!(answer(&mut run.estimator, &imu).status.rejected_barometer, 1);
    let imu = run.sensors.imu(&Truth { time: 3.0025, ..truth });
    assert_eq!(answer(&mut run.estimator, &imu).status.rejected_barometer, 1);
}
