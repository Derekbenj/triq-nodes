//! When readings are put in: each at its own time, and what the time between IMU readings does.
use crate::source::{Flight, Run, Sensors, Truth, answer, attitude};
use glam::DVec3;
use std::f64::consts::PI;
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
fn time_going_back_starts_it_again() {
    // At 3 s the world starts again from 0.5 s. That IMU reading starts the estimator again, and
    // it finds itself again with its hundredth pressure from then, at 1.49 s.
    let mut run = found();
    run.tick = 200;
    let flown = run.fly(2.0);
    assert!(flown[0].1.estimate.is_none());
    let first = flown.iter().position(|(_, answer)| answer.estimate.is_some()).unwrap();
    assert!((flown[first].0.time - 1.49).abs() < 1e-12, "{}", flown[first].0.time);
}

#[test]
fn a_gap_of_more_than_a_tenth_of_a_second_starts_it_again_and_a_shorter_one_does_not() {
    // 1/16 s without IMU readings, and it goes on; then 1/8 s, and it starts again.
    let mut run = found();
    run.tick += 24;
    assert!(run.step().estimate.is_some());
    run.tick += 49;
    let after = run.time(run.tick);
    let flown = run.fly(2.0);
    assert!(flown[0].1.estimate.is_none());
    let first = flown.iter().position(|(_, answer)| answer.estimate.is_some()).unwrap();
    assert!(flown[first].0.time > after + 0.9, "{} after the gap at {after}", flown[first].0.time);
}

#[test]
fn a_reading_from_inside_a_gap_is_refused_as_it_starts_again() {
    // The IMU's readings stop at 2.9975 s and come again at 3.2 s, which starts the estimator
    // again. A pressure of 3.1 s, from before it started again, is not one of the readings it
    // starts from: it is refused, and counted in the status once it has found itself.
    let mut run = found();
    run.estimator.barometer(&run.sensors.barometer(&Truth { time: 3.1, ..standing() }));
    run.tick = 1280;
    let flown = run.fly(1.5);
    let first = flown.iter().find(|(_, answer)| answer.estimate.is_some()).unwrap().1.clone();
    assert_eq!(first.status.rejected_barometer, 1);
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
fn a_reading_more_than_a_tenth_of_a_second_ahead_of_the_imu_is_refused_and_counted() {
    // A pressure of 3.5 s with the IMU reading of 3 s: no IMU reading this side of a gap reaches
    // it. One of 3.1 s waits for its IMU reading.
    let mut run = found();
    let truth = Truth { time: 3.0, ..standing() };
    let (far, near) = (Truth { time: 3.5, ..truth }, Truth { time: 3.1, ..truth });
    let (far, near) = (run.sensors.barometer(&far), run.sensors.barometer(&near));
    run.estimator.barometer(&far);
    run.estimator.barometer(&near);
    let imu = run.sensors.imu(&truth);
    assert_eq!(answer(&mut run.estimator, &imu).status.rejected_barometer, 1);
    let imu = run.sensors.imu(&Truth { time: 3.0025, ..truth });
    assert_eq!(answer(&mut run.estimator, &imu).status.rejected_barometer, 1);
}
