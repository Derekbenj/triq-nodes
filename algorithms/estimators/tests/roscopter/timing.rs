//! When readings are put in: each at its own time, and what the time between IMU readings does.
use crate::source::{Flight, Run, Sensors, Truth, answer, attitude, manoeuvring, turning};
use glam::DVec3;
use nalgebra::Vector3;
use std::f64::consts::PI;
use std::time::{Duration, Instant};
use triq_algorithm_estimators::corrections;
use triq_algorithm_estimators::model::ImuReading;
use triq_algorithm_estimators::{Roscopter, RoscopterSettings};
use triq_message_types::{Gnss, Imu};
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
    let (noise, declination, earths) = (settings.sensors(), settings.declination().unwrap(), settings.field().unwrap());
    let mut other = twin.clone();
    corrections::heading(&mut twin, &field, &earths, declination, &noise).unwrap();
    corrections::gnss(&mut twin, &fix, &settings.origin, &noise).unwrap();
    corrections::gnss(&mut other, &fix, &settings.origin, &noise).unwrap();
    corrections::heading(&mut other, &field, &earths, declination, &noise).unwrap();
    let filter = run.estimator.filter().unwrap();
    assert_eq!((filter.state(), filter.covariance()), (twin.state(), twin.covariance()));
    // Apart by 6e-5 in the state: far more than rounding.
    let apart = (other.state() - twin.state()).amax();
    assert!(apart > 1e-6, "{apart}");
}

#[test]
fn time_going_back_starts_it_again_as_a_new_estimator() {
    // At 3 s the world starts again from 0.5 s. That IMU reading starts the estimator again as a
    // new one: what it had refused is forgotten, and what it held is dropped, a pressure from the
    // old world, of 3.05 s, and the readings of 0.5 s that came before the IMU reading that showed
    // the world had started again. Its means begin with the next fix, of 0.6 s, and end with the
    // first fix after a hundred pressures from then, of 1.6 s, when it finds itself again.
    let mut run = found();
    let fix = run.sensors.gnss(&Truth { time: 3.0, ..standing() });
    run.estimator.gnss(&Gnss { latitude: f64::NAN, ..fix });
    run.estimator.barometer(&run.sensors.barometer(&Truth { time: 3.05, ..standing() }));
    run.tick = 200;
    let flown = run.fly(2.0);
    assert!(flown[0].1.estimate.is_none());
    assert_eq!((flown[0].1.status.rejected_gnss, flown[0].1.status.rejected_barometer), (0, 0));
    let first = flown.iter().position(|(_, answer)| answer.estimate.is_some()).unwrap();
    assert!((flown[first].0.time - 1.6).abs() < 1e-12, "{}", flown[first].0.time);
    assert_eq!(flown.last().unwrap().1.status.rejected_barometer, 0);
}

#[test]
fn a_gap_up_to_the_longest_is_predicted_through_and_a_longer_one_starts_it_again() {
    // A gap of the longest, from the reading of 3 s to the reading of 3.2 s, without IMU readings or
    // anything else, and it goes on at once: 3.2 − 3.0 is 0.20000000000000018 in floating point,
    // the longest but for rounding, and rounding is no gap. Then one of 0.2025 s, and it starts
    // again, says why, and finds itself again once it has a hundred pressures from then, which at
    // 100 Hz take 0.99 s.
    let mut run = found();
    run.step();
    run.tick += 79;
    let answer = run.step();
    assert!(answer.estimate.is_some() && answer.notes.is_empty(), "{:?}", answer.notes);
    run.tick += 80;
    let after = run.time(run.tick);
    let flown = run.fly(2.0);
    assert!(flown[0].1.estimate.is_none());
    assert!(flown[0].1.notes.iter().any(|note| note.contains("longest gap")), "{:?}", flown[0].1.notes);
    let first = flown.iter().position(|(_, answer)| answer.estimate.is_some()).unwrap();
    assert!(flown[first].0.time >= after + 0.99, "{} after the gap at {after}", flown[first].0.time);
}

#[test]
fn a_gap_is_more_than_twice_the_usual_interval() {
    // At rest, read exactly at 400 Hz, and then, with the other sensors silent, a reading that
    // feels 1 m/s² forward. With one reading lost before it, it comes 5 ms after the last, twice
    // the usual 2.5 ms: no gap, and it is the mean over its 5 ms, so the velocity gains 5 mm/s.
    // With two lost, 7.5 ms: a gap, across which the reading before, still, is held, and the new
    // one stands for its usual 2.5 ms at the gap's end: 2.5 mm/s.
    for (lost, gains) in [(1, 0.005), (2, 0.0025)] {
        let mut run = found();
        (run.fixes, run.pressures, run.fields) = (false, false, false);
        run.lose_imu_readings(lost);
        let mut forward = run.sensors.imu(&Truth { time: run.time(run.tick), ..standing() });
        forward.acceleration[0] += 1.0;
        let estimate = answer(&mut run.estimator, &forward).estimate.unwrap();
        let gained = DVec3::from_array(estimate.velocity).length();
        assert!((gained - gains).abs() < 1e-7, "{lost} lost: {gained} m/s");
    }
}

#[test]
fn one_reading_a_moment_after_the_last_changes_nothing_to_speak_of_and_costs_no_time() {
    // Manoeuvring, read exactly at 400 Hz: at 3 s one reading comes a microsecond after the last,
    // or a tenth of a millisecond, the mean over that moment, and the next is the mean over the
    // rest of its interval. The usual interval stays 2.5 ms, so nothing after is a gap: ten
    // seconds on, the state is within 1e-9 of the one without it (it is 1e-12 off), its covariance
    // within a hundred-thousandth (8e-7), and flying those seconds takes no longer than without.
    // (Were the moment taken for the usual interval, each reading after would be a gap crossed in
    // steps of it: 2,500 or 25 times the work.) The two are flown by turns, half a second at a
    // time, so that a machine busy with other tests slows both alike, and the middle of the twenty
    // half seconds each is compared, which a moment the machine gave to another test does not move.
    for after in [1e-6, 1e-4] {
        let start = || {
            let flight = manoeuvring(standing());
            let mut run = Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), flight, 400);
            run.fly(3.0);
            run
        };
        let (mut plain, mut slipped) = (start(), start());
        slipped.read_imu_after(after);
        let (mut plain_took, mut slipped_took) = (Vec::new(), Vec::new());
        for _ in 0..20 {
            let clock = Instant::now();
            plain.fly(0.5);
            plain_took.push(clock.elapsed());
            let clock = Instant::now();
            slipped.fly(0.5);
            slipped_took.push(clock.elapsed());
        }
        let middle = |mut took: Vec<Duration>| {
            took.sort();
            took[took.len() / 2]
        };
        let (plain_took, slipped_took) = (middle(plain_took), middle(slipped_took));
        let (a, b) = (plain.estimator.filter().unwrap(), slipped.estimator.filter().unwrap());
        let apart = a.state() - b.state();
        assert!(apart.amax() < 1e-9, "{after} s: {apart}");
        let covariance = (a.covariance() - b.covariance()).component_div(a.covariance()).amax();
        assert!(covariance < 1e-5, "{after} s: {covariance}");
        assert!(slipped_took < plain_took * 3, "{after} s: {slipped_took:?} against {plain_took:?}");
    }
}

#[test]
fn a_gap_is_crossed_with_the_reading_before_it_held() {
    // Still, read exactly, until 2.9975 s; then nothing until a reading of 3.1 s that feels
    // 1 m/s² forward. The reading before the gap, still, is held across it, and the new one over
    // its own interval, 1/400 s, at the gap's end: the velocity gains 1 m/s² for 1/400 s, and
    // nothing for the 0.1 s before. Taken for the whole gap, it would gain 0.1 m/s.
    let mut run = found();
    let still = run.sensors.imu(&Truth { time: 3.1, ..standing() });
    let mut forward = still;
    forward.acceleration[0] += 1.0;
    let estimate = answer(&mut run.estimator, &forward).estimate.unwrap();
    let gained = DVec3::from_array(estimate.velocity).length();
    assert!((gained - 1.0 / 400.0).abs() < 1e-6, "{gained} m/s");
}

#[test]
fn a_gap_is_crossed_holding_the_reading_before_it_and_its_error_with_it() {
    // A reading of 3 s, and the next of 3.1 s with nothing between: the filter is held from 3 s to
    // the start of the new reading's usual interval, 3.0975 s, in 39 steps of the usual 1/400 s,
    // the held reading having stood for its own 1/400 s before the gap; then the new reading
    // covers the usual interval. A filter stepped so by hand is the estimator's.
    let mut run = found();
    let still = run.sensors.imu(&Truth { time: 3.0, ..standing() });
    answer(&mut run.estimator, &still);
    let mut twin = run.estimator.filter().unwrap().clone();
    let noise = RoscopterSettings::default().process(run.estimator.anchor().unwrap().slope);
    let mut forward = run.sensors.imu(&Truth { time: 3.1, ..standing() });
    forward.acceleration[0] += 1.0;
    answer(&mut run.estimator, &forward);
    let reading = |imu: &Imu| ImuReading {
        specific_force: Vector3::from(imu.acceleration),
        rates: Vector3::from(imu.angular_rate),
    };
    twin.hold(&noise, 1.0 / 400.0);
    for _ in 0..39 {
        twin.predict(&reading(&still), (3.1 - 1.0 / 400.0 - 3.0) / 39.0, &noise).unwrap();
    }
    twin.release();
    twin.predict(&reading(&forward), 1.0 / 400.0, &noise).unwrap();
    let filter = run.estimator.filter().unwrap();
    assert!((filter.state() - twin.state()).amax() < 1e-12, "{}", filter.state() - twin.state());
    let apart = (filter.covariance() - twin.covariance()).amax() / twin.covariance().amax();
    assert!(apart < 1e-9, "{apart}");
}

#[test]
fn a_gap_in_a_steady_turn_is_crossed_in_steps_of_the_usual_interval() {
    // Turning at 1 rad/s at 5 m/s, read exactly, the IMU feels the same each reading: the reading
    // held across a gap of 0.2 s misses nothing, and the estimate after it is as good as without
    // the gap, 7e-7 m. The pressures that come in the gap cut it into pieces of 0.01 s; each taken
    // in one step rather than in steps of the usual interval would leave what Heun's step leaves
    // of an arc, v·r²·dt³/12, 4e-7 m a piece and 7e-6 m in all. No fix comes in the gap to put the
    // position right.
    let mut run =
        Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), turning(standing(), 5.0, 1.0), 400);
    run.fly(8.0);
    run.fixes = false;
    run.lose_imu_readings(79);
    let estimate = run.step().estimate.unwrap();
    let off = (DVec3::from_array(estimate.position) - run.flight.truth.position).length();
    assert!(off < 2e-6, "{off} m");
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
