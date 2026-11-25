//! What the estimator says at rest and in flight: a bias and wrong starts put right, the way back
//! from refusing every reading, the step's own error, and how sure it is at two rates.
use crate::source::{Errors, Flight, Run, Sensors, Truth, answer, attitude, manoeuvring};
use glam::{DQuat, DVec3};
use std::f64::consts::{PI, TAU};
use triq_algorithm_estimators::RoscopterSettings;
use triq_message_types::Motion;
use triq_models::earth::{self, Origin};

fn standing() -> Truth {
    Truth::still(DVec3::new(3.0, 2.0, -1.0), attitude(0.0, 0.0, 0.7))
}

fn wrapped(angle: f64) -> f64 {
    (angle + PI).rem_euclid(TAU) - PI
}

/// The yaw of an estimate.
fn yaw(estimate: &Motion) -> f64 {
    let (yaw, _, _) = DQuat::from_array(estimate.attitude).to_euler(glam::EulerRot::ZYX);
    yaw
}

#[test]
fn a_gyroscope_bias_that_comes_after_it_starts_is_found() {
    // 2 s in, a second after it has found itself, the gyroscope's bias steps to 0.005 rad/s about
    // two axes, the most this workspace's calibrated gyroscope has, and to twice that about down.
    // Sure by then that it was nothing, the filter is moved from that slowly: a minute on, it has
    // found it to within 2%.
    let bias = DVec3::new(0.005, -0.005, 0.01);
    let mut run =
        Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), 400);
    run.fly(2.0);
    run.sensors.gyroscope_bias = bias;
    let flown = run.fly(60.0);
    let found = DVec3::from_array(flown.last().unwrap().1.status.gyro_bias);
    assert!((found - bias).abs().max_element() < 2e-4, "{found} against {bias}");
}

#[test]
fn facing_south_its_headings_are_taken_the_short_way_round() {
    // Still and facing due south, π, with sensors as noisy as the settings say: its yaw and the
    // compass's headings, each from −π to π, are on either side of π as the noise has them, 2π
    // apart in name and hundredths of a radian apart in fact. Each heading's innovation is taken
    // the short way round, and none is refused; taken the long way, half would be 2π off, past
    // the gate.
    let settings = RoscopterSettings::default();
    let errors = Errors::as_settings_say(&settings, 400.0);
    let south = Truth::still(DVec3::ZERO, attitude(0.0, 0.0, PI));
    let mut run = Run::new(settings, Sensors::noisy(Origin::default(), errors, 5), Flight::still(south), 400);
    let flown = run.estimates(10.0);
    for (truth, estimate, status) in &flown {
        assert!(wrapped(yaw(estimate) - PI).abs() < 0.02, "at {} s the yaw is {}", truth.time, yaw(estimate));
        assert_eq!(status.rejected_magnetometer, 0, "at {} s", truth.time);
    }
    let crossed = flown.iter().filter(|(_, estimate, _)| yaw(estimate) < 0.0).count();
    assert!(crossed > 0 && crossed < flown.len(), "{crossed} of {} past π", flown.len());
}

#[test]
fn a_receiver_that_steps_10_m_is_followed_again_when_every_fix_has_been_refused_for_lost_after() {
    // At rest, from 3 s the receiver puts the body 10 m east of where it was, and keeps it there.
    // Each fix is 10 m from what the filter expects, within a centimetre: refused by the gate.
    // When every fix has been refused for `lost_after`, 5 s, the fix of that time is taken for
    // where the body is, and the answer says so, and how far that moved it. From then the fixes
    // agree with it.
    let mut run =
        Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), 400);
    run.fly(3.0);
    run.sensors.gnss_offset = DVec3::new(0.0, 10.0, 0.0);
    let flown = run.fly(5.0);
    assert!(flown.iter().all(|(_, answer)| answer.notes.is_empty()), "nothing is taken before 8 s");
    assert!(flown.iter().all(|(_, answer)| (answer.estimate.unwrap().position[1] - 2.0).abs() < 1e-6));
    let (_, taken) = run.fly(0.0025).pop().unwrap();
    assert!(taken.notes.iter().any(|note| note.contains("fix") && note.contains("10.00 m")), "{:?}", taken.notes);
    // The fixes of 3 s to 7.9 s, fifty, were refused, and the fix of 8 s taken.
    assert_eq!(taken.status.rejected_gnss, 50);
    let (truth, motion, status) = run.estimates(3.0).pop().unwrap();
    let off = DVec3::from_array(motion.position) - (truth.position + DVec3::new(0.0, 10.0, 0.0));
    assert!(off.length() < 0.01, "{off}");
    assert_eq!(status.rejected_gnss, 50);
}

#[test]
fn after_a_fix_is_taken_every_fix_must_be_refused_for_lost_after_again() {
    // The receiver steps 10 m east at 3 s, and its fix of 8 s is taken; it steps 10 m more at once,
    // at 8.05 s. The lock-out's clock starts again with the take: the fixes from 8.1 s are refused
    // until 13.1 s, fifty more, and the fix of 13.1 s is taken. Counting from 3 s, it would take
    // the fix of 8.1 s at once.
    let mut run =
        Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), 400);
    run.fly(3.0);
    run.sensors.gnss_offset = DVec3::new(0.0, 10.0, 0.0);
    run.fly(5.05);
    run.sensors.gnss_offset = DVec3::new(0.0, 20.0, 0.0);
    let flown = run.fly(5.05);
    assert!(flown.iter().all(|(_, answer)| answer.notes.is_empty()), "nothing is taken before 13.1 s");
    let (_, taken) = run.fly(0.0025).pop().unwrap();
    assert!(taken.notes.iter().any(|note| note.contains("fix")), "{:?}", taken.notes);
    assert_eq!(taken.status.rejected_gnss, 100);
}

#[test]
fn starting_again_forgets_what_it_was_refusing() {
    // The receiver steps 10 m east at 3 s, and its fixes are refused. At 5 s the IMU is silent for
    // 0.3 s, past the longest gap: it starts again, from the fixes as they are, and finds itself
    // with the fix of 6.3 s. Then the receiver steps 10 m more: the fixes are refused from 6.4 s,
    // and none is taken for five seconds. Had it kept its clock from 3 s, it would take the first.
    let mut run =
        Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), 400);
    run.fly(3.0);
    run.sensors.gnss_offset = DVec3::new(0.0, 10.0, 0.0);
    run.fly(2.0);
    run.lose_imu_readings(119);
    let refused = loop {
        let answer = run.step();
        if answer.estimate.is_some() {
            break answer.status.rejected_gnss;
        }
        assert!(run.flight.truth.time < 10.0, "it has not found itself again by 10 s");
    };
    assert!((run.flight.truth.time - 6.3).abs() < 1e-9, "found again at {} s", run.flight.truth.time);
    run.sensors.gnss_offset = DVec3::new(0.0, 20.0, 0.0);
    let flown = run.fly(5.0);
    let noted = flown.iter().find(|(_, answer)| !answer.notes.is_empty());
    assert!(noted.is_none(), "{noted:?}");
    assert_eq!(flown.last().unwrap().1.status.rejected_gnss - refused, 50);
}

#[test]
fn when_the_weather_changes_every_pressure_is_refused_until_the_barometer_is_anchored_again() {
    // At rest, from 3 s the air's pressure is 3 hPa higher at every height: each pressure is 300 Pa
    // more than the anchor expects, 28.6 m of down, and refused by the gate. When every pressure
    // has been refused for `lost_after`, 5 s, it is the weather that has changed: the barometer is
    // anchored again at the newest pressures and the down it has, and the answer says so. From
    // then the pressures are taken, and down stays where it is.
    let mut run =
        Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), 400);
    run.fly(3.0);
    let air = earth::air(Origin::default().altitude + 1.0).unwrap();
    run.sensors.weather = 1.0 + 300.0 / air.pressure;
    let flown = run.fly(5.0);
    assert!(flown.iter().all(|(_, answer)| answer.notes.is_empty()), "nothing is anchored before 8 s");
    let (_, anchored) = run.fly(0.0025).pop().unwrap();
    assert!(anchored.notes.iter().any(|note| note.contains("anchors the barometer again")), "{:?}", anchored.notes);
    // The pressures of 3 s to 7.99 s, five hundred, were refused, and the one of 8 s anchored.
    assert_eq!(anchored.status.rejected_barometer, 500);
    for (truth, motion, status) in run.estimates(10.0) {
        assert_eq!(status.rejected_barometer, 500);
        assert!((motion.position[2] - truth.position.z).abs() < 1e-3, "{motion:?}");
    }
}

#[test]
fn climbing_300_m_its_down_is_where_it_is() {
    // Rising at 10 m/s for 30 s, read exactly: the barometer's pressures follow the standard
    // air's curve, and so does what the filter expects of them, so that 300 m up its down is the
    // truth to a centimetre. Along the slope where it was calibrated, it was 4.5 m off.
    let rising = Truth { velocity: DVec3::new(0.0, 0.0, -10.0), ..standing() };
    let mut run = Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(rising), 400);
    run.fly(30.0);
    let off = run.error()[2];
    assert!(off.abs() < 0.01, "{off} m, {} m up", -run.flight.truth.position.z);
}

#[test]
fn a_heading_corrects_the_yaw_and_the_bias_about_down_and_nothing_else() {
    // A field turned 0.01 rad, read once at 3 s: the yaw and the bias about down move, and every
    // other state is as it would have been without it, however their covariances go.
    let mut run =
        Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), 400);
    run.fly(3.0);
    let mut without = run.estimator.clone();
    let truth = Truth { time: 3.0, ..standing() };
    let field = run.sensors.field;
    run.sensors.field = DQuat::from_rotation_z(0.01) * field;
    let turned = run.sensors.magnetometer(&truth);
    run.estimator.magnetometer(&turned);
    let imu = run.sensors.imu(&truth);
    answer(&mut run.estimator, &imu);
    answer(&mut without, &imu);
    let (with, without) = (run.estimator.filter().unwrap().state(), without.filter().unwrap().state());
    for state in 0..12 {
        let moved = with[state] != without[state];
        assert_eq!(moved, state == 8 || state == 11, "state {state}: {} against {}", with[state], without[state]);
    }
}

#[test]
fn a_heading_refused_for_lost_after_is_taken_from_the_compass() {
    // At rest, from 3 s the declination it is told is 0.3 rad more than the field's: every
    // heading is 0.3 rad from its yaw, past the gate. After 5 s of refusing them it takes the
    // compass's, as the answer says, and goes on with the fields it then agrees with.
    let mut run =
        Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), 400);
    run.fly(3.0);
    let field = run.sensors.field;
    let declination = field.y.atan2(field.x);
    run.estimator
        .set_settings(RoscopterSettings { declination: Some(declination + 0.3), ..RoscopterSettings::default() })
        .unwrap();
    // The fields of 3 s to 7.98 s are refused, and the one of 8 s taken.
    let flown = run.fly(5.0025);
    let notes: Vec<&String> = flown.iter().flat_map(|(_, answer)| &answer.notes).collect();
    assert!(notes.iter().any(|note| note.contains("heading")), "{notes:?}");
    let (_, last, status) = run.estimates(1.0).pop().unwrap();
    assert!((wrapped(yaw(&last) - (0.7 + 0.3))).abs() < 1e-3, "{}", yaw(&last));
    let refused = status.rejected_magnetometer;
    let (_, _, later) = run.estimates(1.0).pop().unwrap();
    assert_eq!(later.rejected_magnetometer, refused);
}

/// The largest errors, after the first five seconds, of the estimator flying `flight` read
/// exactly at `hz`: of the level position, of down, of the velocity and of the attitude.
fn errors_in_flight(hz: u64) -> [f64; 4] {
    let mut run =
        Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), manoeuvring(standing()), hz);
    let mut largest = [0.0f64; 4];
    for (truth, motion, _) in run.estimates(30.0).into_iter().filter(|(truth, _, _)| truth.time >= 5.0) {
        let off = DVec3::from_array(motion.position) - truth.position;
        let errors = [
            off.truncate().length(),
            off.z.abs(),
            (DVec3::from_array(motion.velocity) - truth.velocity).length(),
            DQuat::from_array(motion.attitude).angle_between(truth.attitude),
        ];
        for (largest, error) in largest.iter_mut().zip(errors) {
            *largest = largest.max(error);
        }
    }
    largest
}

#[test]
fn in_flight_with_exact_readings_the_estimate_follows_the_truth_in_the_worlds_axes() {
    // Heun's step leaves out dt³/12 of each step's third derivative. In this flight the rates
    // change at up to 0.27 rad/s² and 0.24 rad/s³, so the angles' third derivative is under
    // 0.7 rad/s³ and the body velocity's under g times that: a step of 1/400 s leaves out 9e-10
    // rad and 9e-9 m/s. The heading and the fixes hold the angles to what about a second of
    // steps leaves, 4e-7 rad, and the velocity to a tenth of a second's, 4e-7 m/s; the bounds are
    // a few times that. The fixes hold the level position closer still, and down is off by the
    // barometer's straight line, half of 1e-4 of the climb squared, at the furthest it has been
    // from where the barometer was calibrated, as the filter follows the barometer back. The
    // velocity it sends is along the world's axes, and its attitude a quaternion of the body's:
    // either sent along the body's, or the wrong way round, would be off by metres a second and
    // tenths of a radian.
    let mut run =
        Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), manoeuvring(standing()), 400);
    let (mut start, mut furthest) = (None, 0.0f64);
    for (truth, motion, status) in run.estimates(30.0) {
        furthest = furthest.max((truth.position.z - *start.get_or_insert(truth.position.z)).abs());
        let off = DVec3::from_array(motion.position) - truth.position;
        let settled = truth.time >= 5.0;
        assert!(!settled || off.truncate().length() < 2e-5, "{motion:?}\n{truth:?}");
        assert!(off.z.abs() < 0.5e-4 * furthest * furthest + 1e-4, "{motion:?}\n{truth:?}");
        let velocity = (DVec3::from_array(motion.velocity) - truth.velocity).length();
        assert!(!settled || velocity < 2e-6, "{velocity}: {motion:?}\n{truth:?}");
        let attitude = DQuat::from_array(motion.attitude).angle_between(truth.attitude);
        assert!(!settled || attitude < 1e-6, "{attitude}: {motion:?}\n{truth:?}");
        // The rates are the reading's, the mean over its interval, less the bias the filter has
        // found: within half an interval's change of the truth's. While the flight eases in they
        // change at up to 0.27 rad/s² and 0.75/s of 0.3 rad/s besides, 0.5 rad/s² on each axis:
        // 6e-4 rad/s over 1/800 s, 1e-3 for three axes.
        let bias = DVec3::from_array(status.gyro_bias);
        assert!((DVec3::from_array(motion.rates) - (truth.rates - bias)).length() < 1e-3, "{motion:?}\n{truth:?}");
    }
}

#[test]
fn the_steps_error_in_flight_falls_as_the_square_of_the_step() {
    // Halving the step quarters what a second-order step leaves out, and halves what a
    // first-order one does. The level position, down, the velocity and the attitude fall by more
    // than three each time from 100 Hz to 400 Hz. (Down's error was the barometer's straight line,
    // 1.8 mm at any rate, until it followed the standard air's curve.)
    let errors = [100, 200, 400].map(errors_in_flight);
    for state in 0..4 {
        for pair in errors.windows(2) {
            assert!(pair[0][state] / pair[1][state] > 3.0, "{state}: {:?}", errors.map(|error| error[state]));
        }
    }
}

#[test]
fn how_sure_it_is_does_not_depend_on_the_imus_rate() {
    // At rest with exact readings, from the same start, half a minute with the IMU at 200 Hz and
    // at 400 Hz: each variance the same within 2%, what is left of the steps' own error. Noise
    // scaled by dt², as ROScopter scales it, would give the faster IMU half the process noise.
    let variance = |hz: u64| {
        let mut run =
            Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), hz);
        run.fly(30.0).last().unwrap().1.status.variance
    };
    let (slow, fast) = (variance(200), variance(400));
    for state in 0..12 {
        assert!(
            (slow[state] / fast[state] - 1.0).abs() < 0.02,
            "state {state}: {} at 200 Hz, {} at 400",
            slow[state],
            fast[state]
        );
    }
}
