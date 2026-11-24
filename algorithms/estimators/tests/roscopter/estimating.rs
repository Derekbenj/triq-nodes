//! What the estimator says at rest and in flight: a bias and wrong starts put right, its errors
//! against what its covariance says they are, and how sure it is at two rates.
use crate::source::{Flight, Noise, Run, Sensors, Truth, answer, attitude};
use glam::{DQuat, DVec3};
use std::f64::consts::{PI, TAU};
use triq_algorithm_estimators::RoscopterSettings;
use triq_message_types::Motion;
use triq_models::earth::Origin;

fn standing() -> Truth {
    Truth::still(DVec3::new(3.0, 2.0, -1.0), attitude(0.0, 0.0, 0.7))
}

/// From rest, from 2 s it eases over 2 s into accelerating every way and turning about every
/// axis: up to 1 m/s² and 0.3 rad/s, in waves of a few seconds. It goes up and down by no more
/// than 4 m, so that the barometer's model holds.
fn flight(start: Truth) -> Flight {
    Flight::new(start, |t| {
        let x = ((t - 2.0) / 2.0).clamp(0.0, 1.0);
        let ease = x * x * (3.0 - 2.0 * x);
        let s = t - 2.0;
        let acceleration = DVec3::new((0.5 * s).sin(), 0.8 * (0.3 * s + 1.0).sin(), -0.3 * (0.4 * s).cos());
        let rates = DVec3::new(0.3 * (0.9 * s).sin(), 0.25 * (0.7 * s + 0.5).sin(), 0.2 * (0.35 * s).sin());
        (acceleration * ease, rates * ease)
    })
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
    // 2 s in, a second after it has found itself, the gyroscope's bias steps to half the bias's
    // starting deviation about two axes, and to all of it about down. Twenty seconds on, it has
    // found it to within 2%.
    let bias = DVec3::new(0.005, -0.005, 0.01);
    let mut run =
        Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), 400);
    run.fly(2.0);
    run.sensors.gyroscope_bias = bias;
    let flown = run.fly(20.0);
    let found = DVec3::from_array(flown.last().unwrap().1.status.gyro_bias);
    assert!((found - bias).abs().max_element() < 2e-4, "{found} against {bias}");
}

#[test]
fn a_wrong_starting_heading_is_put_right_the_short_way() {
    // While it starts, its magnetometer is disturbed: the field it reads is turned 1 rad west
    // about down, so that it starts facing 1 rad east of the truth. Facing 3 rad, it starts at
    // 4 rad, which is −2.28: the short way back to 3 is across ±π. From the first reading of the
    // undisturbed field it turns back that way, never further from the truth than it started,
    // and in a few readings is within 0.01 rad.
    let mut run = Run::new(
        RoscopterSettings::default(),
        Sensors::exact(Origin::default()),
        Flight::still(Truth::still(DVec3::ZERO, attitude(0.0, 0.0, 3.0))),
        400,
    );
    let field = run.sensors.field;
    run.sensors.field = DQuat::from_rotation_z(-1.0) * field;
    let started = run.estimates(1.0025);
    let (_, first, _) = started[started.len() - 1];
    assert!((wrapped(yaw(&first) - 3.0) - 1.0).abs() < 1e-9, "{}", yaw(&first));
    run.sensors.field = field;
    let flown = run.estimates(1.0);
    for (_, estimate, _) in &flown {
        assert!(wrapped(yaw(estimate) - 3.0).abs() <= 1.0 + 1e-9);
    }
    let (_, last, _) = flown[flown.len() - 1];
    assert!(wrapped(yaw(&last) - 3.0).abs() < 0.01, "{}", yaw(&last));
}

#[test]
fn a_heading_correction_that_goes_part_of_the_way_goes_the_short_way() {
    // The same start, 1 rad east of the truth across ±π, with a magnetometer trusted to 0.8 rad,
    // so that the first correction moves the yaw only part of the way: P/(P + R), with P the
    // heading's deviation squared, 1, and what the tilt's 0.2 rad makes of the compass, tan 65.2°
    // times that, squared: 1.19; and R 0.64. That is 0.65. The short way it is 0.65 rad back, to
    // 0.35 rad from the truth. The long way, 0.65 of 2π − 1 = 5.28 rad forward, would put it 1.85
    // rad from the truth, further than it started.
    let settings = RoscopterSettings { heading_noise: 0.8, ..RoscopterSettings::default() };
    let mut run = Run::new(
        settings,
        Sensors::exact(Origin::default()),
        Flight::still(Truth::still(DVec3::ZERO, attitude(0.0, 0.0, 3.0))),
        400,
    );
    let field = run.sensors.field;
    run.sensors.field = DQuat::from_rotation_z(-1.0) * field;
    run.fly(1.0025);
    run.sensors.field = field;
    let flown = run.estimates(4.0);
    for (_, estimate, _) in &flown {
        assert!(wrapped(yaw(estimate) - 3.0).abs() <= 1.0 + 1e-9, "{}", yaw(estimate));
    }
    let (_, last, _) = flown[flown.len() - 1];
    assert!(wrapped(yaw(&last) - 3.0).abs() < 0.03, "{}", yaw(&last));
}

#[test]
fn a_receiver_that_steps_10_m_is_followed_again_when_every_fix_has_been_refused_for_lost_after() {
    // At rest, from 3 s the receiver puts the body 10 m east of where it was, and keeps it there.
    // Each fix is 10 m from what the filter expects, within a centimetre: refused by the gate.
    // When every fix has been refused for `lost_after`, 5 s, the fix of that time is taken for
    // where the body is, and the answer says so. From then the fixes agree with it.
    let mut run =
        Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), 400);
    run.fly(3.0);
    run.sensors.gnss_offset = DVec3::new(0.0, 10.0, 0.0);
    let flown = run.fly(5.0);
    assert!(flown.iter().all(|(_, answer)| answer.notes.is_empty()), "nothing is taken before 8 s");
    assert!(flown.iter().all(|(_, answer)| (answer.estimate.unwrap().position[1] - 2.0).abs() < 1e-6));
    let (_, taken) = run.fly(0.0025).pop().unwrap();
    assert!(taken.notes.iter().any(|note| note.contains("fix")), "{:?}", taken.notes);
    // The fixes of 3 s to 7.9 s, fifty, were refused, and the fix of 8 s taken.
    assert_eq!(taken.status.rejected_gnss, 50);
    let (truth, motion, status) = run.estimates(3.0).pop().unwrap();
    let off = DVec3::from_array(motion.position) - (truth.position + DVec3::new(0.0, 10.0, 0.0));
    assert!(off.length() < 0.01, "{off}");
    assert_eq!(status.rejected_gnss, 50);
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
    let mut run = Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), flight(standing()), hz);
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
    // a few times that. The level position follows the velocity's error over the ten seconds the
    // fixes take to pull it back, 4e-6 m, and down is off by the barometer's straight line, half
    // of 1e-4 of the climb squared, at the furthest it has been from where the barometer was
    // calibrated, as the filter follows the barometer back. The velocity it sends is along the world's axes, and its
    // attitude a quaternion of the body's: either sent along the body's, or the wrong way round,
    // would be off by metres a second and tenths of a radian.
    let mut run = Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), flight(standing()), 400);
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
    // first-order one does. The level position, the velocity and the attitude fall by more than
    // three each time from 100 Hz to 400 Hz. Down's error is the barometer's model, the same at
    // any rate.
    let errors = [100, 200, 400].map(errors_in_flight);
    for state in [0, 2, 3] {
        for pair in errors.windows(2) {
            assert!(pair[0][state] / pair[1][state] > 3.0, "{state}: {:?}", errors.map(|error| error[state]));
        }
    }
    assert!((errors[0][1] / errors[2][1] - 1.0).abs() < 0.01, "{:?}", errors.map(|error| error[1]));
}

/// The settings for a still start, read at 400 Hz for its first second, with sensors as noisy as
/// the settings say, a fix's altitude exact, a bias drawn as `bias_deviation` says, and nothing
/// moving the truth that its readings do not say. Where, how fast and how high come from what the
/// sensors' noise settings say of a fix. What has a deviation of its own is set to what that
/// start finds:
///
/// - roll and pitch, from the mean of 400 accelerometer readings of 0.0123 m/s² per √Hz, each
///   0.245 m/s² at 400 Hz: 0.0123 m/s², or 1.25e-3 rad of g; against the change of velocity of
///   two fixes of 0.007 m/s a second apart, √2·0.007 m/s², or 1.0e-3 rad of g: 1.6e-3 in all;
/// - the heading's own error, from the mean of 50 fields of 2.0e-7 T on each axis, across the
///   level 21.2 µT of the field: 2.0e-7/(21.2e-6·√50) = 1.35e-3 rad. What the tilt makes of it
///   the start works out for itself;
/// - the gyroscope's bias: what it is drawn from, 0.005 rad/s, a calibrated gyroscope's.
///
/// A fix's altitude is off by 0.5 m, so that the anchor's own error is half the start's down's.
/// The process noise is none, since the truth has none.
fn as_its_start_finds() -> RoscopterSettings {
    RoscopterSettings {
        tilt_deviation: 1.6e-3,
        heading_deviation: 1.35e-3,
        bias_deviation: 0.005,
        gnss_altitude_noise: 0.5,
        process_noise: [0.0; 12],
        ..RoscopterSettings::default()
    }
}

/// A flight to test the estimator's consistency in.
#[derive(Clone, Copy)]
struct Trial {
    flight: fn(Truth) -> Flight,
    /// The IMU's rate.
    hz: u64,
    /// When the receiver stops, if it does.
    fixes_stop: Option<f64>,
}

impl Trial {
    fn at(flight: fn(Truth) -> Flight) -> Self {
        Self { flight, hz: 400, fixes_stop: None }
    }
}

/// The mean of the normalised estimation error squared over sixteen runs with different noise,
/// at each of `times`, for the estimator flying `trial`, every sensor as noisy as the settings
/// say from the first reading: the barometer's calibration is off by the mean of its noise, and
/// the fixes' altitude by theirs.
fn mean_nees(trial: Trial, times: &[f64]) -> Vec<f64> {
    let runs = 16;
    let Trial { flight, hz, fixes_stop } = trial;
    let each: Vec<Vec<f64>> = std::thread::scope(|scope| {
        let threads: Vec<_> = (0..runs)
            .map(|seed| {
                scope.spawn(move || {
                    let settings = as_its_start_finds();
                    let altitude = settings.gnss_altitude_noise;
                    let mut noise = Noise::as_settings_say(&settings, hz as f64, altitude, seed + 1);
                    let bias = noise.normal.three() * settings.bias_deviation;
                    let mut run = Run::new(settings, Sensors::noisy(Origin::default(), noise), flight(standing()), hz);
                    run.sensors.gyroscope_bias = bias;
                    while run.step().estimate.is_none() {}
                    let mut now = run.time(run.tick);
                    times
                        .iter()
                        .map(|time| {
                            if let Some(stop) = fixes_stop.filter(|stop| now < *stop && *stop < *time) {
                                run.fly(stop - now);
                                (run.fixes, now) = (false, stop);
                            }
                            run.fly(time - now);
                            now = *time;
                            run.nees()
                        })
                        .collect()
                })
            })
            .collect();
        threads.into_iter().map(|thread| thread.join().unwrap()).collect()
    });
    (0..times.len()).map(|at| each.iter().map(|run| run[at]).sum::<f64>() / runs as f64).collect()
}

/// Sixteen times the mean of sixteen draws of χ² with twelve degrees of freedom is χ² with 192.
/// Its 0.05% and 99.95% points, worked out by bisection on its regularised incomplete gamma
/// function, over sixteen. A filter whose covariance is right is outside this band one time in a
/// thousand at any one time, and at one of the four times at most one in 250.
const BAND: (f64, f64) = (8.374, 16.443);

#[test]
fn at_rest_with_noise_the_errors_are_what_the_covariance_says() {
    let times = [5.0, 10.0, 20.0, 30.0];
    for (time, nees) in times.iter().zip(mean_nees(Trial::at(Flight::still), &times)) {
        assert!(BAND.0 < nees && nees < BAND.1, "at {time} s the mean NEES is {nees}");
    }
}

#[test]
fn in_flight_with_noise_the_errors_are_what_the_covariance_says() {
    let times = [5.0, 10.0, 20.0, 30.0];
    for (time, nees) in times.iter().zip(mean_nees(Trial::at(flight), &times)) {
        assert!(BAND.0 < nees && nees < BAND.1, "at {time} s the mean NEES is {nees}");
    }
}

#[test]
fn in_flight_at_100_and_200_hz_the_errors_are_what_the_covariance_says() {
    let times = [5.0, 10.0, 20.0, 30.0];
    for hz in [100, 200] {
        for (time, nees) in times.iter().zip(mean_nees(Trial { hz, ..Trial::at(flight) }, &times)) {
            assert!(BAND.0 < nees && nees < BAND.1, "at {hz} Hz and {time} s the mean NEES is {nees}");
        }
    }
}

#[test]
fn at_rest_when_the_fixes_stop_the_errors_are_still_what_the_covariance_says() {
    // No fix from 10 s on: position, velocity and tilt are held by nothing but the IMU, and
    // their covariance grows as theirs do; the heading holds the yaw. Five, twenty and thirty
    // seconds on, the mean NEES is in the band, as before the fixes stopped.
    let times = [15.0, 30.0, 40.0];
    for (time, nees) in
        times.iter().zip(mean_nees(Trial { fixes_stop: Some(10.0), ..Trial::at(Flight::still) }, &times))
    {
        assert!(BAND.0 < nees && nees < BAND.1, "at {time} s the mean NEES is {nees}");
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
