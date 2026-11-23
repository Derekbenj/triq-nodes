//! What the estimator says at rest and in flight: a bias and wrong starts put right, its errors
//! against what its covariance says they are, and how sure it is at two rates.
use crate::source::{Flight, Noise, Run, Sensors, Truth, attitude};
use glam::{DQuat, DVec3};
use std::f64::consts::{PI, TAU};
use triq_algorithm_estimators::RoscopterSettings;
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

#[test]
fn a_gyroscope_bias_that_comes_after_it_starts_is_found() {
    // 2 s in, a second after it has found itself, the gyroscope's bias steps to half the bias's
    // starting deviation about each axis. Twenty seconds on, it has found it to within 2%.
    let bias = DVec3::new(0.005, -0.005, 0.01);
    let mut run =
        Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), 400);
    run.fly(2.0);
    run.sensors.gyroscope_bias = bias;
    let flown = run.fly(20.0);
    let found = DVec3::from_array(flown.last().unwrap().1.unwrap().status.gyro_bias);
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
    let started = run.fly(1.0);
    let first = started.last().unwrap().1.unwrap();
    let yaw = |estimate: &triq_algorithm_estimators::Estimate| {
        let (yaw, _, _) = DQuat::from_array(estimate.motion.attitude).to_euler(glam::EulerRot::ZYX);
        yaw
    };
    assert!((wrapped(yaw(&first) - 3.0) - 1.0).abs() < 1e-9, "{}", yaw(&first));
    run.sensors.field = field;
    let flown = run.fly(1.0);
    for (_, estimate) in &flown {
        assert!(wrapped(yaw(&estimate.unwrap()) - 3.0).abs() <= 1.0 + 1e-9);
    }
    let last = flown.last().unwrap().1.unwrap();
    assert!(wrapped(yaw(&last) - 3.0).abs() < 0.01, "{}", yaw(&last));
}

#[test]
fn a_heading_correction_that_goes_part_of_the_way_goes_the_short_way() {
    // The same start, 1 rad east of the truth across ±π, with a magnetometer trusted to 0.5 rad,
    // so that the first correction moves the yaw P/(P + R) = 1/1.25 = 0.8 of the way. The short way
    // that is 0.8 rad back, to 0.2 rad from the truth. The long way, 0.8 of 2π − 1 = 5.28 rad
    // forward, would put it 1.06 rad from the truth, further than it started.
    let settings = RoscopterSettings { heading_noise: 0.5, ..RoscopterSettings::default() };
    let mut run = Run::new(
        settings,
        Sensors::exact(Origin::default()),
        Flight::still(Truth::still(DVec3::ZERO, attitude(0.0, 0.0, 3.0))),
        400,
    );
    let field = run.sensors.field;
    run.sensors.field = DQuat::from_rotation_z(-1.0) * field;
    run.fly(1.0);
    run.sensors.field = field;
    let yaw = |estimate: &triq_algorithm_estimators::Estimate| {
        let (yaw, _, _) = DQuat::from_array(estimate.motion.attitude).to_euler(glam::EulerRot::ZYX);
        wrapped(yaw - 3.0)
    };
    let flown = run.fly(2.0);
    for (_, estimate) in &flown {
        assert!(yaw(&estimate.unwrap()).abs() <= 1.0 + 1e-9, "{}", yaw(&estimate.unwrap()));
    }
    assert!(yaw(&flown.last().unwrap().1.unwrap()).abs() < 0.02, "{}", yaw(&flown.last().unwrap().1.unwrap()));
}

#[test]
fn a_wrong_starting_position_is_put_right_when_its_starting_deviation_allows_it() {
    // A receiver that settles as the estimator starts: its fixes put the body 20 m east until
    // 1 s, and then where it is. Told that its starting north and east may be 30 m out, the
    // estimator takes the right fixes when they come, and is within 5 cm of the truth a second on.
    let mut settings = RoscopterSettings::default();
    settings.starting_deviation[0] = 30.0;
    settings.starting_deviation[1] = 30.0;
    let mut run = Run::new(settings, Sensors::exact(Origin::default()), Flight::still(standing()), 400);
    run.sensors.gnss_offset = DVec3::new(0.0, 20.0, 0.0);
    let started = run.fly(1.0);
    let first = started.last().unwrap().1.unwrap();
    assert!((first.motion.position[1] - 22.0).abs() < 1e-9, "{:?}", first.motion.position);
    run.sensors.gnss_offset = DVec3::ZERO;
    let flown = run.fly(1.0);
    let (truth, last) = flown.last().unwrap();
    let error = DVec3::from_array(last.unwrap().motion.position) - truth.position;
    assert!(error.length() < 0.05, "{error}");
    assert_eq!(last.unwrap().status.rejected_gnss, 0);
}

#[test]
fn in_flight_with_exact_readings_the_estimate_follows_the_truth_in_the_worlds_axes() {
    // What is left is the error of the filter's Euler steps over turns that change, which the
    // corrections hold to millimetres and milliradians. The velocity it sends is along the
    // world's axes, and its attitude a quaternion of the body's: either sent along the body's, or
    // the wrong way round, would be off by metres a second and tenths of a radian.
    let mut run = Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), flight(standing()), 400);
    for (truth, estimate) in run.fly(30.0).iter().filter_map(|(truth, estimate)| estimate.map(|e| (truth, e))) {
        let motion = estimate.motion;
        assert!((DVec3::from_array(motion.position) - truth.position).length() < 0.02, "{motion:?}\n{truth:?}");
        assert!((DVec3::from_array(motion.velocity) - truth.velocity).length() < 0.02, "{motion:?}\n{truth:?}");
        assert!(DQuat::from_array(motion.attitude).angle_between(truth.attitude) < 0.005, "{motion:?}\n{truth:?}");
        // The rates are the gyroscope's, which reads exactly, less the bias the filter has found.
        let bias = DVec3::from_array(estimate.status.gyro_bias);
        assert!((DVec3::from_array(motion.rates) - (truth.rates - bias)).length() < 1e-15, "{motion:?}\n{truth:?}");
    }
}

/// The settings for a still start, read at 400 Hz for its first second, with sensors as noisy as
/// the settings say, a fix's altitude exact, and nothing moving the truth that its readings do
/// not say. Each deviation is what that start finds:
///
/// - north and east, the newest fix's: 0.01 m;
/// - down, from exact altitudes, and the velocity, still: nothing, held to 1 mm and 1 mm/s;
/// - roll and pitch, from the mean of about 400 accelerometer readings of 0.0123 m/s² per √Hz,
///   each 0.245 m/s² at 400 Hz: 0.0123 m/s², or 1.25e-3 rad of g;
/// - yaw, from the mean of 50 fields of 4e-7 T on each axis, across the level 21 µT of the
///   field: 4e-7/(21e-6·√50) = 2.7e-3 rad; and from the tilt, 1.25e-3 rad times tan 66° of the
///   field's dip: 2.8e-3. About 4e-3 rad in all;
/// - the gyroscope's bias, the mean of about 400 readings of 1.13e-4 rad/s per √Hz: 1.13e-4.
///
/// The process noise is none, since the truth has none.
fn as_its_start_finds() -> RoscopterSettings {
    RoscopterSettings {
        starting_deviation: [0.01, 0.01, 0.001, 0.001, 0.001, 0.001, 1.25e-3, 1.25e-3, 4e-3, 1.13e-4, 1.13e-4, 1.13e-4],
        process_noise: [0.0; 12],
        ..RoscopterSettings::default()
    }
}

/// The mean of the normalised estimation error squared over sixteen runs with different noise,
/// at each of `times`, for the estimator flying `flight` at 400 Hz.
///
/// The barometer reads exactly while the estimator starts, so that its calibration is exact.
/// What it is off by otherwise, the mean of its noise, stays in down for good, and the filter
/// does not carry it: the README says so, and it is not what is tested here.
fn mean_nees(flight: fn(Truth) -> Flight, times: &[f64]) -> Vec<f64> {
    let runs = 16;
    let each: Vec<Vec<f64>> = std::thread::scope(|scope| {
        let threads: Vec<_> = (0..runs)
            .map(|seed| {
                scope.spawn(move || {
                    let settings = as_its_start_finds();
                    let mut noise = Noise::as_settings_say(&settings, 400.0, 0.0, seed + 1);
                    let barometer = noise.barometer;
                    noise.barometer = 0.0;
                    let mut run = Run::new(settings, Sensors::noisy(Origin::default(), noise), flight(standing()), 400);
                    run.fly(1.0);
                    run.sensors.noise.as_mut().unwrap().barometer = barometer;
                    let mut now = 1.0;
                    times
                        .iter()
                        .map(|time| {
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
    for (time, nees) in times.iter().zip(mean_nees(Flight::still, &times)) {
        assert!(BAND.0 < nees && nees < BAND.1, "at {time} s the mean NEES is {nees}");
    }
}

#[test]
fn in_flight_with_noise_the_errors_are_what_the_covariance_says() {
    let times = [5.0, 10.0, 20.0, 30.0];
    for (time, nees) in times.iter().zip(mean_nees(flight, &times)) {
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
        run.fly(30.0).last().unwrap().1.unwrap().status.variance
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
