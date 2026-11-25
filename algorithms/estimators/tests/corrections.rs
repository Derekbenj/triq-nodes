//! Each sensor's correction, from its message to the filter corrected, worked by hand where the
//! states it moves are independent of the rest.
use nalgebra::Vector3;
use triq_algorithm_estimators::corrections::{self, SensorNoise};
use triq_algorithm_estimators::filter::Filter;
use triq_algorithm_estimators::measurements::PressureAnchor;
use triq_algorithm_estimators::model::{Covariance, GYRO_BIAS, PITCH, ROLL, State, VELOCITY, YAW, rotation};
use triq_message_types::{Gnss, Magnetometer, fixes};
use triq_models::earth::{self, Origin};

fn noise() -> SensorNoise {
    SensorNoise {
        gnss_position: 0.5,
        gnss_velocity: [0.1, 0.2, 0.4],
        barometer: 10.0,
        barometer_walk: 1.0,
        magnetometer: 0.0,
        heading: 0.0035,
        gate: 10.0,
    }
}

/// A filter level, still and facing north, unsure of the yaw by `yaw` rad² and of the rest by
/// next to nothing.
fn facing_north(yaw: f64) -> Filter {
    let mut covariance = Covariance::identity() * 1e-12;
    covariance[(YAW, YAW)] = yaw;
    Filter::new(State::zeros(), covariance).unwrap()
}

/// The field a level body facing `heading` reads, with a level part of 20 µT and 45 µT down.
fn field_facing(heading: f64) -> Magnetometer {
    Magnetometer { time: 0.0, field: [20e-6 * heading.cos(), -20e-6 * heading.sin(), 45e-6] }
}

/// The earth's field those are of, north, east and down: 20 µT north and 45 µT down.
fn earths() -> Vector3<f64> {
    Vector3::new(20e-6, 0.0, 45e-6)
}

#[test]
fn a_heading_corrects_the_yaw_by_its_own_noise_and_the_fields() {
    // Facing 0.05 rad east of where the filter has it, unsure of its yaw by P = 0.01 rad². The
    // heading's variance R is the field's across its level part, (σ_b / 20 µT)², and the
    // heading's own, σ_h², besides. The yaw moves P / (P + R) of the way, and its variance is
    // P·R / (P + R): with the field exact, R is σ_h² alone; with 0.2 µT of noise in it, 1e-4 more.
    let (yaw, heading) = (0.01, 0.0035f64);
    for (magnetometer, variance) in [(0.0, heading * heading), (0.2e-6, 1e-4 + heading * heading)] {
        let mut filter = facing_north(yaw);
        let noise = SensorNoise { magnetometer, ..noise() };
        corrections::heading(&mut filter, &field_facing(0.05), &earths(), 0.0, &noise).unwrap();
        let gain = yaw / (yaw + variance);
        let (state, covariance) = (filter.state(), filter.covariance());
        assert!((state[YAW] - 0.05 * gain).abs() < 1e-9, "{magnetometer}: {}", state[YAW]);
        assert!((covariance[(YAW, YAW)] / (yaw * variance / (yaw + variance)) - 1.0).abs() < 1e-6, "{covariance}");
        assert_eq!(state[GYRO_BIAS + 2], 0.0);
    }
}

#[test]
fn a_headings_correction_leaves_the_same_covariance_whatever_its_noise() {
    // Rolled 0.2 rad and unsure of its roll and pitch by 0.01 rad² each, as a filter that counts
    // the accelerometer's bias may be, a heading's covariance after is the same for the field read
    // exactly and for one 1 µT off on each axis: how sure a reading makes the filter depends on
    // the filter and on the reading's noise, not on what this one read. Its slope in the tilt
    // taken where a noisy reading puts the field would move the gain with the noise, and push the
    // yaw and the bias about down by the gain's change times the noise, a little every reading.
    let mut covariance = Covariance::identity() * 1e-12;
    (covariance[(ROLL, ROLL)], covariance[(PITCH, PITCH)], covariance[(YAW, YAW)]) = (0.01, 0.01, 0.01);
    let mut state = State::zeros();
    state[ROLL] = 0.2;
    let tilted = Filter::new(state, covariance).unwrap();
    let body = rotation(&Vector3::new(0.2, 0.0, 0.0)).transpose() * earths();
    let noise = SensorNoise { magnetometer: 1e-6, ..noise() };
    let after = |field: Vector3<f64>| {
        let mut filter = tilted.clone();
        let reading = Magnetometer { time: 0.0, field: field.into() };
        corrections::heading(&mut filter, &reading, &earths(), 0.0, &noise).unwrap();
        *filter.covariance()
    };
    let (exact, noisy) = (after(body), after(body + Vector3::new(1e-6, 1e-6, 1e-6)));
    assert!((exact - noisy).amax() < 1e-15, "{}", (exact - noisy).amax());
}

#[test]
fn a_fix_corrects_each_velocity_by_its_own_noise() {
    // Level, still and facing north, so the body's axes are north, east and down, and every
    // state unsure by 1. A fix at the origin moving (0.3, −0.2, 0.1) m/s, with deviations of 0.1,
    // 0.2 and 0.4 m/s: each velocity moves 1 / (1 + σ²) of the way to the fix's, and its variance
    // is σ² / (1 + σ²). North and east of where it is have the fix's 0.5 m.
    let mut filter = Filter::new(State::zeros(), Covariance::identity()).unwrap();
    let origin = Origin::default();
    let fix = Gnss {
        time: 0.0,
        latitude: origin.latitude,
        longitude: origin.longitude,
        altitude: origin.altitude,
        velocity: [0.3, -0.2, 0.1],
        fix: fixes::FULL,
    };
    corrections::gnss(&mut filter, &fix, &origin, &noise()).unwrap();
    let (state, covariance) = (filter.state(), filter.covariance());
    for (axis, (velocity, deviation)) in fix.velocity.into_iter().zip(noise().gnss_velocity).enumerate() {
        let variance = deviation * deviation;
        assert!((state[VELOCITY + axis] - velocity / (1.0 + variance)).abs() < 1e-12, "{axis}: {state}");
        let after = covariance[(VELOCITY + axis, VELOCITY + axis)];
        assert!((after - variance / (1.0 + variance)).abs() < 1e-12, "{axis}: {covariance}");
    }
    for axis in [0, 1] {
        assert!((covariance[(axis, axis)] - 0.25 / 1.25).abs() < 1e-12, "{covariance}");
    }
}

#[test]
fn a_fix_taken_for_the_truth_has_its_noise_and_goes_with_the_attitude_as_turning_it_says() {
    // Facing north, unsure of the yaw by 0.01 rad², and of the yaw and the bias about down
    // together by 0.001, a fix of 5 m/s north is taken for where it is and how it moves. The
    // body's velocity is the fix's turned into its axes: 5 m/s forward. A yaw off by ε puts
    // −5·ε m/s along the body's right, so the right velocity's variance is the fix's 0.2² and
    // 25·0.01; its covariance with the yaw is −5·0.01, and with the bias about down −5·0.001.
    // North is the fix's, unsure by its 0.5 m alone.
    let mut filter = facing_north(0.01);
    let mut covariance = *filter.covariance();
    (covariance[(YAW, GYRO_BIAS + 2)], covariance[(GYRO_BIAS + 2, YAW)]) = (0.001, 0.001);
    covariance[(GYRO_BIAS + 2, GYRO_BIAS + 2)] = 0.001;
    filter = Filter::new(*filter.state(), covariance).unwrap();
    let origin = Origin::default();
    let fix = Gnss {
        time: 0.0,
        latitude: origin.latitude,
        longitude: origin.longitude,
        altitude: origin.altitude,
        velocity: [5.0, 0.0, 0.0],
        fix: fixes::FULL,
    };
    corrections::take_fix(&mut filter, &fix, &origin, &noise()).unwrap();
    let (state, covariance) = (filter.state(), filter.covariance());
    assert!((state[VELOCITY] - 5.0).abs() < 1e-12 && state[VELOCITY + 1].abs() < 1e-12, "{state}");
    let expected = [0.1f64 * 0.1, 0.2 * 0.2 + 25.0 * 0.01, 0.4 * 0.4];
    for (axis, variance) in expected.into_iter().enumerate() {
        let got = covariance[(VELOCITY + axis, VELOCITY + axis)];
        assert!((got - variance).abs() < 1e-9, "{axis}: {got} against {variance}");
    }
    assert!((covariance[(VELOCITY + 1, YAW)] + 5.0 * 0.01).abs() < 1e-12, "{covariance}");
    assert!((covariance[(VELOCITY + 1, GYRO_BIAS + 2)] + 5.0 * 0.001).abs() < 1e-12, "{covariance}");
    assert!((covariance[(0, 0)] - 0.25).abs() < 1e-12 && covariance[(0, YAW)] == 0.0, "{covariance}");
}

#[test]
fn a_heading_taken_for_the_truth_has_one_headings_noise_and_goes_with_the_tilt_as_the_compass_does() {
    // Level and facing north, unsure of the roll and the pitch by 0.01 rad² each and of the yaw
    // by 0.5, it takes the heading of a field of 20 µT level and 45 µT down, read to 0.2 µT on each
    // axis, for its yaw. Levelled with a roll off by φ, that field leans 45·φ µT across, and the
    // heading turns by 45/20 = 2.25 times φ; a pitch moves only its level part along. So the
    // yaw's variance is one heading's, (0.2/20)² + 0.0035², and 2.25²·0.01; its covariance with
    // the roll is 2.25·0.01, and with the pitch nothing.
    let mut covariance = Covariance::identity() * 1e-12;
    (covariance[(ROLL, ROLL)], covariance[(PITCH, PITCH)], covariance[(YAW, YAW)]) = (0.01, 0.01, 0.5);
    let mut filter = Filter::new(State::zeros(), covariance).unwrap();
    let noise = SensorNoise { magnetometer: 0.2e-6, ..noise() };
    corrections::take_heading(&mut filter, &field_facing(0.0), &earths(), 0.0, &noise).unwrap();
    let covariance = filter.covariance();
    let own = 0.01f64.powi(2) + 0.0035f64.powi(2);
    let yaw = covariance[(YAW, YAW)];
    assert!((yaw - (own + 2.25f64.powi(2) * 0.01)).abs() < 1e-12, "{yaw}");
    assert!((covariance[(YAW, ROLL)] - 2.25 * 0.01).abs() < 1e-12, "{covariance}");
    assert!(covariance[(YAW, PITCH)].abs() < 1e-12, "{covariance}");
}

#[test]
fn the_barometer_anchored_again_is_off_by_what_down_was_and_the_new_mean_pressures_noise() {
    // The filter has down at 3 m, sinking at 0.5 m/s, unsure of down by 0.02 m², under an anchor
    // whose account of down was off by 8.8 m² at 1 s, and whose bias walks at 1 Pa/√s over a slope
    // of −10 Pa/m. At 6 s it is anchored again at the mean of a hundred pressures from 5 s to
    // 5.99 s: at the down it had at their mean time, 5.495 s, 3 − 0.5·0.505 m, with the standard
    // air's slope there, s. The new account is off by what down was then, 0.02 + 8.8 + 0.01·5,
    // and by the mean pressure's noise, (10/(10·s))²; the filter's down is off from it by that
    // noise and the walk since 5.99 − 0.99/3 s, and by nothing it held before.
    let mut covariance = Covariance::identity() * 1e-6;
    (covariance[(2, 2)], covariance[(2, 5)], covariance[(5, 2)]) = (0.02, 1e-4, 1e-4);
    let mut state = State::zeros();
    (state[2], state[5]) = (3.0, 0.5);
    let mut filter = Filter::new(state, covariance).unwrap();
    let anchor = PressureAnchor { pressure: 85_000.0, down: 0.0, slope: -10.0, time: 1.0, variance: 8.8 };
    let pressures: Vec<(f64, f64)> =
        (0..100).map(|tick| (5.0 + f64::from(tick) / 100.0, 85_330.0 + f64::from(tick % 3) - 1.0)).collect();
    let origin = Origin::default();
    let anchored = corrections::anchor_again(&mut filter, &anchor, &pressures, 6.0, origin.altitude, &noise()).unwrap();
    let down = 3.0 - 0.5 * (6.0 - 5.495);
    let slope = earth::air(origin.altitude - down).unwrap().pressure_slope;
    let mean = pressures.iter().map(|(_, pressure)| pressure).sum::<f64>() / 100.0;
    assert!((anchored.pressure - mean).abs() < 1e-9 && (anchored.down - down).abs() < 1e-12, "{anchored:?}");
    assert!((anchored.slope - slope).abs() < 1e-12, "{anchored:?}");
    assert!((anchored.time - (5.99 - 0.99 / 3.0)).abs() < 1e-12, "{}", anchored.time);
    let noisy = (10.0 / (10.0 * slope)).powi(2);
    assert!((anchored.variance - (0.02 + 8.8 + 0.01 * 5.0 + noisy)).abs() < 1e-12, "{}", anchored.variance);
    let own = noisy + (1.0 / slope).powi(2) * (6.0 - anchored.time);
    let covariance = filter.covariance();
    assert!((covariance[(2, 2)] - own).abs() < 1e-12 && covariance[(2, 5)] == 0.0, "{covariance}");
    assert_eq!(filter.state()[2], 3.0);
}
