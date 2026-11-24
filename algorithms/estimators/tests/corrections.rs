//! Each sensor's correction, from its message to the filter corrected, worked by hand where the
//! states it moves are independent of the rest.
use triq_algorithm_estimators::corrections::{self, SensorNoise};
use triq_algorithm_estimators::filter::Filter;
use triq_algorithm_estimators::model::{Covariance, GYRO_BIAS, State, VELOCITY, YAW};
use triq_message_types::{Gnss, Magnetometer, fixes};
use triq_models::earth::Origin;

fn noise() -> SensorNoise {
    SensorNoise {
        gnss_position: 0.5,
        gnss_velocity: [0.1, 0.2, 0.4],
        barometer: 10.0,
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
        corrections::heading(&mut filter, &field_facing(0.05), 0.0, &noise).unwrap();
        let gain = yaw / (yaw + variance);
        let (state, covariance) = (filter.state(), filter.covariance());
        assert!((state[YAW] - 0.05 * gain).abs() < 1e-9, "{magnetometer}: {}", state[YAW]);
        assert!((covariance[(YAW, YAW)] / (yaw * variance / (yaw + variance)) - 1.0).abs() < 1e-6, "{covariance}");
        assert_eq!(state[GYRO_BIAS + 2], 0.0);
    }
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
fn a_fix_taken_for_the_truth_has_its_own_variances_and_what_the_attitude_makes_of_turning_it() {
    // Facing north, unsure of the yaw by 0.01 rad², a fix of 5 m/s north is taken for where it is
    // and how it moves. The body's velocity is the fix's turned into its axes: 5 m/s forward. Its
    // variance is the fix's, and what the yaw's error makes of turning it: a yaw off by ε puts
    // −5·ε m/s along the body's right, so the right velocity's variance is 0.2² + 25·0.01. What
    // the velocity held of how it goes with the yaw is let go.
    let mut filter = facing_north(0.01);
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
    assert_eq!(covariance[(VELOCITY + 1, YAW)], 0.0);
    assert!((covariance[(0, 0)] - 0.25).abs() < 1e-12, "{covariance}");
}
