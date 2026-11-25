//! What each sensor should read for a state: against the geometry it comes from, and each
//! Jacobian against finite differences.
use nalgebra::{SMatrix, SVector, Vector3};
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use triq_algorithm_estimators::measurements::{self, PressureAnchor};
use triq_algorithm_estimators::model::{BAROMETER_ERROR, POSITION, RECEIVER_ERROR, STATES, State, rotation};
use triq_models::earth::{self, Origin, Place};

fn state(position: [f64; 3], velocity: [f64; 3], angles: [f64; 3]) -> State {
    State::from_iterator(position.into_iter().chain(velocity).chain(angles).chain([0.01, -0.02, 0.03]).chain([0.0; 2]))
}

/// SplitMix64, spread over a range.
struct Uniform(u64);

impl Uniform {
    fn next(&mut self, low: f64, high: f64) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        low + (high - low) * (z >> 11) as f64 / (1u64 << 53) as f64
    }

    fn three(&mut self, low: f64, high: f64) -> [f64; 3] {
        [self.next(low, high), self.next(low, high), self.next(low, high)]
    }

    fn angles(&mut self) -> [f64; 3] {
        [self.next(-3.1, 3.1), self.next(-1.2, 1.2), self.next(-3.1, 3.1)]
    }

    fn state(&mut self) -> State {
        state(self.three(-100.0, 100.0), self.three(-10.0, 10.0), self.angles())
    }
}

fn numerical<const M: usize>(at: State, function: impl Fn(State) -> SVector<f64, M>) -> SMatrix<f64, M, STATES> {
    let step = 1e-6;
    SMatrix::from_fn(|row, column| {
        let mut ahead = at;
        let mut behind = at;
        ahead[column] += step;
        behind[column] -= step;
        (function(ahead)[row] - function(behind)[row]) / (2.0 * step)
    })
}

/// An angle a whole number of turns away, from -π to π.
fn wrapped(angle: f64) -> f64 {
    (angle + PI).rem_euclid(TAU) - PI
}

/// The earth's field at the default origin in the middle of 2027, north, east and down in tesla:
/// about 21 µT level and 49 µT down, dipping 66°.
fn earths_field() -> Vector3<f64> {
    let field = earth::magnetic_field(Place::from(Origin::default()), 2027.5).unwrap();
    Vector3::new(field.x, field.y, field.z)
}

#[test]
fn a_fix_reads_the_position_and_the_velocity_turned_into_the_world() {
    // Facing east and flying forward at 2 m/s with 0.5 m/s down: east at 2, and down at 0.5.
    let x = state([10.0, -20.0, -5.0], [2.0, 0.0, 0.5], [0.0, 0.0, FRAC_PI_2]);
    let expected = measurements::gnss(&x).reading;
    let truth = SVector::<f64, 5>::new(10.0, -20.0, 0.0, 2.0, 0.5);
    assert!((expected - truth).amax() < 1e-15, "{expected}");
}

#[test]
fn the_gnss_jacobian_is_the_derivative_of_what_a_fix_reads() {
    let mut random = Uniform(1);
    for _ in 0..500 {
        let x = random.state();
        let analytic = measurements::gnss(&x).jacobian;
        let numeric = numerical(x, |x| measurements::gnss(&x).reading);
        assert!((analytic - numeric).amax() < 1e-6, "at {x}:\n{analytic}\n{numeric}");
    }
}

/// The default origin's height above the sea, in metres.
const ORIGIN: f64 = 1387.0;

#[test]
fn the_barometer_reads_the_calibrated_pressure_where_it_was_calibrated_and_the_standard_airs_curve_from_there() {
    // Calibrated at 85 000 Pa 2 m below an origin 1387 m above the sea, where the standard air's
    // pressure is P₀: at the height h it expects 85 000·P(h)/P₀, the standard air's curve scaled
    // to what it read, so that weather that scales the air's pressure at every height alike is
    // read right. 300 m up, the slope where it was calibrated is 4.5 m from the curve.
    let anchor = PressureAnchor { pressure: 85_000.0, down: 2.0, slope: -10.0, time: 0.0, variance: 0.01 };
    let at = |down: f64| {
        measurements::pressure(&state([0.0, 0.0, down], [0.0; 3], [0.0; 3]), &anchor, ORIGIN).unwrap().reading[0]
    };
    let standard = |height: f64| earth::air(height).unwrap().pressure;
    assert_eq!(at(2.0), 85_000.0);
    for down in [-298.0, -98.0, -8.0, 12.0, 302.0] {
        let expected = 85_000.0 * standard(ORIGIN - down) / standard(ORIGIN - 2.0);
        assert!((at(down) - expected).abs() < 1e-8, "{down} m: {} against {expected}", at(down));
    }
    let slope = 85_000.0 / standard(ORIGIN - 2.0) * earth::air(ORIGIN - 2.0).unwrap().pressure_slope;
    let line = 85_000.0 + slope * 300.0;
    let off = (line - at(-298.0)) / slope;
    assert!((off.abs() - 4.5).abs() < 0.1, "{off} m");
}

#[test]
fn the_barometers_account_of_down_is_off_by_where_it_was_anchored_and_the_walk_of_its_bias_since() {
    // Anchored at 2 s with a variance of 0.01 m², where the slope is −10 Pa/m: a bias that walks
    // at 2 Pa/√s moves the account by 0.2 m/√s, 0.04 m² a second, so 0.01 + 0.04·5 m² at 7 s.
    let anchor = PressureAnchor { pressure: 85_000.0, down: 2.0, slope: -10.0, time: 2.0, variance: 0.01 };
    assert!((anchor.down_variance(2.0, 7.0) - 0.21).abs() < 1e-15);
    assert_eq!(anchor.down_variance(0.0, 7.0), 0.01);
}

#[test]
fn the_pressure_jacobian_is_the_derivative_of_what_the_barometer_reads() {
    let anchor = PressureAnchor { pressure: 85_000.0, down: -3.0, slope: -10.4, time: 0.0, variance: 0.01 };
    let mut random = Uniform(2);
    for _ in 0..100 {
        let x = random.state();
        let analytic = measurements::pressure(&x, &anchor, ORIGIN).unwrap().jacobian;
        let numeric = numerical(x, |x| measurements::pressure(&x, &anchor, ORIGIN).unwrap().reading);
        // A difference of two pressures near 85 000 Pa, a few 1e-11 Pa apart in their last digit,
        // over 2e-6 m: good to 1e-5 Pa/m.
        assert!((analytic - numeric).amax() < 1e-4, "at {x}:\n{analytic}\n{numeric}");
    }
}

#[test]
fn the_compass_gives_the_yaw_at_any_tilt_from_the_field_turned_into_the_body() {
    // The body reads the earth's field along its own axes, Rᵀ·m. Levelled with the right roll
    // and pitch, and less the declination, its heading is the body's yaw, however it is tilted.
    let field = earths_field();
    let declination = field.y.atan2(field.x);
    let mut random = Uniform(3);
    for _ in 0..500 {
        let [roll, pitch, yaw] = random.angles();
        let body = rotation(&Vector3::new(roll, pitch, yaw)).transpose() * field;
        let heading = measurements::compass(&body, roll, pitch, declination).unwrap();
        assert!(wrapped(heading - yaw).abs() < 1e-12, "{heading} for a yaw of {yaw}");
    }
}

#[test]
fn level_and_facing_east_the_compass_reads_east() {
    // No declination: the field is north and down. Facing east, the body's right points south,
    // so the field is along its left and down.
    let body = Vector3::new(0.0, -2e-5, 4e-5);
    assert!((measurements::compass(&body, 0.0, 0.0, 0.0).unwrap() - FRAC_PI_2).abs() < 1e-15);
}

#[test]
fn the_heading_jacobian_is_the_derivative_of_yaw_less_the_compass_in_the_state() {
    // The magnetometer is put in as the yaw it gives with the state's own roll and pitch. What
    // the filter corrects is that yaw less the state's: in the state, the derivative of
    // yaw − compass(field, roll, pitch).
    let field = earths_field();
    let declination = field.y.atan2(field.x);
    let mut random = Uniform(4);
    for _ in 0..500 {
        let x = random.state();
        // A reading of a body turned a little from the state, so that the two disagree.
        let truth = Vector3::from(random.three(-0.2, 0.2)) + x.fixed_rows::<3>(6);
        let body = rotation(&truth).transpose() * field;
        let analytic = measurements::heading(&x, &body, &body, declination).unwrap().jacobian;
        let numeric = numerical(x, |x| {
            let heading = measurements::compass(&body, x[6], x[7], declination).unwrap();
            SVector::<f64, 1>::new(wrapped(x[8] - heading))
        });
        assert!((analytic - numeric).amax() < 1e-6, "at {x}:\n{analytic}\n{numeric}");
    }
}

#[test]
fn the_headings_slopes_are_at_the_field_the_filter_expects_and_its_value_at_the_field_read() {
    // A field read with noise gives the heading it gives; but its slopes in the tilt and in the
    // field are worked out at the field the filter expects, so that they do not move with the
    // reading's noise: a gain that moved with it would push the state by its mean, every reading.
    let field = earths_field();
    let declination = field.y.atan2(field.x);
    let mut random = Uniform(6);
    for _ in 0..200 {
        let x = random.state();
        let expected = rotation(&x.fixed_rows::<3>(6).into_owned()).transpose() * field;
        let read = expected + Vector3::from(random.three(-1e-6, 1e-6));
        let heading = measurements::heading(&x, &read, &expected, declination).unwrap();
        let exactly = measurements::heading(&x, &expected, &expected, declination).unwrap();
        assert_eq!((heading.jacobian, heading.field_sensitivity), (exactly.jacobian, exactly.field_sensitivity));
        let compass = measurements::compass(&read, x[6], x[7], declination).unwrap();
        assert_eq!(heading.heading, compass);
    }
}

#[test]
fn the_headings_sensitivity_to_the_field_is_one_over_the_level_field_at_any_tilt() {
    // A small error in the body's field moves the heading by the error across the levelled field
    // over its length: the heading changes fastest along that direction, at 1/H rad per tesla,
    // with H the level part of the field. It is the same tilted as level, since levelling is a
    // turn and turns keep lengths: here H is the earth's own level field, about 21 µT.
    let field = earths_field();
    let level = field.x.hypot(field.y);
    let declination = field.y.atan2(field.x);
    let mut random = Uniform(5);
    for _ in 0..200 {
        let angles = Vector3::from(random.angles());
        let body = rotation(&angles).transpose() * field;
        let x = state([0.0; 3], [0.0; 3], angles.into());
        let sensitivity = measurements::heading(&x, &body, &body, declination).unwrap().field_sensitivity;
        assert!((sensitivity * level - 1.0).abs() < 1e-9, "{sensitivity} against {}", 1.0 / level);
        let step = 1e-12;
        let slope = Vector3::from_fn(|axis, _| {
            let mut ahead = body;
            let mut behind = body;
            ahead[axis] += step;
            behind[axis] -= step;
            let heading = |field| measurements::compass(&field, angles.x, angles.y, declination).unwrap();
            wrapped(heading(ahead) - heading(behind)) / (2.0 * step)
        });
        assert!((slope.norm() * level - 1.0).abs() < 1e-5, "{} against {}", slope.norm(), 1.0 / level);
    }
}

#[test]
fn a_field_with_nothing_level_gives_no_heading() {
    let level = state([0.0; 3], [0.0; 3], [0.0; 3]);
    let down = Vector3::new(0.0, 0.0, 5e-5);
    assert!(measurements::heading(&level, &down, &down, 0.0).is_err());
    assert!(measurements::heading(&level, &Vector3::zeros(), &Vector3::zeros(), 0.0).is_err());
    assert!(measurements::compass(&Vector3::new(0.0, 0.0, 5e-5), 0.0, 0.0, 0.0).is_err());
    // Pitched up 90° less a hair, a field along the body's front is all but straight down.
    let field = rotation(&Vector3::new(0.0, FRAC_PI_2 - 1e-9, 0.0)).transpose() * Vector3::new(0.0, 0.0, 5e-5);
    assert!(measurements::compass(&field, 0.0, FRAC_PI_2 - 1e-9, 0.0).is_err());
}

#[test]
fn with_its_error_a_state_the_barometer_reads_the_pressure_at_its_own_account_of_down() {
    // The barometer's account of down is the state's down and the barometer's error: 5 m down
    // with an account 1.5 m further down, it expects what the plain barometer expects 6.5 m down,
    // whatever the receiver's error is. A metre of the error changes it as a metre of down does.
    let anchor = PressureAnchor { pressure: 85_000.0, down: 2.0, slope: -10.0, time: 0.0, variance: 0.01 };
    let mut with_error = state([0.0, 0.0, 5.0], [0.0; 3], [0.0; 3]);
    (with_error[BAROMETER_ERROR], with_error[RECEIVER_ERROR]) = (1.5, -7.0);
    let plain = measurements::pressure(&state([0.0, 0.0, 6.5], [0.0; 3], [0.0; 3]), &anchor, ORIGIN).unwrap();
    let expected = measurements::pressure_with_error(&with_error, &anchor, ORIGIN).unwrap();
    assert_eq!(expected.reading, plain.reading);
    let mut random = Uniform(5);
    for _ in 0..100 {
        let mut x = random.state();
        (x[BAROMETER_ERROR], x[RECEIVER_ERROR]) = (random.next(-30.0, 30.0), random.next(-30.0, 30.0));
        let analytic = measurements::pressure_with_error(&x, &anchor, ORIGIN).unwrap().jacobian;
        let numeric = numerical(x, |x| measurements::pressure_with_error(&x, &anchor, ORIGIN).unwrap().reading);
        // As good as the plain barometer's finite differences are: to 1e-4 Pa/m.
        assert!((analytic - numeric).amax() < 1e-4, "{analytic} against {numeric}");
        assert_eq!(analytic[(0, BAROMETER_ERROR)], analytic[(0, POSITION + 2)]);
        assert!(analytic[(0, BAROMETER_ERROR)] > 10.0 && analytic[(0, RECEIVER_ERROR)] == 0.0, "{analytic}");
    }
}

#[test]
fn the_receivers_altitude_reads_down_and_the_receivers_own_error() {
    // As a down from the origin: 5 m down with a receiver that reads 2 m high, it reads 3 m, and
    // changes with each of the two alike and with nothing else, the barometer's error least of all.
    let mut x = state([1.0, 2.0, 5.0], [0.3, 0.2, 0.1], [0.1, 0.2, 0.3]);
    (x[BAROMETER_ERROR], x[RECEIVER_ERROR]) = (9.0, -2.0);
    let expected = measurements::altitude(&x);
    assert_eq!(expected.reading[0], 3.0);
    let mut jacobian = SMatrix::<f64, 1, STATES>::zeros();
    (jacobian[(0, POSITION + 2)], jacobian[(0, RECEIVER_ERROR)]) = (1.0, 1.0);
    assert_eq!(expected.jacobian, jacobian);
}
