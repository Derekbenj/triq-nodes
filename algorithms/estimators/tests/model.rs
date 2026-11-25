//! The state the filter keeps and how it moves with an IMU reading: against rigid-body kinematics,
//! and its Jacobians against finite differences.
use nalgebra::{SMatrix, SVector, Vector3};
use std::f64::consts::FRAC_PI_2;
use triq_algorithm_estimators::model::{
    self, ANGLES, GYRO_BIAS, ImuReading, POSITION, State, VELOCITY, euler_rates, rotation,
};

const G: f64 = 9.81;

fn state(position: [f64; 3], velocity: [f64; 3], angles: [f64; 3], bias: [f64; 3]) -> State {
    State::from_iterator(position.into_iter().chain(velocity).chain(angles).chain(bias).chain([0.0; 2]))
}

fn reading(specific_force: [f64; 3], rates: [f64; 3]) -> ImuReading {
    ImuReading { specific_force: Vector3::from(specific_force), rates: Vector3::from(rates) }
}

fn close(a: &Vector3<f64>, b: &Vector3<f64>, tolerance: f64) -> bool {
    (a - b).amax() < tolerance
}

/// Numbers spread evenly over a range, from a seed: SplitMix64, as Java and many others have it.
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

    /// A state anywhere a flying vehicle is, short of 70° of pitch.
    fn state(&mut self) -> State {
        let angles = [self.next(-3.1, 3.1), self.next(-1.2, 1.2), self.next(-3.1, 3.1)];
        state(self.three(-100.0, 100.0), self.three(-10.0, 10.0), angles, self.three(-0.1, 0.1))
    }

    fn reading(&mut self) -> ImuReading {
        reading(self.three(-20.0, 20.0), self.three(-2.0, 2.0))
    }
}

/// The derivative of `function` at `at` by central differences, one column per number of `at`.
fn numerical<const N: usize, const M: usize>(
    at: SVector<f64, N>,
    function: impl Fn(SVector<f64, N>) -> SVector<f64, M>,
) -> SMatrix<f64, M, N> {
    let step = 1e-6;
    SMatrix::from_fn(|row, column| {
        let mut ahead = at;
        let mut behind = at;
        ahead[column] += step;
        behind[column] -= step;
        (function(ahead)[row] - function(behind)[row]) / (2.0 * step)
    })
}

#[test]
fn yaw_pitch_and_roll_turn_the_body_as_their_names_say() {
    let turned = |roll: f64, pitch: f64, yaw: f64, axis: Vector3<f64>| rotation(&Vector3::new(roll, pitch, yaw)) * axis;
    let (front, right) = (Vector3::x(), Vector3::y());
    let (sin, cos) = 30f64.to_radians().sin_cos();
    // Yawed 90°, its front is east.
    assert!(close(&turned(0.0, 0.0, FRAC_PI_2, front), &Vector3::new(0.0, 1.0, 0.0), 1e-15));
    // Pitched up 30°, its front points up, which is less down.
    assert!(close(&turned(0.0, 30f64.to_radians(), 0.0, front), &Vector3::new(cos, 0.0, -sin), 1e-15));
    // Rolled right 30°, its right side dips down.
    assert!(close(&turned(30f64.to_radians(), 0.0, 0.0, right), &Vector3::new(0.0, cos, sin), 1e-15));
    // Yaw is about the world's down, before the pitch: yawed 90° and pitched up 30°, it faces east
    // with its nose up, and its right points south.
    let (roll, pitch, yaw) = (0.0, 30f64.to_radians(), FRAC_PI_2);
    assert!(close(&turned(roll, pitch, yaw, front), &Vector3::new(0.0, cos, -sin), 1e-15));
    assert!(close(&turned(roll, pitch, yaw, right), &Vector3::new(-1.0, 0.0, 0.0), 1e-15));
}

#[test]
fn the_angles_of_a_turn_are_the_angles_it_was_made_of() {
    let mut random = Uniform(5);
    for _ in 0..500 {
        let made = Vector3::from([random.next(-3.1, 3.1), random.next(-1.5, 1.5), random.next(-3.1, 3.1)]);
        let found = model::angles(&rotation(&made));
        assert!((found - made).amax() < 1e-12, "{found} against {made}");
    }
}

#[test]
fn rates_about_the_body_change_the_angles_so_that_the_body_turns_at_those_rates() {
    // A body turning at ω about its own axes turns as Ṙ = R·[ω]×. Moving the angles at S(Θ)·ω for
    // a moment must turn R that way, whatever the angles short of ±90° of pitch.
    let mut random = Uniform(1);
    for _ in 0..200 {
        let angles = Vector3::from(random.three(-1.4, 1.4));
        let rates = Vector3::from(random.three(-2.0, 2.0));
        let change = euler_rates(&angles) * rates;
        let step = 1e-6;
        let turning = (rotation(&(angles + change * step)) - rotation(&(angles - change * step))) / (2.0 * step);
        let expected = rotation(&angles) * rates.cross_matrix();
        assert!((turning - expected).amax() < 1e-8, "at {angles}: {turning} against {expected}");
    }
}

#[test]
fn still_and_level_with_one_g_upward_nothing_changes() {
    let still = state([3.0, -2.0, -10.0], [0.0; 3], [0.0, 0.0, 1.0], [0.01, -0.02, 0.03]);
    // The gyroscope reads its bias, and the accelerometer one g upward.
    let change = model::rate_of_change(&still, &reading([0.0, 0.0, -G], [0.01, -0.02, 0.03]));
    assert_eq!(change, State::zeros());
}

#[test]
fn still_and_tilted_the_accelerometer_reads_gravity_turned_into_the_body() {
    let angles = Vector3::new(0.3, -0.4, 2.0);
    let tilted = state([0.0; 3], [0.0; 3], angles.into(), [0.0; 3]);
    let gravity = rotation(&angles).transpose() * Vector3::new(0.0, 0.0, -G);
    let change = model::rate_of_change(&tilted, &reading(gravity.into(), [0.0; 3]));
    assert!(change.amax() < 1e-15, "{change}");
}

#[test]
fn reading_nothing_the_body_falls_at_one_g() {
    let level = state([0.0; 3], [0.0; 3], [0.0; 3], [0.0; 3]);
    let change = model::rate_of_change(&level, &reading([0.0; 3], [0.0; 3]));
    assert_eq!(change.fixed_rows::<3>(VELOCITY).into_owned(), Vector3::new(0.0, 0.0, G));
}

#[test]
fn flying_forward_facing_east_it_moves_east() {
    let flying = state([0.0; 3], [5.0, 0.0, 0.0], [0.0, 0.0, FRAC_PI_2], [0.0; 3]);
    let change = model::rate_of_change(&flying, &reading([0.0, 0.0, -G], [0.0; 3]));
    let moving = change.fixed_rows::<3>(POSITION).into_owned();
    assert!(close(&moving, &Vector3::new(0.0, 5.0, 0.0), 1e-15), "{moving}");
}

#[test]
fn in_a_flat_turn_the_velocity_along_the_body_holds_while_the_heading_turns() {
    // Flying forward at 8 m/s and turning right at 0.5 rad/s, the body accelerates toward the
    // centre of the turn, to its right, at V·r = 4 m/s², and the accelerometer feels it. Along the
    // body's own axes the velocity does not change; the heading changes at the turn's rate.
    let (speed, rate) = (8.0, 0.5);
    let turning = state([0.0; 3], [speed, 0.0, 0.0], [0.0, 0.0, 0.3], [0.0; 3]);
    let change = model::rate_of_change(&turning, &reading([0.0, speed * rate, -G], [0.0, 0.0, rate]));
    assert!(change.fixed_rows::<3>(VELOCITY).amax() < 1e-15, "{change}");
    assert_eq!(change.fixed_rows::<3>(ANGLES).into_owned(), Vector3::new(0.0, 0.0, rate));
}

#[test]
fn a_gyroscope_reading_its_bias_turns_nothing_and_the_bias_does_not_move() {
    let mut random = Uniform(2);
    for _ in 0..50 {
        let mut x = random.state();
        let bias = x.fixed_rows::<3>(GYRO_BIAS).into_owned();
        x.fixed_rows_mut::<3>(VELOCITY).fill(0.0);
        let change = model::rate_of_change(&x, &reading(random.three(-20.0, 20.0), bias.into()));
        assert!(change.fixed_rows::<3>(ANGLES).amax() < 1e-15, "{change}");
        assert_eq!(change.fixed_rows::<3>(GYRO_BIAS).into_owned(), Vector3::zeros());
    }
}

#[test]
fn the_state_jacobian_is_the_derivative_of_the_motion_in_the_state() {
    let mut random = Uniform(3);
    for _ in 0..500 {
        let (x, u) = (random.state(), random.reading());
        let analytic = model::state_jacobian(&x, &u);
        let numeric = numerical(x, |x| model::rate_of_change(&x, &u));
        let error = (analytic - numeric).amax();
        assert!(error < 1e-6, "at {x} with {u:?} the Jacobian is off by {error}:\n{analytic}\n{numeric}");
    }
}

#[test]
fn the_input_jacobian_is_the_derivative_of_the_motion_in_the_reading() {
    let mut random = Uniform(4);
    for _ in 0..500 {
        let (x, u) = (random.state(), random.reading());
        let analytic = model::input_jacobian(&x);
        let packed = SVector::<f64, 6>::from_iterator(u.specific_force.iter().chain(u.rates.iter()).copied());
        let numeric = numerical(packed, |packed| {
            let u = ImuReading {
                specific_force: packed.fixed_rows::<3>(0).into_owned(),
                rates: packed.fixed_rows::<3>(3).into_owned(),
            };
            model::rate_of_change(&x, &u)
        });
        let error = (analytic - numeric).amax();
        assert!(error < 1e-6, "at {x} with {u:?} the input Jacobian is off by {error}:\n{analytic}\n{numeric}");
    }
}
