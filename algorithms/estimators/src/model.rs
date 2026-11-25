//! What the filter keeps of a vehicle, how that moves with an IMU reading, and the Jacobians of
//! the motion.
//!
//! The state is ROScopter's twelve numbers, and two more:
//!
//! | Index | What | Unit |
//! | --- | --- | --- |
//! | 0, 1, 2 | position north, east and down from the world's origin | m |
//! | 3, 4, 5 | velocity along the body's front, right and down | m/s |
//! | 6, 7, 8 | roll, pitch and yaw | rad |
//! | 9, 10, 11 | what the gyroscope reads when the body does not turn, about its front, right and down | rad/s |
//! | 12 | how far the barometer's account of down is from down | m |
//! | 13 | how far the receiver's account of down is from down | m |
//!
//! The last two are the slow errors of the two sensors that say where down is. An estimator that
//! has its down from the barometer alone, as ROScopter's has, does not use them: each stays at
//! nothing, and nothing reads it ([`Down`]). No motion of the vehicle moves either.
//!
//! The body is turned from the world's axes by yaw about down, then pitch about its new right,
//! then roll about its new front. The IMU is at the body's origin, along the body's axes.
use nalgebra::{Matrix3, SMatrix, SVector, Vector3};
use std::f64::consts::{PI, TAU};
use triq_models::earth::GRAVITY;

/// How many numbers the filter keeps: the twelve of how the vehicle moves, and two more.
pub const STATES: usize = 14;
/// How many of them are how the vehicle moves, and its gyroscope's bias: the first twelve.
pub const VEHICLE: usize = 12;

pub type State = SVector<f64, STATES>;
pub type Covariance = SMatrix<f64, STATES, STATES>;
/// How the state's rate of change follows the six numbers of an IMU reading.
pub type InputJacobian = SMatrix<f64, STATES, 6>;
/// The covariance of how the vehicle moves, and its gyroscope's bias: of the first twelve.
pub type Reported = SMatrix<f64, VEHICLE, VEHICLE>;

/// Where each part of the state starts.
pub const POSITION: usize = 0;
pub const VELOCITY: usize = 3;
pub const ANGLES: usize = 6;
pub const GYRO_BIAS: usize = 9;
pub const ROLL: usize = 6;
pub const PITCH: usize = 7;
pub const YAW: usize = 8;
/// How far the barometer's account of down is from the truth, in metres.
pub const BAROMETER_ERROR: usize = 12;
/// How far the receiver's account of down is from the truth, in metres.
pub const RECEIVER_ERROR: usize = 13;

/// What says where down is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Down {
    /// The barometer alone, anchored at the receiver's altitude when the estimator starts, as
    /// ROScopter's is. Down is then the barometer's own account of it, which is off from the
    /// truth by where it was anchored and by its bias's walk since; the receiver's altitude is not
    /// read again, and the two slow errors are not used.
    Barometer,
    /// The barometer and the receiver's altitude, each with its slow error a state: the
    /// barometer's walks, and the receiver's wanders about nothing. Down is the truth, as well as
    /// the two together know it.
    Both,
}

/// The most pitch, either way, at which the filter works: ROScopter's `max_estimated_theta`,
/// 80°. Roll, pitch and yaw are not defined at ±90°, and short of it their rates grow as
/// 1/cos(pitch), 5.8 times the body's rates at 80°.
pub const PITCH_LIMIT: f64 = 80.0 * PI / 180.0;

/// What an IMU reads, as the filter takes it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuReading {
    /// The accelerometer's: acceleration less gravity's, in m/s² along the body's axes.
    pub specific_force: Vector3<f64>,
    /// The gyroscope's, in rad/s about the body's axes, bias and all.
    pub rates: Vector3<f64>,
}

/// `angle`, a whole number of turns away, from −π up to π.
pub fn wrapped(angle: f64) -> f64 {
    (angle + PI).rem_euclid(TAU) - PI
}

/// The turn from the body's axes to the world's for roll, pitch and yaw:
/// R = Rz(yaw)·Ry(pitch)·Rx(roll).
pub fn rotation(angles: &Vector3<f64>) -> Matrix3<f64> {
    let [x, y, z] = elementary(angles);
    z.turn * y.turn * x.turn
}

/// The roll, pitch and yaw of a turn from the body's axes to the world's: the inverse of
/// [`rotation`], from where the turn puts the body's axes. Its front is turned by yaw and pitch
/// to (cos ψ cos θ, sin ψ cos θ, −sin θ), and its right and down have sin φ cos θ and cos φ cos θ
/// of the world's down.
pub fn angles(turn: &Matrix3<f64>) -> Vector3<f64> {
    let (front, right, down) = (turn.column(0), turn.column(1), turn.column(2));
    Vector3::new(right.z.atan2(down.z), (-front.z).atan2(front.x.hypot(front.y)), front.y.atan2(front.x))
}

/// How R changes with roll, with pitch and with yaw: each elementary turn in R differentiated
/// in its own angle.
pub fn rotation_derivatives(angles: &Vector3<f64>) -> [Matrix3<f64>; 3] {
    let [x, y, z] = elementary(angles);
    [z.turn * y.turn * x.slope, z.turn * y.slope * x.turn, z.slope * y.turn * x.turn]
}

/// A turn about one axis, and its derivative in its angle.
struct Elementary {
    turn: Matrix3<f64>,
    slope: Matrix3<f64>,
}

/// The turns about front, right and down by roll, pitch and yaw.
fn elementary(angles: &Vector3<f64>) -> [Elementary; 3] {
    let (sin, cos) = angles[0].sin_cos();
    let x = Elementary {
        turn: Matrix3::new(1.0, 0.0, 0.0, 0.0, cos, -sin, 0.0, sin, cos),
        slope: Matrix3::new(0.0, 0.0, 0.0, 0.0, -sin, -cos, 0.0, cos, -sin),
    };
    let (sin, cos) = angles[1].sin_cos();
    let y = Elementary {
        turn: Matrix3::new(cos, 0.0, sin, 0.0, 1.0, 0.0, -sin, 0.0, cos),
        slope: Matrix3::new(-sin, 0.0, cos, 0.0, 0.0, 0.0, -cos, 0.0, -sin),
    };
    let (sin, cos) = angles[2].sin_cos();
    let z = Elementary {
        turn: Matrix3::new(cos, -sin, 0.0, sin, cos, 0.0, 0.0, 0.0, 1.0),
        slope: Matrix3::new(-sin, -cos, 0.0, cos, -sin, 0.0, 0.0, 0.0, 0.0),
    };
    [x, y, z]
}

/// S(Θ): how fast roll, pitch and yaw change when the body turns at ω about its own axes,
/// Θ̇ = S(Θ)·ω. The inverse of ω = (φ̇ − ψ̇ sin θ, θ̇ cos φ + ψ̇ cos θ sin φ, ψ̇ cos θ cos φ − θ̇ sin φ),
/// which adds up the three turns, each about its own axis as it lies when it is made.
pub fn euler_rates(angles: &Vector3<f64>) -> Matrix3<f64> {
    let (sin_roll, cos_roll) = angles[0].sin_cos();
    let (tan_pitch, sec_pitch) = (angles[1].tan(), 1.0 / angles[1].cos());
    #[rustfmt::skip]
    let s = Matrix3::new(
        1.0, sin_roll * tan_pitch, cos_roll * tan_pitch,
        0.0, cos_roll, -sin_roll,
        0.0, sin_roll * sec_pitch, cos_roll * sec_pitch,
    );
    s
}

/// The parts of a state and a reading the motion is made of.
struct Parts {
    velocity: Vector3<f64>,
    angles: Vector3<f64>,
    /// The body's rates: the gyroscope's less its bias.
    rates: Vector3<f64>,
}

fn parts(state: &State, reading: &ImuReading) -> Parts {
    Parts {
        velocity: state.fixed_rows::<3>(VELOCITY).into_owned(),
        angles: state.fixed_rows::<3>(ANGLES).into_owned(),
        rates: reading.rates - state.fixed_rows::<3>(GYRO_BIAS),
    }
}

/// Gravity along the world's axes: g down.
fn gravity() -> Vector3<f64> {
    Vector3::new(0.0, 0.0, GRAVITY)
}

/// f(x, u): how fast each part of the state changes, for a body that reads `reading`.
///
/// - The position moves at the velocity turned into the world's axes: ṗ = R·v.
/// - The velocity is along axes that turn with the body. The world sees it change at
///   R·(v̇ + ω × v), which is gravity plus the specific force turned into the world, g + R·f. So
///   v̇ = Rᵀ·g + f + v × ω.
/// - The angles change at S(Θ)·ω.
/// - The bias does not change: it wanders only as the process noise says.
pub fn rate_of_change(state: &State, reading: &ImuReading) -> State {
    let Parts { velocity, angles, rates } = parts(state, reading);
    let turn = rotation(&angles);
    let mut change = State::zeros();
    change.fixed_rows_mut::<3>(POSITION).copy_from(&(turn * velocity));
    change
        .fixed_rows_mut::<3>(VELOCITY)
        .copy_from(&(turn.transpose() * gravity() + reading.specific_force + velocity.cross(&rates)));
    change.fixed_rows_mut::<3>(ANGLES).copy_from(&(euler_rates(&angles) * rates));
    change
}

/// A = ∂f/∂x, with ω = gyroscope − bias:
///
/// | ∂ of ↓ in → | position | velocity | angles | bias |
/// | --- | --- | --- | --- | --- |
/// | ṗ = R·v | 0 | R | (∂R/∂Θᵢ)·v | 0 |
/// | v̇ = Rᵀ·g + f + v × ω | 0 | −[ω]× | (∂R/∂Θᵢ)ᵀ·g | −[v]× |
/// | Θ̇ = S·ω | 0 | 0 | (∂S/∂Θᵢ)·ω | −S |
///
/// [a]× is the matrix of a × ·, so v × ω = −[ω]×·v, and the bias enters through ω = u − b.
pub fn state_jacobian(state: &State, reading: &ImuReading) -> Covariance {
    let Parts { velocity, angles, rates } = parts(state, reading);
    let turn = rotation(&angles);
    let s = euler_rates(&angles);
    let mut jacobian = Covariance::zeros();
    jacobian.fixed_view_mut::<3, 3>(POSITION, VELOCITY).copy_from(&turn);
    jacobian.fixed_view_mut::<3, 3>(VELOCITY, VELOCITY).copy_from(&-rates.cross_matrix());
    jacobian.fixed_view_mut::<3, 3>(VELOCITY, GYRO_BIAS).copy_from(&-velocity.cross_matrix());
    jacobian.fixed_view_mut::<3, 3>(ANGLES, GYRO_BIAS).copy_from(&-s);
    for (angle, slope) in rotation_derivatives(&angles).iter().enumerate() {
        jacobian.fixed_view_mut::<3, 1>(POSITION, ANGLES + angle).copy_from(&(slope * velocity));
        jacobian.fixed_view_mut::<3, 1>(VELOCITY, ANGLES + angle).copy_from(&(slope.transpose() * gravity()));
    }
    jacobian.fixed_view_mut::<3, 3>(ANGLES, ANGLES).copy_from(&euler_rate_slopes(&angles, &rates));
    jacobian
}

/// ∂(S·ω)/∂Θ: S has no yaw in it, so its last column is zero.
///
/// With q' = q sin φ + r cos φ and its slope in roll q'' = q cos φ − r sin φ, the rows of S·ω are
/// p + q' tan θ, q cos φ − r sin φ and q' / cos θ.
fn euler_rate_slopes(angles: &Vector3<f64>, rates: &Vector3<f64>) -> Matrix3<f64> {
    let (sin_roll, cos_roll) = angles[0].sin_cos();
    let (tan_pitch, sec_pitch) = (angles[1].tan(), 1.0 / angles[1].cos());
    let turning = rates.y * sin_roll + rates.z * cos_roll;
    let turning_slope = rates.y * cos_roll - rates.z * sin_roll;
    #[rustfmt::skip]
    let slopes = Matrix3::new(
        turning_slope * tan_pitch, turning * sec_pitch * sec_pitch, 0.0,
        -turning, 0.0, 0.0,
        turning_slope * sec_pitch, turning * sec_pitch * tan_pitch, 0.0,
    );
    slopes
}

/// G = ∂f/∂u, for u the accelerometer's three numbers and then the gyroscope's:
///
/// | ∂ of ↓ in → | specific force | rates |
/// | --- | --- | --- |
/// | v̇ = Rᵀ·g + f + v × ω | I | [v]× |
/// | Θ̇ = S·ω | 0 | S |
///
/// The rest of G is zero.
pub fn input_jacobian(state: &State) -> InputJacobian {
    let velocity = state.fixed_rows::<3>(VELOCITY).into_owned();
    let angles = state.fixed_rows::<3>(ANGLES).into_owned();
    let mut jacobian = InputJacobian::zeros();
    jacobian.fixed_view_mut::<3, 3>(VELOCITY, 0).copy_from(&Matrix3::identity());
    jacobian.fixed_view_mut::<3, 3>(VELOCITY, 3).copy_from(&velocity.cross_matrix());
    jacobian.fixed_view_mut::<3, 3>(ANGLES, 3).copy_from(&euler_rates(&angles));
    jacobian
}
