//! What each sensor should read for a state, and how that changes with the state.
//!
//! The filter corrects its state by how far a reading is from what it expects, through the
//! Jacobian of the expectation in the state. These are the expectations of a satellite fix, a
//! barometer and a magnetometer.
use crate::model::{
    ANGLES, BAROMETER_ERROR, PITCH, POSITION, RECEIVER_ERROR, ROLL, STATES, State, VELOCITY, YAW, rotation,
    rotation_derivatives, wrapped,
};
use nalgebra::{SMatrix, SVector, Vector3};
use triq_models::earth;

/// What a sensor should read, and how that changes with each of the twelve states.
#[derive(Debug, Clone, PartialEq)]
pub struct Expected<const M: usize> {
    pub reading: SVector<f64, M>,
    pub jacobian: SMatrix<f64, M, STATES>,
}

/// A satellite fix: north and east from the world's origin in metres, and velocity north, east
/// and down in metres per second. A fix's altitude anchors the barometer when the estimator
/// starts, and is not used after.
///
/// The state's velocity is along the body: a fix reads it turned into the world, R·v, which
/// changes with the angles as (∂R/∂Θᵢ)·v.
pub fn gnss(state: &State) -> Expected<5> {
    let velocity = state.fixed_rows::<3>(VELOCITY).into_owned();
    let angles = state.fixed_rows::<3>(ANGLES).into_owned();
    let turn = rotation(&angles);
    let world = turn * velocity;
    let mut jacobian = SMatrix::<f64, 5, STATES>::zeros();
    jacobian[(0, POSITION)] = 1.0;
    jacobian[(1, POSITION + 1)] = 1.0;
    jacobian.fixed_view_mut::<3, 3>(2, VELOCITY).copy_from(&turn);
    for (angle, slope) in rotation_derivatives(&angles).iter().enumerate() {
        jacobian.fixed_view_mut::<3, 1>(2, ANGLES + angle).copy_from(&(slope * velocity));
    }
    let reading = SVector::<f64, 5>::new(state[POSITION], state[POSITION + 1], world.x, world.y, world.z);
    Expected { reading, jacobian }
}

/// Where the barometer was calibrated, which ties its pressures to heights.
///
/// A barometer reads the air's pressure only up to the weather, a few hundred pascals either way
/// of the standard air's, and its own bias, which may be as large. So its pressures are used
/// for changes of height alone: the estimator averages them where it starts, at a down it takes
/// from its fixes, and from then on expects the standard air's pressure at each height, scaled so
/// that it is that pressure where it was anchored. The down at which it expects a pressure is the
/// barometer's own account of down, and is off from the truth by where it was anchored and by its
/// bias's walk since.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PressureAnchor {
    /// Pascals: what the barometer read where it was calibrated.
    pub pressure: f64,
    /// Metres: how far below the world's origin that was.
    pub down: f64,
    /// Pascals per metre: how pressure changes with height there, negative because it falls
    /// going up. The standard air's, `earth::Air::pressure_slope`: what turns the pressure's noise
    /// and its bias's walk into metres.
    pub slope: f64,
    /// Seconds: the time the bias's walk since the anchor is counted from. The pressure is the
    /// mean of readings over a span, and the mean of a walk read evenly over a span is as far from
    /// its value at the last of them as it walks in a third of the span: so this is the last
    /// reading's time less a third of the span.
    pub time: f64,
    /// Square metres: how far the barometer's account of down was from the truth where it was
    /// calibrated, as a variance: that of the down it was given, and of the mean pressure's noise
    /// over the slope.
    pub variance: f64,
}

impl PressureAnchor {
    /// How far the barometer's account of down is from the truth at `time`, as a variance: the
    /// anchor's own, and its bias's walk since, at `walk` pascals per √s, over the slope.
    pub fn down_variance(&self, walk: f64, time: f64) -> f64 {
        self.variance + (walk / self.slope).powi(2) * (time - self.time)
    }
}

/// The barometer, under an origin `altitude` metres above the sea: p = p₀·P(h)/P(h₀), for P the
/// standard air's pressure, h the height above the sea, origin less down, and h₀ the anchor's; and
/// ∂p/∂d = −p₀·P′(h)/P(h₀), P′ the standard air's slope where the vehicle is.
///
/// Weather that scales the air's pressure at every height alike, as a column of air whose pressure
/// at the sea is that much more does, is read right: it is in p₀. A straight line along the slope
/// where it was calibrated would be off by half the slope's change a metre, 0.0099% at the default
/// origin, times the climb squared: 0.5 m at 100 m above or below, and 4.5 m at 300 m. What the
/// scaling takes for weather and is the barometer's bias it scales too: a bias b is off by
/// b·(P(h)/P(h₀) − 1), 1.8 m for 500 Pa at 300 m up. Above the standard air there is no pressure
/// to expect, and it says so.
pub fn pressure(state: &State, anchor: &PressureAnchor, altitude: f64) -> Result<Expected<1>, String> {
    let anchored = earth::air(altitude - anchor.down)?;
    let here = earth::air(altitude - state[POSITION + 2])?;
    let mut jacobian = SMatrix::<f64, 1, STATES>::zeros();
    jacobian[(0, POSITION + 2)] = -anchor.pressure * here.pressure_slope / anchored.pressure;
    let reading = anchor.pressure * (here.pressure / anchored.pressure);
    Ok(Expected { reading: SVector::<f64, 1>::new(reading), jacobian })
}

/// The barometer where its slow error is a state ([`Down::Both`](crate::model::Down)): the same
/// curve, read at the barometer's account of down, which is the state's down and the barometer's
/// error. It changes with each alike.
pub fn pressure_with_error(state: &State, anchor: &PressureAnchor, altitude: f64) -> Result<Expected<1>, String> {
    let mut seen = *state;
    seen[POSITION + 2] += state[BAROMETER_ERROR];
    let mut expected = pressure(&seen, anchor, altitude)?;
    expected.jacobian[(0, BAROMETER_ERROR)] = expected.jacobian[(0, POSITION + 2)];
    Ok(expected)
}

/// The receiver's altitude, as a down from the world's origin, where its slow error is a state:
/// the state's down and the receiver's error.
pub fn altitude(state: &State) -> Expected<1> {
    let mut jacobian = SMatrix::<f64, 1, STATES>::zeros();
    (jacobian[(0, POSITION + 2)], jacobian[(0, RECEIVER_ERROR)]) = (1.0, 1.0);
    Expected { reading: SVector::<f64, 1>::new(state[POSITION + 2] + state[RECEIVER_ERROR]), jacobian }
}

/// The magnetometer, put in as a heading.
///
/// The heading is the compass's, levelled with the state's own roll and pitch, so it is not a
/// function of the state alone. Linearised about the state, with e the state's error and n the
/// field's, it is yaw + G_φ·(φ̂ − φ) + G_θ·(θ̂ − θ) + G_b·n, where G is the compass's slope in
/// roll, pitch and the field. So the heading less the state's yaw is J·e + G_b·n, with J one in
/// yaw and −G_φ and −G_θ in roll and pitch: an error in the tilt moves the heading, and the
/// filter knows it as uncertainty in its state. The noise G_b·n is the field's alone.
#[derive(Debug, Clone, PartialEq)]
pub struct Heading {
    /// The compass's heading, in radians from −π to π.
    pub heading: f64,
    /// J, for the heading less the state's yaw.
    pub jacobian: SMatrix<f64, 1, STATES>,
    /// |G_b|: how far the heading moves for each tesla of error in the field, across the field.
    /// It is 1/B_level, for B_level the length of the field's level part: an error of the same
    /// size along each of the body's axes moves the heading the same, tilted or level, since
    /// levelling is a turn.
    pub field_sensitivity: f64,
}

/// The heading the magnetometer's reading `field` gives with the state's roll and pitch, less
/// `declination` (radians, positive east), and its slopes, worked out at `expected`, the field
/// the filter expects the body to read.
///
/// The slopes are a linearisation about the state, and so are taken at what the state says, not
/// at what this reading says: J and |G_b| worked out at the field read would move with its noise,
/// and with them the gain, so that the gain's change times the noise would push the state by its
/// mean at every reading. That push is the gain's share in the tilt times the noise's square over
/// the field's, and it ran the bias about down away in a turning flight, when the tilt was as
/// unsure as the accelerometer's bias leaves it.
///
/// It assumes that the magnetometer reads the earth's field alone, along the body's axes, and
/// that the field points the same way wherever the vehicle is as where its declination was
/// taken. A field with no level part, near the magnetic poles or from a magnetometer that reads
/// nothing, gives no heading.
pub fn heading(
    state: &State,
    field: &Vector3<f64>,
    expected: &Vector3<f64>,
    declination: f64,
) -> Result<Heading, String> {
    let heading = compass(field, state[ROLL], state[PITCH], declination)?;
    let tilt = Vector3::new(state[ROLL], state[PITCH], 0.0);
    let field = expected;
    let level = levelled(field, &tilt)?;
    // ∂(−atan2(y, x))/∂(x, y) = (y, −x)/(x² + y²).
    let squared = level.x * level.x + level.y * level.y;
    let slope = Vector3::new(level.y, -level.x, 0.0) / squared;
    let [roll_slope, pitch_slope, _] = rotation_derivatives(&tilt);
    let mut jacobian = SMatrix::<f64, 1, STATES>::zeros();
    jacobian[(0, ROLL)] = -slope.dot(&(roll_slope * field));
    jacobian[(0, PITCH)] = -slope.dot(&(pitch_slope * field));
    jacobian[(0, YAW)] = 1.0;
    Ok(Heading { heading, jacobian, field_sensitivity: 1.0 / squared.sqrt() })
}

/// The heading a magnetometer reading gives for a body with `roll` and `pitch`, less
/// `declination`: radians from −π to π, positive east of north.
///
/// The field is turned by pitch and roll into the axes of a level body with the same yaw. There
/// it is the earth's field turned by −yaw, so its direction east of the body's front is the
/// declination less the yaw.
pub fn compass(field: &Vector3<f64>, roll: f64, pitch: f64, declination: f64) -> Result<f64, String> {
    let level = levelled(field, &Vector3::new(roll, pitch, 0.0))?;
    Ok(bearing(&level, declination))
}

/// The heading of a level body whose field, in its own axes, is `level`, less `declination`.
fn bearing(level: &Vector3<f64>, declination: f64) -> f64 {
    wrapped(declination - level.y.atan2(level.x))
}

/// `field`, turned by the roll and pitch of `tilt` into the axes of a level body.
fn levelled(field: &Vector3<f64>, tilt: &Vector3<f64>) -> Result<Vector3<f64>, String> {
    let level = rotation(tilt) * field;
    // Not more than a millionth of the field level, or not a number: no direction to take.
    let level_part = level.xy().norm();
    if level_part.is_nan() || level_part <= 1e-6 * field.norm() {
        return Err(format!("the field {field:?} has nothing level at this tilt: it gives no heading"));
    }
    Ok(level)
}
