//! Putting in a reading of each sensor besides the IMU: from its message to an innovation and its
//! noise, and the filter corrected by it.
use crate::filter::{Filter, Refusal};
use crate::measurements::{self, PressureAnchor};
use crate::model::{ANGLES, GYRO_BIAS, POSITION, ROLL, VELOCITY, YAW, rotation, rotation_derivatives, wrapped};
use crate::readings::Reading;
use nalgebra::{Matrix3, SMatrix, SVector, Vector2, Vector3};
use triq_message_types::{Barometer, Gnss, Magnetometer};
use triq_models::earth::{Origin, Place};

/// How noisy the sensors besides the IMU are, and how far a reading may be from what is expected.
#[derive(Debug, Clone, PartialEq)]
pub struct SensorNoise {
    /// The deviation of a fix's north and east, in metres.
    pub gnss_position: f64,
    /// The deviation of a fix's velocity north, east and down, in m/s.
    pub gnss_velocity: [f64; 3],
    /// The deviation of a pressure, in pascals.
    pub barometer: f64,
    /// The deviation of the field on each of the magnetometer's axes, in tesla.
    pub magnetometer: f64,
    /// The deviation of the heading besides what the field's makes of it, in radians.
    pub heading: f64,
    /// How many standard deviations of its innovation a reading may be from what is expected.
    pub gate: f64,
}

/// Where a reading is put in: the world's origin, the barometer's anchor and the declination.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame<'a> {
    pub origin: &'a Origin,
    pub anchor: &'a PressureAnchor,
    /// Radians, positive east of north.
    pub declination: f64,
}

/// Correct `filter` by `reading`, at the time the filter has been predicted to.
pub fn put_in(filter: &mut Filter, reading: &Reading, frame: &Frame, noise: &SensorNoise) -> Result<(), Refusal> {
    match reading {
        Reading::Gnss(fix) => gnss(filter, fix, frame.origin, noise),
        Reading::Barometer(barometer) => pressure(filter, barometer, frame.anchor, noise),
        Reading::Magnetometer(magnetometer) => heading(filter, magnetometer, frame.declination, noise),
    }
}

/// A fix: north and east from the origin through the origin's map, and the velocity north, east
/// and down, each with its own deviation.
pub fn gnss(filter: &mut Filter, fix: &Gnss, origin: &Origin, noise: &SensorNoise) -> Result<(), Refusal> {
    let place = Place { latitude: fix.latitude, longitude: fix.longitude, altitude: fix.altitude };
    let position = origin.position(place).map_err(Refusal::Unusable)?;
    let [north, east, down] = fix.velocity;
    let reading = SVector::<f64, 5>::new(position.x, position.y, north, east, down);
    let expected = measurements::gnss(filter.state());
    let horizontal = noise.gnss_position;
    let [north, east, down] = noise.gnss_velocity;
    let deviations = SVector::<f64, 5>::new(horizontal, horizontal, north, east, down);
    let covariance = SMatrix::<f64, 5, 5>::from_diagonal(&deviations.component_mul(&deviations));
    filter.correct(&(reading - expected.reading), &expected.jacobian, &covariance, noise.gate)
}

/// A pressure, from where the barometer was calibrated.
///
/// Pressures say how far the vehicle is from where the barometer was calibrated, so they cannot
/// make down surer than the anchor's own down is: down's variance is held at no less than the
/// anchor's after. It is a floor, where a state for the anchor's error would carry it fully, and
/// would know that pressures tell changes of height as well as they do; that is a filter with
/// more states than this one.
pub fn pressure(
    filter: &mut Filter,
    barometer: &Barometer,
    anchor: &PressureAnchor,
    noise: &SensorNoise,
) -> Result<(), Refusal> {
    let expected = measurements::pressure(filter.state(), anchor);
    let innovation = SVector::<f64, 1>::new(barometer.pressure - expected.reading[0]);
    let covariance = SMatrix::<f64, 1, 1>::new(noise.barometer.powi(2));
    filter.correct(&innovation, &expected.jacobian, &covariance, noise.gate)?;
    filter.hold_at_least(POSITION + 2, anchor.down_variance);
    Ok(())
}

/// A field, as the heading it gives with the filter's roll and pitch, less the declination, the
/// short way round from the filter's yaw. Its noise is the field's across the level field, and
/// the heading's own besides.
///
/// It corrects the yaw and the gyroscope's bias about down, and nothing else. Its innovation's
/// covariance has the whole J in it, tilt and all, so the gate and the gain know how far the
/// tilt's uncertainty moves the compass. But the compass is levelled with the filter's own tilt:
/// what it says of the tilt is the linearisation's, how far it would move were the tilt a little
/// different, magnified by the field's dip, tan 65° = 2.2 at the default origin. Given the gain,
/// the filter would take that for a reading of the tilt. With fixes holding the tilt through
/// gravity it does little harm; without them nothing else holds it, the headings come fifty a
/// second, and the tilt and its covariance run away: at rest, five, twenty and thirty seconds
/// after the fixes stop, the mean NEES of sixteen runs is 15, 35 and 105, and 358 ten seconds
/// later; kept to the yaw and the bias about down it is 13.9, 12.5 and 12.3. So the tilt is a
/// consider state for the heading, as in the Schmidt filter, and as ROScopter's own
/// `partial_measurement_update` allows for chosen states (`estimator_ekf.cpp:106-140`, after
/// Brink, 2017): its uncertainty is counted, and it is not corrected. The gain's rows for the
/// states it corrects are the whole gain's, P_s·Jᵀ·S⁻¹, which are the best for them given that the
/// rest is not corrected, and Joseph's form keeps the covariance right for any gain: the README
/// works it through. The bias about down is corrected with the yaw because, near level, it is what
/// turns the yaw; the biases about front and right turn roll and pitch, and correcting them from
/// the heading would ask the compass for the tilt again.
pub fn heading(
    filter: &mut Filter,
    magnetometer: &Magnetometer,
    declination: f64,
    noise: &SensorNoise,
) -> Result<(), Refusal> {
    let heading = measurements::heading(filter.state(), &Vector3::from(magnetometer.field), declination)
        .map_err(Refusal::Unusable)?;
    let innovation = SVector::<f64, 1>::new(wrapped(heading.heading - filter.state()[YAW]));
    let field = noise.magnetometer * heading.field_sensitivity;
    let covariance = SMatrix::<f64, 1, 1>::new(field * field + noise.heading.powi(2));
    let mut corrected = [false; 12];
    (corrected[YAW], corrected[GYRO_BIAS + 2]) = (true, true);
    filter.correct_only(&innovation, &heading.jacobian, &covariance, noise.gate, &corrected)
}

/// Take a fix for where the vehicle is and how it moves: north, east and the velocity become the
/// fix's, with the variances a start gives them, and what the filter held of how they go with the
/// rest is let go. For when every fix has been refused for long enough that the filter, not the
/// receiver, is the one that is wrong.
///
/// The velocity's covariance is the fix's turned into the body, and what the attitude's
/// uncertainty makes of turning it: Rᵀ·Σ·R + D·P_Θ·Dᵀ, with D the slope of Rᵀ·v in the angles.
pub fn take_fix(filter: &mut Filter, fix: &Gnss, origin: &Origin, noise: &SensorNoise) -> Result<(), String> {
    let place = Place { latitude: fix.latitude, longitude: fix.longitude, altitude: fix.altitude };
    let position = origin.position(place)?;
    let state = filter.state();
    let angles = state.fixed_rows::<3>(ANGLES).into_owned();
    let turn = rotation(&angles);
    let velocity = Vector3::from(fix.velocity);
    let [roll_slope, pitch_slope, yaw_slope] = rotation_derivatives(&angles);
    let turning = Matrix3::from_columns(&[
        roll_slope.transpose() * velocity,
        pitch_slope.transpose() * velocity,
        yaw_slope.transpose() * velocity,
    ]);
    let attitude = filter.covariance().fixed_view::<3, 3>(ANGLES, ANGLES).into_owned();
    let [north, east, down] = noise.gnss_velocity;
    let fix_velocity = Matrix3::from_diagonal(&Vector3::new(north * north, east * east, down * down));
    let velocity_covariance = turn.transpose() * fix_velocity * turn + turning * attitude * turning.transpose();
    let horizontal = SMatrix::<f64, 2, 2>::identity() * noise.gnss_position.powi(2);
    filter.replace(POSITION, &Vector2::new(position.x, position.y), &horizontal)?;
    filter.replace(VELOCITY, &(turn.transpose() * velocity), &velocity_covariance)
}

/// Take the compass's heading for the yaw, with the variance a start gives it: `deviation`
/// squared, and what the tilt's uncertainty makes of the compass. What the filter held of how the
/// yaw goes with the rest is let go. For when every field has been refused for long enough.
pub fn take_heading(
    filter: &mut Filter,
    magnetometer: &Magnetometer,
    declination: f64,
    deviation: f64,
) -> Result<(), String> {
    let heading = measurements::heading(filter.state(), &Vector3::from(magnetometer.field), declination)?;
    let slope = heading.jacobian.fixed_columns::<2>(ROLL).into_owned();
    let tilt = filter.covariance().fixed_view::<2, 2>(ROLL, ROLL).into_owned();
    let variance = deviation * deviation + (slope * tilt * slope.transpose())[0];
    filter.replace(YAW, &SVector::<f64, 1>::new(heading.heading), &SMatrix::<f64, 1, 1>::new(variance))
}
