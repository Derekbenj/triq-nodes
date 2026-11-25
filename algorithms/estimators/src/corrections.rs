//! Putting in a reading of each sensor besides the IMU: from its message to an innovation and its
//! noise, and the filter corrected by it.
use crate::filter::{Filter, Refusal};
use crate::measurements::{self, PressureAnchor};
use crate::model::{
    ANGLES, BAROMETER_ERROR, Covariance, Down, GYRO_BIAS, PITCH, POSITION, RECEIVER_ERROR, ROLL, STATES, VELOCITY, YAW,
    rotation, rotation_derivatives, wrapped,
};
use crate::readings::Reading;
use nalgebra::{Matrix2, Matrix3, SMatrix, SVector, Vector3};
use triq_message_types::{Barometer, Gnss, Magnetometer};
use triq_models::earth::{self, Origin, Place};

/// How noisy the sensors besides the IMU are, and how far a reading may be from what is expected.
#[derive(Debug, Clone, PartialEq)]
pub struct SensorNoise {
    /// The deviation of a fix's north and east, in metres.
    pub gnss_position: f64,
    /// The deviation of a fix's velocity north, east and down, in m/s.
    pub gnss_velocity: [f64; 3],
    /// The deviation of a pressure, in pascals, and how fast the barometer's bias walks, in Pa per
    /// √s.
    pub barometer: f64,
    pub barometer_walk: f64,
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
    /// The earth's field there, north, east and down, in tesla, turned to the declination.
    pub field: &'a Vector3<f64>,
    /// What the estimator has its down from.
    pub down: Down,
}

/// Correct `filter` by `reading`, at the time the filter has been predicted to. Where down is
/// from the barometer and the receiver both, a fix is its altitude too, all of it or none, and a
/// pressure is read at the barometer's account of down.
pub fn put_in(filter: &mut Filter, reading: &Reading, frame: &Frame, noise: &SensorNoise) -> Result<(), Refusal> {
    let altitude = frame.origin.altitude;
    match (reading, frame.down) {
        (Reading::Gnss(fix), Down::Barometer) => gnss(filter, fix, frame.origin, noise),
        (Reading::Gnss(fix), Down::Both) => {
            let mut corrected = filter.clone();
            gnss(&mut corrected, fix, frame.origin, noise)?;
            self::altitude(&mut corrected, fix, frame.origin, noise)?;
            *filter = corrected;
            Ok(())
        }
        (Reading::Barometer(barometer), Down::Barometer) => pressure(filter, barometer, frame.anchor, altitude, noise),
        (Reading::Barometer(barometer), Down::Both) => {
            pressure_with_error(filter, barometer, frame.anchor, altitude, noise)
        }
        (Reading::Magnetometer(magnetometer), _) => {
            heading(filter, magnetometer, frame.field, frame.declination, noise)
        }
    }
}

/// A fix's altitude, as a down from the origin: what it says of the state's down and the
/// receiver's slow error together, with a fix's own noise.
pub fn altitude(filter: &mut Filter, fix: &Gnss, origin: &Origin, noise: &SensorNoise) -> Result<(), Refusal> {
    let expected = measurements::altitude(filter.state());
    let innovation = SVector::<f64, 1>::new(origin.altitude - fix.altitude - expected.reading[0]);
    let covariance = SMatrix::<f64, 1, 1>::new(noise.gnss_position.powi(2));
    filter.correct(&innovation, &expected.jacobian, &covariance, noise.gate)
}

/// A pressure, read at the barometer's account of down, the state's down and the barometer's
/// error: what it says of the two together, with its white noise.
pub fn pressure_with_error(
    filter: &mut Filter,
    barometer: &Barometer,
    anchor: &PressureAnchor,
    altitude: f64,
    noise: &SensorNoise,
) -> Result<(), Refusal> {
    let expected = measurements::pressure_with_error(filter.state(), anchor, altitude).map_err(Refusal::Unusable)?;
    let innovation = SVector::<f64, 1>::new(barometer.pressure - expected.reading[0]);
    let covariance = SMatrix::<f64, 1, 1>::new(noise.barometer.powi(2));
    filter.correct(&innovation, &expected.jacobian, &covariance, noise.gate)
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

/// A pressure, from where the barometer was calibrated under an origin `altitude` metres above the
/// sea: what it says of the barometer's own account of down, with its white noise.
pub fn pressure(
    filter: &mut Filter,
    barometer: &Barometer,
    anchor: &PressureAnchor,
    altitude: f64,
    noise: &SensorNoise,
) -> Result<(), Refusal> {
    let expected = measurements::pressure(filter.state(), anchor, altitude).map_err(Refusal::Unusable)?;
    let innovation = SVector::<f64, 1>::new(barometer.pressure - expected.reading[0]);
    let covariance = SMatrix::<f64, 1, 1>::new(noise.barometer.powi(2));
    filter.correct(&innovation, &expected.jacobian, &covariance, noise.gate)
}

/// A field, as the heading it gives with the filter's roll and pitch, less the declination, the
/// short way round from the filter's yaw. Its noise is the field's across the level field, and
/// the heading's own besides. Its slopes are worked out at the field the filter expects, the
/// earth's `field` turned into the body by its attitude: see [`measurements::heading`].
///
/// It corrects the yaw and the gyroscope's bias about down, and nothing else. Its innovation's
/// covariance has the whole J in it, tilt and all, so the gate and the gain know how far the
/// tilt's uncertainty moves the compass. But the compass is levelled with the filter's own tilt:
/// what it says of the tilt is the linearisation's, magnified by the field's dip, and taken for a
/// reading of the tilt it runs away when nothing else holds the tilt. So the tilt is a consider
/// state for the heading, as in the Schmidt filter, and as ROScopter's own
/// `partial_measurement_update` allows for chosen states (`estimator_ekf.cpp:106-140`, after
/// Brink, 2017): its uncertainty is counted, and it is not corrected. The gain's rows for the
/// states it corrects are the whole gain's, P_s·Jᵀ·S⁻¹, which are the best for them given that the
/// rest is not corrected, and Joseph's form keeps the covariance right for any gain: the README
/// works it through, and has what the whole gain does without fixes. The bias about down is
/// corrected with the yaw because, near level, it is what turns the yaw; the biases about front and
/// right turn roll and pitch, and correcting them from the heading would ask the compass for the
/// tilt again.
pub fn heading(
    filter: &mut Filter,
    magnetometer: &Magnetometer,
    field: &Vector3<f64>,
    declination: f64,
    noise: &SensorNoise,
) -> Result<(), Refusal> {
    let expected = rotation(&filter.state().fixed_rows::<3>(ANGLES).into_owned()).transpose() * field;
    let heading = measurements::heading(filter.state(), &Vector3::from(magnetometer.field), &expected, declination)
        .map_err(Refusal::Unusable)?;
    let innovation = SVector::<f64, 1>::new(wrapped(heading.heading - filter.state()[YAW]));
    let field = noise.magnetometer * heading.field_sensitivity;
    let covariance = SMatrix::<f64, 1, 1>::new(field * field + noise.heading.powi(2));
    let mut corrected = [false; STATES];
    (corrected[YAW], corrected[GYRO_BIAS + 2]) = (true, true);
    filter.correct_only(&innovation, &heading.jacobian, &covariance, noise.gate, &corrected)
}

/// Take a fix for where the vehicle is and how it moves: north, east and the velocity become the
/// fix's, the velocity turned into the body's axes. For when every fix has been refused for long
/// enough that the filter, not the receiver, is the one that is wrong.
///
/// North and east are off by the fix's own noise alone. The body's velocity, Rᵀ·v, is off by the
/// fix's velocity's noise turned into the body, Rᵀ·δv, and by what the attitude's error makes of
/// turning it, D·e_Θ, with D its slope in the angles, (∂R/∂Θᵢ)ᵀ·v: so its covariance is
/// Rᵀ·Σ·R + D·P_ΘΘ·Dᵀ, and with every state it does not replace D·P_Θs, the attitude's D·P_ΘΘ and
/// the bias's D·P_Θb among them.
pub fn take_fix(filter: &mut Filter, fix: &Gnss, origin: &Origin, noise: &SensorNoise) -> Result<(), String> {
    let place = Place { latitude: fix.latitude, longitude: fix.longitude, altitude: fix.altitude };
    let position = origin.position(place)?;
    let angles = filter.state().fixed_rows::<3>(ANGLES).into_owned();
    let turn = rotation(&angles);
    let velocity = Vector3::from(fix.velocity);
    let [roll_slope, pitch_slope, yaw_slope] = rotation_derivatives(&angles);
    let turning = Matrix3::from_columns(&[
        roll_slope.transpose() * velocity,
        pitch_slope.transpose() * velocity,
        yaw_slope.transpose() * velocity,
    ]);
    let mut state = *filter.state();
    (state[POSITION], state[POSITION + 1]) = (position.x, position.y);
    state.fixed_rows_mut::<3>(VELOCITY).copy_from(&(turn.transpose() * velocity));
    let mut follows = Covariance::identity();
    follows.fixed_rows_mut::<2>(POSITION).fill(0.0);
    follows.fixed_rows_mut::<3>(VELOCITY).fill(0.0);
    follows.fixed_view_mut::<3, 3>(VELOCITY, ANGLES).copy_from(&turning);
    let [north, east, down] = noise.gnss_velocity;
    let fix_velocity = Matrix3::from_diagonal(&Vector3::new(north * north, east * east, down * down));
    let mut own = Covariance::zeros();
    own.fixed_view_mut::<2, 2>(POSITION, POSITION).copy_from(&(Matrix2::identity() * noise.gnss_position.powi(2)));
    own.fixed_view_mut::<3, 3>(VELOCITY, VELOCITY).copy_from(&(turn.transpose() * fix_velocity * turn));
    filter.take(state, &follows, &own)
}

/// Take the fix for where the vehicle is, how it moves, and how high it is: [`take_fix`], and its
/// altitude for the state's down, less the receiver's slow error as the filter has it. The
/// barometer's account of down, the state's down and the barometer's error together, is left as it
/// was: the barometer's error moves the other way.
///
/// Down is then off by a fix's own noise, and by all of the error in the receiver's slow error,
/// the other way. The barometer's error is off by what it was, by what down was, and by all of
/// what down now is, the other way.
pub fn take_fix_with_altitude(
    filter: &mut Filter,
    fix: &Gnss,
    origin: &Origin,
    noise: &SensorNoise,
) -> Result<(), String> {
    const DOWN: usize = POSITION + 2;
    let mut taken = filter.clone();
    take_fix(&mut taken, fix, origin, noise)?;
    let mut state = *taken.state();
    let down = origin.altitude - fix.altitude - state[RECEIVER_ERROR];
    state[BAROMETER_ERROR] += state[DOWN] - down;
    state[DOWN] = down;
    let mut follows = Covariance::identity();
    (follows[(DOWN, DOWN)], follows[(DOWN, RECEIVER_ERROR)]) = (0.0, -1.0);
    (follows[(BAROMETER_ERROR, DOWN)], follows[(BAROMETER_ERROR, RECEIVER_ERROR)]) = (1.0, 1.0);
    let fixes = noise.gnss_position.powi(2);
    let mut own = Covariance::zeros();
    (own[(DOWN, DOWN)], own[(BAROMETER_ERROR, BAROMETER_ERROR)]) = (fixes, fixes);
    (own[(DOWN, BAROMETER_ERROR)], own[(BAROMETER_ERROR, DOWN)]) = (-fixes, -fixes);
    taken.take(state, &follows, &own)?;
    *filter = taken;
    Ok(())
}

/// Take the barometer's error from its newest pressures, for when every pressure has been refused
/// for long enough that the weather, not the filter, has changed, or the vehicle is not where the
/// filter has it: at the mean of `pressures`, each a time and pascals, against the down the filter
/// has, carried back to their mean time by its velocity down.
///
/// The barometer's account of down there is where its anchor's curve has that mean pressure, under
/// an origin `altitude` metres above the sea. Its error is that less the filter's down: off by the
/// mean pressure's noise over the slope and its bias's walk since, and by all of the filter's error
/// in down, the other way.
pub fn take_pressures(
    filter: &mut Filter,
    anchor: &PressureAnchor,
    pressures: &[(f64, f64)],
    time: f64,
    altitude: f64,
    noise: &SensorNoise,
) -> Result<(), String> {
    let count = pressures.len() as f64;
    let mean_time = pressures.iter().map(|(time, _)| time).sum::<f64>() / count;
    let mean = pressures.iter().map(|(_, pressure)| pressure).sum::<f64>() / count;
    let mut state = *filter.state();
    let falling = (rotation(&state.fixed_rows::<3>(ANGLES).into_owned()) * state.fixed_rows::<3>(VELOCITY)).z;
    let down = state[POSITION + 2] - falling * (time - mean_time);
    let scale = anchor.pressure / earth::air(altitude - anchor.down)?.pressure;
    let account = altitude - earth::pressure_altitude(mean / scale)?;
    state[BAROMETER_ERROR] = account - down;
    let slope = earth::air(altitude - account)?.pressure_slope;
    let (first, last) = (pressures[0].0, pressures[pressures.len() - 1].0);
    let walked = (noise.barometer_walk / slope).powi(2) * (time - (last - (last - first) / 3.0));
    let mut follows = Covariance::identity();
    (follows[(BAROMETER_ERROR, BAROMETER_ERROR)], follows[(BAROMETER_ERROR, POSITION + 2)]) = (0.0, -1.0);
    let mut own = Covariance::zeros();
    own[(BAROMETER_ERROR, BAROMETER_ERROR)] = (noise.barometer / (count.sqrt() * slope)).powi(2) + walked;
    filter.take(state, &follows, &own)
}

/// Take the compass's heading for the yaw. For when every field has been refused for long enough.
/// Its slopes are worked out at the field the filter expects, the earth's `field` turned into the
/// body by its attitude.
///
/// The heading is levelled with the filter's own roll and pitch, so it is off by what their errors
/// make of the compass, G·e_tilt, G its slope in them, and by one heading's own noise, the field's
/// across its level part and the heading's besides: the yaw's covariance becomes G·P_tilt·Gᵀ and
/// that noise, and with every other state G·P_tilt,s.
pub fn take_heading(
    filter: &mut Filter,
    magnetometer: &Magnetometer,
    field: &Vector3<f64>,
    declination: f64,
    noise: &SensorNoise,
) -> Result<(), String> {
    let expected = rotation(&filter.state().fixed_rows::<3>(ANGLES).into_owned()).transpose() * field;
    let heading = measurements::heading(filter.state(), &Vector3::from(magnetometer.field), &expected, declination)?;
    let mut state = *filter.state();
    state[YAW] = heading.heading;
    // The heading less the yaw changes with the tilt as J does, so the heading by −J.
    let mut follows = Covariance::identity();
    follows.row_mut(YAW).fill(0.0);
    follows[(YAW, ROLL)] = -heading.jacobian[(0, ROLL)];
    follows[(YAW, PITCH)] = -heading.jacobian[(0, PITCH)];
    let field = noise.magnetometer * heading.field_sensitivity;
    let mut own = Covariance::zeros();
    own[(YAW, YAW)] = field * field + noise.heading.powi(2);
    filter.take(state, &follows, &own)
}

/// Anchor the barometer again, for when every pressure has been refused for long enough that the
/// weather, not the filter, has changed: at the mean of `pressures`, each a time and pascals, and
/// at the down the filter has, carried back to their mean time by its velocity down.
///
/// The barometer's account of down is from then off from the truth by what the filter's down was:
/// the variance it reported for down at `time`, under the old anchor; and by the mean pressure's
/// noise over the slope. The filter's down is off from that account by the mean pressure's noise
/// and the walk since, and by nothing it held before: its covariances with the rest are let go.
pub fn anchor_again(
    filter: &mut Filter,
    anchor: &PressureAnchor,
    pressures: &[(f64, f64)],
    time: f64,
    altitude: f64,
    noise: &SensorNoise,
) -> Result<PressureAnchor, String> {
    let count = pressures.len() as f64;
    let mean_time = pressures.iter().map(|(time, _)| time).sum::<f64>() / count;
    let state = filter.state();
    let falling = (rotation(&state.fixed_rows::<3>(ANGLES).into_owned()) * state.fixed_rows::<3>(VELOCITY)).z;
    let down = state[POSITION + 2] - falling * (time - mean_time);
    let slope = earth::air(altitude - down)?.pressure_slope;
    let mean_pressure = (noise.barometer / (count.sqrt() * slope)).powi(2);
    let (first, last) = (pressures[0].0, pressures[pressures.len() - 1].0);
    let reported = filter.covariance()[(POSITION + 2, POSITION + 2)] + anchor.down_variance(noise.barometer_walk, time);
    let anchored = PressureAnchor {
        pressure: pressures.iter().map(|(_, pressure)| pressure).sum::<f64>() / count,
        down,
        slope,
        time: last - (last - first) / 3.0,
        variance: reported + mean_pressure,
    };
    let walked = (noise.barometer_walk / slope).powi(2) * (time - anchored.time);
    let own = SMatrix::<f64, 1, 1>::new(mean_pressure + walked);
    filter.replace(POSITION + 2, &SVector::<f64, 1>::new(state[POSITION + 2]), &own)?;
    Ok(anchored)
}
