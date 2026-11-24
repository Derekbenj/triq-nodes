//! How an estimator finds itself: what it gathers while it starts, and the filter and the
//! barometer's anchor it starts from.
//!
//! The vehicle may be moving when it starts. Where it is and how it moves come from the newest
//! fix, carried to the start's time by the fix's velocity. Its attitude comes from two pairs of
//! vectors, each known in the body's axes and in the world's: the specific force, which the
//! accelerometer reads in the body and the fixes' change of velocity, less gravity, gives in the
//! world; and the magnetic field, which the magnetometer reads and the earth's model gives. A
//! vehicle that accelerates does not mislead it, as it would a tilt taken from the accelerometer
//! alone. Its gyroscope's bias is taken to be zero, since a gyroscope's mean reading is its bias
//! only if the vehicle is not turning. What no sensor says, the tilt's and the heading's own
//! error and the bias, has a deviation of its own; what a sensor says has its sensor's.
use crate::filter::Filter;
use crate::measurements::{self, PressureAnchor};
use crate::model::{
    ANGLES, Covariance, GYRO_BIAS, ImuReading, PITCH, ROLL, State, VELOCITY, angles, euler_rates, rotation,
    rotation_derivatives,
};
use crate::readings::Reading;
use nalgebra::{Matrix3, Rotation3, Vector3};
use triq_models::earth::{self, GRAVITY, Origin, Place};

/// What a start needs, and how far what it starts from may be from the truth.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StartSettings<'a> {
    pub origin: &'a Origin,
    /// How many pressures it averages, at least.
    pub pressure_readings: u32,
    /// Radians, positive east of north.
    pub declination: f64,
    /// The earth's field at the origin, north, east and down, in tesla, turned to `declination`.
    pub field: Vector3<f64>,
    /// The deviation of a fix's own white noise on north and east, in metres.
    pub gnss_position: f64,
    /// The steady deviation of the receiver's slow error down, in metres: what the altitude the
    /// barometer is anchored at is off by.
    pub gnss_vertical: f64,
    /// The deviation of a fix's velocity north, east and down, in m/s.
    pub gnss_velocity: [f64; 3],
    /// The deviation of a pressure, in pascals.
    pub barometer: f64,
    /// How fast the barometer's bias walks, in Pa per √s.
    pub barometer_walk: f64,
    /// The deviation of the roll and of the pitch it starts with, in radians: how far the means it
    /// starts from may lean from the attitude at their middle.
    pub tilt: f64,
    /// The deviation of the heading the field gives besides what the tilt's makes of it, in radians.
    pub heading: f64,
    /// The deviation of the gyroscope's bias about each axis, in rad/s.
    pub bias: f64,
}

/// The filter an estimator starts with, and where its barometer is calibrated.
#[derive(Debug, Clone, PartialEq)]
pub struct Start {
    pub filter: Filter,
    pub anchor: PressureAnchor,
}

/// The newest fix: when it was read, where it puts the vehicle and how it moves.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Fix {
    time: f64,
    north: f64,
    east: f64,
    /// North, east and down.
    velocity: Vector3<f64>,
}

/// What an estimator gathers while it starts: the means of the barometer's readings and of the
/// fixes' altitudes, the first fix and the newest, and the means of the IMU's and the
/// magnetometer's readings since the first fix, over the same time as the fixes' change of
/// velocity.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Starting {
    first: Option<Fix>,
    readings: u32,
    specific_force: Vector3<f64>,
    rates: Vector3<f64>,
    fixes: u32,
    altitude: f64,
    fix_times: f64,
    /// The sum of the fixes' velocities down.
    climbing: f64,
    newest: Option<Fix>,
    /// A fix has been taken since the last IMU reading: the start is made at the IMU reading
    /// after a fix, so that the fix is no more than one IMU reading old.
    fresh: bool,
    pressures: u32,
    pressure: f64,
    pressure_times: f64,
    /// The times of the first pressure and of the last.
    pressure_span: Option<(f64, f64)>,
    fields: u32,
    field: Vector3<f64>,
}

impl Starting {
    pub fn imu(&mut self, reading: &ImuReading) {
        if self.first.is_some() {
            self.readings += 1;
            self.specific_force += reading.specific_force;
            self.rates += reading.rates;
        }
    }

    /// Add a reading to what it gathers. A fix that is no place from the origin, or is above the
    /// standard air, is refused, and says why.
    pub fn take(&mut self, reading: &Reading, origin: &Origin) -> Result<(), String> {
        match reading {
            Reading::Gnss(fix) => {
                let place = Place { latitude: fix.latitude, longitude: fix.longitude, altitude: fix.altitude };
                let position = origin.position(place)?;
                earth::air(fix.altitude)?;
                self.fixes += 1;
                self.altitude += fix.altitude;
                self.fix_times += fix.time;
                self.climbing += fix.velocity[2];
                let velocity = Vector3::from(fix.velocity);
                let fix = Fix { time: fix.time, north: position.x, east: position.y, velocity };
                self.first.get_or_insert(fix);
                self.newest = Some(fix);
                self.fresh = true;
            }
            Reading::Barometer(barometer) => {
                self.pressures += 1;
                self.pressure += barometer.pressure;
                self.pressure_times += barometer.time;
                let first = self.pressure_span.map_or(barometer.time, |(first, _)| first);
                self.pressure_span = Some((first, barometer.time));
            }
            Reading::Magnetometer(magnetometer) if self.first.is_some() => {
                self.fields += 1;
                self.field += Vector3::from(magnetometer.field);
            }
            Reading::Magnetometer(_) => {}
        }
        Ok(())
    }

    /// The start at the IMU reading of `time`, once there are enough pressures, two fixes, the
    /// newest since the last IMU reading, and an IMU reading and a field between them. When there
    /// are, but they make no start, why not: a field along the specific force gives no heading,
    /// and a pitch past the filter's limit no filter.
    ///
    /// - North and east are the newest fix's, carried to `time` by its velocity.
    /// - The barometer is anchored at its mean pressure, at the down of the fixes' mean altitude
    ///   carried by their mean velocity down to the pressures' mean time, with the standard air's
    ///   slope there. Down is that, carried on to `time`. A steady climb is carried right; a
    ///   vehicle still is carried by the mean of its fixes' noise.
    /// - The velocity is the fix's, turned into the body's axes.
    /// - The attitude is the one that turns the mean specific force and the mean field since the
    ///   first fix into the world's, by TRIAD (Black, 1964): the fixes' change of velocity over
    ///   that time, less gravity, and the earth's field. The specific force is the more precise,
    ///   and is matched exactly; the field gives the turn about it. That is the attitude at the
    ///   middle of that time, as the means are; it is carried on to `time` by the gyroscope's
    ///   mean. Still, the specific force is gravity's and this is the tilt that turns gravity into
    ///   what the accelerometer reads, with the compass's heading; in a steady turn the means
    ///   agree to the second order of the turn over that time.
    /// - The bias is zero.
    ///
    /// Its covariance is that of the start's errors: each thing it was made from with its own
    /// deviation (north, east, down, the fix's velocity, the tilt, the heading's own error and
    /// the bias), carried through how the start is made of them. So the yaw's error goes with the
    /// tilt's, as the compass's slope in the tilt says, and the body's velocity's with the
    /// attitude's, as turning the fix's velocity says.
    pub fn found(&mut self, time: f64, settings: &StartSettings) -> Result<Option<Start>, String> {
        let fresh = std::mem::take(&mut self.fresh);
        let ready = fresh && self.readings > 0 && self.fields > 0 && self.pressures >= settings.pressure_readings;
        let (Some(first), Some(fix)) = (self.first, self.newest) else {
            return Ok(None);
        };
        if !ready || fix.time <= first.time {
            return Ok(None);
        }
        let readings = f64::from(self.readings);
        let body_force = self.specific_force / readings;
        let field = self.field / f64::from(self.fields);
        let world_force = (fix.velocity - first.velocity) / (fix.time - first.time) - Vector3::new(0.0, 0.0, GRAVITY);
        let middle = triad((&body_force, &field), (&world_force, &settings.field))?;
        let since_middle = time - (first.time + fix.time) / 2.0;
        let turned = middle * Rotation3::from_scaled_axis(self.rates / readings * since_middle).matrix();
        let attitude = angles(&turned);
        let (roll, pitch, yaw) = (attitude.x, attitude.y, attitude.z);
        let velocity = fix.velocity;
        let fixes = f64::from(self.fixes);
        let (climbing, fixes_time) = (self.climbing / fixes, self.fix_times / fixes);
        let pressure_time = self.pressure_times / f64::from(self.pressures);
        let anchored = settings.origin.altitude - self.altitude / fixes + climbing * (pressure_time - fixes_time);
        let slope = earth::air(settings.origin.altitude - anchored)?.pressure_slope;
        let angles = Vector3::new(roll, pitch, yaw);
        let turn = rotation(&angles);
        let along = turn.transpose() * velocity;
        let late = time - fix.time;
        let state = State::from_iterator(
            [
                fix.north + velocity.x * late,
                fix.east + velocity.y * late,
                anchored + climbing * (time - pressure_time),
                along.x,
                along.y,
                along.z,
                roll,
                pitch,
                yaw,
            ]
            .into_iter()
            .chain([0.0; 3]),
        );
        // The barometer's account of down is off from the truth by what the fixes' altitude is
        // off by where it is anchored, the receiver's slow error, and by the noise of the mean
        // pressure, σ/√N over the slope: 4 Pa/√101 is 0.038 m at the default origin.
        let pressures = f64::from(self.pressures);
        let mean_pressure = (settings.barometer / (pressures.sqrt() * slope)).powi(2);
        let (first_pressure, last_pressure) = self.pressure_span.unwrap_or_default();
        let anchor = PressureAnchor {
            pressure: self.pressure / pressures,
            down: anchored,
            slope,
            time: last_pressure - (last_pressure - first_pressure) / 3.0,
            variance: settings.gnss_vertical.powi(2) + mean_pressure,
        };
        // The filter's down is off from that account by the mean pressure's noise and the walk
        // since, which the account has and the start does not, and by the fixes' mean climb,
        // carried from the pressures' mean time.
        let walked = (settings.barometer_walk / slope).powi(2) * (time - anchor.time);
        let climbing = settings.gnss_velocity[2] * (time - pressure_time) / fixes.sqrt();
        let down = mean_pressure + walked + climbing * climbing;
        let covariance = self.covariance(&state, &field, down, since_middle, settings)?;
        Ok(Some(Start { filter: Filter::new(state, covariance)?, anchor }))
    }

    /// The covariance of the start `state`, J·E·Jᵀ, for E the variances of the errors it is made
    /// of and J how the state follows each. Down's error has the variance `down`. The attitude was
    /// carried over `turned` seconds by the gyroscope, bias and all: its error follows the bias's
    /// as −S·`turned`.
    fn covariance(
        &self,
        state: &State,
        field: &Vector3<f64>,
        down: f64,
        turned: f64,
        settings: &StartSettings,
    ) -> Result<Covariance, String> {
        let angles = state.fixed_rows::<3>(ANGLES).into_owned();
        let fix_velocity = rotation(&angles) * state.fixed_rows::<3>(VELOCITY);
        // The compass's heading less its yaw has −∂compass/∂roll and −∂compass/∂pitch in it.
        let compass = measurements::heading(state, field, settings.declination)?.jacobian;
        let (with_roll, with_pitch) = (-compass[(0, ROLL)], -compass[(0, PITCH)]);
        // How the angles follow the tilt's errors and the heading's own: the yaw is the compass's.
        #[rustfmt::skip]
        let angle_errors = Matrix3::new(
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            with_roll, with_pitch, 1.0,
        );
        let [roll_slope, pitch_slope, yaw_slope] = rotation_derivatives(&angles);
        let turning = Matrix3::from_columns(&[
            roll_slope.transpose() * fix_velocity,
            pitch_slope.transpose() * fix_velocity,
            yaw_slope.transpose() * fix_velocity,
        ]);
        let mut follows = Covariance::identity();
        follows.fixed_view_mut::<3, 3>(ANGLES, ANGLES).copy_from(&angle_errors);
        follows.fixed_view_mut::<3, 3>(VELOCITY, VELOCITY).copy_from(&rotation(&angles).transpose());
        follows.fixed_view_mut::<3, 3>(VELOCITY, ANGLES).copy_from(&(turning * angle_errors));
        let carry = -euler_rates(&angles) * turned;
        follows.fixed_view_mut::<3, 3>(ANGLES, GYRO_BIAS).copy_from(&carry);
        follows.fixed_view_mut::<3, 3>(VELOCITY, GYRO_BIAS).copy_from(&(turning * carry));
        let [north, east, vertical] = settings.gnss_velocity;
        let (position, tilt, bias) = (settings.gnss_position, settings.tilt, settings.bias);
        let deviations =
            [position, position, down.sqrt(), north, east, vertical, tilt, tilt, settings.heading, bias, bias, bias];
        let errors = Covariance::from_diagonal(&State::from(deviations.map(|deviation| deviation * deviation)));
        let covariance = follows * errors * follows.transpose();
        Ok((covariance + covariance.transpose()) * 0.5)
    }
}

/// The turn from the body's axes to the world's that takes the first of `body` to the first of
/// `world` exactly, and the second as near as it can: TRIAD. Each pair makes a triad of axes, the
/// first along the first vector and the second square to both, and the turn takes one triad to
/// the other. Two vectors along one line, or one of nothing, make no triad.
fn triad(body: (&Vector3<f64>, &Vector3<f64>), world: (&Vector3<f64>, &Vector3<f64>)) -> Result<Matrix3<f64>, String> {
    let axes = |(first, second): (&Vector3<f64>, &Vector3<f64>)| -> Result<Matrix3<f64>, String> {
        let across = first.cross(second);
        let length = across.norm();
        if length.is_nan() || length <= 1e-6 * first.norm() * second.norm() {
            return Err(format!("the field {second:?} is along the specific force {first:?}: they give no attitude"));
        }
        let along = first.normalize();
        let across = across.normalize();
        Ok(Matrix3::from_columns(&[along, across, along.cross(&across)]))
    };
    Ok(axes(world)? * axes(body)?.transpose())
}
