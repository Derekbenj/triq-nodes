//! How an estimator finds itself: what it gathers while it starts, and the filter and the
//! barometer's anchor it starts from.
//!
//! The vehicle may be moving when it starts. Where it is and how it moves come from the newest
//! fix, carried to the start's time by the fix's velocity; its tilt from the mean specific force,
//! which is right only if it is not accelerating; its heading from the mean field levelled with
//! that tilt; and its gyroscope's bias is taken to be zero, since a gyroscope's mean reading is its
//! bias only if the vehicle is not turning. What no sensor says, the tilt's and the heading's own
//! error and the bias, has a deviation of its own; what a sensor says has its sensor's.
use crate::filter::Filter;
use crate::measurements::{self, PressureAnchor};
use crate::model::{ANGLES, Covariance, ImuReading, PITCH, ROLL, State, VELOCITY, rotation, rotation_derivatives};
use crate::readings::Reading;
use nalgebra::{Matrix3, Vector3};
use triq_models::earth::{self, Origin, Place};

/// What a start needs, and how far what it starts from may be from the truth.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StartSettings<'a> {
    pub origin: &'a Origin,
    /// How many pressures it averages, at least.
    pub pressure_readings: u32,
    /// Radians, positive east of north.
    pub declination: f64,
    /// The deviation of a fix's north and east, and of its altitude, in metres.
    pub gnss_position: f64,
    pub gnss_altitude: f64,
    /// The deviation of a fix's velocity north, east and down, in m/s.
    pub gnss_velocity: [f64; 3],
    /// The deviation of a pressure, in pascals.
    pub barometer: f64,
    /// The deviation of the roll and of the pitch the accelerometer gives, in radians.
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

/// What an estimator gathers while it starts: the means of the IMU's, the barometer's and the
/// magnetometer's readings and of the fixes' altitudes, and the newest fix.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Starting {
    readings: u32,
    specific_force: Vector3<f64>,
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
    fields: u32,
    field: Vector3<f64>,
}

impl Starting {
    pub fn imu(&mut self, reading: &ImuReading) {
        self.readings += 1;
        self.specific_force += reading.specific_force;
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
                self.newest = Some(Fix { time: fix.time, north: position.x, east: position.y, velocity });
                self.fresh = true;
            }
            Reading::Barometer(barometer) => {
                self.pressures += 1;
                self.pressure += barometer.pressure;
                self.pressure_times += barometer.time;
            }
            Reading::Magnetometer(magnetometer) => {
                self.fields += 1;
                self.field += Vector3::from(magnetometer.field);
            }
        }
        Ok(())
    }

    /// The start at the IMU reading of `time`, once there are an IMU reading, a field, enough
    /// pressures and a fix since the last IMU reading. When there are, but they make no start,
    /// why not: a field with nothing level gives no heading, and a pitch past the filter's limit
    /// no filter.
    ///
    /// - North and east are the newest fix's, carried to `time` by its velocity.
    /// - The barometer is anchored at its mean pressure, at the down of the fixes' mean altitude
    ///   carried by their mean velocity down to the pressures' mean time, with the standard air's
    ///   slope there. Down is that, carried on to `time`. A steady climb is carried right; a
    ///   vehicle still is carried by the mean of its fixes' noise.
    /// - The velocity is the fix's, turned into the body's axes.
    /// - Roll and pitch are those that turn gravity into the mean specific force, the yaw is the
    ///   compass's from the mean field with them, and the bias is zero.
    ///
    /// Its covariance is that of the start's errors: each thing it was made from with its own
    /// deviation (north, east, down, the fix's velocity, the tilt, the heading's own error and
    /// the bias), carried through how the start is made of them. So the yaw's error goes with the
    /// tilt's, as the compass's slope in the tilt says, and the body's velocity's with the
    /// attitude's, as turning the fix's velocity says.
    pub fn found(&mut self, time: f64, settings: &StartSettings) -> Result<Option<Start>, String> {
        let fresh = std::mem::take(&mut self.fresh);
        let ready = self.readings > 0 && self.fields > 0 && fresh;
        let Some(fix) = self.newest.filter(|_| ready && self.pressures >= settings.pressure_readings) else {
            return Ok(None);
        };
        let force = self.specific_force / f64::from(self.readings);
        // Not accelerating, the accelerometer reads g·(sin θ, −sin φ cos θ, −cos φ cos θ).
        let roll = (-force.y).atan2(-force.z);
        let pitch = force.x.atan2(force.y.hypot(force.z));
        let field = self.field / f64::from(self.fields);
        let yaw = measurements::compass(&field, roll, pitch, settings.declination)?;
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
        let covariance = self.covariance(&state, &field, time - fixes_time, settings)?;
        // The anchor's down is the start's, and its pressure the mean of so many noisy ones.
        let pressures = f64::from(self.pressures);
        let pressure_down = settings.barometer / (pressures.sqrt() * slope.abs());
        let down_variance = covariance[(2, 2)] + pressure_down * pressure_down;
        let filter = Filter::new(state, covariance)?;
        let anchor = PressureAnchor { pressure: self.pressure / pressures, down: anchored, slope, down_variance };
        Ok(Some(Start { filter, anchor }))
    }

    /// The covariance of the start `state`, J·E·Jᵀ, for E the variances of the errors it is made
    /// of and J how the state follows each. Down's error is the fixes' mean altitude's and their
    /// mean climb's carried over `carried` seconds: each fix's deviation over √n.
    fn covariance(
        &self,
        state: &State,
        field: &Vector3<f64>,
        carried: f64,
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
        let [north, east, vertical] = settings.gnss_velocity;
        let down = settings.gnss_altitude.hypot(vertical * carried) / f64::from(self.fixes).sqrt();
        let (position, tilt, bias) = (settings.gnss_position, settings.tilt, settings.bias);
        let deviations =
            [position, position, down, north, east, vertical, tilt, tilt, settings.heading, bias, bias, bias];
        let errors = Covariance::from_diagonal(&State::from(deviations.map(|deviation| deviation * deviation)));
        let covariance = follows * errors * follows.transpose();
        Ok((covariance + covariance.transpose()) * 0.5)
    }
}
