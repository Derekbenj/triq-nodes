//! What an estimator reports: its estimate as a `Motion`, the message a body sends as its truth,
//! and its status, with how unsure it is of the estimate against the truth.
//!
//! A receiver's error is not white: it wanders slowly, over minutes, and a barometer's bias walks.
//! The filter has no state for either, and cannot know where the vehicle is better than they do.
//! So it estimates the vehicle's motion as its receiver and its barometer see it: its covariance
//! is of its error against their own accounts of where the vehicle is, and its noises are what
//! makes one reading differ from the next. What it reports adds what those accounts are
//! themselves off by, which does not depend on the filter's error, so that the variances add.
use crate::filter::Filter;
use crate::measurements::PressureAnchor;
use crate::model::{ANGLES, GYRO_BIAS, PITCH, ROLL, Reported, VEHICLE, VELOCITY, YAW, rotation};
use crate::readings::Refused;
use nalgebra::{UnitQuaternion, Vector3};
use triq_message_types::{EstimatorStatus, Imu, Motion};
use triq_models::earth::Origin;

/// How far the receiver's and the barometer's own accounts of where the vehicle is are from the
/// truth.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Accounts<'a> {
    /// The variance of the receiver's slow error on north, and on east, in m². It is steady: the
    /// same at any time.
    pub horizontal: f64,
    /// Where the barometer was anchored, and how fast its bias walks, in Pa per √s, where down is
    /// the barometer's account. None where down is the truth, with the barometer's error a state.
    pub barometers: Option<(&'a PressureAnchor, f64)>,
}

impl Accounts<'_> {
    /// The covariance of the estimate's error against the truth at `time`: the filter's own, and
    /// the accounts' variances on north, east and down.
    ///
    /// At the start the filter's error in down and the barometer's account share the noise of the
    /// mean pressure it was anchored at, and the walk since, which cancel in the estimate's error
    /// against the truth: this counts them twice, 0.01 m² at the defaults against the account's
    /// 8.8 m², until the pressures that follow have taken them out of the filter's error.
    pub fn covariance(&self, filter: &Filter, time: f64) -> Reported {
        let mut covariance = filter.covariance().fixed_view::<VEHICLE, VEHICLE>(0, 0).into_owned();
        covariance[(0, 0)] += self.horizontal;
        covariance[(1, 1)] += self.horizontal;
        if let Some((anchor, walk)) = self.barometers {
            covariance[(2, 2)] += anchor.down_variance(walk, time);
        }
        covariance
    }
}

/// The estimate at the IMU reading `imu`: position from the world's origin, velocity along the
/// world's axes, the attitude as an x, y, z, w quaternion, the rates the gyroscope's less the
/// bias the filter has found, and the specific force the accelerometer's.
pub fn motion(filter: &Filter, imu: &Imu) -> Motion {
    let state = filter.state();
    let angles = state.fixed_rows::<3>(ANGLES).into_owned();
    let bias = state.fixed_rows::<3>(GYRO_BIAS).into_owned();
    let velocity = rotation(&angles) * state.fixed_rows::<3>(VELOCITY);
    let attitude = UnitQuaternion::from_euler_angles(state[ROLL], state[PITCH], state[YAW]);
    Motion {
        time: imu.time,
        position: [state[0], state[1], state[2]],
        velocity: velocity.into(),
        attitude: [attitude.i, attitude.j, attitude.k, attitude.w],
        rates: (Vector3::from(imu.angular_rate) - bias).into(),
        specific_force: imu.acceleration,
    }
}

/// The status that goes with the IMU reading of `time`, with the filter, and the covariance of its
/// estimate against the truth, once it has found itself. Until then it is `located: false`, its
/// gyroscope bias zero, and its variances infinite: it knows nothing of the state yet.
pub fn status(time: f64, origin: &Origin, refused: &Refused, located: Option<(&Filter, &Reported)>) -> EstimatorStatus {
    let Origin { latitude, longitude, altitude } = *origin;
    let mut status = EstimatorStatus {
        time,
        gyro_bias: [0.0; 3],
        origin: [latitude, longitude, altitude],
        variance: [f64::INFINITY; 12],
        rejected_gnss: refused.gnss,
        rejected_barometer: refused.barometer,
        rejected_magnetometer: refused.magnetometer,
        located: false,
    };
    if let Some((filter, covariance)) = located {
        status.gyro_bias = filter.state().fixed_rows::<3>(GYRO_BIAS).into_owned().into();
        status.variance = covariance.diagonal().into();
        status.located = true;
    }
    status
}
