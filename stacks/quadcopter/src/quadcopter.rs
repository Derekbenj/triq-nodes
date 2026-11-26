//! A quadcopter as one kind: its body and the nodes that fly it, the settings each is given,
//! and how they are wired.
//!
//! ```text
//! planner ─mission─▶ manager ─trajectory─▶ follower ─command─▶ cascade ─wrench─▶ body
//!                       ▲ estimate            ▲ estimate          ▲ estimate        │
//!                       └─────────────────────┴───────────────────┴──── state ◀─────┘
//! ```
//!
//! Flown on its estimate, the same stack hears an estimator, which hears the body's sensors:
//!
//! ```text
//! planner ─mission─▶ manager ─trajectory─▶ follower ─command─▶ cascade ─wrench─▶ body ─mounts─▶ imu, gnss, baro, mag
//!                       ▲ estimate            ▲ estimate          ▲ estimate                         │ readings
//!                       └─────────────────────┴───────────────────┴──────── estimate ◀── estimator ◀──┘
//! ```
use crate::POOL;
use triq::{Error, Group, Placement};
use triq_algorithm_controllers::{CASCADE, CascadeSettings, FollowerSettings, TRAJECTORY_FOLLOWER};
use triq_algorithm_estimators::{GPS_HEIGHT, RoscopterSettings};
use triq_algorithm_path_managers::{MANAGER, RouteSettings};
use triq_algorithm_path_planners::{PLANNER, PlannerSettings};
use triq_algorithm_sensors::{
    BAROMETER, BarometerSettings, GNSS, GnssSettings, IMU, ImuSettings, MAGNETOMETER, MagnetometerSettings,
};
use triq_models::{Shape, multirotor};
use triq_physics_rapier::MULTIROTOR;

/// A multirotor body's settings: where it starts, its timeout and mounts, and its model's own.
pub type BodySettings = triq_physics_rapier::Settings<multirotor::Settings>;

/// The most characters triq gives the whole name of a node.
const NODE_NAME: usize = 32;

/// The most characters the name of a quadcopter of `kind` may have: triq's 32 for the whole name
/// of a node, less a dot and the name of the kind's longest node. A quadcopter called `alpha` is
/// the nodes `alpha.body`, `alpha.planner` and so on; for `quadcopter_truth` that is 23, as its
/// longest is `follower`, and for `quadcopter` 22, as its longest is `estimator`.
pub fn longest_name(kind: &Group) -> usize {
    let longest = kind.nodes.iter().map(|member| member.name.len()).max().unwrap_or(0);
    NODE_NAME.saturating_sub(longest + 1)
}

/// The settings a quadcopter's group gives each of its nodes. A node of a group takes what its
/// group gives it, not the settings of the request that made the group, so every quadcopter
/// starts with these, and a person changes them node by node.
///
/// The default is the reference quadcopter, standing on the ground at the world's origin, or
/// beside whatever stands there, with a planner that has no waypoints, so that it stands with its
/// rotors still until it is given a mission. Each node has its crate's own default, which fits the
/// others (see the README).
///
/// The body's model, `body.model`, is the one description of the airframe. What the follower and
/// the cascade repeat of it, they are given from it ([`Quadcopter::follower`],
/// [`Quadcopter::cascade`]): `follower` and `cascade` here hold their gains and limits, and the
/// vehicle's numbers in them are not read.
///
/// The sensors are those of a quadcopter flown on its estimate, each at its crate's default: on
/// the body's one mount, at its centre, with the seed 0. Its estimator's settings and its path
/// manager's heights are worked out from theirs ([`Quadcopter::estimator`],
/// [`Quadcopter::manager_on_estimate`]).
#[derive(Debug, Clone, PartialEq)]
pub struct Quadcopter {
    /// How many deviations of how far its estimate's height strays in a flight its path manager
    /// keeps clear of the ground by ([`Quadcopter::height_margin`]): more than 0, and 4 by
    /// default. A flight is more than three deviations off for one in 370, and more than four
    /// for one in 16 000.
    pub height_deviations: f64,
    /// Seconds: how long a flight that margin is for, from when the path manager learns where
    /// the body is. More than 0, 600 by default, and it may be infinite: the margin is then for
    /// a flight however long, and as large as it gets.
    pub flight_seconds: f64,
    pub body: BodySettings,
    pub planner: PlannerSettings,
    pub manager: RouteSettings,
    pub follower: FollowerSettings,
    pub cascade: CascadeSettings,
    pub imu: ImuSettings,
    pub gnss: GnssSettings,
    pub barometer: BarometerSettings,
    pub magnetometer: MagnetometerSettings,
}

impl Default for Quadcopter {
    fn default() -> Self {
        Self {
            height_deviations: 4.0,
            flight_seconds: 600.0,
            // It hangs where it starts until its stack first drives it: on the ground that changes
            // nothing, and put in the air it stays there until its stack takes its weight.
            body: BodySettings { hangs: true, ..BodySettings::default() },
            planner: PlannerSettings::default(),
            manager: RouteSettings::default(),
            follower: FollowerSettings::default(),
            cascade: CascadeSettings::default(),
            imu: ImuSettings::default(),
            gnss: GnssSettings::default(),
            barometer: BarometerSettings::default(),
            magnetometer: MagnetometerSettings::default(),
        }
    }
}

impl Quadcopter {
    /// A quadcopter whose stack hears how its body moves from the body itself: the truth.
    pub fn on_truth(&self) -> triq::Result<Group> {
        self.flown(Group::new(), "body/state")
    }

    /// A quadcopter whose stack hears how its body moves from an estimator, which hears an IMU, a
    /// satellite receiver, a barometer and a magnetometer on the body's mount. The estimator is
    /// the one that reads the receiver's altitude all the way, `estimator_gps_height`; ROScopter's
    /// own, `estimator_roscopter`, takes the same settings and may be put in its place. It is told
    /// what its sensors are ([`Quadcopter::estimator`]), and the path manager is told how high the
    /// body starts and keeps clear of the ground by how far the estimate's height may move from
    /// there ([`Quadcopter::manager_on_estimate`]).
    pub fn on_estimate(&self) -> triq::Result<Group> {
        let estimator = self.estimator().map_err(Error::Mismatch)?;
        let manager = self.manager_on_estimate().map_err(Error::Mismatch)?;
        let pool = || Placement::pool(POOL);
        let sensed = Group::new()
            .spawn(IMU, "imu", pool(), serde_json::to_value(self.imu)?)
            .spawn(GNSS, "gnss", pool(), serde_json::to_value(self.gnss)?)
            .spawn(BAROMETER, "baro", pool(), serde_json::to_value(self.barometer)?)
            .spawn(MAGNETOMETER, "mag", pool(), serde_json::to_value(self.magnetometer)?)
            .spawn(GPS_HEIGHT, "estimator", pool(), serde_json::to_value(&estimator)?)
            .connect("body/mounts", "imu/mounts")
            .connect("body/mounts", "gnss/mounts")
            .connect("body/mounts", "baro/mounts")
            .connect("body/mounts", "mag/mounts")
            .connect("imu/reading", "estimator/imu")
            .connect("gnss/reading", "estimator/gnss")
            .connect("baro/reading", "estimator/barometer")
            .connect("mag/reading", "estimator/magnetometer");
        Self { manager, ..self.clone() }.flown(sensed, "estimator/estimate")
    }

    /// The follower's settings, its vehicle numbers the airframe's: its mass, and the drag of its
    /// rotors, which the follower feeds forward. Fed nothing, it falls behind its trajectory by the
    /// drag over its position loop's gain, 0.56 m on a leg of 5 m at the default limits, and its
    /// integral learns it.
    pub fn follower(&self) -> FollowerSettings {
        let airframe = &self.body.model;
        FollowerSettings { mass: airframe.mass, induced_drag: airframe.induced_drag, ..self.follower.clone() }
    }

    /// The cascade's settings, its vehicle numbers the airframe's; or why it cannot fly this
    /// airframe. Its mass is the airframe's. Its torque about down is no more than the rotors'
    /// reaction makes of the least thrust it asks, `torque_constant`/`thrust_constant` newton metres
    /// for each newton: asked for more, the allocation raises the rotors' thrust to make it, and a
    /// vehicle told to turn climbs. About the front and the right its limits stay as they are
    /// given, since there the allocation is meant to raise the thrust. An airframe is not flown if
    /// its model refuses it, or if the most thrust the cascade asks, its weight times
    /// `max_throttle` over `equilibrium_throttle`, is more than its rotors make at their top speed.
    pub fn cascade(&self) -> Result<CascadeSettings, String> {
        let (airframe, cascade) = (&self.body.model, &self.cascade);
        multirotor::blueprint(airframe)?;
        let weight = airframe.mass * cascade.gravity;
        let asked = |throttle: f64| weight * throttle / cascade.equilibrium_throttle;
        let made = airframe.rotors.len() as f64 * airframe.thrust_constant * airframe.top_speed.powi(2);
        if asked(cascade.max_throttle) > made {
            return Err(format!(
                "the airframe weighs {weight:.1} N, of which the cascade asks up to {:.1} N, and its rotors make                  {made:.1} N at their top speed: it is too heavy for them",
                asked(cascade.max_throttle)
            ));
        }
        let reaction = airframe.torque_constant / airframe.thrust_constant;
        let [front, right, down] = cascade.max_torque;
        let max_torque = [front, right, down.min(reaction * asked(cascade.min_throttle))];
        Ok(CascadeSettings { mass: airframe.mass, max_torque, ..cascade.clone() })
    }

    /// The estimator's settings, worked out from its sensors', so that it is told what they are:
    /// where the world is on the earth and when, and how each of them errs. The rest are its own
    /// defaults. Sensors that do not agree on where the world is make none, as an estimator has one
    /// origin; nor does a receiver whose fixes come late, as the estimator refuses every fix that
    /// comes after the IMU reading after its time.
    pub fn estimator(&self) -> Result<RoscopterSettings, String> {
        let (imu, gnss, barometer, magnetometer) = (&self.imu, &self.gnss, &self.barometer, &self.magnetometer);
        let origin = gnss.origin;
        if barometer.origin != origin || magnetometer.origin != origin {
            return Err(format!(
                "the receiver's origin is {origin:?}, the barometer's {:?} and the magnetometer's {:?}: an \
                 estimator has one, and they must be the same",
                barometer.origin, magnetometer.origin
            ));
        }
        if gnss.latency != 0.0 {
            return Err(format!(
                "the receiver's latency is {} s: the estimator refuses a fix that comes after the IMU reading after \
                 its time, and it must be 0",
                gnss.latency
            ));
        }
        let settings = RoscopterSettings {
            origin,
            date: magnetometer.date,
            accelerometer_noise: imu.accelerometer_noise_density,
            gyroscope_noise: imu.gyroscope_noise_density,
            gyroscope_bias_walk: imu.gyroscope_bias_walk,
            // A bias drawn evenly from -r to r has a deviation of r/√3.
            accelerometer_bias_deviation: imu.accelerometer_bias_range / 3f64.sqrt(),
            bias_deviation: imu.gyroscope_bias_range / 3f64.sqrt(),
            gnss_horizontal_sigma: gnss.horizontal_sigma,
            gnss_vertical_sigma: gnss.vertical_sigma,
            gnss_error_time_constant: gnss.error_time_constant,
            // White noise of density N, read f times a second, is a deviation of N·√f a reading.
            gnss_velocity_noise: [gnss.velocity_noise_density * gnss.hz.sqrt(); 3],
            barometer_noise: barometer.noise_density * barometer.hz.sqrt(),
            barometer_bias_walk: barometer.bias_walk,
            // The magnetometer's error wanders over its time constant τ, far quicker than a heading
            // is followed, and is taken for the white noise it amounts to read at f: σ·√(2τ·f).
            magnetometer_noise: magnetometer.error_sigma
                * (2.0 * magnetometer.error_time_constant * magnetometer.hz).sqrt(),
            ..RoscopterSettings::default()
        };
        settings.check()?;
        Ok(settings)
    }

    /// How far the estimate's height may stray in a flight from what the path manager expects of
    /// it, in metres: `height_deviations` deviations of it `flight_seconds` on. An estimate's
    /// height is off by metres where a vehicle starts, as its receiver's altitude is. The path
    /// manager, told how high the body starts, takes that out, and lets go of it over the
    /// estimator's memory of it, as it says less of the height as time goes on. What is left is
    /// how far the height strays from that, by the barometer's walk and the receiver's wander,
    /// which the estimator weighs (`height_error_after` of its settings: 1.69 m ten minutes on at
    /// the defaults, and never more than the receiver's own 2.97 m).
    ///
    /// ROScopter's own estimator, put in the group's place, has its height from the barometer
    /// alone once it has started, which walks 2.33 m in ten minutes and does not come back: this
    /// margin is then less than three deviations, and its path manager should keep what it
    /// learned for good.
    pub fn height_margin(&self) -> Result<f64, String> {
        let more_than_zero = |name: &str, value: f64| match value > 0.0 {
            true => Ok(value),
            false => Err(format!("{name} is {value}: it must be a number more than zero")),
        };
        let deviations = more_than_zero("height_deviations", self.height_deviations)?;
        if !deviations.is_finite() {
            return Err(format!("height_deviations is {deviations}: it must be a number more than zero"));
        }
        let flight = more_than_zero("flight_seconds", self.flight_seconds)?;
        Ok(deviations * self.estimator()?.height_error_after(flight)?)
    }

    /// How high above the ground the body's centre is where it starts, in metres: where it is put,
    /// or, put lower than it rests on the ground, where it rests.
    pub fn start_height(&self) -> Result<f64, String> {
        let rests = match multirotor::blueprint(&self.body.model)?.shape {
            Shape::Box { half } => half.z,
            Shape::Ball { radius } | Shape::Capsule { radius, .. } => radius,
        };
        Ok(rests.max(-self.body.position[2]))
    }

    /// The path manager of a quadcopter flown on its estimate: this one's, told how high the body
    /// starts ([`Quadcopter::start_height`]), so that it measures heights from there, and for how
    /// long that is worth remembering, the estimator's `height_memory`; and with its least
    /// height, the height it takes off to and how far below the ground it lands to each raised by
    /// [`Quadcopter::height_margin`]. Its own are for a height known to a tenth of a metre.
    pub fn manager_on_estimate(&self) -> Result<RouteSettings, String> {
        let margin = self.height_margin()?;
        let RouteSettings { min_height, takeoff_height, landing_depth, .. } = self.manager;
        Ok(RouteSettings {
            min_height: min_height + margin,
            takeoff_height: takeoff_height + margin,
            landing_depth: landing_depth + margin,
            start_height: Some(self.start_height()?),
            // A barometer that does not walk holds the estimate where it was: nothing to let go of.
            start_memory: Some(self.estimator()?.height_memory()?).filter(|memory| memory.is_finite()),
            ..self.manager
        })
    }

    /// `others`, with the body and the stack that flies it, which hears how the body moves on
    /// `estimate`: the body's own `state`, or an output of `others` that estimates it. The follower
    /// and the cascade are given the airframe's numbers.
    fn flown(&self, others: Group, estimate: &str) -> triq::Result<Group> {
        let cascade = self.cascade().map_err(Error::Mismatch)?;
        let pool = || Placement::pool(POOL);
        // The world runs the body itself, on the program's own thread, and takes no placement for
        // it: a group asks for one, and this one is not used.
        let the_worlds = Placement::Dedicated;
        Ok(others
            .spawn(MULTIROTOR, "body", the_worlds, serde_json::to_value(&self.body)?)
            .spawn(PLANNER, "planner", pool(), serde_json::to_value(&self.planner)?)
            .spawn(MANAGER, "manager", pool(), serde_json::to_value(self.manager)?)
            .spawn(TRAJECTORY_FOLLOWER, "follower", pool(), serde_json::to_value(self.follower())?)
            .spawn(CASCADE, "cascade", pool(), serde_json::to_value(&cascade)?)
            .connect("planner/mission", "manager/mission")
            .connect(estimate, "manager/estimate")
            .connect("manager/trajectory", "follower/trajectory")
            .connect(estimate, "follower/estimate")
            .connect("follower/command", "cascade/command")
            .connect(estimate, "cascade/estimate")
            .connect("cascade/wrench", "body/wrench"))
    }
}
