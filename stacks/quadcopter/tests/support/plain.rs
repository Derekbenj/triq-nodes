//! A quadcopter and its stack as plain structs, stepped in one loop with no runtime and no clock:
//! what `tests/flights.rs` flies. Included with `#[path]`.
//!
//! The body is the reference multirotor of `triq-models`, `multirotor::step` on `rigid::step`,
//! standing on flat ground at down 0. The stack is the planner's `Plan`, the path manager's
//! `Route`, the trajectory follower and the cascade, each with the settings the group gives it,
//! `Quadcopter::default()`. Each step every node hears the body's motion as its estimate, as
//! `quadcopter_truth` wires them, and the wrench the cascade sends for it drives the body over
//! the next step, as a body of the world acts on what it heard last.
//!
//! On its estimate (`fly_on_estimate`), as `quadcopter` wires it, the body's mount is read by the
//! four sensors' plain structs, `Imu`, `Gnss`, `Barometer` and `Magnetometer`, which the
//! estimator, `Roscopter`, hears as its node does, and the stack hears the estimate, when there
//! is one, in the body's place.
// Each flight uses some of it: those on the truth, `fly`, and those on the estimate,
// `fly_on_estimate`.
#![allow(dead_code)]
use glam::{DMat3, DQuat, DVec3, EulerRot};
use triq_algorithm_controllers::{Cascade, Follower, Following, Follows};
use triq_algorithm_estimators::model::Down;
use triq_algorithm_estimators::{Answer, Roscopter, RoscopterSettings};
use triq_algorithm_path_managers::{Action, Route, RouteSettings};
use triq_algorithm_path_planners::{Plan, PlannerSettings, WaypointSettings};
use triq_algorithm_sensors::MagnetometerSettings;
use triq_algorithm_sensors::{Barometer, BarometerSettings, Gnss, GnssSettings, Imu, ImuSettings, Magnetometer};
use triq_message_types::{self as wire, ControlCommand, EstimatorStatus, Navigation, Trajectory};
use triq_models::earth::GRAVITY;
use triq_models::mount::{self, Mount};
use triq_models::multirotor::{self, Command, State};
use triq_models::{Actuation, Motion, rigid};
use triq_stack_quadcopter::Quadcopter;

/// How what is sent reaches whoever hears it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Delivery {
    /// Each node hears what the node before it sent for an estimate only after it has answered
    /// that estimate itself, and so answers each with what was sent for the one before. Over triq
    /// the body's state reaches the manager, the follower and the cascade at once, and each
    /// answers it at once: the follower with the trajectory worked out from the state before, and
    /// the cascade with the command worked out from the state before.
    pub nodes_a_step_late: bool,
    /// Every node hears the body's motion of the step before, with its time: as from an
    /// estimator a step behind the body.
    pub estimate_a_step_late: bool,
}

impl Delivery {
    /// Each node hears what it hears as soon as it is sent.
    pub const ON_TIME: Self = Self { nodes_a_step_late: false, estimate_a_step_late: false };
    /// Each node hears the others a step late, as over triq.
    pub const OVER_TRIQ: Self = Self { nodes_a_step_late: true, estimate_a_step_late: false };
}

/// A way of putting the stack together wrongly that every flight must catch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Fault {
    /// The wrench's thrust pushes the body down.
    Thrust,
    /// The wrench's torque about the body's front, right or down is the other way round.
    Torque(usize),
    /// The follower takes the trajectory's down for up.
    DownAsUp,
}

pub const FAULTS: [Fault; 5] = [Fault::Thrust, Fault::Torque(0), Fault::Torque(1), Fault::Torque(2), Fault::DownAsUp];

/// How a quadcopter on its estimate is flown: by sensors of which seed, with the estimate's
/// height forced off, and put together wrongly.
#[derive(Debug, Clone, Copy, Default)]
pub struct Sensing {
    /// Every sensor's seed, which a group gives as 0.
    pub seed: u64,
    /// Metres the estimate's height is forced to be off, up, with the path manager not told where
    /// its body starts: as the estimate of a flight that has moved this far since the manager
    /// learned where it stood. The receiver reads its altitude this much high and has no slow
    /// error of its own in it, and the barometer's bias does not walk; the estimator starts at the
    /// receiver's altitude and takes the receiver's slow error for nothing, and nothing it reads
    /// after says otherwise, so its height is off by this, and stays so. None leaves the errors
    /// as the seed has them, and the manager told where its body starts, as the group tells it.
    pub height_error: Option<f64>,
    pub mutation: Option<Mutation>,
    /// Its estimator is the other kind, `estimator_roscopter`, with the settings the group gives
    /// the one it has: as a person who changes one for the other with the triq tool makes it.
    pub roscopters: bool,
}

/// A way of putting a quadcopter on its estimate together wrongly that the flights must catch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Mutation {
    /// The stack hears the body's own state, as `quadcopter_truth`'s does.
    HearsTheTruth,
    /// The estimator has its own default origin, not its sensors'.
    EstimatorsOrigin,
    /// The estimator has its own default date, not its magnetometer's.
    EstimatorsDate,
    /// The path manager has the quadcopter's own heights, not raised by its margin.
    ManagersHeights,
    /// The path manager is not told where its body starts.
    UntoldStart,
}

/// What a person tells a quadcopter, as the README's commands do.
pub enum Told {
    /// `triq change <runtime>/<name>.planner '{"waypoints": [...]}'`.
    Mission(Vec<WaypointSettings>),
    /// `triq change <runtime>/<name>.manager '{"action": ...}'`.
    Action(Action),
}

/// One step of a flight: the body then, and what each node sent for the estimate it heard then.
pub struct Moment {
    pub time: f64,
    pub body: Motion,
    pub trajectory: Option<Trajectory>,
    pub navigation: Option<Navigation>,
    pub command: Option<ControlCommand>,
    pub wrench: Option<wire::Wrench>,
    /// How fast each rotor turned, in radians a second.
    pub rotors: Vec<f64>,
    /// What the stack heard as how the body moves, if it heard anything.
    pub estimate: Option<wire::Motion>,
    /// What the estimator said of itself, on an estimate.
    pub status: Option<EstimatorStatus>,
}

impl Moment {
    /// A step at which nothing was heard, and nothing sent.
    fn quiet(time: f64, body: Motion) -> Self {
        let rotors = Vec::new();
        Self {
            time,
            body,
            trajectory: None,
            navigation: None,
            command: None,
            wrench: None,
            rotors,
            estimate: None,
            status: None,
        }
    }
}

/// A flight: each of its moments, and when and how fast the body came down onto the ground.
pub struct Flight {
    pub moments: Vec<Moment>,
    /// The time and the speed of each touchdown, in metres a second.
    pub touchdowns: Vec<(f64, f64)>,
    /// What any node refused or said of itself, as it would report it as its error.
    pub refused: Vec<String>,
}

/// Fly a quadcopter of `Quadcopter::default()` for `seconds` with every node stepped at
/// `rate_hz`, told what `told` says as the flight goes: it is asked before each step, with the
/// flight so far and the time of the step.
pub fn fly(
    rate_hz: f64,
    delivery: Delivery,
    fault: Option<Fault>,
    seconds: f64,
    mut told: impl FnMut(&Flight, f64) -> Option<Told>,
) -> Flight {
    let quadcopter = Quadcopter::default();
    let dt = 1.0 / rate_hz;
    let mut body = Body::standing(&quadcopter, dt);
    let mut stack = Stack::new(&quadcopter, delivery, fault);
    let mut flight = Flight { moments: Vec::new(), touchdowns: Vec::new(), refused: Vec::new() };
    let steps = (seconds * rate_hz).round() as u64;
    let second = rate_hz.round() as u64;
    let mut before = None;
    for step in 0..steps {
        let time = step as f64 * dt;
        match told(&flight, time) {
            Some(Told::Mission(waypoints)) => stack.set_waypoints(waypoints),
            Some(Told::Action(action)) => stack.act(action),
            None => {}
        }
        // The planner sends its mission once a second.
        if step % second == 0 {
            stack.send_mission(&mut flight.refused);
        }
        let now = body.estimate(time);
        let estimate = if delivery.estimate_a_step_late { before.unwrap_or(now) } else { now };
        before = Some(now);
        let moment = stack.answer(&estimate, time, body.motion, &mut flight.refused);
        let (wrench, rotors) = (moment.wrench, body.state.speeds.clone());
        flight.moments.push(Moment { rotors, ..moment });
        if let Some(speed) = body.step(wrench) {
            flight.touchdowns.push((time + dt, speed));
        }
    }
    flight
}

/// Fly `quadcopter` on its estimate, as `quadcopter` puts it together, for `seconds` with the
/// world and the IMU at `rate_hz`, its sensors as `sensing` says, each node hearing the others as
/// `delivery` says, told what `told` says as the flight goes.
///
/// Every node has the settings the group gives it: the estimator's worked out from the sensors',
/// and the manager's heights raised by the margin. The stack hears the estimate the estimator
/// answers each IMU reading with, which is of the moment of the mounts it was read from, and
/// before it has found itself hears nothing.
pub fn fly_on_estimate(
    quadcopter: &Quadcopter,
    rate_hz: f64,
    delivery: Delivery,
    sensing: Sensing,
    seconds: f64,
    mut told: impl FnMut(&Flight, f64) -> Option<Told>,
) -> Flight {
    let dt = 1.0 / rate_hz;
    // The IMU reads at the world's rate, as `offer` has it.
    let mut flown = Quadcopter { imu: ImuSettings { hz: rate_hz, ..quadcopter.imu }, ..quadcopter.clone() };
    let mut estimator = flown.estimator().expect("the quadcopter's sensors make an estimator");
    flown.manager = flown.manager_on_estimate().expect("the quadcopter's sensors give a margin");
    // A height forced off is one the manager has not learned: it is told nothing of where its
    // body starts, and takes the estimate's height as it is.
    if sensing.height_error.is_some() {
        flown.manager.start_height = None;
    }
    let defaults = RoscopterSettings::default();
    match sensing.mutation {
        Some(Mutation::EstimatorsOrigin) => estimator.origin = defaults.origin,
        Some(Mutation::EstimatorsDate) => estimator.date = defaults.date,
        Some(Mutation::ManagersHeights) => flown.manager = quadcopter.manager,
        Some(Mutation::UntoldStart) => flown.manager.start_height = None,
        Some(Mutation::HearsTheTruth) | None => {}
    }
    let mut body = Body::standing(&flown, dt);
    let mut sensed = Sensed::new(&flown, estimator, sensing);
    let mut stack = Stack::new(&flown, delivery, None);
    let mut flight = Flight { moments: Vec::new(), touchdowns: Vec::new(), refused: Vec::new() };
    let steps = (seconds * rate_hz).round() as u64;
    let second = rate_hz.round() as u64;
    for step in 0..steps {
        let time = step as f64 * dt;
        match told(&flight, time) {
            Some(Told::Mission(waypoints)) => stack.set_waypoints(waypoints),
            Some(Told::Action(action)) => stack.act(action),
            None => {}
        }
        if step % second == 0 {
            stack.send_mission(&mut flight.refused);
        }
        let answer = sensed.read(&body.mounts(time), &mut flight.refused);
        let status = answer.as_ref().map(|answer| answer.status);
        let estimate = match sensing.mutation {
            Some(Mutation::HearsTheTruth) => Some(body.estimate(time)),
            _ => answer.and_then(|answer| answer.estimate),
        };
        let moment = match estimate {
            Some(estimate) => stack.answer(&estimate, time, body.motion, &mut flight.refused),
            None => Moment::quiet(time, body.motion),
        };
        let (wrench, rotors) = (moment.wrench, body.state.speeds.clone());
        flight.moments.push(Moment { rotors, status, ..moment });
        if let Some(speed) = body.step(wrench) {
            flight.touchdowns.push((time + dt, speed));
        }
    }
    flight
}

/// The reference multirotor, which starts still, with its rotors still, where its settings say:
/// on the ground, if they put it lower than it rests there.
struct Body {
    model: multirotor::Settings,
    state: State,
    motion: Motion,
    mass: f64,
    inertia: DMat3,
    /// Half its box's length, width and height.
    half: DVec3,
    /// The wrench it heard last, and the step it heard it at. It acts on it for fewer than
    /// `patience` steps after, as a body of the world does with its `timeout`.
    heard: Option<(wire::Wrench, u64)>,
    patience: u64,
    steps: u64,
    dt: f64,
    /// Where its sensors sit: as a body of the world has them, one at its centre if its settings
    /// give none.
    places: Vec<Mount>,
    /// How it moved at the start of its last step.
    before: Motion,
}

impl Body {
    fn standing(quadcopter: &Quadcopter, dt: f64) -> Self {
        let settings = &quadcopter.body;
        let model = settings.model.clone();
        let blueprint = multirotor::blueprint(&model).expect("the reference multirotor is a body");
        let half = DVec3::from_array(model.size) / 2.0;
        let [north, east, down] = settings.position;
        let attitude = DQuat::from_rotation_z(settings.yaw);
        let motion = Motion {
            position: DVec3::new(north, east, down.min(-half.z)),
            attitude,
            specific_force: attitude.inverse() * DVec3::new(0.0, 0.0, -GRAVITY),
            ..Motion::default()
        };
        Self {
            state: State::new(&model).expect("the reference multirotor has a state"),
            model,
            motion,
            mass: blueprint.mass,
            inertia: blueprint.inertia,
            half,
            heard: None,
            // As a body of the world counts its timeout: to the nearest step, and at least one.
            patience: ((settings.timeout / dt).round() as u64).max(1),
            steps: 0,
            dt,
            places: if settings.mounts.is_empty() { vec![Mount::default()] } else { settings.mounts.clone() },
            before: motion,
        }
    }

    /// How each of its mounts moves, at `time`, as a body of the world sends it: each place's
    /// motion, with the body's rates the turn it made over its last step over the step's time,
    /// and its spin-up the change of its rates over the step, both means over the step, as the
    /// world's are.
    fn mounts(&self, time: f64) -> wire::Mounts {
        let turned = (self.before.attitude.inverse() * self.motion.attitude).to_scaled_axis();
        let motion = Motion { rates: turned / self.dt, ..self.motion };
        let spin_up = (self.motion.rates - self.before.rates) / self.dt;
        let places = self.places.iter().map(|place| {
            let Motion { position, velocity, attitude, rates, specific_force } = mount::at(place, &motion, spin_up);
            wire::Motion {
                time,
                position: position.to_array(),
                velocity: velocity.to_array(),
                attitude: attitude.to_array(),
                rates: rates.to_array(),
                specific_force: specific_force.to_array(),
            }
        });
        wire::Mounts::new(&places.collect::<Vec<_>>())
    }

    fn estimate(&self, time: f64) -> wire::Motion {
        let Motion { position, velocity, attitude, rates, specific_force } = self.motion;
        wire::Motion {
            time,
            position: position.to_array(),
            velocity: velocity.to_array(),
            attitude: attitude.to_array(),
            rates: rates.to_array(),
            specific_force: specific_force.to_array(),
        }
    }

    /// One step on, its rotors driven by the wrench it heard lately, if any: the speed at which
    /// it came down onto the ground, if it did in this step.
    ///
    /// `rigid.rs` has no ground, so this is it: after the step, a body whose box would reach
    /// below down 0 is put on the ground as rapier's stiff contact leaves a box resting on it,
    /// level, facing as it did, its centre half its height up, and still. That stops a landing
    /// within the step, as the world's ground does, and holds the body there while its thrust is
    /// less than its weight. What it felt over that step is its change of velocity over the step,
    /// less gravity's, as a body of the world feels it: the ground stopping it. A box that comes
    /// down tilted is put flat at once, where rapier would tip it onto its face over a few steps.
    fn step(&mut self, wrench: Option<wire::Wrench>) -> Option<f64> {
        self.before = self.motion;
        if let Some(wrench) = wrench {
            self.heard = Some((wrench, self.steps));
        }
        let lately = self.heard.filter(|(_, heard)| self.steps - heard < self.patience);
        let wrench = lately.map(|(wrench, _)| triq_models::Wrench {
            force: DVec3::from_array(wrench.force),
            torque: DVec3::from_array(wrench.torque),
        });
        let command = Command { wrench, rotors: None };
        let Actuation::Wrench(made) = multirotor::step(&self.model, &mut self.state, &self.motion, &command, self.dt)
        else {
            unreachable!("a multirotor is pushed")
        };
        let next = rigid::step(self.mass, self.inertia, &self.motion, &made, GRAVITY * DVec3::Z, self.dt);
        self.steps += 1;
        let flying = !self.touches(&self.motion);
        if !self.touches(&next) {
            self.motion = next;
            return None;
        }
        let (yaw, _, _) = next.attitude.to_euler(EulerRot::ZYX);
        let attitude = DQuat::from_rotation_z(yaw);
        self.motion = Motion {
            position: DVec3::new(next.position.x, next.position.y, -self.half.z),
            velocity: DVec3::ZERO,
            attitude,
            rates: DVec3::ZERO,
            specific_force: attitude.inverse() * (-self.before.velocity / self.dt - GRAVITY * DVec3::Z),
        };
        flying.then_some(next.velocity.length())
    }

    /// Whether its box, moving as `motion` says, is on the ground or in it: its lowest corner is
    /// as far below its centre as its half sizes along the world's down add up to. Standing, it
    /// is exactly on it.
    fn touches(&self, motion: &Motion) -> bool {
        let reach = DMat3::from_quat(motion.attitude).row(2).abs().dot(self.half);
        motion.position.z + reach >= 0.0
    }
}

/// The planner, the manager, the follower and the cascade, the last two as their nodes follow
/// what they are told.
struct Stack {
    planner: Plan,
    /// The manager's settings, as it was last given them.
    manager: RouteSettings,
    route: Route,
    follower: Following<Follower>,
    cascade: Following<Cascade>,
    delivery: Delivery,
    /// What the manager and the follower sent for the last estimate, which over triq the nodes
    /// after them hear only once they have answered the next.
    sent: (Option<Trajectory>, Option<ControlCommand>),
    fault: Option<Fault>,
}

impl Stack {
    fn new(quadcopter: &Quadcopter, delivery: Delivery, fault: Option<Fault>) -> Self {
        let (follower, cascade) = (quadcopter.follower(), quadcopter.cascade().expect("the airframe is flown"));
        Self {
            planner: Plan::new(&quadcopter.planner).expect("the group's planner settings are a plan"),
            manager: quadcopter.manager,
            route: Route::new(quadcopter.manager).expect("the group's manager settings are a route"),
            follower: Following::new(
                Follower::new(follower.clone()).expect("the group's follower settings are a follower"),
                follower.timeout,
            ),
            cascade: Following::new(
                Cascade::new(cascade.clone()).expect("the group's cascade settings are a cascade"),
                cascade.timeout,
            ),
            delivery,
            sent: (None, None),
            fault,
        }
    }

    /// New waypoints for the planner, as `triq change` gives them: its one other setting, that the
    /// mission does not repeat, the group's, stays.
    fn set_waypoints(&mut self, waypoints: Vec<WaypointSettings>) {
        let settings = PlannerSettings { waypoints, ..PlannerSettings::default() };
        self.planner.set(&settings).expect("the waypoints told are a mission");
    }

    /// A new action for the manager, as `triq change` gives it: every other setting stays.
    fn act(&mut self, action: Action) {
        self.manager.action = action;
        self.route.set(self.manager).expect("the action can be done");
    }

    /// The planner's mission, as its node sends it, to the manager.
    fn send_mission(&mut self, refused: &mut Vec<String>) {
        if let Some((waypoints, mission)) = self.planner.mission()
            && let Err(refusal) = self.route.hear(waypoints, mission)
        {
            refused.push(format!("manager: {refusal}"));
        }
    }

    /// What each node sends for `estimate`, heard at `time`, when the body moves as `body` says.
    fn answer(&mut self, estimate: &wire::Motion, time: f64, body: Motion, refused: &mut Vec<String>) -> Moment {
        let (trajectory, navigation) = match self.route.step(estimate) {
            Ok(Some((trajectory, navigation))) => (Some(trajectory), Some(navigation)),
            Ok(None) => (None, None),
            Err(problem) => {
                refused.push(format!("manager: {problem}"));
                (None, None)
            }
        };
        let heard =
            if self.delivery.nodes_a_step_late { std::mem::replace(&mut self.sent.0, trajectory) } else { trajectory };
        if let Some(heard) = heard {
            self.follower.hear(self.fault.map_or(heard, |fault| fault.on_trajectory(heard)));
        }
        let command = answered("follower", &mut self.follower, estimate, refused);
        let heard =
            if self.delivery.nodes_a_step_late { std::mem::replace(&mut self.sent.1, command) } else { command };
        if let Some(heard) = heard {
            self.cascade.hear(heard);
        }
        let wrench = answered("cascade", &mut self.cascade, estimate, refused);
        let wrench = wrench.map(|wrench| self.fault.map_or(wrench, |fault| fault.on_wrench(wrench)));
        let (rotors, estimate) = (Vec::new(), Some(*estimate));
        Moment { time, body, trajectory, navigation, command, wrench, rotors, estimate, status: None }
    }
}

impl Fault {
    fn on_wrench(self, mut wrench: wire::Wrench) -> wire::Wrench {
        match self {
            Fault::Thrust => wrench.force[2] = -wrench.force[2],
            Fault::Torque(axis) => wrench.torque[axis] = -wrench.torque[axis],
            Fault::DownAsUp => {}
        }
        wrench
    }

    fn on_trajectory(self, mut trajectory: Trajectory) -> Trajectory {
        if self == Fault::DownAsUp {
            let Trajectory { position, velocity, acceleration, jerk, snap, .. } = &mut trajectory;
            for along in [position, velocity, acceleration, jerk, snap] {
                along[2] = -along[2];
            }
        }
        trajectory
    }
}

/// What the node `name` answers `estimate` with, as it does: what it says of itself, that what
/// it follows stopped coming, and why it refused the estimate, it reports as its error.
fn answered<A: Follows>(
    name: &str,
    following: &mut Following<A>,
    estimate: &wire::Motion,
    said: &mut Vec<String>,
) -> Option<A::Answer> {
    let answer = following.answer(estimate);
    said.extend(following.take_news().map(|news| format!("{name}: {news}")));
    answer.unwrap_or_else(|problem| {
        said.push(format!("{name}: {problem}"));
        None
    })
}

/// A body's sensors, on its mount at its centre, and the estimator that hears them.
struct Sensed {
    imu: Imu,
    gnss: Gnss,
    barometer: Barometer,
    magnetometer: Magnetometer,
    estimator: Roscopter,
    /// Metres the receiver's altitude is forced high, if it is.
    altitude_error: Option<f64>,
}

impl Sensed {
    /// The sensors `quadcopter` has, of the seed and heights `sensing` says, and an estimator of
    /// `estimator`'s settings.
    fn new(quadcopter: &Quadcopter, estimator: RoscopterSettings, sensing: Sensing) -> Self {
        let seed = sensing.seed;
        let mut gnss = GnssSettings { seed, ..quadcopter.gnss };
        let mut barometer = BarometerSettings { seed, ..quadcopter.barometer };
        if sensing.height_error.is_some() {
            (gnss.vertical_sigma, barometer.bias_walk) = (0.0, 0.0);
        }
        let magnetometer = MagnetometerSettings { seed, ..quadcopter.magnetometer };
        let down = if sensing.roscopters { Down::Barometer } else { Down::Both };
        Self {
            imu: Imu::new(ImuSettings { seed, ..quadcopter.imu }).expect("the IMU's settings are an IMU"),
            gnss: Gnss::new(gnss).expect("the receiver's settings are a receiver"),
            barometer: Barometer::new(barometer).expect("the barometer's settings are a barometer"),
            magnetometer: Magnetometer::new(magnetometer).expect("the magnetometer's settings are a magnetometer"),
            estimator: Roscopter::with_down(down, estimator).expect("the estimator's settings are an estimator"),
            altitude_error: sensing.height_error,
        }
    }

    /// What each sensor reads of `mounts`, heard by the estimator as its node hears them: every
    /// IMU reading first, then the others, and then it steps to the IMU's. Its answer, if an IMU
    /// reading was due; what a sensor refused and what the estimator said goes in `said`.
    fn read(&mut self, mounts: &wire::Mounts, said: &mut Vec<String>) -> Option<Answer> {
        let mut refused = |sensor: &str, problem: String| said.push(format!("{sensor}: {problem}"));
        let imu = self.imu.read(mounts).unwrap_or_else(|problem| {
            refused("imu", problem);
            None
        });
        if let Some(imu) = &imu {
            self.estimator.heard(imu);
        }
        for mut fix in self.gnss.read(mounts).unwrap_or_else(|problem| {
            refused("gnss", problem);
            Vec::new()
        }) {
            fix.altitude += self.altitude_error.unwrap_or(0.0);
            self.estimator.gnss(&fix);
        }
        match self.barometer.read(mounts) {
            Ok(pressure) => pressure.iter().for_each(|pressure| self.estimator.barometer(pressure)),
            Err(problem) => refused("baro", problem),
        }
        match self.magnetometer.read(mounts) {
            Ok(field) => field.iter().for_each(|field| self.estimator.magnetometer(field)),
            Err(problem) => refused("mag", problem),
        }
        match self.estimator.step(&imu?) {
            Ok(answer) => {
                let notes = answer.iter().flat_map(|answer| &answer.notes);
                said.extend(notes.map(|note| format!("estimator: {note}")));
                answer
            }
            Err(problem) => {
                said.push(format!("estimator: {problem}"));
                None
            }
        }
    }
}
