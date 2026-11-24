//! A quadcopter and its stack as plain structs, stepped in one loop with no runtime and no clock:
//! what `tests/flights.rs` flies. Included with `#[path]`.
//!
//! The body is the reference multirotor of `triq-models`, `multirotor::step` on `rigid::step`,
//! standing on flat ground at down 0. The stack is the planner's `Plan`, the path manager's
//! `Route`, the trajectory follower and the cascade, each with the settings the group gives it,
//! `Quadcopter::default()`. Each step every node hears the body's motion as its estimate, as
//! `quadcopter_truth` wires them, and the wrench the cascade sends for it drives the body over
//! the next step, as a body of the world acts on what it heard last.
use glam::{DMat3, DQuat, DVec3, EulerRot};
use triq_algorithm_controllers::{Cascade, Follower};
use triq_algorithm_path_managers::{Action, Route, RouteSettings};
use triq_algorithm_path_planners::{Plan, PlannerSettings, WaypointSettings};
use triq_message_types::{self as wire, ControlCommand, Navigation, Trajectory};
use triq_models::earth::GRAVITY;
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

/// What a person tells a quadcopter, as the README's commands do.
pub enum Told {
    /// `triq set <runtime>/<name>.planner '{"waypoints": [...]}'`.
    Mission(Vec<WaypointSettings>),
    /// `triq set <runtime>/<name>.manager '{"action": ...}'`.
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
}

/// A flight: each of its moments, and when and how fast the body came down onto the ground.
pub struct Flight {
    pub moments: Vec<Moment>,
    /// The time and the speed of each touchdown, in metres a second.
    pub touchdowns: Vec<(f64, f64)>,
    /// What any node refused, as it would report it.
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
        }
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
    /// less than its weight. A box that comes down tilted is put flat at once, where rapier would
    /// tip it onto its face over a few steps.
    fn step(&mut self, wrench: Option<wire::Wrench>) -> Option<f64> {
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
            specific_force: attitude.inverse() * DVec3::new(0.0, 0.0, -GRAVITY),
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

/// The planner, the manager, the follower and the cascade.
struct Stack {
    planner: Plan,
    route: Route,
    follower: Follower,
    trajectory: Following<Trajectory>,
    cascade: Cascade,
    command: Following<ControlCommand>,
    delivery: Delivery,
    /// What the manager and the follower sent for the last estimate, which over triq the nodes
    /// after them hear only once they have answered the next.
    sent: (Option<Trajectory>, Option<ControlCommand>),
    fault: Option<Fault>,
}

impl Stack {
    fn new(quadcopter: &Quadcopter, delivery: Delivery, fault: Option<Fault>) -> Self {
        let (follower, cascade) = (quadcopter.follower.clone(), quadcopter.cascade.clone());
        Self {
            planner: Plan::new(&quadcopter.planner).expect("the group's planner settings are a plan"),
            route: Route::new(quadcopter.manager).expect("the group's manager settings are a route"),
            trajectory: Following::new(follower.timeout),
            follower: Follower::new(follower).expect("the group's follower settings are a follower"),
            command: Following::new(cascade.timeout),
            cascade: Cascade::new(cascade).expect("the group's cascade settings are a cascade"),
            delivery,
            sent: (None, None),
            fault,
        }
    }

    /// New waypoints for the planner: the whole of its settings, as `triq set` gives them.
    fn set_waypoints(&mut self, waypoints: Vec<WaypointSettings>) {
        let settings = PlannerSettings { waypoints, ..PlannerSettings::default() };
        self.planner.set(&settings).expect("the waypoints told are a mission");
    }

    /// A new action for the manager: the whole of its settings, as `triq set` gives them, so
    /// that every other setting is its default again.
    fn act(&mut self, action: Action) {
        self.route.set(RouteSettings { action, ..RouteSettings::default() }).expect("the action can be done");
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
            self.trajectory.hear(self.fault.map_or(heard, |fault| fault.on_trajectory(heard)));
        }
        let follower = &mut self.follower;
        let command = self.trajectory.answer(estimate.time, follower, Follower::reset, |follower, dt, trajectory| {
            follower.step(estimate, &trajectory, dt)
        });
        let command = command.unwrap_or_else(|problem| {
            refused.push(format!("follower: {problem}"));
            None
        });
        let heard =
            if self.delivery.nodes_a_step_late { std::mem::replace(&mut self.sent.1, command) } else { command };
        if let Some(heard) = heard {
            self.command.hear(heard);
        }
        let cascade = &mut self.cascade;
        let wrench = self.command.answer(estimate.time, cascade, Cascade::reset, |cascade, dt, command| {
            cascade.step(estimate, &command, dt)
        });
        let wrench = wrench.unwrap_or_else(|problem| {
            refused.push(format!("cascade: {problem}"));
            None
        });
        let wrench = wrench.map(|wrench| self.fault.map_or(wrench, |fault| fault.on_wrench(wrench)));
        Moment { time, body, trajectory, navigation, command, wrench, rotors: Vec::new() }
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

/// What the follower's and the cascade's nodes do with the times of the estimates they hear, as
/// `triq-algorithm-controllers`' `following.rs` does it, which that crate keeps to itself. Each
/// answers an estimate with `dt` from the last it answered, following the newest of what it was
/// told until that is `timeout` seconds old in the estimates' time, counted from the first
/// estimate after it came; 0 follows it until something newer comes. The first estimate, one
/// after a gap of more than 0.1 s or going back, and one with nothing to follow start its loops
/// again and are not answered; one of the same time as the last is passed over.
struct Following<T> {
    timeout: f64,
    /// The newest it was told, and the time of the first estimate after it came.
    told: Option<(T, Option<f64>)>,
    /// The time of the estimate it last answered, or started again at.
    last: Option<f64>,
}

impl<T: Copy> Following<T> {
    fn new(timeout: f64) -> Self {
        Self { timeout, told: None, last: None }
    }

    fn hear(&mut self, told: T) {
        self.told = Some((told, None));
    }

    fn answer<A, O>(
        &mut self,
        time: f64,
        loops: &mut A,
        reset: impl FnOnce(&mut A),
        step: impl FnOnce(&mut A, f64, T) -> Result<O, String>,
    ) -> Result<Option<O>, String> {
        if self.last == Some(time) {
            return Ok(None);
        }
        let dt = self.last.map(|last| time - last).filter(|dt| *dt > 0.0 && *dt <= 0.1);
        let fresh = self.told.as_mut().and_then(|(told, since)| {
            let age = time - *since.get_or_insert(time);
            (self.timeout == 0.0 || (0.0..=self.timeout).contains(&age)).then_some(*told)
        });
        if fresh.is_none() {
            self.told = None;
        }
        match (dt, fresh) {
            (Some(dt), Some(told)) => {
                let answer = step(loops, dt, told)?;
                self.last = Some(time);
                Ok(Some(answer))
            }
            _ => {
                reset(loops);
                self.last = Some(time);
                Ok(None)
            }
        }
    }
}
