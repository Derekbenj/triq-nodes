//! A world of rigid bodies stepped by rapier, and nothing else: no triq, and no model.
//!
//! rapier runs in the world's own axes, north, east and down, so nothing is converted: gravity
//! is `(0, 0, +g)`, and the ground is everything below down = 0. A body is made from a model's
//! `Blueprint`, pushed by a model's `Actuation`, and read back as a model's `Motion`.
use glam::{DQuat, DVec3, DVec4, EulerRot};
use rapier3d_f64::math::Pose;
use rapier3d_f64::parry::query::intersection_test;
use rapier3d_f64::prelude::{
    CoefficientCombineRule, ColliderBuilder, ColliderHandle, LockedAxes, MassProperties, PhysicsWorld,
    RigidBodyBuilder, RigidBodyHandle, RigidBodyType, SharedShape, SpringCoefficients,
};
use std::collections::BTreeMap;
use std::f64::consts::TAU;
use triq_models::mount::{self, Mount};
use triq_models::{Actuation, Blueprint, Freedom, Motion, Shape, Wrench};

/// How hard gravity pulls, in metres per second squared, along down: the earth's of every world
/// here, which a model that balances a body against its weight is told as well.
pub use triq_models::earth::GRAVITY;

/// Rigid bodies on flat ground, stepped a fixed time at a time.
pub struct World {
    rapier: PhysicsWorld,
    bodies: BTreeMap<Handle, Body>,
    /// The handle the next body is given.
    next: u64,
    steps: u64,
    dt: f64,
}

/// One body of a world.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Handle(u64);

/// Where a body starts, and how it moves there. At the start it does not turn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Start {
    /// From the world's origin, along the world's axes.
    pub position: DVec3,
    /// Turns its own axes into the world's.
    pub attitude: DQuat,
    /// Along the world's axes.
    pub velocity: DVec3,
}

impl Start {
    /// At `position`, level, facing `yaw` radians to the right of north, and going forward at
    /// `speed` metres a second.
    pub fn level(position: DVec3, yaw: f64, speed: f64) -> Self {
        let attitude = DQuat::from_rotation_z(yaw);
        Self { position, attitude, velocity: attitude * DVec3::new(speed, 0.0, 0.0) }
    }

    /// This start with its attitude made a unit quaternion, if it is all numbers and its attitude
    /// is a turn: a quaternion longer than nothing and shorter than infinity. Its parts are first
    /// divided by the largest of them, so that a length whose square is more or less than a
    /// number can hold is still a turn.
    fn checked(self) -> Option<Self> {
        let parts = DVec4::from(self.attitude);
        let attitude = DQuat::from_vec4((parts / parts.abs().max_element()).try_normalize()?);
        (self.position.is_finite() && self.velocity.is_finite()).then_some(Self { attitude, ..self })
    }

    /// This start as a body held to the ground takes it: level, facing the same way, and with no
    /// velocity down.
    fn on_the_ground(self) -> Self {
        let (yaw, ..) = self.attitude.to_euler(EulerRot::ZYX);
        Self { attitude: DQuat::from_rotation_z(yaw), velocity: self.velocity.with_z(0.0), ..self }
    }
}

impl Default for Start {
    /// At the world's origin, level, facing north and still.
    fn default() -> Self {
        Self::level(DVec3::ZERO, 0.0, 0.0)
    }
}

/// What the world keeps of a body beside what rapier keeps.
struct Body {
    rapier: RigidBodyHandle,
    collider: ColliderHandle,
    freedom: Freedom,
    /// How large its collider is, see [`size`]: how far it moves to start out of another.
    size: f64,
    paused: bool,
    /// Gravity does not pull it; and how much of gravity pulls it when it does.
    hung: bool,
    weighs: f64,
    /// Its velocity, its attitude and its turning, along and about the world's axes, when the
    /// last step ended or it was last put somewhere: what the next step's change is from.
    velocity: DVec3,
    attitude: DQuat,
    turning: DVec3,
    /// What the last step made of that change, along and about its own axes: its rates and what
    /// it felt, as means over the step, and how fast its turning grew.
    rates: DVec3,
    specific_force: DVec3,
    angular_acceleration: DVec3,
}

impl World {
    /// An empty world that steps `dt` seconds at a time.
    pub fn new(dt: f64) -> Self {
        let mut rapier = PhysicsWorld { gravity: DVec3::new(0.0, 0.0, GRAVITY), ..Default::default() };
        rapier.integration_parameters.dt = dt;
        // rapier's contacts are soft, as games like them: a box dropped 5 cm onto the ground sinks
        // 0.22 mm into it, and a quarter of a second after it was dropped is still 3 mm/s² from
        // feeling one g. Stiff, it rests on the ground and feels one g to 1e-12.
        let stiff = SpringCoefficients::new(1e6, 1.0);
        rapier.integration_parameters.contact_softness = stiff;
        rapier.integration_parameters.static_contact_softness = stiff;
        // rapier makes one pass over the contacts in each of its substeps. Then a box resting on
        // another box feels several m/s² from one g; with four, as little as one on the ground.
        rapier.integration_parameters.num_internal_pgs_iterations = 4;
        // rapier would hold every body to 400 m/s without saying so, and what it feels with it.
        rapier.integration_parameters.normalized_max_linear_velocity = f64::MAX;
        // The ground's friction is 1, and frictions multiply: against the ground, a body has its own.
        let ground = ColliderBuilder::new(SharedShape::halfspace(DVec3::NEG_Z))
            .friction(1.0)
            .friction_combine_rule(CoefficientCombineRule::Multiply);
        rapier.insert_collider(ground, None);
        Self { rapier, bodies: BTreeMap::new(), next: 0, steps: 0, dt }
    }

    /// Seconds a step.
    pub fn dt(&self) -> f64 {
        self.dt
    }

    /// How many steps it has taken.
    pub fn steps(&self) -> u64 {
        self.steps
    }

    /// Seconds since it started: its steps times its step, exactly.
    pub fn time(&self) -> f64 {
        self.steps as f64 * self.dt
    }

    /// Put a body of `blueprint`, which passes its check, in the world at `start`, or as near it as
    /// it may be (see [`World::place`]). A start that is not a number is the default one, at the
    /// origin and still.
    pub fn add(&mut self, blueprint: &Blueprint, start: Start) -> Handle {
        let (rapier, collider) = self.insert(blueprint);
        let handle = Handle(self.next);
        self.next += 1;
        let body = Body {
            rapier,
            collider,
            freedom: blueprint.freedom,
            size: size(&blueprint.shape),
            paused: false,
            hung: false,
            weighs: gravity_scale(blueprint),
            velocity: DVec3::ZERO,
            attitude: DQuat::IDENTITY,
            turning: DVec3::ZERO,
            rates: DVec3::ZERO,
            specific_force: DVec3::ZERO,
            angular_acceleration: DVec3::ZERO,
        };
        self.bodies.insert(handle, body);
        self.put(handle, start.checked().unwrap_or_default());
        handle
    }

    /// Put a body at `start`, moving as it says, with nothing pushing it: a new start. How it
    /// turns and what it feels over its next step are from there, not from how it moved before;
    /// until then it has no step behind it, and says it turns at nothing and feels nothing.
    ///
    /// It starts as near `start` as it may. A body held to the ground starts on it, level and
    /// facing the start's way, with none of the start's velocity down; one that collides with the
    /// ground does not start in it: asked to, it starts resting on it. One whose velocity is
    /// imposed goes through the ground, and starts wherever it is asked. Then, if it would start
    /// inside another body, it moves east by its own size, as many times as it takes to touch
    /// none. A start that is not a number, or whose attitude is no turn, is not taken: the body
    /// stays as it is.
    pub fn place(&mut self, body: Handle, start: Start) {
        if let Some(start) = start.checked() {
            self.put(body, start);
        }
    }

    /// Put a body at `start`, which is checked, as [`World::place`] says.
    fn put(&mut self, body: Handle, start: Start) {
        let Some(kept) = self.bodies.get(&body) else { return };
        let start = if kept.freedom == Freedom::Planar { start.on_the_ground() } else { start };
        let mut pose = self.seated(kept, Pose::from_parts(start.position, start.attitude));
        // Each move is its size east, and only so many bodies are in the way, so it comes to a
        // place that touches none, unless a move stops moving it: so far east that its size is
        // lost to rounding, or a size of nothing, which no checked blueprint has. Then it stays.
        let size = kept.size;
        while self.inside_another(body, &pose) {
            let east = pose.translation.y + size;
            if east <= pose.translation.y {
                break;
            }
            pose.translation.y = east;
        }
        let Some(kept) = self.bodies.get_mut(&body) else { return };
        let rigid = &mut self.rapier.bodies[kept.rapier];
        rigid.set_position(pose, true);
        rigid.set_linvel(start.velocity, true);
        rigid.set_angvel(DVec3::ZERO, true);
        rigid.reset_forces(true);
        rigid.reset_torques(true);
        (kept.velocity, kept.attitude, kept.turning) = (start.velocity, pose.rotation, DVec3::ZERO);
        (kept.rates, kept.specific_force, kept.angular_acceleration) = (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO);
    }

    /// Make a body anew from `blueprint`, where it is and moving as it is. It is seated as a new
    /// start is: a body held to the ground is put on it, and one that would now be in it is lifted
    /// out to rest on it. rapier's own body is changed rather than made again, so that what its
    /// contacts have worked out is kept: made again, a box resting on the ground made heavier
    /// felt 0.3 m/s² from one g for a step.
    pub fn remake(&mut self, body: Handle, blueprint: &Blueprint) {
        let Some(kept) = self.bodies.get_mut(&body) else { return };
        (kept.freedom, kept.size) = (blueprint.freedom, size(&blueprint.shape));
        let rigid = &mut self.rapier.bodies[kept.rapier];
        rigid.set_body_type(body_type(blueprint.freedom), true);
        rigid.set_locked_axes(locks(blueprint.freedom), true);
        rigid.set_additional_mass_properties(mass(blueprint), true);
        kept.weighs = gravity_scale(blueprint);
        rigid.set_gravity_scale(if kept.hung { 0.0 } else { kept.weighs }, true);
        let collider = &mut self.rapier.colliders[kept.collider];
        collider.set_shape(shape(&blueprint.shape));
        collider.set_friction(blueprint.friction);
        let Some(kept) = self.bodies.get(&body) else { return };
        let pose = self.seated(kept, *self.rapier.bodies[kept.rapier].position());
        self.rapier.bodies[kept.rapier].set_position(pose, true);
    }

    /// Hold a body where it is, or let it go on. Held, it keeps its place and its velocity,
    /// nothing pushes it, and nothing touches it.
    pub fn pause(&mut self, body: Handle, paused: bool) {
        let Some(kept) = self.bodies.get_mut(&body) else { return };
        kept.paused = paused;
        self.rapier.bodies[kept.rapier].set_enabled(!paused);
    }

    /// Hang a body where it is, or let it go: hung, gravity does not pull it, and everything else
    /// is as it was. It still feels what it would standing there, as what a body feels is its
    /// change of velocity less gravity's, whether gravity pulls it or not.
    pub fn hang(&mut self, body: Handle, hung: bool) {
        let Some(kept) = self.bodies.get_mut(&body) else { return };
        kept.hung = hung;
        self.rapier.bodies[kept.rapier].set_gravity_scale(if hung { 0.0 } else { kept.weighs }, true);
    }

    /// Take a body out of the world.
    pub fn remove(&mut self, body: Handle) {
        if let Some(kept) = self.bodies.remove(&body) {
            self.rapier.remove_body(kept.rapier);
        }
    }

    /// Push a body over the next step as its model asks. A push with any part that is not a
    /// number, or that is too large for one once it is turned into the world's axes, is not
    /// made. A paused body is not pushed.
    pub fn actuate(&mut self, body: Handle, actuation: &Actuation) {
        let Some(kept) = self.bodies.get(&body).filter(|kept| !kept.paused) else { return };
        let rigid = &mut self.rapier.bodies[kept.rapier];
        // The model's force, torque and rates are along its own axes, and rapier's the world's.
        let turn = *rigid.rotation();
        match *actuation {
            Actuation::Wrench(Wrench { force, torque }) => {
                let (force, torque) = (turn * force, turn * torque);
                if force.is_finite() && torque.is_finite() {
                    rigid.add_force(force, true);
                    rigid.add_torque(torque, true);
                }
            }
            Actuation::Velocity { linear, angular } => {
                let angular = turn * angular;
                if linear.is_finite() && angular.is_finite() {
                    rigid.set_linvel(linear, true);
                    rigid.set_angvel(angular, true);
                }
            }
        }
    }

    /// Step every body `dt` on, and work out what each felt over the step. A body whose motion
    /// stops being a number is taken out.
    pub fn step(&mut self) {
        self.rapier.step();
        self.steps += 1;
        let quarantined = self.rapier.quarantine().bodies().to_vec();
        let substeps = self.rapier.integration_parameters.num_solver_iterations;
        let mut gone = Vec::new();
        for (handle, kept) in &mut self.bodies {
            let rigid = &mut self.rapier.bodies[kept.rapier];
            // A push lasts one step.
            rigid.reset_forces(false);
            rigid.reset_torques(false);
            if kept.paused {
                continue;
            }
            let (velocity, turning, turn) = (rigid.linvel(), rigid.angvel(), *rigid.rotation());
            // Its rates are the turn it made over the step, about its own axes, over the step's
            // time: turning at them for the step takes it from where it faced to where it faces.
            // rapier's turning at the step's end is not that (see the README). An attitude says
            // where a turn ends, not how many times round it went: the turn is taken the way round
            // nearest the one rapier makes over a step at the turning the body ends with.
            let rapiers_turn = turn_in_a_step(turn.inverse() * turning, self.dt, substeps);
            let turned = rotation_vector(kept.attitude.inverse() * turn, rapiers_turn);
            let rates = turned / self.dt;
            // The change of its velocity over the step is its mean acceleration over it, along
            // the world's axes, whatever made it: a push, or the ground stopping it. An
            // accelerometer feels that less gravity's, whether gravity pulls the body or not.
            // Along the axes the body had halfway through the step, that is the mean along the
            // axes it turned through, to second order in the turn (see the README).
            let halfway = kept.attitude * DQuat::from_scaled_axis(turned / 2.0);
            let specific_force = halfway.inverse() * ((velocity - kept.velocity) / self.dt - self.rapier.gravity);
            // Its turning along its own axes is R⁻¹ω, and its spin-up is the mean over the step of
            // how fast that grows: its change over the step. R₁⁻¹(ω₁ − ω₀) is that only to first
            // order, as the body turns under ω₀ (see the README).
            let angular_acceleration = (turn.inverse() * turning - kept.attitude.inverse() * kept.turning) / self.dt;
            let numbers = [rigid.translation(), velocity, turning, rates, specific_force, angular_acceleration];
            // rapier itself holds a body whose motion stopped being a number where it last was.
            if quarantined.contains(&kept.rapier) || !turn.is_finite() || !numbers.iter().all(|v| v.is_finite()) {
                gone.push(*handle);
                continue;
            }
            (kept.velocity, kept.attitude, kept.turning) = (velocity, turn, turning);
            (kept.rates, kept.specific_force, kept.angular_acceleration) =
                (rates, specific_force, angular_acceleration);
        }
        for handle in gone {
            self.remove(handle);
        }
    }

    /// How a body moves: as the last step left it, or where it was last put, with its rates and
    /// what it felt as means over that step. `None` for a body that is not in the world.
    pub fn motion(&self, body: Handle) -> Option<Motion> {
        let kept = self.bodies.get(&body)?;
        let rigid = self.rapier.bodies.get(kept.rapier)?;
        Some(Motion {
            position: rigid.translation(),
            velocity: rigid.linvel(),
            attitude: *rigid.rotation(),
            rates: kept.rates,
            specific_force: kept.specific_force,
        })
    }

    /// How fast a body's turning about its own axes grew over the last step: the mean over it.
    pub fn angular_acceleration(&self, body: Handle) -> Option<DVec3> {
        self.bodies.get(&body).map(|kept| kept.angular_acceleration)
    }

    /// How a place fixed to a body moves: `mount::at` of the body's motion and its angular
    /// acceleration, but for its velocity. That is of the moment, as the body's is, and so turns
    /// at the body's turning at the step's end, where the body's rates are the mean over the step.
    /// `None` for a body that is not in the world.
    pub fn mount(&self, body: Handle, place: &Mount) -> Option<Motion> {
        let kept = self.bodies.get(&body)?;
        let motion = self.motion(body)?;
        let swinging = kept.turning.cross(motion.attitude * DVec3::from_array(place.position));
        Some(Motion { velocity: motion.velocity + swinging, ..mount::at(place, &motion, kept.angular_acceleration) })
    }

    /// Whether `body`, put at `pose`, would be inside another body.
    fn inside_another(&self, body: Handle, pose: &Pose) -> bool {
        let Some(kept) = self.bodies.get(&body) else { return false };
        let shape = self.rapier.colliders[kept.collider].shape();
        self.bodies.iter().filter(|(other, _)| **other != body).any(|(_, them)| {
            let place = self.rapier.bodies[them.rapier].position();
            let theirs = self.rapier.colliders[them.collider].shape();
            intersection_test(pose, shape, place, theirs).is_ok_and(|test| test.intersecting)
        })
    }

    /// `pose`, moved out of the ground for `kept`. A body held to the ground rests on it, and one
    /// that collides with it is lifted to rest on it if it would be in it. Its centre rests as high
    /// above the ground as its lowest point, turned as `pose` turns it, is below its centre.
    fn seated(&self, kept: &Body, mut pose: Pose) -> Pose {
        let shape = self.rapier.colliders[kept.collider].shape();
        let resting = -shape.compute_aabb(&Pose::from_rotation(pose.rotation)).maxs.z;
        let lift = match kept.freedom {
            Freedom::Planar => true,
            Freedom::Free => pose.translation.z > resting,
            Freedom::Imposed => false,
        };
        if lift {
            pose.translation.z = resting;
        }
        pose
    }

    /// Put a body made from `blueprint` into rapier, at the origin and still, with its collider.
    fn insert(&mut self, blueprint: &Blueprint) -> (RigidBodyHandle, ColliderHandle) {
        let body = RigidBodyBuilder::new(body_type(blueprint.freedom))
            .locked_axes(locks(blueprint.freedom))
            .additional_mass_properties(mass(blueprint))
            .gravity_scale(gravity_scale(blueprint))
            .can_sleep(false)
            // rapier would hold a body to an eighth of a turn a step, for the sake of collisions
            // between fast bodies: 314 rad/s at 400 Hz. A body here turns as it is pushed to.
            .allow_fast_rotation(true);
        let rapier = self.rapier.insert_body(body);
        let collider = ColliderBuilder::new(shape(&blueprint.shape))
            .density(0.0)
            .friction(blueprint.friction)
            .friction_combine_rule(CoefficientCombineRule::Multiply);
        (rapier, self.rapier.insert_collider(collider, Some(rapier)))
    }
}

/// How rapier moves a body that may move as `freedom` says.
fn body_type(freedom: Freedom) -> RigidBodyType {
    match freedom {
        Freedom::Free | Freedom::Planar => RigidBodyType::Dynamic,
        Freedom::Imposed => RigidBodyType::KinematicVelocityBased,
    }
}

/// What rapier holds still for a body that may move as `freedom` says.
fn locks(freedom: Freedom) -> LockedAxes {
    match freedom {
        Freedom::Planar => {
            LockedAxes::TRANSLATION_LOCKED_Z | LockedAxes::ROTATION_LOCKED_X | LockedAxes::ROTATION_LOCKED_Y
        }
        Freedom::Free | Freedom::Imposed => LockedAxes::empty(),
    }
}

/// A body's mass and inertia, the blueprint's, about its centre: its collider has none.
fn mass(blueprint: &Blueprint) -> MassProperties {
    MassProperties::with_inertia_matrix(DVec3::ZERO, blueprint.mass, blueprint.inertia)
}

fn gravity_scale(blueprint: &Blueprint) -> f64 {
    if blueprint.weightless { 0.0 } else { 1.0 }
}

/// The axis `turn` turns about times the angle it turns by, the way round nearest `near`: the
/// shorter way, and as many whole turns more about its axis as bring it nearest. glam's
/// `to_scaled_axis` goes the longer way round when w is negative, and takes a turn of under
/// 2 · 10⁻⁸ rad for none.
fn rotation_vector(turn: DQuat, near: DVec3) -> DVec3 {
    // q and −q are the same turn, and the one whose w is not negative goes the shorter way.
    let turn = if turn.w < 0.0 { -turn } else { turn };
    // Its x, y and z are the axis times the sine of half the angle, and w is the cosine. A turn
    // of nothing has no axis of its own: whole turns are counted about the one `near` is about.
    let sine = turn.xyz().length();
    let angle = 2.0 * sine.atan2(turn.w);
    let axis = if sine == 0.0 { near.normalize_or_zero() } else { turn.xyz() / sine };
    let whole_turns = ((axis.dot(near) - angle) / TAU).round();
    axis * (angle + whole_turns * TAU)
}

/// The turn rapier makes over a step of `dt` in `substeps`, of a body turning at `turning` about
/// its own axes: by 2 atan(|ω| h / 2) about ω in each substep of h, which is less than half a turn.
fn turn_in_a_step(turning: DVec3, dt: f64, substeps: usize) -> DVec3 {
    let substeps = substeps as f64;
    turning.normalize_or_zero() * (2.0 * substeps * (turning.length() * dt / substeps / 2.0).atan())
}

/// What a body of `shape` collides as.
fn shape(shape: &Shape) -> SharedShape {
    match *shape {
        Shape::Ball { radius } => SharedShape::ball(radius),
        Shape::Box { half } => SharedShape::cuboid(half.x, half.y, half.z),
        Shape::Capsule { half_length, radius } => SharedShape::capsule_x(half_length, radius),
    }
}

/// How large a body of `shape` is, in metres: the width of the smallest ball about its centre
/// that holds all of it.
pub fn size(shape: &Shape) -> f64 {
    match *shape {
        Shape::Ball { radius } => 2.0 * radius,
        // Its corners are furthest from its centre.
        Shape::Box { half } => 2.0 * half.length(),
        Shape::Capsule { half_length, radius } => 2.0 * (half_length + radius),
    }
}
