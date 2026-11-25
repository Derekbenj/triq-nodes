//! The two tracks flying the reference vehicle at 400 Hz, each on its default settings: the
//! trajectory follower and the cascade, and the flatness follower and the quaternion controller.
//!
//! The vehicle is `triq-models`' multirotor, 3.5 kg with J = diag(0.08, 0.08, 0.12) kg m², on the
//! free rigid body: its rotors lag by 0.02 s, make from nothing to 35.9 N each, share a wrench
//! out roll and pitch first, and drag. Each flight starts with the rotors already turning at the
//! speed that makes the thrust the body needs.
//!
//! The bounds come from the followers' position loops worked out as a linear system, with the
//! attitude taken as instant: across, 1.5 m/s² per m, 0.01 per m s, and 1.0 per m/s of velocity
//! error; down, 4.0, 0.05 and 3.5. Neither follower knows of the air. The rotors' drag across
//! their discs is the thrust times 0.05 s/m times the speed, so about c = 0.05·g = 0.49 m/s² per
//! m/s near hover, and the body's own is 0.014 m/s² per (m/s)², small at these speeds. So a path
//! at ω rad/s is followed with an error of |c·iω / (−ω² + (kd + c)·iω + kp + ki/iω)| per metre of
//! it: 0.17 m per m across at 0.5 rad/s, and 0.31 at 1 rad/s. A step of 2 m across peaks at
//! 2.20 m and is within 5 cm after 4.9 s; a shove of 0.5 m/s carries it 0.20 m and it is back
//! within 2 cm after 4.4 s.
//!
//! With the thrust, or the torque about any one axis, the wrong way round, every flight here
//! fails (checked by turning each round in `Vehicle::step`).
use glam::{DMat3, DQuat, DVec3, EulerRot};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI, TAU};
use std::ops::Range;
use triq_algorithm_controllers::{
    Cascade, CascadeSettings, FlatnessFollower, FlatnessSettings, Follower, FollowerSettings, Following, Follows,
    QuaternionController, QuaternionSettings, attitude_reference,
};
use triq_message_types::{AttitudeCommand, AttitudeReference, ControlCommand, Motion, Trajectory, Wrench, modes};
use triq_models::multirotor::{self, Command, Settings, State};
use triq_models::{Actuation, rigid};

const DT: f64 = 1.0 / 400.0;
const GRAVITY: f64 = 9.81;
const WEIGHT: f64 = 3.5 * GRAVITY;

/// How far above the ground the reference vehicle's centre rests: half its height.
const RESTING: f64 = 0.1;

/// The reference vehicle: a multirotor of `triq-models` on its free rigid body.
struct Vehicle {
    settings: Settings,
    state: State,
    body: triq_models::Motion,
    mass: f64,
    inertia: DMat3,
    /// Whether a ground at a down of 0 is under it, which stops it: on it, it rests level and still.
    ground: bool,
    /// Metres: how much higher than it is its estimate reads it.
    reads_high: f64,
}

impl Vehicle {
    /// At `body`, with its rotors turning at the speed that makes `thrust`.
    fn new(settings: Settings, body: triq_models::Motion, thrust: f64) -> Self {
        let mut state = State::new(&settings).unwrap();
        let speed = (thrust / settings.rotors.len() as f64 / settings.thrust_constant).sqrt();
        state.speeds.iter_mut().for_each(|each| *each = speed);
        let blueprint = multirotor::blueprint(&settings).unwrap();
        Self { settings, state, body, mass: blueprint.mass, inertia: blueprint.inertia, ground: false, reads_high: 0.0 }
    }

    /// The same, over the ground, its estimate reading it `reads_high` metres higher than it is.
    fn over_the_ground(self, reads_high: f64) -> Self {
        Self { ground: true, reads_high, ..self }
    }

    /// At `position`, moving at `velocity`, at this attitude and these rates, with hovering's
    /// thrust.
    fn at(position: [f64; 3], velocity: [f64; 3], attitude: DQuat, rates: [f64; 3]) -> Self {
        let body = triq_models::Motion {
            position: DVec3::from_array(position),
            velocity: DVec3::from_array(velocity),
            attitude,
            rates: DVec3::from_array(rates),
            specific_force: DVec3::ZERO,
        };
        Self::new(Settings::default(), body, WEIGHT)
    }

    /// On `trajectory` as it starts, moving and turning as it says.
    fn on(trajectory: &Trajectory, settings: Settings) -> Self {
        let reference = attitude_reference(trajectory, 3.5, GRAVITY).unwrap();
        let body = triq_models::Motion {
            position: DVec3::from_array(trajectory.position),
            velocity: DVec3::from_array(trajectory.velocity),
            attitude: DQuat::from_array(reference.attitude),
            rates: DVec3::from_array(reference.rates),
            specific_force: DVec3::ZERO,
        };
        Self::new(settings, body, reference.thrust)
    }

    /// Its estimate at `time`.
    fn motion(&self, time: f64) -> Motion {
        let body = &self.body;
        Motion {
            time,
            position: (body.position - self.reads_high * DVec3::Z).to_array(),
            velocity: body.velocity.to_array(),
            attitude: body.attitude.to_array(),
            rates: body.rates.to_array(),
            specific_force: body.specific_force.to_array(),
        }
    }

    /// `DT` on, the rotors asked for `wrench`.
    fn step(&mut self, wrench: &Wrench) {
        self.step_heard(Some(wrench));
    }

    /// `DT` on, the rotors asked for `wrench`, or for nothing, which stops them.
    fn step_heard(&mut self, wrench: Option<&Wrench>) {
        let asked = wrench.map(|wrench| triq_models::Wrench {
            force: DVec3::from_array(wrench.force),
            torque: DVec3::from_array(wrench.torque),
        });
        let command = Command { wrench: asked, rotors: None };
        let Actuation::Wrench(made) = multirotor::step(&self.settings, &mut self.state, &self.body, &command, DT)
        else {
            unreachable!("a multirotor is pushed")
        };
        let next = rigid::step(self.mass, self.inertia, &self.body, &made, GRAVITY * DVec3::Z, DT);
        self.body = if self.ground && next.position.z > -RESTING {
            let attitude = DQuat::from_rotation_z(next.attitude.to_euler(EulerRot::ZYX).0);
            triq_models::Motion {
                position: DVec3::new(next.position.x, next.position.y, -RESTING),
                velocity: DVec3::ZERO,
                attitude,
                rates: DVec3::ZERO,
                specific_force: attitude.inverse() * -GRAVITY * DVec3::Z,
            }
        } else {
            next
        };
    }
}

/// The reference vehicle without the drag of the air.
fn in_no_air() -> Settings {
    Settings { drag_coefficient: 0.0, induced_drag: 0.0, ..Settings::default() }
}

/// A follower and the controller after it.
trait Track {
    fn answer(&mut self, motion: &Motion, trajectory: &Trajectory) -> Wrench;
}

struct Cascaded(Follower, Cascade);
struct Flat(FlatnessFollower, QuaternionController);

impl Track for Cascaded {
    fn answer(&mut self, motion: &Motion, trajectory: &Trajectory) -> Wrench {
        let command = self.0.step(motion, trajectory, DT).unwrap();
        self.1.step(motion, &command, DT).unwrap()
    }
}

impl Track for Flat {
    fn answer(&mut self, motion: &Motion, trajectory: &Trajectory) -> Wrench {
        let command = self.0.step(motion, trajectory, DT).unwrap();
        self.1.step(motion, &command, DT).unwrap()
    }
}

fn cascaded() -> Box<dyn Track> {
    let follower = Follower::new(FollowerSettings::default()).unwrap();
    Box::new(Cascaded(follower, Cascade::new(CascadeSettings::default()).unwrap()))
}

fn flat() -> Box<dyn Track> {
    let follower = FlatnessFollower::new(FlatnessSettings::default()).unwrap();
    Box::new(Flat(follower, QuaternionController::new(QuaternionSettings::default()).unwrap()))
}

/// Both tracks, by name.
fn tracks() -> [(&'static str, Box<dyn Track>); 2] {
    [("the cascade track", cascaded()), ("the quaternion track", flat())]
}

/// One moment of a flight: its time, the body then, where it should have been, and whether the
/// controller answered its estimate.
struct Moment {
    time: f64,
    body: triq_models::Motion,
    trajectory: Trajectory,
    answered: bool,
}

impl Moment {
    fn off(&self) -> f64 {
        (self.body.position - DVec3::from_array(self.trajectory.position)).length()
    }

    /// The angle between the body's down axis and the world's.
    fn tilt(&self) -> f64 {
        (self.body.attitude * DVec3::Z).z.clamp(-1.0, 1.0).acos()
    }

    /// How far the body's heading is from the trajectory's yaw, the short way round.
    fn heading_off(&self) -> f64 {
        let front = self.body.attitude * DVec3::X;
        (front.y.atan2(front.x) - self.trajectory.yaw + PI).rem_euclid(TAU) - PI
    }
}

/// Fly `vehicle` on `track` for `seconds`, following `path`.
fn fly(track: &mut dyn Track, vehicle: &mut Vehicle, path: &dyn Fn(f64) -> Trajectory, seconds: f64) -> Vec<Moment> {
    let steps = (seconds / DT).round() as usize;
    let mut flight = Vec::with_capacity(steps);
    for n in 0..steps {
        let time = n as f64 * DT;
        let trajectory = Trajectory { time, ..path(time) };
        let wrench = track.answer(&vehicle.motion(time), &trajectory);
        assert!(wrench.force.iter().chain(&wrench.torque).all(|value| value.is_finite()), "at {time} s: {wrench:?}");
        flight.push(Moment { time, body: vehicle.body, trajectory, answered: true });
        vehicle.step(&wrench);
    }
    flight
}

fn after(flight: &[Moment], seconds: f64) -> impl Iterator<Item = &Moment> {
    flight.iter().filter(move |moment| moment.time >= seconds)
}

fn farthest(distances: impl Iterator<Item = f64>) -> f64 {
    distances.fold(0.0, f64::max)
}

/// To stay at `position`, facing north.
fn hold(position: [f64; 3]) -> impl Fn(f64) -> Trajectory {
    move |_| Trajectory { position, ..Trajectory::default() }
}

/// The n-th derivative of `amplitude`·sin(`rate`·t).
fn wave(amplitude: f64, rate: f64, t: f64, n: i32) -> f64 {
    let (sin, cos) = (rate * t).sin_cos();
    amplitude * rate.powi(n) * [sin, cos, -sin, -cos][(n % 4) as usize]
}

/// The n-th derivative of `amplitude`·cos(`rate`·t): sin a quarter turn on.
fn cosine(amplitude: f64, rate: f64, t: f64, n: i32) -> f64 {
    wave(amplitude, rate, t, n + 1) / rate
}

/// A path 10 m up, north and east as `north` and `east` say for each derivative, facing a
/// heading that turns at `turn`.
fn path(north: impl Fn(i32) -> f64, east: impl Fn(i32) -> f64, turn: f64, t: f64) -> Trajectory {
    let at = |n: i32| [north(n), east(n), 0.0];
    Trajectory {
        position: [north(0), east(0), -10.0],
        velocity: at(1),
        acceleration: at(2),
        jerk: at(3),
        snap: at(4),
        yaw: turn * t,
        yaw_rate: turn,
        ..Trajectory::default()
    }
}

/// Round a circle of `radius` at `rate` rad/s, from the north.
fn circle(radius: f64, rate: f64, turn: f64) -> impl Fn(f64) -> Trajectory {
    move |t| path(|n| cosine(radius, rate, t, n), |n| wave(radius, rate, t, n), turn, t)
}

/// A figure of eight, north a·sin wt and east a/2·sin 2wt.
fn eight(a: f64, w: f64, turn: f64) -> impl Fn(f64) -> Trajectory {
    move |t| path(|n| wave(a, w, t, n), |n| wave(a / 2.0, 2.0 * w, t, n), turn, t)
}

#[test]
fn each_track_holds_a_hover_after_a_shove() {
    // Knocked moving 0.5 m/s north, west and 0.3 m/s down, tilted 5° each way, turned 0.2 rad
    // and turning. Linear, across it goes 0.20 m for each 0.5 m/s, 0.29 m for both, and is back
    // within 2 cm after 4.4 s; down is stiffer.
    let here = [0.0, 0.0, -10.0];
    let tilted = DQuat::from_rotation_y(-5f64.to_radians()) * DQuat::from_rotation_x(5f64.to_radians());
    let knocked = DQuat::from_rotation_z(0.2) * tilted;
    for (name, mut track) in tracks() {
        let mut vehicle = Vehicle::at(here, [0.5, -0.5, 0.3], knocked, [0.3, -0.3, 0.2]);
        let flight = fly(track.as_mut(), &mut vehicle, &hold(here), 15.0);
        let far = farthest(flight.iter().map(Moment::off));
        assert!(far < 0.4, "{name} went {far} m");
        for moment in after(&flight, 8.0) {
            let time = moment.time;
            assert!(moment.off() < 0.02, "{name} at {time} s: {} m off", moment.off());
            let turned = (moment.tilt(), moment.heading_off());
            assert!(turned.0 < 0.01 && turned.1.abs() < 0.01, "{name} at {time} s: {turned:?}");
        }
    }
}

#[test]
fn each_track_steps_two_metres_north_and_settles() {
    // Linear, it peaks at 2.20 m and is within 5 cm after 4.9 s.
    for (name, mut track) in tracks() {
        let mut vehicle = Vehicle::at([0.0, 0.0, -10.0], [0.0; 3], DQuat::IDENTITY, [0.0; 3]);
        let flight = fly(track.as_mut(), &mut vehicle, &hold([2.0, 0.0, -10.0]), 15.0);
        let north = flight.iter().map(|moment| moment.body.position.x).fold(f64::MIN, f64::max);
        assert!(north < 2.35, "{name} reached {north} m north");
        for moment in &flight {
            let (time, position) = (moment.time, moment.body.position);
            // Tilted to go north, it holds its height, and nothing turns it east or about down.
            assert!((position.z + 10.0).abs() < 0.05, "{name} at {time} s: {position}");
            assert!(position.y.abs() < 1e-6 && moment.heading_off().abs() < 1e-6, "{name} at {time} s: {position}");
            if time >= 7.0 {
                assert!(moment.off() < 0.05, "{name} at {time} s: {position}");
            }
        }
    }
}

#[test]
fn each_track_follows_a_circle_with_a_turning_heading() {
    // 2 m round at 0.5 rad/s, facing a heading that turns at 0.3 rad/s, so the tilt turns under
    // the body. Linear, the air's drag leaves it 0.34 m off, at 0.17 per metre; the body's own
    // drag adds a little more.
    for (name, mut track) in tracks() {
        let path = circle(2.0, 0.5, 0.3);
        let mut vehicle = Vehicle::on(&path(0.0), Settings::default());
        let flight = fly(track.as_mut(), &mut vehicle, &path, 30.0);
        for moment in after(&flight, 10.0) {
            assert!(moment.off() < 0.4, "{name} at {} s: {} m off", moment.time, moment.off());
            assert!(moment.heading_off().abs() < 0.05, "{name} at {} s: {} rad", moment.time, moment.heading_off());
        }
    }
}

#[test]
fn each_track_follows_a_figure_of_eight_with_a_turning_heading() {
    // 2 m north and south at 0.5 rad/s and 1 m east and west at 1 rad/s, facing a heading that
    // turns through ±π, more than once. Linear, the drag leaves it 0.34 m off north and 0.31 m
    // east, in different phases: never more than 0.46 m. The body's own drag, and the rotors'
    // growing with their thrust as the body tilts, add to it.
    for (name, mut track) in tracks() {
        let path = eight(2.0, 0.5, 0.3);
        let mut vehicle = Vehicle::on(&path(0.0), Settings::default());
        let flight = fly(track.as_mut(), &mut vehicle, &path, 30.0);
        for moment in after(&flight, 10.0) {
            assert!(moment.off() < 0.6, "{name} at {} s: {} m off", moment.time, moment.off());
            assert!(moment.heading_off().abs() < 0.05, "{name} at {} s: {} rad", moment.time, moment.heading_off());
        }
    }
}

/// Both tracks with the rotors' drag fed forward at the model's own 0.05 s/m.
fn fed_forward() -> [(&'static str, Box<dyn Track>); 2] {
    let follower = Follower::new(FollowerSettings { induced_drag: 0.05, ..FollowerSettings::default() }).unwrap();
    let cascaded = Cascaded(follower, Cascade::new(CascadeSettings::default()).unwrap());
    let follower =
        FlatnessFollower::new(FlatnessSettings { induced_drag: 0.05, ..FlatnessSettings::default() }).unwrap();
    let flat = Flat(follower, QuaternionController::new(QuaternionSettings::default()).unwrap());
    [("the cascade track", Box::new(cascaded)), ("the quaternion track", Box::new(flat))]
}

/// How far off `path` each of `tracks` flies in `air`, from 10 s to 30 s.
fn worst_in(
    tracks: [(&'static str, Box<dyn Track>); 2],
    path: &dyn Fn(f64) -> Trajectory,
    air: Settings,
) -> [(&'static str, f64); 2] {
    tracks.map(|(name, mut track)| {
        let mut vehicle = Vehicle::on(&path(0.0), air.clone());
        (name, farthest(after(&fly(track.as_mut(), &mut vehicle, path, 30.0), 10.0).map(Moment::off)))
    })
}

/// How far off `path` each of `tracks` flies in the reference vehicle's air.
fn worst(tracks: [(&'static str, Box<dyn Track>); 2], path: &dyn Fn(f64) -> Trajectory) -> [(&'static str, f64); 2] {
    worst_in(tracks, path, Settings::default())
}

/// How far off `path` the cascade track flies in still air: what its tilt's lag alone leaves.
fn lag_alone(path: &dyn Fn(f64) -> Trajectory) -> f64 {
    let [(_, lag), _] = worst_in(tracks(), path, in_no_air());
    lag
}

// What the feed-forward leaves of the air, worked out for both flights below. The drag fed forward
// is of the trajectory's velocity, the drag of the body's: the difference, c times the velocity
// error, damps the position loops across, kd + c in place of kd, and the largest gain of
// 1/(kp − ω² + (kd + c)iω) is 0.69 m per m/s², at 1 rad/s 1/|0.5 + 1.48i| = 0.64. Left across: the
// body's own drag, 0.0144 m/s² per (m/s)²; the rotors' growing with the thrust, as T/(mg); and
// across a tilted disc. Left up: c·v_level has a part along the thrust that the rotors' drag has
// not, c·(b·v_level) along b, which the thrust axis leaning into the wind, by c·v/g, makes
// c²v²/g upward, put right by the down loop's 4 m/s² per m.
//
// The cascade's tilt lags what it is told, and misses the path's jerk times that, as in still
// air (below), where it alone is 0.18 m off the eight and 0.22 m off the circle. With the drag
// fed forward it is told the drag as well, c·v, which the lag misses too: at 1 rad/s, with the
// path's own 1 or 2 m/s² and c·v square to it, 11% more to miss on both paths. The damping makes
// the loops' gain 0.64/0.90 of what it was in still air at 1 rad/s. So the lag leaves
// 1.11·0.71 = 0.79 of what it leaves in still air.

#[test]
fn with_the_rotors_drag_fed_forward_each_track_follows_the_figure_of_eight_closely() {
    // The eight above, in the reference vehicle's air, with c·v added to the level acceleration
    // to make. Left across, at its 1.4 m/s at most: the body's drag, 0.029 m/s²; the thrust's
    // growth, 0.005; the drag across the tilted disc, 0.009: 0.042 m/s², through 0.69, 0.029 m.
    // Left up: the thrust axis leans by (|a| + c·v)/g, up to 0.18 rad, along the velocity at
    // worst, so the drag along it is up to 0.49·0.18·1.4 = 0.13 m/s² up, 0.032 m. So the quaternion
    // track is within the hypot of the two, 0.043 m; and the cascade track within the hypot of
    // 0.79 of its lag in still air and the 0.029 m, and the 0.032 m up. Without it fed forward
    // they are 0.41 m and 0.50 m off; fed forward at half strength, 0.196 m and 0.259 m; at twice,
    // 0.59 m and 0.48 m, worse than none; the wrong way round, the cascade track is 0.89 m off.
    // Flown: 0.144 m and 0.017 m.
    let path = eight(2.0, 0.5, 0.3);
    let lag = lag_alone(&path);
    let [(cascade, cascade_off), (quaternion, quaternion_off)] = worst(fed_forward(), &path);
    let bound = f64::hypot(0.79 * lag + 0.029, 0.032);
    assert!(cascade_off < bound, "{cascade} was {cascade_off} m off, against {bound} m from a lag of {lag} m");
    assert!(quaternion_off < f64::hypot(0.029, 0.032), "{quaternion} was {quaternion_off} m off");
}

#[test]
fn with_the_rotors_drag_fed_forward_each_track_follows_a_fast_circle_closely() {
    // 2 m round at 1 rad/s, 2 m/s, facing a heading that turns at 0.3 rad/s. Left across: the
    // body's drag, 0.057 m/s², and the rotors' growing with the thrust at the circle's 2 m/s², a
    // tilt of 11.5°, by 2% of c·v, 0.020 m/s²: 0.078 m/s², both against the velocity, at 1 rad/s,
    // where the gain is 0.64: 0.050 m. The tilt into the circle is square to the velocity, and
    // the lean into the wind, c·v/g = 0.1 rad, along it: up, c²v²/g = 0.098 m/s², over 4, 0.025 m.
    // So the quaternion track is within their hypot, 0.056 m. The cascade's lag misses the jerk,
    // along the velocity, and the air left is against it: across, no more than the larger of the
    // two, 0.79 of its lag in still air; with the 0.025 m up. Without it fed forward they are
    // 0.55 m and 0.70 m off; at half strength 0.224 m and 0.371 m; at twice 0.77 m and 0.61 m;
    // the wrong way round, the cascade track is 1.22 m off. Flown: 0.127 m and 0.048 m, of which
    // 0.022 m is up on the quaternion track.
    let path = circle(2.0, 1.0, 0.3);
    let lag = lag_alone(&path);
    let [(cascade, cascade_off), (quaternion, quaternion_off)] = worst(fed_forward(), &path);
    let bound = f64::hypot(f64::max(0.79 * lag, 0.050), 0.025);
    assert!(cascade_off < bound, "{cascade} was {cascade_off} m off, against {bound} m from a lag of {lag} m");
    assert!(quaternion_off < f64::hypot(0.050, 0.025), "{quaternion} was {quaternion_off} m off");
}

#[test]
fn in_still_air_on_the_same_smooth_trajectory_the_quaternion_track_follows_more_closely() {
    // The figure of eight above, in no air, so that what is left is what the tracks differ in.
    // The cascade is told roll and pitch and nothing of how they change: its attitude loop, 5 N m
    // per rad on 0.08 kg m² damped by 0.8, has ω_n = 7.9 rad/s and ζ = 0.63, and lags what it is
    // told by about 2ζ/ω_n = 0.16 s, and the rotors by 0.02 s more. So it misses the path's jerk
    // times 0.18 s of acceleration, which the position loop turns into 0.03 m north and 0.16 m
    // east, up to 0.19 m. The quaternion track is fed the rates and the angular acceleration,
    // and misses only what the rotors' lag leaves of them.
    //
    // Flown here: the cascade track is up to 0.18 m off, and the quaternion track 0.0004 m. In the
    // reference vehicle's air the drag swamps both, and the cascade's lag, of the other sign,
    // makes up a little of it: 0.41 m and 0.50 m. On a faster path in air the quaternion track
    // can be the further off (see the README): its tilt limit is a cone, and binds first.
    let path = eight(2.0, 0.5, 0.3);
    let worst = |mut track: Box<dyn Track>| {
        let mut vehicle = Vehicle::on(&path(0.0), in_no_air());
        farthest(after(&fly(track.as_mut(), &mut vehicle, &path, 30.0), 10.0).map(Moment::off))
    };
    let (cascade, quaternion) = (worst(cascaded()), worst(flat()));
    assert!((0.1..0.25).contains(&cascade), "the cascade track was {cascade} m off");
    assert!(quaternion < 0.005, "the quaternion track was {quaternion} m off");
}

#[test]
fn the_quaternion_track_recovers_from_upside_down() {
    // Turned a half turn 20 m up, about a level axis 11° to the right of its front, and facing
    // 0.3 rad off its heading, with the rotors pushing it down at hovering's thrust. It turns
    // over at its most torque, 10 N m on 0.08 kg m², in about half a second, pushed down all the
    // while by gravity and at least the least thrust, 21 N: some 2 m, and 5 m/s, which the most
    // thrust, 0.31 g up, takes 1.6 s and 4 m more to stop.
    let over = DQuat::from_axis_angle(DVec3::new(1.0, 0.2, 0.0).normalize(), PI) * DQuat::from_rotation_z(0.3);
    let mut vehicle = Vehicle::at([0.0, 0.0, -20.0], [0.0; 3], over, [0.0; 3]);
    let flight = fly(flat().as_mut(), &mut vehicle, &hold([0.0, 0.0, -20.0]), 15.0);
    let fell = farthest(flight.iter().map(|moment| moment.body.position.z + 20.0));
    assert!(fell < 7.0, "it fell {fell} m");
    for moment in after(&flight, 2.0) {
        assert!(moment.tilt() < 0.1, "at {} s it is tilted {} rad", moment.time, moment.tilt());
    }
    for moment in after(&flight, 10.0) {
        assert!(moment.off() < 0.05, "at {} s: {}", moment.time, moment.body.position);
    }
}

#[test]
fn the_quaternion_track_recovers_from_a_tumble_at_720_degrees_a_second() {
    // Level 20 m up and turning at 4π rad/s about (1, 2, −2)/3, or about (1, 0, 1)/√2. Roll and
    // pitch, 9.4 and 8.9 rad/s, the most torque, 10 N m on 0.08 kg m², stops in under a tenth of a
    // second and some 0.35 rad. The turn about down, 8.4 and 8.9 rad/s, it stops at 0.39 N m on
    // 0.12 kg m², 3.25 rad/s², in under 3 s; meanwhile the tilt is turned back the same way
    // however the heading turns under it, and the body tilts 35° at most. The 0.39 N m about down
    // raises no thrust, and what the roll and pitch take at the least thrust lifts it half a metre.
    for axis in [DVec3::new(1.0, 2.0, -2.0) / 3.0, DVec3::new(1.0, 0.0, 1.0).normalize()] {
        let spin = (axis * 4.0 * PI).to_array();
        let mut vehicle = Vehicle::at([0.0, 0.0, -20.0], [0.0; 3], DQuat::IDENTITY, spin);
        let flight = fly(flat().as_mut(), &mut vehicle, &hold([0.0, 0.0, -20.0]), 15.0);
        let most = farthest(flight.iter().map(Moment::tilt)).to_degrees();
        assert!(most < 40.0, "turning about {axis} it tilted {most}°");
        let climbed = farthest(flight.iter().map(|moment| -20.0 - moment.body.position.z));
        assert!(climbed < 1.0, "turning about {axis} it climbed {climbed} m");
        let far = farthest(flight.iter().map(Moment::off));
        assert!(far < 1.5, "turning about {axis} it went {far} m");
        for moment in after(&flight, 2.0) {
            assert!(moment.tilt() < 0.1, "at {} s it is tilted {} rad", moment.time, moment.tilt());
        }
        for moment in after(&flight, 4.0) {
            assert!(moment.body.rates.length() < 0.5, "at {} s: {} rad/s", moment.time, moment.body.rates);
        }
        for moment in after(&flight, 10.0) {
            assert!(moment.off() < 0.05, "at {} s: {}", moment.time, moment.body.position);
        }
    }
}

#[test]
fn each_track_turns_a_half_turn_in_place_without_climbing() {
    // Hovering and asked to face south. Neither asks for more torque about down than the rotors
    // make at the thrust they have, so none of the thrust is traded for it: the height is held
    // to a centimetre. Asked for 10 N m about down, the allocation would raise the thrust to make
    // what it can of it, and the body would climb.
    let south = |_| Trajectory { position: [0.0, 0.0, -10.0], yaw: PI, ..Trajectory::default() };
    for (name, mut track) in tracks() {
        let mut vehicle = Vehicle::at([0.0, 0.0, -10.0], [0.0; 3], DQuat::IDENTITY, [0.0; 3]);
        let flight = fly(track.as_mut(), &mut vehicle, &south, 12.0);
        let off = farthest(flight.iter().map(Moment::off));
        assert!(off < 0.01, "{name} went {off} m");
        // The cascade turns at its most 60°/s, the quaternion controller at its most torque.
        for moment in after(&flight, 8.0) {
            assert!(moment.heading_off().abs() < 0.01, "{name} at {} s: {} rad", moment.time, moment.heading_off());
        }
    }
}

/// Hold 20 m up for a second, then dive at 7 m/s² for 0.6 s and brake at 3 m/s² to a stop,
/// 4.2 m lower.
fn dive(t: f64) -> Trajectory {
    let (down, rate, acceleration) = if t < 1.0 {
        (-20.0, 0.0, 0.0)
    } else if t < 1.6 {
        let s = t - 1.0;
        (-20.0 + 3.5 * s * s, 7.0 * s, 7.0)
    } else if t < 3.0 {
        let s = t - 1.6;
        (-18.74 + 4.2 * s - 1.5 * s * s, 4.2 - 3.0 * s, -3.0)
    } else {
        (-15.8, 0.0, 0.0)
    };
    Trajectory {
        position: [0.0, 0.0, down],
        velocity: [0.0, 0.0, rate],
        acceleration: [0.0, 0.0, acceleration],
        ..Trajectory::default()
    }
}

#[test]
fn the_quaternion_track_stays_upright_through_a_dive_it_cannot_keep_up_with() {
    // On the defaults. 7 m/s² down asks for 3.5 kg times 2.81 m/s², 9.8 N, where the controller
    // sends no less than 21.1 N: the vehicle sinks at no more than 3.77 m/s². Kept upright, the
    // follower floors the trajectory's own thrust at that least lift, so the reference is level,
    // and the correction, which would point down once the body is above the trajectory and the
    // down loop asks for all it may, is held there too. The body sinks at 3.77 m/s² while the
    // trajectory dives, falls 0.58 m and 1.9 m/s behind it in the 0.6 s, and catches up once the
    // trajectory brakes at 3 m/s², which the vehicle can make.
    let mut vehicle = Vehicle::at([0.0, 0.0, -20.0], [0.0; 3], DQuat::IDENTITY, [0.0; 3]);
    let flight = fly(flat().as_mut(), &mut vehicle, &dive, 10.0);
    let most = farthest(flight.iter().map(Moment::tilt)).to_degrees();
    assert!(most < 1.0, "it tilted {most}°");
    let above = farthest(flight.iter().map(|moment| moment.trajectory.position[2] - moment.body.position.z));
    let below = farthest(flight.iter().map(|moment| moment.body.position.z - moment.trajectory.position[2]));
    assert!(above < 1.5 && below < 0.2, "it was {above} m above and {below} m below");
    for moment in after(&flight, 7.0) {
        assert!(moment.off() < 0.05, "at {} s: {}", moment.time, moment.body.position);
    }
}

/// From 10 m up, a metre down, as the path legs fly it at their default limits: a quintic,
/// 10s³ − 15s⁴ + 6s⁵ of the way at s = t/T, whose acceleration peaks at (10/√3)/T² = 5 m/s² for
/// T = 1.0746 s.
fn descent(t: f64) -> Trajectory {
    let period = (10.0 / 3f64.sqrt() / 5.0).sqrt();
    let s = (t / period).clamp(0.0, 1.0);
    let moving = t < period;
    let along = [
        10.0 * s.powi(3) - 15.0 * s.powi(4) + 6.0 * s.powi(5),
        (30.0 * s * s - 60.0 * s.powi(3) + 30.0 * s.powi(4)) / period,
        (60.0 * s - 180.0 * s * s + 120.0 * s.powi(3)) / period.powi(2),
        (60.0 - 360.0 * s + 360.0 * s * s) / period.powi(3),
        (-360.0 + 720.0 * s) / period.powi(4),
    ];
    let down = |n: usize| [0.0, 0.0, if moving || n == 0 { along[n] } else { 0.0 }];
    Trajectory {
        position: [0.0, 0.0, -10.0 + along[0]],
        velocity: down(1),
        acceleration: down(2),
        jerk: down(3),
        snap: down(4),
        ..Trajectory::default()
    }
}

#[test]
fn the_quaternion_track_lands_a_metre_at_the_path_legs_default_limits() {
    // On the defaults. The last metre of a landing peaks at 5 m/s² down, asking for 16.8 N where
    // the vehicle makes no less than 21.1 N, and brakes at 5 m/s² up, where its most thrust,
    // 44.9 N, makes 3.02 m/s² up, level. Kept upright, it is followed with the least lift a little
    // behind, and then, braking at the most it has, it sinks past the end: the legs' limit is
    // more than the vehicle makes either way. Flown, it is up to 8.9 cm off, below the end at
    // 1.5 s, and back within 5 cm at 2.2 s, 1.1 s after the descent ends.
    let mut vehicle = Vehicle::at([0.0, 0.0, -10.0], [0.0; 3], DQuat::IDENTITY, [0.0; 3]);
    let flight = fly(flat().as_mut(), &mut vehicle, &descent, 5.0);
    let far = farthest(flight.iter().map(Moment::off));
    assert!(far < 0.12, "it was {far} m off");
    assert!(farthest(flight.iter().map(Moment::tilt)) < 1e-6);
    for moment in after(&flight, 2.5) {
        assert!(moment.off() < 0.05, "at {} s: {}", moment.time, moment.body.position);
    }
}

#[test]
fn each_track_steps_20_metres_diagonally_while_it_turns_a_half_turn() {
    // 20 m north-east, facing south. Each track's position loops ask for all the tilt their
    // limits allow, across the heading as much as along it. The quaternion track's limit is a
    // cone of 25°; the cascade's a box of 25° of roll and 25° of pitch, which diagonally is
    // atan(√2·tan 25°) = 33.4°. Each overshoots its limit a little as the attitude loop takes it.
    let there = |_| Trajectory {
        position: [20.0 * FRAC_1_SQRT_2, 20.0 * FRAC_1_SQRT_2, -10.0],
        yaw: PI,
        ..Trajectory::default()
    };
    for ((name, mut track), most) in tracks().into_iter().zip([40.0, 30.0]) {
        let mut vehicle = Vehicle::at([0.0, 0.0, -10.0], [0.0; 3], DQuat::IDENTITY, [0.0; 3]);
        let flight = fly(track.as_mut(), &mut vehicle, &there, 20.0);
        let tilted = farthest(flight.iter().map(Moment::tilt)).to_degrees();
        assert!(tilted < most, "{name} tilted {tilted}°");
        let height = farthest(flight.iter().map(|moment| (moment.body.position.z + 10.0).abs()));
        assert!(height < 0.35, "{name} was {height} m off its height");
        for moment in after(&flight, 12.0) {
            assert!(
                moment.off() < 0.05 && moment.heading_off().abs() < 0.01,
                "{name} at {} s: {:?}",
                moment.time,
                moment.body
            );
        }
    }
}

/// Round a loop of 3 m at 3 rad/s across the heading, in the east-down plane, from its bottom.
fn roll_loop(t: f64) -> Trajectory {
    let (r, w) = (3.0, 3.0);
    let (sin, cos) = (w * t).sin_cos();
    Trajectory {
        position: [0.0, r * sin, -20.0 + r * cos],
        velocity: [0.0, r * w * cos, -r * w * sin],
        acceleration: [0.0, -r * w * w * sin, -r * w * w * cos],
        jerk: [0.0, -r * w.powi(3) * cos, r * w.powi(3) * sin],
        snap: [0.0, r * w.powi(4) * sin, r * w.powi(4) * cos],
        ..Trajectory::default()
    }
}

#[test]
fn the_quaternion_track_flies_a_loop_with_its_heading_square_to_it() {
    // A loop of 3 m at 3 rad/s, 9 m/s round, in the plane square to the heading: the thrust turns
    // all the way round across the heading, never along it, so the flatness frame is never
    // singular. It needs from 17 m/s² down at the top to 37 m/s² up at the bottom, up to 129 N
    // of the rotors' 143.6 N, and so a vehicle meant to turn over: no tilt limit, no least
    // thrust. In still air, fed forward the whole way, it is followed within 0.3 m (0.23 flown).
    // A loop along the heading cannot be flown: there the thrust passes along it.
    let follower = FlatnessSettings { max_tilt: None, ..FlatnessSettings::default() };
    let controller =
        QuaternionSettings { max_tilt: None, min_thrust: 0.0, max_thrust: 143.6, ..QuaternionSettings::default() };
    let mut track = Flat(FlatnessFollower::new(follower).unwrap(), QuaternionController::new(controller).unwrap());
    let mut vehicle = Vehicle::on(&roll_loop(0.0), in_no_air());
    let flight = fly(&mut track, &mut vehicle, &roll_loop, TAU);
    let far = farthest(flight.iter().map(Moment::off));
    assert!(far < 0.3, "it was {far} m off");
    let most = farthest(flight.iter().map(Moment::tilt)).to_degrees();
    assert!(most > 179.0, "it tilted only {most}°");
}

/// A whole turn of the nose up and over in `seconds`, smooth to its angular acceleration:
/// θ = 2π·s(t/T), with s(x) = 10x³ − 15x⁴ + 6x⁵ rising from 0 to 1 with no rate or acceleration
/// at either end. It asks for the weight times cos θ of thrust while upright, and none upside
/// down.
fn flip(t: f64, seconds: f64) -> AttitudeCommand {
    let x = (t / seconds).clamp(0.0, 1.0);
    let pitch = TAU * (10.0 * x.powi(3) - 15.0 * x.powi(4) + 6.0 * x.powi(5));
    let rate = TAU * (30.0 * x.powi(2) - 60.0 * x.powi(3) + 30.0 * x.powi(4)) / seconds;
    let acceleration = TAU * (60.0 * x - 180.0 * x.powi(2) + 120.0 * x.powi(3)) / seconds.powi(2);
    let attitude = DQuat::from_rotation_y(pitch).to_array();
    let thrust = WEIGHT * pitch.cos().max(0.0);
    let reference =
        AttitudeReference { attitude, rates: [0.0, rate, 0.0], angular_acceleration: [0.0, acceleration, 0.0], thrust };
    AttitudeCommand { time: t, reference, attitude, thrust, valid: true }
}

/// The quaternion controller of a vehicle meant to flip: no tilt limit, and no least thrust.
fn flipping() -> QuaternionSettings {
    QuaternionSettings { max_tilt: None, min_thrust: 0.0, ..QuaternionSettings::default() }
}

#[test]
fn the_quaternion_controller_flies_a_flip_through_90_degrees_of_pitch() {
    // A whole turn in a second, at up to 11.8 rad/s and 36 rad/s², which 2.9 N m makes. Fed
    // forward, the turn needs no error to drive it: what is left is the rotors' 0.02 s of lag.
    // Then the flatness follower takes it back to where it started. With little thrust for half
    // a second it falls, most of ½·g·(0.5 s)², and some 3 m more as it stops.
    let mut controller = QuaternionController::new(flipping()).unwrap();
    let mut follower = FlatnessFollower::new(FlatnessSettings::default()).unwrap();
    let here = [0.0, 0.0, -20.0];
    let mut vehicle = Vehicle::at(here, [0.0; 3], DQuat::IDENTITY, [0.0; 3]);
    let (mut most_up, mut fell) = (0.0f64, 0.0f64);
    for n in 0..(12.0 / DT) as usize {
        let time = n as f64 * DT;
        let motion = vehicle.motion(time);
        let wrench = if time < 1.0 {
            let asked = flip(time, 1.0);
            let off = 2.0 * (DQuat::from_array(asked.attitude).inverse() * vehicle.body.attitude).xyz().length();
            assert!(off < 0.1, "at {time} s it is {off} rad from the flip");
            controller.step(&motion, &asked, DT).unwrap()
        } else {
            let command = follower.step(&motion, &Trajectory { time, ..hold(here)(time) }, DT).unwrap();
            controller.step(&motion, &command, DT).unwrap()
        };
        assert!(wrench.force.iter().chain(&wrench.torque).all(|value| value.is_finite()), "at {time} s: {wrench:?}");
        // How far the front points up: 1 at 90° of pitch.
        most_up = most_up.max(-(vehicle.body.attitude * DVec3::X).z);
        fell = fell.max(vehicle.body.position.z - here[2]);
        if time >= 8.0 {
            let moment = Moment { time, body: vehicle.body, trajectory: hold(here)(time), answered: true };
            assert!(moment.off() < 0.1 && moment.tilt() < 0.01, "at {time} s: {:?}", vehicle.body);
        }
        vehicle.step(&wrench);
    }
    assert!(most_up > 0.999, "its front pointed up at most {most_up}");
    assert!(fell < 7.0, "it fell {fell} m");
}

#[test]
fn at_90_degrees_of_pitch_the_cascade_track_refuses_and_the_quaternion_track_carries_on() {
    // A quarter of the way through the flip, the body pitched straight up and turning over.
    let asked = flip(0.5, 1.0);
    let up = DQuat::from_rotation_y(FRAC_PI_2).to_array();
    let motion = Motion { attitude: up, rates: asked.reference.rates, ..Motion::ORIGIN };
    // Roll and yaw are not defined there, nor is a heading.
    let follower = Follower::new(FollowerSettings::default()).unwrap().step(&motion, &Trajectory::default(), DT);
    assert!(follower.is_err(), "{follower:?}");
    let values = [0.0, 0.0, 0.0, WEIGHT];
    let told = ControlCommand { time: 0.0, mode: modes::ATTITUDE_YAW_RATE_THRUST, values, valid: true };
    let cascade = Cascade::new(CascadeSettings::default()).unwrap().step(&motion, &told, DT);
    assert!(cascade.is_err(), "{cascade:?}");
    // The quaternion controller and the flatness follower need none of them.
    let wrench = QuaternionController::new(flipping()).unwrap().step(&motion, &asked, DT).unwrap();
    assert!(wrench.force.iter().chain(&wrench.torque).all(|value| value.is_finite()), "{wrench:?}");
    let mut follower = FlatnessFollower::new(FlatnessSettings::default()).unwrap();
    assert!(follower.step(&motion, &Trajectory::default(), DT).is_ok());
}

/// How long a body of the world goes on with the last wrench it heard: after that its rotors are
/// asked for nothing, and stop. It is the physics crate's `timeout`.
const BODY_TIMEOUT: f64 = 0.25;

/// A follower and the controller after it, each as its node keeps it: what each was told, and
/// what each does when that stops coming.
struct Nodes<F: Follows, C: Follows> {
    follower: Following<F>,
    controller: Following<C>,
}

/// A stack's nodes at one estimate: the follower, unless it is paused, hears the trajectory, if one
/// comes, and answers; then the controller answers.
trait Stack {
    fn answer(&mut self, motion: &Motion, trajectory: Option<Trajectory>, follower_paused: bool) -> Option<Wrench>;
}

impl<F, C> Stack for Nodes<F, C>
where
    F: Follows<Told = Trajectory>,
    C: Follows<Told = F::Answer, Answer = Wrench>,
{
    fn answer(&mut self, motion: &Motion, trajectory: Option<Trajectory>, follower_paused: bool) -> Option<Wrench> {
        if !follower_paused {
            if let Some(trajectory) = trajectory {
                self.follower.hear(trajectory);
            }
            if let Some(told) = self.follower.answer(motion).unwrap() {
                self.controller.hear(told);
            }
        }
        self.controller.answer(motion).unwrap()
    }
}

/// Both tracks on their defaults, as nodes.
fn stacks() -> [(&'static str, Box<dyn Stack>); 2] {
    let (follower, flatness) = (FollowerSettings::default(), FlatnessSettings::default());
    let (cascade, quaternion) = (CascadeSettings::default(), QuaternionSettings::default());
    let cascaded = Nodes {
        follower: Following::new(Follower::new(follower.clone()).unwrap(), follower.timeout),
        controller: Following::new(Cascade::new(cascade.clone()).unwrap(), cascade.timeout),
    };
    let flat = Nodes {
        follower: Following::new(FlatnessFollower::new(flatness.clone()).unwrap(), flatness.timeout),
        controller: Following::new(QuaternionController::new(quaternion.clone()).unwrap(), quaternion.timeout),
    };
    [("the cascade track", Box::new(cascaded)), ("the quaternion track", Box::new(flat))]
}

/// Fly `vehicle` on `stack` for `seconds`, following `path`, with the path manager paused, sending
/// nothing, through `manager_paused`, and the follower through each of `follower_paused`, in
/// seconds of the flight. The nodes were running before it starts: they have answered the
/// estimate before.
fn fly_paused(
    stack: &mut dyn Stack,
    vehicle: &mut Vehicle,
    path: &dyn Fn(f64) -> Trajectory,
    seconds: f64,
    manager_paused: Range<f64>,
    follower_paused: &[Range<f64>],
) -> Vec<Moment> {
    stack.answer(&vehicle.motion(-DT), Some(Trajectory { time: -DT, ..path(-DT) }), false);
    let mut heard: Option<(f64, Wrench)> = None;
    let steps = (seconds / DT).round() as usize;
    let mut flight = Vec::with_capacity(steps);
    for n in 0..steps {
        let time = n as f64 * DT;
        let trajectory = (!manager_paused.contains(&time)).then(|| Trajectory { time, ..path(time) });
        let paused = follower_paused.iter().any(|paused| paused.contains(&time));
        let answered = stack.answer(&vehicle.motion(time), trajectory, paused);
        if let Some(wrench) = answered {
            heard = Some((time, wrench));
        }
        flight.push(Moment { time, body: vehicle.body, trajectory: path(time), answered: answered.is_some() });
        let wrench = heard.as_ref().filter(|(at, _)| time - at <= BODY_TIMEOUT).map(|(_, wrench)| wrench);
        vehicle.step_heard(wrench);
    }
    flight
}

/// 3 m up, still.
fn hover(_: f64) -> Trajectory {
    Trajectory { position: [0.0, 0.0, -3.0], ..Trajectory::default() }
}

/// North at 3 m/s, 3 m up.
fn leg(t: f64) -> Trajectory {
    Trajectory { position: [3.0 * t, 0.0, -3.0], velocity: [3.0, 0.0, 0.0], ..Trajectory::default() }
}

fn during(flight: &[Moment], times: Range<f64>) -> impl Iterator<Item = &Moment> {
    flight.iter().filter(move |moment| times.contains(&moment.time))
}

#[test]
fn a_hover_whose_trajectory_stops_for_2_s_or_30_s_is_flown_exactly_as_one_whose_trajectory_goes_on() {
    // Holding still, the trajectory is at rest already: held at rest where it was, it is what the
    // path manager would have sent. So nothing changes, to the last bit. Gone quiet as the stack
    // did before, the follower let go after half a second, the controller half a second later, and
    // the body stopped its rotors a quarter second after that: from 3 m up it hit the ground.
    for pause in [2.0, 30.0] {
        for ((name, mut stack), (_, mut on_time)) in stacks().into_iter().zip(stacks()) {
            let (mut vehicle, mut other) = (Vehicle::at([0.0, 0.0, -3.0], [0.0; 3], DQuat::IDENTITY, [0.0; 3]), None);
            let paused = fly_paused(stack.as_mut(), &mut vehicle, &hover, 40.0, 5.0..5.0 + pause, &[]);
            let flown = fly_paused(
                on_time.as_mut(),
                other.insert(Vehicle::at([0.0, 0.0, -3.0], [0.0; 3], DQuat::IDENTITY, [0.0; 3])),
                &hover,
                40.0,
                0.0..0.0,
                &[],
            );
            for (paused, flown) in paused.iter().zip(&flown) {
                assert_eq!(paused.body, flown.body, "{name}, paused {pause} s, at {} s", paused.time);
            }
            let far = farthest(paused.iter().map(Moment::off));
            assert!(far < 0.01, "{name}, paused {pause} s: {far} m off");
        }
    }
}

#[test]
fn in_a_3_m_s_leg_whose_trajectory_stops_for_2_s_or_30_s_each_track_stops_and_holds_where_it_stopped() {
    // The trajectory stops coming at 10 s, 30 m north. For half a second the follower follows the
    // last one as it was, going 3 m/s from where it was, and then holds it there at rest. Neither
    // follower feeds the air forward, so at 3 m/s the vehicle is a metre behind. As a linear system
    // with the attitude instant (tests/tracks.rs's), it goes on 1.32 m past the place, 1.66 m with
    // the cascade's 0.18 s lag, never faster than it was, and is within 0.1 m of it 3.5 s after the
    // stop, 4.8 s with the lag, as near as its loops' integrals leave it, 0.04 m. So: no more than
    // 2 m past, no faster than 3.2 m/s, within 0.1 m from 6 s after the stop, and its height kept.
    // Gone quiet as the stack did before, it fell.
    let stopped = [30.0, 0.0, -3.0];
    for pause in [2.0, 30.0] {
        for (name, mut stack) in stacks() {
            let mut vehicle = Vehicle::on(&leg(0.0), Settings::default());
            let flight = fly_paused(stack.as_mut(), &mut vehicle, &leg, 12.0 + pause, 10.0..10.0 + pause, &[]);
            let paused: Vec<&Moment> = during(&flight, 10.0..10.0 + pause).collect();
            let past = farthest(paused.iter().map(|moment| moment.body.position.x - stopped[0]));
            assert!(past < 2.0, "{name}, paused {pause} s, went {past} m past where it stopped");
            for moment in &paused {
                let (time, body) = (moment.time, moment.body);
                assert!(body.velocity.length() < 3.2, "{name}, paused {pause} s, at {time} s: {}", body.velocity);
                assert!(
                    (body.position.z + 3.0).abs() < 0.1,
                    "{name}, paused {pause} s, at {time} s: {}",
                    body.position
                );
                if time >= 16.0 {
                    let off = (body.position - DVec3::from_array(stopped)).length();
                    assert!(off < 0.1, "{name}, paused {pause} s, at {time} s: {off} m from where it stopped");
                }
            }
        }
    }
}

#[test]
fn while_its_follower_is_paused_for_2_s_or_30_s_each_controller_keeps_the_vehicle_aloft_with_no_rise_or_fall() {
    // The commands stop at 5 s in a hover, and at 10 s in the 3 m/s leg. For half a second the
    // controller follows the last command, which keeps the vehicle as it was, 1.5 m on in the leg;
    // then it holds.
    //
    // The cascade holds a velocity of nothing. Its velocity loops, 0.1 g per m/s, 0.01 per m and
    // less 0.1 per m/s², with the rotors' drag c = 0.05·g = 0.49/s, the attitude taken as instant,
    // obey (1 + 0.98)x'' + (0.98 + 0.49)x' + 0.098x = 0 from 3 m/s: modes of 0.67/s and 0.074/s,
    // farthest 3.41 m on after 3.7 s, and then back, at no more than 0.25 m/s from 10 s on, as the
    // integral of the velocity, which is distance, is unlearned. With its tilt's 0.18 s of lag,
    // 0.54 m more: no more than 5.5 m in all. Its down velocity loop keeps its height.
    //
    // The quaternion controller holds level, which holds no place: the drag alone slows it, from v
    // no more than v(0.5 + (1 − e^(−c(T − 0.5)))/c), 4.7 m in 2 s and 7.6 m in 30 s, and 0.3 m more
    // while it levels. It stops a rise or fall, dying in 1/k = 1 s.
    //
    // Either way, while it levels out of the 9° it leaned into the air at 3 m/s, the thrust falls
    // short of the weight by up to W(1 − cos² 9°), 0.84 N, or the drag across its tilted discs lifts
    // it by up to Tkv sin 9°, 0.80 N, for half a second: on 3.5 kg, a vertical speed of 0.12 m/s at
    // most, which the hold stops, so no more than 0.18 m of height, and from 5 s on, still. Gone
    // quiet as the stack did before, it fell.
    let c = 0.05 * 9.81;
    for (path, start, speed) in [(&hover as &dyn Fn(f64) -> Trajectory, 5.0, 0.0), (&leg, 10.0, 3.0)] {
        for pause in [2.0, 30.0] {
            for (name, mut stack) in stacks() {
                let mut vehicle = Vehicle::on(&path(0.0), Settings::default());
                let flight = fly_paused(
                    stack.as_mut(),
                    &mut vehicle,
                    path,
                    start + pause + 1.0,
                    0.0..0.0,
                    &[start..start + pause],
                );
                let at_pause = flight.iter().find(|moment| moment.time >= start).unwrap().body;
                // From v the cascade goes v/(0.67 − 0.074)·(e^(−0.074t) − e^(−0.67t)), at most 1.137·v.
                let drift = if name == "the cascade track" {
                    speed * (0.5 + 1.137 + 0.18)
                } else {
                    speed * (0.5 + (1.0 - (-c * (pause - 0.5)).exp()) / c) + 0.1 * speed
                };
                for moment in during(&flight, start..start + pause) {
                    let (time, body) = (moment.time, moment.body);
                    let said = format!("{name}, {speed} m/s, paused {pause} s, at {time} s");
                    let moved = (body.position - at_pause.position).truncate().length();
                    assert!(moved < drift.max(0.01), "{said}: {moved} m, against {drift} m");
                    assert!(body.velocity.z.abs() < 0.12, "{said}: {}", body.velocity);
                    let height = (body.position.z - at_pause.position.z).abs();
                    assert!(height < 0.18, "{said}: {height} m");
                    if time >= start + 5.0 {
                        assert!(body.velocity.z.abs() < 0.005, "{said}: {}", body.velocity);
                    }
                    if time >= start + 10.0 && name == "the cascade track" {
                        assert!(body.velocity.truncate().length() < 0.25, "{said}: {}", body.velocity);
                    }
                    if time >= start + 1.5 && name == "the quaternion track" {
                        assert!(moment.tilt().to_degrees() < 1.0, "{said}: {}°", moment.tilt().to_degrees());
                    }
                }
            }
        }
    }
}

/// Up at 3 m/s, from 3 m up.
fn climb(t: f64) -> Trajectory {
    Trajectory { position: [0.0, 0.0, -3.0 - 3.0 * t], velocity: [0.0, 0.0, -3.0], ..Trajectory::default() }
}

#[test]
fn a_climb_whose_follower_stops_is_stopped_and_held_there() {
    // Climbing at 3 m/s, the follower stops for good at 5 s, 18 m up. For half a second the
    // controller follows the last command, 1.5 m on. Then the cascade, holding a velocity of
    // nothing, brakes with all its down velocity loop may ask, the least throttle, 1 − 0.4/0.65 =
    // 0.385 g: 1.19 m in 0.8 s, and 0.54 m more for its lag, 3.3 m on in all. The quaternion
    // controller asks for the weight less k·3 m/s, 3 m/s² less, within its least thrust: the climb
    // dies in 1/k = 1 s, 3 m, 4.6 m on in all with the rotors' lag; then it neither rises nor falls.
    // The cascade's down velocity loop integrates the velocity's error, which is the distance from
    // where its hold began, 1.5 m on: it creeps back toward there, never past it, at its slow mode,
    // 0.01/0.4 = 0.025/s, so no faster than 0.025/s times the 1.8 m it went past, 0.045 m/s.
    // Level with the weight's thrust, both climbed on at nearly 3 m/s for ever.
    for (name, mut stack) in stacks() {
        let mut vehicle = Vehicle::on(&climb(0.0), Settings::default());
        let flight = fly_paused(stack.as_mut(), &mut vehicle, &climb, 40.0, 0.0..0.0, &[5.0..40.0]);
        let at_pause = flight.iter().find(|moment| moment.time >= 5.0).unwrap().body;
        let cascade = name == "the cascade track";
        let most = if cascade { 3.3 } else { 4.6 };
        let climbed = farthest(during(&flight, 5.0..40.0).map(|moment| at_pause.position.z - moment.body.position.z));
        assert!(climbed < most, "{name} climbed {climbed} m on");
        for moment in during(&flight, 15.0..40.0) {
            let (time, body) = (moment.time, moment.body);
            let creep = if cascade { 0.045 } else { 0.001 };
            assert!(body.velocity.z.abs() < creep, "{name} at {time} s: {}", body.velocity);
            assert!(at_pause.position.z - body.position.z > 1.5, "{name} at {time} s: {}", body.position);
        }
    }
}

/// Fly the vehicle with the quaternion controller of the defaults alone, told once, at its first
/// estimate, to hold level with the weight, and then nothing: from the next estimate it holds.
fn held_alone(vehicle: &mut Vehicle, seconds: f64) -> Vec<Moment> {
    let mut controller = Following::new(QuaternionController::new(QuaternionSettings::default()).unwrap(), DT);
    let level = Motion::ORIGIN.attitude;
    let reference =
        AttitudeReference { attitude: level, rates: [0.0; 3], angular_acceleration: [0.0; 3], thrust: WEIGHT };
    controller.hear(AttitudeCommand { time: 0.0, reference, attitude: level, thrust: WEIGHT, valid: true });
    controller.answer(&vehicle.motion(-DT)).unwrap();
    let mut heard: Option<(f64, Wrench)> = None;
    let steps = (seconds / DT).round() as usize;
    let mut flight = Vec::with_capacity(steps);
    for n in 0..steps {
        let time = n as f64 * DT;
        let answered = controller.answer(&vehicle.motion(time)).unwrap();
        if let Some(wrench) = answered {
            heard = Some((time, wrench));
        }
        flight.push(Moment {
            time,
            body: vehicle.body,
            trajectory: Trajectory { position: [0.0, 0.0, -50.0], ..Trajectory::default() },
            answered: answered.is_some(),
        });
        let wrench = heard.as_ref().filter(|(at, _)| time - at <= BODY_TIMEOUT).map(|(_, wrench)| wrench);
        vehicle.step_heard(wrench);
    }
    flight
}

#[test]
fn held_by_the_quaternion_controller_alone_from_upside_down_50_m_up_it_turns_over_and_stops_its_fall() {
    // Upside down 50 m up, rotors at hovering's thrust. It turns over at its most torque, 10 N m on
    // 0.08 kg m²; while it is over, the least thrust, 21.13 N, pushes it down with gravity, at up to
    // 15.85 m/s². Turned over within a second, as its loops do from a half turn (see the recovery
    // above), it is falling at 15.9 m/s at most, 7.9 m down; the hold then asks for the weight and
    // 15.9 m/s² more, more than the most thrust, 44.9 N, which stops it at 3.02 m/s² in 41.8 m.
    // That bound is loose, the more so as the turn takes 0.4 s, flown: no more than 50 m down, so
    // aloft, 5.7 m down flown. Then it neither rises nor falls. Level with the weight's thrust, it
    // fell all 50 m.
    let over = DQuat::from_axis_angle(DVec3::new(1.0, 0.2, 0.0).normalize(), PI) * DQuat::from_rotation_z(0.3);
    let mut vehicle = Vehicle::at([0.0, 0.0, -50.0], [0.0; 3], over, [0.0; 3]);
    let flight = held_alone(&mut vehicle, 30.0);
    let fell = farthest(flight.iter().map(|moment| moment.body.position.z + 50.0));
    assert!(fell < 50.0, "it fell {fell} m");
    for moment in after(&flight, 20.0) {
        assert!(moment.body.velocity.z.abs() < 0.01 && moment.tilt() < 0.01, "at {} s: {:?}", moment.time, moment.body);
    }
}

#[test]
fn held_by_the_quaternion_controller_alone_from_a_tumble_at_720_degrees_a_second_it_ends_aloft_and_still() {
    // Level 20 m up and turning at 4π rad/s about (1, 2, −2)/3. As the tumble above, roll and pitch
    // stop in a tenth of a second and the turn about down in under 3 s, tilting it 35° at most.
    // What roll and pitch take, at the least thrust, lifts it half a metre, as with a trajectory to
    // follow (above): so under a metre up. Held, nothing holds its place: what the tilt pushed it
    // across, the air alone slows, at c = 0.49/s (3.9 m across, flown). Then it neither rises nor
    // falls. Level with the weight's thrust, it was left sinking at 0.3 to 0.8 m/s.
    let spin = (DVec3::new(1.0, 2.0, -2.0) / 3.0 * 4.0 * PI).to_array();
    let mut vehicle = Vehicle::at([0.0, 0.0, -20.0], [0.0; 3], DQuat::IDENTITY, spin);
    let flight = held_alone(&mut vehicle, 30.0);
    let rose = farthest(flight.iter().map(|moment| -20.0 - moment.body.position.z));
    let fell = farthest(flight.iter().map(|moment| moment.body.position.z + 20.0));
    assert!(rose < 1.0 && fell < 0.1, "it rose {rose} m and fell {fell} m");
    for moment in after(&flight, 15.0) {
        let (time, body) = (moment.time, moment.body);
        assert!(body.velocity.z.abs() < 0.001 && moment.tilt() < 0.01, "at {time} s: {body:?}");
    }
}

#[test]
fn each_track_knocked_into_a_spin_about_down_stops_it_without_climbing() {
    // Hovering 10 m up, and knocked into a spin about down of 5 rad/s, or 2. No torque about down
    // either asks for is more than the reference quad's rotors make by their reaction at the least
    // thrust it sends, 0.395 N m, so the allocation never raises their thrust to make it, and the
    // height is held to a centimetre. Asked for 10 N m about down, as the cascade's default once
    // was, the allocation raised the thrust to 50.7 N at 5 rad/s, and the vehicle climbed 3.43 m,
    // and 0.37 m at 2 rad/s. At 0.39 N m on 0.12 kg m² the spin stops in 1.5 s from 5 rad/s, and
    // each turns back to the heading it was told, the cascade at its 60°/s.
    let here = [0.0, 0.0, -10.0];
    for spin in [5.0, 2.0] {
        for (name, mut track) in tracks() {
            let mut vehicle = Vehicle::at(here, [0.0; 3], DQuat::IDENTITY, [0.0, 0.0, spin]);
            let flight = fly(track.as_mut(), &mut vehicle, &hold(here), 15.0);
            let climbed = farthest(flight.iter().map(|moment| -10.0 - moment.body.position.z));
            assert!(climbed < 0.01, "{name}, spun at {spin} rad/s, climbed {climbed} m");
            for moment in after(&flight, 12.0) {
                assert!(moment.heading_off().abs() < 0.01, "{name} at {} s: {} rad", moment.time, moment.heading_off());
            }
        }
    }
}

/// When the vehicle first rests on the ground in `flight`.
fn touchdown(flight: &[Moment]) -> Option<f64> {
    let resting = |moment: &&Moment| moment.body.position.z == -RESTING && moment.body.velocity == DVec3::ZERO;
    flight.iter().find(resting).map(|moment| moment.time)
}

/// When the controller last answered an estimate in `flight`.
fn last_answered(flight: &[Moment]) -> Option<f64> {
    flight.iter().rev().find(|moment| moment.answered).map(|moment| moment.time)
}

#[test]
fn told_it_has_landed_while_it_hovers_each_track_brings_the_vehicle_down_and_lets_go_only_once_it_rests() {
    // A path manager takes a vehicle that hovers for one that stands, its follower paused and its
    // controller holding it, and says it has landed; the follower, resumed, is told so, at rest
    // where the landing ended, under the ground. It follows that until it sees for itself that the
    // ground carries the vehicle.
    //
    // 12 m up, with the landing depth of 12 m a flight on a receiver's altitude needs, and the
    // estimate reading it 9 m low, right, or 9 m high: the down loop is asked to go no more than its
    // window, half a metre, below the vehicle all the way down. That is kp·0.5 = 2 m/s², less kd =
    // 3.5 per m/s of the speed down: 0.57 m/s, the window's speed, and what its integral learns of
    // the window meanwhile, ki·0.5 = 0.025 m/s² each second, which is 0.70 m/s by the time it is
    // down, 20 s on (flown): no faster than 0.75 m/s. 0.3 m up at the defaults, a depth
    // of 0.5 m, the same window: 0.6 m/s. Resting on the ground, it is pressed onto it with 0.8 g,
    // no more than 0.95, and still: the follower lets go a settle second after it comes to rest,
    // and the controller with it, so the rotors stop a quarter second later, on the ground. Let go
    // as soon as it was told, the vehicle fell from where it hovered: 11.9 m at 14 m/s; on a window
    // of 3 m, ROScopter's, it came down at 3.5 m/s.
    for (up, depth, reads_high, fastest, seconds) in [
        (12.0, 12.0, -9.0, 0.75, 28.0),
        (12.0, 12.0, 0.0, 0.75, 28.0),
        (12.0, 12.0, 9.0, 0.75, 28.0),
        (0.3, 0.5, 0.0, 0.6, 3.0),
    ] {
        for (name, mut stack) in stacks() {
            let said = format!("{name}, {up} m up, a depth of {depth} m, read {reads_high} m high");
            let mut vehicle =
                Vehicle::at([0.0, 0.0, -up], [0.0; 3], DQuat::IDENTITY, [0.0; 3]).over_the_ground(reads_high);
            let landed = |_| Trajectory { position: [0.0, 0.0, depth], landed: true, ..Trajectory::default() };
            let flight = fly_paused(stack.as_mut(), &mut vehicle, &landed, seconds, 0.0..0.0, &[]);
            let down = farthest(flight.iter().map(|moment| moment.body.velocity.z));
            assert!(down < fastest, "{said}: down at {down} m/s");
            let rested = touchdown(&flight).unwrap_or_else(|| panic!("{said}: it never came to rest"));
            for moment in after(&flight, rested) {
                assert!(moment.body.position.z == -RESTING, "{said}, at {} s: {}", moment.time, moment.body.position);
            }
            let last = last_answered(&flight).unwrap_or_else(|| panic!("{said}: it was never answered"));
            assert!(
                (rested + 1.0 - 1e-9..=rested + 1.0 + 2.0 * DT).contains(&last),
                "{said}: rested at {rested} s, let go after {last} s"
            );
        }
    }
}

/// At rest half a metre under the ground, as where a landing ends; from `landed` seconds on, saying
/// that it has landed.
fn landing_ended(landed: f64) -> impl Fn(f64) -> Trajectory {
    move |t| Trajectory { position: [0.0, 0.0, 0.5], landed: t >= landed, ..Trajectory::default() }
}

#[test]
fn a_follower_kept_from_running_across_landed_on_the_ground_lets_go_a_settle_second_after_it_resumes() {
    // Pressing the vehicle onto the ground at the end of a landing, the follower is paused at 1.5 s,
    // for 0.6 s or 2 s, and meanwhile its trajectory comes to say the vehicle has landed. While it is
    // paused, its controller follows its last command for half a second and then holds the vehicle
    // still, which on the ground is to carry its weight: it rests. Resumed, the follower hears the
    // vehicle has landed; what it saw before its pause is not what it sees now, so it sees for
    // itself again, asking 0.755 g of a still vehicle, and lets go a settle second after its first
    // step, a step after it resumes. Before, it let go at once.
    for pause in [0.6, 2.0] {
        for (name, mut stack) in stacks() {
            let mut vehicle =
                Vehicle::at([0.0, 0.0, -RESTING], [0.0; 3], DQuat::IDENTITY, [0.0; 3]).over_the_ground(0.0);
            let resumed = 1.5 + pause;
            let flight =
                fly_paused(stack.as_mut(), &mut vehicle, &landing_ended(1.8), resumed + 3.0, 0.0..0.0, &[1.5..resumed]);
            for moment in &flight {
                let height = -moment.body.position.z;
                assert!(height < RESTING + 1e-3, "{name}, paused {pause} s, at {} s: {height} m up", moment.time);
            }
            let last = last_answered(&flight).expect("it was answered");
            let first = resumed + DT;
            assert!(
                (first + 1.0 - 1e-9..=first + 1.0 + 2.0 * DT).contains(&last),
                "{name}, paused {pause} s: let go after {last} s"
            );
        }
    }
}

#[test]
fn on_the_ground_with_its_estimate_reading_it_up_to_045_m_low_each_track_lets_go_a_settle_second_after_it_is_told() {
    // Resting on the ground, its centre 0.1 m up, told it has landed half a metre under the ground,
    // the landing's default depth. Its estimate reads it 0.45 m low, as a path manager still lands
    // with (it comes down to the ground read low by up to 0.48 m): the trajectory is 0.15 m below
    // where the estimate has the vehicle, and the down loop asks kp·0.15 = 0.6 m/s² down, 0.939 g,
    // no more than 0.95, of a still vehicle. So the follower lets go a settle second after its
    // first step. At 0.9 g it went on pressing for as long as its integral took to learn the
    // rest, ki·0.15 = 0.0075 m/s² each second: over a minute.
    for reads_high in [0.0, -0.3, -0.45] {
        for (name, mut stack) in stacks() {
            let mut vehicle =
                Vehicle::at([0.0, 0.0, -RESTING], [0.0; 3], DQuat::IDENTITY, [0.0; 3]).over_the_ground(reads_high);
            let flight = fly_paused(stack.as_mut(), &mut vehicle, &landing_ended(0.0), 3.0, 0.0..0.0, &[]);
            let last = last_answered(&flight).expect("it was answered");
            assert!(
                (1.0 - 1e-9..=1.0 + 2.0 * DT).contains(&last),
                "{name}, read {reads_high} m high: let go after {last} s"
            );
            assert!(flight.iter().all(|moment| moment.body.position.z == -RESTING), "{name}, read {reads_high} m high");
        }
    }
}

/// North at 3 m/s, 3 m up, for 20 s, and then still where that leaves it, 60 m north.
fn leg_then_still(t: f64) -> Trajectory {
    if t < 20.0 { leg(t) } else { Trajectory { position: [60.0, 0.0, -3.0], ..Trajectory::default() } }
}

#[test]
fn a_hold_begins_with_nothing_learned_in_an_earlier_one() {
    // The follower is paused for 2 s in the 3 m/s leg, and its cascade holds the vehicle still,
    // its velocity loops learning the distance the hold runs on; resumed, it follows again, in a
    // mode that uses no velocity loop. At 20 s the trajectory stops, and the vehicle comes to rest;
    // from 40 s the follower is paused again, the vehicle still. Its controller's hold, a velocity
    // of nothing, asks for nothing of a still vehicle with nothing learned: the vehicle stays where
    // it was. Its velocity loops keeping what they learned in the first hold, it flew 2.0 m back
    // here, and 2.72 m in the review's loop, which feeds the drag forward.
    for (name, mut stack) in stacks() {
        let mut vehicle = Vehicle::on(&leg(0.0), Settings::default());
        let flight =
            fly_paused(stack.as_mut(), &mut vehicle, &leg_then_still, 60.0, 0.0..0.0, &[10.0..12.0, 40.0..60.0]);
        let at_pause = flight.iter().find(|moment| moment.time >= 40.0).unwrap().body.position;
        let moved = farthest(during(&flight, 40.0..60.0).map(|moment| (moment.body.position - at_pause).length()));
        assert!(moved < 0.05, "{name} moved {moved} m from where its second hold began");
    }
}
