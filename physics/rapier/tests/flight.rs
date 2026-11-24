//! A fixed wing flown in the world alone, with its model and no triq: started trimmed at 20 m/s
//! against the world's own gravity, then told its trim, told nothing, or moved by one control.
//! These try the world and the model. The start here is made as the kind makes one, but by this
//! file; that the kind makes it so is tried over triq, in `tests/fixed_wing.rs`.
//!
//! Its numbers are the default's, ROSflight's Anaconda (`triq_models::fixed_wing::Settings`): 4.5 kg,
//! S = 0.52 m², b = 2.08 m, c = 0.235 m, ρ = 1.2682 kg/m³, surfaces that turn 40° at a command of 1
//! and follow it with a lag of 0.01 s. At 20 m/s, ½ρV²S = 131.89 N.
use glam::{DMat3, DQuat, DVec3, EulerRot};
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use triq_models::fixed_wing::{self, Command, Settings, State, Trim};
use triq_models::{Actuation, Motion};
use triq_physics_rapier::world::{GRAVITY, Handle, Start, World};

/// ½ρV²S at 20 m/s, in newtons.
const PRESSURE: f64 = 0.5 * 1.2682 * 400.0 * 0.52;
/// What a surface turns when its command changes by 0.1: a tenth of 40°, in radians.
const TENTH: f64 = 0.1 * 40.0 * PI / 180.0;

/// A fixed wing in a world of its own, 200 m up.
struct Flight {
    world: World,
    body: Handle,
    settings: Settings,
    state: State,
    trim: Trim,
}

impl Flight {
    /// Trimmed at 20 m/s and facing `yaw`, in a world that steps `dt`: the trim's attitude and
    /// velocity turned to its yaw, and its surfaces where the trim holds them.
    fn new(dt: f64, yaw: f64) -> Self {
        let settings = Settings::default();
        let trim = fixed_wing::trim(&settings, 20.0, GRAVITY).unwrap();
        let facing = DQuat::from_rotation_z(yaw);
        let start = Start {
            position: DVec3::new(0.0, 0.0, -200.0),
            attitude: facing * trim.motion.attitude,
            velocity: facing * trim.motion.velocity,
        };
        let mut world = World::new(dt);
        let body = world.add(&fixed_wing::blueprint(&settings).unwrap(), start);
        Self { world, body, settings, state: trim.state, trim }
    }

    /// Step it once, told `command`: how it moves then, and how fast its rates grew over the step.
    fn step(&mut self, command: Option<&Command>) -> (Motion, DVec3) {
        let before = self.world.motion(self.body).unwrap();
        let actuation = fixed_wing::step(&self.settings, &mut self.state, &before, command, self.world.dt());
        self.world.actuate(self.body, &actuation);
        self.world.step();
        (self.world.motion(self.body).unwrap(), self.world.angular_acceleration(self.body).unwrap())
    }

    /// Fly it told `command` until `seconds` after its start, and how it moves then.
    fn fly(&mut self, command: Option<&Command>, seconds: f64) -> Motion {
        while self.world.time() < seconds - 1e-9 {
            self.step(command);
        }
        self.world.motion(self.body).unwrap()
    }
}

/// Its yaw, pitch and roll: about down, then the right that leaves, then the front.
fn angles(motion: &Motion) -> (f64, f64, f64) {
    motion.attitude.to_euler(EulerRot::ZYX)
}

/// How far its heading is from `yaw`, either way round.
fn heading_from(motion: &Motion, yaw: f64) -> f64 {
    let (heading, ..) = angles(motion);
    (heading - yaw + PI).rem_euclid(TAU) - PI
}

/// What an accelerometer feels at rest or in flight that does not speed up or turn: only what
/// holds it up, one g upward, along its own axes.
fn held_up(motion: &Motion) -> DVec3 {
    motion.attitude.inverse() * DVec3::new(0.0, 0.0, -GRAVITY)
}

#[test]
fn started_trimmed_and_told_its_trim_it_holds_its_height_speed_and_heading_for_10_s_at_400_and_100_hz() {
    // The trim leaves under 10⁻⁹ N and N m over (the models' own test): accelerations under
    // 2.3 · 10⁻¹⁰ m/s² and 4.2 · 10⁻⁹ rad/s², its least inertia being 0.24 kg m². In 10 s those
    // change its speed by 2.3 · 10⁻⁹ m/s and its rates by 4.2 · 10⁻⁸ rad/s, move it 1.2 · 10⁻⁸ m and
    // turn it 2.1 · 10⁻⁷ rad; its spiral, which doubles in about 11 s, makes that at most twice as
    // much. At an equilibrium the order of the step does not matter: nothing changes to be stepped
    // wrongly. So 10⁻⁶ m, m/s, rad/s and m/s² and 10⁻⁵ rad hold, with room, whatever the trim can
    // leave, facing any way.
    for (rate, yaw) in
        [400.0, 100.0].into_iter().flat_map(|rate| [0.0, 0.7, FRAC_PI_2, -2.5, 4.0].map(|yaw| (rate, yaw)))
    {
        let mut flight = Flight::new(1.0 / rate, yaw);
        let command = flight.trim.command;
        for step in 1..=(10.0 * rate) as usize {
            let (moving, _) = flight.step(Some(&command));
            let at = format!("step {step} at {rate} Hz, facing {yaw}");
            assert!((moving.position.z + 200.0).abs() < 1e-6, "{} m down, {at}", moving.position.z);
            assert!((moving.velocity.length() - 20.0).abs() < 1e-6, "{} m/s, {at}", moving.velocity.length());
            assert!(heading_from(&moving, yaw).abs() < 1e-5, "heading {}, {at}", angles(&moving).0);
            assert!(moving.rates.length() < 1e-6, "rates {}, {at}", moving.rates);
            assert!((moving.specific_force - held_up(&moving)).length() < 1e-6, "{}, {at}", moving.specific_force);
        }
        // 200 m in 10 s.
        let end = flight.world.motion(flight.body).unwrap();
        assert!((end.position.truncate().length() - 200.0).abs() < 1e-6, "{}", end.position);
    }
}

#[test]
fn trimmed_its_accelerometer_feels_one_g_upward_along_its_own_axes_and_its_gyroscope_nothing() {
    // Pitched up by θ and rolled right by φ, the weight's (0, 0, g) along its own axes is
    // (−g sin θ, g cos θ sin φ, g cos θ cos φ), and what holds it up the opposite. Trimmed at
    // 20 m/s, θ = −0.0357 rad and φ = −4.4 · 10⁻⁴ rad: (−0.350, 0.0043, −9.804) m/s².
    let mut flight = Flight::new(1.0 / 400.0, 0.0);
    let (_, pitch, roll) = angles(&flight.trim.motion);
    // Level with no sideslip, tan θ = tan α cos φ: pitched as its angle of attack, to φ² of it.
    assert!((pitch - flight.trim.angle_of_attack).abs() < 1e-8 && (roll - flight.trim.bank).abs() < 1e-12);
    let (sin, cos) = (pitch.sin(), pitch.cos());
    let felt = DVec3::new(GRAVITY * sin, -GRAVITY * cos * roll.sin(), -GRAVITY * cos * roll.cos());
    assert!((felt - DVec3::new(-0.350, 0.0043, -9.804)).length() < 1e-3, "{felt}");
    let command = flight.trim.command;
    let (first, _) = flight.step(Some(&command));
    assert!((first.specific_force - felt).length() < 1e-9, "{}", first.specific_force);
    assert!(first.rates.length() < 1e-12, "{}", first.rates);
}

/// Its inertia, the default's: the yaml's Jx, Jy, Jz, and its Jxz of 0.06 as the tensor holds it.
fn inertia() -> DMat3 {
    DMat3::from_cols_array_2d(&[[0.24855, 0.0, -0.06], [0.0, 0.3784, 0.0], [-0.06, 0.0, 0.618]])
}

/// What one step of `dt` at 400 Hz moves a surface of the `change` it is told: its lag closes
/// 1 − e^(−dt/τ) of it, 0.2212 with τ = 0.01 s.
fn first_step_of(change: f64) -> f64 {
    change * (1.0 - (-0.0025f64 / 0.01).exp())
}

#[test]
fn from_trim_each_control_starts_turning_it_as_its_moment_over_its_inertia_says() {
    // Over the first step its rates are nothing, so the moment is the surface's alone: for the
    // aileron (C_lδa, C_nδa) = (0.17, −0.011) times ½ρV²S b δa about the front and down, for the
    // elevator C_mδe = −0.99 times ½ρV²S c δe about the right, and for the rudder (C_lδr, C_nδr) =
    // (0.0024, −0.069) times ½ρV²S b δr. It spins up at J⁻¹ of that: J's product couples roll and
    // yaw. A tenth more of each: (2.949, 0, 0.211), (0, −1.252, 0) and (−0.075, 0, −0.480) rad/s².
    let (span, chord) = (2.08, 0.235);
    let delta = first_step_of(TENTH);
    let moments = [
        DVec3::new(PRESSURE * span * 0.17 * delta, 0.0, PRESSURE * span * -0.011 * delta),
        DVec3::new(0.0, PRESSURE * chord * -0.99 * delta, 0.0),
        DVec3::new(PRESSURE * span * 0.0024 * delta, 0.0, PRESSURE * span * -0.069 * delta),
    ];
    let by_hand = [DVec3::new(2.949, 0.0, 0.211), DVec3::new(0.0, -1.252, 0.0), DVec3::new(-0.075, 0.0, -0.480)];
    let changes: [fn(&mut Command, f64); 3] =
        [|command, by| command.aileron += by, |command, by| command.elevator += by, |command, by| command.rudder += by];
    for ((moment, by_hand), change) in moments.into_iter().zip(by_hand).zip(changes) {
        let expected = inertia().inverse() * moment;
        assert!((expected - by_hand).length() < 1e-3, "{expected}");
        for by in [0.1, -0.1] {
            let mut flight = Flight::new(1.0 / 400.0, 0.0);
            let mut command = flight.trim.command;
            change(&mut command, by);
            let (_, spin_up) = flight.step(Some(&command));
            let expected = 10.0 * by * expected;
            assert!((spin_up - expected).length() < 1e-3 * expected.length(), "{spin_up} against {expected}");
        }
    }
}

#[test]
fn a_step_of_aileron_rolls_it_the_way_the_wire_says_at_the_rate_its_roll_damping_allows_and_it_turns() {
    // Its roll damping, C_lp p b / 2V, meets its aileron's C_lδa δa at p = (C_lδa / −C_lp)(2V / b) δa:
    // (0.17 / 0.51)(40 / 2.08)(0.0698) = 0.4475 rad/s. It closes on that in a time constant of
    // J / (½ρV²S b² (−C_lp) / 2V) = 0.034 s, J being its roll inertia, 0.243 to 0.249 kg m² as its
    // yaw is free or held; and the aileron's own lag is 0.01 s. So by 0.1 s it rolls at
    // 1 − e^(−0.09 / 0.034) = 0.93 of that, a little less as the yaw it makes holds it back: from
    // 0.9 to 1.0 of it. Banked, it turns the way it rolls.
    let steady = 0.17 / 0.51 * (40.0 / 2.08) * TENTH;
    assert!((steady - 0.4475).abs() < 1e-4, "{steady}");
    for by in [0.1, -0.1] {
        let mut flight = Flight::new(1.0 / 400.0, 0.0);
        let mut command = flight.trim.command;
        command.aileron += by;
        let rolling = flight.fly(Some(&command), 0.1).rates.x * by.signum();
        assert!((0.9 * steady..=steady).contains(&rolling), "{rolling} rad/s, aileron {by}");
        let (yaw, _, roll) = angles(&flight.fly(Some(&command), 2.0));
        assert!(roll * by > 0.0 && yaw * by > 0.0, "rolled {roll} and turned {yaw}, aileron {by}");
    }
}

#[test]
fn a_step_of_elevator_pitches_it_the_way_the_wire_says_at_the_rate_its_short_period_settles_on() {
    // At constant speed the short period settles where the pitching moment is nothing and the
    // lift's change curves its path at the pitch rate q, mV q = ΔL:
    //   C_mα α + C_mq q ĉ + C_mδe δe = 0,   mV q = ½ρV²S (C_Lα α + C_Lq q ĉ + C_Lδe δe),   ĉ = c / 2V
    // so q = ½ρV²S (C_Lδe − C_Lα C_mδe / C_mα) δe / (mV + ½ρV²S ĉ (C_Lα C_mq / C_mα − C_Lq))
    //      = 131.89 (0.13 − 5.61 · 0.99 / 2.74) δe / (90 + 131.89 · 0.005875 · (5.61 · 38.21 / 2.74 − 7.95))
    //      = −1.732 δe = −0.1209 rad/s for a tenth more, nose down. ω = 19 rad/s and ζ = 0.7 settle
    // it in about 0.3 s; by 0.5 s its slower phugoid has moved it by about 1%.
    let c_hat = 0.235 / 40.0;
    let gain = PRESSURE * (0.13 - 5.61 * 0.99 / 2.74) / (90.0 + PRESSURE * c_hat * (5.61 * 38.21 / 2.74 - 7.95));
    let steady = gain * TENTH;
    assert!((steady + 0.1209).abs() < 1e-4, "{steady}");
    for by in [0.1, -0.1] {
        let mut flight = Flight::new(1.0 / 400.0, 0.0);
        let mut command = flight.trim.command;
        command.elevator += by;
        let moving = flight.fly(Some(&command), 0.5);
        let pitching = moving.rates.y * by.signum();
        assert!((pitching / steady - 1.0).abs() < 0.05, "{pitching} rad/s against {steady}, elevator {by}");
        let (_, pitch, _) = angles(&moving);
        assert!((pitch - flight.trim.angle_of_attack) * by < 0.0, "pitched {pitch}, elevator {by}");
    }
}

#[test]
fn a_step_of_rudder_turns_its_nose_the_way_the_wire_says() {
    // Positive rudder, nose left: it starts to yaw as its moment says (above), and the sideslip
    // that makes rolls it the same way through its dihedral, C_lβ = −0.13, so it turns.
    for by in [0.1, -0.1] {
        let mut flight = Flight::new(1.0 / 400.0, 0.0);
        let mut command = flight.trim.command;
        command.rudder += by;
        let yawing = flight.fly(Some(&command), 0.1).rates.z;
        let (yaw, _, roll) = angles(&flight.fly(Some(&command), 1.0));
        assert!(yawing * by < 0.0 && yaw * by < 0.0 && roll * by < 0.0, "{yawing} rad/s, {yaw}, {roll}, rudder {by}");
    }
}

#[test]
fn hearing_nothing_it_glides_losing_energy_every_step_at_about_the_rate_a_steady_glide_does() {
    // Told nothing, its throttle closes and its surfaces centre. Its lift is square to its way
    // through still air and does no work, its drag and side force take energy, and its propeller
    // pushes nothing: so its energy, ½v² + g × height a kilogram, falls every step.
    //
    // Centred, its pitching moment is nothing at α = C_m0 / −C_mα = 0.0493 rad, where
    // C_L = 0.506 + 5.61 α = 0.782 and C_D = 0.043 + C_L² / (π 0.9 · 8.32) = 0.0690: L/D = 11.3,
    // a glide at 0.088 rad, held up at V² = 2 m g cos γ / (ρ S C_L), 13.06 m/s, sinking 1.15 m/s.
    // That takes g × 1.15 = 11.3 W a kilogram. From 20 m/s it first pitches up, stalls and swings
    // in its phugoid, which costs more: over 30 s it loses energy at that rate to within 30%.
    let glide = 11.26;
    for rate in [400.0, 100.0] {
        let mut flight = Flight::new(1.0 / rate, 0.0);
        let energy = |moving: &Motion| 0.5 * moving.velocity.length_squared() - GRAVITY * (moving.position.z + 200.0);
        let mut before = energy(&flight.world.motion(flight.body).unwrap());
        let start = before;
        for step in 1..=(30.0 * rate) as usize {
            let (moving, _) = flight.step(None);
            let now = energy(&moving);
            assert!(now < before, "{now} J/kg after {before} at step {step}, {rate} Hz");
            before = now;
        }
        let losing = (start - before) / 30.0;
        assert!((losing / glide - 1.0).abs() < 0.3, "{losing} W/kg at {rate} Hz");
    }
}

#[test]
fn away_from_its_trim_the_worlds_step_is_first_order_halving_its_error_as_the_step_halves() {
    // Kicked alike at each rate, by the angular impulse J (0, 0.1, 0) over its first step, from the
    // trim at 20 m/s, and flown 10 s on its trim's command. A step of h is off by about C h of what
    // smaller steps converge on, for a step of first order: so the gap between h and h / 2 is
    // C h / 2, and halves as h does.
    let speeds = |rate: f64| {
        let mut flight = Flight::new(1.0 / rate, 0.0);
        let (command, inertia) = (flight.trim.command, inertia());
        let mut sampled = Vec::new();
        for step in 1..=(10.0 * rate) as usize {
            let before = flight.world.motion(flight.body).unwrap();
            let dt = flight.world.dt();
            let Actuation::Wrench(mut made) =
                fixed_wing::step(&flight.settings, &mut flight.state, &before, Some(&command), dt)
            else {
                panic!("a fixed wing is pushed")
            };
            if step == 1 {
                made.torque += inertia * DVec3::new(0.0, 0.1, 0.0) / dt;
            }
            flight.world.actuate(flight.body, &Actuation::Wrench(made));
            flight.world.step();
            // Every hundredth of a second, a time each rate steps to.
            if step % (rate / 100.0) as usize == 0 {
                sampled.push(flight.world.motion(flight.body).unwrap().velocity.length());
            }
        }
        sampled
    };
    let runs: Vec<Vec<f64>> = [100.0, 200.0, 400.0, 800.0].map(speeds).into();
    let gaps: Vec<f64> = runs
        .windows(2)
        .map(|pair| pair[0].iter().zip(&pair[1]).map(|(one, half)| (one - half).abs()).fold(0.0, f64::max))
        .collect();
    for pair in gaps.windows(2) {
        let ratio = pair[0] / pair[1];
        assert!((ratio - 2.0).abs() < 0.2, "gaps {gaps:?}");
    }
    // And they are the step's, not rounding's: 8 · 10⁻⁵ m/s between 100 and 200 Hz.
    assert!(gaps[0] > 1e-6, "gaps {gaps:?}");
}
