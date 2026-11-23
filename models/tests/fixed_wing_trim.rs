//! A fixed wing trimmed for straight and level flight, and flown from there on the free rigid
//! body: held, disturbed, and moved by each of its controls.
use glam::{DVec3, EulerRot};
use triq_models::earth::GRAVITY;
use triq_models::fixed_wing::aerodynamics::Flow;
use triq_models::fixed_wing::{self, Command, Longitudinal, Settings, Trim, propeller};
use triq_models::{Actuation, Motion, Wrench, rigid};

/// A step of the physics world that will fly it: 400 a second.
const DT: f64 = 0.0025;

fn wrench_of(actuation: Actuation) -> Wrench {
    let Actuation::Wrench(wrench) = actuation else { panic!("a fixed wing is pushed: {actuation:?}") };
    wrench
}

/// Flown from `trim` on the free body for `seconds` with `command`, seeing each motion and when.
fn fly(trim: &Trim, start: Motion, command: &Command, seconds: f64, mut each: impl FnMut(f64, &Motion)) -> Motion {
    let settings = Settings::default();
    let blueprint = fixed_wing::blueprint(&settings).unwrap();
    let mut state = trim.state;
    let steps = (seconds / DT).round() as usize;
    (1..=steps).fold(start, |motion, index| {
        let made = wrench_of(fixed_wing::step(&settings, &mut state, &motion, Some(command), DT));
        let next = rigid::step(blueprint.mass, blueprint.inertia, &motion, &made, DVec3::new(0.0, 0.0, GRAVITY), DT);
        each(index as f64 * DT, &next);
        next
    })
}

/// Its yaw, pitch and roll: about down, then the right that leaves, then the front.
fn angles(motion: &Motion) -> (f64, f64, f64) {
    motion.attitude.to_euler(EulerRot::ZYX)
}

#[test]
fn trimmed_at_15_20_and_25_m_s_its_wrench_and_its_weight_leave_nothing_over() {
    let settings = Settings::default();
    for airspeed in [15.0, 20.0, 25.0] {
        let trim = fixed_wing::trim(&settings, airspeed, GRAVITY).unwrap();
        let mut state = trim.state;
        let made = wrench_of(fixed_wing::step(&settings, &mut state, &trim.motion, Some(&trim.command), DT));
        let weight = trim.motion.attitude.inverse() * DVec3::new(0.0, 0.0, 4.5 * GRAVITY);
        assert!((made.force + weight).length() < 1e-9, "{airspeed} m/s: {} over", made.force + weight);
        assert!(made.torque.length() < 1e-9, "{airspeed} m/s: {} over", made.torque);
        // Its surfaces are already where its command holds them.
        assert_eq!(state, trim.state, "{airspeed} m/s");
        let Command { aileron, elevator, rudder, throttle } = trim.command;
        assert!(
            [aileron, elevator, rudder].iter().all(|surface| surface.abs() <= 1.0) && (0.0..=1.0).contains(&throttle)
        );
        // Level, at the airspeed, its nose to the north, with no sideslip, turning not at all.
        let Motion { position, velocity, attitude, rates, specific_force } = trim.motion;
        assert!(velocity.z.abs() < 1e-12 && (velocity.length() - airspeed).abs() < 1e-12, "{velocity}");
        let flow = Flow::of(attitude.inverse() * velocity);
        assert!(flow.sideslip.abs() < 1e-12 && (flow.angle_of_attack - trim.angle_of_attack).abs() < 1e-12);
        let (yaw, _, roll) = angles(&trim.motion);
        assert!(yaw.abs() < 1e-12 && (roll - trim.bank).abs() < 1e-12, "{yaw} {roll}");
        assert_eq!((position, rates), (DVec3::ZERO, DVec3::ZERO));
        assert!((specific_force - made.force / 4.5).length() < 1e-12, "{specific_force}");
    }
}

#[test]
fn at_20_m_s_its_trim_is_what_a_hand_works_out() {
    let settings = Settings::default();
    let trim = fixed_wing::trim(&settings, 20.0, GRAVITY).unwrap();
    // Lengthwise, roughly: lift carries the weight and nothing pitches it, the propeller's share
    // and the drag's left out. With ½ ρ V² S = 131.89 N, m g / (½ ρ V² S) = 0.3347, and
    //   0.506 + 5.61 α + 0.13 δe = 0.3347   and   0.135 − 2.74 α − 0.99 δe = 0
    // give α = −0.0360 rad and δe = 0.2360 rad: the nose a little down, held there by the
    // elevator against C_m0.
    let elevator = trim.command.elevator * settings.max_elevator;
    assert!((trim.angle_of_attack + 0.0360).abs() < 0.0360 * 0.03, "{}", trim.angle_of_attack);
    assert!((elevator - 0.2360).abs() < 0.2360 * 0.02, "{elevator}");
    // Sideways, exactly: with no sideslip and no rates only the surfaces answer the propeller's
    // torque Q, which rolls it left, and nothing may yaw it:
    //   ½ ρ V² S b (0.17 δa + 0.0024 δr) = Q   and   −0.011 δa − 0.069 δr = 0,
    // and the bank carries the side force they make: ½ ρ V² S (0.075 δa + 0.19 δr) + m g cos θ sin φ = 0.
    let (_, pitch, _) = angles(&trim.motion);
    let air = trim.motion.attitude.inverse() * trim.motion.velocity;
    let torque = propeller::at(&settings, trim.command.throttle, air.x).torque;
    let (pressure, span) = (0.5 * 1.2682 * 400.0 * 0.52, 2.08);
    let rolling = torque / (pressure * span);
    let determinant = 0.17 * -0.069 - 0.0024 * -0.011;
    let (aileron, rudder) = (rolling * -0.069 / determinant, rolling * 0.011 / determinant);
    let bank = (-pressure * (0.075 * aileron + 0.19 * rudder) / (4.5 * GRAVITY * pitch.cos())).asin();
    assert!(torque > 0.1 && aileron > 0.0 && rudder < 0.0 && bank < 0.0, "{torque} {aileron} {rudder} {bank}");
    assert!((trim.command.aileron * settings.max_aileron - aileron).abs() < 1e-9, "{:?}", trim.command);
    assert!((trim.command.rudder * settings.max_rudder - rudder).abs() < 1e-9, "{:?}", trim.command);
    assert!((trim.bank - bank).abs() < 1e-9, "{} against {bank}", trim.bank);
}

#[test]
fn it_cannot_be_trimmed_slower_than_it_stalls_or_faster_than_its_propeller_pushes() {
    // At 8 m/s, m g / (½ ρ V² S) = 2.09, more than its most lift, 1.29: whatever balances it
    // there is a stall. At 31 m/s, ½ ρ V² S = 316.9 N; lift for weight and no pitching moment,
    // as at 20 m/s, take α = −0.073 and δe = 0.339 rad, and C_D = 0.043 + 0.0954² / 23.52
    // + 0.0135 · 0.339 = 0.0480: 15.2 N of drag, more than the 11.7 N its propeller makes at
    // full throttle there. At 40 m/s, past the advance ratio of no thrust, it makes nothing.
    let settings = Settings::default();
    for (airspeed, why) in [(8.0, "stalled"), (31.0, "throttle"), (40.0, "balance")] {
        let reason = fixed_wing::trim(&settings, airspeed, GRAVITY).map(|trim| trim.command).expect_err("no trim");
        assert!(reason.contains(&format!("cannot fly straight and level at {airspeed} m/s")), "{reason}");
        assert!(reason.contains(why), "{airspeed} m/s: {reason}");
    }
    for airspeed in [0.0, -20.0, f64::NAN, f64::INFINITY] {
        let reason = fixed_wing::trim(&settings, airspeed, GRAVITY).map(|trim| trim.command).expect_err("no airspeed");
        assert!(reason.contains("airspeed"), "{reason}");
    }
    // At 20 m/s it needs δe = 0.236 rad, worked out above: an elevator that turns 0.1 rad is not enough.
    let small = Settings { max_elevator: 0.1, ..Settings::default() };
    let reason = fixed_wing::trim(&small, 20.0, GRAVITY).map(|trim| trim.command).expect_err("too little elevator");
    assert!(reason.contains("elevator 2.3"), "{reason}");
    for gravity in [-9.81, f64::NAN, f64::INFINITY] {
        let reason = fixed_wing::trim(&settings, 20.0, gravity).map(|trim| trim.command).expect_err("no gravity");
        assert!(reason.contains("gravity"), "{reason}");
    }
    let bad = Settings { wing_span: -2.08, ..Settings::default() };
    let reason = fixed_wing::trim(&bad, 20.0, GRAVITY).map(|trim| trim.command).expect_err("no aircraft");
    assert!(reason.contains("wing_span"), "{reason}");
}

#[test]
fn a_trim_at_or_past_either_stall_angle_is_a_stall_and_refused() {
    // Below about 10.3 m/s no angle of attack short of the stall carries its weight. Past the
    // stall the flat plate's lift grows again, to its most at 54.7°, and the propeller can hold
    // up the rest: with the Anaconda's own XFLR5 pitching coefficients (the params folder's
    // xflr5_anaconda_dynamics.yaml), the forces and moments balance at 8 m/s near 53°. That is
    // not flight, and neither is the balance the defaults find from 8.1 to 8.75 m/s.
    let xflr5 = Settings {
        pitch: Longitudinal { zero: 0.00341, alpha: -1.04911, pitch_rate: -13.35474, elevator: -1.517 },
        ..Settings::default()
    };
    let reason = fixed_wing::trim(&xflr5, 8.0, GRAVITY).map(|trim| trim.angle_of_attack).expect_err("a deep stall");
    assert!(reason.contains("stalled"), "{reason}");
    for airspeed in [8.1, 8.4, 8.75] {
        let reason =
            fixed_wing::trim(&Settings::default(), airspeed, GRAVITY).map(|trim| trim.command).expect_err("stalled");
        assert!(reason.contains("stalled"), "{airspeed} m/s: {reason}");
    }
    // Either way: with its negative stall moved up to −0.02 rad, 25 m/s, which wants α near
    // −0.058 by the hand sums above, takes it past that.
    let shallow = Settings { negative_stall_angle: -0.02, ..Settings::default() };
    let reason = fixed_wing::trim(&shallow, 25.0, GRAVITY).map(|trim| trim.command).expect_err("stalled below");
    assert!(reason.contains("stalled"), "{reason}");
    // At 20 m/s the XFLR5 coefficients trim well short of the stall, with less elevator: their
    // C_m0 is 0.003, where the yaml's is 0.135.
    let trim = fixed_wing::trim(&xflr5, 20.0, GRAVITY).unwrap();
    assert!(trim.angle_of_attack.abs() < 0.05 && trim.command.elevator.abs() < 0.1, "{trim:?}");
}

#[test]
fn trimmed_under_another_gravity_it_carries_that_weight() {
    // On the Moon, 1.62 m/s², at 20 m/s: lift for a sixth of the weight wants α near
    // (0.0553 − 0.5237) / 5.2502 = −0.0892 rad, by the hand sums above with m g / (½ρV²S) = 0.0553.
    let trim = fixed_wing::trim(&Settings::default(), 20.0, 1.62).unwrap();
    let mut state = trim.state;
    let made = wrench_of(fixed_wing::step(&Settings::default(), &mut state, &trim.motion, Some(&trim.command), DT));
    let weight = trim.motion.attitude.inverse() * DVec3::new(0.0, 0.0, 4.5 * 1.62);
    assert!((made.force + weight).length() < 1e-9 && made.torque.length() < 1e-9, "{made:?}");
    assert!((trim.angle_of_attack + 0.0892).abs() < 0.0892 * 0.03, "{}", trim.angle_of_attack);
}

#[test]
fn flown_from_trim_for_30_s_it_holds_its_height_its_speed_and_its_heading() {
    // The trim leaves less than 10⁻⁹ N and N m over: accelerations under 2.3 · 10⁻¹⁰ m/s² and
    // 4.2 · 10⁻⁹ rad/s² (its least inertia is 0.24 kg m²), which in 30 s move it 10⁻⁷ m, change
    // its speed by 7 · 10⁻⁹ m/s and turn it 2 · 10⁻⁶ rad. Its one mode that grows, the spiral,
    // doubles in about 11 s and could make that 7 times as much. So 10⁻⁵ m, 10⁻⁵ m/s and
    // 10⁻⁴ rad hold whatever a trim within that can do, with room, and are crossed by a trim off
    // by 10⁻⁶ N or N m, which moves it 10⁻⁴ m and turns it 2 · 10⁻³ rad in that time.
    let trim = fixed_wing::trim(&Settings::default(), 20.0, GRAVITY).unwrap();
    let end = fly(&trim, trim.motion, &trim.command, 30.0, |_, _| {});
    let (start_yaw, end_yaw) = (angles(&trim.motion).0, angles(&end).0);
    assert!((end.position.z - trim.motion.position.z).abs() < 1e-5, "{} m", end.position.z);
    assert!((end.velocity.length() - 20.0).abs() < 1e-5, "{} m/s", end.velocity.length());
    assert!((end_yaw - start_yaw).abs() < 1e-4, "{end_yaw} rad");
    // It went 600 m.
    assert!((end.position.truncate().length() - 600.0).abs() < 1e-3, "{}", end.position);
}

#[test]
fn a_small_pitch_disturbance_dies_away_in_its_short_period_and_its_phugoid() {
    // Kicked to a pitch rate of 0.1 rad/s at 20 m/s.
    let trim = fixed_wing::trim(&Settings::default(), 20.0, GRAVITY).unwrap();
    let kicked = Motion { rates: DVec3::new(0.0, 0.1, 0.0), ..trim.motion };
    let mut seen = Vec::new();
    fly(&trim, kicked, &trim.command, 30.0, |time, motion| {
        seen.push((time, motion.rates.y, motion.velocity.length() - 20.0))
    });

    // The short period, at constant speed, with pitch stiffness M_α = ½ρV²Sc C_mα / J_y, pitch
    // damping M_q = ½ρV²Sc C_mq (c / 2V) / J_y, and the lift's Z_α = ½ρV²S C_Lα / (mV) and
    // Z_q = ½ρV²S C_Lq (c / 2V) / (mV), rings as s² + (Z_α − M_q) s + (−Z_α M_q − M_α (1 − Z_q)) = 0:
    // ω² = 360.2, ζω = 13.30, so half of its period is π / √(ω² − (ζω)²) = 0.232 s.
    let pressure: f64 = 0.5 * 1.2682 * 400.0 * 0.52;
    let half_chord_over_speed = 0.235 / 40.0;
    let m_alpha = pressure * 0.235 * -2.74 / 0.3784;
    let m_q = pressure * 0.235 * -38.21 * half_chord_over_speed / 0.3784;
    let (z_alpha, z_q) = (pressure * 5.61 / 90.0, pressure * 7.95 * half_chord_over_speed / 90.0);
    let (squared, damping) = (-z_alpha * m_q - m_alpha * (1.0 - z_q), (z_alpha - m_q) / 2.0);
    let half_period = std::f64::consts::PI / (squared - damping * damping).sqrt();
    assert!((squared - 360.2).abs() < 0.1 && (damping - 13.30).abs() < 0.01 && (half_period - 0.232).abs() < 1e-3);
    // Its pitch rate crosses zero twice within that half period of each other, and after a
    // second all that is left is the phugoid's slow pitching.
    let crossings = crossings(seen.iter().map(|&(time, rate, _)| (time, rate)));
    let seen_half = crossings[1] - crossings[0];
    assert!((seen_half / half_period - 1.0).abs() < 0.05, "{seen_half} s against {half_period} s");
    assert!(seen.iter().filter(|(time, ..)| *time > 1.0).all(|(_, rate, _)| rate.abs() < 1e-3));

    // The phugoid: Lanchester's √2 g / V = 0.694 rad/s if the angle of attack were held. This
    // aircraft's pitch damping holds its nose back as its path curves, by M_q / M_α of the pitch
    // rate, which takes lift away; with the lift of its pitch rate, that is as if its mass were
    // 1 + ρ S c (C_Lα C_mq / C_mα − C_Lq) / 4m = 1.605 times as much, at any speed, and
    // ω = 0.694 / √1.605 = 0.548 rad/s. Successive extremes of its speed are π / ω_d apart and
    // shrink by e^(−σ π / ω_d), with ω² = ω_d² + σ².
    let heavier: f64 = 1.0 + 1.2682 * 0.52 * 0.235 * (5.61 * -38.21 / -2.74 - 7.95) / (4.0 * 4.5);
    let estimate = 2f64.sqrt() * GRAVITY / 20.0 / heavier.sqrt();
    assert!((heavier - 1.605).abs() < 1e-3 && (estimate - 0.548).abs() < 1e-3, "{heavier} {estimate}");
    let extremes = extremes(seen.iter().filter(|(time, ..)| *time > 1.0).map(|&(time, _, speed)| (time, speed)));
    let ((first_time, first), (second_time, second)) = (extremes[0], extremes[1]);
    let apart = second_time - first_time;
    let (damped, decay) = (std::f64::consts::PI / apart, (first / second).abs().ln() / apart);
    let natural = damped.hypot(decay);
    assert!(first < 0.0 && second > 0.0 && decay > 0.0, "{extremes:?}");
    assert!((natural / estimate - 1.0).abs() < 0.03, "ω {natural} against {estimate}: ω_d {damped}, σ {decay}");
    // And it dies away: over the last five seconds its speed is within a hundredth of its first
    // swing of where it was.
    let late = seen.iter().filter(|(time, ..)| *time > 25.0).map(|(.., speed)| speed.abs()).fold(0.0, f64::max);
    assert!(late < 0.01 * first.abs(), "{late} against {first}");
}

#[test]
fn from_trim_each_control_moves_it_the_way_the_wire_says() {
    // A tenth more of each, against the same flight left trimmed. Positive aileron rolls it
    // right, positive elevator pitches its nose down, positive rudder turns its nose left, and
    // more throttle speeds it up; less of each does the opposite.
    let trim = fixed_wing::trim(&Settings::default(), 20.0, GRAVITY).unwrap();
    let left_alone = fly(&trim, trim.motion, &trim.command, 0.25, |_, _| {});
    let after = |change: fn(&mut Command, f64), by: f64, seconds: f64| {
        let mut command = trim.command;
        change(&mut command, by);
        fly(&trim, trim.motion, &command, seconds, |_, _| {})
    };
    for by in [0.1, -0.1] {
        let rolled = after(|command, by| command.aileron += by, by, 0.25);
        assert!(by * (rolled.rates.x - left_alone.rates.x) > 0.0, "aileron {by}: {}", rolled.rates);
        let pitched = after(|command, by| command.elevator += by, by, 0.25);
        assert!(by * (pitched.rates.y - left_alone.rates.y) < 0.0, "elevator {by}: {}", pitched.rates);
        let yawed = after(|command, by| command.rudder += by, by, 0.25);
        assert!(by * (yawed.rates.z - left_alone.rates.z) < 0.0, "rudder {by}: {}", yawed.rates);
        let sped = after(|command, by| command.throttle += 2.0 * by, by, 2.0);
        assert!(by * (sped.velocity.length() - 20.0) > 0.0, "throttle {by}: {} m/s", sped.velocity.length());
    }
}

/// When `signal` crosses zero, found between samples by a straight line.
fn crossings(signal: impl Iterator<Item = (f64, f64)>) -> Vec<f64> {
    let samples: Vec<(f64, f64)> = signal.collect();
    samples
        .windows(2)
        .filter(|pair| pair[0].1.signum() != pair[1].1.signum())
        .map(|pair| {
            let ((t0, v0), (t1, v1)) = (pair[0], pair[1]);
            t0 + (t1 - t0) * v0 / (v0 - v1)
        })
        .collect()
}

/// Where `signal` is at its largest or its least among its neighbours, and how much.
fn extremes(signal: impl Iterator<Item = (f64, f64)>) -> Vec<(f64, f64)> {
    let samples: Vec<(f64, f64)> = signal.collect();
    samples
        .windows(3)
        .filter(|three| (three[1].1 - three[0].1) * (three[2].1 - three[1].1) < 0.0)
        .map(|three| three[1])
        .collect()
}
