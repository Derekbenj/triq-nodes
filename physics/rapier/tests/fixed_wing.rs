//! A fixed wing as a node: spawned by name at a speed, trimmed for it, driven by the surfaces it
//! hears until they are older than its timeout, listed, given new settings and removed.
#[path = "support/bench.rs"]
mod bench;

use bench::*;
use glam::{DQuat, DVec3};
use serde_json::{Value, json};
use triq::prelude::*;
use triq_message_types::{self as wire, shapes};
use triq_models::fixed_wing::{self, Trim, propeller};
use triq_physics_rapier::world::GRAVITY;
use triq_physics_rapier::{FIXED_WING, Physics, WorldSettings, offer};

/// The steps it acts on what it heard: its timeout of 0.25 s at 400 steps a second.
const PATIENCE: usize = 100;

/// The default fixed wing's trim at `speed`, against the world's gravity.
fn trimmed(speed: f64) -> Trim {
    fixed_wing::trim(&fixed_wing::Settings::default(), speed, GRAVITY).unwrap()
}

/// A trim's command, as the wire's surfaces.
fn surfaces(trim: &Trim) -> wire::Surfaces {
    let fixed_wing::Command { aileron, elevator, rudder, throttle } = trim.command;
    wire::Surfaces { time: 0.0, aileron, elevator, rudder, throttle }
}

/// A fixed wing called `plane` with `settings`, and the bench that tells it its surfaces and hears it.
fn plane(runtime: &Runtime, settings: Value) -> triq::Result<Bench> {
    let bench = Bench::new(runtime)?;
    runtime.spawn_kind(FIXED_WING, "plane", Placement::Dedicated, settings)?;
    runtime.connect("bench/surfaces", "plane/surfaces")?;
    listen(runtime, "plane")?;
    Ok(bench)
}

/// Tell it `told`, step the world, and hear how it moves.
fn tell(physics: &mut Physics, bench: &Bench, told: wire::Surfaces) -> triq::Result<wire::Motion> {
    bench.surfaces.send(told)?;
    Ok(next_state(physics, bench))
}

fn vector(array: [f64; 3]) -> DVec3 {
    DVec3::from_array(array)
}

/// What an accelerometer on a body that moves as `state` says feels, if it neither speeds up nor
/// turns: only what holds it up, one g upward, along its own axes.
fn held_up(state: &wire::Motion) -> DVec3 {
    DQuat::from_array(state.attitude).inverse() * DVec3::new(0.0, 0.0, -GRAVITY)
}

/// That `first`, a step on from a start at `position` facing `yaw` and trimmed as `trim`, is where
/// that start goes, moving as it does: the trim, which faces north, turned to the yaw.
fn assert_trimmed_from(first: &wire::Motion, position: DVec3, yaw: f64, trim: &Trim) {
    let facing = DQuat::from_rotation_z(yaw);
    let velocity = facing * trim.motion.velocity;
    let at = format!("facing {yaw}: {first:?}");
    assert!(DQuat::from_array(first.attitude).abs_diff_eq(facing * trim.motion.attitude, 1e-12), "{at}");
    assert!((vector(first.velocity) - velocity).length() < 1e-9, "{at}");
    assert!((vector(first.position) - (position + velocity * DT)).length() < 1e-9, "{at}");
    // Its surfaces start where the trim holds them, so it neither turns nor speeds up: centred,
    // its elevator's lag would have pitched it up at 0.04 rad/s in the step.
    assert!(vector(first.rates).length() < 1e-9, "{at}");
    assert!((vector(first.specific_force) - held_up(first)).length() < 1e-9, "{at}");
}

#[test]
fn spawned_at_a_speed_it_starts_trimmed_for_it_turned_to_its_yaw_and_is_listed_as_large_as_its_span() -> triq::Result {
    let runtime = Runtime::new(&unique("trimmed"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = plane(&runtime, json!({ "position": [10.0, 0.0, -100.0], "yaw": -2.5, "speed": 20.0 }))?;
    let trim = trimmed(20.0);
    let first = tell(&mut physics, &bench, surfaces(&trim))?;
    assert_eq!(first.time, DT);
    assert_trimmed_from(&first, DVec3::new(10.0, 0.0, -100.0), -2.5, &trim);
    let mounts = next_mounts(&bench);
    assert_eq!((mounts.count, mounts.get(0)), (1, Some(&first)));
    // It collides as its fuselage, 1.2 m long; its wing is 2.08 m from tip to tip.
    bench.lists();
    let (_, list) = next_list(&mut physics, &bench);
    let listed = listed(&list, "plane").expect("listed");
    assert_eq!((listed.shape, listed.size), (shapes::FIXED_WING, 2.08));
    bench.states();
    // Facing any way: a yaw past a turn is the same yaw.
    for (north, yaw) in [(200.0, 4.0), (400.0, 0.7), (600.0, 4.0 - std::f64::consts::TAU)] {
        runtime.set_params("plane", json!({ "position": [north, 0.0, -100.0], "yaw": yaw, "speed": 20.0 }))?;
        let first = tell(&mut physics, &bench, surfaces(&trim))?;
        assert_trimmed_from(&first, DVec3::new(north, 0.0, -100.0), yaw, &trim);
    }
    Ok(())
}

#[test]
fn spawned_on_the_ground_at_a_speed_it_rests_its_lowest_point_on_it_and_skims_it_trimmed() -> triq::Result {
    // Pitched as its trim is, θ = −0.0357 rad, its capsule's nose end is 0.5 |sin θ| = 0.0178 m
    // below its centre, and the capsule's radius, 0.1 m, below that: its centre rests 0.1178 m up.
    // Seated as though it were level, it would start 1.8 cm in the ground and be thrown out of it.
    let runtime = Runtime::new(&unique("ground"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = plane(&runtime, json!({ "position": [0.0, 0.0, 0.0], "speed": 20.0 }))?;
    let trim = trimmed(20.0);
    let (_, pitch, _) = trim.motion.attitude.to_euler(glam::EulerRot::ZYX);
    let resting = -(0.1 + 0.5 * pitch.sin().abs());
    assert!((resting + 0.1178).abs() < 1e-4, "{resting}");
    // Its wing holds it up, so the ground it touches pushes it not at all.
    for step in 0..40 {
        let skimming = tell(&mut physics, &bench, surfaces(&trim))?;
        let start = DVec3::new(0.0, 0.0, resting);
        let went = start + trim.motion.velocity * DT * f64::from(step + 1);
        assert!((vector(skimming.position) - went).length() < 1e-9, "{skimming:?} at step {step}");
        assert!((vector(skimming.velocity) - trim.motion.velocity).length() < 1e-9, "{skimming:?}");
        assert!((vector(skimming.specific_force) - held_up(&skimming)).length() < 1e-9, "{skimming:?}");
    }
    Ok(())
}

#[test]
fn it_is_drawn_as_large_as_the_longer_of_its_span_and_its_fuselage() -> triq::Result {
    let runtime = Runtime::new(&unique("long"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = plane(&runtime, json!({ "position": [0.0, 0.0, -100.0], "model": { "length": 3.0 } }))?;
    let (_, list) = next_list(&mut physics, &bench);
    assert_eq!(listed(&list, "plane").map(|plane| plane.size), Some(3.0));
    Ok(())
}

#[test]
fn spawned_at_no_speed_it_starts_level_and_still_and_falls() -> triq::Result {
    let runtime = Runtime::new(&unique("still"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = plane(&runtime, json!({ "position": [0.0, 0.0, -100.0], "yaw": 0.3 }))?;
    // Still, the air does nothing to it, and with nothing heard its throttle is closed: a step of
    // free fall, in which it feels nothing.
    let first = next_state(&mut physics, &bench);
    assert!(DQuat::from_array(first.attitude).abs_diff_eq(DQuat::from_rotation_z(0.3), 1e-12), "{first:?}");
    assert!((vector(first.velocity) - DVec3::new(0.0, 0.0, GRAVITY * DT)).length() < 1e-12, "{first:?}");
    assert!(vector(first.specific_force).length() < 1e-12, "{first:?}");
    Ok(())
}

#[test]
fn a_speed_it_cannot_be_trimmed_at_is_refused_with_the_trims_reason_and_no_body_is_made() -> triq::Result {
    let runtime = Runtime::new(&unique("stall"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    // Below about 10.3 m/s its wing cannot carry it short of the stall.
    let bench = plane(&runtime, json!({ "position": [0.0, 0.0, -100.0], "speed": 5.0 }))?;
    let (_, list) = next_list(&mut physics, &bench);
    assert!(listed(&list, "plane").is_none());
    let why = problem(&runtime, "plane").unwrap_or_default();
    assert!(why.contains("cannot fly straight and level at 5 m/s") && why.contains("stalled"), "{why}");
    // Given a speed it can be trimmed at, it is made.
    runtime.set_params("plane", json!({ "position": [0.0, 0.0, -100.0], "speed": 20.0 }))?;
    let (_, list) = next_list(&mut physics, &bench);
    let flying = listed(&list, "plane").expect("made").position;
    // Asked for a speed it cannot be trimmed at while it flies, it says why and flies on as it was.
    runtime.set_params("plane", json!({ "position": [0.0, 0.0, -100.0], "speed": 8.0 }))?;
    let (_, list) = next_list(&mut physics, &bench);
    let why = problem(&runtime, "plane").unwrap_or_default();
    assert!(why.contains("stalled") && why.contains("the settings before are kept"), "{why}");
    let went = listed(&list, "plane").expect("still listed").position;
    assert!(went[0] > flying[0], "{went:?} after {flying:?}");
    Ok(())
}

#[test]
fn each_surface_it_hears_turns_it_about_its_own_axis_the_way_the_wire_says() -> triq::Result {
    // A tenth more of a surface than its trim, from a new start trimmed at 20 m/s each time:
    // positive aileron rolls it right, positive elevator pitches its nose down, positive rudder
    // turns its nose left. Over the first step each mostly turns it about its own axis: from
    // the flight's tests, (2.949, 0, 0.211), (0, −1.252, 0) and (−0.075, 0, −0.480) rad/s².
    let runtime = Runtime::new(&unique("surfaces"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = plane(&runtime, json!({ "position": [0.0, 0.0, -100.0], "speed": 20.0 }))?;
    let trim = trimmed(20.0);
    tell(&mut physics, &bench, surfaces(&trim))?;
    let mut start = 0.0;
    let mut first_step_told = |change: &dyn Fn(&mut wire::Surfaces)| -> triq::Result<wire::Motion> {
        start += 100.0;
        runtime.set_params("plane", json!({ "position": [start, 0.0, -100.0], "speed": 20.0 }))?;
        let mut told = surfaces(&trim);
        change(&mut told);
        tell(&mut physics, &bench, told)
    };
    for by in [0.1f64, -0.1] {
        let rates = |state: wire::Motion| vector(state.rates) * by.signum();
        let rolled = rates(first_step_told(&|told| told.aileron += by)?);
        assert!(rolled.x > 0.0 && rolled.x > 10.0 * rolled.z.abs() && rolled.y.abs() < 1e-6, "{rolled}, aileron {by}");
        let pitched = rates(first_step_told(&|told| told.elevator += by)?);
        assert!(pitched.y < 0.0 && pitched.x.abs() < 1e-9 && pitched.z.abs() < 1e-9, "{pitched}, elevator {by}");
        let yawed = rates(first_step_told(&|told| told.rudder += by)?);
        assert!(yawed.z < 0.0 && yawed.z.abs() > 5.0 * yawed.x.abs() && yawed.y.abs() < 1e-6, "{yawed}, rudder {by}");
    }
    // Full throttle pushes it on from the first step by what its propeller makes more there, along
    // its front, over its 4.5 kg: the propeller settles at each step's throttle. The air comes along
    // its shaft at 20 cos α.
    let settings = fixed_wing::Settings::default();
    let shaft = (trim.motion.attitude.inverse() * trim.motion.velocity).x;
    let more =
        propeller::at(&settings, 1.0, shaft).thrust - propeller::at(&settings, trim.command.throttle, shaft).thrust;
    assert!(more > 10.0, "{more} N");
    let full = first_step_told(&|told| told.throttle = 1.0)?;
    // Along its front, what holds it up and the push; the roll its motor gives it turns nothing
    // about its front.
    let pushed = full.specific_force[0] - held_up(&full).x;
    assert!((pushed - more / 4.5).abs() < 1e-6, "{pushed} m/s² against {}", more / 4.5);
    Ok(())
}

#[test]
fn it_flies_on_what_it_heard_until_its_timeout_and_then_its_throttle_closes_and_it_glides() -> triq::Result {
    let runtime = Runtime::new(&unique("glide"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = plane(&runtime, json!({ "position": [0.0, 0.0, -100.0], "speed": 20.0 }))?;
    let trim = trimmed(20.0);
    let mut states: Vec<wire::Motion> = Vec::new();
    for _ in 0..10 {
        states.push(tell(&mut physics, &bench, surfaces(&trim))?);
    }
    while states.len() < 10 + PATIENCE + 10 {
        states.push(next_state(&mut physics, &bench));
    }
    // The last it heard, at the tenth step, holds it trimmed for its timeout, to the step before
    // this one. Then its throttle
    // closes: its propeller's push, which held its drag of ½ρV²S C_D = 131.89 · 0.050 = 6.6 N, goes,
    // and it slows at 1.47 m/s² less what its elevator, starting to centre, takes off its drag.
    let first_unheard = 9 + PATIENCE;
    for (step, state) in states.iter().enumerate() {
        let off = vector(state.specific_force) - held_up(state);
        if step < first_unheard {
            assert!(off.length() < 1e-9, "{off} at step {step}");
        } else if step == first_unheard {
            assert!(off.x < -1.0, "{off} at step {step}");
        }
    }
    // Centring its elevator, which held its nose down against C_m0, pitches it up.
    assert!(states[first_unheard + 5].rates[1] > 0.0, "{:?}", states[first_unheard + 5]);
    Ok(())
}

#[test]
fn new_model_settings_in_flight_keep_it_where_it_is_moving_as_it_is_with_its_surfaces() -> triq::Result {
    // Two worlds alike in every way, but that one's fixed wing is given a longer fuselage, which
    // changes nothing in the air. Each is told half an aileron more than its trim, rolling, so its
    // aileron is far from where a new start would put it.
    let (one, two) = (Runtime::new(&unique("longer"))?, Runtime::new(&unique("same"))?);
    let (mut first, mut second) = (offer(&one, WorldSettings::default())?, offer(&two, WorldSettings::default())?);
    let settings = json!({ "position": [0.0, 0.0, -100.0], "speed": 20.0 });
    let (changed, kept) = (plane(&one, settings.clone())?, plane(&two, settings)?);
    let mut rolling = surfaces(&trimmed(20.0));
    rolling.aileron += 0.5;
    for _ in 0..40 {
        assert_eq!(tell(&mut first, &changed, rolling)?, tell(&mut second, &kept, rolling)?);
    }
    one.set_params("plane", json!({ "position": [0.0, 0.0, -100.0], "speed": 20.0, "model": { "length": 1.4 } }))?;
    for step in 0..40 {
        let (remade, flown) = (tell(&mut first, &changed, rolling)?, tell(&mut second, &kept, rolling)?);
        let apart = (vector(remade.position) - vector(flown.position)).length()
            + (vector(remade.velocity) - vector(flown.velocity)).length()
            + (vector(remade.rates) - vector(flown.rates)).length();
        assert!(apart < 1e-9, "{remade:?} against {flown:?} at step {step}");
    }
    assert!(problem(&one, "plane").is_none(), "{:?}", problem(&one, "plane"));
    // Still drawn as large as its span, which is longer than its fuselage.
    changed.lists();
    let (_, list) = next_list(&mut first, &changed);
    assert_eq!(listed(&list, "plane").map(|plane| plane.size), Some(2.08));
    Ok(())
}

#[test]
fn a_new_model_in_flight_is_made_again_where_it_is_with_no_trim_but_a_new_start_must_be_trimmed() -> triq::Result {
    // 30 kg cannot be carried straight and level at 20 m/s: m g / ½ρV²S = 2.23, past its most lift
    // of 1.29. Made again in flight, it is not trimmed, only made heavier where it is.
    let runtime = Runtime::new(&unique("heavier"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = plane(&runtime, json!({ "position": [0.0, 0.0, -100.0], "speed": 20.0 }))?;
    let trim = trimmed(20.0);
    let mut flown = tell(&mut physics, &bench, surfaces(&trim))?;
    for _ in 0..20 {
        flown = tell(&mut physics, &bench, surfaces(&trim))?;
    }
    let heavier = json!({ "position": [0.0, 0.0, -100.0], "speed": 20.0, "model": { "mass": 30.0 } });
    runtime.set_params("plane", heavier.clone())?;
    let remade = tell(&mut physics, &bench, surfaces(&trim))?;
    assert!(problem(&runtime, "plane").is_none(), "{:?}", problem(&runtime, "plane"));
    // A step on from where it was, moving as it was but for the step: what held up 4.5 kg now
    // pushes 30, which feels 4.5 / 30 of one g and falls away at the rest of it.
    let went = vector(flown.position) + vector(flown.velocity) * DT;
    assert!((vector(remade.position) - went).length() < GRAVITY * DT * DT, "{remade:?} after {flown:?}");
    assert!((vector(remade.velocity) - vector(flown.velocity)).length() < GRAVITY * DT, "{remade:?}");
    assert!((vector(remade.specific_force) - held_up(&remade) * 4.5 / 30.0).length() < 1e-9, "{remade:?}");
    // Asked to start so, it is refused with the trim's reason, and no body is made.
    runtime.spawn_kind(FIXED_WING, "other", Placement::Dedicated, heavier)?;
    bench.lists();
    let (_, list) = next_list(&mut physics, &bench);
    assert!(listed(&list, "other").is_none() && listed(&list, "plane").is_some());
    let why = problem(&runtime, "other").unwrap_or_default();
    assert!(why.contains("cannot fly straight and level at 20 m/s"), "{why}");
    Ok(())
}

#[test]
fn a_start_it_cannot_be_trimmed_for_changes_nothing_given_with_it() -> triq::Result {
    // Asked to start at 8 m/s, below its stall, with twice its mass: refused whole, it flies on
    // as it was, its 4.5 kg held up by its trim.
    let runtime = Runtime::new(&unique("whole"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = plane(&runtime, json!({ "position": [0.0, 0.0, -100.0], "speed": 20.0 }))?;
    let trim = trimmed(20.0);
    for _ in 0..10 {
        tell(&mut physics, &bench, surfaces(&trim))?;
    }
    runtime.set_params("plane", json!({ "position": [0.0, 0.0, -100.0], "speed": 8.0, "model": { "mass": 9.0 } }))?;
    for _ in 0..10 {
        let flown = tell(&mut physics, &bench, surfaces(&trim))?;
        assert!((vector(flown.specific_force) - held_up(&flown)).length() < 1e-9, "{flown:?}");
    }
    let why = problem(&runtime, "plane").unwrap_or_default();
    assert!(why.contains("stalled") && why.contains("the settings before are kept"), "{why}");
    Ok(())
}

#[test]
fn a_new_speed_is_a_new_start_trimmed_for_it() -> triq::Result {
    let runtime = Runtime::new(&unique("slower"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = plane(&runtime, json!({ "position": [0.0, 0.0, -100.0], "speed": 20.0 }))?;
    for _ in 0..50 {
        tell(&mut physics, &bench, surfaces(&trimmed(20.0)))?;
    }
    runtime.set_params("plane", json!({ "position": [0.0, 0.0, -100.0], "speed": 15.0 }))?;
    let slower = trimmed(15.0);
    let started = tell(&mut physics, &bench, surfaces(&slower))?;
    // Put back where it started, trimmed at 15 m/s: a step on, turning not at all.
    let went = DVec3::new(0.0, 0.0, -100.0) + slower.motion.velocity * DT;
    assert!((vector(started.position) - went).length() < 1e-9, "{started:?}");
    assert!((vector(started.velocity) - slower.motion.velocity).length() < 1e-9, "{started:?}");
    assert!(vector(started.rates).length() < 1e-9, "{started:?}");
    assert!((vector(started.specific_force) - held_up(&started)).length() < 1e-9, "{started:?}");
    Ok(())
}

#[test]
fn a_misspelled_setting_is_refused_and_nothing_is_made() -> triq::Result {
    let runtime = Runtime::new(&unique("misspelt"))?;
    let _physics = offer(&runtime, WorldSettings::default())?;
    for wrong in [json!({ "sped": 20.0 }), json!({ "model": { "wing_spam": 2.0 } })] {
        let refused = runtime.spawn_kind(FIXED_WING, "plane", Placement::Dedicated, wrong.clone());
        assert!(refused.is_err(), "{wrong} is refused");
        assert!(node(&runtime, "plane").is_none());
    }
    Ok(())
}

#[test]
fn a_removed_fixed_wing_leaves_the_world_and_its_node_ends() -> triq::Result {
    let runtime = Runtime::new(&unique("removed"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = plane(&runtime, json!({ "position": [0.0, 0.0, -100.0], "speed": 20.0 }))?;
    let (_, list) = next_list(&mut physics, &bench);
    assert!(listed(&list, "plane").is_some());
    runtime.remove("plane")?;
    assert!(node(&runtime, "plane").is_none());
    bench.lists();
    let (_, list) = next_list(&mut physics, &bench);
    assert!(list.is_empty(), "{list:?}");
    Ok(())
}
