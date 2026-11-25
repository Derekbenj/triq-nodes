//! A body's settings: where it starts, how long it waits, where its mounts are, and its model's
//! own, checked as they arrive.
#[path = "support/bench.rs"]
mod bench;

use bench::*;
use glam::{DQuat, DVec3};
use serde_json::json;
use triq::prelude::*;
use triq_message_types::{self as wire, shapes};
use triq_models::mount::{self, Mount};
use triq_models::{Motion, multirotor};
use triq_physics_rapier::{
    DOUBLE_INTEGRATOR, MULTIROTOR, Physics, SINGLE_INTEGRATOR, Settings, UNICYCLE, WorldSettings, offer,
};

/// How a body that moves as `state` says moves, as a model's motion.
fn motion(state: &wire::Motion) -> Motion {
    Motion {
        position: DVec3::from_array(state.position),
        velocity: DVec3::from_array(state.velocity),
        attitude: DQuat::from_array(state.attitude),
        rates: DVec3::from_array(state.rates),
        specific_force: DVec3::from_array(state.specific_force),
    }
}

#[test]
fn a_body_takes_the_settings_it_is_given_and_the_defaults_for_the_rest() -> triq::Result {
    let runtime = Runtime::new(&unique("given"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    runtime.spawn_kind(
        MULTIROTOR,
        "quad",
        Placement::Dedicated,
        json!({ "position": [1.0, 2.0, -3.0], "yaw": 0.5 }),
    )?;
    let (_, list) = next_list(&mut physics, &bench);
    let quad = listed(&list, "quad").expect("listed");
    // Where it was put a step ago, falling freely since: ½ g dt² at most.
    assert!((DVec3::from_array(quad.position) - DVec3::new(1.0, 2.0, -3.0)).length() < 1e-4, "{:?}", quad.position);
    assert!(DQuat::from_array(quad.attitude).angle_between(DQuat::from_rotation_z(0.5)) < 1e-6);
    assert_eq!(quad.shape, shapes::MULTIROTOR);
    // As the runtime shows them: all of them, with the defaults for those not given.
    let shown: Settings<multirotor::Settings> =
        serde_json::from_value(settings(&runtime, "quad").expect("its settings"))?;
    assert_eq!((shown.position, shown.yaw, shown.timeout, shown.mounts.len()), ([1.0, 2.0, -3.0], 0.5, 0.25, 0));
    let model = multirotor::Settings::default();
    assert_eq!((shown.model.mass, shown.model.size, shown.model.rotors.len()), (model.mass, model.size, 4));
    Ok(())
}

#[test]
fn a_misspelled_setting_is_refused_and_nothing_is_made() -> triq::Result {
    let runtime = Runtime::new(&unique("misspelt"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    for wrong in [json!({ "positon": [0.0, 0.0, -1.0] }), json!({ "model": { "mas": 2.0 } })] {
        let refused = runtime.spawn_kind(UNICYCLE, "rover", Placement::Dedicated, wrong.clone());
        assert!(refused.is_err(), "{wrong} is refused");
        assert!(node(&runtime, "rover").is_none());
    }
    runtime.spawn_kind(UNICYCLE, "rover", Placement::Dedicated, json!({ "position": [1.0, 0.0, 0.0] }))?;
    assert!(runtime.set_params("rover", json!({ "yaw": 1.0, "timeot": 1.0 })).is_err());
    let (_, list) = next_list(&mut physics, &bench);
    assert!(DQuat::from_array(listed(&list, "rover").expect("listed").attitude).angle_between(DQuat::IDENTITY) < 1e-6);
    Ok(())
}

#[test]
fn settings_that_cannot_be_a_body_leave_the_node_with_none_until_ones_that_can_arrive() -> triq::Result {
    let runtime = Runtime::new(&unique("nobody"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    runtime.spawn_kind(UNICYCLE, "rover", Placement::Dedicated, json!({ "model": { "mass": -10.0 } }))?;
    listen(&runtime, "rover")?;
    let (_, list) = next_list(&mut physics, &bench);
    assert!(list.is_empty());
    assert!(bench.states().is_empty());
    assert!(
        problem(&runtime, "rover").is_some_and(|problem| problem.contains("mass")),
        "{:?}",
        problem(&runtime, "rover")
    );
    runtime.set_params("rover", json!({ "model": { "mass": 10.0 } }))?;
    let (_, list) = next_list(&mut physics, &bench);
    assert_eq!(listed(&list, "rover").map(|rover| rover.shape), Some(shapes::UNICYCLE));
    Ok(())
}

#[test]
fn a_start_further_than_a_thousand_kilometres_from_the_origin_is_refused() -> triq::Result {
    let runtime = Runtime::new(&unique("far"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    runtime.spawn_kind(UNICYCLE, "far", Placement::Dedicated, json!({ "position": [0.0, 2e6, 0.0] }))?;
    runtime.spawn_kind(UNICYCLE, "near", Placement::Dedicated, json!({ "position": [1e6, -1e6, 0.0] }))?;
    let (_, list) = next_list(&mut physics, &bench);
    assert!(listed(&list, "far").is_none());
    assert!(
        problem(&runtime, "far").is_some_and(|problem| problem.contains("position")),
        "{:?}",
        problem(&runtime, "far")
    );
    assert_eq!(listed(&list, "near").map(|near| near.position), Some([1e6, -1e6, -0.15]));
    runtime.set_params("near", json!({ "position": [-1e300, 0.0, 0.0] }))?;
    let (_, list) = next_list(&mut physics, &bench);
    assert!(problem(&runtime, "near").is_some_and(|problem| problem.contains("position")));
    assert_eq!(listed(&list, "near").map(|near| near.position), Some([1e6, -1e6, -0.15]));
    Ok(())
}

#[test]
fn settings_that_cannot_be_a_body_later_are_reported_and_the_old_ones_kept() -> triq::Result {
    let runtime = Runtime::new(&unique("kept"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    runtime.spawn_kind(UNICYCLE, "rover", Placement::Dedicated, json!(null))?;
    let (_, list) = next_list(&mut physics, &bench);
    let size = listed(&list, "rover").expect("listed").size;
    let bad = [
        (json!({ "model": { "mass": -10.0, "size": [2.0, 2.0, 2.0] } }), "mass"),
        (json!({ "timeout": 0.0, "model": { "size": [2.0, 2.0, 2.0] } }), "timeout"),
        (json!({ "mounts": [{}, {}, {}, {}, {}, {}, {}, {}, {}], "model": { "size": [2.0, 2.0, 2.0] } }), "mounts"),
    ];
    for (settings, why) in bad {
        runtime.set_params("rover", settings.clone())?;
        let (_, list) = next_list(&mut physics, &bench);
        assert!(problem(&runtime, "rover").is_some_and(|problem| problem.contains(why)), "{settings}");
        let rover = listed(&list, "rover").expect("still listed");
        assert_eq!((rover.size, rover.position), (size, [0.0, 0.0, -0.15]), "{settings}");
    }
    Ok(())
}

#[test]
fn a_new_start_puts_the_body_there_at_rest_with_no_spike_in_what_it_feels() -> triq::Result {
    let runtime = Runtime::new(&unique("start"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    runtime.spawn_kind(MULTIROTOR, "quad", Placement::Dedicated, json!({ "position": [0.0, 0.0, -50.0] }))?;
    listen(&runtime, "quad")?;
    for _ in 0..100 {
        next_state(&mut physics, &bench);
        next_mounts(&bench);
    }
    runtime.set_params("quad", json!({ "position": [5.0, 5.0, -20.0], "yaw": 1.0 }))?;
    let state = next_state(&mut physics, &bench);
    // A step of falling from rest there: g dt, and ½ g dt² or less.
    assert!((DVec3::from_array(state.position) - DVec3::new(5.0, 5.0, -20.0)).length() < 1e-4, "{state:?}");
    assert!((DVec3::from_array(state.velocity) - DVec3::new(0.0, 0.0, 9.81 * DT)).length() < 1e-9, "{state:?}");
    // Falling, it feels nothing, and so does its mount: not the stop from 2.5 m/s.
    assert!(DVec3::from_array(state.specific_force).length() < 1e-9, "{state:?}");
    let mounted = next_mounts(&bench);
    assert!(DVec3::from_array(mounted.mount[0].specific_force).length() < 1e-9, "{mounted:?}");
    Ok(())
}

#[test]
fn a_new_start_starts_what_the_model_remembers_again() -> triq::Result {
    let runtime = Runtime::new(&unique("forgets"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    runtime.spawn_kind(MULTIROTOR, "quad", Placement::Dedicated, json!({ "position": [0.0, 0.0, -50.0] }))?;
    runtime.connect("bench/wrench", "quad/wrench")?;
    listen(&runtime, "quad")?;
    // Told its weight, its rotors spin up, and it feels one g, and the drag of the slow fall it
    // took up as they did.
    let weight = wire::Wrench { time: 0.0, force: [0.0, 0.0, -3.5 * 9.81], torque: [0.0; 3] };
    let mut state = next_state(&mut physics, &bench);
    for _ in 0..200 {
        bench.wrench.send(weight)?;
        state = next_state(&mut physics, &bench);
    }
    assert!((state.specific_force[2] + 9.81).abs() < 0.01, "{state:?}");
    runtime.set_params("quad", json!({ "position": [5.0, 5.0, -20.0] }))?;
    bench.wrench.send(weight)?;
    let started = next_state(&mut physics, &bench);
    // Its rotors start from still, and close 1 - e^(-dt/τ) of the way to their speed in a step,
    // with τ = 0.02 s: thrust goes as speed squared.
    let share = 1.0 - (-DT / 0.02f64).exp();
    assert!((started.specific_force[2] + 9.81 * share * share).abs() < 1e-9, "{started:?}");
    Ok(())
}

/// A multirotor's weight, as the wrench that holds it up.
const WEIGHT: wire::Wrench = wire::Wrench { time: 0.0, force: [0.0, 0.0, -3.5 * 9.81], torque: [0.0; 3] };

/// A multirotor called `quad`, 50 m up, and the bench that tells it its weight and hears it.
fn hovering(runtime: &Runtime) -> triq::Result<Bench> {
    let bench = Bench::new(runtime)?;
    runtime.spawn_kind(MULTIROTOR, "quad", Placement::Dedicated, json!({ "position": [0.0, 0.0, -50.0] }))?;
    runtime.connect("bench/wrench", "quad/wrench")?;
    listen(runtime, "quad")?;
    Ok(bench)
}

/// Tell the multirotor its weight, step, and hear how it moves.
fn hover(physics: &mut Physics, bench: &Bench) -> triq::Result<wire::Motion> {
    bench.wrench.send(WEIGHT)?;
    Ok(next_state(physics, bench))
}

#[test]
fn sending_back_the_settings_the_runtime_shows_changes_nothing() -> triq::Result {
    // Two worlds alike in every way, but that one's multirotor is sent its settings as shown.
    let (one, two) = (Runtime::new(&unique("shown"))?, Runtime::new(&unique("twin"))?);
    let (mut first, mut second) = (offer(&one, WorldSettings::default())?, offer(&two, WorldSettings::default())?);
    let (heard, twin) = (hovering(&one)?, hovering(&two)?);
    for _ in 0..200 {
        assert_eq!(hover(&mut first, &heard)?, hover(&mut second, &twin)?);
    }
    one.set_params("quad", settings(&one, "quad").expect("its settings"))?;
    for _ in 0..50 {
        assert_eq!(hover(&mut first, &heard)?, hover(&mut second, &twin)?);
    }
    Ok(())
}

#[test]
fn a_change_of_one_setting_leaves_the_body_where_it_is() -> triq::Result {
    // Two worlds alike in every way, but that one's multirotor has its timeout changed, alone,
    // in flight. A change leaves the settings it does not name as they were given, its start
    // among them, so it is no new start: the two fly on as one.
    let (one, two) = (Runtime::new(&unique("changed"))?, Runtime::new(&unique("left"))?);
    let (mut first, mut second) = (offer(&one, WorldSettings::default())?, offer(&two, WorldSettings::default())?);
    let (heard, twin) = (hovering(&one)?, hovering(&two)?);
    for _ in 0..200 {
        assert_eq!(hover(&mut first, &heard)?, hover(&mut second, &twin)?);
    }
    one.change_params("quad", json!({ "timeout": 0.5 }))?;
    assert_eq!(settings(&one, "quad").expect("its settings")["position"], json!([0.0, 0.0, -50.0]));
    for _ in 0..50 {
        assert_eq!(hover(&mut first, &heard)?, hover(&mut second, &twin)?);
    }
    // And the change is made. With no wrench heard, the twin's rotors spin down after its
    // quarter second, 100 steps, and it falls; the other's turn for half a second.
    let mut apart = None;
    for step in 1..=150 {
        if next_state(&mut first, &heard) != next_state(&mut second, &twin) {
            apart.get_or_insert(step);
        }
    }
    assert!(apart.is_some_and(|step| (100..=110).contains(&step)), "they part at step {apart:?}");
    Ok(())
}

#[test]
fn a_multirotor_made_heavier_keeps_its_rotors_turning() -> triq::Result {
    let runtime = Runtime::new(&unique("heavier"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = hovering(&runtime)?;
    for _ in 0..200 {
        hover(&mut physics, &bench)?;
    }
    runtime.set_params("quad", json!({ "position": [0.0, 0.0, -50.0], "model": { "mass": 3.6 } }))?;
    // Its rotors still make 3.5 kg's weight, which holds up 3.6 kg at 34.335 / 3.6 m/s².
    let state = hover(&mut physics, &bench)?;
    assert!((state.specific_force[2] + 3.5 * 9.81 / 3.6).abs() < 0.01, "{state:?}");
    Ok(())
}

#[test]
fn a_multirotor_given_other_rotors_starts_them_from_still() -> triq::Result {
    let runtime = Runtime::new(&unique("six"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = hovering(&runtime)?;
    for _ in 0..200 {
        hover(&mut physics, &bench)?;
    }
    // Six rotors 0.25 m out, every 60° from 30°, turning each way in turn.
    let rotors: Vec<_> = (0..6)
        .map(|index| {
            let angle = (30.0 + 60.0 * f64::from(index)).to_radians();
            let spin = if index % 2 == 0 { -1.0 } else { 1.0 };
            json!({ "position": [0.25 * angle.cos(), 0.25 * angle.sin(), 0.0], "spin": spin })
        })
        .collect();
    runtime.set_params("quad", json!({ "position": [0.0, 0.0, -50.0], "model": { "rotors": rotors } }))?;
    // From still, a step closes 1 - e^(-dt/τ) of each rotor's speed, and thrust goes as its square.
    let share = 1.0 - (-DT / 0.02f64).exp();
    let state = hover(&mut physics, &bench)?;
    assert!((state.specific_force[2] + 9.81 * share * share).abs() < 0.01, "{state:?}");
    Ok(())
}

#[test]
fn new_settings_for_the_model_make_the_body_again_where_it_is_moving_as_it_was() -> triq::Result {
    let runtime = Runtime::new(&unique("remade"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    runtime.spawn_kind(DOUBLE_INTEGRATOR, "ball", Placement::Dedicated, json!({ "position": [0.0, 0.0, -10.0] }))?;
    runtime.connect("bench/acceleration", "ball/acceleration")?;
    listen(&runtime, "ball")?;
    next_state(&mut physics, &bench);
    let push = wire::Acceleration { time: 0.0, linear: [4.0, 0.0, 0.0], angular: [0.0; 3] };
    let mut state = next_state(&mut physics, &bench);
    for _ in 0..100 {
        bench.acceleration.send(push)?;
        state = next_state(&mut physics, &bench);
        bench.lists();
    }
    assert!(state.velocity[0] > 0.9);
    runtime.set_params("ball", json!({ "position": [0.0, 0.0, -10.0], "model": { "radius": 0.3 } }))?;
    bench.acceleration.send(push)?;
    let remade = next_state(&mut physics, &bench);
    // One more step of the same push, on from where it was: the push adds less than a dt² to
    // what it went at.
    let went = remade.position[0] - state.position[0];
    assert!((went - state.velocity[0] * DT).abs() < 4.0 * DT * DT, "{went} m");
    assert!((remade.velocity[0] - state.velocity[0] - 4.0 * DT).abs() < 1e-9, "{remade:?}");
    let (_, list) = next_list(&mut physics, &bench);
    assert!((listed(&list, "ball").expect("listed").size - 0.6).abs() < 1e-6);
    Ok(())
}

#[test]
fn a_body_has_room_for_eight_mounts() -> triq::Result {
    let runtime = Runtime::new(&unique("eight"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    let eight: Vec<Mount> =
        (0..8).map(|index| Mount { position: [f64::from(index), 0.0, 0.0], ..Mount::default() }).collect();
    let settings = json!({ "position": [0.0, 0.0, -10.0], "mounts": eight });
    runtime.spawn_kind(DOUBLE_INTEGRATOR, "ball", Placement::Dedicated, settings)?;
    listen(&runtime, "ball")?;
    next_state(&mut physics, &bench);
    let mounts = next_mounts(&bench);
    assert_eq!(mounts.count, 8);
    assert_eq!(mounts.get(7).map(|last| last.position), Some([7.0, 0.0, -10.0]));
    assert!(problem(&runtime, "ball").is_none());
    Ok(())
}

#[test]
fn a_mount_on_a_body_spinning_up_feels_it_swing() -> triq::Result {
    let runtime = Runtime::new(&unique("swing"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    let place = Mount { position: [1.0, 0.0, 0.0], ..Mount::default() };
    let settings = json!({ "position": [0.0, 0.0, -10.0], "mounts": [place] });
    runtime.spawn_kind(DOUBLE_INTEGRATOR, "ball", Placement::Dedicated, settings)?;
    runtime.connect("bench/acceleration", "ball/acceleration")?;
    listen(&runtime, "ball")?;
    next_state(&mut physics, &bench);
    next_mounts(&bench);
    // Spun up about down at 2 rad/s², a mount a metre in front is pushed 2 m/s² to the right as
    // well as in toward the middle.
    let spin_up = wire::Acceleration { time: 0.0, linear: [0.0; 3], angular: [0.0, 0.0, 2.0] };
    for _ in 0..40 {
        bench.acceleration.send(spin_up)?;
        let state = next_state(&mut physics, &bench);
        let sent = next_mounts(&bench).mount[0];
        let expected = mount::at(&place, &motion(&state), DVec3::new(0.0, 0.0, 2.0));
        assert!((DVec3::from_array(sent.specific_force) - expected.specific_force).length() < 1e-9, "{sent:?}");
    }
    Ok(())
}

#[test]
fn the_mounts_given_are_the_mounts_sent_in_order() -> triq::Result {
    let runtime = Runtime::new(&unique("mounts"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    let given = [
        Mount { position: [1.0, 0.0, 0.0], ..Mount::default() },
        Mount { position: [0.0, 1.0, 0.0], yaw: 1.5, ..Mount::default() },
        Mount { position: [0.0, 0.0, -1.0], pitch: 0.3, roll: 0.1, ..Mount::default() },
    ];
    let settings = json!({ "position": [0.0, 0.0, -10.0], "yaw": 0.7, "mounts": given });
    runtime.spawn_kind(DOUBLE_INTEGRATOR, "ball", Placement::Dedicated, settings)?;
    listen(&runtime, "ball")?;
    let state = next_state(&mut physics, &bench);
    let mounts = next_mounts(&bench);
    assert_eq!(mounts.count, 3);
    for (index, place) in given.iter().enumerate() {
        // It is held still: each mount is where it is on the body, facing its own way, still, and
        // feeling what holds the body up.
        let expected = mount::at(place, &motion(&state), DVec3::ZERO);
        let sent = mounts.get(index as u32).expect("sent");
        assert_eq!(sent.time, state.time);
        let position = DQuat::from_rotation_z(0.7) * DVec3::from_array(place.position) + DVec3::new(0.0, 0.0, -10.0);
        assert!((DVec3::from_array(sent.position) - position).length() < 1e-12, "mount {index}");
        assert!((DVec3::from_array(sent.position) - expected.position).length() < 1e-12, "mount {index}");
        assert!(DQuat::from_array(sent.attitude).angle_between(expected.attitude) < 1e-6, "mount {index}");
        let felt = place.attitude().inverse() * DVec3::new(0.0, 0.0, -9.81);
        assert!((DVec3::from_array(sent.specific_force) - felt).length() < 1e-9, "mount {index}");
    }
    Ok(())
}

#[test]
fn a_body_given_a_speed_starts_going_at_it_the_way_it_faces_and_a_new_speed_is_a_new_start() -> triq::Result {
    let runtime = Runtime::new(&unique("speed"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    let settings = json!({ "position": [0.0, 0.0, -10.0], "yaw": 0.5, "speed": 3.0 });
    runtime.spawn_kind(DOUBLE_INTEGRATOR, "ball", Placement::Dedicated, settings)?;
    listen(&runtime, "ball")?;
    // Told nothing, a double integrator coasts, level, and feels what holds it up: not 3 m/s
    // gained in a step, 1200 m/s².
    let forward = DQuat::from_rotation_z(0.5) * DVec3::X;
    let start = DVec3::new(0.0, 0.0, -10.0);
    for step in 1..=20 {
        let state = next_state(&mut physics, &bench);
        let went = start + 3.0 * forward * f64::from(step) * DT;
        assert!((DVec3::from_array(state.position) - went).length() < 1e-12, "{state:?} at step {step}");
        assert!((DVec3::from_array(state.velocity) - 3.0 * forward).length() < 1e-12, "{state:?}");
        assert!(DQuat::from_array(state.attitude).abs_diff_eq(DQuat::from_rotation_z(0.5), 1e-12), "{state:?}");
        assert!((DVec3::from_array(state.specific_force) - DVec3::new(0.0, 0.0, -9.81)).length() < 1e-9, "{state:?}");
    }
    // Only its speed is new: it is put back where it started, going at that, with no spike.
    runtime.set_params("ball", json!({ "position": [0.0, 0.0, -10.0], "yaw": 0.5, "speed": 1.0 }))?;
    let state = next_state(&mut physics, &bench);
    assert!((DVec3::from_array(state.position) - (start + forward * DT)).length() < 1e-12, "{state:?}");
    assert!((DVec3::from_array(state.velocity) - forward).length() < 1e-12, "{state:?}");
    assert!((DVec3::from_array(state.specific_force) - DVec3::new(0.0, 0.0, -9.81)).length() < 1e-9, "{state:?}");
    Ok(())
}

#[test]
fn a_single_integrator_goes_at_the_velocity_it_hears_and_is_given_no_speed() -> triq::Result {
    let runtime = Runtime::new(&unique("imposed"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    let given = json!({ "position": [0.0, 0.0, -1.0], "speed": 1.0 });
    runtime.spawn_kind(SINGLE_INTEGRATOR, "ball", Placement::Dedicated, given)?;
    let (_, list) = next_list(&mut physics, &bench);
    assert!(listed(&list, "ball").is_none());
    let why = problem(&runtime, "ball").unwrap_or_default();
    assert!(why.contains("speed") && why.contains("single integrator"), "{why}");
    runtime.set_params("ball", json!({ "position": [0.0, 0.0, -1.0], "speed": 0.0 }))?;
    let (_, list) = next_list(&mut physics, &bench);
    assert_eq!(listed(&list, "ball").map(|ball| ball.position), Some([0.0, 0.0, -1.0]));
    Ok(())
}

#[test]
fn a_speed_less_than_nothing_is_refused() -> triq::Result {
    let runtime = Runtime::new(&unique("backward"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    runtime.spawn_kind(UNICYCLE, "rover", Placement::Dedicated, json!({ "speed": -1.0 }))?;
    let (_, list) = next_list(&mut physics, &bench);
    assert!(listed(&list, "rover").is_none());
    let why = problem(&runtime, "rover").unwrap_or_default();
    assert!(why.contains("speed is -1"), "{why}");
    Ok(())
}

#[test]
fn a_new_yaw_alone_is_a_new_start_going_the_new_way() -> triq::Result {
    let runtime = Runtime::new(&unique("turned"))?;
    let mut physics = offer(&runtime, WorldSettings::default())?;
    let bench = Bench::new(&runtime)?;
    let settings = json!({ "position": [0.0, 0.0, -10.0], "yaw": 0.5, "speed": 3.0 });
    runtime.spawn_kind(DOUBLE_INTEGRATOR, "ball", Placement::Dedicated, settings)?;
    listen(&runtime, "ball")?;
    for _ in 0..20 {
        next_state(&mut physics, &bench);
    }
    runtime.set_params("ball", json!({ "position": [0.0, 0.0, -10.0], "yaw": 2.0, "speed": 3.0 }))?;
    let state = next_state(&mut physics, &bench);
    // Put back where it started, going 3 m/s the new way.
    let forward = DQuat::from_rotation_z(2.0) * DVec3::X;
    assert!((DVec3::from_array(state.velocity) - 3.0 * forward).length() < 1e-12, "{state:?}");
    let went = DVec3::new(0.0, 0.0, -10.0) + 3.0 * forward * DT;
    assert!((DVec3::from_array(state.position) - went).length() < 1e-12, "{state:?}");
    Ok(())
}
