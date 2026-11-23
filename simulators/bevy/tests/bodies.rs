//! How the bodies of a physics world are drawn: the parts of each shape and which lists are kept,
//! with no engine; then the program itself, built as its `main` builds it without a window and
//! stepped here, with pretend worlds in a runtime of the test's own wired to its `bodies` node.
use bevy::app::PluginsState;
use bevy::camera::primitives::Aabb;
use bevy::color::Color;
use bevy::pbr::{MeshMaterial3d, StandardMaterial};
use bevy::prelude::{App, Assets, Children, Entity, GlobalTransform, Mesh3d, Name, Transform};
use bevy::time::TimeUpdateStrategy;
use std::f64::consts::FRAC_PI_2;
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq::{NodeInfo, Remote};
use triq_message_types::{Body, World, shapes};
use triq_simulator_bevy::bodies::{self, Part, Solid, Worlds};
use triq_simulator_bevy::{BODIES, Drawn, frames};

const ALL: [u32; 5] = [shapes::BALL, shapes::BOX, shapes::UNICYCLE, shapes::MULTIROTOR, shapes::FIXED_WING];

/// Level, and facing north.
const LEVEL: [f64; 4] = [0.0, 0.0, 0.0, 1.0];
const FRONT: [f64; 3] = [1.0, 0.0, 0.0];
const RIGHT: [f64; 3] = [0.0, 1.0, 0.0];
const DOWN: [f64; 3] = [0.0, 0.0, 1.0];

/// A quaternion, x, y, z and w, that turns by `angle` about `axis`.
fn about(axis: [f64; 3], angle: f64) -> [f64; 4] {
    let (sin, cos) = (angle / 2.0).sin_cos();
    [axis[0] * sin, axis[1] * sin, axis[2] * sin, cos]
}

/// The turn `first`, and then the turn `second` about the axes `first` left the body with.
fn then(first: [f64; 4], second: [f64; 4]) -> [f64; 4] {
    let ([ax, ay, az, aw], [bx, by, bz, bw]) = (first, second);
    [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]
}

/// `vector` turned by a quaternion: `v + 2w(q × v) + 2q × (q × v)`, with `q` the quaternion's x, y and z.
fn turned(by: [f64; 4], vector: [f64; 3]) -> [f64; 3] {
    let [x, y, z, w] = by;
    let t = [
        2.0 * (y * vector[2] - z * vector[1]),
        2.0 * (z * vector[0] - x * vector[2]),
        2.0 * (x * vector[1] - y * vector[0]),
    ];
    [
        vector[0] + w * t[0] + y * t[2] - z * t[1],
        vector[1] + w * t[1] + z * t[0] - x * t[2],
        vector[2] + w * t[2] + x * t[1] - y * t[0],
    ]
}

fn length(vector: [f64; 3]) -> f64 {
    vector.iter().map(|part| part * part).sum::<f64>().sqrt()
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-9
}

/// How far a solid reaches from its own middle, however it is turned: half the diagonal of a
/// block, from the middle to the rim of an end of a cylinder, the radius of a ball.
fn reach(solid: &Solid) -> f64 {
    match *solid {
        Solid::Block(lengths) => length(lengths) / 2.0,
        Solid::Cylinder { radius, length } => radius.hypot(length / 2.0),
        Solid::Ball { radius } => radius,
    }
}

/// How far from the middle of its body a part reaches, at most.
fn furthest(part: &Part) -> f64 {
    length(part.place) + reach(&part.solid)
}

/// The parts called `name`.
fn named<'a>(parts: &'a [Part], name: &str) -> Vec<&'a Part> {
    parts.iter().filter(|part| part.name == name).collect()
}

/// How long a solid is along the part's own front, right and down.
fn measures(solid: &Solid) -> [f64; 3] {
    match *solid {
        Solid::Block(lengths) => lengths,
        // A cylinder is about the part's own down.
        Solid::Cylinder { radius, length } => [2.0 * radius, 2.0 * radius, length],
        Solid::Ball { radius } => [2.0 * radius; 3],
    }
}

#[test]
fn every_shape_is_drawn_within_a_ball_as_large_as_the_body_and_nearly_fills_it() {
    for shape in ALL {
        for size in [0.3, 1.0, 4.0] {
            let parts = bodies::parts(shape, size);
            assert!(!parts.is_empty(), "shape {shape} has no parts");
            // The body's size is its largest measure: across, not from the middle.
            for part in &parts {
                let far = furthest(part);
                assert!(far <= size / 2.0 + 1e-9, "shape {shape}, {size} m: {part:?} reaches {far} m from the middle");
            }
            // And the drawing is that large: some part reaches nine tenths of the way to the ball's edge.
            let widest = parts.iter().map(furthest).fold(0.0, f64::max);
            assert!(widest >= 0.45 * size, "shape {shape}, {size} m, reaches only {widest} m from the middle");
        }
    }
}

#[test]
fn a_body_twice_as_large_is_drawn_twice_as_large() {
    let near = |a: f64, b: f64| (a - b).abs() <= 1e-12 * b.abs().max(1.0);
    for shape in ALL {
        let (small, large) = (bodies::parts(shape, 1.5), bodies::parts(shape, 3.0));
        assert_eq!(small.len(), large.len(), "shape {shape}");
        for (small, large) in small.iter().zip(&large) {
            assert_eq!((large.name, large.turn, large.colour), (small.name, small.turn, small.colour));
            let mut pairs = small
                .place
                .into_iter()
                .zip(large.place)
                .chain(measures(&small.solid).into_iter().zip(measures(&large.solid)));
            assert!(pairs.all(|(small, large)| near(large, 2.0 * small)), "shape {shape}: {small:?} and {large:?}");
            assert_eq!(std::mem::discriminant(&small.solid), std::mem::discriminant(&large.solid));
        }
    }
}

#[test]
fn a_multirotor_a_unicycle_a_ball_and_a_box_each_show_their_front_with_one_marker() {
    for shape in [shapes::MULTIROTOR, shapes::UNICYCLE, shapes::BALL, shapes::BOX] {
        let parts = bodies::parts(shape, 1.0);
        let markers = named(&parts, "front");
        assert_eq!(markers.len(), 1, "shape {shape}");
        let marker = markers[0];
        // Ahead of the middle, on the line from the back to the front: it says which way is front.
        assert!(marker.place[0] > 0.1 && marker.place[1] == 0.0, "shape {shape}: {marker:?}");
        // And it is seen as a marker: no other part has its colour.
        assert!(parts.iter().filter(|part| part.name != "front").all(|part| part.colour != marker.colour));
    }
}

#[test]
fn a_balls_marker_and_a_boxs_stand_out_of_them_so_that_a_turn_can_be_seen() {
    let ball = bodies::parts(shapes::BALL, 1.0);
    let (round, marker) = (named(&ball, "ball"), named(&ball, "front")[0]);
    assert!(round.len() == 1 && round[0].place == [0.0; 3], "a ball is a ball in the middle: {round:?}");
    assert!(matches!(round[0].solid, Solid::Ball { .. }), "{round:?}");
    assert!(furthest(marker) > reach(&round[0].solid) + 0.02, "the marker is hidden inside the ball: {marker:?}");

    let cube = bodies::parts(shapes::BOX, 1.0);
    let (block, marker) = (named(&cube, "box"), named(&cube, "front")[0]);
    assert!(block.len() == 1 && block[0].place == [0.0; 3], "a box is a block in the middle: {block:?}");
    let Solid::Block([front, right, down]) = block[0].solid else { panic!("a box is a block: {block:?}") };
    // A cube, whose corners touch the ball: its diagonal is the body's size.
    assert!(close(front, right) && close(right, down) && close(front * 3f64.sqrt(), 1.0), "{block:?}");
    assert!(marker.place[0] + measures(&marker.solid)[0] / 2.0 > front / 2.0 + 0.02, "the marker is inside the box");
}

#[test]
fn a_multirotor_has_four_flat_rotors_at_the_ends_of_two_crossed_arms() {
    let parts = bodies::parts(shapes::MULTIROTOR, 1.0);
    let (rotors, arms, hulls) = (named(&parts, "rotor"), named(&parts, "arm"), named(&parts, "hull"));
    assert_eq!((rotors.len(), arms.len(), hulls.len()), (4, 2, 1));
    // One ahead on the right, one behind on the right, one behind on the left, one ahead on the left.
    let mut corners: Vec<(f64, f64)> =
        rotors.iter().map(|rotor| (rotor.place[0].signum(), rotor.place[1].signum())).collect();
    corners.sort_by(|a, b| a.partial_cmp(b).unwrap());
    assert_eq!(corners, [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)]);
    let out = rotors[0].place[0].hypot(rotors[0].place[1]);
    for rotor in &rotors {
        // On a diagonal, all as far out, and lying flat: a thin disc whose axis is the body's down.
        assert!(close(rotor.place[0].abs(), rotor.place[1].abs()), "{rotor:?}");
        assert!(close(rotor.place[0].hypot(rotor.place[1]), out), "{rotor:?}");
        let Solid::Cylinder { radius, length } = rotor.solid else { panic!("a rotor is a disc: {rotor:?}") };
        assert!(length < radius / 4.0, "{rotor:?}");
        assert!(close(dot(turned(rotor.turn, DOWN), DOWN).abs(), 1.0), "{rotor:?}");
    }
    // Each arm runs along a diagonal from one rotor to the one across from it, and the two cross.
    let along: Vec<[f64; 3]> = arms.iter().map(|arm| turned(arm.turn, FRONT)).collect();
    for (arm, along) in arms.iter().zip(&along) {
        let Solid::Block([long, wide, _]) = arm.solid else { panic!("an arm is a block: {arm:?}") };
        assert!(long > 4.0 * wide && close(long / 2.0, out), "{arm:?}");
        assert!(close(along[0].abs(), 0.5f64.sqrt()) && close(along[1].abs(), 0.5f64.sqrt()), "{arm:?}");
        assert_eq!(arm.place, [0.0; 3]);
    }
    assert!(close(dot(along[0], along[1]), 0.0), "the arms cross: {along:?}");
}

#[test]
fn a_unicycle_has_a_wheel_on_each_side_that_turns_about_its_right() {
    let parts = bodies::parts(shapes::UNICYCLE, 1.0);
    let (wheels, chassis) = (named(&parts, "wheel"), named(&parts, "chassis"));
    assert_eq!((wheels.len(), chassis.len()), (2, 1));
    let [left, right] = [wheels[0].place, wheels[1].place];
    assert!(left[1] * right[1] < 0.0 && close(left[1], -right[1]), "{wheels:?}");
    assert_eq!((left[0], left[2]), (right[0], right[2]), "the two are across from each other");
    // Outside the chassis, which is between them.
    let Solid::Block([_, between, _]) = chassis[0].solid else { panic!("a chassis is a block") };
    for wheel in &wheels {
        let Solid::Cylinder { length, .. } = wheel.solid else { panic!("a wheel is a cylinder: {wheel:?}") };
        assert!(wheel.place[1].abs() - length / 2.0 >= between / 2.0, "{wheel:?}");
        // A cylinder is about its own down, which the wheel's turn makes the body's right.
        assert!(close(dot(turned(wheel.turn, DOWN), RIGHT).abs(), 1.0), "{wheel:?}");
    }
}

#[test]
fn a_fixed_wing_has_a_wing_across_its_fuselage_and_its_tail_behind() {
    let parts = bodies::parts(shapes::FIXED_WING, 1.0);
    let one = |name: &str| {
        let found = named(&parts, name);
        assert_eq!(found.len(), 1, "{name}");
        let Solid::Block(lengths) = found[0].solid else { panic!("{name} is a block") };
        (found[0].place, lengths)
    };
    let ((_, fuselage), (wing_at, wing)) = (one("fuselage"), one("wing"));
    let ((tailplane_at, tailplane), (fin_at, fin)) = (one("tailplane"), one("fin"));
    // The fuselage is long from front to back; the wing is across it, and wider than it is long.
    assert!(fuselage[0] > fuselage[1] && fuselage[0] > fuselage[2], "{fuselage:?}");
    assert!(wing[1] > wing[0] && wing[1] > fuselage[0], "{wing:?}");
    // The tailplane is across it too, at the back; the fin stands up at the back, above it.
    assert!(tailplane[1] > tailplane[0] && tailplane[1] < wing[1], "{tailplane:?}");
    assert!(fin[2] > fin[1] && fin_at[2] < 0.0, "up is a negative down: {fin:?} at {fin_at:?}");
    // So which way it faces shows: its tail is well behind its wing.
    assert!(tailplane_at[0] < wing_at[0] - 0.2 && fin_at[0] < wing_at[0] - 0.2);
}

#[test]
fn a_shape_that_is_not_known_is_drawn_as_a_box() {
    assert!(ALL.iter().all(|shape| bodies::known(*shape)));
    for odd in [5, 99, u32::MAX] {
        assert!(!bodies::known(odd), "{odd}");
        assert_eq!(bodies::parts(odd, 2.0), bodies::parts(shapes::BOX, 2.0));
    }
    // A box is not drawn as anything else.
    for shape in [shapes::BALL, shapes::UNICYCLE, shapes::MULTIROTOR, shapes::FIXED_WING] {
        assert_ne!(bodies::parts(shape, 2.0), bodies::parts(shapes::BOX, 2.0), "shape {shape}");
    }
}

fn ms(millis: u64) -> Duration {
    Duration::from_millis(millis)
}

fn ball(name: &str, north: f64) -> Body {
    Body::new(name, shapes::BALL, 1.0, [north, 0.0, 0.0], LEVEL)
}

/// The bodies to draw, as the worlds that list them and their names in the list.
fn listed(worlds: &Worlds) -> Vec<(String, String)> {
    let mut listed: Vec<_> =
        worlds.bodies().map(|(source, body)| (source.to_owned(), body.name().to_owned())).collect();
    listed.sort();
    listed
}

fn pair(source: &str, name: &str) -> (String, String) {
    (source.to_owned(), name.to_owned())
}

#[test]
fn the_newest_list_of_a_world_is_drawn_until_it_is_a_second_old() {
    const WORLD: &str = "physics/world/bodies";
    let mut worlds = Worlds::default();
    worlds.hear(WORLD, &[ball("a", 1.0), ball("b", 2.0)], ms(100));
    assert_eq!(listed(&worlds), [pair(WORLD, "a"), pair(WORLD, "b")]);
    // A newer list replaces the one before: b is gone from it, and a has moved.
    worlds.hear(WORLD, &[ball("a", 5.0)], ms(400));
    assert_eq!(listed(&worlds), [pair(WORLD, "a")]);
    assert_eq!(worlds.body(WORLD, "a").map(|body| body.position[0]), Some(5.0));
    assert_eq!(worlds.body(WORLD, "b"), None);
    // Its bodies are drawn for a second after it came, and no longer: the world has stopped.
    worlds.forget_quiet(ms(1399));
    assert_eq!(listed(&worlds), [pair(WORLD, "a")]);
    worlds.forget_quiet(ms(1400));
    assert!(listed(&worlds).is_empty());
    assert_eq!(worlds.body(WORLD, "a"), None);
}

#[test]
fn each_world_has_its_own_list_and_an_empty_one_takes_away_only_its_own_bodies() {
    const ONE: &str = "physics/world/bodies";
    const OTHER: &str = "elsewhere/world/bodies";
    let mut worlds = Worlds::default();
    worlds.hear(ONE, &[ball("a", 1.0), ball("b", 2.0)], ms(0));
    worlds.hear(OTHER, &[ball("a", -7.0)], ms(0));
    // Two bodies called a, one in each world, are two bodies.
    assert_eq!(listed(&worlds), [pair(OTHER, "a"), pair(ONE, "a"), pair(ONE, "b")]);
    assert_eq!(worlds.body(ONE, "a").map(|body| body.position[0]), Some(1.0));
    assert_eq!(worlds.body(OTHER, "a").map(|body| body.position[0]), Some(-7.0));
    // A world with no bodies sends an empty list. It takes its own bodies away at once, and no others.
    worlds.hear(OTHER, &[], ms(500));
    assert_eq!(listed(&worlds), [pair(ONE, "a"), pair(ONE, "b")]);
    // The other world's list is as old as it is, whatever came from elsewhere since.
    worlds.forget_quiet(ms(1000));
    assert!(listed(&worlds).is_empty());
}

/// How much time passes in the program at each of its steps here, however long a step takes.
const STEP: Duration = Duration::from_millis(100);

/// A pretend physics world, in the test's own runtime.
#[derive(Ports)]
struct Physics {
    bodies: Output<[Body], World>,
}

/// A body as the program draws it: its entity, what it says it is, where Bevy has it, and its parts.
#[derive(Debug, Clone)]
struct Seen {
    entity: Entity,
    drawn: Drawn,
    place: Transform,
    parts: Vec<Entity>,
}

/// The program, stepped here, and pretend worlds wired to its `bodies` node.
struct Scene {
    app: App,
    /// The name of the program's runtime.
    program: String,
    worlds: Vec<Physics>,
    /// Where the worlds are.
    runtime: Runtime,
    steps: u64,
}

impl Scene {
    /// The program on a runtime called after `name`, and `worlds` pretend worlds wired to it.
    fn new(name: &str, worlds: usize) -> triq::Result<Self> {
        let program = format!("{name}{}", std::process::id());
        let mut app = triq_simulator_bevy::app(Runtime::new(&program)?, true, 60.0)?;
        // As the program's own loop does first: let the plugins finish setting up.
        while app.plugins_state() == PluginsState::Adding {
            bevy::tasks::tick_global_task_pools_on_main_thread();
        }
        app.finish();
        app.cleanup();
        app.insert_resource(TimeUpdateStrategy::ManualDuration(STEP));
        let runtime = Runtime::new(&format!("{name}w{}", std::process::id()))?;
        let mut physics = Vec::new();
        for index in 0..worlds {
            physics.push(runtime.attach::<Physics>(&format!("world{index}"))?);
            triq::connect(&format!("{}/world{index}/bodies", runtime.name()), &format!("{program}/{BODIES}/bodies"))?;
        }
        Ok(Self { app, program, worlds: physics, runtime, steps: 0 })
    }

    /// The output world `index` sends on, which is what the program knows it by.
    fn source(&self, index: usize) -> String {
        format!("{}/world{index}/bodies", self.runtime.name())
    }

    /// One step of the program, and what it draws after it.
    fn step(&mut self) -> Vec<Seen> {
        self.app.update();
        self.steps += 1;
        self.seen()
    }

    /// World `index` sends `bodies`, and again at every step, until what the program draws is `done`.
    fn show(&mut self, index: usize, bodies: &[Body], done: impl Fn(&[Seen]) -> bool) -> Vec<Seen> {
        let deadline = Instant::now() + Duration::from_secs(20);
        loop {
            let time = self.steps as f64 / 400.0;
            self.worlds[index].bodies.send_slice_with(bodies, World { time }).expect("send the bodies");
            let seen = self.step();
            if done(&seen) {
                return seen;
            }
            assert!(Instant::now() < deadline, "the program did not come to draw what it should: {seen:#?}");
        }
    }

    /// Every body the program draws, in the order of their worlds and names.
    fn seen(&mut self) -> Vec<Seen> {
        let world = self.app.world_mut();
        let mut seen: Vec<Seen> = world
            .query::<(Entity, &Drawn, &Transform, Option<&Children>)>()
            .iter(world)
            .map(|(entity, drawn, place, parts)| Seen {
                entity,
                drawn: drawn.clone(),
                place: *place,
                parts: parts.map(|parts| parts.to_vec()).unwrap_or_default(),
            })
            .collect();
        seen.sort_by(|a, b| (&a.drawn.source, &a.drawn.name).cmp(&(&b.drawn.source, &b.drawn.name)));
        seen
    }

    fn exists(&self, entity: Entity) -> bool {
        self.app.world().get_entity(entity).is_ok()
    }

    /// The `bodies` node, as the program reports it to other programs.
    fn node(&self) -> triq::Result<NodeInfo> {
        let nodes = Remote::open(&self.program)?.inventory()?.nodes;
        Ok(nodes.into_iter().find(|node| node.name == BODIES).expect("the bodies node is always there"))
    }
}

#[test]
fn a_list_of_two_bodies_is_two_entities_where_it_says_each_made_of_the_parts_of_its_shape() -> triq::Result {
    let mut scene = Scene::new("drawn", 1)?;
    // A multirotor two metres up, turned to face east; a unicycle turned and tilted.
    let east = about(DOWN, FRAC_PI_2);
    let tilted = then(about(DOWN, -0.6), about(RIGHT, 0.3));
    let list = [
        Body::new("q1.body", shapes::MULTIROTOR, 0.5, [1.0, 2.0, -2.0], east),
        Body::new("rover", shapes::UNICYCLE, 0.8, [-4.0, 0.5, 0.0], tilted),
    ];
    let seen = scene.show(0, &list, |seen| seen.len() == 2);
    for (body, seen) in list.iter().zip(&seen) {
        assert_eq!((seen.drawn.source.as_str(), seen.drawn.name.as_str()), (scene.source(0).as_str(), body.name()));
        assert_eq!((seen.drawn.shape, seen.drawn.size), (body.shape, body.size));
        // Where the list says, turned as it says: through the one change of axes, as everything is.
        assert_eq!(seen.place.translation.to_array(), frames::position(body.position), "{}", body.name());
        assert_eq!(seen.place.rotation.to_array(), frames::rotation(body.attitude), "{}", body.name());
        // Each part is a child of it, of its size, where it is on the body, and in its colour.
        let parts = bodies::parts(body.shape, f64::from(body.size));
        assert_eq!(seen.parts.len(), parts.len(), "{}", body.name());
        let world = scene.app.world();
        for (child, part) in seen.parts.iter().zip(&parts) {
            let place = world.get::<Transform>(*child).expect("a part has a place");
            assert_eq!(place.translation.to_array(), frames::position(part.place), "{part:?}");
            assert_eq!(place.rotation.to_array(), frames::rotation(part.turn), "{part:?}");
            assert_eq!(world.get::<Name>(*child).map(|name| name.as_str()), Some(part.name));
            // A length has no sign: the solid's measures along its own axes are along Bevy's, without it.
            let bounds = world.get::<Aabb>(*child).expect("a part is drawn with a mesh");
            let expected = frames::position(measures(&part.solid)).map(|measure| measure.abs() / 2.0);
            let error = (bounds.half_extents - bevy::math::Vec3A::from_array(expected)).abs().max_element();
            assert!(error < 1e-5 && bounds.center.length() < 1e-5, "{part:?} is drawn {bounds:?}");
            assert!(world.get::<Mesh3d>(*child).is_some());
            let material = world.get::<MeshMaterial3d<StandardMaterial>>(*child).expect("a part has a colour");
            let colour =
                world.resource::<Assets<StandardMaterial>>().get(&material.0).map(|material| material.base_color);
            assert_eq!(colour, Some(Color::srgb(part.colour[0], part.colour[1], part.colour[2])), "{part:?}");
        }
    }
    // The multirotor faces east, and so its marker is east of its middle: along Bevy's x.
    let world = scene.app.world();
    let marker =
        seen[0].parts.iter().find(|child| world.get::<Name>(**child).is_some_and(|name| name.as_str() == "front"));
    let at = |entity: Entity| world.get::<GlobalTransform>(entity).expect("placed").translation();
    let ahead = at(*marker.expect("a marker")) - at(seen[0].entity);
    assert!(ahead.x > 0.05 && ahead.y.abs() < 1e-5 && ahead.z.abs() < 1e-5, "{ahead:?}");
    Ok(())
}

#[test]
fn a_newer_list_moves_the_bodies_and_one_without_a_body_takes_it_away_with_its_parts() -> triq::Result {
    let mut scene = Scene::new("moved", 1)?;
    let (a, b) = (ball("a", 1.0), Body::new("b", shapes::MULTIROTOR, 0.5, [0.0, 3.0, -1.0], LEVEL));
    let first = scene.show(0, &[a, b], |seen| seen.len() == 2);
    // The same bodies elsewhere: the same entities, moved, and turned.
    let (a, b) = (ball("a", -2.0), Body { position: [4.0, 4.0, -4.0], attitude: about(DOWN, 1.0), ..b });
    let at = |seen: &Seen, body: &Body| seen.place.translation.to_array() == frames::position(body.position);
    let moved = scene.show(0, &[a, b], |seen| seen.len() == 2 && at(&seen[0], &a) && at(&seen[1], &b));
    assert_eq!(moved.iter().map(|seen| seen.entity).collect::<Vec<_>>(), [first[0].entity, first[1].entity]);
    assert_eq!(moved[1].place.rotation.to_array(), frames::rotation(b.attitude));
    // A list without b: b goes, and its parts with it. a stays as it was.
    let left = scene.show(0, &[a], |seen| seen.len() == 1);
    assert_eq!((left[0].entity, left[0].parts.clone()), (moved[0].entity, moved[0].parts.clone()));
    assert!(!scene.exists(moved[1].entity) && moved[1].parts.iter().all(|part| !scene.exists(*part)));
    // An empty list: none are left.
    scene.show(0, &[], |seen| seen.is_empty());
    assert!(!scene.exists(left[0].entity) && left[0].parts.iter().all(|part| !scene.exists(*part)));
    Ok(())
}

#[test]
fn a_body_listed_as_another_shape_or_size_is_made_anew() -> triq::Result {
    let mut scene = Scene::new("remade", 1)?;
    let round = scene.show(0, &[ball("thing", 1.0)], |seen| seen.len() == 1);
    let boxed = Body { shape: shapes::BOX, ..ball("thing", 1.0) };
    let cube = scene.show(0, &[boxed], |seen| seen.iter().any(|seen| seen.drawn.shape == shapes::BOX));
    assert_eq!(cube.len(), 1);
    assert_ne!(cube[0].entity, round[0].entity);
    assert!(!scene.exists(round[0].entity) && round[0].parts.iter().all(|part| !scene.exists(*part)));
    assert_eq!(cube[0].parts.len(), bodies::parts(shapes::BOX, 1.0).len());
    // Twice the size is another drawing too.
    let larger = scene.show(0, &[Body { size: 2.0, ..boxed }], |seen| seen.iter().any(|seen| seen.drawn.size == 2.0));
    assert_eq!(larger.len(), 1);
    assert_ne!(larger[0].entity, cube[0].entity);
    assert!(!scene.exists(cube[0].entity));
    // Listed as it was, it is not made again.
    let still = scene.show(0, &[Body { size: 2.0, ..boxed }], |_| true);
    assert_eq!(still[0].entity, larger[0].entity);
    Ok(())
}

#[test]
fn the_bodies_of_two_worlds_are_kept_apart_even_when_they_have_the_same_names() -> triq::Result {
    let mut scene = Scene::new("apart", 2)?;
    scene.show(0, &[ball("a", 1.0), ball("b", 2.0)], |seen| seen.len() == 2);
    let both = scene.show(1, &[ball("a", -5.0)], |seen| seen.len() == 3);
    // Two bodies called a, one from each world, are two entities, each where its own world says.
    let (first, second) = (scene.source(0), scene.source(1));
    let named_a: Vec<&Seen> = both.iter().filter(|seen| seen.drawn.name == "a").collect();
    assert_eq!(named_a.len(), 2);
    let from = |source: &str| named_a.iter().find(|seen| seen.drawn.source == source).expect("one from each world");
    assert_eq!(from(&first).place.translation.to_array(), frames::position([1.0, 0.0, 0.0]));
    assert_eq!(from(&second).place.translation.to_array(), frames::position([-5.0, 0.0, 0.0]));
    // The second world has no bodies now. The first world's stay.
    let left = scene.show(1, &[], |seen| seen.len() == 2);
    assert!(left.iter().all(|seen| seen.drawn.source == first));
    assert!(!scene.exists(from(&second).entity));
    assert_eq!(left.iter().map(|seen| seen.entity).collect::<Vec<_>>(), [from(&first).entity, both[1].entity]);
    Ok(())
}

#[test]
fn the_bodies_of_a_world_that_goes_quiet_are_taken_away_after_a_second() -> triq::Result {
    let mut scene = Scene::new("quiet", 2)?;
    scene.show(1, &[ball("stays", 0.0)], |seen| seen.len() == 1);
    // The step at which the list is heard is the step at which its body is first drawn.
    scene.show(0, &[ball("goes", 3.0)], |seen| seen.len() == 2);
    let other = scene.source(1);
    let keep_other = |scene: &mut Scene| {
        scene.worlds[1].bodies.send_slice_with(&[ball("stays", 0.0)], World::default()).expect("send");
    };
    // World 0 says nothing more. A step is a tenth of a second: nine are less than a second.
    for step in 1..10 {
        keep_other(&mut scene);
        assert_eq!(scene.step().len(), 2, "after {step} tenths of a second");
    }
    keep_other(&mut scene);
    let seen = scene.step();
    assert_eq!(seen.len(), 1, "a second after it was heard: {seen:#?}");
    assert_eq!(seen[0].drawn.source, other, "the world that goes on sending is drawn on");
    Ok(())
}

#[test]
fn a_shape_that_is_not_known_is_drawn_as_a_box_and_reported_once_on_the_node() -> triq::Result {
    let mut scene = Scene::new("odd", 1)?;
    scene.show(0, &[ball("known", 0.0)], |seen| seen.len() == 1);
    assert_eq!(scene.node()?.errors, 0, "a ball is a shape it knows");
    let odd = Body { shape: 99, ..ball("odd", 2.0) };
    let seen = scene.show(0, &[odd], |seen| seen.iter().any(|seen| seen.drawn.name == "odd"));
    assert_eq!(seen[0].parts.len(), bodies::parts(shapes::BOX, 1.0).len());
    for _ in 0..5 {
        scene.show(0, &[odd], |_| true);
    }
    let node = scene.node()?;
    assert_eq!(node.errors, 1, "reported once, though listed at every step: {node:?}");
    let problem = node.last_error.unwrap_or_default();
    assert!(problem.contains("odd") && problem.contains("99"), "{problem}");
    Ok(())
}
