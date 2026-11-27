//! How the bodies of a physics world are drawn: the parts of each shape and which lists are kept,
//! with no engine; then the program itself, built as its `main` builds it without a window and
//! stepped here, with pretend worlds in a runtime of the test's own wired to its `bodies` node.
//! Last, the name of each body, written over it on the window's own view: here on a view of the
//! test's own, a camera with a picture to draw on in place of a window.
//!
//! A body's size is the width of the smallest ball about its centre that holds all of it. The
//! parts of a shape are those of a body one metre in size.
use bevy::app::PluginsState;
use bevy::camera::RenderTarget;
use bevy::camera::primitives::Aabb;
use bevy::color::Color;
use bevy::math::Vec3A;
use bevy::pbr::{MeshMaterial3d, StandardMaterial};
use bevy::prelude::{
    App, Assets, Camera3d, Changed, Children, Entity, GlobalTransform, Image, Last, Mesh3d, Name, Node,
    PerspectiveProjection, Projection, Query, ResMut, Resource, Text, Transform, Val, Vec2, Vec3, Visibility, With,
};
use bevy::render::render_resource::TextureFormat;
use bevy::time::TimeUpdateStrategy;
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq::{NodeInfo, Remote};
use triq_message_types::{Body, World, shapes};
use triq_simulator_bevy::bodies::{self, Part, Shown, Solid, Worlds};
use triq_simulator_bevy::{BODIES, Drawn, NameOf, Overview, frames};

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

/// The marks that show which way a body faces, and which way is its top.
fn is_marker(part: &Part) -> bool {
    part.name == "front" || part.name == "top"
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
fn every_part_but_a_marker_lies_within_the_ball_of_the_bodys_size_and_the_drawing_nearly_fills_it() {
    for shape in ALL {
        let parts = bodies::parts(shape);
        assert!(!parts.is_empty(), "shape {shape} has no parts");
        // The size is the width of the ball: what lies within it reaches half a metre from the middle.
        for part in parts.iter().filter(|part| !is_marker(part)) {
            assert!(furthest(part) <= 0.5 + 1e-9, "shape {shape}: {part:?} reaches {} m", furthest(part));
        }
        // A marker may stand a little proud of the ball, so that it is seen.
        for marker in parts.iter().filter(|part| is_marker(part)) {
            assert!(furthest(marker) <= 0.55, "shape {shape}: {marker:?} reaches {} m", furthest(marker));
        }
        // And the drawing is that large: some part reaches nine tenths of the way to the ball's edge.
        let widest = parts.iter().filter(|part| !is_marker(part)).map(furthest).fold(0.0, f64::max);
        assert!(widest >= 0.45, "shape {shape} reaches only {widest} m from the middle");
    }
}

#[test]
fn a_ball_and_a_box_fill_the_ball_of_their_size_exactly() {
    let ball = bodies::parts(shapes::BALL);
    let round = named(&ball, "ball");
    assert!(round.len() == 1 && round[0].place == [0.0; 3], "a ball is a ball in the middle: {round:?}");
    assert_eq!(round[0].solid, Solid::Ball { radius: 0.5 });

    let cube = bodies::parts(shapes::BOX);
    let block = named(&cube, "box");
    assert!(block.len() == 1 && block[0].place == [0.0; 3], "a box is a block in the middle: {block:?}");
    let Solid::Block([front, right, down]) = block[0].solid else { panic!("a box is a block: {block:?}") };
    // A cube whose corners touch the ball: its diagonal is the body's size.
    assert!(close(front, right) && close(right, down) && close(front * 3f64.sqrt(), 1.0), "{block:?}");
}

#[test]
fn a_multirotor_a_unicycle_a_ball_and_a_box_each_show_their_front_with_one_marker() {
    for shape in [shapes::MULTIROTOR, shapes::UNICYCLE, shapes::BALL, shapes::BOX] {
        let parts = bodies::parts(shape);
        let markers = named(&parts, "front");
        assert_eq!(markers.len(), 1, "shape {shape}");
        let marker = markers[0];
        // Ahead of the middle, on the line from the back to the front, and not below the middle:
        // it says which way is front, and a body upside down is seen to be.
        assert!(marker.place[0] > 0.1 && marker.place[1] == 0.0 && marker.place[2] <= 0.0, "shape {shape}: {marker:?}");
        // And it is seen as a marker: no other part has its colour.
        assert!(parts.iter().filter(|part| part.name != "front").all(|part| part.colour != marker.colour));
    }
}

#[test]
fn a_ball_and_a_box_show_their_top_too_and_both_marks_stand_out_so_that_any_turn_is_seen() {
    for (shape, main) in [(shapes::BALL, "ball"), (shapes::BOX, "box")] {
        let parts = bodies::parts(shape);
        let (front, top) = (named(&parts, "front"), named(&parts, "top"));
        assert_eq!((front.len(), top.len()), (1, 1), "shape {shape}");
        let (front, top) = (front[0], top[0]);
        // Straight above the middle: up is a negative down.
        assert!(top.place[0] == 0.0 && top.place[1] == 0.0 && top.place[2] < 0.0, "shape {shape}: {top:?}");
        assert!(parts.iter().filter(|part| part.name != "top").all(|part| part.colour != top.colour), "shape {shape}");
        // Each stands out of the solid it is on, along its own axis, by a centimetre or more.
        let solid = named(&parts, main)[0].solid;
        let surface = measures(&solid)[0] / 2.0;
        let out_front = front.place[0] + measures(&front.solid)[0] / 2.0;
        let out_top = -top.place[2] + measures(&top.solid)[2] / 2.0;
        assert!(out_front > surface + 0.01 && out_top > surface + 0.01, "shape {shape}: {front:?}, {top:?}");
    }
}

#[test]
fn a_multirotor_has_four_flat_rotors_above_the_ends_of_two_crossed_arms_that_show_between_them() {
    let parts = bodies::parts(shapes::MULTIROTOR);
    let (rotors, arms, hulls) = (named(&parts, "rotor"), named(&parts, "arm"), named(&parts, "hull"));
    assert_eq!((rotors.len(), arms.len(), hulls.len()), (4, 2, 1));
    // One ahead on the right, one behind on the right, one behind on the left, one ahead on the left.
    let mut corners: Vec<(f64, f64)> =
        rotors.iter().map(|rotor| (rotor.place[0].signum(), rotor.place[1].signum())).collect();
    corners.sort_by(|a, b| a.partial_cmp(b).unwrap());
    assert_eq!(corners, [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)]);
    let out = rotors[0].place[0].hypot(rotors[0].place[1]);
    let Solid::Block([_, _, thick]) = arms[0].solid else { panic!("an arm is a block: {:?}", arms[0]) };
    let arms_top = arms[0].place[2] - thick / 2.0;
    for rotor in &rotors {
        // On a diagonal, all as far out, and lying flat: a thin disc whose axis is the body's down.
        assert!(close(rotor.place[0].abs(), rotor.place[1].abs()), "{rotor:?}");
        assert!(close(rotor.place[0].hypot(rotor.place[1]), out), "{rotor:?}");
        let Solid::Cylinder { radius, length } = rotor.solid else { panic!("a rotor is a disc: {rotor:?}") };
        assert!(length < radius / 4.0, "{rotor:?}");
        assert!(close(dot(turned(rotor.turn, DOWN), DOWN).abs(), 1.0), "{rotor:?}");
        // Above the arms, which are below it: its underside is higher than their top. Up is a negative down.
        assert!(
            rotor.place[2] + length / 2.0 < arms_top,
            "{rotor:?} is not above the arms, whose top is at {arms_top}"
        );
        // Seen from above, an arm shows for two thirds of its way out, before the rotor hides it.
        assert!(radius <= out / 3.0, "{rotor:?} hides the arms");
    }
    // Each arm runs along a diagonal from one rotor to the one across from it, and the two cross.
    let along: Vec<[f64; 3]> = arms.iter().map(|arm| turned(arm.turn, FRONT)).collect();
    for (arm, along) in arms.iter().zip(&along) {
        let Solid::Block([long, wide, _]) = arm.solid else { panic!("an arm is a block: {arm:?}") };
        assert!(long > 4.0 * wide && close(long / 2.0, out), "{arm:?}");
        assert!(close(along[0].abs(), FRAC_1_SQRT_2) && close(along[1].abs(), FRAC_1_SQRT_2), "{arm:?}");
        assert_eq!(arm.place, [0.0; 3]);
    }
    assert!(close(dot(along[0], along[1]), 0.0), "the arms cross: {along:?}");
}

#[test]
fn a_unicycle_has_a_wheel_on_each_side_that_turns_about_its_right() {
    let parts = bodies::parts(shapes::UNICYCLE);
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
    let parts = bodies::parts(shapes::FIXED_WING);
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
    for shape in ALL {
        assert_eq!(bodies::drawn_as(shape), shape);
    }
    for odd in [5, 99, u32::MAX] {
        assert_eq!(bodies::drawn_as(odd), shapes::BOX, "{odd}");
        assert_eq!(bodies::parts(odd), bodies::parts(shapes::BOX));
    }
    // A box is not drawn as anything else.
    for shape in [shapes::BALL, shapes::UNICYCLE, shapes::MULTIROTOR, shapes::FIXED_WING] {
        assert_ne!(bodies::parts(shape), bodies::parts(shapes::BOX), "shape {shape}");
    }
}

fn at(position: [f64; 3], attitude: [f64; 4], size: f32) -> Body {
    Body::new("thing", shapes::BALL, size, position, attitude)
}

#[test]
fn numbers_that_are_not_a_body_are_not_drawn() {
    let nan = f64::NAN;
    let not_a_body = [
        ("its place is not a number", at([0.0, nan, 0.0], LEVEL, 1.0)),
        ("its place is infinitely far", at([0.0, 0.0, f64::INFINITY], LEVEL, 1.0)),
        ("its attitude is not a number", at([0.0; 3], [0.0, 0.0, nan, 1.0], 1.0)),
        ("its attitude is infinite", at([0.0; 3], [f64::NEG_INFINITY, 0.0, 0.0, 1.0], 1.0)),
        ("its attitude has no length", at([0.0; 3], [0.0; 4], 1.0)),
        ("its size is not a number", at([0.0; 3], LEVEL, f32::NAN)),
        ("its size is infinite", at([0.0; 3], LEVEL, f32::INFINITY)),
        ("its size is nothing", at([0.0; 3], LEVEL, 0.0)),
        ("its size is less than nothing", at([0.0; 3], LEVEL, -2.0)),
    ];
    for (what, body) in not_a_body {
        assert!(Shown::of(&body).is_err(), "{what}: {body:?}");
    }
    let shown = Shown::of(&Body::new("thing", shapes::BOX, 2.5, [1.0, 2.0, -3.0], LEVEL));
    assert_eq!(shown, Ok(Shown { shape: shapes::BOX, position: [1.0, 2.0, -3.0], attitude: LEVEL, size: 2.5 }));
}

#[test]
fn an_attitude_is_made_a_turn_of_length_one_however_long_it_was() {
    let attitude = |attitude: [f64; 4]| Shown::of(&at([0.0; 3], attitude, 1.0)).map(|shown| shown.attitude);
    // Three times too long: the same turn, a third as long.
    assert_eq!(attitude([0.0, 0.0, 0.0, 3.0]), Ok(LEVEL));
    let half = attitude([0.0, 0.0, 3.0, 3.0]).expect("a turn");
    assert!(close(half[2], FRAC_1_SQRT_2) && close(half[3], FRAC_1_SQRT_2) && half[..2] == [0.0, 0.0], "{half:?}");
    // Numbers so large that their squares are more than a number holds, or so small that theirs are nothing.
    let large = attitude([1e300; 4]).expect("a turn");
    assert!(large.iter().all(|part| close(*part, 0.5)), "{large:?}");
    assert_eq!(attitude([1e-320, 0.0, 0.0, 0.0]), Ok([1.0, 0.0, 0.0, 0.0]));
}

fn ms(millis: u64) -> Duration {
    Duration::from_millis(millis)
}

fn ball(name: &str, north: f64) -> Body {
    Body::new(name, shapes::BALL, 1.0, [north, 0.0, 0.0], LEVEL)
}

/// The bodies to draw, as the worlds that list them, their names in the list, and how far north they are.
fn listed(worlds: &Worlds) -> Vec<(String, String, f64)> {
    let listed = worlds.listed();
    let mut listed: Vec<_> =
        listed.rest().map(|(source, name, shown)| (source.to_owned(), name.to_owned(), shown.position[0])).collect();
    listed.sort_by(|a, b| a.partial_cmp(b).unwrap());
    listed
}

fn one(source: &str, name: &str, north: f64) -> (String, String, f64) {
    (source.to_owned(), name.to_owned(), north)
}

#[test]
fn the_newest_list_of_a_world_is_drawn_until_it_is_a_second_old() {
    const WORLD: &str = "physics/world/bodies";
    let mut worlds = Worlds::default();
    worlds.hear(WORLD, &[ball("a", 1.0), ball("b", 2.0)], ms(100));
    assert_eq!(listed(&worlds), [one(WORLD, "a", 1.0), one(WORLD, "b", 2.0)]);
    // A newer list replaces the one before: b is gone from it, and a has moved.
    worlds.hear(WORLD, &[ball("a", 5.0)], ms(400));
    assert_eq!(listed(&worlds), [one(WORLD, "a", 5.0)]);
    // Its bodies are drawn for a second after it came, and no longer: the world has stopped.
    worlds.forget_quiet(ms(1399));
    assert_eq!(listed(&worlds), [one(WORLD, "a", 5.0)]);
    worlds.forget_quiet(ms(1400));
    assert!(listed(&worlds).is_empty());
}

#[test]
fn each_world_has_its_own_list_and_an_empty_one_takes_away_only_its_own_bodies() {
    const ONE: &str = "physics/world/bodies";
    const OTHER: &str = "elsewhere/world/bodies";
    let mut worlds = Worlds::default();
    worlds.hear(ONE, &[ball("a", 1.0), ball("b", 2.0)], ms(0));
    worlds.hear(OTHER, &[ball("a", -7.0)], ms(0));
    // Two bodies called a, one in each world, are two bodies.
    assert_eq!(listed(&worlds), [one(OTHER, "a", -7.0), one(ONE, "a", 1.0), one(ONE, "b", 2.0)]);
    // A world with no bodies sends an empty list. It takes its own bodies away at once, and no others.
    worlds.hear(OTHER, &[], ms(500));
    assert_eq!(listed(&worlds), [one(ONE, "a", 1.0), one(ONE, "b", 2.0)]);
    // The other world's list is as old as it is, whatever came from elsewhere since.
    worlds.forget_quiet(ms(1000));
    assert!(listed(&worlds).is_empty());
}

#[test]
fn a_body_drawn_is_taken_from_the_list_by_its_world_and_name_and_the_rest_are_to_be_made() {
    const WORLD: &str = "physics/world/bodies";
    let mut worlds = Worlds::default();
    worlds.hear(WORLD, &[ball("a", 1.0), ball("b", 2.0)], ms(0));
    let mut listed = worlds.listed();
    assert_eq!(listed.take(WORLD, "a", shapes::BALL).map(|shown| shown.position[0]), Some(1.0));
    // Taken once, it is not there to take again, nor to be made.
    assert_eq!(listed.take(WORLD, "a", shapes::BALL), None);
    // One drawn as another shape, of another world or of a name not listed is not taken: it is to be made anew.
    assert_eq!(listed.take(WORLD, "b", shapes::BOX), None);
    assert_eq!(listed.take("elsewhere/world/bodies", "b", shapes::BALL), None);
    assert_eq!(listed.take(WORLD, "c", shapes::BALL), None);
    let rest: Vec<(&str, &str)> = listed.rest().map(|(source, name, _)| (source, name)).collect();
    assert_eq!(rest, [(WORLD, "b")]);
    assert!(listed.problems.is_empty(), "{:?}", listed.problems);
}

#[test]
fn of_two_bodies_of_one_name_in_a_list_one_is_drawn_whatever_their_order_and_it_is_said() {
    const WORLD: &str = "physics/world/bodies";
    let twins = [ball("twin", 1.0), Body { shape: shapes::BOX, ..ball("twin", 2.0) }, ball("other", 3.0)];
    let mut worlds = Worlds::default();
    worlds.hear(WORLD, &twins, ms(0));
    // The first of a name is the one to make.
    assert_eq!(listed(&worlds), [one(WORLD, "other", 3.0), one(WORLD, "twin", 1.0)]);
    let problems = worlds.listed().problems;
    assert_eq!(problems.len(), 1, "{problems:?}");
    assert!(problems.iter().all(|problem| problem.contains("twin") && problem.contains(WORLD)), "{problems:?}");
    // Whichever comes first, one drawn as a box stays one: the twin that is a box is the one it follows.
    for order in [[twins[0], twins[1]], [twins[1], twins[0]]] {
        worlds.hear(WORLD, &order, ms(0));
        let mut listed = worlds.listed();
        assert_eq!(listed.take(WORLD, "twin", shapes::BOX).map(|shown| shown.position[0]), Some(2.0));
        assert_eq!(listed.rest().count(), 0, "the other twin is not made as well");
    }
}

#[test]
fn a_body_whose_numbers_are_not_a_bodys_is_left_out_and_said() {
    const WORLD: &str = "physics/world/bodies";
    let mut worlds = Worlds::default();
    let broken = Body { size: -1.0, ..ball("broken", 1.0) };
    worlds.hear(WORLD, &[broken, ball("whole", 2.0)], ms(0));
    let mut listed = worlds.listed();
    assert_eq!(listed.take(WORLD, "broken", shapes::BALL), None);
    assert_eq!(listed.rest().map(|(_, name, _)| name).collect::<Vec<_>>(), ["whole"]);
    assert_eq!(listed.problems.len(), 1);
    assert!(listed.problems.iter().all(|problem| problem.contains("broken") && problem.contains(WORLD)));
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
    /// `step` passes in the program at each of its steps.
    fn new(name: &str, worlds: usize, step: Duration) -> triq::Result<Self> {
        let program = format!("{name}{}", std::process::id());
        let mut app = triq_simulator_bevy::app(Runtime::new(&program)?, true, 60.0)?;
        // As the program's own loop does first: let the plugins finish setting up.
        while app.plugins_state() == PluginsState::Adding {
            bevy::tasks::tick_global_task_pools_on_main_thread();
        }
        app.finish();
        app.cleanup();
        app.insert_resource(TimeUpdateStrategy::ManualDuration(step));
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

    /// World `index` sends `bodies` once.
    fn send(&self, index: usize, bodies: &[Body]) {
        let time = self.steps as f64 / 400.0;
        self.worlds[index].bodies.send_slice_with(bodies, World { time }).expect("send the bodies");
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
            self.send(index, bodies);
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

/// Whether a body is drawn where `body` is: placed, turned and as large as it says.
fn drawn_at(seen: &Seen, body: &Body) -> bool {
    seen.place.translation.to_array() == frames::position(body.position)
        && seen.place.rotation.to_array() == frames::rotation(body.attitude)
        && seen.place.scale == Vec3::splat(body.size)
}

#[test]
fn a_list_of_two_bodies_is_two_entities_where_it_says_each_made_of_the_parts_of_its_shape() -> triq::Result {
    let mut scene = Scene::new("drawn", 1, STEP)?;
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
        assert_eq!(seen.drawn.shape, body.shape);
        // Where the list says, turned as it says, through the one change of axes as everything
        // is, and as large as it says: its parts are those of a body a metre in size, scaled.
        assert!(drawn_at(seen, body), "{} is drawn {:?}", body.name(), seen.place);
        // Each part is a child of it, of its size, where it is on the body, and in its colour.
        let parts = bodies::parts(body.shape);
        assert_eq!(seen.parts.len(), parts.len(), "{}", body.name());
        let world = scene.app.world();
        for (child, part) in seen.parts.iter().zip(&parts) {
            let place = world.get::<Transform>(*child).expect("a part has a place");
            assert_eq!(place.translation.to_array(), frames::position(part.place), "{part:?}");
            assert_eq!(place.rotation.to_array(), frames::rotation(part.turn), "{part:?}");
            assert_eq!(place.scale, Vec3::ONE, "{part:?}");
            assert_eq!(world.get::<Name>(*child).map(|name| name.as_str()), Some(part.name));
            // A length has no sign: the solid's measures along its own axes are along Bevy's, without it.
            let bounds = world.get::<Aabb>(*child).expect("a part is drawn with a mesh");
            let expected = frames::position(measures(&part.solid)).map(|measure| measure.abs() / 2.0);
            let error = (bounds.half_extents - Vec3A::from_array(expected)).abs().max_element();
            assert!(error < 1e-5 && bounds.center.length() < 1e-5, "{part:?} is drawn {bounds:?}");
            assert!(world.get::<Mesh3d>(*child).is_some());
            let material = world.get::<MeshMaterial3d<StandardMaterial>>(*child).expect("a part has a colour");
            let colour =
                world.resource::<Assets<StandardMaterial>>().get(&material.0).map(|material| material.base_color);
            assert_eq!(colour, Some(Color::srgb(part.colour[0], part.colour[1], part.colour[2])), "{part:?}");
        }
    }
    // The multirotor faces east, and so its marker is east of its middle, along Bevy's x, as far
    // as its place on a body of half a metre.
    let world = scene.app.world();
    let marker =
        seen[0].parts.iter().find(|child| world.get::<Name>(**child).is_some_and(|name| name.as_str() == "front"));
    let at = |entity: Entity| world.get::<GlobalTransform>(entity).expect("placed").translation();
    let ahead = at(*marker.expect("a marker")) - at(seen[0].entity);
    let place = named(&bodies::parts(shapes::MULTIROTOR), "front")[0].place;
    let expected = Vec3::from_array(frames::position(turned(east, place.map(|along| along * 0.5))));
    assert!((ahead - expected).length() < 1e-5 && ahead.x > 0.05, "{ahead:?}, not {expected:?}");
    Ok(())
}

#[test]
fn a_newer_list_moves_the_bodies_and_one_without_a_body_takes_it_away_with_its_parts() -> triq::Result {
    let mut scene = Scene::new("moved", 1, STEP)?;
    let (a, b) = (ball("a", 1.0), Body::new("b", shapes::MULTIROTOR, 0.5, [0.0, 3.0, -1.0], LEVEL));
    let first = scene.show(0, &[a, b], |seen| seen.len() == 2);
    // The same bodies elsewhere: the same entities, moved, and turned.
    let (a, b) = (ball("a", -2.0), Body { position: [4.0, 4.0, -4.0], attitude: about(DOWN, 1.0), ..b });
    let moved = scene.show(0, &[a, b], |seen| seen.len() == 2 && drawn_at(&seen[0], &a) && drawn_at(&seen[1], &b));
    assert_eq!(moved.iter().map(|seen| seen.entity).collect::<Vec<_>>(), [first[0].entity, first[1].entity]);
    // A list without b: b goes, and its parts with it. a stays as it was.
    let left = scene.show(0, &[a], |seen| seen.len() == 1);
    assert_eq!((left[0].entity, left[0].parts.clone()), (moved[0].entity, moved[0].parts.clone()));
    assert!(!scene.exists(moved[1].entity) && moved[1].parts.iter().all(|part| !scene.exists(*part)));
    Ok(())
}

#[test]
fn an_empty_list_takes_away_every_body_of_its_world_at_the_next_step() -> triq::Result {
    let mut scene = Scene::new("emptied", 1, STEP)?;
    let drawn = scene.show(0, &[ball("a", 1.0), ball("b", 2.0)], |seen| seen.len() == 2);
    // The world is heard: a list sent now is taken at the next step.
    scene.show(0, &[ball("a", 3.0), ball("b", 2.0)], |seen| seen.len() == 2 && drawn_at(&seen[0], &ball("a", 3.0)));
    scene.send(0, &[]);
    assert!(scene.step().is_empty(), "one step after the empty list, a tenth of a second");
    assert!(drawn.iter().all(|seen| !scene.exists(seen.entity) && seen.parts.iter().all(|part| !scene.exists(*part))));
    Ok(())
}

#[test]
fn a_body_listed_as_another_shape_is_made_anew_and_at_another_size_is_scaled() -> triq::Result {
    let mut scene = Scene::new("remade", 1, STEP)?;
    let round = scene.show(0, &[ball("thing", 1.0)], |seen| seen.len() == 1);
    let boxed = Body { shape: shapes::BOX, ..ball("thing", 1.0) };
    let cube = scene.show(0, &[boxed], |seen| seen.iter().any(|seen| seen.drawn.shape == shapes::BOX));
    assert_eq!(cube.len(), 1);
    assert_ne!(cube[0].entity, round[0].entity);
    assert!(!scene.exists(round[0].entity) && round[0].parts.iter().all(|part| !scene.exists(*part)));
    assert_eq!(cube[0].parts.len(), bodies::parts(shapes::BOX).len());
    // Twice the size is the same drawing, twice as large.
    let larger = Body { size: 2.0, ..boxed };
    let grown = scene.show(0, &[larger], |seen| seen.iter().any(|seen| drawn_at(seen, &larger)));
    assert_eq!((grown.len(), grown[0].entity, grown[0].parts.clone()), (1, cube[0].entity, cube[0].parts.clone()));
    Ok(())
}

/// The bodies whose place Bevy was told of anew in the last step, whether or not it changed.
#[derive(Resource, Default)]
struct Moved(Vec<Entity>);

fn note_moved(mut moved: ResMut<Moved>, bodies: Query<Entity, (With<Drawn>, Changed<Transform>)>) {
    moved.0 = bodies.iter().collect();
}

#[test]
fn a_body_listed_where_it_is_is_not_placed_again() -> triq::Result {
    let mut scene = Scene::new("still", 1, STEP)?;
    scene.app.init_resource::<Moved>().add_systems(Last, note_moved);
    let (a, b) = (ball("a", 1.0), ball("b", 2.0));
    let drawn = scene.show(0, &[a, b], |seen| seen.len() == 2);
    // Listed again where they are: Bevy is told of no change, and works out nothing again.
    scene.show(0, &[a, b], |_| true);
    assert!(scene.app.world().resource::<Moved>().0.is_empty(), "placed again where it was");
    // One of them moves, and only its place is new.
    scene.show(0, &[a, ball("b", 3.0)], |_| true);
    assert_eq!(scene.app.world().resource::<Moved>().0, [drawn[1].entity]);
    Ok(())
}

#[test]
fn the_bodies_of_two_worlds_are_kept_apart_even_when_they_have_the_same_names() -> triq::Result {
    let mut scene = Scene::new("apart", 2, STEP)?;
    scene.show(0, &[ball("a", 1.0), ball("b", 2.0)], |seen| seen.len() == 2);
    let both = scene.show(1, &[ball("a", -5.0)], |seen| seen.len() == 3);
    // Two bodies called a, one from each world, are two entities, each where its own world says.
    let (first, second) = (scene.source(0), scene.source(1));
    let named_a: Vec<&Seen> = both.iter().filter(|seen| seen.drawn.name == "a").collect();
    assert_eq!(named_a.len(), 2);
    let from = |source: &str| named_a.iter().find(|seen| seen.drawn.source == source).expect("one from each world");
    assert!(drawn_at(from(&first), &ball("a", 1.0)) && drawn_at(from(&second), &ball("a", -5.0)));
    // The second world has no bodies now. The first world's stay.
    let left = scene.show(1, &[], |seen| seen.len() == 2);
    assert!(left.iter().all(|seen| seen.drawn.source == first));
    assert!(!scene.exists(from(&second).entity));
    assert_eq!(left.iter().map(|seen| seen.entity).collect::<Vec<_>>(), [from(&first).entity, both[1].entity]);
    Ok(())
}

#[test]
fn the_lists_of_two_worlds_sent_before_one_step_are_both_drawn_after_it() -> triq::Result {
    let mut scene = Scene::new("together", 2, STEP)?;
    scene.show(0, &[ball("a", 1.0)], |seen| seen.len() == 1);
    scene.show(1, &[ball("b", 2.0)], |seen| seen.len() == 2);
    let (a, b) = (ball("a", 7.0), ball("b", 8.0));
    scene.send(0, &[a]);
    scene.send(1, &[b]);
    let seen = scene.step();
    assert!(drawn_at(&seen[0], &a) && drawn_at(&seen[1], &b), "both lists are taken at one step: {seen:#?}");
    Ok(())
}

#[test]
fn the_bodies_of_a_world_that_goes_quiet_are_taken_away_after_a_second() -> triq::Result {
    let mut scene = Scene::new("quiet", 2, STEP)?;
    scene.show(1, &[ball("stays", 0.0)], |seen| seen.len() == 1);
    // The step at which the list is heard is the step at which its body is first drawn.
    scene.show(0, &[ball("goes", 3.0)], |seen| seen.len() == 2);
    // World 0 says nothing more. A step is a tenth of a second: nine are less than a second.
    for step in 1..10 {
        scene.send(1, &[ball("stays", 0.0)]);
        assert_eq!(scene.step().len(), 2, "after {step} tenths of a second");
    }
    scene.send(1, &[ball("stays", 0.0)]);
    let seen = scene.step();
    assert_eq!(seen.len(), 1, "a second after it was heard: {seen:#?}");
    assert_eq!(seen[0].drawn.source, scene.source(1), "the world that goes on sending is drawn on");
    Ok(())
}

#[test]
fn a_second_is_a_second_of_the_clock_however_long_a_frame_is() -> triq::Result {
    // Steps of six tenths of a second: longer than Bevy lets its own game clock move in one frame.
    let mut scene = Scene::new("slow", 1, Duration::from_millis(600))?;
    scene.show(0, &[ball("goes", 3.0)], |seen| seen.len() == 1);
    assert_eq!(scene.step().len(), 1, "six tenths of a second after it was heard");
    assert!(scene.step().is_empty(), "twelve tenths of a second after it was heard");
    Ok(())
}

#[test]
fn a_shape_that_is_not_known_is_drawn_as_a_box_and_reported_once_on_the_node() -> triq::Result {
    let mut scene = Scene::new("odd", 1, STEP)?;
    scene.show(0, &[ball("known", 0.0)], |seen| seen.len() == 1);
    assert_eq!(scene.node()?.errors, 0, "a ball is a shape it knows");
    let odd = Body { shape: 99, ..ball("odd", 2.0) };
    let seen = scene.show(0, &[odd], |seen| seen.iter().any(|seen| seen.drawn.name == "odd"));
    assert_eq!(seen[0].parts.len(), bodies::parts(shapes::BOX).len());
    for _ in 0..5 {
        scene.show(0, &[odd], |_| true);
    }
    let node = scene.node()?;
    assert_eq!(node.errors, 1, "reported once, though listed at every step: {node:?}");
    let problem = node.last_error.unwrap_or_default();
    assert!(problem.contains("odd") && problem.contains("99"), "{problem}");
    Ok(())
}

#[test]
fn a_body_whose_numbers_are_not_a_bodys_is_not_drawn_and_is_reported_once_while_it_lasts() -> triq::Result {
    let mut scene = Scene::new("broken", 1, STEP)?;
    let nan = f64::NAN;
    let broken = [
        Body::new("lost", shapes::BALL, 1.0, [nan, 0.0, 0.0], LEVEL),
        Body::new("far", shapes::BALL, 1.0, [0.0, f64::INFINITY, 0.0], LEVEL),
        Body::new("unturned", shapes::BALL, 1.0, [0.0; 3], [0.0; 4]),
        Body::new("muddled", shapes::BALL, 1.0, [0.0; 3], [nan, 0.0, 0.0, 1.0]),
        Body::new("vast", shapes::BALL, f32::INFINITY, [0.0; 3], LEVEL),
        Body::new("nothing", shapes::BALL, 0.0, [0.0; 3], LEVEL),
        Body::new("inside_out", shapes::BALL, -1.0, [0.0; 3], LEVEL),
    ];
    // An attitude three times too long is the same turn.
    let long =
        Body::new("long", shapes::BOX, 1.0, [2.0, 0.0, 0.0], [0.0, 0.0, 3.0 * FRAC_1_SQRT_2, 3.0 * FRAC_1_SQRT_2]);
    let whole = ball("whole", 1.0);
    let mut list = broken.to_vec();
    list.extend([long, whole]);
    let seen = scene.show(0, &list, |seen| !seen.is_empty());
    let names: Vec<&str> = seen.iter().map(|seen| seen.drawn.name.as_str()).collect();
    assert_eq!(names, ["long", "whole"]);
    assert!(drawn_at(&seen[0], &Body { attitude: about(DOWN, FRAC_PI_2), ..long }), "{:?}", seen[0].place);
    for _ in 0..5 {
        scene.show(0, &list, |_| true);
    }
    let node = scene.node()?;
    assert_eq!(node.errors, broken.len() as u64, "each is reported once while it lasts: {node:?}");
    // A body drawn whose numbers stop being a body's goes, and is reported.
    let shrunk = Body { size: 0.0, ..whole };
    let left = scene.show(0, &[long, shrunk], |seen| seen.len() == 1);
    assert_eq!(left[0].drawn.name, "long");
    let node = scene.node()?;
    assert_eq!(node.errors, broken.len() as u64 + 1, "{node:?}");
    assert!(node.last_error.unwrap_or_default().contains("whole"));
    Ok(())
}

#[test]
fn two_bodies_of_one_name_in_a_list_are_drawn_as_one_that_is_not_made_anew_when_they_swap() -> triq::Result {
    let mut scene = Scene::new("twins", 1, STEP)?;
    let (round, square) = (ball("twin", 1.0), Body { shape: shapes::BOX, ..ball("twin", 2.0) });
    let first = scene.show(0, &[round, square], |seen| seen.len() == 1);
    for order in [[square, round], [round, square], [square, round], [round, square]] {
        let seen = scene.show(0, &order, |_| true);
        assert_eq!(seen.len(), 1, "one of them is drawn");
        assert_eq!(seen[0].entity, first[0].entity, "and it is not made anew when they swap");
    }
    let node = scene.node()?;
    assert_eq!(node.errors, 1, "said once while it lasts: {node:?}");
    assert!(node.last_error.unwrap_or_default().contains("twin"));
    Ok(())
}

/// A view for the names to be written on, in place of a window's: a camera whose picture is 800
/// by 600, 2 m up over the world's origin, level and looking north, 60° from top to bottom.
fn view(scene: &mut Scene) -> Entity {
    let world = scene.app.world_mut();
    let picture = Image::new_target_texture(800, 600, TextureFormat::Rgba8UnormSrgb, None);
    let picture = world.resource_mut::<Assets<Image>>().add(picture);
    let lens = PerspectiveProjection { fov: 60f32.to_radians(), aspect_ratio: 800.0 / 600.0, ..Default::default() };
    let level = Transform::from_translation(Vec3::from_array(frames::position([0.0, 0.0, -2.0])));
    world
        .spawn((
            Overview,
            Camera3d::default(),
            Projection::Perspective(lens),
            RenderTarget::Image(picture.into()),
            level,
        ))
        .id()
}

/// The names written on the view, in order: what each says, where on the picture the middle of
/// its foot is, in pixels from the left and from the top, and whether it is to be seen.
fn names(scene: &mut Scene) -> Vec<(String, Vec2, bool)> {
    let px = |length: Val| match length {
        Val::Px(length) => length,
        other => panic!("a name is placed in pixels, not {other:?}"),
    };
    let world = scene.app.world_mut();
    let mut names: Vec<(String, Vec2, bool)> = world
        .query::<(&NameOf, &Text, &Node, &Visibility)>()
        .iter(world)
        .map(|(_, text, node, seen)| {
            let foot = Vec2::new(px(node.left) + px(node.width) / 2.0, 600.0 - px(node.bottom));
            (text.0.clone(), foot, *seen != Visibility::Hidden)
        })
        .collect();
    names.sort_by(|a, b| a.0.cmp(&b.0));
    names
}

/// How far from the middle of the view's picture, in pixels, something is drawn that is `across`
/// metres to the side of where the view looks, or above it, `ahead` metres on: the picture is
/// 600 high for the 60° it sees, so half of it is `ahead` times the tangent of 30°.
fn pixels(across: f32, ahead: f32) -> f32 {
    across / (ahead * 30f32.to_radians().tan()) * 300.0
}

#[test]
fn the_name_of_each_body_is_written_over_it_on_the_windows_own_view() -> triq::Result {
    let mut scene = Scene::new("named", 1, STEP)?;
    view(&mut scene);
    // A ball a metre wide 10 m north of the view and level with it; a multirotor as far on,
    // 3 m to the east; and a ball as far behind the view.
    let ahead = Body::new("alpha.body", shapes::BALL, 1.0, [10.0, 0.0, -2.0], LEVEL);
    let right = Body::new("bravo.body", shapes::MULTIROTOR, 1.0, [10.0, 3.0, -2.0], LEVEL);
    let behind = Body::new("charlie.body", shapes::BALL, 1.0, [-10.0, 0.0, -2.0], LEVEL);
    let list = [ahead, right, behind];
    scene.show(0, &list, |seen| seen.len() == 3);
    // The view's picture has its size a frame after it is made, and a name its place a frame on.
    // `seen` of the bodies listed are before the view.
    let written = |scene: &mut Scene, list: &[Body], seen: usize| {
        for _ in 0..30 {
            scene.show(0, list, |_| true);
            let names = names(scene);
            if names.len() == list.len() && names.iter().filter(|name| name.2).count() == seen {
                return names;
            }
        }
        panic!("the names were not written: {:?}", names(scene))
    };
    let named = written(&mut scene, &list, 2);
    assert_eq!(
        named.iter().map(|name| name.0.as_str()).collect::<Vec<_>>(),
        ["alpha.body", "bravo.body", "charlie.body"]
    );

    // Each name is over its body: its middle where the body's is across the picture, and its
    // foot above the top of the body, which is half a metre over its centre, and near it.
    let top = 300.0 - pixels(0.5, 10.0);
    let (alpha, bravo, charlie) = (&named[0], &named[1], &named[2]);
    assert!(alpha.2 && (alpha.1.x - 400.0).abs() < 1.0, "{alpha:?}");
    assert!(alpha.1.y < top && alpha.1.y > top - 20.0, "{alpha:?}, over {top}");
    assert!(bravo.2 && (bravo.1.x - (400.0 + pixels(3.0, 10.0))).abs() < 1.0, "{bravo:?}");
    assert!((bravo.1.y - alpha.1.y).abs() < 1.0, "as high over the picture as the other: {bravo:?}");
    // What is behind the view has no place on its picture: its name is not to be seen.
    assert!(!charlie.2, "{charlie:?}");

    // A body that moves takes its name along: 2 m higher, and twice as large, its name is over
    // its top there.
    let higher = Body { size: 2.0, position: [10.0, 0.0, -4.0], ..ahead };
    let named = written(&mut scene, &[higher, right, behind], 2);
    let top = 300.0 - pixels(2.0 + 1.0, 10.0);
    assert!(named[0].1.y < top && named[0].1.y > top - 20.0, "{:?}, over {top}", named[0]);
    assert!((named[0].1.x - 400.0).abs() < 1.0, "{:?}", named[0]);

    // A body that is listed no more takes its name with it.
    let named = written(&mut scene, &[higher, behind], 1);
    assert_eq!(named.iter().map(|name| name.0.as_str()).collect::<Vec<_>>(), ["alpha.body", "charlie.body"]);
    Ok(())
}

#[test]
fn no_names_are_written_where_there_is_no_view_to_write_them_on() -> triq::Result {
    // Without a window the program has no view of its own: the pictures its cameras send are
    // what they see, with nothing written on them.
    let mut scene = Scene::new("unnamed", 1, STEP)?;
    let list = [ball("a", 1.0), ball("b", 2.0)];
    for _ in 0..10 {
        scene.show(0, &list, |seen| seen.len() == 2);
    }
    assert_eq!(names(&mut scene), []);
    Ok(())
}
