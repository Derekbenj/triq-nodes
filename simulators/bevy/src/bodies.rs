//! What the `bodies` node draws: each shape as a few solids, and which of the bodies that
//! physics worlds have listed are still to be drawn. Plain data; no engine, no transport.
//!
//! A body's own axes are front, right and down, from its centre of mass, as everything that
//! moves here has, and its parts are placed along them. `scene.rs` makes each part an entity of
//! Bevy's, through `frames.rs` as everything else.
use std::collections::HashMap;
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4};
use std::time::Duration;
use triq_message_types::{Body, shapes};

/// One piece of a body's drawing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Part {
    /// What it is: a rotor, a wing, a wheel. The marker that shows which way a body faces is the `front`.
    pub name: &'static str,
    pub solid: Solid,
    /// Where its middle is on the body: metres along the body's front, right and down.
    pub place: [f64; 3],
    /// How it is turned on the body: an x, y, z, w quaternion that turns the part's own axes into the body's.
    pub turn: [f64; 4],
    /// Red, green and blue, from 0 to 1.
    pub colour: [f32; 3],
}

/// A solid of the kinds Bevy has, measured in metres along the part's own front, right and down.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Solid {
    /// A box this long along the part's front, right and down.
    Block([f64; 3]),
    /// A cylinder about the part's own down: its radius, and how long it is along down. A rotor
    /// and a wheel are short ones.
    Cylinder {
        radius: f64,
        length: f64,
    },
    Ball {
        radius: f64,
    },
}

/// Whether `shape` is one of [`shapes`].
pub fn known(shape: u32) -> bool {
    matches!(shape, shapes::BALL | shapes::BOX | shapes::UNICYCLE | shapes::MULTIROTOR | shapes::FIXED_WING)
}

/// The parts a body of `shape` is drawn with, when its largest measure is `size` metres. Every
/// part lies within a ball that large around the body's centre. A shape that is not one of
/// [`shapes`] is drawn as a box.
pub fn parts(shape: u32, size: f64) -> Vec<Part> {
    let parts = match shape {
        shapes::BALL => ball(),
        shapes::UNICYCLE => unicycle(),
        shapes::MULTIROTOR => multirotor(),
        shapes::FIXED_WING => fixed_wing(),
        _ => cube(),
    };
    parts.into_iter().map(|part| part.scaled(size)).collect()
}

/// What shows which way a body faces, on every shape that has one.
const MARKER: [f32; 3] = [0.95, 0.3, 0.1];
const LIGHT_GREY: [f32; 3] = [0.85, 0.86, 0.88];

const FRONT: [f64; 3] = [1.0, 0.0, 0.0];
const DOWN: [f64; 3] = [0.0, 0.0, 1.0];

/// A turn by `angle` radians about one of the body's axes, as an x, y, z, w quaternion. A turn
/// about down is to the right, seen from above.
fn about(axis: [f64; 3], angle: f64) -> [f64; 4] {
    let (sin, cos) = (angle / 2.0).sin_cos();
    [axis[0] * sin, axis[1] * sin, axis[2] * sin, cos]
}

/// A part that is not turned on its body.
fn part(name: &'static str, solid: Solid, place: [f64; 3], colour: [f32; 3]) -> Part {
    Part { name, solid, place, turn: [0.0, 0.0, 0.0, 1.0], colour }
}

impl Part {
    fn turned(self, turn: [f64; 4]) -> Self {
        Self { turn, ..self }
    }

    /// The part of a body `size` times as large.
    fn scaled(self, size: f64) -> Self {
        let solid = match self.solid {
            Solid::Block(lengths) => Solid::Block(lengths.map(|length| length * size)),
            Solid::Cylinder { radius, length } => Solid::Cylinder { radius: radius * size, length: length * size },
            Solid::Ball { radius } => Solid::Ball { radius: radius * size },
        };
        Self { solid, place: self.place.map(|along| along * size), ..self }
    }
}

// Each shape below is a body whose largest measure is one metre.

/// Two crossed arms, a rotor at each end lying flat a little above them, a small hull, and a
/// marker ahead of the hull. The rotors are at 45°, 135°, 225° and 315°, as an X quadrotor's are.
fn multirotor() -> Vec<Part> {
    const OUT: f64 = 0.32;
    let arm = Solid::Block([2.0 * OUT, 0.05, 0.04]);
    let rotor = Solid::Cylinder { radius: 0.16, length: 0.015 };
    let (dark, metal) = ([0.2, 0.21, 0.23], [0.45, 0.5, 0.55]);
    let mut parts = vec![
        part("hull", Solid::Block([0.2, 0.12, 0.07]), [0.0; 3], LIGHT_GREY),
        part("arm", arm, [0.0; 3], dark).turned(about(DOWN, FRAC_PI_4)),
        part("arm", arm, [0.0; 3], dark).turned(about(DOWN, -FRAC_PI_4)),
        part("front", Solid::Ball { radius: 0.04 }, [0.13, 0.0, 0.0], MARKER),
    ];
    for (front, right) in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
        let place = [front * OUT * FRAC_1_SQRT_2, right * OUT * FRAC_1_SQRT_2, -0.03];
        parts.push(part("rotor", rotor, place, metal));
    }
    parts
}

/// A fuselage, a wing across it at the centre of mass, and at the back a tailplane and a fin that
/// stands up from it. Its tail shows which way it faces.
fn fixed_wing() -> Vec<Part> {
    let blue = [0.2, 0.45, 0.85];
    vec![
        part("fuselage", Solid::Block([0.76, 0.08, 0.09]), [0.04, 0.0, 0.0], LIGHT_GREY),
        part("wing", Solid::Block([0.15, 0.96, 0.02]), [0.0; 3], blue),
        part("tailplane", Solid::Block([0.1, 0.32, 0.015]), [-0.32, 0.0, 0.0], blue),
        // Up is a negative down.
        part("fin", Solid::Block([0.1, 0.015, 0.13]), [-0.32, 0.0, -0.105], blue),
    ]
}

/// A chassis between two wheels, which turn about its right, and a marker on its front.
fn unicycle() -> Vec<Part> {
    let wheel = Solid::Cylinder { radius: 0.17, length: 0.08 };
    // A quarter turn about the front takes a cylinder's own down to the body's right.
    let across = about(FRONT, -FRAC_PI_2);
    let black = [0.12, 0.12, 0.12];
    vec![
        part("chassis", Solid::Block([0.8, 0.36, 0.18]), [0.0; 3], [0.95, 0.75, 0.15]),
        part("wheel", wheel, [0.0, -0.23, 0.0], black).turned(across),
        part("wheel", wheel, [0.0, 0.23, 0.0], black).turned(across),
        part("front", Solid::Ball { radius: 0.05 }, [0.41, 0.0, -0.04], MARKER),
    ]
}

/// A ball, and a small one standing out of its front. A ball's turn is seen by the marker alone.
fn ball() -> Vec<Part> {
    vec![
        part("ball", Solid::Ball { radius: 0.47 }, [0.0; 3], [0.15, 0.6, 0.45]),
        part("front", Solid::Ball { radius: 0.06 }, [0.44, 0.0, 0.0], MARKER),
    ]
}

/// A cube whose corners touch the ball of the body's size, and a plate on its front.
fn cube() -> Vec<Part> {
    let side = 1.0 / 3f64.sqrt();
    vec![
        part("box", Solid::Block([side; 3]), [0.0; 3], [0.6, 0.45, 0.3]),
        part("front", Solid::Block([0.04, 0.24, 0.24]), [side / 2.0 + 0.02, 0.0, 0.0], MARKER),
    ]
}

/// The bodies of every world that is heard: the newest list from each, and when it came.
///
/// A world is known by the output it sends on, and nothing of it is kept for longer than a
/// second without a new list: a world that has stopped, been unwired or gone is drawn no more.
/// A world with no bodies sends an empty list.
#[derive(Debug, Default)]
pub struct Worlds {
    /// By the output they came from: when the list came, and the list.
    newest: HashMap<String, (Duration, Vec<Body>)>,
}

impl Worlds {
    /// How long a world's list is drawn when no other comes after it.
    const PATIENCE: Duration = Duration::from_secs(1);

    /// The world that sends on `source` listed `bodies`, which came at `now`: how long the program
    /// had been running. The list takes the place of the one before it.
    pub fn hear(&mut self, source: &str, bodies: &[Body], now: Duration) {
        self.newest.insert(source.to_owned(), (now, bodies.to_vec()));
    }

    /// Forget the lists that have not been replaced for a second by `now`.
    pub fn forget_quiet(&mut self, now: Duration) {
        self.newest.retain(|_, (heard, _)| now.saturating_sub(*heard) < Self::PATIENCE);
    }

    /// The body called `name` in the newest list from `source`.
    pub fn body(&self, source: &str, name: &str) -> Option<&Body> {
        self.newest.get(source)?.1.iter().find(|body| body.name() == name)
    }

    /// Every body to draw, with the output of the world that lists it.
    pub fn bodies(&self) -> impl Iterator<Item = (&str, &Body)> {
        self.newest.iter().flat_map(|(source, (_, bodies))| bodies.iter().map(move |body| (source.as_str(), body)))
    }
}
