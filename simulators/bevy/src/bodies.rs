//! What the `bodies` node draws: each shape as a few solids, and which of the bodies that
//! physics worlds have listed are drawn, and where. Plain data; no engine, no transport.
//!
//! A body's own axes are front, right and down, from its centre of mass, as everything that
//! moves here has, and its parts are placed along them. A body's size is the width of the
//! smallest ball about its centre that holds all of it. The parts here are those of a body one
//! metre in size, and a body of another size is drawn as they are, scaled. `scene.rs` makes each
//! part an entity of Bevy's, through `frames.rs` as everything else.
use std::collections::hash_map::Entry;
use std::collections::{HashMap, HashSet};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4};
use std::time::Duration;
use triq_message_types::{Body, shapes};

/// One piece of a body's drawing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Part {
    /// What it is: a rotor, a wing, a wheel. The marks that show which way a body faces and which
    /// way is its top are the `front` and the `top`.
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

/// What makes the parts of a shape.
type Drawing = fn() -> Vec<Part>;

/// Every shape there is, and what a body of it is drawn with. A shape that is not here is drawn
/// as a box.
const SHAPES: [(u32, Drawing); 5] = [
    (shapes::BALL, ball),
    (shapes::BOX, cube),
    (shapes::UNICYCLE, unicycle),
    (shapes::MULTIROTOR, multirotor),
    (shapes::FIXED_WING, fixed_wing),
];

/// The shape a body of `shape` is drawn as: its own, or a box when it is not one of [`shapes`].
pub fn drawn_as(shape: u32) -> u32 {
    if SHAPES.iter().any(|(known, _)| *known == shape) { shape } else { shapes::BOX }
}

/// The parts a body of `shape` is drawn with, when it is one metre in size. Every part lies
/// within the ball a metre wide about its centre, but for the marks that show which way it
/// faces, which may stand a little out of it so that they are seen.
pub fn parts(shape: u32) -> Vec<Part> {
    SHAPES.iter().find(|(known, _)| *known == shape).map_or_else(cube, |(_, parts)| parts())
}

/// What shows which way a body faces, on every shape that has one.
const MARKER: [f32; 3] = [0.95, 0.3, 0.1];
/// What shows which way is the top of a body whose shape does not.
const TOP: [f32; 3] = [0.95, 0.9, 0.35];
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
}

/// Two crossed arms, a rotor lying flat just above each end, a small hull, and a marker ahead of
/// the hull. The rotors are at 45°, 135°, 225° and 315°, as an X quadrotor's are, and are small
/// enough that the arms show between them and the hull, seen from above.
fn multirotor() -> Vec<Part> {
    const OUT: f64 = 0.37;
    let arm = Solid::Block([2.0 * OUT, 0.05, 0.04]);
    let rotor = Solid::Cylinder { radius: 0.12, length: 0.015 };
    let (dark, metal) = ([0.2, 0.21, 0.23], [0.45, 0.5, 0.55]);
    let mut parts = vec![
        part("hull", Solid::Block([0.2, 0.12, 0.07]), [0.0; 3], LIGHT_GREY),
        part("arm", arm, [0.0; 3], dark).turned(about(DOWN, FRAC_PI_4)),
        part("arm", arm, [0.0; 3], dark).turned(about(DOWN, -FRAC_PI_4)),
        part("front", Solid::Ball { radius: 0.04 }, [0.13, 0.0, 0.0], MARKER),
    ];
    for (front, right) in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
        // Up is a negative down.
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
        part("chassis", Solid::Block([0.82, 0.36, 0.18]), [0.0; 3], [0.95, 0.75, 0.15]),
        part("wheel", wheel, [0.0, -0.23, 0.0], black).turned(across),
        part("wheel", wheel, [0.0, 0.23, 0.0], black).turned(across),
        part("front", Solid::Ball { radius: 0.05 }, [0.42, 0.0, -0.04], MARKER),
    ]
}

/// A ball that fills the ball of its size, with a small one standing out of its front and
/// another out of its top, so that any turn of it is seen.
fn ball() -> Vec<Part> {
    vec![
        part("ball", Solid::Ball { radius: 0.5 }, [0.0; 3], [0.15, 0.6, 0.45]),
        part("front", Solid::Ball { radius: 0.06 }, [0.47, 0.0, 0.0], MARKER),
        part("top", Solid::Ball { radius: 0.06 }, [0.0, 0.0, -0.47], TOP),
    ]
}

/// A cube whose corners touch the ball of its size, with a plate on its front and another on its
/// top, so that any turn of it is seen.
fn cube() -> Vec<Part> {
    let side = 1.0 / 3f64.sqrt();
    vec![
        part("box", Solid::Block([side; 3]), [0.0; 3], [0.6, 0.45, 0.3]),
        part("front", Solid::Block([0.04, 0.24, 0.24]), [side / 2.0 + 0.01, 0.0, 0.0], MARKER),
        part("top", Solid::Block([0.24, 0.24, 0.04]), [0.0, 0.0, -side / 2.0 - 0.01], TOP),
    ]
}

/// A body as it is drawn: of what shape, where, turned how, and how large.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Shown {
    pub shape: u32,
    /// Metres north, east and down from the world's origin.
    pub position: [f64; 3],
    /// An x, y, z, w quaternion of length one, which turns the body's axes into the world's.
    pub attitude: [f64; 4],
    /// The width of the smallest ball about its centre that holds all of it, in metres.
    pub size: f32,
}

impl Shown {
    /// How `body` is drawn: as its world lists it, with its attitude made a turn of length one.
    /// Or why it is not drawn, when its numbers are not a body's.
    pub fn of(body: &Body) -> Result<Self, &'static str> {
        if !body.position.iter().all(|along| along.is_finite()) {
            return Err("its place is not a finite number of metres");
        }
        if !body.attitude.iter().all(|part| part.is_finite()) {
            return Err("its attitude is not finite numbers");
        }
        if !(body.size.is_finite() && body.size > 0.0) {
            return Err("its size is not a finite number of metres more than none");
        }
        // Divided by its largest part first, so that no square of a part is too large or too
        // small for a number to hold.
        let largest = body.attitude.iter().fold(0.0, |largest: f64, part| largest.max(part.abs()));
        if largest == 0.0 {
            return Err("its attitude is all zeros, which is no turn");
        }
        let scaled = body.attitude.map(|part| part / largest);
        let length = scaled.iter().map(|part| part * part).sum::<f64>().sqrt();
        let attitude = scaled.map(|part| part / length);
        Ok(Self { shape: body.shape, position: body.position, attitude, size: body.size })
    }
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

    /// The bodies to draw now, by world and name, and what is wrong with the lists: a body whose
    /// numbers are not a body's is left out, and a name a list has twice is drawn once.
    pub fn listed(&self) -> Listed<'_> {
        let mut listed = Listed { named: HashMap::new(), problems: HashSet::new() };
        for (source, (_, bodies)) in &self.newest {
            let names = listed.named.entry(source.as_str()).or_default();
            for body in bodies {
                let name = body.name();
                let shown = match Shown::of(body) {
                    Ok(shown) => shown,
                    Err(fault) => {
                        listed.problems.insert(format!("{name} from {source} is not drawn: {fault}"));
                        continue;
                    }
                };
                match names.entry(name) {
                    Entry::Vacant(entry) => _ = entry.insert(Named { first: shown, more: Vec::new() }),
                    Entry::Occupied(mut entry) => {
                        entry.get_mut().more.push(shown);
                        listed.problems.insert(format!("{name} is listed more than once by {source}: one is drawn"));
                    }
                }
            }
        }
        listed
    }
}

/// The bodies to draw in one frame, by the world that lists them and their names, and what is
/// wrong with the lists.
pub struct Listed<'a> {
    named: HashMap<&'a str, HashMap<&'a str, Named>>,
    /// What is to be said on the node.
    pub problems: HashSet<String>,
}

/// The bodies of one name in one world's list: one, or more when the world is wrong.
struct Named {
    first: Shown,
    more: Vec<Shown>,
}

impl<'a> Listed<'a> {
    /// Take out the body called `name` in the list from `source`, if one of that name is of
    /// `shape`: what is drawn as a shape is drawn on. Of two of one name, the one taken is one of
    /// that shape, whichever of them comes first.
    pub fn take(&mut self, source: &str, name: &str, shape: u32) -> Option<Shown> {
        let names = self.named.get_mut(source)?;
        let named = names.get(name)?;
        let shown = std::iter::once(&named.first).chain(&named.more).find(|shown| shown.shape == shape).copied()?;
        names.remove(name);
        Some(shown)
    }

    /// The bodies not taken, to be made: the first of each name in each world's list.
    pub fn rest(&self) -> impl Iterator<Item = (&'a str, &'a str, Shown)> + '_ {
        self.named.iter().flat_map(|(source, names)| names.iter().map(|(name, named)| (*source, *name, named.first)))
    }
}
