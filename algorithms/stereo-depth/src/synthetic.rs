//! A spoofed stereo rig: what two of triq-simulator-bevy's cameras would see, and the true answer beside it.
//!
//! A small ray tracer in the axes triq-simulator-bevy draws in, which are Bevy's: cameras look down -z
//! with +x to the right, the field of view is vertical, mount 0 is the left camera and mount 1 the
//! right one, `baseline_m` apart along the rig's own x axis. (What that simulator hears and sends is
//! in north, east and down. Nothing here is on the wire.) `Scene::bevy` is triq-simulator-bevy's world: the checkered
//! floor, the eight coloured blocks, the sun and the sky colour. Pixels are not smoothed, as triq-simulator-bevy
//! renders them without MSAA. For every left pixel it knows the true disparity, and whether the
//! right camera sees that point at all.
use crate::focal_px;

/// Two cameras side by side on a rig that may turn about the vertical.
#[derive(Debug, Clone)]
pub struct Rig {
    pub width: u32,
    pub height: u32,
    pub fov_degrees: f32,
    pub baseline_m: f32,
    /// The middle of the rig.
    pub position: [f32; 3],
    /// Turned to the left by this many radians. (triq-simulator-bevy's rig counts its yaw to the right.)
    pub yaw: f32,
}

impl Rig {
    /// triq-simulator-bevy's cameras on a rig at the origin, looking down -z.
    pub fn at_origin(width: u32, height: u32) -> Self {
        Self { position: [0.0; 3], yaw: 0.0, ..Self::bevy(width, height) }
    }

    /// triq-simulator-bevy's cameras on its rig, where the rig starts.
    pub fn bevy(width: u32, height: u32) -> Self {
        // As that rig and its cameras come: they see 60 degrees from top to bottom, are 24 cm apart, and
        // start a metre and a half up, six metres south of the middle of the scene.
        Self { width, height, fov_degrees: 60.0, baseline_m: 0.24, position: [0.0, 1.5, 6.0], yaw: 0.0 }
    }

    pub fn focal_px(&self) -> f32 {
        focal_px(self.height, self.fov_degrees)
    }

    /// Where a camera is: `side` is -1 for the left one, mount 0, and 1 for the right, mount 1.
    fn eye(&self, side: f32) -> [f32; 3] {
        add(self.position, self.turn([side * self.baseline_m / 2.0, 0.0, 0.0]))
    }

    /// A direction in the rig's own axes, in the world's.
    fn turn(&self, v: [f32; 3]) -> [f32; 3] {
        let (sin, cos) = self.yaw.sin_cos();
        [cos * v[0] + sin * v[2], v[1], -sin * v[0] + cos * v[2]]
    }

    /// A direction in the world's axes, in the rig's own.
    fn unturn(&self, v: [f32; 3]) -> [f32; 3] {
        let (sin, cos) = self.yaw.sin_cos();
        [cos * v[0] - sin * v[2], v[1], sin * v[0] + cos * v[2]]
    }

    /// The ray through a point of a picture, `x` and `y` in pixels from its top left corner. Its
    /// forward part is one unit long, so the distance along it is depth along the view axis.
    fn ray(&self, x: f32, y: f32) -> [f32; 3] {
        let f = self.focal_px();
        self.turn([(x - self.width as f32 / 2.0) / f, -(y - self.height as f32 / 2.0) / f, -1.0])
    }

    /// Where the camera on `side` sees a point, in pixels, and how deep it is; `None` behind the camera.
    fn project(&self, side: f32, point: [f32; 3]) -> Option<(f32, f32, f32)> {
        let v = self.unturn(sub(point, self.eye(side)));
        let (f, depth) = (self.focal_px(), -v[2]);
        (depth > 0.0)
            .then(|| (f * v[0] / depth + self.width as f32 / 2.0, -f * v[1] / depth + self.height as f32 / 2.0, depth))
    }
}

/// A box, its sides lined up with the world's axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Block {
    pub centre: [f32; 3],
    pub size: [f32; 3],
    /// sRGB, as triq-simulator-bevy's `Color::srgb` gives it.
    pub colour: [u8; 3],
}

/// Blocks, perhaps triq-simulator-bevy's floor, and sky behind them.
#[derive(Debug, Clone, Default)]
pub struct Scene {
    pub blocks: Vec<Block>,
    pub floor: bool,
    /// Every surface speckled, so that there is something to match everywhere. Without it,
    /// surfaces are one colour each, as in triq-simulator-bevy.
    pub textured: bool,
}

/// What the rig saw.
pub struct Seen {
    pub width: usize,
    pub height: usize,
    /// RGBA, row after row, as triq-simulator-bevy's cameras send them.
    pub left: Vec<u8>,
    pub right: Vec<u8>,
    /// For each left pixel, how far apart the two cameras see it, in pixels. 0 for the sky.
    pub disparity: Vec<f32>,
    /// For each left pixel, whether the right camera sees the same point.
    pub visible: Vec<bool>,
}

/// triq-simulator-bevy's clear colour, `Color::srgb(0.12, 0.16, 0.23)`.
pub const SKY: [u8; 3] = [31, 41, 59];
/// triq-simulator-bevy's floor: 16 x 16 tiles of a metre, in two greys.
const FLOOR_HALF: f32 = 8.0;
const FLOOR_DARK: [f32; 3] = [0.11, 0.15, 0.19];
const FLOOR_LIGHT: [f32; 3] = [0.27, 0.33, 0.38];
/// Light that reaches everything, and the sun's share, which shines from (4, 9, 6) to the middle.
const AMBIENT: f32 = 0.2;
const SUN: f32 = 0.8;
/// The size of a speckle of texture, in metres. Not a round number: pixels a round number of
/// millimetres apart would otherwise fall exactly on the edges of speckles, where rounding decides.
const GRAIN: f32 = 0.0313;

impl Scene {
    /// Nothing but sky.
    pub fn empty() -> Self {
        Self::default()
    }

    /// A grey wall, square to a rig at the origin, `distance` in front of it and wider than any view of it.
    pub fn wall(distance: f32) -> Self {
        let wall = Block { centre: [0.0, 0.0, -distance - 0.5], size: [400.0, 400.0, 1.0], colour: [128, 128, 128] };
        Self::empty().with(wall)
    }

    /// triq-simulator-bevy's world, as `build_world` makes it.
    pub fn bevy() -> Self {
        let srgb = |colour: [f32; 3]| colour.map(|part| (part * 255.0).round() as u8);
        let landmarks = [
            ([0.95, 0.16, 0.12], [-2.3, 0.8, 0.0], [1.0, 1.6, 1.0]),
            ([0.12, 0.7, 0.95], [0.0, 0.5, -0.8], [1.0, 1.0, 1.0]),
            ([0.98, 0.74, 0.08], [2.3, 1.2, -2.0], [0.8, 2.4, 0.8]),
            ([0.3, 0.85, 0.28], [4.5, 0.7, 1.0], [1.4, 1.4, 1.4]),
            ([0.72, 0.22, 0.9], [-4.0, 1.5, -4.0], [0.6, 3.0, 0.6]),
            // A gate: two posts and a crossbar.
            ([0.9, 0.9, 0.85], [-3.0, 2.0, -7.0], [0.2, 4.0, 0.2]),
            ([0.9, 0.9, 0.85], [3.0, 2.0, -7.0], [0.2, 4.0, 0.2]),
            ([0.9, 0.9, 0.85], [0.0, 4.0, -7.0], [6.2, 0.2, 0.2]),
        ];
        let blocks = landmarks.map(|(colour, centre, size)| Block { centre, size, colour: srgb(colour) });
        Self { blocks: blocks.to_vec(), floor: true, textured: false }
    }

    pub fn textured(self) -> Self {
        Self { textured: true, ..self }
    }

    pub fn with(mut self, block: Block) -> Self {
        self.blocks.push(block);
        self
    }

    /// Both cameras' pictures, and the truth about the left one.
    pub fn render(&self, rig: &Rig) -> Seen {
        let (width, height) = (rig.width as usize, rig.height as usize);
        let (left_eye, right_eye) = (rig.eye(-1.0), rig.eye(1.0));
        let focal_baseline = rig.focal_px() * rig.baseline_m;
        let mut seen = Seen {
            width,
            height,
            left: Vec::with_capacity(width * height * 4),
            right: Vec::with_capacity(width * height * 4),
            disparity: Vec::with_capacity(width * height),
            visible: Vec::with_capacity(width * height),
        };
        for y in 0..height {
            for x in 0..width {
                let ray = rig.ray(x as f32 + 0.5, y as f32 + 0.5);
                let hit = self.hit(left_eye, ray);
                seen.left.extend(self.colour(hit.as_ref()));
                seen.right.extend(self.colour(self.hit(right_eye, ray).as_ref()));
                seen.disparity.push(hit.as_ref().map_or(0.0, |hit| focal_baseline / hit.t));
                seen.visible.push(hit.is_some_and(|hit| self.seen_from_right(rig, hit.point)));
            }
        }
        seen
    }

    /// Whether the right camera sees `point`, rather than something in front of it or nothing.
    fn seen_from_right(&self, rig: &Rig, point: [f32; 3]) -> bool {
        let Some((x, y, depth)) = rig.project(1.0, point) else { return false };
        if x < 0.0 || x >= rig.width as f32 || y < 0.0 || y >= rig.height as f32 {
            return false;
        }
        self.hit(rig.eye(1.0), rig.ray(x, y)).is_some_and(|hit| (hit.t - depth).abs() <= 1e-3 * depth)
    }

    /// The nearest surface along `ray` from `origin`.
    fn hit(&self, origin: [f32; 3], ray: [f32; 3]) -> Option<Hit> {
        let blocks = self.blocks.iter().filter_map(|block| {
            let (t, normal) = enter(origin, ray, block)?;
            Some(Hit { t, normal, point: along(origin, ray, t), albedo: block.colour.map(linear) })
        });
        let floor = self.floor.then(|| floor(origin, ray)).flatten();
        blocks.chain(floor).min_by(|a, b| a.t.total_cmp(&b.t))
    }

    /// RGBA for what a ray hit, lit by the sun; the sky where it hit nothing.
    fn colour(&self, hit: Option<&Hit>) -> [u8; 4] {
        let Some(hit) = hit else { return [SKY[0], SKY[1], SKY[2], 255] };
        let sun = normalise([4.0, 9.0, 6.0]);
        let light = AMBIENT + SUN * dot(hit.normal, sun).max(0.0);
        let grain = if self.textured { grain(hit.point, hit.normal) } else { 1.0 };
        let [r, g, b] = hit.albedo.map(|part| srgb(part * light * grain));
        [r, g, b, 255]
    }
}

struct Hit {
    /// Depth along the view axis, as the ray's forward part is one unit long.
    t: f32,
    normal: [f32; 3],
    point: [f32; 3],
    /// Linear colour.
    albedo: [f32; 3],
}

/// Where a ray enters a block, and the outward normal of the side it enters by.
fn enter(origin: [f32; 3], ray: [f32; 3], block: &Block) -> Option<(f32, [f32; 3])> {
    let (mut near, mut far, mut normal) = (f32::NEG_INFINITY, f32::INFINITY, [0.0; 3]);
    for axis in 0..3 {
        let (low, high) = (block.centre[axis] - block.size[axis] / 2.0, block.centre[axis] + block.size[axis] / 2.0);
        if ray[axis] == 0.0 {
            if origin[axis] < low || origin[axis] > high {
                return None;
            }
            continue;
        }
        let (mut t0, mut t1, mut outward) = ((low - origin[axis]) / ray[axis], (high - origin[axis]) / ray[axis], -1.0);
        if t0 > t1 {
            (t0, t1, outward) = (t1, t0, 1.0);
        }
        if t0 > near {
            near = t0;
            normal = [0.0; 3];
            normal[axis] = outward;
        }
        far = far.min(t1);
    }
    (near <= far && near > 1e-4).then_some((near, normal))
}

/// Where a ray meets triq-simulator-bevy's floor: tiles of a metre, the top at y = 0, dark where x + z is even.
fn floor(origin: [f32; 3], ray: [f32; 3]) -> Option<Hit> {
    if ray[1] >= 0.0 || origin[1] <= 0.0 {
        return None;
    }
    let t = -origin[1] / ray[1];
    let point = along(origin, ray, t);
    if point[0].abs() > FLOOR_HALF || point[2].abs() > FLOOR_HALF {
        return None;
    }
    let dark = (point[0].floor() as i32 + point[2].floor() as i32) % 2 == 0;
    let colour = if dark { FLOOR_DARK } else { FLOOR_LIGHT };
    let albedo = colour.map(|part| linear((part * 255.0).round() as u8));
    Some(Hit { t, normal: [0.0, 1.0, 0.0], point, albedo })
}

/// Between half and one and a half: a speckle of a few centimetres, from the two coordinates
/// along the surface, so that both cameras find the same speckle at the same point.
fn grain(point: [f32; 3], normal: [f32; 3]) -> f32 {
    let across = (0..3).max_by(|a, b| normal[*a].abs().total_cmp(&normal[*b].abs())).unwrap_or(2);
    let [u, v] = match across {
        0 => [point[1], point[2]],
        1 => [point[0], point[2]],
        _ => [point[0], point[1]],
    };
    let cell = |along: f32| (along / GRAIN).floor() as i32 as u32;
    let mut hash = cell(u).wrapping_mul(0x9E37_79B1) ^ cell(v).wrapping_mul(0x85EB_CA77) ^ (across as u32) << 29;
    hash ^= hash >> 15;
    hash = hash.wrapping_mul(0x2C1B_3C6D);
    hash ^= hash >> 12;
    hash = hash.wrapping_mul(0x297A_2D39);
    hash ^= hash >> 15;
    0.5 + (hash & 0xFFFF) as f32 / 65535.0
}

fn linear(srgb: u8) -> f32 {
    let c = f32::from(srgb) / 255.0;
    if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) }
}

fn srgb(linear: f32) -> u8 {
    let c = linear.clamp(0.0, 1.0);
    let c = if c <= 0.003_130_8 { c * 12.92 } else { 1.055 * c.powf(1.0 / 2.4) - 0.055 };
    (c * 255.0).round() as u8
}

fn add(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn along(origin: [f32; 3], ray: [f32; 3], t: f32) -> [f32; 3] {
    [origin[0] + ray[0] * t, origin[1] + ray[1] * t, origin[2] + ray[2] * t]
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn normalise(v: [f32; 3]) -> [f32; 3] {
    let length = dot(v, v).sqrt();
    v.map(|part| part / length)
}
