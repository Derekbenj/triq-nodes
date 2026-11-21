//! A view of depth maps, for a project's window of views.
//!
//! Written as the frame view is, for the same reason: a depth map is large, and a window
//! has one thread to draw with. So a depth view is an ordinary node, run on the thread or the pool
//! it was placed on, where it takes every map as it arrives and colours it, near warm and far cool,
//! at the size its picture has in the window. The window only draws what its views left for it,
//! when one of them says there is something new. A view that the window does not draw colours nothing.
//!
//! triq does not know it is a view, and neither does the workbench.
use super::Depth;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};
use triq::prelude::*;
use triq_views::egui::{self, Color32, ColorImage, Image, Sense, TextureHandle, TextureOptions, Ui, vec2};
use triq_views::{Kind, Views};

/// The kind of node this offers.
pub const DEPTH_VIEW: &str = "depth_view";

#[derive(Ports)]
pub struct DepthViewPorts {
    pub depth: Input<[f32], Depth>,
}

/// How depth is coloured: from warm at `near_m` to cool at `far_m`, spread between them as
/// `spacing` says. Can change while it runs.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DepthViewParams {
    pub near_m: f32,
    pub far_m: f32,
    pub spacing: Spacing,
}

impl Default for DepthViewParams {
    fn default() -> Self {
        Self { near_m: 0.5, far_m: 20.0, spacing: Spacing::Log }
    }
}

/// How the colours are spread between near and far.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Spacing {
    /// Evenly in the logarithm of distance: each doubling is the same step of colour, from 1 to 2 m
    /// as from 8 to 16 m.
    #[default]
    Log,
    /// Evenly in nearness, one over distance, which is how disparity goes: each step of colour is
    /// the same step of disparity, so the near end is spread out and the far end crowded together.
    Nearness,
}

impl DepthViewParams {
    /// Where `metres` is on the scale: 1 at `near_m` or nearer, 0 at `far_m` or farther.
    pub fn place(&self, metres: f32) -> f32 {
        let (near, far) = self.ends();
        let place = match self.spacing {
            Spacing::Log => (far / metres).ln() / (far / near).ln(),
            Spacing::Nearness => (1.0 / metres - 1.0 / far) / (1.0 / near - 1.0 / far),
        };
        place.clamp(0.0, 1.0)
    }

    /// The colour of `metres`: Turbo, warm near and cool far. Unknown is grey.
    pub fn colour(&self, metres: f32) -> Color32 {
        if metres.is_nan() {
            return Color32::from_gray(90);
        }
        turbo(self.place(metres))
    }

    /// The distance halfway along the scale.
    pub fn middle(&self) -> f32 {
        let (near, far) = self.ends();
        match self.spacing {
            Spacing::Log => (near * far).sqrt(),
            Spacing::Nearness => 2.0 / (1.0 / near + 1.0 / far),
        }
    }

    /// Near and far as they can be used: near more than nothing, and far beyond it.
    fn ends(&self) -> (f32, f32) {
        let near = self.near_m.max(1e-3);
        (near, self.far_m.max(near * 1.001))
    }
}

/// Where the views of one program and its window meet.
type Shown = Arc<Board>;

#[derive(Default)]
struct Board {
    /// The window. A view with a new picture asks it to draw again.
    window: egui::Context,
    /// What every view has for the window, by the view's name.
    pictures: Mutex<BTreeMap<String, Picture>>,
}

/// What one view has to show.
#[derive(Default)]
struct Picture {
    /// The newest good map's header, and the scale it was coloured with.
    depth: Option<Depth>,
    scale: DepthViewParams,
    /// Its colours, at the size the window draws them, until the window has taken them.
    pixels: Option<ColorImage>,
    /// Why the newest map could not be drawn, if it could not.
    problem: Option<String>,
    /// How many rows of the screen the window last drew the picture with. None before it drew one.
    rows: usize,
    /// Which frame of the window the view was last drawn in.
    drawn: Option<u64>,
}

/// Every depth view of one program: a kind of view, to be handed to `triq_views::Views`.
pub struct DepthViews {
    shown: Shown,
    /// The picture of each view, as the window draws it.
    textures: BTreeMap<String, TextureHandle>,
}

impl DepthViews {
    /// Offer `depth_view` nodes on `runtime`, which runs each where it is placed.
    /// They are drawn in `window`, which a view asks to draw when it has a new picture.
    pub fn new(runtime: &Runtime, window: &egui::Context) -> triq::Result<Self> {
        let shown = Arc::new(Board { window: window.clone(), pictures: Mutex::default() });
        runtime.register_with(DEPTH_VIEW, {
            let shown = shown.clone();
            move |name, params| Ok(DepthView::new(name, params, shown.clone()))
        })?;
        Ok(Self { shown, textures: BTreeMap::new() })
    }
}

impl Kind for DepthViews {
    fn names(&mut self) -> Vec<String> {
        self.shown.pictures.lock().unwrap().keys().cloned().collect()
    }

    /// Draw the view of that name: what its newest map says about itself, the scale, and the
    /// picture as large as fits.
    fn show(&mut self, ui: &mut Ui, name: &str) {
        let mut pictures = self.shown.pictures.lock().unwrap();
        self.textures.retain(|name, _| pictures.contains_key(name));
        let Some(picture) = pictures.get_mut(name) else { return };
        picture.drawn = Some(ui.ctx().cumulative_frame_nr());
        if let Some(pixels) = picture.pixels.take() {
            match self.textures.get_mut(name) {
                Some(texture) => texture.set(pixels, TextureOptions::NEAREST),
                None => {
                    _ = self
                        .textures
                        .insert(name.to_owned(), ui.ctx().load_texture(name, pixels, TextureOptions::NEAREST))
                }
            }
        }
        if let Some(problem) = &picture.problem {
            ui.colored_label(ui.visuals().error_fg_color, problem);
        }
        let (Some(depth), Some(texture)) = (&picture.depth, self.textures.get(name)) else {
            ui.weak("no depth map yet");
            return;
        };
        let (sent, [across, down]) = (vec2(depth.width as f32, depth.height as f32), texture.size());
        let made = if vec2(across as f32, down as f32) == sent {
            String::new()
        } else {
            format!(", drawn from {across} x {down}")
        };
        ui.weak(format!("{} x {}, map {}{made}", depth.width, depth.height, depth.number));
        ui.weak(format!(
            "{:.1} ms · pair {:.1} ms apart · {}% known · {} dropped",
            depth.compute_us as f32 / 1000.0,
            depth.skew_us as f32 / 1000.0,
            depth.known_permille / 10,
            depth.dropped
        ));
        legend(ui, &picture.scale);
        let room = ui.available_size();
        let fit = (room.x / sent.x).min(room.y / sent.y);
        let size = sent * if fit.is_finite() { fit } else { 1.0 };
        ui.add(Image::new(texture).fit_to_exact_size(size));
        picture.rows = (size.y * ui.pixels_per_point()).ceil().max(1.0) as usize;
    }
}

/// The scale: near, the colours to its middle, the distance there, the colours on to far. The
/// middle says how the colours are spread: on a log scale it is much farther than halfway.
fn legend(ui: &mut Ui, scale: &DepthViewParams) {
    ui.horizontal(|ui| {
        ui.weak(format!("{:.1} m", scale.near_m));
        bar(ui, 1.0, 0.5);
        ui.weak(format!("{:.1} m", scale.middle()));
        bar(ui, 0.5, 0.0);
        ui.weak(format!("{:.1} m", scale.far_m));
    });
}

/// The colours from one place on the scale to another, in even steps.
fn bar(ui: &mut Ui, from: f32, to: f32) {
    let (response, painter) = ui.allocate_painter(vec2(60.0, 10.0), Sense::hover());
    let steps = 12;
    let width = response.rect.width() / steps as f32;
    for step in 0..steps {
        let place = from + (to - from) * (step as f32 + 0.5) / steps as f32;
        let left = response.rect.left() + step as f32 * width;
        let cell = egui::Rect::from_min_size(egui::pos2(left, response.rect.top()), vec2(width + 0.5, 10.0));
        painter.rect_filled(cell, 0.0, turbo(place));
    }
}

/// The colour at a place on the scale, 1 near and 0 far: Turbo, warm near and cool far.
fn turbo(place: f32) -> Color32 {
    // Turbo's first tenth is nearly black, which would read as unknown rather than far: start past it.
    let t = 0.1 + 0.9 * place;
    // Google's polynomial fit to the Turbo colour map.
    let r = 0.135_721_38 + t * (4.615_392_6 + t * (-42.660_32 + t * (132.131_08 + t * (-152.942_39 + t * 59.286_38))));
    let g =
        0.091_402_61 + t * (2.194_188_4 + t * (4.842_966_6 + t * (-14.185_033 + t * (4.277_298_6 + t * 2.829_566))));
    let b = 0.106_673_3 + t * (12.641_946 + t * (-60.582_05 + t * (110.362_77 + t * (-89.903_11 + t * 27.348_25))));
    let byte = |part: f32| (part.clamp(0.0, 1.0) * 255.0).round() as u8;
    Color32::from_rgb(byte(r), byte(g), byte(b))
}

/// The node behind one view. It runs on the runtime's threads.
struct DepthView {
    name: String,
    scale: DepthViewParams,
    shown: Shown,
}

impl DepthView {
    fn new(name: &str, scale: DepthViewParams, shown: Shown) -> Self {
        // The view is there for the window from the start, before any map.
        shown.pictures.lock().unwrap().insert(name.to_owned(), Picture::default());
        shown.window.request_repaint();
        Self { name: name.to_owned(), scale, shown }
    }
}

impl Node for DepthView {
    type Ports = DepthViewPorts;
    type Params = DepthViewParams;

    /// A view that no window draws. Those of a window are made by its [`DepthViews`].
    fn new(scale: DepthViewParams) -> triq::Result<Self> {
        Ok(Self::new("", scale, Shown::default()))
    }

    /// Called for every map that arrives, so that none waits long enough to be counted lost.
    fn run(&mut self, ports: &mut DepthViewPorts) -> triq::Result {
        let Some(sample) = ports.depth.latest()? else { return Ok(()) };
        let depth = *sample.header();
        let (width, height) = (depth.width as usize, depth.height as usize);
        // The header is another program's word for what the numbers are. Check it before trusting it.
        let fits = !sample.is_empty() && width as u128 * height as u128 == sample.len() as u128;
        let (rows, drawn) = match self.shown.pictures.lock().unwrap().get(&self.name) {
            Some(picture) => (picture.rows, picture.drawn),
            None => (0, None),
        };
        // Nobody looking means nothing to colour.
        let looking = drawn.is_some_and(|drawn| self.shown.window.cumulative_frame_nr() <= drawn + 2);
        if !looking {
            return Ok(());
        }
        let pixels = fits.then(|| coloured(&sample, width, height, rows, &self.scale));
        let mut pictures = self.shown.pictures.lock().unwrap();
        let picture = pictures.entry(self.name.clone()).or_default();
        match pixels {
            Some(pixels) => {
                (picture.depth, picture.pixels, picture.problem) = (Some(depth), Some(pixels), None);
                picture.scale = self.scale;
            }
            None => {
                let size = format!("{} numbers is not {width} x {height}", sample.len());
                picture.problem = Some(format!("map {}: {size}", depth.number));
            }
        }
        drop(pictures);
        self.shown.window.request_repaint();
        Ok(())
    }

    fn set_params(&mut self, scale: DepthViewParams) -> triq::Result {
        self.scale = scale;
        Ok(())
    }
}

impl Drop for DepthView {
    fn drop(&mut self) {
        self.shown.pictures.lock().unwrap().remove(&self.name);
        self.shown.window.request_repaint();
    }
}

/// A map coloured for a place that draws it with `rows` rows of the screen: every step-th number
/// across and down, by the largest whole step that leaves it at least that many rows. Averaging
/// would blend a near edge with the far wall behind it into a depth that is neither, so it samples.
fn coloured(metres: &[f32], width: usize, height: usize, rows: usize, scale: &DepthViewParams) -> ColorImage {
    let step = height.checked_div(rows).unwrap_or(1).max(1);
    let (wide, tall) = ((width / step).max(1), (height / step).max(1));
    let pixels = (0..wide * tall).map(|i| scale.colour(metres[(i / wide) * step * width + (i % wide) * step]));
    ColorImage::new([wide, tall], pixels.collect())
}

/// Add `depth_view` to a window of views, unless the window has it already.
pub fn depth_view(views: &mut Views) -> triq::Result {
    if !crate::has(views, DEPTH_VIEW) {
        views.add(DepthViews::new(views.runtime(), views.window())?);
    }
    Ok(())
}
