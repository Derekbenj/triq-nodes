//! A view of camera frames, for a project's window of views.
//!
//! A frame is large, and a window has one thread to draw with. So a frame
//! view is an ordinary node: the runtime runs it on the thread or the pool it
//! was placed on, where it takes every frame as it arrives and scales it
//! down to the size its picture has in the window. The window only draws what
//! its views left for it, when one of them says there is something new, and
//! tells each view how large it drew its picture. Where a view is drawn, and
//! what is written above it, is the window's business. A view that the window
//! does not draw makes no pictures.
//!
//! triq does not know it is a viewer, and neither does the workbench.
use super::Frame;
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};
use triq::prelude::*;
use triq_views::egui::{self, Color32, ColorImage, Image, TextureHandle, TextureOptions, Ui, vec2};
use triq_views::{Kind, Views};

/// The kind of node this offers.
pub const FRAME_VIEW: &str = "frame_view";

#[derive(Ports)]
pub struct FrameViewPorts {
    pub image: Input<[u8], Frame>,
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
    /// The newest good frame.
    frame: Option<Frame>,
    /// Its pixels, scaled down, until the window has taken them.
    pixels: Option<ColorImage>,
    /// Why the newest frame could not be drawn, if it could not.
    problem: Option<String>,
    /// How many rows of the screen the window last drew the picture with. None before it drew one.
    rows: usize,
    /// Which frame of the window the view was last drawn in.
    drawn: Option<u64>,
}

/// Every frame view of one program: a kind of view, to be handed to
/// `triq_views::Views`. It is written out in full, where a view of a small
/// message is one call, because its nodes are run by the runtime.
pub struct FrameViews {
    shown: Shown,
    /// The picture of each view, as the window draws it.
    textures: BTreeMap<String, TextureHandle>,
}

impl FrameViews {
    /// Offer `frame_view` nodes on `runtime`, which runs each where it is placed.
    /// They are drawn in `window`, which a view asks to draw when it has a new picture.
    pub fn new(runtime: &Runtime, window: &egui::Context) -> triq::Result<Self> {
        let shown = Arc::new(Board { window: window.clone(), pictures: Mutex::default() });
        runtime.register_with(FRAME_VIEW, {
            let shown = shown.clone();
            move |name, ()| Ok(FrameView::new(name, shown.clone()))
        })?;
        Ok(Self { shown, textures: BTreeMap::new() })
    }
}

impl Kind for FrameViews {
    /// The views there are, by name.
    fn names(&mut self) -> Vec<String> {
        self.shown.pictures.lock().unwrap().keys().cloned().collect()
    }

    /// Draw the view of that name in the room `ui` has: what its newest frame
    /// is, and the picture as large as fits.
    fn show(&mut self, ui: &mut Ui, name: &str) {
        let mut pictures = self.shown.pictures.lock().unwrap();
        self.textures.retain(|name, _| pictures.contains_key(name));
        let Some(picture) = pictures.get_mut(name) else { return };
        picture.drawn = Some(ui.ctx().cumulative_frame_nr());
        // Pixels the view left since the last frame go into its texture.
        if let Some(pixels) = picture.pixels.take() {
            match self.textures.get_mut(name) {
                Some(texture) => texture.set(pixels, TextureOptions::LINEAR),
                None => {
                    let texture = ui.ctx().load_texture(name, pixels, TextureOptions::LINEAR);
                    self.textures.insert(name.to_owned(), texture);
                }
            }
        }
        if let Some(problem) = &picture.problem {
            ui.colored_label(ui.visuals().error_fg_color, problem);
        }
        let (Some(frame), Some(texture)) = (&picture.frame, self.textures.get(name)) else {
            ui.weak("no frame yet");
            return;
        };
        let (sent, [across, down]) = (vec2(frame.width as f32, frame.height as f32), texture.size());
        let made = if vec2(across as f32, down as f32) == sent {
            String::new()
        } else {
            format!(", drawn from {across} x {down}")
        };
        ui.weak(format!("{} x {}, frame {}{made}", frame.width, frame.height, frame.number));
        // As large as fits in the room that is left, in the frame's own shape. Room without bounds leaves it as it is.
        let room = ui.available_size();
        let fit = (room.x / sent.x).min(room.y / sent.y);
        let size = sent * if fit.is_finite() { fit } else { 1.0 };
        ui.add(Image::new(texture).fit_to_exact_size(size));
        // The view makes its next picture for as many rows of the screen as this one has.
        picture.rows = (size.y * ui.pixels_per_point()).ceil().max(1.0) as usize;
    }
}

/// The node behind one view. It runs on the runtime's threads.
struct FrameView {
    name: String,
    shown: Shown,
}

impl FrameView {
    fn new(name: &str, shown: Shown) -> Self {
        // The view is there for the window from the start, before any frame.
        shown.pictures.lock().unwrap().insert(name.to_owned(), Picture::default());
        shown.window.request_repaint();
        Self { name: name.to_owned(), shown }
    }
}

impl Node for FrameView {
    type Ports = FrameViewPorts;
    type Params = ();

    /// A view that no window draws. Those of a window are made by its [`FrameViews`].
    fn new(_: ()) -> triq::Result<Self> {
        Ok(Self::new("", Shown::default()))
    }

    /// Called for every frame that arrives. A camera's queue holds two, so a
    /// view that looked less often would find frames gone, and count them lost.
    fn run(&mut self, ports: &mut FrameViewPorts) -> triq::Result {
        // Should two have come at once, only the newer is worth scaling.
        let Some(sample) = ports.image.latest()? else { return Ok(()) };
        let frame = *sample.header();
        let (width, height) = (frame.width as usize, frame.height as usize);
        // The header is another program's word for what the bytes are. Check it before trusting it.
        let fits = !sample.is_empty() && width as u128 * height as u128 * 4 == sample.len() as u128;
        let (rows, drawn) = match self.shown.pictures.lock().unwrap().get(&self.name) {
            Some(picture) => (picture.rows, picture.drawn),
            None => (0, None),
        };
        // A picture is for the window to draw. A view that was drawn neither in the window's last
        // frame nor in the one before has nobody looking: the frame was taken, and that is all.
        let looking = drawn.is_some_and(|drawn| self.shown.window.cumulative_frame_nr() <= drawn + 2);
        if !looking {
            return Ok(());
        }
        // The pixels are read where they lie in shared memory, and only as many are kept as the window draws.
        let pixels = fits.then(|| scaled(&sample, width, height, rows));
        let mut pictures = self.shown.pictures.lock().unwrap();
        let picture = pictures.entry(self.name.clone()).or_default();
        match pixels {
            Some(pixels) => (picture.frame, picture.pixels, picture.problem) = (Some(frame), Some(pixels), None),
            // The last good frame stays on screen, with the complaint above it.
            None => {
                let size = format!("{} bytes is not {width} x {height} pixels", sample.len());
                picture.problem = Some(format!("frame {}: {size}", frame.number));
            }
        }
        drop(pictures);
        self.shown.window.request_repaint();
        Ok(())
    }
}

impl Drop for FrameView {
    fn drop(&mut self) {
        self.shown.pictures.lock().unwrap().remove(&self.name);
        self.shown.window.request_repaint();
    }
}

/// A picture of `width` by `height` pixels, four bytes each, made smaller for
/// a place that draws it with `rows` rows of the screen: by the largest whole
/// step that leaves it at least that many rows, so that it looks as sharp
/// there as the original would. Every pixel of the result is the average of a
/// square of the original. A picture that was never drawn, with no rows, is
/// taken as it is.
pub fn scaled(pixels: &[u8], width: usize, height: usize, rows: usize) -> ColorImage {
    let step = height.checked_div(rows).unwrap_or(1);
    if step <= 1 {
        return ColorImage::from_rgba_unmultiplied([width, height], pixels);
    }
    // A picture too thin to hold one square in a direction keeps one pixel there.
    let (wide, tall) = ((width / step).max(1), (height / step).max(1));
    let (across, down) = (step.min(width), step.min(height));
    let mut small = Vec::with_capacity(wide * tall);
    for row in 0..tall {
        for column in 0..wide {
            let mut sum = [0u32; 4];
            for line in 0..down {
                let start = ((row * step + line) * width + column * step) * 4;
                for pixel in pixels[start..start + across * 4].chunks_exact(4) {
                    sum.iter_mut().zip(pixel).for_each(|(total, part)| *total += u32::from(*part));
                }
            }
            let [red, green, blue, alpha] = sum.map(|total| (total / (across * down) as u32) as u8);
            small.push(Color32::from_rgba_unmultiplied(red, green, blue, alpha));
        }
    }
    ColorImage::new([wide, tall], small)
}

/// Add `frame_view` to a window of views, unless the window has it already.
pub fn frame_view(views: &mut Views) -> triq::Result {
    if !crate::has(views, FRAME_VIEW) {
        views.add(FrameViews::new(views.runtime(), views.window())?);
    }
    Ok(())
}
