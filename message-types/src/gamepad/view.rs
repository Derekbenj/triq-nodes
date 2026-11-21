//! A view of what a controller is doing, for a project's window of views.
//!
//! A controller's state is small, so this is a view of the simplest sort:
//! which message it listens to, and how the newest one is drawn. `triq-views`
//! does the rest. It offers the kind on the runtime as nodes with one input,
//! which the window runs itself, reading each input as it draws. triq does
//! not know it is a view, and neither does the workbench.
use super::XboxState;
use triq::Runtime;
use triq_views::egui::{ProgressBar, Sense, Stroke, Ui, vec2};
use triq_views::{Kind, Latest, Views};

/// The kind of node this offers.
pub const CONTROLLER_VIEW: &str = "controller_view";

/// How wide a stick is drawn, in points.
const STICK: f32 = 56.0;

/// Every controller view of one program: a kind of view, to be added to a
/// project's window of views.
pub struct ControllerViews(Latest<XboxState>);

impl ControllerViews {
    /// Offer `controller_view` nodes on `runtime`. This is the whole view:
    /// the message it listens to, and how the newest one is drawn.
    pub fn new(runtime: &Runtime) -> triq::Result<Self> {
        Ok(Self(Latest::new(runtime, CONTROLLER_VIEW, show)?))
    }
}

impl Kind for ControllerViews {
    fn names(&mut self) -> Vec<String> {
        self.0.names()
    }

    fn show(&mut self, ui: &mut Ui, name: &str) {
        self.0.show(ui, name);
    }
}

/// Add `controller_view` to a window of views, unless the window has it already.
pub fn controller_view(views: &mut Views) -> triq::Result {
    if !crate::has(views, CONTROLLER_VIEW) {
        views.add(ControllerViews::new(views.runtime())?);
    }
    Ok(())
}

/// What a controller is doing: its sticks, triggers and buttons.
fn show(ui: &mut Ui, state: &XboxState) {
    ui.weak(if state.connected { "connected" } else { "no controller" });
    ui.horizontal(|ui| {
        stick(ui, state.left_x, state.left_y);
        stick(ui, state.right_x, state.right_y);
        ui.vertical(|ui| {
            trigger(ui, "LT", state.left_trigger);
            trigger(ui, "RT", state.right_trigger);
        });
    });
    let pressed = state.pressed_names();
    ui.label(if pressed.is_empty() { "no buttons".to_owned() } else { pressed.join(" ") });
}

/// A stick as a dot in a circle. Up on the stick is up on the screen.
fn stick(ui: &mut Ui, x: i16, y: i16) {
    let (response, painter) = ui.allocate_painter(vec2(STICK, STICK), Sense::hover());
    let (centre, reach) = (response.rect.center(), STICK / 2.0 - 5.0);
    painter.circle_stroke(centre, reach, Stroke::new(1.0, ui.visuals().weak_text_color()));
    let pushed = vec2(f32::from(x), f32::from(y)) / 32768.0 * reach;
    painter.circle_filled(centre + pushed, 4.0, ui.visuals().strong_text_color());
}

/// A trigger as a bar that fills as it is pulled.
fn trigger(ui: &mut Ui, name: &str, pulled: i16) {
    ui.add(ProgressBar::new(f32::from(pulled.max(0)) / 32767.0).desired_width(70.0).text(name));
}
