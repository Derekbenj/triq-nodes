//! A view of where something is, for a project's window of views.
//!
//! A pose is small, so this is a view of the simplest sort: which message it
//! listens to, and how the newest one is drawn. `triq-views` does the rest.
//! It offers the kind on the runtime as nodes with one input, which the
//! window runs itself, reading each input as it draws.
use super::Pose;
use triq::Runtime;
use triq_views::egui::{self, Ui};
use triq_views::{Kind, Latest, Views};

/// The kind of node this offers.
pub const POSE_VIEW: &str = "pose_view";

/// Every pose view of one program: a kind of view, to be added to a
/// project's window of views.
pub struct PoseViews(Latest<Pose>);

impl PoseViews {
    /// Offer `pose_view` nodes on `runtime`.
    pub fn new(runtime: &Runtime) -> triq::Result<Self> {
        Ok(Self(Latest::new(runtime, POSE_VIEW, show)?))
    }
}

impl Kind for PoseViews {
    fn names(&mut self) -> Vec<String> {
        self.0.names()
    }

    fn show(&mut self, ui: &mut Ui, name: &str) {
        self.0.show(ui, name);
    }
}

/// Add `pose_view` to a window of views, unless the window has it already.
pub fn pose_view(views: &mut Views) -> triq::Result {
    if !crate::has(views, POSE_VIEW) {
        views.add(PoseViews::new(views.runtime())?);
    }
    Ok(())
}

/// Where something is, as three numbers. All of a view of a small message is
/// this: the message, and how the newest is drawn.
fn show(ui: &mut Ui, pose: &Pose) {
    egui::Grid::new("pose").num_columns(2).show(ui, |ui| {
        for (axis, along) in ["x", "y", "z"].into_iter().zip(pose.translation) {
            ui.weak(axis);
            ui.monospace(format!("{along:.2}"));
            ui.end_row();
        }
    });
}
