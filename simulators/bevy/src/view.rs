//! The view of where a rig is, for a project's window of views.
//!
//! A pose is small, so this is a view of the simplest sort: `triq-views`
//! offers the kind as nodes with one input, which the window runs itself,
//! reading each input as it draws. The view of a camera's picture is the
//! other sort, a node that the runtime runs, and comes with its message.
use triq_message_types::Pose;
use triq_views::egui;

/// The kind of node this offers.
pub const POSE_VIEW: &str = "pose_view";

/// Where something is, as three numbers. All of a view of a small message is
/// this: the message, and how the newest is drawn.
pub(crate) fn pose(ui: &mut egui::Ui, pose: &Pose) {
    egui::Grid::new("pose").num_columns(2).show(ui, |ui| {
        for (axis, along) in ["x", "y", "z"].into_iter().zip(pose.translation) {
            ui.weak(axis);
            ui.monospace(format!("{along:.2}"));
            ui.end_row();
        }
    });
}
