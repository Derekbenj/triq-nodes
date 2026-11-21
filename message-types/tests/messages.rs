//! What the messages can tell about themselves. No runtime involved.
use std::f32::consts::FRAC_PI_2;
use triq_message_types::{Depth, Frame, Mounts, Pose, XboxState, buttons};

fn close(a: [f32; 3], b: [f32; 3]) -> bool {
    a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-4)
}

#[test]
fn a_controller_state_says_which_buttons_are_down() {
    let held = XboxState { connected: true, buttons: buttons::A | buttons::LEFT_BUMPER, ..Default::default() };
    assert!(held.pressed(buttons::A) && !held.pressed(buttons::B));
    assert!(held.pressed(buttons::A | buttons::LEFT_BUMPER) && !held.pressed(buttons::A | buttons::B));
    assert_eq!(held.pressed_names(), ["A", "LB"]);
    // A controller that is gone is all zeros.
    assert_eq!(XboxState::default().pressed_names(), [""; 0]);
    assert!(!XboxState::default().connected);
}

#[test]
fn a_pose_is_moved_along_its_own_axes() {
    let at = Pose { translation: [1.0, 2.0, 3.0], ..Pose::IDENTITY };
    assert!(close(at.offset([1.0, 0.0, 0.0]).translation, [2.0, 2.0, 3.0]));
    // Turned a quarter to the left, its own x axis points along the world's -z.
    let (sin, cos) = (FRAC_PI_2 / 2.0).sin_cos();
    let turned = Pose { rotation: [0.0, sin, 0.0, cos], ..at };
    assert!(close(turned.offset([1.0, 0.0, 0.0]).translation, [1.0, 2.0, 2.0]));
    assert_eq!(turned.offset([1.0, 0.0, 0.0]).rotation, turned.rotation);
    assert_eq!(Pose::default(), Pose::IDENTITY);
}

#[test]
fn cameras_mount_on_a_row_of_points_that_turns_with_the_rig() {
    let rig = Pose { translation: [10.0, 2.0, 0.0], rotation: Pose::IDENTITY.rotation };
    let mounts = Mounts { rig, count: 2, spacing: 0.24 };
    assert!(close(mounts.point(0).unwrap().translation, [9.88, 2.0, 0.0]));
    assert!(close(mounts.point(1).unwrap().translation, [10.12, 2.0, 0.0]));
    assert_eq!(mounts.point(2), None, "there is no third point");

    // Turned a quarter to the left, the row runs along z.
    let (sin, cos) = (FRAC_PI_2 / 2.0).sin_cos();
    let turned = Mounts { rig: Pose { rotation: [0.0, sin, 0.0, cos], ..rig }, count: 3, spacing: 1.0 };
    assert!(close(turned.point(0).unwrap().translation, [10.0, 2.0, 1.0]));
    assert!(close(turned.point(1).unwrap().translation, [10.0, 2.0, 0.0]));
    assert!(close(turned.point(2).unwrap().translation, [10.0, 2.0, -1.0]));
    assert_eq!(turned.point(1).unwrap().rotation, turned.rig.rotation);
}

#[test]
fn every_message_is_called_what_it_was_before_it_was_kept_here() {
    // Programs agree on a message by what it is called. These are the names the messages had
    // in the crates they came from, so that a program built before hears one built after.
    use triq::Payload;
    let small = [
        <XboxState as Payload>::message_type::<()>(),
        <Pose as Payload>::message_type::<()>(),
        <Mounts as Payload>::message_type::<()>(),
    ];
    assert_eq!(small.map(|message| message.to_string()), ["XboxState", "Pose", "Mounts"]);
    // A picture is its pixels, and a depth map its metres, each with what it is beside them.
    assert_eq!(<[u8] as Payload>::message_type::<Frame>().to_string(), "u8[] + Frame");
    assert_eq!(<[f32] as Payload>::message_type::<Depth>().to_string(), "f32[] + Depth");
}
