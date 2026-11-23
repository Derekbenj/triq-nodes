//! North, east and down, as Bevy has them. No engine involved.
use std::f64::consts::FRAC_PI_2;
use triq_message_types::Pose;
use triq_simulator_bevy::frames;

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

/// `vector` turned by a quaternion.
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

fn close(a: [f32; 3], b: [f32; 3]) -> bool {
    a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-5)
}

#[test]
fn east_is_bevys_x_up_is_its_y_and_south_is_its_z() {
    assert_eq!(frames::position([1.0, 0.0, 0.0]), [0.0, 0.0, -1.0], "north");
    assert_eq!(frames::position([0.0, 1.0, 0.0]), [1.0, 0.0, 0.0], "east");
    assert_eq!(frames::position([0.0, 0.0, 1.0]), [0.0, -1.0, 0.0], "down");
    assert_eq!(frames::position([3.0, 4.0, -5.0]), [4.0, 5.0, -3.0]);
}

#[test]
fn a_body_that_is_level_and_faces_north_is_not_turned_in_bevy_either() {
    assert_eq!(frames::rotation([0.0, 0.0, 0.0, 1.0]), [0.0, 0.0, 0.0, 1.0]);
}

#[test]
fn a_camera_on_a_body_that_faces_east_looks_east() {
    // A quarter turn to the right, about down. A Bevy camera looks along its own -z.
    let east = frames::rotation(about([0.0, 0.0, 1.0], FRAC_PI_2));
    let looks = Pose { rotation: east, ..Pose::IDENTITY }.offset([0.0, 0.0, -1.0]).translation;
    assert!(close(looks, [1.0, 0.0, 0.0]), "{looks:?}");
    // And what is up for the camera is still up.
    let up = Pose { rotation: east, ..Pose::IDENTITY }.offset([0.0, 1.0, 0.0]).translation;
    assert!(close(up, [0.0, 1.0, 0.0]), "{up:?}");
}

#[test]
fn a_bodys_front_right_and_down_are_a_bevy_cameras_ahead_right_and_down_however_it_is_turned() {
    let yaw = about([0.0, 0.0, 1.0], 0.7);
    let pitch = about([0.0, 1.0, 0.0], -0.4);
    let roll = about([1.0, 0.0, 0.0], 1.9);
    for attitude in [yaw, pitch, roll, then(yaw, pitch), then(then(yaw, pitch), roll)] {
        for axis in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] {
            // Where the body's axis points in the world, said Bevy's way...
            let expected = frames::position(turned(attitude, axis));
            // ...is where the same axis of a Bevy thing points, once it is turned Bevy's way.
            let own = frames::position(axis);
            let got = Pose { rotation: frames::rotation(attitude), ..Pose::IDENTITY }.offset(own).translation;
            assert!(close(got, expected), "{attitude:?} turns {axis:?} to {got:?}, not {expected:?}");
        }
    }
}
