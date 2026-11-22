//! Which left picture goes with which right one. Only stamps; no pictures, no triq.
use std::time::Duration;
use triq_algorithm_stereo_depth::pairing::{Pairing, Side};

const MS: u64 = 1_000_000;
/// A Bevy frame at 60 a second, in nanoseconds.
const FRAME: u64 = 16_666_667;

fn pairing() -> Pairing<&'static str> {
    Pairing::new(3, Duration::from_millis(4))
}

#[test]
fn pictures_sent_together_pair() {
    let mut pairing = pairing();
    pairing.push(Side::Left, 1000 * MS, "L1");
    assert!(pairing.take().is_none(), "a left picture alone is no pair");
    pairing.push(Side::Right, 1000 * MS + MS / 2, "R1");
    let pair = pairing.take().expect("a pair");
    assert_eq!((pair.left, pair.right, pair.apart_ns, pair.dropped), ("L1", "R1", MS / 2, 0));
    assert!(pairing.take().is_none(), "a pair is taken once");
}

#[test]
fn pictures_a_frame_apart_never_pair_and_say_how_far_apart_they_are() {
    let mut pairing = pairing();
    for frame in 0..6 {
        // Two cameras at 30 Hz in a 60 fps program, out of phase: left on even frames, right on odd.
        let side = if frame % 2 == 0 { Side::Left } else { Side::Right };
        pairing.push(side, 1000 * MS + frame * FRAME, "picture");
        assert!(pairing.take().is_none());
    }
    let apart = pairing.apart_ns().expect("both sides have pictures");
    assert!(apart.abs_diff(FRAME) < MS / 10, "{apart}");
}

#[test]
fn of_several_pairs_waiting_the_newest_is_taken_and_the_rest_dropped() {
    let mut pairing = pairing();
    for (frame, (left, right)) in [("L1", "R1"), ("L2", "R2"), ("L3", "R3")].into_iter().enumerate() {
        let at = 1000 * MS + frame as u64 * FRAME;
        pairing.push(Side::Left, at, left);
        pairing.push(Side::Right, at + MS / 3, right);
    }
    let pair = pairing.take().unwrap();
    assert_eq!((pair.left, pair.right, pair.dropped), ("L3", "R3", 4));
    assert!(pairing.take().is_none());
}

#[test]
fn a_side_keeps_only_its_newest_pictures() {
    let mut pairing = pairing();
    for (frame, name) in ["L1", "L2", "L3", "L4", "L5"].into_iter().enumerate() {
        pairing.push(Side::Left, 1000 * MS + frame as u64 * FRAME, name);
    }
    // L1 and L2 are gone; a right picture sent with L1 finds nothing to pair with.
    pairing.push(Side::Right, 1000 * MS, "R1");
    assert!(pairing.take().is_none());
    pairing.push(Side::Right, 1000 * MS + 4 * FRAME + MS, "R5");
    let pair = pairing.take().unwrap();
    assert_eq!((pair.left, pair.right), ("L5", "R5"));
    assert_eq!(pair.dropped, 5, "L1 and L2 pushed out, L3 and L4 passed over, R1 passed over");
}

#[test]
fn frames_the_gpu_hands_back_together_pair_newest_with_newest() {
    let mut pairing = pairing();
    let at = 1000 * MS;
    pairing.push(Side::Left, at, "L1");
    pairing.push(Side::Left, at + MS / 5, "L2");
    pairing.push(Side::Right, at + MS / 10, "R1");
    pairing.push(Side::Right, at + MS / 4, "R2");
    let pair = pairing.take().unwrap();
    assert_eq!((pair.left, pair.right), ("L2", "R2"));
}

#[test]
fn a_newer_picture_still_waiting_for_its_partner_is_kept() {
    let mut pairing = pairing();
    pairing.push(Side::Left, 1000 * MS, "L1");
    pairing.push(Side::Left, 1000 * MS + FRAME, "L2");
    pairing.push(Side::Right, 1000 * MS + MS / 2, "R1");
    assert_eq!(pairing.take().map(|pair| (pair.left, pair.right)), Some(("L1", "R1")));
    pairing.push(Side::Right, 1000 * MS + FRAME + MS / 2, "R2");
    assert_eq!(pairing.take().map(|pair| (pair.left, pair.right)), Some(("L2", "R2")));
}

#[test]
fn the_tolerance_can_change_while_pictures_wait() {
    let mut pairing = pairing();
    pairing.push(Side::Left, 1000 * MS, "L1");
    pairing.push(Side::Right, 1006 * MS, "R1");
    assert!(pairing.take().is_none());
    pairing.set_within(Duration::from_millis(8));
    assert!(pairing.take().is_some());
}

#[test]
fn at_120_frames_a_second_neighbouring_frames_are_still_told_apart() {
    // triq-simulator-bevy's cameras send at most once a frame, and its programs run at up to 120 frames a
    // second: a frame every 8.3 ms. The default tolerance must pair pictures of the same frame and
    // never a picture with its neighbour's.
    let frame = 1_000_000_000 / 120;
    let within = triq_algorithm_stereo_depth::StereoParams::default().pair_within_ms;
    assert!(f64::from(within) * 1e6 < frame as f64 / 2.0, "{within} ms is not under half of a frame at 120 a second");
    let mut pairing = Pairing::new(3, Duration::from_secs_f32(within / 1000.0));
    pairing.push(Side::Left, 1000 * MS, "L1");
    pairing.push(Side::Right, 1000 * MS + frame, "R2");
    assert!(pairing.take().is_none(), "neighbouring frames");
    pairing.push(Side::Right, 1000 * MS + MS / 2, "R1");
    assert_eq!(pairing.take().map(|pair| (pair.left, pair.right)), Some(("L1", "R1")));
}
