//! A heading is periodic, and a leg turns the short way to it.
use std::f64::consts::{PI, TAU};
use triq_algorithm_path_managers::{Error, nearest_heading};

fn nearest(from: f64, heading: f64) -> f64 {
    nearest_heading(from, heading).unwrap()
}

#[test]
fn a_heading_within_half_a_turn_is_kept_exactly() {
    assert_eq!(nearest(0.2, 1.1), 1.1);
    assert_eq!(nearest(-3.0, 0.1), 0.1);
    assert_eq!(nearest(1.0, -2.0), -2.0);
}

#[test]
fn exactly_half_a_turn_goes_the_way_it_was_asked() {
    assert_eq!(nearest(0.0, PI), PI);
    assert_eq!(nearest(0.0, -PI), -PI);
}

#[test]
fn from_2_9_to_minus_2_9_is_a_turn_of_0_48_to_the_right_across_the_half_turn() {
    // -2.9 is the same heading as 2π - 2.9 = 3.383, which is 2π - 5.8 = 0.483 past 2.9.
    // Subtracting the two as they are would turn 5.8 rad the long way round.
    assert!((nearest(2.9, -2.9) - (TAU - 2.9)).abs() < 1e-12);
    assert!((nearest(-2.9, 2.9) - (2.9 - TAU)).abs() < 1e-12);
}

#[test]
fn whole_turns_are_taken_off_rather_than_flown() {
    // Exactly, so that a whole turn where a leg stands is standing still, not a turn.
    assert_eq!(nearest(0.0, TAU), 0.0);
    assert_eq!(nearest(1.0, 1.0 - TAU), 1.0);
    assert_eq!(nearest(2.9, 2.9 + TAU), 2.9);
    assert_eq!(nearest(0.0, 5.0 * TAU), 0.0);
    assert!((nearest(0.5, 0.5 + 3.0 * TAU) - 0.5).abs() < 1e-12);
}

#[test]
fn a_heading_far_along_its_branch_ends_on_the_same_branch() {
    // A yaw of 10 rad is a turn and a half on from 0.58. Heading 0 nearest to it is 4π = 12.57,
    // 2.57 away, rather than 2π = 6.28, 3.72 away.
    assert!((nearest(10.0, 0.0) - 2.0 * TAU).abs() < 1e-12);
    assert!((nearest(-10.0, 0.0) + 2.0 * TAU).abs() < 1e-12);
}

#[test]
fn it_is_always_the_same_heading_and_never_more_than_half_a_turn_away() {
    let mut seed = 0x5eed_u64;
    let mut unit = move || {
        // SplitMix64.
        seed = seed.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = seed;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    };
    for _ in 0..10_000 {
        let (from, heading) = (40.0 * unit() - 20.0, 40.0 * unit() - 20.0);
        let nearest = nearest(from, heading);
        assert!((nearest - from).abs() <= PI + 1e-12, "{from} to {heading} gave {nearest}");
        assert!((nearest - heading).sin().abs() < 1e-12 && (nearest - heading).cos() > 0.0);
    }
}

#[test]
fn a_turn_that_is_not_a_finite_number_is_refused() {
    // Each heading is finite, but the turn between them is not.
    assert_eq!(nearest_heading(1.7e308, -1.7e308), Err(Error::NotFinite));
    assert_eq!(nearest_heading(0.0, f64::NAN), Err(Error::NotFinite));
    assert_eq!(nearest_heading(f64::INFINITY, 1.0), Err(Error::NotFinite));
}
