//! Choosing each pixel's disparity from its sums, and refusing the ones that cannot be trusted.
use triq_algorithm_stereo_depth::INVALID;
use triq_algorithm_stereo_depth::matcher::select::{right_disparities, select};

/// Sums for a single pixel: a picture one pixel wide.
fn one(sums: &[u16], uniqueness: u32) -> u16 {
    select(sums, 1, 1, sums.len(), uniqueness, false)[0]
}

#[test]
fn the_least_sum_wins_and_a_tie_goes_to_the_smaller_disparity() {
    assert_eq!(one(&[90, 80, 70, 20, 70, 80, 90, 95], 0), 3 * 16);
    assert_eq!(one(&[90, 20, 90, 90, 90, 90, 20, 90], 0), INVALID, "two equal minima far apart: no answer");
    assert_eq!(select(&[90, 90, 90, 10, 10, 90, 90, 90], 1, 1, 8, 0, false)[0] / 16, 3, "side by side, the smaller");
}

#[test]
fn a_best_that_barely_beats_another_far_away_is_refused() {
    // The best is at 2. The runner-up, at 6, is 5% worse: not unique enough at 10%, unique enough at 4%.
    let sums = [130, 130, 100, 130, 130, 130, 105, 130, 130];
    assert_eq!(one(&sums, 10), INVALID);
    assert_ne!(one(&sums, 4), INVALID);
    // Neighbours of the best do not count against it.
    assert_ne!(one(&[99, 99, 99, 50, 51, 99, 99, 99], 10), INVALID);
}

#[test]
fn a_parabola_through_the_best_and_its_neighbours_gives_sixteenths() {
    // Symmetric neighbours: exactly on the best.
    assert_eq!(one(&[90, 90, 30, 10, 30, 90, 90, 90], 10), 3 * 16);
    // Leaning right: the parabola through 30, 10, 20 has its lowest point at 3.17.
    assert_eq!(one(&[90, 90, 30, 10, 20, 90, 90, 90], 10), 3 * 16 + 3);
    // Leaning left by the same amount: rounding is towards zero, as OpenCV's.
    assert_eq!(one(&[90, 90, 20, 10, 30, 90, 90, 90], 10), 3 * 16 - 2);
    // At the ends of the range there is no parabola.
    assert_eq!(one(&[5, 40, 90, 90, 90, 90, 90, 90], 10), 0);
}

#[test]
fn the_right_pictures_disparities_come_from_the_same_sums() {
    // Three pixels in a row, four disparities. Right pixel x pairs with left pixel x + d.
    #[rustfmt::skip]
    let sums = [
        // left x 0      left x 1        left x 2
        9, 50, 50, 50,   50, 1, 50, 50,  50, 50, 2, 50,
    ];
    let right = right_disparities(&sums, 3, 1, 4);
    // Right x 0: left x 0 at 0 costs 9, left x 1 at 1 costs 1, left x 2 at 2 costs 2. The best is 1.
    assert_eq!(right, [1, 0, 0]);
}

#[test]
fn a_match_whose_right_pixel_points_elsewhere_is_refused() {
    #[rustfmt::skip]
    let sums = [
        // left x 0      left x 1        left x 2
        9, 50, 50, 50,   50, 1, 50, 50,  50, 50, 2, 50,
    ];
    // Left x 1 chose 1, so its match is right x 0, and right x 0 chose 1 too: consistent.
    assert_eq!(select(&sums, 3, 1, 4, 0, true)[1], 16);
    let far = [9, 50, 50, 50, 50, 50, 50, 50, 50, 50, 50, 1];
    // Left x 2 chose 3, which is x -1 in the right picture: refused.
    assert_eq!(select(&far, 3, 1, 4, 0, true)[2], INVALID);
}
