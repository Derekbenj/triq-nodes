//! What it costs to match a left pixel with a right one: differing census bits, and perhaps brightness.
use triq_algorithm_stereo_depth::grey::Grey;
use triq_algorithm_stereo_depth::matcher::census::census;
use triq_algorithm_stereo_depth::matcher::cost::{costs, outside};

fn grey(width: usize, height: usize, pixel: impl Fn(usize, usize) -> u8) -> Grey {
    let pixels = (0..width * height).map(|i| pixel(i % width, i / width)).collect();
    Grey { width, height, pixels }
}

fn texture(x: usize, y: usize) -> u8 {
    let mut h = (x as u32).wrapping_mul(0x9E37_79B1) ^ (y as u32).wrapping_mul(0x85EB_CA77);
    h ^= h >> 15;
    h = h.wrapping_mul(0x2C1B_3C6D);
    (h >> 24) as u8
}

const D: usize = 16;

#[test]
fn a_texture_shifted_by_seven_costs_nothing_at_seven() {
    let (w, h) = (48, 20);
    let left = grey(w, h, texture);
    let right = grey(w, h, |x, y| texture(x + 7, y));
    let cost = costs(&left, &right, &census(&left), &census(&right), D, 0);
    for y in 3..h - 3 {
        for x in 11..w - 4 {
            let at = &cost[(y * w + x) * D..][..D];
            assert_eq!(at[7], 0, "({x}, {y})");
            // Every other disparity whose right pixel has a census of its own costs something. A
            // pixel darker than all its neighbours is the exception: it has no bits, and matches
            // any other such pixel for nothing. Census tells shapes apart, and it has no shape.
            if census(&left)[y * w + x].count_ones() < 8 {
                continue;
            }
            let comparable = (0..D).filter(|d| *d != 7 && x >= d + 4);
            assert!(comparable.into_iter().all(|d| at[d] > 0), "({x}, {y}): {at:?}");
        }
    }
}

#[test]
fn a_disparity_that_looks_outside_the_right_picture_costs_more_than_any_match() {
    let left = grey(32, 12, texture);
    let cost = costs(&left, &left, &census(&left), &census(&left), D, 16);
    assert_eq!(outside(16), 79);
    assert_eq!(cost[(6 * 32 + 5) * D + 6], outside(16), "x 5 at disparity 6 would be x -1");
    assert!(cost[(6 * 32 + 5) * D + 5] < outside(16));
}

#[test]
fn census_alone_cannot_tell_one_flat_colour_from_another() {
    // A flat face beside a flat sky: every census is all zeros, so every match costs nothing.
    let (w, h) = (40, 12);
    let face_and_sky = |x: usize, _: usize| if x < 20 { 160 } else { 40 };
    let (left, right) = (grey(w, h, face_and_sky), grey(w, h, |x, y| face_and_sky(x + 6, y)));
    let at = |cost: &[u8], x: usize, d: usize| cost[(6 * w + x) * D + d];
    let census_alone = costs(&left, &right, &census(&left), &census(&right), D, 0);
    assert_eq!(at(&census_alone, 24, 15), 0, "the sky at left x 24 matches the face at right x 9 for free");
    // Brightness, capped, tells them apart.
    let with_brightness = costs(&left, &right, &census(&left), &census(&right), D, 16);
    assert_eq!(at(&with_brightness, 24, 15), 16, "|40 - 160| / 4 is 30, capped at 16");
    assert_eq!(at(&with_brightness, 24, 6), 0, "sky against sky");
}
