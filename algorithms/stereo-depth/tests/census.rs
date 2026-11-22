//! The census transform: each pixel as the bits of which neighbours are darker than it.
use triq_algorithm_stereo_depth::grey::Grey;
use triq_algorithm_stereo_depth::matcher::census::census;

fn grey(width: usize, height: usize, pixel: impl Fn(usize, usize) -> u8) -> Grey {
    let pixels = (0..width * height).map(|i| pixel(i % width, i / width)).collect();
    Grey { width, height, pixels }
}

fn texture(x: usize, y: usize) -> u8 {
    ((x * 7919 + y * 104_729) % 251) as u8 / 2 + 20
}

#[test]
fn a_flat_picture_has_no_bits() {
    assert!(census(&grey(20, 15, |_, _| 90)).iter().all(|bits| *bits == 0));
}

#[test]
fn brighter_everywhere_is_the_same_census() {
    let dim = census(&grey(30, 20, texture));
    let bright = census(&grey(30, 20, |x, y| texture(x, y) + 60));
    assert_eq!(dim, bright);
    assert!(dim.iter().any(|bits| *bits != 0));
}

#[test]
fn a_bright_pixel_alone_has_every_neighbour_darker() {
    let spot = census(&grey(20, 15, |x, y| if (x, y) == (10, 7) { 200 } else { 50 }));
    assert_eq!(spot[7 * 20 + 10], (1u64 << 62) - 1, "62 neighbours, all darker");
    let pit = census(&grey(20, 15, |x, y| if (x, y) == (10, 7) { 10 } else { 50 }));
    assert_eq!(pit[7 * 20 + 10], 0);
}

#[test]
fn bits_count_from_the_top_left_neighbour_to_the_bottom_right() {
    // The window is 9 across and 7 down. Only one neighbour of (10, 7) is darker than it.
    let only = |dark: (usize, usize)| census(&grey(20, 15, |x, y| if (x, y) == dark { 0 } else { 100 }))[7 * 20 + 10];
    assert_eq!(only((6, 4)), 1, "the top left corner of the window is the first bit");
    assert_eq!(only((14, 10)), 1 << 61, "the bottom right is the last");
    assert_eq!(only((11, 7)), 1 << 31, "just right of the centre: 3 rows of 9, then 4, then the centre is skipped");
}

#[test]
fn pixels_whose_window_leaves_the_picture_have_no_bits() {
    let bits = census(&grey(30, 20, texture));
    for y in 0..20 {
        for x in 0..30 {
            if !(4..26).contains(&x) || !(3..17).contains(&y) {
                assert_eq!(bits[y * 30 + x], 0, "({x}, {y})");
            }
        }
    }
}
