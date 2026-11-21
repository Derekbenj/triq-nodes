//! Clean-ups after matching: a median, and removing small islands.
use triq_algorithm_stereo_depth::INVALID;
use triq_algorithm_stereo_depth::post::{median3, remove_speckles};

const X: u16 = INVALID;

#[test]
fn a_median_removes_a_lone_outlier_and_keeps_an_edge() {
    #[rustfmt::skip]
    let map = [
        10, 10, 10, 50, 50,
        10, 99, 10, 50, 50,
        10, 10, 10, 50, 50,
    ];
    let cleaned = median3(&map, 5, 3);
    assert_eq!(cleaned[6], 10, "the outlier");
    assert_eq!(&cleaned[2..5], &[10, 50, 50], "the edge stays where it was");
}

#[test]
fn unknown_stays_unknown_and_does_not_vote() {
    #[rustfmt::skip]
    let map = [
        X, X, X,
        X, 30, 40,
        X, X, 40,
    ];
    let cleaned = median3(&map, 3, 3);
    assert_eq!(cleaned[0], X);
    assert_eq!(cleaned[4], 40, "the known neighbours vote");
}

#[test]
fn small_islands_are_removed_and_large_regions_kept() {
    let (w, h) = (20, 10);
    let mut map = vec![100u16; w * h];
    // A 2 x 2 island of something quite different, and a gentle slope that is one region.
    for (x, y) in [(5, 5), (6, 5), (5, 6), (6, 6)] {
        map[y * w + x] = 400;
    }
    for x in 12..20 {
        for y in 0..h {
            map[y * w + x] = 100 + (x as u16 - 11) * 8;
        }
    }
    remove_speckles(&mut map, w, h, 10, 16);
    assert_eq!(map[5 * w + 5], X, "the island is gone");
    assert_eq!(map[0], 100);
    assert_eq!(map[3 * w + 19], 164, "the slope stays");
}

#[test]
fn a_flat_region_that_runs_off_the_picture_is_unknown_and_one_enclosed_is_kept() {
    use triq_algorithm_stereo_depth::grey::Grey;
    use triq_algorithm_stereo_depth::post::drop_open_flats;
    let (w, h) = (24, 16);
    // Sky across the top rows, reaching the edges; below it texture, with a flat 6 x 4 face inside.
    let pixel = |x: usize, y: usize| {
        if y < 5 {
            40
        } else if (8..14).contains(&x) && (9..13).contains(&y) {
            200
        } else {
            ((x * 37 + y * 91) % 97 + 60) as u8
        }
    };
    let grey = Grey { width: w, height: h, pixels: (0..w * h).map(|i| pixel(i % w, i / w)).collect() };
    let mut map = vec![80u16; w * h];
    drop_open_flats(&mut map, &grey);
    assert!((0..5 * w).all(|i| map[i] == X), "the sky is unknown");
    assert_eq!(map[10 * w + 10], 80, "the enclosed face keeps its answer");
    assert_eq!(map[7 * w + 3], 80, "texture keeps its answers");
}
