//! Semi-global aggregation: costs gathered along straight paths, with penalties for changing disparity.
use triq_algorithm_stereo_depth::matcher::sgm::{aggregate, path};

/// Random costs below 64, as census gives.
fn noise(width: usize, height: usize, d: usize, seed: u32) -> Vec<u8> {
    let mut state = seed | 1;
    (0..width * height * d)
        .map(|_| {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            (state % 63) as u8
        })
        .collect()
}

/// The recurrence written the slow, obvious way: one pixel at a time, one disparity at a time.
fn reference(cost: &[u8], w: usize, h: usize, d: usize, p1: u32, p2: u32, (dx, dy): (i32, i32)) -> Vec<u16> {
    let mut l = vec![0u32; w * h * d];
    // Visit pixels so that each one's predecessor comes before it.
    let rows: Vec<usize> = if dy < 0 { (0..h).rev().collect() } else { (0..h).collect() };
    let columns: Vec<usize> = if dx < 0 { (0..w).rev().collect() } else { (0..w).collect() };
    for &y in &rows {
        for &x in &columns {
            let (px, py) = (x as i32 - dx, y as i32 - dy);
            let here = (y * w + x) * d;
            if px < 0 || py < 0 || px >= w as i32 || py >= h as i32 {
                for k in 0..d {
                    l[here + k] = u32::from(cost[here + k]);
                }
                continue;
            }
            let before = (py as usize * w + px as usize) * d;
            let least = (0..d).map(|k| l[before + k]).min().unwrap();
            for k in 0..d {
                let mut best = l[before + k];
                if k > 0 {
                    best = best.min(l[before + k - 1] + p1);
                }
                if k + 1 < d {
                    best = best.min(l[before + k + 1] + p1);
                }
                best = best.min(least + p2);
                l[here + k] = u32::from(cost[here + k]) + best - least;
            }
        }
    }
    l.into_iter().map(|v| v as u16).collect()
}

const EIGHT: [(i32, i32); 8] = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1)];

#[test]
fn every_direction_matches_the_slow_obvious_recurrence() {
    let (w, h, d) = (37, 23, 12);
    let cost = noise(w, h, d, 7);
    for direction in EIGHT {
        assert_eq!(
            path(&cost, w, h, d, 10, 120, direction),
            reference(&cost, w, h, d, 10, 120, direction),
            "{direction:?}"
        );
    }
}

#[test]
fn the_sum_is_four_or_eight_directions_added() {
    let (w, h, d) = (40, 30, 16);
    let cost = noise(w, h, d, 99);
    for paths in [4, 8] {
        let mut expected = vec![0u16; w * h * d];
        for direction in &EIGHT[..paths] {
            for (total, one) in expected.iter_mut().zip(reference(&cost, w, h, d, 7, 100, *direction)) {
                *total += one;
            }
        }
        assert_eq!(aggregate(&cost, w, h, d, 7, 100, paths as u32), expected, "{paths} paths");
    }
}

/// The disparity each pixel's sum is least at.
fn best(sum: &[u16], d: usize) -> Vec<usize> {
    sum.chunks(d).map(|at| (0..d).min_by_key(|k| at[*k]).unwrap()).collect()
}

#[test]
fn a_blank_patch_is_filled_in_from_around_it() {
    // Everywhere the answer is 5, but a 9 x 9 patch in the middle has no information: every cost 0.
    let (w, h, d) = (40, 30, 16);
    let mut cost = noise(w, h, d, 3);
    for (i, at) in cost.chunks_mut(d).enumerate() {
        let (x, y) = (i % w, i / w);
        at[5] = 0;
        if (15..24).contains(&x) && (10..19).contains(&y) {
            at.fill(0);
        }
    }
    let answers = best(&aggregate(&cost, w, h, d, 10, 120, 8), d);
    assert!(answers.iter().all(|k| *k == 5), "{answers:?}");
}

#[test]
fn a_slope_is_followed_and_a_jump_stays_sharp() {
    // The answer climbs by one every 4 columns, then jumps by 8 at column 24.
    let (w, h, d) = (40, 12, 24);
    let truth = |x: usize| if x < 24 { x / 4 } else { 14 + x / 8 };
    let mut cost = noise(w, h, d, 11);
    for (i, at) in cost.chunks_mut(d).enumerate() {
        for v in at.iter_mut() {
            *v = 20 + *v / 4;
        }
        at[truth(i % w)] = 0;
    }
    let answers = best(&aggregate(&cost, w, h, d, 10, 120, 8), d);
    for (i, k) in answers.iter().enumerate() {
        assert_eq!(*k, truth(i % w), "column {}", i % w);
    }
}
