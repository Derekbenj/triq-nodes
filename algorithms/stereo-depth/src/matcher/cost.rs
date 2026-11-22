//! The cost of matching each left pixel with each right pixel on its row: how many census bits
//! differ, plus, if asked, a capped share of how different their brightness is.
use crate::grey::Grey;
use rayon::prelude::*;

/// What a disparity costs that would look outside the right picture: more than any real match.
pub fn outside(ad_cap: u32) -> u8 {
    (63 + ad_cap.min(64)) as u8
}

/// Every left pixel's cost at every disparity: row after row, pixel after pixel, `disparities`
/// bytes each. A census difference is at most 62; brightness adds a quarter of the difference in
/// grey, up to `ad_cap`.
pub fn costs(
    left: &Grey,
    right: &Grey,
    census_left: &[u64],
    census_right: &[u64],
    disparities: usize,
    ad_cap: u32,
) -> Vec<u8> {
    let width = left.width;
    let mut cost = vec![outside(ad_cap); width * left.height * disparities];
    cost.par_chunks_mut(width * disparities).enumerate().for_each(|(y, row)| {
        let line = y * width;
        for x in 0..width {
            let (bits, grey) = (census_left[line + x], left.pixels[line + x]);
            for (d, cost) in row[x * disparities..][..disparities.min(x + 1)].iter_mut().enumerate() {
                let there = line + x - d;
                let bright = (u32::from(grey.abs_diff(right.pixels[there])) >> 2).min(ad_cap);
                *cost = ((bits ^ census_right[there]).count_ones() + bright) as u8;
            }
        }
    });
    cost
}
