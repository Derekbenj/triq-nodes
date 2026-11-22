//! Each pixel's disparity, chosen from its sums, and refused where it cannot be trusted.
use crate::{INVALID, SUBPIXEL};
use rayon::prelude::*;

/// The disparity of every left pixel in sixteenths of a pixel, or [`INVALID`]:
///
/// - the least sum wins, and of equals the smaller disparity;
/// - every other sum, except the two beside the winner, must be dearer by `uniqueness` percent;
/// - a parabola through the winner and its two neighbours places it between whole pixels;
/// - with `lr_check`, the right pixel it lands on must choose the same disparity, give or take one.
pub fn select(
    sum: &[u16],
    width: usize,
    height: usize,
    disparities: usize,
    uniqueness: u32,
    lr_check: bool,
) -> Vec<u16> {
    let right = lr_check.then(|| right_disparities(sum, width, height, disparities));
    let mut out = vec![INVALID; width * height];
    out.par_chunks_mut(width).enumerate().for_each(|(y, row)| {
        for (x, out) in row.iter_mut().enumerate() {
            let Some((best, value)) = choose(&sum[(y * width + x) * disparities..][..disparities], uniqueness) else {
                continue;
            };
            let agrees = |right: &Vec<u16>| best <= x && right[y * width + x - best].abs_diff(best as u16) <= 1;
            if right.as_ref().is_none_or(agrees) {
                *out = value;
            }
        }
    });
    out
}

/// The best whole disparity of every right pixel, from the same sums: right pixel x at disparity
/// d is left pixel x + d at d. Of equals, the smaller. Each row is read in order, left pixel after
/// left pixel, offering each of its sums to the right pixel it would land on.
pub fn right_disparities(sum: &[u16], width: usize, height: usize, disparities: usize) -> Vec<u16> {
    let mut right = vec![0u16; width * height];
    right.par_chunks_mut(width).enumerate().for_each(|(y, row)| {
        let mut least = vec![u16::MAX; width];
        let mut first = vec![true; width];
        for x in 0..width {
            let sums = &sum[(y * width + x) * disparities..][..disparities.min(x + 1)];
            for (d, &s) in sums.iter().enumerate() {
                // Disparities reach a right pixel in increasing order, so the first of equals is the smallest.
                let at = x - d;
                if first[at] || s < least[at] {
                    (least[at], row[at], first[at]) = (s, d as u16, false);
                }
            }
        }
    });
    right
}

/// The winning disparity of one pixel, whole and in sixteenths, if it is unique enough.
fn choose(sums: &[u16], uniqueness: u32) -> Option<(usize, u16)> {
    // The least sum, and of equals the smallest disparity, packed so that one min finds both.
    let packed = sums.iter().enumerate().map(|(d, &sum)| (u32::from(sum) << 16) | d as u32).min()?;
    let (best, least) = ((packed & 0xFFFF) as usize, packed >> 16);
    let unique = sums
        .iter()
        .enumerate()
        .all(|(d, &sum)| d.abs_diff(best) <= 1 || least * 100 < u32::from(sum) * (100 - uniqueness));
    if !unique {
        return None;
    }
    let whole = best as i32 * i32::from(SUBPIXEL);
    let value = if best > 0 && best + 1 < sums.len() {
        let (before, at, after) = (i32::from(sums[best - 1]), i32::from(sums[best]), i32::from(sums[best + 1]));
        let curve = (before + after - 2 * at).max(1);
        whole + ((before - after) * i32::from(SUBPIXEL) + curve) / (curve * 2)
    } else {
        whole
    };
    Some((best, value as u16))
}
