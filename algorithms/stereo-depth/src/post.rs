//! Clean-ups once disparities are matched. Whatever matcher found them, they go through the same ones.
use crate::grey::Grey;
use crate::{INVALID, SUBPIXEL, StereoParams};
use rayon::prelude::*;

/// Each known disparity replaced by the median of the known ones around it, itself included.
/// Unknown pixels stay unknown and do not vote. Rows go to threads; each pixel's nine are sorted
/// in place, in a fixed array, which is what makes it quick.
pub fn median3(disparity: &[u16], width: usize, height: usize) -> Vec<u16> {
    let mut out = disparity.to_vec();
    out.par_chunks_mut(width).enumerate().for_each(|(y, row)| {
        for (x, out) in row.iter_mut().enumerate() {
            if *out == INVALID {
                continue;
            }
            let (mut near, mut count) = ([0u16; 9], 0);
            for line in y.saturating_sub(1)..(y + 2).min(height) {
                for &d in &disparity[line * width + x.saturating_sub(1)..line * width + (x + 2).min(width)] {
                    if d != INVALID {
                        near[count] = d;
                        count += 1;
                    }
                }
            }
            let near = &mut near[..count];
            near.sort_unstable();
            *out = near[(count - 1) / 2];
        }
    });
    out
}

/// Regions where neighbouring disparities differ by at most `step` are one surface. A region of
/// fewer than `smallest` pixels is more likely a mistake than a surface, and becomes unknown.
pub fn remove_speckles(disparity: &mut [u16], width: usize, height: usize, smallest: usize, step: u16) {
    if smallest == 0 {
        return;
    }
    let mut seen = vec![false; disparity.len()];
    let mut region = Vec::new();
    let mut todo = Vec::new();
    for start in 0..disparity.len() {
        if seen[start] || disparity[start] == INVALID {
            continue;
        }
        region.clear();
        todo.push(start);
        seen[start] = true;
        while let Some(at) = todo.pop() {
            region.push(at);
            let (x, y) = (at % width, at / width);
            let around = [
                (x > 0).then(|| at - 1),
                (x + 1 < width).then(|| at + 1),
                (y > 0).then(|| at - width),
                (y + 1 < height).then(|| at + width),
            ];
            for next in around.into_iter().flatten() {
                let d = disparity[next];
                if !seen[next] && d != INVALID && d.abs_diff(disparity[at]) <= step {
                    seen[next] = true;
                    todo.push(next);
                }
            }
        }
        if region.len() < smallest {
            for &at in &region {
                disparity[at] = INVALID;
            }
        }
    }
}

/// The clean-ups a depth node's settings ask for, on disparities matched from the `left` picture:
/// the median, dropping open flat regions, then dropping small islands.
pub fn clean(disparity: Vec<u16>, left: &Grey, params: &StereoParams) -> Vec<u16> {
    let (width, height) = (left.width, left.height);
    let mut disparity = if params.median { median3(&disparity, width, height) } else { disparity };
    if params.drop_open_flats {
        drop_open_flats(&mut disparity, left);
    }
    remove_speckles(&mut disparity, width, height, params.speckle_px as usize, SUBPIXEL);
    disparity
}

/// A region of one grey this large is a flat surface, not a speckle of texture.
const FLAT: usize = 64;

/// Flat regions that run off the picture become unknown. Semi-global matching fills a flat region
/// from its edges, which is right for a cube's face: every path enters it through an edge of that
/// face. A region that runs off the picture, such as the sky, has no edge there to anchor it, and
/// is filled with whatever leaks in from the edges it has.
pub fn drop_open_flats(disparity: &mut [u16], grey: &Grey) {
    let (width, height) = (grey.width, grey.height);
    let mut seen = vec![false; grey.pixels.len()];
    let (mut region, mut todo) = (Vec::new(), Vec::new());
    for start in 0..grey.pixels.len() {
        if seen[start] {
            continue;
        }
        let shade = grey.pixels[start];
        let (mut open, at_edge) = (false, |at: usize| {
            let (x, y) = (at % width, at / width);
            x == 0 || y == 0 || x + 1 == width || y + 1 == height
        });
        region.clear();
        todo.push(start);
        seen[start] = true;
        while let Some(at) = todo.pop() {
            region.push(at);
            open |= at_edge(at);
            let (x, y) = (at % width, at / width);
            let around = [
                (x > 0).then(|| at - 1),
                (x + 1 < width).then(|| at + 1),
                (y > 0).then(|| at - width),
                (y + 1 < height).then(|| at + width),
            ];
            for next in around.into_iter().flatten() {
                if !seen[next] && grey.pixels[next] == shade {
                    seen[next] = true;
                    todo.push(next);
                }
            }
        }
        if open && region.len() >= FLAT {
            for &at in &region {
                disparity[at] = INVALID;
            }
        }
    }
}
