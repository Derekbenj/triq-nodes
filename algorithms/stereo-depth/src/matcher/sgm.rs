//! Semi-global aggregation: each pixel's costs, gathered along straight paths through the picture.
//!
//! Along one direction r, walking in from the edge:
//!
//! ```text
//! L(p, d) = C(p, d) + min( L(p-r, d), L(p-r, d-1) + P1, L(p-r, d+1) + P1, min_k L(p-r, k) + P2 )
//!                   - min_k L(p-r, k)
//! ```
//!
//! Keeping the disparity is free, a step of one costs P1, and any bigger jump P2. Taking off the
//! previous least keeps every value at or below 127 + P2, so eight of them add up inside 16 bits.
//! The sum over the directions is what disparities are chosen from.
use rayon::prelude::*;

/// Beyond either end of the disparities: dearer than anything a path costs, so never the cheapest.
const BEYOND: u16 = 0x3FFF;

/// The steps from one pixel to the next along each path. The first four are the four-path set.
pub const DIRECTIONS: [(i32, i32); 8] = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1)];

/// The sum of the paths along 4 or 8 of [`DIRECTIONS`].
pub fn aggregate(
    costs: &[u8],
    width: usize,
    height: usize,
    disparities: usize,
    p1: u32,
    p2: u32,
    paths: u32,
) -> Vec<u16> {
    let mut sum = vec![0u16; costs.len()];
    let directions = &DIRECTIONS[..if paths >= 8 { 8 } else { 4 }];
    gather(costs, width, height, disparities, p1 as u16, p2 as u16, directions, &mut sum);
    sum
}

/// The path along one direction alone.
pub fn path(
    costs: &[u8],
    width: usize,
    height: usize,
    disparities: usize,
    p1: u32,
    p2: u32,
    direction: (i32, i32),
) -> Vec<u16> {
    let mut sum = vec![0u16; costs.len()];
    gather(costs, width, height, disparities, p1 as u16, p2 as u16, &[direction], &mut sum);
    sum
}

/// Add the paths along `directions` into `sum`.
#[allow(clippy::too_many_arguments)]
fn gather(
    costs: &[u8],
    width: usize,
    height: usize,
    d: usize,
    p1: u16,
    p2: u16,
    directions: &[(i32, i32)],
    sum: &mut [u16],
) {
    let steps =
        |down: i32| -> Vec<i32> { directions.iter().filter(|(_, dy)| *dy == down).map(|(dx, _)| *dx).collect() };
    let (across, downwards, upwards) = (steps(0), steps(1), steps(-1));
    if !across.is_empty() {
        along_rows(costs, width, d, p1, p2, &across, sum);
    }
    // The paths going down and those going up need each row before the next, so neither can be
    // spread over threads without stopping every thread at every row, which costs more than the
    // work. Instead the two run side by side, each on a thread of its own, and the upward ones add
    // into a sum of their own until both are done.
    match (downwards.is_empty(), upwards.is_empty()) {
        (false, false) => {
            let mut upward = vec![0u16; sum.len()];
            rayon::join(
                || sweep(costs, width, height, d, p1, p2, 1, &downwards, sum),
                || sweep(costs, width, height, d, p1, p2, -1, &upwards, &mut upward),
            );
            sum.par_chunks_mut(1 << 16).zip(upward.par_chunks(1 << 16)).for_each(|(sum, upward)| add(sum, upward));
        }
        (false, true) => sweep(costs, width, height, d, p1, p2, 1, &downwards, sum),
        (true, false) => sweep(costs, width, height, d, p1, p2, -1, &upwards, sum),
        (true, true) => {}
    }
}

/// One step along a path. `before` is the previous pixel's values with [`BEYOND`] at either end;
/// this pixel's go into `out[1..=d]`. Slices of equal length let the compiler drop its bounds
/// checks and do eight disparities at a time. The least is kept from `value`, never read back from
/// `out`: reading it back through the reference was enough to stop that, and made it three times slower.
#[inline(always)]
fn step(cost: &[u8], before: &[u16], least: u16, p1: u16, p2: u16, out: &mut [u16]) -> u16 {
    let n = cost.len();
    let jump = least + p2;
    let (below, same, above) = (&before[..n], &before[1..n + 1], &before[2..n + 2]);
    let out = &mut out[1..n + 1];
    let mut lowest = u16::MAX;
    for k in 0..n {
        let best = same[k].min(below[k].min(above[k]) + p1).min(jump);
        let value = u16::from(cost[k]) + best - least;
        out[k] = value;
        lowest = lowest.min(value);
    }
    lowest
}

/// The first pixel of a path has only its own costs.
#[inline(always)]
fn begin(cost: &[u8], out: &mut [u16]) -> u16 {
    let mut lowest = u16::MAX;
    for (out, &cost) in out[1..cost.len() + 1].iter_mut().zip(cost) {
        *out = u16::from(cost);
        lowest = lowest.min(*out);
    }
    lowest
}

fn add(sum: &mut [u16], values: &[u16]) {
    for (sum, value) in sum.iter_mut().zip(values) {
        *sum += *value;
    }
}

/// Paths along rows, left to right or right to left. Each row is a path of its own, so rows go to threads.
fn along_rows(costs: &[u8], width: usize, d: usize, p1: u16, p2: u16, steps: &[i32], sum: &mut [u16]) {
    sum.par_chunks_mut(width * d).zip(costs.par_chunks(width * d)).for_each(|(sum, costs)| {
        let (mut before, mut here) = (vec![BEYOND; d + 2], vec![BEYOND; d + 2]);
        for &dx in steps {
            let mut least = 0;
            for i in 0..width {
                let x = if dx > 0 { i } else { width - 1 - i };
                let cost = &costs[x * d..][..d];
                least = if i == 0 { begin(cost, &mut here) } else { step(cost, &before, least, p1, p2, &mut here) };
                add(&mut sum[x * d..][..d], &here[1..d + 1]);
                std::mem::swap(&mut before, &mut here);
            }
        }
    });
}

/// Paths that go from row to row, downwards (`down` 1) or upwards (-1), each moving `dx` columns
/// a row, on one thread. Each pixel needs only the row before, which is kept for every direction.
#[allow(clippy::too_many_arguments)]
fn sweep(
    costs: &[u8],
    width: usize,
    height: usize,
    d: usize,
    p1: u16,
    p2: u16,
    down: i32,
    steps: &[i32],
    sum: &mut [u16],
) {
    let (n, stride) = (steps.len(), d + 2);
    // Each pixel's values for each direction, in the row before and in this one.
    let (mut before, mut here) = (vec![BEYOND; width * n * stride], vec![BEYOND; width * n * stride]);
    let (mut before_least, mut here_least) = (vec![0u16; width * n], vec![0u16; width * n]);
    for i in 0..height {
        let y = if down > 0 { i } else { height - 1 - i };
        let row_costs = &costs[y * width * d..][..width * d];
        let row_sum = &mut sum[y * width * d..][..width * d];
        for x in 0..width {
            let cost = &row_costs[x * d..][..d];
            for (k, &dx) in steps.iter().enumerate() {
                let out = &mut here[(x * n + k) * stride..][..stride];
                let from = x as i64 - i64::from(dx);
                here_least[x * n + k] = if i == 0 || from < 0 || from >= width as i64 {
                    begin(cost, out)
                } else {
                    let at = from as usize * n + k;
                    step(cost, &before[at * stride..][..stride], before_least[at], p1, p2, out)
                };
                add(&mut row_sum[x * d..][..d], &out[1..d + 1]);
            }
        }
        std::mem::swap(&mut before, &mut here);
        std::mem::swap(&mut before_least, &mut here_least);
    }
}
