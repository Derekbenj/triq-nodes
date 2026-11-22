//! The census transform: each pixel as the bits of which of its neighbours are darker than it.
//!
//! Only the order of brightnesses counts, so a camera that sees everything a little brighter
//! than the other changes nothing. The window is 9 pixels across and 7 down: 62 neighbours, which
//! fit in a `u64`.
use crate::grey::Grey;
use rayon::prelude::*;

/// How far the window reaches from its centre, across and down.
pub const REACH_X: usize = 4;
pub const REACH_Y: usize = 3;

/// Bit k is set when the k-th neighbour, counted row by row from the window's top left corner,
/// is darker than the centre. Pixels whose window would leave the picture have no bits.
pub fn census(grey: &Grey) -> Vec<u64> {
    let (width, height) = (grey.width, grey.height);
    let mut bits = vec![0u64; width * height];
    if width <= 2 * REACH_X || height <= 2 * REACH_Y {
        return bits;
    }
    bits.par_chunks_mut(width).enumerate().for_each(|(y, row)| {
        if y < REACH_Y || y + REACH_Y >= height {
            return;
        }
        for (x, out) in row.iter_mut().enumerate().take(width - REACH_X).skip(REACH_X) {
            let centre = grey.pixels[y * width + x];
            let (mut word, mut k) = (0u64, 0);
            for line in 0..=2 * REACH_Y {
                let start = (y + line - REACH_Y) * width + x - REACH_X;
                for (column, &pixel) in grey.pixels[start..start + 2 * REACH_X + 1].iter().enumerate() {
                    if line == REACH_Y && column == REACH_X {
                        continue;
                    }
                    word |= u64::from(pixel < centre) << k;
                    k += 1;
                }
            }
            *out = word;
        }
    });
    bits
}
