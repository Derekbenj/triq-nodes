//! How right a disparity map is, against what the spoofed rig knows to be true.
use crate::synthetic::Seen;
use crate::{INVALID, SUBPIXEL};

/// Pixels this close to the edge are not scored: census needs a window around each pixel.
const MARGIN: usize = 4;

/// A disparity map's score. The fractions run from 0 to 1.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Score {
    /// Pixels scored: seen by both cameras, inside the search range, not sky.
    pub pixels: usize,
    /// How many of them have an answer.
    pub known: f32,
    /// Of the answers, how many are off by more than one pixel, and by more than two.
    pub bad1: f32,
    pub bad2: f32,
    /// How far off the answers are on average, in pixels.
    pub mean_error: f32,
    /// Of the sky, how much was given a disparity of more than a pixel: something made up.
    pub invented: f32,
}

/// Score `disparity`, in sixteenths of a pixel, against the truth of the pictures it was matched from.
pub fn score(disparity: &[u16], truth: &Seen, disparities: u32) -> Score {
    let (width, height) = (truth.width, truth.height);
    let (mut pixels, mut answered, mut bad1, mut bad2, mut error) = (0usize, 0usize, 0usize, 0usize, 0f64);
    let (mut sky, mut invented) = (0usize, 0usize);
    for y in MARGIN..height.saturating_sub(MARGIN) {
        for x in MARGIN..width.saturating_sub(MARGIN) {
            let i = y * width + x;
            let (want, answer) = (truth.disparity[i], disparity[i]);
            let got = (answer != INVALID).then(|| answer as f32 / SUBPIXEL as f32);
            if want == 0.0 {
                sky += 1;
                invented += got.is_some_and(|d| d > 1.0) as usize;
                continue;
            }
            if !truth.visible[i] || want > disparities as f32 - 1.0 {
                continue;
            }
            pixels += 1;
            if let Some(got) = got {
                let off = (got - want).abs();
                answered += 1;
                error += f64::from(off);
                bad1 += (off > 1.0) as usize;
                bad2 += (off > 2.0) as usize;
            }
        }
    }
    let share = |part: usize, whole: usize| if whole == 0 { 0.0 } else { part as f32 / whole as f32 };
    Score {
        pixels,
        known: share(answered, pixels),
        bad1: share(bad1, answered),
        bad2: share(bad2, answered),
        mean_error: if answered == 0 { 0.0 } else { (error / answered as f64) as f32 },
        invented: share(invented, sky),
    }
}
