//! Colour pictures as one byte of brightness per pixel: all that census compares.

/// A picture in grey, row after row.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Grey {
    pub width: usize,
    pub height: usize,
    pub pixels: Vec<u8>,
}

impl Grey {
    /// A camera's RGBA pixels in grey. `None` when there are not exactly `width` x `height` of them.
    pub fn from_rgba(rgba: &[u8], width: usize, height: usize) -> Option<Self> {
        let fits = width > 0 && height > 0 && width as u128 * height as u128 * 4 == rgba.len() as u128;
        let pixels = rgba.chunks_exact(4).map(|pixel| luma(pixel[0], pixel[1], pixel[2]));
        fits.then(|| Self { width, height, pixels: pixels.collect() })
    }

    pub fn at(&self, x: usize, y: usize) -> u8 {
        self.pixels[y * self.width + x]
    }
}

/// Brightness as the eye weighs the three colours. Census only compares, so the exact weights hardly matter.
pub fn luma(red: u8, green: u8, blue: u8) -> u8 {
    ((77 * u32::from(red) + 150 * u32::from(green) + 29 * u32::from(blue)) >> 8) as u8
}
