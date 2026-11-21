//! Colour pictures to one byte of brightness per pixel.
use triq_algorithm_stereo_depth::grey::{Grey, luma};

#[test]
fn grey_is_one_byte_of_brightness_per_pixel() {
    let white_black_red_green = [255, 255, 255, 255, 0, 0, 0, 255, 255, 0, 0, 255, 0, 255, 0, 255];
    let grey = Grey::from_rgba(&white_black_red_green, 2, 2).expect("a 2 x 2 picture");
    assert_eq!((grey.width, grey.height), (2, 2));
    assert_eq!(grey.pixels, [255, 0, 76, 149]);
    assert_eq!(grey.at(1, 1), 149);
}

#[test]
fn alpha_says_nothing_about_brightness() {
    assert_eq!(luma(10, 200, 30), Grey::from_rgba(&[10, 200, 30, 0], 1, 1).unwrap().pixels[0]);
}

#[test]
fn a_picture_that_is_not_the_size_it_claims_is_refused() {
    assert!(Grey::from_rgba(&[0; 12], 2, 2).is_none());
    assert!(Grey::from_rgba(&[0; 20], 2, 2).is_none());
    assert!(Grey::from_rgba(&[], 0, 0).is_none(), "an empty picture is no picture");
}
