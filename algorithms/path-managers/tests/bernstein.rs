//! Polynomials in Bernstein form: where they are, how they change, and bounds that hold over
//! their whole time.
use glam::DVec3;
use triq_algorithm_path_managers::bernstein::Bernstein;

/// SplitMix64, from a fixed seed: every run tries the same curves.
struct Random(u64);

impl Random {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }

    fn between(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.unit()
    }

    /// Of degree 1 to 9, with control points in a box 10 m wide, over half a second to 20.
    fn curve(&mut self) -> Bernstein<DVec3> {
        let degree = 1 + (self.unit() * 9.0) as usize;
        let points = (0..=degree)
            .map(|_| DVec3::new(self.between(-5.0, 5.0), self.between(-5.0, 5.0), self.between(-5.0, 5.0)))
            .collect();
        Bernstein::new(points, self.between(0.5, 20.0))
    }
}

/// The largest length a curve reaches at any of 4001 times spread over it.
fn sampled_largest(curve: &Bernstein<DVec3>) -> f64 {
    (0..=4000).map(|step| curve.at(curve.duration() * (f64::from(step) / 4000.0)).length()).fold(0.0, f64::max)
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-12, "{actual} is not {expected}");
}

#[test]
fn it_is_where_its_bernstein_form_says() {
    // 0, 1, 3, 2 are (1 - u)³ × 0 + 3u(1 - u)² × 1 + 3u²(1 - u) × 3 + u³ × 2 = 3u + 3u² - 4u³,
    // a fraction u of the way through its 2 s.
    let cubic = Bernstein::new(vec![0.0, 1.0, 3.0, 2.0], 2.0);
    for u in [0.0, 0.25, 0.5, 0.8, 1.0] {
        close(cubic.at(2.0 * u), 3.0 * u + 3.0 * u * u - 4.0 * u * u * u);
    }
    assert_eq!((cubic.at(0.0), cubic.at(2.0)), (0.0, 2.0));
}

#[test]
fn its_derivative_is_its_rate_of_change_with_time() {
    // d/dt of 3u + 3u² - 4u³ with u = t/2 is (3 + 6u - 12u²)/2, and the next (6 - 24u)/4. As
    // control points, each is the degree times the differences of the last, over the duration.
    let cubic = Bernstein::new(vec![0.0, 1.0, 3.0, 2.0], 2.0);
    let rate = cubic.derivative();
    assert_eq!((rate.points(), rate.duration()), (&[1.5, 3.0, -1.5][..], 2.0));
    let change = rate.derivative();
    assert_eq!(change.points(), &[1.5, -4.5][..]);
    for u in [0.0, 0.3, 0.5, 1.0] {
        close(rate.at(2.0 * u), (3.0 + 6.0 * u - 12.0 * u * u) / 2.0);
        close(change.at(2.0 * u), (6.0 - 24.0 * u) / 4.0);
    }
    assert_eq!(Bernstein::new(vec![4.0], 1.0).derivative().points(), &[0.0][..]);
}

#[test]
fn its_derivative_agrees_with_differences_in_three_dimensions() {
    let mut random = Random(11);
    for _ in 0..200 {
        let curve = random.curve();
        let rate = curve.derivative();
        let step = curve.duration() * 1e-6;
        for tenth in 1..10 {
            let time = curve.duration() * f64::from(tenth) / 10.0;
            let numeric = (curve.at(time + step) - curve.at(time - step)) / (2.0 * step);
            assert!((numeric - rate.at(time)).length() < 1e-6 * (1.0 + rate.at(time).length()));
        }
    }
}

#[test]
fn its_two_halves_trace_it_and_meet_halfway() {
    let mut random = Random(12);
    for _ in 0..200 {
        let curve = random.curve();
        let half = curve.duration() / 2.0;
        let (first, second) = curve.halves();
        assert_eq!((first.duration(), second.duration()), (half, half));
        assert_eq!((first.points().len(), second.points().len()), (curve.points().len(), curve.points().len()));
        assert_eq!(first.points()[0], curve.points()[0]);
        assert_eq!(second.points().last(), curve.points().last());
        assert_eq!(first.points().last(), second.points().first());
        assert!((first.at(half) - curve.at(half)).length() < 1e-12);
        for step in 0..=20 {
            let time = half * f64::from(step) / 20.0;
            assert!((first.at(time) - curve.at(time)).length() < 1e-12);
            assert!((second.at(time) - curve.at(half + time)).length() < 1e-12);
        }
    }
}

#[test]
fn its_bound_is_never_below_the_largest_it_reaches_nor_above_its_largest_control_point() {
    let mut random = Random(13);
    for _ in 0..1000 {
        let curve = random.curve();
        let (bound, largest) = (curve.bound(), sampled_largest(&curve));
        let hull = curve.points().iter().map(|point| point.length()).fold(0.0, f64::max);
        assert!(bound >= largest * (1.0 - 1e-12), "{bound} is below {largest}: {curve:?}");
        assert!(bound <= hull, "{bound} is above {hull}");
    }
}

#[test]
fn halving_brings_a_loose_hull_down_to_the_peak() {
    // 0, 2, 0 is 4u(1 - u): its middle control point is 2, its peak 1, halfway.
    let hump = Bernstein::new(vec![0.0, 2.0, 0.0], 1.0);
    assert!(hump.bound() >= 1.0 && hump.bound() < 1.0 + 1e-12, "{}", hump.bound());
}

#[test]
fn within_proves_a_limit_the_hull_alone_cannot_and_finds_a_breach_its_ends_do_not_show() {
    let hump = Bernstein::new(vec![0.0, 2.0, 0.0], 1.0);
    assert!(hump.within(1.0));
    // Both ends are zero, but it peaks at 1.
    assert!(!hump.within(0.99));
    // (1, 0), (1, 1), (0, 1) is (1 - u², 2u - u²), whose length² 1 + 2u²(1 - u)² peaks halfway at 9/8.
    let bend = bend();
    assert!(bend.within(1.0607));
    assert!(!bend.within(1.0606));
}

/// (1, 0), (1, 1), (0, 1): (1 - u², 2u - u²), whose length² 1 + 2u²(1 - u)² peaks halfway at 9/8.
fn bend() -> Bernstein<DVec3> {
    Bernstein::new(vec![DVec3::X, DVec3::new(1.0, 1.0, 0.0), DVec3::Y], 3.0)
}

/// The largest control point of the bend's pieces after it is halved `times` times, worked out by
/// hand. The largest is that of a piece [1/2 - h, 1/2], h = 2⁻ᵗⁱᵐᵉˢ, beside the peak. Its middle
/// control point is B(1/2 - h) + (h/2) B'(1/2 - h) = (3/4 + h/2, 3/4 - h/2), of length² 9/8 + h²/2.
fn halved_hull(times: i32) -> f64 {
    (9.0 / 8.0 + 0.25f64.powi(times) / 2.0).sqrt()
}

#[test]
fn a_bound_is_as_tight_as_ten_halvings_make_it() {
    close(bend().bound(), halved_hull(10));
}

#[test]
fn within_halves_ten_times_and_no_more_to_prove_a_limit() {
    // Ten halvings bring the hull within 9/8 + 4⁻¹⁰/2 of its peak's 9/8: a limit between that and
    // nine halvings' 9/8 + 4⁻⁹/2 is proven, and one below it is not, though the curve keeps it.
    assert!(bend().within((9.0 / 8.0 + 0.25f64.powi(10)).sqrt()));
    assert!(halved_hull(9) > (9.0 / 8.0 + 0.25f64.powi(10)).sqrt());
    assert!(!bend().within((9.0 / 8.0 + 0.25f64.powi(10) / 4.0).sqrt()));
}

#[test]
fn integrating_undoes_the_derivative_from_the_value_it_starts_at() {
    // 3u + 3u² - 4u³ over 2 s, rate (1.5, 3, -1.5): integrated from 0 it is the cubic again.
    let rate = Bernstein::new(vec![1.5, 3.0, -1.5], 2.0);
    let cubic = rate.integral(0.0);
    assert_eq!((cubic.points(), cubic.duration()), (&[0.0, 1.0, 3.0, 2.0][..], 2.0));
    let mut random = Random(15);
    for _ in 0..200 {
        let curve = random.curve();
        let from = DVec3::new(1.0, -2.0, 0.5);
        let again = curve.integral(from).derivative();
        assert_eq!(curve.integral(from).at(0.0), from);
        for (point, original) in again.points().iter().zip(curve.points()) {
            assert!((*point - *original).length() < 1e-12 * (1.0 + original.length()));
        }
    }
}

#[test]
fn a_polynomial_with_no_control_points_is_zero_throughout() {
    let nothing = Bernstein::<DVec3>::new(Vec::new(), 2.0);
    assert_eq!((nothing.at(0.0), nothing.at(1.5)), (DVec3::ZERO, DVec3::ZERO));
    assert_eq!(nothing.derivative().at(1.0), DVec3::ZERO);
    let (first, second) = nothing.halves();
    assert_eq!((first.at(0.5), second.at(0.5)), (DVec3::ZERO, DVec3::ZERO));
    assert_eq!(nothing.bound(), 0.0);
    assert!(nothing.within(0.0));
}

#[test]
fn within_never_passes_a_curve_that_goes_past_its_limit_and_passes_one_a_little_inside() {
    let mut random = Random(14);
    for _ in 0..1000 {
        let curve = random.curve();
        let largest = sampled_largest(&curve);
        assert!(!curve.within(largest * (1.0 - 1e-9)), "{curve:?} reaches {largest}");
        assert!(curve.within(largest * 1.01), "{curve:?} reaches {largest}");
    }
}

#[test]
fn a_curve_that_is_not_finite_is_never_within_and_has_no_finite_bound() {
    for bad in [f64::NAN, f64::INFINITY] {
        let curve = Bernstein::new(vec![DVec3::ZERO, DVec3::new(bad, 0.0, 0.0), DVec3::ZERO], 1.0);
        assert!(!curve.within(1e300));
        assert_eq!(curve.bound(), f64::INFINITY);
    }
}
