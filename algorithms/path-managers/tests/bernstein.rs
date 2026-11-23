//! Polynomials in Bernstein form: where they are, and how they change.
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
}
