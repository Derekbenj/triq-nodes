//! TRIAD, the attitude a start takes from two vectors known in the body's axes and the world's,
//! and how it follows their errors: against the turn that made the vectors, and against finite
//! differences of TRIAD itself.
use nalgebra::{Matrix3, Rotation3, Vector3};
use triq_algorithm_estimators::starting::{triad, triad_slopes};

/// Numbers spread evenly over a range, from a seed: SplitMix64.
struct Uniform(u64);

impl Uniform {
    fn next(&mut self, low: f64, high: f64) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        low + (high - low) * (z >> 11) as f64 / (1u64 << 53) as f64
    }

    fn three(&mut self, low: f64, high: f64) -> Vector3<f64> {
        Vector3::new(self.next(low, high), self.next(low, high), self.next(low, high))
    }
}

/// The earth's field at the default origin, about: 21 µT north, 4 east and 46 down.
fn earths() -> Vector3<f64> {
    Vector3::new(21e-6, 4e-6, 46e-6)
}

/// The small turn that takes `from` to `to`, as a turn of the body's axes, R_to = R_from·exp([δθ]×):
/// the skew part of R_fromᵀ·R_to, which is [δθ]× to the first order.
fn turn_between(from: &Matrix3<f64>, to: &Matrix3<f64>) -> Vector3<f64> {
    let skew = (from.transpose() * to - to.transpose() * from) / 2.0;
    Vector3::new(skew[(2, 1)], skew[(0, 2)], skew[(1, 0)])
}

#[test]
fn triad_finds_the_turn_that_made_its_vectors() {
    let mut random = Uniform(1);
    for _ in 0..200 {
        let turn = Rotation3::from_scaled_axis(random.three(-1.5, 1.5)).into_inner();
        let world_force = random.three(-3.0, 3.0) - Vector3::new(0.0, 0.0, 9.81);
        let (body_force, body_field) = (turn.transpose() * world_force, turn.transpose() * earths());
        let found = triad((&body_force, &body_field), (&world_force, &earths())).unwrap();
        assert!((found - turn).amax() < 1e-12, "{found} against {turn}");
    }
}

#[test]
fn the_turn_triad_is_off_by_follows_its_vectors_errors_as_its_slopes_say() {
    // A small error in the body's specific force, in the world's, or in the body's field turns
    // TRIAD's attitude by what its slopes say: to within a hundred-thousandth of the most a step
    // could turn it, the step over the specific force, or over the field's part square to it.
    let mut random = Uniform(2);
    for _ in 0..200 {
        let turn = Rotation3::from_scaled_axis(random.three(-1.5, 1.5)).into_inner();
        let world_force = random.three(-3.0, 3.0) - Vector3::new(0.0, 0.0, 9.81);
        let (body_force, body_field) = (turn.transpose() * world_force, turn.transpose() * earths());
        let (by_force, by_field) = triad_slopes(&body_force, &body_field);
        let square = (body_field - body_force.normalize() * body_field.dot(&body_force.normalize())).norm();
        let close = |found: &Matrix3<f64>, expected: Vector3<f64>, most: f64| {
            (turn_between(&turn, found) - expected).amax() < 1e-5 * most
        };
        for axis in 0..3 {
            let step = Vector3::ith(axis, 1e-7);
            // The body's specific force read high: Δ = −ε_b.
            let found = triad((&(body_force + step), &body_field), (&world_force, &earths())).unwrap();
            assert!(close(&found, by_force * -step, 1e-7 / body_force.norm()), "{axis}");
            // The world's read high: Δ = Rᵀ·ε_w.
            let found = triad((&body_force, &body_field), (&(world_force + step), &earths())).unwrap();
            assert!(close(&found, by_force * turn.transpose() * step, 1e-7 / body_force.norm()), "{axis}");
            // The body's field read high.
            let step = step * 1e-6;
            let found = triad((&body_force, &(body_field + step)), (&world_force, &earths())).unwrap();
            assert!(close(&found, by_field * step, 1e-13 / square), "{axis}");
        }
    }
}
