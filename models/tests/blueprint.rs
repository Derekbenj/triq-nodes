//! What a body is, for whatever moves it, and which bodies cannot be.
use glam::{DMat3, DVec3};
use triq_models::{Blueprint, Freedom, Shape};

/// A 2 kg ball 10 cm across: a solid ball's inertia is 2/5 m r² = 0.008 about every axis.
fn ball() -> Blueprint {
    Blueprint {
        mass: 2.0,
        inertia: DMat3::from_diagonal(DVec3::splat(0.008)),
        shape: Shape::Ball { radius: 0.1 },
        friction: 0.5,
        freedom: Freedom::Free,
        weightless: false,
    }
}

fn rows(rows: [[f64; 3]; 3]) -> DMat3 {
    DMat3::from_cols_array_2d(&rows).transpose()
}

#[test]
fn a_ball_with_mass_and_inertia_is_a_body() {
    assert_eq!(ball().check(), Ok(()));
}

#[test]
fn products_of_inertia_are_allowed_while_every_turn_still_takes_energy() {
    // Leading minors 2, 2·1 − 0.5² = 1.75 and 1.75·1 = 1.75 are all positive.
    let inertia = rows([[2.0, 0.5, 0.0], [0.5, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    assert_eq!(Blueprint { inertia, ..ball() }.check(), Ok(()));
}

#[test]
fn a_mass_of_zero_or_less_is_refused() {
    for mass in [0.0, -3.5, f64::NAN, f64::INFINITY] {
        let reason = Blueprint { mass, ..ball() }.check().expect_err("refused");
        assert!(reason.contains("mass"), "{reason}");
    }
}

#[test]
fn an_inertia_that_is_not_positive_definite_is_refused_though_its_diagonal_is_positive() {
    // Its eigenvalues are 3, -1 and 1: turning about (1, -1, 0) would have negative energy.
    let inertia = rows([[1.0, 2.0, 0.0], [2.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    let reason = Blueprint { inertia, ..ball() }.check().expect_err("refused");
    assert!(reason.contains("inertia"), "{reason}");
    for inertia in
        [DMat3::from_diagonal(DVec3::new(0.08, 0.0, 0.12)), DMat3::from_diagonal(DVec3::new(0.08, 0.08, -0.12))]
    {
        assert!(Blueprint { inertia, ..ball() }.check().is_err(), "{inertia}");
    }
}

#[test]
fn an_inertia_is_refused_when_any_one_of_its_leading_minors_is_not_positive() {
    // Minors 1, 1 − 4 = -3 and 3: only the second says no. Minors -1, 1 and 1: only the first.
    let second = rows([[1.0, 2.0, 0.0], [2.0, 1.0, 0.0], [0.0, 0.0, -1.0]]);
    let first = DMat3::from_diagonal(DVec3::new(-1.0, -1.0, 1.0));
    for inertia in [second, first] {
        let reason = Blueprint { inertia, ..ball() }.check().expect_err("refused");
        assert!(reason.contains("positive definite"), "{inertia}: {reason}");
    }
}

#[test]
fn an_inertia_that_is_not_symmetric_is_refused() {
    let inertia = rows([[1.0, 0.1, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    let reason = Blueprint { inertia, ..ball() }.check().expect_err("refused");
    assert!(reason.contains("symmetric"), "{reason}");
}

#[test]
fn a_shape_with_no_size_is_refused() {
    let shapes = [
        Shape::Ball { radius: 0.0 },
        Shape::Box { half: DVec3::new(0.3, 0.0, 0.1) },
        Shape::Box { half: DVec3::new(0.3, 0.2, -0.1) },
        Shape::Capsule { half_length: 0.5, radius: 0.0 },
        Shape::Capsule { half_length: -0.5, radius: 0.1 },
    ];
    for shape in shapes {
        assert!(Blueprint { shape, ..ball() }.check().is_err(), "{shape:?}");
    }
    let capsule = Shape::Capsule { half_length: 0.5, radius: 0.1 };
    assert_eq!(Blueprint { shape: capsule, ..ball() }.check(), Ok(()));
}

#[test]
fn negative_friction_is_refused_and_none_is_allowed() {
    assert!(Blueprint { friction: -0.1, ..ball() }.check().is_err());
    assert_eq!(Blueprint { friction: 0.0, ..ball() }.check(), Ok(()));
}
