//! Polynomials in Bernstein form: where they are, and how they change with time.
//!
//! A polynomial of degree n over a time T, a fraction u = t/T of the way through, is
//! `Σ bᵢ C(n, i) uⁱ (1 - u)ⁿ⁻ⁱ` for its n + 1 control points bᵢ. It starts at b₀ and ends at bₙ, and
//! a curve that starts or ends with some of its rates is written down by its first or last
//! control points, as the legs and brakes here are.
use glam::DVec3;
use std::ops::{Add, Mul, Sub};

/// What a polynomial's values may be: a number, or a vector of three. The default is zero.
pub trait Value: Copy + Default + Add<Output = Self> + Sub<Output = Self> + Mul<f64, Output = Self> {
    /// How far from zero it is: the size of a number, the length of a vector.
    fn size(self) -> f64;
}

impl Value for f64 {
    fn size(self) -> f64 {
        self.abs()
    }
}

impl Value for DVec3 {
    fn size(self) -> f64 {
        self.length()
    }
}

/// A polynomial over a time, from its control points.
#[derive(Debug, Clone, PartialEq)]
pub struct Bernstein<V> {
    points: Vec<V>,
    duration: f64,
}

impl<V: Value> Bernstein<V> {
    /// The polynomial whose control points are `points`, over `duration` seconds. With no points
    /// at all it is zero throughout.
    pub fn new(points: Vec<V>, duration: f64) -> Self {
        let points = if points.is_empty() { vec![V::default()] } else { points };
        Self { points, duration }
    }

    /// Its control points, from the first, where it starts, to the last, where it ends.
    pub fn points(&self) -> &[V] {
        &self.points
    }

    /// The seconds it lasts.
    pub fn duration(&self) -> f64 {
        self.duration
    }

    /// Its value `time` seconds in, by de Casteljau's construction: the control points are
    /// blended pairwise, a fraction `time / duration` of the way, until one is left.
    pub fn at(&self, time: f64) -> V {
        let along = time / self.duration;
        let mut work = self.points.clone();
        for width in (1..work.len()).rev() {
            for i in 0..width {
                work[i] = work[i] * (1.0 - along) + work[i + 1] * along;
            }
        }
        work[0]
    }

    /// How fast it changes with time: of one degree less, its control points the degree times
    /// the differences of these, over the duration. A constant's is zero.
    pub fn derivative(&self) -> Self {
        let degree = self.points.len() - 1;
        let points = match degree {
            0 => vec![V::default()],
            _ => self.points.windows(2).map(|pair| (pair[1] - pair[0]) * (degree as f64 / self.duration)).collect(),
        };
        Self { points, duration: self.duration }
    }

    /// What it is the rate of change of, starting at `start`: of one degree more, each control point
    /// the last plus this one's times the duration over the new degree, so that its derivative is
    /// this again.
    pub fn integral(&self, start: V) -> Self {
        let step = self.duration / self.points.len() as f64;
        let mut points = vec![start];
        for point in &self.points {
            let last = points[points.len() - 1];
            points.push(last + *point * step);
        }
        Self { points, duration: self.duration }
    }
}
