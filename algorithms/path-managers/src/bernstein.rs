//! Polynomials in Bernstein form: where they are, how they change with time, and bounds on
//! them that hold over their whole time, not only where they were sampled.
//!
//! A polynomial of degree n over a time T, a fraction u = t/T of the way through, is
//! `Σ bᵢ C(n, i) uⁱ (1 - u)ⁿ⁻ⁱ` for its n + 1 control points bᵢ. It starts at b₀ and ends at bₙ,
//! and stays inside their convex hull, so it is never larger than the largest of them.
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

/// How many times a polynomial is halved, at most, to prove a limit or to tighten a bound: into
/// 1024 pieces, 2047 looked at, so that either always ends soon. Every halving brings the hulls
/// about four times closer to the curve.
const DEPTH: usize = 10;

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

    /// Its first half and its second, each of the same degree over half the time: the first
    /// and the last points of each round of de Casteljau's construction at halfway.
    pub fn halves(&self) -> (Self, Self) {
        let last = self.points.len() - 1;
        let mut work = self.points.clone();
        let (mut first, mut second) = (vec![work[0]], vec![work[last]]);
        for round in 1..=last {
            for i in 0..=last - round {
                work[i] = (work[i] + work[i + 1]) * 0.5;
            }
            first.push(work[0]);
            second.push(work[last - round]);
        }
        second.reverse();
        let duration = self.duration / 2.0;
        (Self { points: first, duration }, Self { points: second, duration })
    }

    /// No less than the largest size it reaches over its whole time: the largest control point of
    /// its pieces after ten halvings. Each piece is no larger than its largest control point, and
    /// halving makes the pieces' hulls hug it more closely; it never loosens them, as each half's
    /// control points are averages of the whole's. So a bound is never more than a limit that
    /// [`Bernstein::within`] proved. Infinite if any control point is not finite.
    pub fn bound(&self) -> f64 {
        bound(self, DEPTH)
    }

    /// Whether it is never larger than `limit` over its whole time, proven by halving it until
    /// every piece's control points are within the limit. A breach shows when a piece's end,
    /// which is on the curve, is past the limit. What cannot be proven within the pieces allowed
    /// is not within, and neither is a polynomial that is not finite.
    pub fn within(&self, limit: f64) -> bool {
        within(self, limit, DEPTH)
    }

    fn largest_point(&self) -> f64 {
        self.points.iter().map(|point| point.size()).fold(0.0, f64::max)
    }

    fn is_finite(&self) -> bool {
        self.points.iter().all(|point| point.size().is_finite())
    }
}

fn bound<V: Value>(curve: &Bernstein<V>, depth: usize) -> f64 {
    if !curve.is_finite() {
        return f64::INFINITY;
    }
    if depth == 0 {
        return curve.largest_point();
    }
    let (first, second) = curve.halves();
    bound(&first, depth - 1).max(bound(&second, depth - 1))
}

fn within<V: Value>(curve: &Bernstein<V>, limit: f64, depth: usize) -> bool {
    if !curve.is_finite() {
        return false;
    }
    if curve.largest_point() <= limit {
        return true;
    }
    let ends = [curve.points[0], curve.points[curve.points.len() - 1]];
    if depth == 0 || ends.iter().any(|end| end.size() > limit) {
        return false;
    }
    let (first, second) = curve.halves();
    within(&first, limit, depth - 1) && within(&second, limit, depth - 1)
}
