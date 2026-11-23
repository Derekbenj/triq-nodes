//! A wrench shared out among a multirotor's rotors, worked in thrust per rotor, where
//! everything is linear and each rotor makes from nothing to its most.
//!
//! The thrusts asked already, from the throttles, and on top of them the least-squares share of
//! the wrench, B⁺ times it: when those are all in range, they are what the rotors make, and the
//! wrench is made exactly. When they are not, roll and pitch torque come first, yaw torque next,
//! and total thrust gives way last. Clipping each rotor on its own would lose the attitude
//! first, which is the wrong way round. So no thrust with some torque still spins rotors.
//!
//! Two things fall short of the best that could be done. Roll and pitch get as much as fits
//! with no yaw, which can be less than some yaw would leave room for. And only the least-squares
//! share is tried: with more than four rotors, other thrusts make the same wrench, so total
//! thrust can give way although some of those would have made all of it.
use super::Settings;
use crate::Wrench;
use glam::{DMat4, DVec4};

/// How a multirotor's rotors share out a wrench.
#[derive(Debug, Clone, PartialEq)]
pub struct Allocation {
    /// The columns of B⁺ = Bᵀ(BBᵀ)⁻¹, with an entry for each rotor: the thrusts that make one
    /// newton of total thrust, or one newton metre of roll, pitch or yaw torque, and nothing
    /// else.
    collective: Vec<f64>,
    roll: Vec<f64>,
    pitch: Vec<f64>,
    yaw: Vec<f64>,
    /// The most thrust one rotor makes, in newtons.
    most: f64,
}

/// What is asked of a multirotor's rotors, in thrust for each.
struct Demand {
    /// What each is asked already, before the rest is added.
    base: Vec<f64>,
    /// Total thrust to add, shared out as the collective column says.
    thrust: f64,
    /// What each makes of the roll and pitch torque asked.
    roll_pitch: Vec<f64>,
    /// What each makes of the yaw torque asked.
    yaw: Vec<f64>,
}

impl Allocation {
    /// How the rotors of `settings` share out a wrench, or why they cannot make one.
    pub fn new(settings: &Settings) -> Result<Self, String> {
        let kappa = settings.torque_constant / settings.thrust_constant;
        // A rotor's column of B: what a newton of its thrust makes of total thrust, and of roll,
        // pitch and yaw torque. Pushing (0, 0, -t) at (x, y, z) makes r × F = (-y t, x t, 0),
        // and it turns the body with κ t about down, against its spin.
        let columns: Vec<DVec4> = settings
            .rotors
            .iter()
            .map(|rotor| {
                let [x, y, _] = rotor.position;
                DVec4::new(1.0, -y, x, rotor.reaction() * kappa)
            })
            .collect();
        let gram: DMat4 = columns.iter().map(|&c| DMat4::from_cols(c * c.x, c * c.y, c * c.z, c * c.w)).sum();
        // The diagonal of BBᵀ: each row of B's length, squared.
        let squared_lengths = DVec4::new(gram.x_axis.x, gram.y_axis.y, gram.z_axis.z, gram.w_axis.w);
        for (made, squared_length) in
            ["thrust", "roll torque", "pitch torque", "yaw torque"].into_iter().zip(squared_lengths.to_array())
        {
            if squared_length.is_nan() || squared_length <= 0.0 {
                return Err(format!("no rotor makes any {made}"));
            }
        }
        // With each row of B scaled to length 1, BBᵀ has determinant 1 when the rows are at
        // right angles, and 0 when one is made of the others. Short of 1e-6 the shares would be
        // as large as they are meaningless.
        let independence = gram.determinant() / squared_lengths.element_product();
        if independence.is_nan() || independence <= 1e-6 {
            return Err("these rotors cannot make thrust, roll, pitch and yaw torque each on its own".to_owned());
        }
        // Rotor i's row of B⁺ = Bᵀ(BBᵀ)⁻¹ is (BBᵀ)⁻¹ times its column of B, as BBᵀ is symmetric.
        let inverse = gram.inverse();
        let shares: Vec<DVec4> = columns.iter().map(|&column| inverse * column).collect();
        // A rotor that would have to push down, or not at all, for the body to lift without
        // turning cannot: total thrust could never be shared out among the rotors.
        if shares.iter().any(|share| share.x.is_nan() || share.x <= 0.0) {
            return Err("these rotors cannot lift without turning the body".to_owned());
        }
        Ok(Self {
            collective: shares.iter().map(|share| share.x).collect(),
            roll: shares.iter().map(|share| share.y).collect(),
            pitch: shares.iter().map(|share| share.z).collect(),
            yaw: shares.iter().map(|share| share.w).collect(),
            most: settings.thrust_constant * settings.top_speed.powi(2),
        })
    }

    /// The thrust for each rotor that makes `wrench` on top of `base`, which has one for each,
    /// from 0 to the most, or comes as near as the rotors allow. Of the force only the upward
    /// part is made: what is asked along the body's front and right, no rotor can make. A wrench
    /// with any part that is not a number is no wrench.
    pub fn thrusts(&self, base: &[f64], wrench: Option<&Wrench>) -> Vec<f64> {
        let finite = |wrench: &&Wrench| wrench.force.is_finite() && wrench.torque.is_finite();
        let Wrench { force, torque } = wrench.filter(finite).copied().unwrap_or_default();
        let demand = Demand {
            base: base.to_vec(),
            thrust: -force.z,
            roll_pitch: self
                .roll
                .iter()
                .zip(&self.pitch)
                .map(|(roll, pitch)| roll * torque.x + pitch * torque.y)
                .collect(),
            yaw: self.yaw.iter().map(|yaw| yaw * torque.z).collect(),
        };
        share(&demand, &self.collective, self.most)
    }
}

/// The thrusts that meet `demand`, or come as near as rotors that each make up to `most` and
/// take `collective` of each newton of total thrust allow.
fn share(demand: &Demand, collective: &[f64], most: f64) -> Vec<f64> {
    let mix = |roll_pitch: f64, yaw: f64| -> Vec<f64> {
        let parts = demand.base.iter().zip(&demand.roll_pitch).zip(&demand.yaw);
        parts.map(|((base, r), y)| base + roll_pitch * r + yaw * y).collect()
    };
    let fits = |thrusts: &[f64]| room(thrusts, collective, most).is_some();
    // All of the torque asked, if some total thrust fits with it. If none does, as much of the
    // roll and pitch as fits with no yaw, then as much of the yaw as there is room left for.
    let (roll_pitch, yaw) = if fits(&mix(1.0, 1.0)) {
        (1.0, 1.0)
    } else {
        let roll_pitch = largest(|k| fits(&mix(k, 0.0)));
        (roll_pitch, largest(|k| fits(&mix(roll_pitch, k))))
    };
    let thrusts = mix(roll_pitch, yaw);
    // Then the total thrust asked, or as near it as there is room for.
    let (low, high) = room(&thrusts, collective, most).unwrap_or((0.0, 0.0));
    let added = demand.thrust.max(low).min(high);
    // Rounding can leave a thrust a hair out of range.
    thrusts.iter().zip(collective).map(|(thrust, share)| (thrust + added * share).max(0.0).min(most)).collect()
}

/// The range of total thrust `a` for which every `thrust + a · share` is from 0 to `most`, if
/// there is any. Every share is more than 0, as `Allocation::new` sees to.
fn room(thrusts: &[f64], collective: &[f64], most: f64) -> Option<(f64, f64)> {
    let mut room = (f64::NEG_INFINITY, f64::INFINITY);
    for (&thrust, &share) in thrusts.iter().zip(collective) {
        room = (room.0.max(-thrust / share), room.1.min((most - thrust) / share));
    }
    (room.0 <= room.1).then_some(room)
}

/// The largest k from 0 to 1 that `fits`, found by halving. It fits at 0, and if it fits at
/// some k it fits at every smaller one: halfway between thrusts that fit, with their total
/// thrusts halfway too, every rotor is still in range. So there is one end to find.
fn largest(fits: impl Fn(f64) -> bool) -> f64 {
    if fits(1.0) {
        return 1.0;
    }
    let (mut low, mut high) = (0.0, 1.0);
    for _ in 0..60 {
        let middle = (low + high) / 2.0;
        if fits(middle) {
            low = middle;
        } else {
            high = middle;
        }
    }
    low
}
