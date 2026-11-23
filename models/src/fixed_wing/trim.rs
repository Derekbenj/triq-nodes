//! What holds a fixed wing in straight and level flight at an airspeed, in still air.
//!
//! Straight and level, it neither turns nor speeds up: what the air and its propeller push it
//! with, and its weight, leave no force and no moment over. That is six equations, in the
//! angle of attack, the bank, the three surfaces and the throttle, with no sideslip: the
//! propeller's torque rolls it, so the aileron and rudder answer that, and the bank carries the
//! side force they make. They are solved by Newton's method on the model itself.
use super::aerodynamics::{Deflections, lift_coefficient};
use super::{Command, Settings, State, aimed, blueprint, pushed};
use crate::{Motion, positive};
use glam::{DQuat, DVec3};

/// Metres a second squared, down: the gravity a trim holds the aircraft up against.
pub const GRAVITY: f64 = 9.81;

/// How far Newton's method goes before it gives up.
const ITERATIONS: usize = 50;
/// Newtons and newton metres: what may be left over in a trim.
const BALANCED: f64 = 1e-10;
/// The change in each unknown with which its effect is measured, by central differences.
const NUDGE: f64 = 1e-6;

/// What holds a fixed wing in straight and level flight.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Trim {
    /// Radians.
    pub angle_of_attack: f64,
    /// Radians, rolled to the right. It flies with no sideslip.
    pub bank: f64,
    pub command: Command,
    /// Its surfaces where `command` holds them.
    pub state: State,
    /// Flying at the airspeed, from the world's origin, level and with its nose to the north.
    pub motion: Motion,
}

/// What holds a fixed wing with `settings` straight and level at `airspeed`, in metres a second,
/// or why nothing does.
pub fn trim(settings: &Settings, airspeed: f64) -> Result<Trim, String> {
    blueprint(settings)?;
    positive("airspeed", airspeed)?;
    let cannot =
        |why: &str| format!("a fixed wing with these settings cannot fly straight and level at {airspeed} m/s: {why}");
    let nothing_balances = || cannot("no angle of attack, surfaces and throttle balance it");
    // The unknowns are the angle of attack, the bank, the aileron, elevator and rudder, and the
    // throttle. They start level, centred and at full throttle, where its propeller pushes at
    // any speed it can hold: at less, it may make nothing, and nothing would tell the throttle
    // which way to go.
    let mut unknowns = [0.0, 0.0, 0.0, 0.0, 0.0, 1.0];
    let mut left = unbalanced(settings, airspeed, &unknowns);
    for _ in 0..ITERATIONS {
        if left.iter().all(|over| over.abs() < BALANCED) {
            return trimmed(settings, airspeed, unknowns).map_err(|why| cannot(&why));
        }
        let step =
            solve(jacobian(settings, airspeed, &unknowns), left.map(|over| -over)).ok_or_else(nothing_balances)?;
        // Halved until it leaves less over, so that a step too far comes back.
        let mut scale = 1.0;
        loop {
            let tried: [f64; 6] = std::array::from_fn(|index| unknowns[index] + scale * step[index]);
            let tried_left = unbalanced(settings, airspeed, &tried);
            if squared(&tried_left) < squared(&left) {
                (unknowns, left) = (tried, tried_left);
                break;
            }
            scale /= 2.0;
            if scale < 1e-6 {
                return Err(nothing_balances());
            }
        }
    }
    Err(nothing_balances())
}

/// The trim at `unknowns`, which balance it, or why it is no flight to hold.
fn trimmed(settings: &Settings, airspeed: f64, unknowns: [f64; 6]) -> Result<Trim, String> {
    let [angle_of_attack, bank, aileron, elevator, rudder, throttle] = unknowns;
    // Past the most lift, more angle of attack is less lift: that is a stall, not a flight, though
    // its propeller may hold it up there.
    let (below, above) = (angle_of_attack - NUDGE, angle_of_attack + NUDGE);
    if lift_coefficient(settings, above) <= lift_coefficient(settings, below) {
        return Err(format!("its wing would be stalled, at an angle of attack of {angle_of_attack:.3} rad"));
    }
    for (name, surface) in [("aileron", aileron), ("elevator", elevator), ("rudder", rudder)] {
        if surface.abs() > 1.0 {
            return Err(format!("it would need {name} {surface:.3}, and a surface goes from -1 to 1"));
        }
    }
    if !(0.0..=1.0).contains(&throttle) {
        return Err(format!("it would need throttle {throttle:.3}, and a throttle goes from 0 to 1"));
    }
    let command = Command { aileron, elevator, rudder, throttle };
    let state = State { surfaces: aimed(settings, &command) };
    let (motion, ..) = flying(settings, airspeed, &unknowns);
    let force = pushed(settings, &motion, &state.surfaces, throttle).force;
    Ok(Trim {
        angle_of_attack,
        bank,
        command,
        state,
        motion: Motion { specific_force: force / settings.mass, ..motion },
    })
}

/// Flying level at `airspeed` with its nose to the north and no sideslip, at the angle of attack
/// and bank of `unknowns`, its surfaces where the commands in it put them, and its throttle.
fn flying(settings: &Settings, airspeed: f64, unknowns: &[f64; 6]) -> (Motion, Deflections, f64) {
    let [alpha, bank, aileron, elevator, rudder, throttle] = *unknowns;
    // With no sideslip the air is along its front and down, at α: (cos α, 0, sin α). Pitched up
    // by θ and rolled by φ, that is level when tan θ = tan α cos φ.
    let pitch = (alpha.sin() * bank.cos()).atan2(alpha.cos());
    let attitude = DQuat::from_rotation_y(pitch) * DQuat::from_rotation_x(bank);
    let velocity = attitude * (airspeed * DVec3::new(alpha.cos(), 0.0, alpha.sin()));
    // Not held to their range here, so that a trim that would need more says how much more.
    let surfaces = Deflections {
        aileron: aileron * settings.max_aileron,
        elevator: elevator * settings.max_elevator,
        rudder: rudder * settings.max_rudder,
    };
    (Motion { velocity, attitude, ..Motion::default() }, surfaces, throttle)
}

/// What is left over flying as `unknowns` say: the force with its weight, and the moment, along
/// and about its own axes.
fn unbalanced(settings: &Settings, airspeed: f64, unknowns: &[f64; 6]) -> [f64; 6] {
    let (motion, surfaces, throttle) = flying(settings, airspeed, unknowns);
    let made = pushed(settings, &motion, &surfaces, throttle);
    let force = made.force + motion.attitude.inverse() * DVec3::new(0.0, 0.0, settings.mass * GRAVITY);
    [force.x, force.y, force.z, made.torque.x, made.torque.y, made.torque.z]
}

/// How what is left over changes with each unknown: a column for each, by central differences.
fn jacobian(settings: &Settings, airspeed: f64, at: &[f64; 6]) -> [[f64; 6]; 6] {
    let mut rows = [[0.0; 6]; 6];
    for column in 0..6 {
        let (mut ahead, mut behind) = (*at, *at);
        ahead[column] += NUDGE;
        behind[column] -= NUDGE;
        let (ahead, behind) = (unbalanced(settings, airspeed, &ahead), unbalanced(settings, airspeed, &behind));
        for (row, values) in rows.iter_mut().enumerate() {
            values[column] = (ahead[row] - behind[row]) / (2.0 * NUDGE);
        }
    }
    rows
}

/// The sum of the squares: how much is left over, whatever its units. Not a number if any part
/// is not.
fn squared(left: &[f64; 6]) -> f64 {
    left.iter().map(|over| over * over).sum()
}

/// x with a x = b, by Gaussian elimination with the largest pivot in each column; `None` if `a`
/// is singular, or not all numbers.
fn solve(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for column in 0..6 {
        let pivot = (column..6).max_by(|&i, &j| a[i][column].abs().total_cmp(&a[j][column].abs()))?;
        if !a[pivot][column].is_normal() {
            return None;
        }
        a.swap(column, pivot);
        b.swap(column, pivot);
        let (pivot_row, pivot_value) = (a[column], b[column]);
        for row in column + 1..6 {
            let factor = a[row][column] / pivot_row[column];
            for (value, above) in a[row].iter_mut().zip(pivot_row).skip(column) {
                *value -= factor * above;
            }
            b[row] -= factor * pivot_value;
        }
    }
    let mut x = [0.0; 6];
    for row in (0..6).rev() {
        let known: f64 = (row + 1..6).map(|k| a[row][k] * x[k]).sum();
        x[row] = (b[row] - known) / a[row][row];
    }
    Some(x)
}
