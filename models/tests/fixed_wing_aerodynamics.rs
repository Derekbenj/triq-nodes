//! What the air does to a fixed wing, worked by hand from the book's equations and the
//! Anaconda's numbers: ρ = 1.2682 kg/m³, S = 0.52 m², b = 2.08 m, c = 0.235 m.
use glam::DVec3;
use std::f64::consts::{FRAC_PI_2, PI};
use triq_models::Wrench;
use triq_models::fixed_wing::aerodynamics::{self, Flow, drag_coefficient, lift_coefficient, pitch_coefficient};
use triq_models::fixed_wing::{Deflections, Settings};

const CENTRED: Deflections = Deflections { aileron: 0.0, elevator: 0.0, rudder: 0.0 };

fn pushed(air: DVec3, rates: DVec3, surfaces: Deflections) -> Wrench {
    aerodynamics::wrench(&Settings::default(), air, rates, &surfaces)
}

/// What the rates alone add.
fn from_rates(air: DVec3, rates: DVec3) -> Wrench {
    let (with, without) = (pushed(air, rates, CENTRED), pushed(air, DVec3::ZERO, CENTRED));
    Wrench { force: with.force - without.force, torque: with.torque - without.torque }
}

/// What the surfaces alone add.
fn from_surfaces(air: DVec3, surfaces: Deflections) -> Wrench {
    let (with, without) = (pushed(air, DVec3::ZERO, surfaces), pushed(air, DVec3::ZERO, CENTRED));
    Wrench { force: with.force - without.force, torque: with.torque - without.torque }
}

/// ½ ρ V² S: what a coefficient of 1 makes at `speed`.
fn per_coefficient(speed: f64) -> f64 {
    0.5 * 1.2682 * speed * speed * 0.52
}

fn close(got: DVec3, expected: DVec3, tolerance: f64) -> bool {
    (got - expected).length() <= tolerance
}

/// The book's blending function σ(α), eq. 4.10, as the book writes it, but with a stall angle of
/// its own on each side, α₊ and α₋, where the book has α₀ and −α₀: 0 well between them, 1 well past
/// either.
fn sigma(settings: &Settings, alpha: f64) -> f64 {
    let (m, above, below) = (settings.stall_sharpness, settings.stall_angle, settings.negative_stall_angle);
    let (first, second) = ((-m * (alpha - above)).exp(), (m * (alpha - below)).exp());
    (1.0 + first + second) / ((1.0 + first) * (1.0 + second))
}

#[test]
fn level_at_20_m_s_the_lift_and_drag_are_the_books_from_the_yaml() {
    // ½ ρ V² S = ½ · 1.2682 · 20² · 0.52 = 131.8928 N. Lift: · C_L0 = 0.506 is 66.7378 N.
    // AR = b² / S = 8.32, so C_D = C_Dp + C_L0² / (π e AR) = 0.043 + 0.256036 / 23.5242 = 0.053884,
    // and drag is 7.1069 N. The pitching moment is ½ ρ V² S c C_m0 = 131.8928 · 0.235 · 0.135
    // = 4.1843 N m. At α = 0 the stall blend takes e^(−M α₊) + e^(M α₋) = 1.5 · 10⁻⁸ of the lift away.
    let pressure: f64 = 0.5 * 1.2682 * 400.0 * 0.52;
    assert!((pressure - 131.8928).abs() < 1e-9);
    let (lift, drag) = (pressure * 0.506, pressure * (0.043 + 0.506 * 0.506 / (PI * 0.9 * 2.08 * 2.08 / 0.52)));
    assert!((lift - 66.7378).abs() < 1e-4 && (drag - 7.1069).abs() < 1e-4, "{lift} {drag}");
    let made = pushed(DVec3::new(20.0, 0.0, 0.0), DVec3::ZERO, CENTRED);
    // Along the body's axes at α = 0, drag is against its front and lift up, against its down.
    assert!(close(made.force, DVec3::new(-drag, 0.0, -lift), 1e-6 * lift), "{}", made.force);
    assert!(close(made.torque, DVec3::new(0.0, pressure * 0.235 * 0.135, 0.0), 1e-9), "{}", made.torque);
}

#[test]
fn lift_is_square_to_the_air_and_upward_and_drag_is_against_it() {
    // At α = 0.05 the air comes from ahead and below. Whatever axes the force is worked in,
    // along the air's way it is −D, and square to it, toward the body's up, it is L.
    let settings = Settings::default();
    for alpha in [0.05_f64, -0.05, 0.12] {
        let air = 20.0 * DVec3::new(alpha.cos(), 0.0, alpha.sin());
        let made = pushed(air, DVec3::ZERO, CENTRED);
        let lift = per_coefficient(20.0) * lift_coefficient(&settings, alpha);
        let drag = per_coefficient(20.0) * drag_coefficient(&settings, alpha);
        let (along, up) = (air.normalize(), DVec3::new(alpha.sin(), 0.0, -alpha.cos()));
        assert!((made.force.dot(along) + drag).abs() < 1e-9, "α {alpha}: {} against −{drag}", made.force.dot(along));
        assert!((made.force.dot(up) - lift).abs() < 1e-9, "α {alpha}: {} against {lift}", made.force.dot(up));
        assert_eq!(made.force.y, 0.0);
    }
}

#[test]
fn the_coefficients_are_the_books_blended_by_its_sigma() {
    // Lift, eq. 4.9: (1 − σ)(C_L0 + C_Lα α) + σ 2 sign(α) sin²α cos α. Drag and the pitching moment
    // are blended by the same σ toward a flat plate's drag, 2 |sin α|³, and toward C_m0 + C_mα sin α.
    let settings = Settings::default();
    let aspect = 2.08 * 2.08 / 0.52;
    for step in -314..=314 {
        let alpha = step as f64 * 0.01;
        let s = sigma(&settings, alpha);
        let linear = 0.506 + 5.61 * alpha;
        let plate = 2.0 * alpha.signum() * alpha.sin().powi(2) * alpha.cos();
        let lift = (1.0 - s) * linear + s * plate;
        let drag = 0.043 + (1.0 - s) * linear * linear / (PI * 0.9 * aspect) + s * 2.0 * alpha.sin().abs().powi(3);
        let pitch = 0.135 - 2.74 * ((1.0 - s) * alpha + s * alpha.sin());
        for (name, got, expected) in [
            ("lift", lift_coefficient(&settings, alpha), lift),
            ("drag", drag_coefficient(&settings, alpha), drag),
            ("pitch", pitch_coefficient(&settings, alpha), pitch),
        ] {
            assert!(
                (got - expected).abs() < 1e-12 * expected.abs().max(1.0),
                "{name} at α {alpha}: {got} against {expected}"
            );
        }
    }
}

#[test]
fn lift_stops_growing_short_of_the_stall_angle_and_falls_to_a_flat_plates() {
    let settings = Settings::default();
    let (mut most, mut at) = (f64::NEG_INFINITY, 0.0);
    for step in 0..=6000 {
        let alpha = step as f64 * 1e-4;
        let lift = lift_coefficient(&settings, alpha);
        if lift > most {
            (most, at) = (lift, alpha);
        }
    }
    // The defaults put the most lift at 1.29, near 8.5°, short of the stall angle of 0.18 rad.
    assert!((most - 1.29).abs() < 0.01 && at < settings.stall_angle && at > 0.14, "{most} at {at}");
    // A tenth of a radian past the stall angle the wing is a flat plate, 2 sin²α cos α, and has
    // less than an eighth of the most lift left.
    let past = settings.stall_angle + 0.1;
    let lift = lift_coefficient(&settings, past);
    assert!((lift - 2.0 * past.sin().powi(2) * past.cos()).abs() < 1e-3 && lift < most / 8.0, "{lift}");
    // Well past it, either way, the wing is the plate to the last digit, signed with α.
    let plate = |alpha: f64| 2.0 * alpha.sin() * alpha.sin().abs() * alpha.cos();
    assert!((lift_coefficient(&settings, 0.5) - plate(0.5)).abs() < 1e-12);
    assert!((lift_coefficient(&settings, -0.7) - plate(-0.7)).abs() < 1e-12);
}

#[test]
fn a_cambered_wing_holds_on_further_below_its_angle_of_no_lift_than_the_books_blend_would_let_it() {
    // Its lift is nothing at α = −C_L0 / C_Lα = −0.0902 rad, −5.17°. The book's blend, symmetric
    // about α = 0, would stall it 4° below that. With its own negative stall angle of −0.30 rad it
    // goes on to its least lift, about −0.97, near −15.7°: 10.5° below its angle of no lift, and less
    // lift upside down than the 1.29 it makes the right way up.
    let settings = Settings::default();
    assert_eq!(settings.negative_stall_angle, -0.30);
    let (mut least, mut at) = (f64::INFINITY, 0.0);
    for step in 0..=6000 {
        let alpha = -(step as f64) * 1e-4;
        let lift = lift_coefficient(&settings, alpha);
        if lift < least {
            (least, at) = (lift, alpha);
        }
    }
    assert!((least + 0.97).abs() < 0.01, "{least} at {at}");
    assert!(at > settings.negative_stall_angle && (at.to_degrees() + 15.7).abs() < 0.2, "{least} at {at}");
    // A tenth of a radian past it, the wing is a flat plate.
    let past: f64 = settings.negative_stall_angle - 0.1;
    let plate = 2.0 * past.sin() * past.sin().abs() * past.cos();
    assert!((lift_coefficient(&settings, past) - plate).abs() < 1e-3, "{}", lift_coefficient(&settings, past));
}

#[test]
fn well_short_of_the_stall_the_coefficients_are_the_books_linear_ones() {
    // Within 0.08 rad of level the stall angle is 0.1 rad or more away, and the blend takes
    // e^(−M 0.1) = 4.5 · 10⁻⁵ of the way to the plate at most.
    let settings = Settings::default();
    let aspect = 2.08 * 2.08 / 0.52;
    for step in -80..=80 {
        let alpha = step as f64 * 1e-3;
        let linear = 0.506 + 5.61 * alpha;
        let drag = 0.043 + linear * linear / (PI * 0.9 * aspect);
        assert!((lift_coefficient(&settings, alpha) - linear).abs() < 1e-4, "α {alpha}");
        assert!((drag_coefficient(&settings, alpha) - drag).abs() < 1e-5, "α {alpha}");
        assert!((pitch_coefficient(&settings, alpha) - (0.135 - 2.74 * alpha)).abs() < 1e-4, "α {alpha}");
    }
    assert!((lift_coefficient(&settings, 0.0) - 0.506).abs() < 1e-7);
}

#[test]
fn twice_as_fast_its_wrench_is_four_times_as_much_and_the_rates_add_twice_as_much() {
    // Coefficients go with ½ ρ V²; a rate's with ½ ρ V² b / (2V), so with V.
    let air = DVec3::new(18.0, 1.5, 1.2);
    let surfaces = Deflections { aileron: 0.1, elevator: -0.05, rudder: 0.08 };
    let (slow, fast) = (pushed(air, DVec3::ZERO, surfaces), pushed(2.0 * air, DVec3::ZERO, surfaces));
    assert!(close(fast.force, 4.0 * slow.force, 1e-9) && close(fast.torque, 4.0 * slow.torque, 1e-9), "{fast:?}");
    let rates = DVec3::new(0.4, -0.3, 0.2);
    let (slow, fast) = (from_rates(air, rates), from_rates(2.0 * air, rates));
    assert!(close(fast.force, 2.0 * slow.force, 1e-9) && close(fast.torque, 2.0 * slow.torque, 1e-9), "{fast:?}");
    assert!(slow.torque.length() > 1.0, "the rates add something: {slow:?}");
}

#[test]
fn a_sideslip_pushes_it_back_rolls_it_away_and_turns_its_nose_into_the_air() {
    // Going 20 m/s with β = 0.1 rad, its own right a little ahead: the air comes from the right.
    // C_Yβ = −0.98 pushes it left, C_lβ = −0.13 rolls it left, away from the air, and
    // C_nβ = 0.1301 turns its nose right, into it. The pitching moment is that of the air in its
    // plane of symmetry, which goes at 20 cos β.
    let beta: f64 = 0.1;
    let air = 20.0 * DVec3::new(beta.cos(), beta.sin(), 0.0);
    let made = pushed(air, DVec3::ZERO, CENTRED);
    let pressure = per_coefficient(20.0);
    let in_plane = per_coefficient(20.0 * beta.cos());
    assert!((made.force.y - pressure * -0.98 * beta).abs() < 1e-9, "{}", made.force);
    let expected =
        DVec3::new(pressure * 2.08 * -0.13 * beta, in_plane * 0.235 * 0.135, pressure * 2.08 * 0.1301 * beta);
    assert!(close(made.torque, expected, 1e-9), "{} against {expected}", made.torque);
    assert!(made.force.y < 0.0 && made.torque.x < 0.0 && made.torque.z > 0.0);
}

#[test]
fn with_sideslip_lift_drag_and_the_pitching_moment_are_those_of_the_air_in_the_plane_of_symmetry() {
    // The air along the span slides past the wing's sections and presses on none of them: its
    // lift, drag and pitching moment are made by the air in its plane of symmetry, (u, 0, w), at
    // the angle of attack α and the speed √(u² + w²) = V cos β. That is the book's ½ρV²S times
    // cos²β, and its pitch rate is made dimensionless by V cos β. At β = 0.3 that is 8.7% less.
    let settings = Settings::default();
    let (speed, alpha, beta): (f64, f64, f64) = (20.0, 0.05, 0.3);
    let air = speed * DVec3::new(alpha.cos() * beta.cos(), beta.sin(), alpha.sin() * beta.cos());
    let in_plane = per_coefficient(speed * beta.cos());
    assert!((in_plane / per_coefficient(speed) - 0.3_f64.cos().powi(2)).abs() < 1e-15);
    let made = pushed(air, DVec3::ZERO, CENTRED);
    let (along, up) = (DVec3::new(alpha.cos(), 0.0, alpha.sin()), DVec3::new(alpha.sin(), 0.0, -alpha.cos()));
    let (lift, drag) = (in_plane * lift_coefficient(&settings, alpha), in_plane * drag_coefficient(&settings, alpha));
    assert!((made.force.dot(up) - lift).abs() < 1e-9, "{} against {lift}", made.force.dot(up));
    assert!((made.force.dot(along) + drag).abs() < 1e-9, "{} against −{drag}", made.force.dot(along));
    let pitch = in_plane * 0.235 * pitch_coefficient(&settings, alpha);
    assert!((made.torque.y - pitch).abs() < 1e-9, "{} against {pitch}", made.torque.y);
    // Pitching at 0.5 rad/s adds C_mq c q / (2 V cos β) of that; rolling at 0.5 rad/s adds
    // C_lp b p / (2V) of the whole ½ρV²S b, as the lateral terms go with all of the air.
    let made = from_rates(air, DVec3::new(0.0, 0.5, 0.0));
    let pitched = in_plane * 0.235 * -38.21 * 0.235 * 0.5 / (2.0 * speed * beta.cos());
    assert!((made.torque.y - pitched).abs() < 1e-9, "{} against {pitched}", made.torque.y);
    let made = from_rates(air, DVec3::new(0.5, 0.0, 0.0));
    let rolled = per_coefficient(speed) * 2.08 * -0.51 * 2.08 * 0.5 / (2.0 * speed);
    assert!((made.torque.x - rolled).abs() < 1e-9, "{} against {rolled}", made.torque.x);
}

#[test]
fn moving_sideways_its_wrench_does_not_jump_however_little_air_comes_along_its_plane_of_symmetry() {
    // Going 10 m/s along its own right, u = w = 0 and α has no value: a hair of air ahead, behind,
    // above or below gives α = 0, π, π/2 or −π/2. What α makes goes with u² + w², and is nothing.
    let surfaces = Deflections { aileron: 0.1, elevator: 0.2, rudder: -0.1 };
    let rates = DVec3::new(0.3, -0.4, 0.2);
    let exactly = pushed(DVec3::new(0.0, 10.0, 0.0), rates, surfaces);
    for hair in [DVec3::X, -DVec3::X, DVec3::Z, -DVec3::Z].map(|way| 1e-9 * way) {
        let made = pushed(DVec3::new(0.0, 10.0, 0.0) + hair, rates, surfaces);
        assert!(close(made.force, exactly.force, 1e-6) && close(made.torque, exactly.torque, 1e-6), "{hair}: {made:?}");
    }
    // Straight sideways and turning not at all, with its surfaces centred, it is pushed back by
    // C_Yβ β, rolled by C_lβ β and turned by C_nβ β at β = π/2, and nothing else.
    let made = pushed(DVec3::new(0.0, 10.0, 0.0), DVec3::ZERO, CENTRED);
    let (pressure, beta) = (per_coefficient(10.0), FRAC_PI_2);
    assert!(close(made.force, DVec3::new(0.0, pressure * -0.98 * beta, 0.0), 1e-9), "{}", made.force);
    let expected = DVec3::new(pressure * 2.08 * -0.13 * beta, 0.0, pressure * 2.08 * 0.1301 * beta);
    assert!(close(made.torque, expected, 1e-9), "{} against {expected}", made.torque);
}

#[test]
fn each_rate_adds_what_its_coefficients_say_and_damps_its_own_turn() {
    // A rate's coefficient is the rate times half a length over V: ½ ρ V² S · C · b p / (2V).
    let (speed, air) = (20.0, DVec3::new(20.0, 0.0, 0.0));
    let pressure = per_coefficient(speed);
    let (half_span, half_chord) = (2.08 / 2.0 / speed, 0.235 / 2.0 / speed);
    // Rolling right at 0.5 rad/s: C_lp = −0.51 rolls it back, C_np = −0.0364 yaws it left.
    let made = from_rates(air, DVec3::new(0.5, 0.0, 0.0));
    let expected =
        DVec3::new(pressure * 2.08 * -0.51 * 0.5 * half_span, 0.0, pressure * 2.08 * -0.0364 * 0.5 * half_span);
    assert!(close(made.torque, expected, 1e-12) && made.torque.x < 0.0, "{}", made.torque);
    assert!(made.force.length() < 1e-12, "{}", made.force);
    // Pitching up at 0.5 rad/s: C_mq = −38.21 pitches it back, and C_Lq = 7.95 adds lift.
    let made = from_rates(air, DVec3::new(0.0, 0.5, 0.0));
    let pitch = pressure * 0.235 * -38.21 * 0.5 * half_chord;
    assert!(close(made.torque, DVec3::new(0.0, pitch, 0.0), 1e-12) && pitch < 0.0, "{}", made.torque);
    assert!(close(made.force, DVec3::new(0.0, 0.0, -pressure * 7.95 * 0.5 * half_chord), 1e-12), "{}", made.force);
    // Yawing right at 0.5 rad/s: C_nr = −0.1541 yaws it back, and C_lr = 0.25 rolls it right.
    let made = from_rates(air, DVec3::new(0.0, 0.0, 0.5));
    let expected =
        DVec3::new(pressure * 2.08 * 0.25 * 0.5 * half_span, 0.0, pressure * 2.08 * -0.1541 * 0.5 * half_span);
    assert!(close(made.torque, expected, 1e-12) && made.torque.z < 0.0, "{}", made.torque);
}

#[test]
fn the_terms_the_anaconda_has_at_zero_each_enter_where_their_coefficient_says() {
    // C_Y0, C_l0 and C_n0, C_Dq, C_Yp and C_Yr are all 0 for the Anaconda. Given each a value, level
    // at 20 m/s: ½ρV²S = 131.8928 N, and a rate's term is its coefficient times b p / 2V.
    let mut settings = Settings::default();
    settings.side.zero = 0.01;
    settings.roll.zero = 0.02;
    settings.yaw.zero = -0.03;
    settings.drag.pitch_rate = 0.4;
    settings.side.roll_rate = 0.05;
    settings.side.yaw_rate = 0.07;
    let air = DVec3::new(20.0, 0.0, 0.0);
    let made = |rates: DVec3| aerodynamics::wrench(&settings, air, rates, &CENTRED);
    let still = made(DVec3::ZERO);
    let pressure = per_coefficient(20.0);
    assert!((still.force.y - pressure * 0.01).abs() < 1e-12, "{}", still.force);
    let expected = DVec3::new(pressure * 2.08 * 0.02, pressure * 0.235 * 0.135, pressure * 2.08 * -0.03);
    assert!(close(still.torque, expected, 1e-12), "{} against {expected}", still.torque);
    // Rolling and yawing at 0.5 rad/s push it sideways; pitching at 0.5 rad/s adds drag, which at
    // α = 0 is against its front.
    let (half_span, half_chord) = (2.08 * 0.5 / 40.0, 0.235 * 0.5 / 40.0);
    let rolled = made(DVec3::new(0.5, 0.0, 0.0)).force - still.force;
    let yawed = made(DVec3::new(0.0, 0.0, 0.5)).force - still.force;
    assert!(close(rolled, DVec3::new(0.0, pressure * 0.05 * half_span, 0.0), 1e-12), "{rolled}");
    assert!(close(yawed, DVec3::new(0.0, pressure * 0.07 * half_span, 0.0), 1e-12), "{yawed}");
    let pitched = made(DVec3::new(0.0, 0.5, 0.0)).force - still.force;
    let expected = DVec3::new(-pressure * 0.4 * half_chord, 0.0, -pressure * 7.95 * half_chord);
    assert!(close(pitched, expected, 1e-12), "{pitched} against {expected}");
}

#[test]
fn each_surface_turns_the_aircraft_the_way_the_wire_says() {
    // Positive aileron rolls right, positive elevator pitches the nose down, and positive rudder
    // turns the nose left, each by its coefficient times its deflection in radians.
    let air = DVec3::new(20.0, 0.0, 0.0);
    let pressure = per_coefficient(20.0);
    let made = from_surfaces(air, Deflections { aileron: 0.1, ..CENTRED });
    let expected = DVec3::new(pressure * 2.08 * 0.17 * 0.1, 0.0, pressure * 2.08 * -0.011 * 0.1);
    assert!(close(made.torque, expected, 1e-12) && made.torque.x > 0.0, "{}", made.torque);
    assert!((made.force.y - pressure * 0.075 * 0.1).abs() < 1e-12, "{}", made.force);
    let made = from_surfaces(air, Deflections { elevator: 0.1, ..CENTRED });
    assert!(close(made.torque, DVec3::new(0.0, pressure * 0.235 * -0.99 * 0.1, 0.0), 1e-12), "{}", made.torque);
    // At α = 0 its lift is against down and its drag against the front.
    assert!(close(made.force, DVec3::new(-pressure * 0.0135 * 0.1, 0.0, -pressure * 0.13 * 0.1), 1e-12));
    let made = from_surfaces(air, Deflections { rudder: 0.1, ..CENTRED });
    let expected = DVec3::new(pressure * 2.08 * 0.0024 * 0.1, 0.0, pressure * 2.08 * -0.069 * 0.1);
    assert!(close(made.torque, expected, 1e-12) && made.torque.z < 0.0, "{}", made.torque);
    assert!((made.force.y - pressure * 0.19 * 0.1).abs() < 1e-12, "{}", made.force);
}

#[test]
fn standing_still_the_air_does_nothing_however_it_turns_and_whatever_its_surfaces() {
    let flow = Flow::of(DVec3::ZERO);
    assert_eq!((flow.airspeed, flow.angle_of_attack, flow.sideslip), (0.0, 0.0, 0.0));
    let surfaces = Deflections { aileron: 0.3, elevator: -0.4, rudder: 0.2 };
    let made = pushed(DVec3::ZERO, DVec3::new(2.0, -1.0, 3.0), surfaces);
    assert_eq!((made.force, made.torque), (DVec3::ZERO, DVec3::ZERO));
    // Barely moving, the rates' terms, which go as V, are what is left, and they are tiny.
    let made = pushed(DVec3::new(1e-150, 0.0, 0.0), DVec3::new(20.0, -20.0, 20.0), surfaces);
    assert!(made.force.is_finite() && made.torque.is_finite());
    assert!(made.force.length() < 1e-140 && made.torque.length() < 1e-140, "{made:?}");
}

#[test]
fn the_angles_are_the_books_and_the_sideslip_is_its_arcsine() {
    // α = atan2(w, u) and β = asin(v / V).
    let air = DVec3::new(12.0, -3.0, 4.0);
    let flow = Flow::of(air);
    assert!((flow.airspeed - 13.0).abs() < 1e-12);
    assert!((flow.angle_of_attack - 4f64.atan2(12.0)).abs() < 1e-15);
    assert!((flow.sideslip - (-3.0 / 13.0_f64).asin()).abs() < 1e-15);
}

#[test]
fn moving_backward_it_is_held_back_by_its_parasitic_drag_and_pitched_by_c_m0() {
    // Tail first at 5 m/s, α = π: the wing is a plate edge-on, which lifts nothing and adds no
    // drag, and the moment of the angle of attack, C_mα sin α, is nothing.
    let pressure = per_coefficient(5.0);
    let made = pushed(DVec3::new(-5.0, 0.0, 0.0), DVec3::ZERO, CENTRED);
    assert!(close(made.force, DVec3::new(pressure * 0.043, 0.0, 0.0), 1e-9), "{}", made.force);
    assert!(close(made.torque, DVec3::new(0.0, pressure * 0.235 * 0.135, 0.0), 1e-9), "{}", made.torque);
    // α = π and α = −π are the same air: a hair either side gives the same wrench. With the
    // book's C_m0 + C_mα α it would jump by C_mα 2π: 33 N m here.
    let above = pushed(DVec3::new(-5.0, 0.0, 1e-7), DVec3::ZERO, CENTRED);
    let below = pushed(DVec3::new(-5.0, 0.0, -1e-7), DVec3::ZERO, CENTRED);
    assert!(close(above.force, below.force, 1e-5) && close(above.torque, below.torque, 1e-5), "{above:?} {below:?}");
}

#[test]
fn falling_flat_it_is_held_up_as_a_flat_plate_is_and_its_nose_goes_down() {
    // Level and falling, α = π/2: a flat plate square to the air, pushed with 2 of the pressure,
    // and its parasitic drag, so the air carries its weight m g = 44.145 N at
    // V = √(2 m g / (ρ S (2 + C_Dp))) = 8.095 m/s. The pitching moment is C_m0 + C_mα = −2.605.
    let speed = (2.0 * 4.5 * 9.81 / (1.2682 * 0.52 * 2.043_f64)).sqrt();
    assert!((speed - 8.095).abs() < 1e-3, "{speed}");
    let made = pushed(DVec3::new(0.0, 0.0, speed), DVec3::ZERO, CENTRED);
    assert!(close(made.force, DVec3::new(0.0, 0.0, -4.5 * 9.81), 1e-9), "{}", made.force);
    let pitch = per_coefficient(speed) * 0.235 * (0.135 - 2.74);
    assert!(close(made.torque, DVec3::new(0.0, pitch, 0.0), 1e-9), "{} against {pitch}", made.torque);
}

#[test]
fn no_flow_it_can_meet_makes_a_wrench_that_is_not_a_number() {
    // Every way the air can come, standing still among them, at any rates and deflections.
    let mut random = Random(7);
    for index in 0..20_000 {
        let mut air = DVec3::new(random.within(80.0), random.within(80.0), random.within(80.0));
        match index % 5 {
            0 => air = DVec3::ZERO,
            1 => air.x = 0.0,
            2 => air.z = 0.0,
            _ => {}
        }
        let rates = DVec3::new(random.within(30.0), random.within(30.0), random.within(30.0));
        let surfaces =
            Deflections { aileron: random.within(0.7), elevator: random.within(0.7), rudder: random.within(0.7) };
        let made = pushed(air, rates, surfaces);
        assert!(made.force.is_finite() && made.torque.is_finite(), "{air} {rates}: {made:?}");
    }
    // Straight down and straight up, square to the wing, and straight back.
    for air in [DVec3::Z, -DVec3::Z, -DVec3::X, DVec3::Y].map(|way| way * 30.0) {
        let made = pushed(air, DVec3::ZERO, CENTRED);
        assert!(made.force.is_finite() && made.torque.is_finite(), "{air}: {made:?}");
    }
    assert!(lift_coefficient(&Settings::default(), FRAC_PI_2).is_finite());
}

/// SplitMix64: numbers that look random and are the same every run.
struct Random(u64);

impl Random {
    /// Evenly between −`size` and `size`.
    fn within(&mut self, size: f64) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        let unit = (z >> 11) as f64 / (1u64 << 53) as f64;
        size * (2.0 * unit - 1.0)
    }
}
