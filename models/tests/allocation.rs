//! A wrench shared out among a multirotor's rotors, which keeps roll and pitch, then yaw, and
//! lets total thrust give way when the rotors cannot make all of it.
use glam::DVec3;
use std::f64::consts::{FRAC_1_SQRT_2, PI};
use triq_models::Wrench;
use triq_models::multirotor::allocation::Allocation;
use triq_models::multirotor::{Rotor, Settings};

/// The most thrust one of `small_quad`'s rotors makes.
const MOST: f64 = 10.0;
const NONE: [f64; 4] = [0.0; 4];

fn assert_close(got: &[f64], expected: &[f64]) {
    let near = got.len() == expected.len() && got.iter().zip(expected).all(|(a, b)| (a - b).abs() < 1e-9);
    assert!(near, "{got:?} against {expected:?}");
}

/// How far `small_quad`'s rotors are from the middle, front to back and side to side.
const A: f64 = 0.25 * FRAC_1_SQRT_2;

/// The wrench that, on `small_quad`, is a quarter of `thrust` on each rotor, `roll` times
/// (-1, -1, 1, 1), `pitch` times (1, -1, -1, 1) and `yaw` times (1, -1, 1, -1). Its rows of B
/// are at right angles, so B⁺ is Bᵀ with each row over its length squared: a roll torque M_x is
/// M_x (-1, -1, 1, 1) / 4a on the rotors, a pitch torque M_y (1, -1, -1, 1) / 4a, and a yaw
/// torque M_z (1, -1, 1, -1) / 4κ, with κ = 0.02.
fn small_quad_asked(thrust: f64, roll: f64, pitch: f64, yaw: f64) -> Wrench {
    asking(thrust, DVec3::new(roll * 4.0 * A, pitch * 4.0 * A, yaw * 4.0 * 0.02))
}

fn small_quad_thrusts(base: &[f64], wrench: &Wrench) -> Vec<f64> {
    Allocation::new(&small_quad()).unwrap().thrusts(base, Some(wrench))
}

#[test]
fn hovering_each_rotor_makes_a_quarter() {
    assert_close(&small_quad_thrusts(&NONE, &small_quad_asked(20.0, 0.0, 0.0, 0.0)), &[5.0; 4]);
}

#[test]
fn asked_for_more_than_it_has_with_a_roll_it_keeps_the_roll_and_lets_thrust_go() {
    // A roll to the right is made by the rotors on the left. Rotors 2 and 3 already make 2 each
    // of it, so a quarter of the collective c can be no more than 8:
    // (-2, -2, 2, 2) + 8 = (6, 6, 10, 10), the roll whole and 32 of the 40.
    assert_close(&small_quad_thrusts(&NONE, &small_quad_asked(40.0, 2.0, 0.0, 0.0)), &[6.0, 6.0, 10.0, 10.0]);
}

#[test]
fn asked_for_more_than_it_has_with_a_pitch_up_it_keeps_the_pitch_and_lets_thrust_go() {
    // A pitch up is made by the rotors in front: (2, -2, -2, 2) + 8 = (10, 6, 6, 10).
    assert_close(&small_quad_thrusts(&NONE, &small_quad_asked(40.0, 0.0, 2.0, 0.0)), &[10.0, 6.0, 6.0, 10.0]);
}

#[test]
fn asked_for_no_thrust_with_a_roll_it_keeps_the_roll_and_raises_thrust_to_make_it() {
    // Rotors 0 and 1 give 2 each of the roll, so a quarter of the collective must be at least 2:
    // (-2, -2, 2, 2) + 2 = (0, 0, 4, 4), the roll whole and 8 of thrust where none was asked.
    assert_close(&small_quad_thrusts(&NONE, &small_quad_asked(0.0, 2.0, 0.0, 0.0)), &[0.0, 0.0, 4.0, 4.0]);
}

#[test]
fn yaw_gives_way_before_roll() {
    // All of the roll and all of the yaw would be (-1, -7, 7, 1) plus a quarter of the
    // collective c, which no c fits. With all of the roll and k of the yaw, the rotors are
    // (-4 + 3k, -4 - 3k, 4 + 3k, 4 - 3k) + c/4. Rotor 1 needs c/4 ≥ 4 + 3k and rotor 2
    // c/4 ≤ 6 - 3k, so k ≤ 1/3: (-3, -5, 5, 3) + 5 = (2, 0, 10, 8), with the 20 of thrust asked.
    assert_close(&small_quad_thrusts(&NONE, &small_quad_asked(20.0, 4.0, 0.0, 3.0)), &[2.0, 0.0, 10.0, 8.0]);
}

#[test]
fn roll_and_pitch_that_cannot_both_be_had_are_scaled_down_together() {
    // k of 4 roll and 4 pitch, (0, -8, 0, 8), fits while 8k ≤ c/4 ≤ 10 - 8k: k ≤ 0.625, where c/4
    // can only be 5. (0, -5, 0, 5) + 5 = (5, 0, 5, 10): 2.5 of each, in the direction asked, and the
    // 20 of thrust asked.
    assert_close(&small_quad_thrusts(&NONE, &small_quad_asked(20.0, 4.0, 4.0, 0.0)), &[5.0, 0.0, 5.0, 10.0]);
}

#[test]
fn rotors_with_no_room_left_add_nothing_to_what_they_were_asked() {
    // Rotors 0 and 1 are at the top and 2 and 3 at the bottom: any of the roll (1, 1, -1, -1)
    // takes them out of range, whatever is added to all four.
    let base = [MOST, MOST, 0.0, 0.0];
    assert_close(&small_quad_thrusts(&base, &small_quad_asked(0.0, -1.0, 0.0, 0.0)), &base);
}

/// An X quad with rotors `arm` from the middle, at 45°, 135°, 225° and 315° from the front
/// toward the right, the first turning counter-clockwise seen from above: the reference's.
fn quad(arm: f64) -> Vec<Rotor> {
    let a = arm * FRAC_1_SQRT_2;
    let place = |x: f64, y: f64, spin: f64| Rotor { position: [x, y, 0.0], spin };
    vec![place(a, a, -1.0), place(-a, a, 1.0), place(-a, -a, -1.0), place(a, -a, 1.0)]
}

/// Six rotors `arm` from the middle, every 60° from 30°, turning each way in turn.
fn hexarotor(arm: f64) -> Vec<Rotor> {
    (0..6)
        .map(|i| {
            let angle = (30.0 + 60.0 * i as f64) * PI / 180.0;
            Rotor { position: [arm * angle.cos(), arm * angle.sin(), 0.0], spin: if i % 2 == 0 { -1.0 } else { 1.0 } }
        })
        .collect()
}

/// What thrusts make, worked out from each rotor's place and spin: total thrust, and the
/// torque of r × (0, 0, -t) plus κ t against the spin about down.
fn what_they_make(settings: &Settings, thrusts: &[f64]) -> (f64, DVec3) {
    let kappa = settings.torque_constant / settings.thrust_constant;
    settings.rotors.iter().zip(thrusts).fold((0.0, DVec3::ZERO), |(thrust, torque), (rotor, t)| {
        let [x, y, _] = rotor.position;
        (thrust + t, torque + DVec3::new(-y * t, x * t, -rotor.spin * kappa * t))
    })
}

fn asking(thrust: f64, torque: DVec3) -> Wrench {
    Wrench { force: DVec3::new(0.0, 0.0, -thrust), torque }
}

/// The reference's quad, with rotors that make at most 10 N each and 0.02 N m of torque for
/// each newton of thrust.
fn small_quad() -> Settings {
    Settings { rotors: quad(0.25), thrust_constant: 10.0, torque_constant: 0.2, top_speed: 1.0, ..Settings::default() }
}

#[test]
fn a_turn_to_the_right_is_made_by_the_rotors_that_turn_the_other_way() {
    // Rotors 0 and 2 turn counter-clockwise seen from above, so they push the body clockwise.
    let settings = small_quad();
    let allocation = Allocation::new(&settings).unwrap();
    let thrusts = allocation.thrusts(&NONE, Some(&asking(20.0, DVec3::new(0.0, 0.0, 0.01))));
    assert!(thrusts[0] > 5.0 && thrusts[2] > 5.0 && thrusts[1] < 5.0 && thrusts[3] < 5.0, "{thrusts:?}");
    let (thrust, torque) = what_they_make(&settings, &thrusts);
    assert!(
        (thrust - 20.0).abs() < 1e-12 && (torque - DVec3::new(0.0, 0.0, 0.01)).length() < 1e-12,
        "{thrust} {torque}"
    );
}

#[test]
fn what_the_throttles_ask_passes_through_when_no_wrench_is_asked() {
    let allocation = Allocation::new(&small_quad()).unwrap();
    let base = [1.0, 2.5, 10.0, 0.0];
    assert_close(&allocation.thrusts(&base, None), &base);
}

#[test]
fn a_wrench_whose_least_squares_thrusts_are_in_range_is_made_exactly() {
    for (name, rotors) in [("quad", quad(0.25)), ("hexarotor", hexarotor(0.3))] {
        let settings = Settings { rotors, ..Settings::default() };
        let allocation = Allocation::new(&settings).unwrap();
        for (thrust, torque) in [
            (30.0, DVec3::ZERO),
            (30.0, DVec3::new(0.5, -0.3, 0.05)),
            (50.0, DVec3::new(-1.0, 2.0, -0.1)),
            (12.0, DVec3::new(0.2, 0.2, 0.05)),
        ] {
            let thrusts = allocation.thrusts(&vec![0.0; settings.rotors.len()], Some(&asking(thrust, torque)));
            let (made_thrust, made_torque) = what_they_make(&settings, &thrusts);
            assert!((made_thrust - thrust).abs() < 1e-12, "{name}: {made_thrust} of {thrust}");
            assert!((made_torque - torque).length() < 1e-12, "{name}: {made_torque} of {torque}");
        }
    }
}

fn most(settings: &Settings) -> f64 {
    settings.thrust_constant * settings.top_speed.powi(2)
}

#[test]
fn a_pitch_that_only_fits_with_the_yaw_asked_beside_it_is_made_whole() {
    // On the default quad, from thrusts (8, 28, 8, 28), asked for what takes them to
    // (30, 10, 10, 30): 2 more on each, a pitch of 10 (1, -1, -1, 1) and a yaw of 10
    // (1, -1, 1, -1), which takes away the yaw of the thrusts it starts from. Without that yaw
    // the pitch alone would put rotor 2 at -2 and rotor 3 at 38, 40 apart, which no collective
    // fits into the 35.9 a rotor has. With it, (28, 8, 8, 28) fits, and so does all of it.
    let settings = Settings::default();
    let (base, wanted) = ([8.0, 28.0, 8.0, 28.0], [30.0, 10.0, 10.0, 30.0]);
    let difference: Vec<f64> = wanted.iter().zip(base).map(|(wanted, base)| wanted - base).collect();
    let (thrust, torque) = what_they_make(&settings, &difference);
    let thrusts = Allocation::new(&settings).unwrap().thrusts(&base, Some(&asking(thrust, torque)));
    assert_close(&thrusts, &wanted);
}

#[test]
fn a_hexarotor_asked_for_what_three_of_its_rotors_make_at_full_thrust_makes_all_of_it() {
    // Rotors 3, 4 and 5, at 210°, 270° and 330° and so 0.15, 0.3 and 0.15 m to the left, all at
    // their most: 3 T_max of thrust, a roll to the right of 0.6 T_max, a yaw to the left of
    // κ T_max, and no pitch. Other thrusts make the same, so what is checked is what they make.
    let settings = Settings { rotors: hexarotor(0.3), ..Settings::default() };
    let full = most(&settings);
    let (thrust, torque) = what_they_make(&settings, &[0.0, 0.0, 0.0, full, full, full]);
    assert!((torque.x - 0.6 * full).abs() < 1e-9 && torque.y.abs() < 1e-9, "{torque}");
    let thrusts = Allocation::new(&settings).unwrap().thrusts(&[0.0; 6], Some(&asking(thrust, torque)));
    let (made_thrust, made_torque) = what_they_make(&settings, &thrusts);
    assert!((made_thrust - thrust).abs() < 1e-9, "{made_thrust} of {thrust}");
    assert!((made_torque - torque).length() < 1e-9, "{made_torque} of {torque}");
}

/// The rows of B: what each rotor's thrust makes of total thrust, roll, pitch and yaw torque.
fn rows(settings: &Settings) -> [Vec<f64>; 4] {
    let kappa = settings.torque_constant / settings.thrust_constant;
    let rotors = &settings.rotors;
    [
        rotors.iter().map(|_| 1.0).collect(),
        rotors.iter().map(|rotor| -rotor.position[1]).collect(),
        rotors.iter().map(|rotor| rotor.position[0]).collect(),
        rotors.iter().map(|rotor| -rotor.spin * kappa).collect(),
    ]
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// The thrusts that make what `thrusts` make with least squares, B⁺B times them: for rows of B
/// at right angles, the sum over the rows of (row · thrusts / row · row) row.
fn least_squares(settings: &Settings, thrusts: &[f64]) -> Vec<f64> {
    let rows = rows(settings);
    for (i, j) in [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)] {
        assert!(dot(&rows[i], &rows[j]).abs() < 1e-12, "rows {i} and {j} are not at right angles");
    }
    let mut shared = vec![0.0; thrusts.len()];
    for row in &rows {
        let along = dot(row, thrusts) / dot(row, row);
        shared.iter_mut().zip(row).for_each(|(share, r)| *share += along * r);
    }
    shared
}

/// A plain xorshift: the same numbers every run, from 0 to 1.
struct Numbers(u64);

impl Numbers {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn between(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.next()
    }
}

#[test]
fn whatever_is_asked_every_rotor_stays_in_range_and_no_torque_is_turned_round() {
    // Demands from far too little to far too much. What is made of roll and pitch is the
    // demand scaled by some k from 0 to 1, and so is what is made of yaw.
    let settings = Settings::default();
    let most = settings.thrust_constant * settings.top_speed.powi(2);
    let allocation = Allocation::new(&settings).unwrap();
    let mut numbers = Numbers(0x2545_f491_4f6c_dd1d);
    for _ in 0..2000 {
        let thrust = numbers.between(-20.0, 170.0);
        let torque = DVec3::new(numbers.between(-10.0, 10.0), numbers.between(-10.0, 10.0), numbers.between(-2.0, 2.0));
        let thrusts = allocation.thrusts(&NONE, Some(&asking(thrust, torque)));
        assert!(thrusts.iter().all(|t| (0.0..=most).contains(t)), "{thrusts:?} for {thrust} and {torque}");
        let (_, made) = what_they_make(&settings, &thrusts);
        let (asked, got) = (torque.truncate(), made.truncate());
        let k = got.dot(asked) / asked.length_squared();
        assert!((-1e-12..=1.0 + 1e-9).contains(&k), "roll and pitch {got} of {asked}");
        assert!((got - k * asked).length() < 1e-9, "roll and pitch {got} of {asked}");
        let k = made.z / torque.z;
        assert!((-1e-12..=1.0 + 1e-9).contains(&k), "yaw {} of {}", made.z, torque.z);
    }
}

#[test]
fn rotors_that_cannot_make_some_torque_are_refused() {
    // All on the line from front to back: no rotor makes any roll.
    let in_a_line = [0.3, 0.1, -0.1, -0.3].iter().zip([-1.0, 1.0, -1.0, 1.0]);
    let rotors = in_a_line.map(|(&x, spin)| Rotor { position: [x, 0.0, 0.0], spin }).collect();
    let reason = Allocation::new(&Settings { rotors, ..Settings::default() }).expect_err("refused");
    assert!(reason.contains("roll"), "{reason}");
    // All turning the same way: yaw would come only with thrust.
    let rotors = quad(0.25).into_iter().map(|rotor| Rotor { spin: 1.0, ..rotor }).collect();
    assert!(Allocation::new(&Settings { rotors, ..Settings::default() }).is_err());
    // Three rotors cannot make four things each on its own.
    let rotors = quad(0.25).into_iter().take(3).collect();
    assert!(Allocation::new(&Settings { rotors, ..Settings::default() }).is_err());
}

#[test]
fn rotors_that_cannot_lift_without_turning_the_body_are_refused() {
    // The X quad moved 0.3 m forward of the centre of mass: every rotor is in front of it, so
    // any thrust at all pitches it up, and lifting with no pitch needs a rotor to push down.
    let forward = quad(0.25)
        .into_iter()
        .map(|rotor| Rotor { position: [rotor.position[0] + 0.3, rotor.position[1], 0.0], ..rotor });
    let reason = Allocation::new(&Settings { rotors: forward.collect(), ..Settings::default() }).expect_err("refused");
    assert!(reason.contains("lift without turning"), "{reason}");
}

#[test]
fn thrusts_in_range_are_made_exactly_when_their_wrench_is_asked_for() {
    // Thrusts from 0 to the most, on top of thrusts from the throttles or of none, and the wrench
    // they make asked for. On four rotors only those thrusts make it. On six, thrusts that differ
    // along two directions make the same wrench, and only the least-squares share is tried: so
    // there the thrusts are first made least-squares, and kept only if that leaves them in range.
    let mut numbers = Numbers(0x9e37_79b9_7f4a_7c15);
    for (name, rotors) in [("quad", quad(0.25)), ("hexarotor", hexarotor(0.3))] {
        let settings = Settings { rotors, ..Settings::default() };
        let (count, full) = (settings.rotors.len(), most(&settings));
        let allocation = Allocation::new(&settings).unwrap();
        let mut tried = 0;
        for round in 0..4000 {
            let base: Vec<f64> =
                (0..count).map(|_| if round % 2 == 0 { 0.0 } else { numbers.between(0.0, full) }).collect();
            let wanted: Vec<f64> = (0..count).map(|_| numbers.between(0.0, full)).collect();
            let difference: Vec<f64> = wanted.iter().zip(&base).map(|(wanted, base)| wanted - base).collect();
            let shared = least_squares(&settings, &difference);
            let wanted: Vec<f64> = base.iter().zip(&shared).map(|(base, share)| base + share).collect();
            if !wanted.iter().all(|t| (0.0..=full).contains(t)) {
                continue;
            }
            tried += 1;
            let (thrust, torque) = what_they_make(&settings, &difference);
            let thrusts = allocation.thrusts(&base, Some(&asking(thrust, torque)));
            let (made, wanted) = (what_they_make(&settings, &thrusts), what_they_make(&settings, &wanted));
            assert!(
                (made.0 - wanted.0).abs() < 1e-9 && (made.1 - wanted.1).length() < 1e-9,
                "{name}: {made:?} of {wanted:?}"
            );
        }
        assert!(tried > 400, "{name}: only {tried} tried");
    }
}

#[test]
fn a_wrench_with_any_part_that_is_not_a_number_is_no_wrench() {
    let allocation = Allocation::new(&small_quad()).unwrap();
    let base = [1.0, 2.5, 10.0, 0.0];
    let asked = small_quad_asked(20.0, 1.0, 0.0, 0.0);
    let parts = [asked.force.to_array(), asked.torque.to_array()].concat();
    for part in 0..6 {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut parts = parts.clone();
            parts[part] = bad;
            let wrench = Wrench { force: DVec3::from_slice(&parts[..3]), torque: DVec3::from_slice(&parts[3..]) };
            assert_close(&allocation.thrusts(&base, Some(&wrench)), &base);
        }
    }
}
