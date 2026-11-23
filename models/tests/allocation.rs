//! A wrench shared out among a multirotor's rotors, which keeps roll and pitch, then yaw, and
//! lets total thrust give way when the rotors cannot make all of it.
use glam::DVec3;
use std::f64::consts::{FRAC_1_SQRT_2, PI};
use triq_models::Wrench;
use triq_models::multirotor::allocation::{Allocation, Demand, share};
use triq_models::multirotor::{Rotor, Settings};

/// The most thrust a rotor makes, in the rotor-space cases.
const MOST: f64 = 10.0;
/// A symmetric X quad shares total thrust out equally.
const COLLECTIVE: [f64; 4] = [0.25; 4];
const NONE: [f64; 4] = [0.0; 4];

fn demand(thrust: f64, roll_pitch: [f64; 4], yaw: [f64; 4]) -> Demand {
    Demand { base: NONE.to_vec(), thrust, roll_pitch: roll_pitch.to_vec(), yaw: yaw.to_vec() }
}

fn assert_close(got: &[f64], expected: &[f64]) {
    let near = got.len() == expected.len() && got.iter().zip(expected).all(|(a, b)| (a - b).abs() < 1e-9);
    assert!(near, "{got:?} against {expected:?}");
}

#[test]
fn hovering_each_rotor_makes_a_quarter() {
    assert_close(&share(&demand(20.0, NONE, NONE), &COLLECTIVE, MOST), &[5.0; 4]);
}

#[test]
fn asked_for_more_than_it_has_with_a_roll_it_keeps_the_roll_and_lets_thrust_go() {
    // Rotors 2 and 3 already make 2 each of the roll, so a quarter of the collective c can be no
    // more than 8: (-2, -2, 2, 2) + 8 = (6, 6, 10, 10), the roll whole and 32 of the 40.
    let thrusts = share(&demand(40.0, [-2.0, -2.0, 2.0, 2.0], NONE), &COLLECTIVE, MOST);
    assert_close(&thrusts, &[6.0, 6.0, 10.0, 10.0]);
}

#[test]
fn asked_for_no_thrust_with_a_roll_it_keeps_the_roll_and_raises_thrust_to_make_it() {
    // Rotors 0 and 1 give 2 each of the roll, so a quarter of the collective must be at least 2:
    // (-2, -2, 2, 2) + 2 = (0, 0, 4, 4), the roll whole and 8 of thrust where none was asked.
    let thrusts = share(&demand(0.0, [-2.0, -2.0, 2.0, 2.0], NONE), &COLLECTIVE, MOST);
    assert_close(&thrusts, &[0.0, 0.0, 4.0, 4.0]);
}

#[test]
fn yaw_gives_way_before_roll() {
    // With all of the roll and k of the yaw, the rotors are (-4 + 3k, -4 - 3k, 4 + 3k, 4 - 3k)
    // plus a quarter of the collective c. Rotor 1 needs c/4 ≥ 4 + 3k and rotor 2 c/4 ≤ 6 - 3k,
    // so k ≤ 1/3: (-3, -5, 5, 3) + 5 = (2, 0, 10, 8), with the 20 of thrust it was asked.
    let thrusts = share(&demand(20.0, [-4.0, -4.0, 4.0, 4.0], [3.0, -3.0, 3.0, -3.0]), &COLLECTIVE, MOST);
    assert_close(&thrusts, &[2.0, 0.0, 10.0, 8.0]);
}

#[test]
fn roll_and_pitch_that_cannot_both_be_had_are_scaled_down_together() {
    // k of (-8, -8, 8, 8) fits while 8k ≤ c/4 ≤ 10 - 8k, so k ≤ 0.625, where c/4 can only be 5:
    // (-5, -5, 5, 5) + 5 = (0, 0, 10, 10), with the 20 of thrust it was asked.
    let thrusts = share(&demand(20.0, [-8.0, -8.0, 8.0, 8.0], NONE), &COLLECTIVE, MOST);
    assert_close(&thrusts, &[0.0, 0.0, 10.0, 10.0]);
}

#[test]
fn rotors_with_no_room_left_add_nothing_to_what_they_were_asked() {
    // Rotors 0 and 1 are at the top and 2 and 3 at the bottom: any of (1, 1, -1, -1) takes
    // them out of range, whatever is added to all four.
    let at_the_ends = Demand {
        base: vec![10.0, 10.0, 0.0, 0.0],
        thrust: 0.0,
        roll_pitch: vec![1.0, 1.0, -1.0, -1.0],
        yaw: NONE.to_vec(),
    };
    assert_close(&share(&at_the_ends, &COLLECTIVE, MOST), &at_the_ends.base);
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
fn a_roll_torque_to_the_right_is_made_by_the_rotors_on_the_left() {
    // c_x = -(1, 1, -1, -1) / 4a with a = 0.25/√2, so a torque of 8a about the front is
    // (-2, -2, 2, 2) on the rotors: the case above that keeps its roll and makes 32 of the 40.
    let a = 0.25 * FRAC_1_SQRT_2;
    let allocation = Allocation::new(&small_quad()).unwrap();
    let thrusts = allocation.thrusts(&NONE, Some(&asking(40.0, DVec3::new(8.0 * a, 0.0, 0.0))));
    assert_close(&thrusts, &[6.0, 6.0, 10.0, 10.0]);
}

#[test]
fn a_pitch_up_is_made_by_the_rotors_in_front() {
    let a = 0.25 * FRAC_1_SQRT_2;
    let allocation = Allocation::new(&small_quad()).unwrap();
    let thrusts = allocation.thrusts(&NONE, Some(&asking(40.0, DVec3::new(0.0, 8.0 * a, 0.0))));
    assert_close(&thrusts, &[10.0, 6.0, 6.0, 10.0]);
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
fn any_wrench_the_rotors_can_make_is_made_exactly() {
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
    let reason = Allocation::new(&Settings { rotors, ..Settings::default() }).err().expect("refused");
    assert!(reason.contains("roll"), "{reason}");
    // All turning the same way: yaw would come only with thrust.
    let rotors = quad(0.25).into_iter().map(|rotor| Rotor { spin: 1.0, ..rotor }).collect();
    assert!(Allocation::new(&Settings { rotors, ..Settings::default() }).is_err());
    // Three rotors cannot make four things each on its own.
    let rotors = quad(0.25).into_iter().take(3).collect();
    assert!(Allocation::new(&Settings { rotors, ..Settings::default() }).is_err());
}
