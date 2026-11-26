//! When a world that steps itself on the wall clock takes its next step: a step after the last
//! was due, so that a late wake is caught up, unless it was later than the catch-up allows. How
//! long a step takes of the wall clock at the world's speed, and when a world faster than the
//! wall clock keeps the wall clock's pace: while a person has lately changed something.
use std::time::{Duration, Instant};
use triq_physics_rapier::{ATTENTION, Attention, CATCH_UP, next_step, step_takes};

const STEP: Duration = Duration::from_micros(2500);

#[test]
fn the_world_catches_up_a_tenth_of_a_second() {
    assert_eq!(CATCH_UP, Duration::from_millis(100));
}

#[test]
fn a_step_taken_on_time_or_up_to_the_catch_up_late_is_followed_a_step_after_it_was_due() {
    let due = Instant::now();
    for late in [Duration::ZERO, Duration::from_millis(1), Duration::from_millis(50), CATCH_UP] {
        assert_eq!(next_step(due, STEP, due + late), due + STEP, "{late:?} late");
    }
}

#[test]
fn a_step_taken_later_than_the_catch_up_lets_the_time_it_is_late_go() {
    let due = Instant::now();
    for late in [CATCH_UP + Duration::from_micros(1), Duration::from_secs(3)] {
        assert_eq!(next_step(due, STEP, due + late), due + late + STEP, "{late:?} late");
    }
}

#[test]
fn a_step_takes_its_time_over_the_worlds_speed() {
    // A step of 2.5 ms of the world's time takes 2.5 ms of the wall clock at its pace, half a
    // millisecond at five times it, and 25 ms at a tenth of it.
    assert_eq!(step_takes(0.0025, 1.0), STEP);
    assert_eq!(step_takes(0.0025, 5.0), Duration::from_micros(500));
    assert_eq!(step_takes(0.0025, 0.1), Duration::from_millis(25));
}

#[test]
fn a_change_has_the_worlds_attention_for_five_seconds_and_another_for_five_more() {
    // A runtime's revision moves when its nodes, connections or settings change, or a node says
    // something new is wrong: what a person does with a tool, and what a person should see.
    assert_eq!(ATTENTION, Duration::from_secs(5));
    let start = Instant::now();
    let at = |seconds: f64| start + Duration::from_secs_f64(seconds);
    let mut attention = Attention::new(7);
    assert!(!attention.given(7, at(0.0)) && !attention.given(7, at(60.0)));
    // It moves at 61 s: until 66 s.
    assert!(attention.given(8, at(61.0)) && attention.given(8, at(65.9)));
    assert!(!attention.given(8, at(66.1)));
    // And at 70 s, and again at 73 s: until 78 s.
    assert!(attention.given(9, at(70.0)) && attention.given(10, at(73.0)) && attention.given(10, at(77.9)));
    assert!(!attention.given(10, at(78.1)));
}
