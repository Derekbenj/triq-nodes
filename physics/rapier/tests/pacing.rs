//! When a world that steps itself on the wall clock takes its next step: a step after the last
//! was due, so that a late wake is caught up, unless it was later than the catch-up allows.
use std::time::{Duration, Instant};
use triq_physics_rapier::{CATCH_UP, next_step};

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
