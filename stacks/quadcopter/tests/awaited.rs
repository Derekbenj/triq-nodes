//! Who a world in step waits for: whoever answers its steps, each as often as it does. With no
//! runtime: what is heard is told, and the answer worked out.
use std::time::Duration;
use triq_physics_rapier::Answer;
use triq_stack_quadcopter::{Awaited, PATIENCE};

const DT: f64 = 1.0 / 400.0;

/// The time of step `n`.
fn step(n: u32) -> f64 {
    f64::from(n) * DT
}

const AT_ONCE: Duration = Duration::ZERO;

#[test]
fn with_no_one_heard_twice_there_is_no_one_to_be_in_step_with() {
    // An answer says nothing of how often its sender answers until there is another.
    let mut awaited = Awaited::default();
    assert_eq!(awaited.answer(step(1), AT_ONCE), Answer::NoOne);
    awaited.heard("alpha.cascade/wrench", step(1));
    assert_eq!(awaited.answer(step(2), AT_ONCE), Answer::NoOne);
}

#[test]
fn whoever_answered_the_steps_before_is_waited_for_and_everyone_of_them() {
    // Two answer every step. The step after, each is due: the world waits until both have
    // answered it, and then goes.
    let mut awaited = Awaited::default();
    let (wrench, status) = ("alpha.cascade/wrench", "alpha.estimator/status");
    for n in 1..=2 {
        awaited.heard(wrench, step(n));
        awaited.heard(status, step(n));
    }
    assert_eq!(awaited.answer(step(2), AT_ONCE), Answer::Go);
    assert_eq!(awaited.answer(step(3), AT_ONCE), Answer::Wait);
    awaited.heard(wrench, step(3));
    assert_eq!(awaited.answer(step(3), Duration::from_millis(1)), Answer::Wait);
    awaited.heard(status, step(3));
    assert_eq!(awaited.answer(step(3), Duration::from_millis(1)), Answer::Go);
    assert_eq!(awaited.gave_up(), 0);
}

#[test]
fn one_that_answers_every_other_step_is_waited_for_every_other_step() {
    // As an estimator whose IMU reads at half the world's rate: it is due two steps after its
    // last answer, and the step between is gone through at once.
    let mut awaited = Awaited::default();
    let status = "alpha.estimator/status";
    awaited.heard(status, step(2));
    awaited.heard(status, step(4));
    assert_eq!(awaited.answer(step(5), AT_ONCE), Answer::Go);
    assert_eq!(awaited.answer(step(6), AT_ONCE), Answer::Wait);
    awaited.heard(status, step(6));
    assert_eq!(awaited.answer(step(6), AT_ONCE), Answer::Go);
}

#[test]
fn what_has_not_answered_for_two_seconds_has_gone_quiet_and_is_waited_for_again_once_it_answers_twice() {
    // A cascade that has landed sends nothing more. The world waits for it for the two seconds of
    // its patience, once, and then goes on with whoever else answers, or keeps the wall clock's
    // pace if no one does. When it answers again it is one heard once, until it answers a second
    // time; then it is waited for as often as it now answers.
    assert_eq!(PATIENCE, Duration::from_secs(2));
    let mut awaited = Awaited::default();
    let (wrench, status) = ("alpha.cascade/wrench", "alpha.estimator/status");
    for n in 1..=2 {
        awaited.heard(wrench, step(n));
        awaited.heard(status, step(n));
    }
    awaited.heard(status, step(3));
    assert_eq!(awaited.answer(step(3), PATIENCE - Duration::from_millis(1)), Answer::Wait);
    assert_eq!(awaited.answer(step(3), PATIENCE), Answer::Go);
    assert_eq!(awaited.gave_up(), 1);
    awaited.heard(status, step(4));
    assert_eq!(awaited.answer(step(4), AT_ONCE), Answer::Go);
    // It flies again: its first wrench says nothing yet, its second that it answers every step.
    awaited.heard(wrench, step(100));
    awaited.heard(status, step(100));
    assert_eq!(awaited.answer(step(100), AT_ONCE), Answer::Go);
    awaited.heard(status, step(101));
    assert_eq!(awaited.answer(step(101), AT_ONCE), Answer::Go);
    awaited.heard(wrench, step(101));
    awaited.heard(status, step(102));
    assert_eq!(awaited.answer(step(102), AT_ONCE), Answer::Wait);
    awaited.heard(wrench, step(102));
    assert_eq!(awaited.answer(step(102), AT_ONCE), Answer::Go);
    assert_eq!(awaited.gave_up(), 1);
    // The only one, gone quiet, leaves no one.
    let mut alone = Awaited::default();
    alone.heard(status, step(1));
    alone.heard(status, step(2));
    assert_eq!(alone.answer(step(3), PATIENCE), Answer::NoOne);
}

#[test]
fn an_answer_older_than_the_last_changes_nothing() {
    let mut awaited = Awaited::default();
    let status = "alpha.estimator/status";
    awaited.heard(status, step(4));
    awaited.heard(status, step(5));
    awaited.heard(status, step(3));
    assert_eq!(awaited.answer(step(6), AT_ONCE), Answer::Wait);
    awaited.heard(status, step(6));
    assert_eq!(awaited.answer(step(6), AT_ONCE), Answer::Go);
}
