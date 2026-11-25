//! The lock-out's clocks and the pressures it anchors the barometer again at.
use triq_algorithm_estimators::lockout::LockOut;
use triq_algorithm_estimators::readings::{Kind, Reading};
use triq_message_types::Barometer;

fn pressure(time: f64, pressure: f64) -> Reading {
    Reading::Barometer(Barometer { time, pressure, temperature: 280.0 })
}

#[test]
fn the_pressures_it_anchors_again_at_are_the_newest_refused_since_one_was_taken() {
    // Five pressures are refused, then one is put in, then five more are refused: the barometer is
    // anchored again at the newest of the five since the one put in, never at those before it,
    // which tell of the weather before the barometer was right again, nor at the oldest.
    let mut lockout = LockOut::default();
    for second in 0..5 {
        lockout.refused(&pressure(f64::from(second), 80_000.0 + f64::from(second)), 5.0);
    }
    lockout.taken(Kind::Barometer);
    for second in 10..15 {
        lockout.refused(&pressure(f64::from(second), 85_000.0 + f64::from(second)), 5.0);
    }
    assert_eq!(lockout.newest_pressures(3), &[(12.0, 85_012.0), (13.0, 85_013.0), (14.0, 85_014.0)]);
    assert_eq!(lockout.newest_pressures(100).len(), 5);
}

#[test]
fn every_reading_of_a_kind_refused_for_lost_after_says_since_when_and_one_put_in_starts_its_clock_again() {
    let mut lockout = LockOut::default();
    assert_eq!(lockout.refused(&pressure(1.0, 85_000.0), 5.0), None);
    assert_eq!(lockout.refused(&pressure(5.5, 85_000.0), 5.0), None);
    assert_eq!(lockout.refused(&pressure(6.0, 85_000.0), 5.0), Some(1.0));
    lockout.taken(Kind::Barometer);
    assert_eq!(lockout.refused(&pressure(7.0, 85_000.0), 5.0), None);
    assert_eq!(lockout.refused(&pressure(12.0, 85_000.0), 5.0), Some(7.0));
}
