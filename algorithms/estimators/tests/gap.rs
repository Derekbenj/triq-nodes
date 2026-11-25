//! The IMU's usual interval, and what is a gap: the middle of its last nine intervals, which one
//! odd interval does not move, and a gap more than twice it.
use triq_algorithm_estimators::gap::Usual;

#[test]
fn the_usual_interval_is_the_middle_of_the_last_nine_and_of_fewer_while_there_are_fewer() {
    let mut usual = Usual::default();
    assert_eq!(usual.interval(), None);
    usual.add(0.005);
    assert_eq!(usual.interval(), Some(0.005));
    // Of two, the shorter; of three, the middle.
    usual.add(0.0025);
    assert_eq!(usual.interval(), Some(0.0025));
    usual.add(0.004);
    assert_eq!(usual.interval(), Some(0.004));
    // An IMU of 300 Hz on a world of 400 Hz reads 5, 2.5 and 2.5 ms apart.
    let mut usual = Usual::default();
    for interval in [0.005, 0.0025, 0.0025].repeat(5) {
        usual.add(interval);
    }
    assert_eq!(usual.interval(), Some(0.0025));
    // An IMU of 400 Hz that comes to read at 100 Hz: from the fifth interval of 10 ms of the last
    // nine, the middle one is 10 ms.
    let mut usual = Usual::default();
    for _ in 0..20 {
        usual.add(0.0025);
    }
    for _ in 0..4 {
        usual.add(0.01);
        assert_eq!(usual.interval(), Some(0.0025));
    }
    usual.add(0.01);
    assert_eq!(usual.interval(), Some(0.01));
}

#[test]
fn one_odd_interval_does_not_move_it() {
    let mut usual = Usual::default();
    for _ in 0..20 {
        usual.add(0.0025);
    }
    for odd in [1e-6, 1e-4, 0.2] {
        let mut odd_one = usual.clone();
        odd_one.add(odd);
        assert_eq!(odd_one.interval(), Some(0.0025), "{odd}");
    }
}

#[test]
fn a_gap_is_more_than_twice_the_usual_interval() {
    let mut usual = Usual::default();
    // Before it has an interval, nothing is a gap.
    assert!(!usual.gap(1.0));
    usual.add(0.0025);
    // Twice, but for the rounding of times that are each a number of a world's steps, is not a
    // gap: 3.005 − 3.0 is 0.004999999999999893 and 3.0075 − 3.0025 is 0.005000000000000338.
    for interval in [0.0025, 0.005, 3.005 - 3.0, 3.0075 - 3.0025] {
        assert!(!usual.gap(interval), "{interval}");
    }
    for interval in [0.0051, 0.0075, 0.2] {
        assert!(usual.gap(interval), "{interval}");
    }
}
