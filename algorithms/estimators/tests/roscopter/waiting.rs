//! What it waits for, said: a receiver whose fixes come too late to be put in, and, while it
//! cannot find itself, a sensor that has not come.
use crate::source::{Flight, Run, Sensors, Truth, attitude};
use glam::DVec3;
use triq_algorithm_estimators::{Answer, RoscopterSettings};
use triq_models::earth::Origin;

fn standing() -> Truth {
    Truth::still(DVec3::new(3.0, 2.0, -1.0), attitude(0.0, 0.0, 0.7))
}

fn at_rest() -> Run {
    Run::new(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), 400)
}

/// Every note of `flown`, with the time of the IMU reading it came with.
fn notes(flown: &[(Truth, Answer)]) -> Vec<(f64, String)> {
    flown.iter().flat_map(|(truth, answer)| answer.notes.iter().map(|note| (truth.time, note.clone()))).collect()
}

#[test]
fn a_receiver_whose_fixes_come_after_the_next_imu_reading_cannot_be_used_and_it_says_so() {
    // The receiver's fixes come 3 ms after their time, as the sensors crate's receiver gives them
    // with a `latency` of 3 ms: after the IMU reading 2.5 ms after their time has been stepped to,
    // each is older than the time the estimator has reached, and is refused. It gathers none of
    // them to start from, and does not find itself. When every fix has been refused so for
    // `lost_after`, 5 s, it says so, once: what is wrong, and what would mend it.
    let mut run = at_rest();
    run.gnss_latency = 0.003;
    let flown = run.fly(12.0);
    assert!(flown.iter().all(|(_, answer)| answer.estimate.is_none()));
    let notes = notes(&flown);
    assert_eq!(notes.len(), 1, "{notes:?}");
    let (at, note) = &notes[0];
    assert!((5.0..5.11).contains(at), "said at {at} s");
    assert!(note.contains("receiver") && note.contains("late"), "{note}");
    assert_eq!(flown.last().unwrap().1.status.rejected_gnss, 120);
}

#[test]
fn a_fix_that_comes_with_the_next_imu_reading_is_put_in_at_its_time() {
    // 2.5 ms late, a fix comes with the IMU reading after its time, and is held before that
    // reading is stepped to: it is put in at its own time, none is refused, and it finds itself at
    // the IMU reading that brought the first fix after its hundred pressures.
    let mut run = at_rest();
    run.gnss_latency = 0.0025;
    let flown = run.fly(3.0);
    let first = flown.iter().position(|(_, answer)| answer.estimate.is_some()).unwrap();
    assert_eq!(flown[first].0.time, 1.0025);
    assert!(notes(&flown).is_empty(), "{:?}", notes(&flown));
    assert_eq!(flown.last().unwrap().1.status.rejected_gnss, 0);
}

#[test]
fn once_located_a_receiver_that_comes_late_is_said_once_and_again_when_it_comes_late_again() {
    // Found at rest, from 3 s the fixes come 3 ms late: from 8 s every one has been refused for
    // 5 s, and it says so once. From 10 s they come on time again, and are put in; from 12 s they
    // are late again, and from 17 s it says so again.
    let mut run = at_rest();
    run.fly(3.0);
    run.gnss_latency = 0.003;
    let late = run.fly(7.0);
    run.gnss_latency = 0.0;
    let on_time = run.fly(2.0);
    run.gnss_latency = 0.003;
    let late_again = run.fly(7.0);
    for (flown, from) in [(&late, 3.0), (&late_again, 12.0)] {
        let notes = notes(flown);
        assert_eq!(notes.len(), 1, "{notes:?}");
        let (at, note) = &notes[0];
        assert!((from + 5.0..from + 5.11).contains(at), "said at {at} s");
        assert!(note.contains("receiver") && note.contains("late"), "{note}");
    }
    assert!(notes(&on_time).is_empty(), "{:?}", notes(&on_time));
    let refused = |flown: &[(Truth, Answer)]| flown.last().unwrap().1.status.rejected_gnss;
    assert_eq!(refused(&on_time), refused(&late));
    assert!(on_time.iter().chain(&late_again).all(|(_, answer)| answer.estimate.is_some()));
}

#[test]
fn while_it_cannot_find_itself_it_names_the_sensor_that_has_not_come() {
    // Without the receiver, the barometer or the magnetometer it cannot find itself. When none of
    // that sensor's readings has come for `lost_after`, 5 s from its first IMU reading, it names
    // it, once.
    for missing in ["receiver", "barometer", "magnetometer"] {
        let mut run = at_rest();
        (run.fixes, run.pressures, run.fields) =
            (missing != "receiver", missing != "barometer", missing != "magnetometer");
        let flown = run.fly(12.0);
        assert!(flown.iter().all(|(_, answer)| answer.estimate.is_none()), "{missing}");
        let notes = notes(&flown);
        assert_eq!(notes.len(), 1, "{missing}: {notes:?}");
        let (at, note) = &notes[0];
        assert_eq!(*at, 5.0, "{missing}");
        assert!(note.contains(missing), "{missing}: {note}");
    }
}
