//! Whether the estimator is as sure as it says: its errors against the covariance it reports, and
//! the filter's own against the sensors' own accounts, averaged over sixteen runs with different
//! errors, on sensors with white noise alone and on sensors made as this workspace's are.
use crate::source::{
    Errors, Flight, Run, Sensors, Truth, attitude, circling, climbing, cruising, manoeuvring, swaying, tossing, turning,
};
use glam::DVec3;
use std::sync::OnceLock;
use triq_algorithm_estimators::{Answer, RoscopterSettings};
use triq_message_types::EstimatorStatus;
use triq_models::earth::Origin;

fn standing() -> Truth {
    Truth::still(DVec3::new(3.0, 2.0, -1.0), attitude(0.0, 0.0, 0.7))
}

/// Sixteen times the mean of sixteen draws of χ² with twelve degrees of freedom is χ² with 192.
/// Its 0.05% and 99.95% points, worked out by bisection on its regularised incomplete gamma
/// function, over sixteen. A filter whose covariance is right is outside this band one time in a
/// thousand at any one time, and at one of five times at most one in 200.
const BAND: (f64, f64) = (8.374, 16.443);

/// The same for one state: χ² with sixteen degrees of freedom, over sixteen.
const ONE_STATE_BAND: (f64, f64) = (0.221, 2.582);

/// The settings of an estimator whose sensors have white noise alone, as the first trials' do:
/// the defaults, with no slow error of the receiver and no walk of the barometer's bias or the
/// gyroscope's.
fn for_white_sensors() -> RoscopterSettings {
    RoscopterSettings {
        gnss_horizontal_sigma: 0.0,
        gnss_vertical_sigma: 0.0,
        barometer_bias_walk: 0.0,
        gyroscope_bias_walk: 0.0,
        ..RoscopterSettings::default()
    }
}

/// A flight to test the estimator's consistency in, on sensors with white noise as its settings
/// say.
#[derive(Clone, Copy)]
struct Trial {
    flight: Flying,
    /// The IMU's rate, and the world's steps a second.
    hz: u64,
    world: u64,
    /// When the receiver stops, if it does.
    fixes_stop: Option<f64>,
}

impl Trial {
    fn at(flight: Flying) -> Self {
        Self { flight, hz: 400, world: 400, fixes_stop: None }
    }
}

/// The mean of the normalised estimation error squared, with the covariance it reports, over
/// sixteen runs with different noise, at each of `times`, for the estimator flying `trial`, every
/// sensor as noisy as the settings say from the first reading.
fn mean_nees(trial: Trial, times: &[f64]) -> Vec<f64> {
    let runs = 16;
    let Trial { flight, hz, world, fixes_stop } = trial;
    let each: Vec<Vec<f64>> = std::thread::scope(|scope| {
        let threads: Vec<_> = (0..runs)
            .map(|seed| {
                scope.spawn(move || {
                    let settings = for_white_sensors();
                    let errors = Errors::as_settings_say(&settings, hz as f64);
                    let sensors = Sensors::noisy(Origin::default(), errors, seed + 1);
                    let mut run = Run::on_a_world(settings, sensors, flight(standing()), world, hz as f64);
                    run.find(2.0);
                    let mut now = run.flight.truth.time;
                    times
                        .iter()
                        .map(|time| {
                            if let Some(stop) = fixes_stop.filter(|stop| now < *stop && *stop < *time) {
                                run.fly(stop - now);
                                (run.fixes, now) = (false, stop);
                            }
                            run.fly(time - now);
                            now = *time;
                            run.nees()
                        })
                        .collect()
                })
            })
            .collect();
        threads.into_iter().map(|thread| thread.join().unwrap()).collect()
    });
    (0..times.len()).map(|at| each.iter().map(|run| run[at]).sum::<f64>() / runs as f64).collect()
}

#[test]
fn at_rest_with_noise_the_errors_are_what_the_covariance_says() {
    let times = [5.0, 10.0, 20.0, 30.0];
    for (time, nees) in times.iter().zip(mean_nees(Trial::at(Flight::still), &times)) {
        assert!(BAND.0 < nees && nees < BAND.1, "at {time} s the mean NEES is {nees}");
    }
}

#[test]
fn in_flight_with_noise_the_errors_are_what_the_covariance_says() {
    let times = [5.0, 10.0, 20.0, 30.0];
    for (time, nees) in times.iter().zip(mean_nees(Trial::at(manoeuvring), &times)) {
        assert!(BAND.0 < nees && nees < BAND.1, "at {time} s the mean NEES is {nees}");
    }
}

#[test]
fn in_flight_at_100_and_200_hz_the_errors_are_what_the_covariance_says() {
    let times = [5.0, 10.0, 20.0, 30.0];
    for hz in [100, 200] {
        for (time, nees) in times.iter().zip(mean_nees(Trial { hz, world: hz, ..Trial::at(manoeuvring) }, &times)) {
            assert!(BAND.0 < nees && nees < BAND.1, "at {hz} Hz and {time} s the mean NEES is {nees}");
        }
    }
}

#[test]
fn with_an_imu_whose_rate_does_not_divide_the_worlds_the_errors_are_what_the_covariance_says() {
    // An IMU of 400 Hz on a world of 1000 Hz reads 3 ms and 2 ms apart; of 300 Hz on a world of
    // 400 Hz, 5 ms and 2.5; of 250 Hz, 5 and 2.5; of 150 Hz, 7.5 and 5. Each reading is the mean
    // over its own interval, none is a gap, and it is as sure as an IMU read evenly makes it.
    let times = [5.0, 10.0, 20.0, 30.0];
    for (world, hz) in [(1000, 400), (400, 300), (400, 250), (400, 150)] {
        let trial = Trial { hz, world, ..Trial::at(manoeuvring) };
        for (time, nees) in times.iter().zip(mean_nees(trial, &times)) {
            assert!(BAND.0 < nees && nees < BAND.1, "{hz} Hz on {world} Hz, at {time} s: the mean NEES is {nees}");
        }
    }
}

#[test]
fn at_rest_when_the_fixes_stop_the_errors_are_still_what_the_covariance_says() {
    // No fix from 10 s on: position, velocity and tilt are held by nothing but the IMU, and
    // their covariance grows as theirs do; the heading holds the yaw. Five, ten and twenty
    // seconds on, the mean NEES is in the band, as before the fixes stopped. (Thirty seconds on
    // it is not: see the README's limits.)
    let times = [15.0, 20.0, 30.0];
    for (time, nees) in
        times.iter().zip(mean_nees(Trial { fixes_stop: Some(10.0), ..Trial::at(Flight::still) }, &times))
    {
        assert!(BAND.0 < nees && nees < BAND.1, "at {time} s the mean NEES is {nees}");
    }
}

/// What sixteen runs measure, each ten minutes of the swaying flight with the default settings,
/// on sensors made as the sensors crate makes them at its defaults: at each minute, the mean over
/// the runs of the NEES of the covariance it reports, against the truth; of the filter's own,
/// against the receiver's and the barometer's own accounts; and of down's error squared over the
/// variance it reports for down, against the truth.
struct OnTheSensors {
    times: Vec<f64>,
    reported: Vec<f64>,
    own: Vec<f64>,
    down: Vec<f64>,
}

/// The sensors crate's errors at its defaults, but for the accelerometer's bias, with the IMU read
/// at 200 Hz. Twelve states have no state for the accelerometer's bias, and it is a limit of this
/// filter: drawn from ±0.05 m/s², it takes the tilt and, through the field's dip, the yaw away
/// from the truth by what the filter takes for knowledge; the README has what it does to these
/// numbers. The IMU's errors are densities, so read at 200 Hz it is the same IMU, and the
/// estimator's defaults are as right for it; ten minutes of it, unoptimised, take half as long.
fn this_workspaces_sensors() -> Errors {
    Errors { accelerometer_bias_range: 0.0, accelerometer_bias_walk: 0.0, ..Errors::sensors_crates(200.0) }
}

/// The runs are long, and three tests read them: they are flown once.
///
/// Each is read half way between two fixes. This workspace's receiver has no white noise, so
/// a fix is exactly its account of where the vehicle is, and as it is taken the filter, which
/// allows each fix its centimetre, is surer of north and east than it says: its error then is a
/// fiftieth of its variance, where between fixes the receiver's wandering makes most of both.
fn on_this_workspaces_sensors() -> &'static OnTheSensors {
    static MEASURED: OnceLock<OnTheSensors> = OnceLock::new();
    MEASURED.get_or_init(|| {
        let times: Vec<f64> = (1..=10).map(|minute| 60.0 * f64::from(minute) + 0.05).collect();
        let each: Vec<Vec<[f64; 3]>> = std::thread::scope(|scope| {
            let threads: Vec<_> = (0..16)
                .map(|seed| {
                    let times = &times;
                    scope.spawn(move || {
                        let sensors = Sensors::noisy(Origin::default(), this_workspaces_sensors(), seed + 1);
                        let mut run = Run::new(RoscopterSettings::default(), sensors, swaying(standing()), 200);
                        let mut now = 0.0;
                        times
                            .iter()
                            .map(|time| {
                                run.fly(time - now);
                                now = *time;
                                let down = run.error()[2].powi(2) / run.estimator.covariance().unwrap()[(2, 2)];
                                [run.nees(), run.own_nees(), down]
                            })
                            .collect()
                    })
                })
                .collect();
            threads.into_iter().map(|thread| thread.join().unwrap()).collect()
        });
        let mean = |which: usize| -> Vec<f64> {
            (0..times.len()).map(|at| each.iter().map(|run| run[at][which]).sum::<f64>() / 16.0).collect()
        };
        OnTheSensors { reported: mean(0), own: mean(1), down: mean(2), times }
    })
}

#[test]
fn on_this_workspaces_sensors_for_five_minutes_its_errors_are_what_it_reports() {
    // Against the truth: north and east are off by the receiver's own slow error, 1.56 m, and down
    // by the barometer's account, off by the receiver's 2.97 m where it was anchored and the walk
    // of its bias since. The covariance it reports has them.
    let measured = on_this_workspaces_sensors();
    for (time, nees) in measured.times.iter().zip(&measured.reported).take(5) {
        assert!(BAND.0 < *nees && *nees < BAND.1, "at {time} s the mean NEES is {nees}");
    }
}

#[test]
fn on_this_workspaces_sensors_its_own_covariance_is_of_its_error_against_the_receivers_and_the_barometers_account() {
    // The filter's own covariance is of its error against where the receiver and the barometer
    // put the vehicle: what makes one reading differ from the next, not what they are all off by.
    let measured = on_this_workspaces_sensors();
    for (time, nees) in measured.times.iter().zip(&measured.own).take(5) {
        assert!(BAND.0 < *nees && *nees < BAND.1, "at {time} s the mean NEES is {nees}");
    }
}

#[test]
fn on_this_workspaces_sensors_down_is_as_sure_as_it_reports_for_ten_minutes() {
    // The barometer's bias walks at 1 Pa/√s, 0.095 m/√s at the origin: ten minutes on, 2.3 m of
    // its own, against the 2.97 m of the receiver's where it was anchored.
    let measured = on_this_workspaces_sensors();
    for (time, nees) in measured.times.iter().zip(&measured.down) {
        assert!(ONE_STATE_BAND.0 < *nees && *nees < ONE_STATE_BAND.1, "at {time} s down's mean NEES is {nees}");
    }
}

/// A flight from where it starts.
type Flying = fn(Truth) -> Flight;

/// Flights to lose the IMU's readings in: hovering; cruising at 5 m/s; turning at 1 rad/s, banked
/// 27°; and tossing, turning at up to 1.4 rad/s every way.
const FLIGHTS: [(&str, Flying); 4] = [
    ("hovering", Flight::still),
    ("cruising", |start| cruising(start, 5.0)),
    ("turning", |start| turning(start, 5.0, 1.0)),
    ("tossing", tossing),
];

/// What sixteen runs on white sensors make of a gap: flying `flight`, the IMU's readings are lost
/// after the one of 5 s, `lost` of them at 400 Hz, while the others read on. The mean NEES at the
/// reading after the gap, if there is an estimate then; and each run's answers, from the one before
/// the gap to three seconds after it.
fn across_a_gap(flight: Flying, lost: u64) -> (Option<f64>, Vec<Vec<Answer>>) {
    let runs: Vec<(Option<f64>, Vec<Answer>)> = std::thread::scope(|scope| {
        let threads: Vec<_> = (0..16)
            .map(|seed| {
                scope.spawn(move || {
                    let settings = for_white_sensors();
                    let errors = Errors::as_settings_say(&settings, 400.0);
                    let sensors = Sensors::noisy(Origin::default(), errors, seed + 1);
                    let mut run = Run::new(settings, sensors, flight(standing()), 400);
                    let before = run.fly(5.0025).pop().unwrap().1;
                    run.lose_imu_readings(lost);
                    let after = run.step();
                    let nees = after.estimate.map(|_| run.nees());
                    let answers = [before, after].into_iter().chain(run.fly(3.0).into_iter().map(|(_, answer)| answer));
                    (nees, answers.collect())
                })
            })
            .collect();
        threads.into_iter().map(|thread| thread.join().unwrap()).collect()
    });
    let nees: Option<Vec<f64>> = runs.iter().map(|(nees, _)| *nees).collect();
    (nees.map(|nees| nees.iter().sum::<f64>() / 16.0), runs.into_iter().map(|(_, answers)| answers).collect())
}

#[test]
fn across_a_gap_up_to_the_longest_it_is_no_surer_than_it_should_be_and_refuses_nothing() {
    // Gaps of 0.05 s, 0.1975 s and the longest, 0.2 s, between two IMU readings. The held
    // reading's error is one for the whole gap, and the hold misses what the vehicle does in it:
    // at the reading after the gap the mean NEES is in the band, or below it where the jerk and
    // the angular acceleration it allows are more than the flight's. Nothing is refused, in the
    // gap or after it, and nothing is taken for the truth.
    for (name, flight) in FLIGHTS {
        for lost in [19, 78, 79] {
            let gap = f64::from(lost as u32 + 1) / 400.0;
            let (nees, runs) = across_a_gap(flight, lost);
            let nees = nees.unwrap_or_else(|| panic!("{name}: no estimate after a gap of {gap} s"));
            assert!(nees < BAND.1, "{name}: after a gap of {gap} s the mean NEES is {nees}");
            for answers in runs {
                let (before, rest) = answers.split_first().unwrap();
                for answer in rest {
                    assert!(
                        answer.estimate.is_some() && answer.notes.is_empty(),
                        "{name}, {gap} s: {:?}",
                        answer.notes
                    );
                    let (status, then) = (&answer.status, &before.status);
                    let counts = |status: &EstimatorStatus| {
                        (status.rejected_gnss, status.rejected_barometer, status.rejected_magnetometer)
                    };
                    assert_eq!(counts(status), counts(then), "{name}, {gap} s, at {} s", status.time);
                }
            }
        }
    }
}

#[test]
fn a_gap_just_over_the_longest_starts_it_again_and_it_finds_itself_refusing_nothing_after() {
    // 0.2025 s between two IMU readings: the reading after starts the estimator again, and says
    // so. The readings of the others in the gap are older than where it starts again, and are
    // refused; from then on none is, and it finds itself again with the hundredth pressure.
    for (name, flight) in FLIGHTS {
        let (nees, runs) = across_a_gap(flight, 80);
        assert!(nees.is_none(), "{name}");
        for answers in runs {
            let after = &answers[1];
            assert!(after.notes.iter().any(|note| note.contains("longest gap")), "{name}: {:?}", after.notes);
            let found = answers.iter().skip(2).position(|answer| answer.estimate.is_some());
            assert!(found.is_some_and(|found| found < 440), "{name}: found again {found:?} readings after");
            for answer in &answers[2..] {
                assert!(answer.notes.is_empty(), "{name}: {:?}", answer.notes);
                assert_eq!(answer.status.rejected_gnss, after.status.rejected_gnss, "{name}");
            }
        }
    }
}

/// A thousand times the mean of a thousand draws of χ² with twelve degrees of freedom is χ² with
/// 12 000: its 0.05% and 99.95% points, over a thousand.
const STARTS_BAND: (f64, f64) = (11.497, 12.516);

/// The mean, over a thousand starts on sensors as the default settings say, of the start's own
/// NEES: of its covariance against its error from the receiver's and the barometer's accounts, at
/// the IMU reading it finds itself at.
fn mean_starting_nees(flight: Flying) -> f64 {
    let each: Vec<f64> = std::thread::scope(|scope| {
        let threads: Vec<_> = (0..10u64)
            .map(|thread| {
                scope.spawn(move || {
                    (0..100u64)
                        .map(|run| {
                            let settings = RoscopterSettings::default();
                            let errors = Errors::as_settings_say(&settings, 400.0);
                            let sensors = Sensors::noisy(Origin::default(), errors, 100 * thread + run + 1);
                            let mut run = Run::new(settings, sensors, flight(standing()), 400);
                            run.find(2.0);
                            run.own_nees()
                        })
                        .sum::<f64>()
                })
            })
            .collect();
        threads.into_iter().map(|thread| thread.join().unwrap()).collect()
    });
    each.iter().sum::<f64>() / 1000.0
}

#[test]
fn a_starts_covariance_is_what_its_errors_are_at_rest_cruising_climbing_and_in_a_turn() {
    // Its covariance is worked out from the noise of every reading it starts from, the window
    // they span and the bias, and is not typed: still, flying at 5 m/s, rising at 1 m/s and
    // accelerating up at 2 m/s², or turning at 0.5 rad/s at 10 m/s, banked 27°, the start's NEES
    // over a thousand starts is what a covariance that is right gives.
    let flights: [(&str, Flying); 4] = [
        ("at rest", Flight::still),
        ("cruising", |start| cruising(start, 5.0)),
        ("climbing", |start| climbing(start, 2.0)),
        ("turning", |start| circling(start, 10.0, 0.5)),
    ];
    for (name, flight) in flights {
        let nees = mean_starting_nees(flight);
        assert!(STARTS_BAND.0 < nees && nees < STARTS_BAND.1, "{name}: the start's mean NEES is {nees}");
    }
}
