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
use triq_models::earth::{GRAVITY, Origin};

pub fn standing() -> Truth {
    Truth::still(DVec3::new(3.0, 2.0, -1.0), attitude(0.0, 0.0, 0.7))
}

/// Sixteen times the mean of sixteen draws of χ² with twelve degrees of freedom is χ² with 192.
/// Its 0.05% and 99.95% points, worked out by bisection on its regularised incomplete gamma
/// function, over sixteen. A filter whose covariance is right is outside this band one time in a
/// thousand at any one time, and at one of five times at most one in 200.
pub const BAND: (f64, f64) = (8.374, 16.443);

/// The same for one state: χ² with sixteen degrees of freedom, over sixteen.
pub const ONE_STATE_BAND: (f64, f64) = (0.221, 2.582);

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

/// What sixteen runs measure, each ten minutes of a flight with the default settings, on sensors
/// made as the sensors crate makes them at its defaults: at each time, the mean over the runs of
/// the NEES of the covariance it reports, against the truth; of the filter's own, against the
/// receiver's and the barometer's own accounts; and of down's error squared over the variance it
/// reports for down, against the truth.
struct OnTheSensors {
    times: Vec<f64>,
    reported: Vec<f64>,
    own: Vec<f64>,
    down: Vec<f64>,
}

/// The sensors crate's errors at its defaults, every one, with the IMU read at 200 Hz. The IMU's
/// errors are densities, so read at 200 Hz it is the same IMU, and the estimator's defaults are as
/// right for it. The accelerometer's bias, drawn from ±0.05 m/s², the filter counts and does not
/// estimate; its walk, 2e-4 m/s² per √s, it does not count.
pub fn this_workspaces_sensors() -> Errors {
    Errors::sensors_crates(200.0)
}

/// Flights to fly ten minutes on this workspace's sensors: hovering; cruising at 5 m/s; swaying;
/// and turning steadily at 5 m/s, at 1 rad/s banked 27° and at 2 rad/s banked 45°, where a tilt
/// that the accelerometer's bias leaves off, held against the turn, reads as an error of the
/// gyroscope's bias.
pub const ON_THE_SENSORS: [(&str, Flying); 5] = [
    ("hovering", Flight::still),
    ("cruising", |start| cruising(start, 5.0)),
    ("swaying", swaying),
    ("turning at 1 rad/s", |start| circling(start, 5.0, 1.0)),
    ("turning at 2 rad/s", |start| circling(start, 5.0, 2.0)),
];

/// The runs are long, and three tests read them: each flight is flown once, sixteen times, and
/// read at 10 s and at every minute.
///
/// Each is read half way between two fixes. This workspace's receiver has no white noise, so
/// a fix is exactly its account of where the vehicle is, and as it is taken the filter, which
/// allows each fix its centimetre, is surer of north and east than it says: its error then is a
/// fiftieth of its variance, where between fixes the receiver's wandering makes most of both.
fn on_this_workspaces_sensors(flight: usize) -> &'static OnTheSensors {
    static MEASURED: [OnceLock<OnTheSensors>; ON_THE_SENSORS.len()] = [const { OnceLock::new() }; ON_THE_SENSORS.len()];
    MEASURED[flight].get_or_init(|| {
        let (_, flying) = ON_THE_SENSORS[flight];
        let times: Vec<f64> =
            [10.0].into_iter().chain((1..=10).map(|minute| 60.0 * f64::from(minute))).map(|time| time + 0.05).collect();
        let each: Vec<Vec<[f64; 3]>> = std::thread::scope(|scope| {
            let threads: Vec<_> = (0..16)
                .map(|seed| {
                    let times = &times;
                    scope.spawn(move || {
                        let sensors = Sensors::noisy(Origin::default(), this_workspaces_sensors(), seed + 1);
                        let mut run = Run::new(RoscopterSettings::default(), sensors, flying(standing()), 200);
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

/// The times of 10 s, a minute, five and ten, of those measured.
const READ_AT: [usize; 4] = [0, 1, 5, 10];

#[test]
fn on_this_workspaces_sensors_its_errors_are_what_it_reports_in_every_flight() {
    // Against the truth: north and east are off by the receiver's own slow error, 1.56 m, and down
    // by the barometer's account, off by the receiver's 2.97 m where it was anchored and the walk
    // of its bias since; the tilt and the yaw by what the accelerometer's bias makes of them. The
    // covariance it reports has them all, at 10 s, a minute, five and ten. Without the bias
    // counted, the mean NEES was 26 to 34 hovering, cruising and swaying, and 40, 161, 262 and 258
    // turning at 1 rad/s, 49, 228, 559 and 688 at 2 rad/s.
    for (flight, (name, _)) in ON_THE_SENSORS.iter().enumerate() {
        let measured = on_this_workspaces_sensors(flight);
        for at in READ_AT {
            let (time, nees) = (measured.times[at], measured.reported[at]);
            assert!(BAND.0 < nees && nees < BAND.1, "{name}, at {time} s: the mean NEES is {nees}");
        }
    }
}

#[test]
fn on_this_workspaces_sensors_its_own_covariance_is_of_its_error_against_the_receivers_and_the_barometers_account() {
    // The filter's own covariance is of its error against where the receiver and the barometer
    // put the vehicle: what makes one reading differ from the next, not what they are all off by.
    for (flight, (name, _)) in ON_THE_SENSORS.iter().enumerate() {
        let measured = on_this_workspaces_sensors(flight);
        for at in READ_AT {
            let (time, nees) = (measured.times[at], measured.own[at]);
            assert!(BAND.0 < nees && nees < BAND.1, "{name}, at {time} s: the mean NEES is {nees}");
        }
    }
}

#[test]
fn on_this_workspaces_sensors_down_is_as_sure_as_it_reports_for_ten_minutes() {
    // The barometer's bias walks at 1 Pa/√s, 0.095 m/√s at the origin: ten minutes on, 2.3 m of
    // its own, against the 2.97 m of the receiver's where it was anchored.
    let measured = on_this_workspaces_sensors(2);
    for (time, nees) in measured.times.iter().zip(&measured.down) {
        assert!(ONE_STATE_BAND.0 < *nees && *nees < ONE_STATE_BAND.1, "at {time} s down's mean NEES is {nees}");
    }
}

#[test]
fn with_its_receiver_silent_for_20_s_it_is_as_sure_as_it_says_and_refuses_no_fix_when_it_returns() {
    // Hovering on this workspace's sensors, the receiver is silent from a minute in for 20 s:
    // the accelerometer's bias, which a fix no longer holds, moves the velocity and the tilt, and
    // the covariance has it, so that five, ten, fifteen and twenty seconds on the mean NEES of 32
    // runs is in its band, and when the fixes return not one of them is refused.
    let runs: Vec<(Vec<f64>, u64)> = std::thread::scope(|scope| {
        let threads: Vec<_> = (0..32)
            .map(|seed| {
                scope.spawn(move || {
                    let sensors = Sensors::noisy(Origin::default(), this_workspaces_sensors(), seed + 1);
                    let mut run = Run::new(RoscopterSettings::default(), sensors, Flight::still(standing()), 200);
                    run.fly(60.0);
                    run.fixes = false;
                    let nees = (0..4)
                        .map(|_| {
                            run.fly(5.0);
                            run.nees()
                        })
                        .collect();
                    let before = run.step().status.rejected_gnss;
                    run.fixes = true;
                    let after = run.fly(10.0).pop().unwrap().1.status.rejected_gnss;
                    (nees, after - before)
                })
            })
            .collect();
        threads.into_iter().map(|thread| thread.join().unwrap()).collect()
    });
    // 32 times the mean of 32 draws of χ² with 12 degrees of freedom is χ² with 384: its 0.05%
    // and 99.95% points, over 32, as BAND's are worked out.
    let band = (9.353, 15.056);
    for at in 0..4 {
        let nees = runs.iter().map(|(nees, _)| nees[at]).sum::<f64>() / 32.0;
        assert!(band.0 < nees && nees < band.1, "{} s silent: the mean NEES is {nees}", 5 * (at + 1));
    }
    let refused: Vec<u64> = runs.iter().map(|(_, refused)| *refused).collect();
    assert!(refused.iter().all(|refused| *refused == 0), "{refused:?}");
}

#[test]
fn on_sensors_with_no_accelerometer_bias_it_claims_no_state_more_than_six_times_its_error() {
    // Counting a bias the accelerometer does not have, it claims a tilt and a yaw less sure than
    // they are, as the bias would leave them; but no state by more than a mean of its error
    // squared over its variance of 0.03, a deviation six times its error, and the whole still in
    // its band. Hovering, swaying and turning at 1 rad/s on this workspace's sensors without the
    // accelerometer's bias, at 10 s, a minute and five, the least was 0.06, of the yaw hovering.
    let flights: [(&str, Flying); 3] = [ON_THE_SENSORS[0], ON_THE_SENSORS[2], ON_THE_SENSORS[3]];
    for (name, flying) in flights {
        let times = [10.05, 60.05, 300.05];
        let runs: Vec<Vec<(f64, Vec<f64>)>> = std::thread::scope(|scope| {
            let threads: Vec<_> = (0..16)
                .map(|seed| {
                    scope.spawn(move || {
                        let errors = Errors {
                            accelerometer_bias_range: 0.0,
                            accelerometer_bias_walk: 0.0,
                            ..this_workspaces_sensors()
                        };
                        let sensors = Sensors::noisy(Origin::default(), errors, seed + 1);
                        let mut run = Run::new(RoscopterSettings::default(), sensors, flying(standing()), 200);
                        let mut now = 0.0;
                        times
                            .iter()
                            .map(|time| {
                                run.fly(time - now);
                                now = *time;
                                let (error, covariance) = (run.error(), run.estimator.covariance().unwrap());
                                (
                                    run.nees(),
                                    (0..12).map(|state| error[state].powi(2) / covariance[(state, state)]).collect(),
                                )
                            })
                            .collect()
                    })
                })
                .collect();
            threads.into_iter().map(|thread| thread.join().unwrap()).collect()
        });
        for (at, time) in times.iter().enumerate() {
            let nees = runs.iter().map(|run| run[at].0).sum::<f64>() / 16.0;
            assert!(BAND.0 < nees && nees < BAND.1, "{name}, at {time} s: the mean NEES is {nees}");
            for state in 0..12 {
                let share = runs.iter().map(|run| run[at].1[state]).sum::<f64>() / 16.0;
                assert!(share > 0.03, "{name}, at {time} s: state {state}'s mean share is {share}");
            }
        }
    }
}

/// A flight from where it starts.
pub type Flying = fn(Truth) -> Flight;

/// Flights to lose the IMU's readings in: hovering; cruising at 5 m/s; turning at 1 rad/s, banked
/// 27°; and tossing, turning at up to 1.4 rad/s every way.
const FLIGHTS: [(&str, Flying); 4] = [
    ("hovering", Flight::still),
    ("cruising", |start| cruising(start, 5.0)),
    ("turning", |start| turning(start, 5.0, 1.0)),
    ("tossing", tossing),
];

/// The mean NEES at the reading after a gap, and each state's mean share of it, its error squared
/// over its variance.
struct AfterAGap {
    nees: f64,
    shares: Vec<f64>,
}

/// One run's NEES and shares at the reading after a gap, if it has an estimate then, and its answers.
type OneGap = (Option<(f64, Vec<f64>)>, Vec<Answer>);

/// What sixteen runs on white sensors make of a gap: flying `flight`, the IMU's readings are lost
/// after the one of 5 s and 0.4125 s more for each run, `lost` of them at 400 Hz, while the
/// others read on, so that the gaps fall at sixteen moments of the flight over 6.6 s, and what the
/// hold misses is as the flight's change is over them, not as it is at one moment. The mean NEES
/// at the reading after the gap and each state's share, if there is an estimate then; and each
/// run's answers, from the one before the gap to three seconds after it.
fn across_a_gap(flight: Flying, lost: u64) -> (Option<AfterAGap>, Vec<Vec<Answer>>) {
    let runs: Vec<OneGap> = std::thread::scope(|scope| {
        let threads: Vec<_> = (0..16)
            .map(|seed| {
                scope.spawn(move || {
                    let settings = for_white_sensors();
                    let errors = Errors::as_settings_say(&settings, 400.0);
                    let sensors = Sensors::noisy(Origin::default(), errors, seed + 1);
                    let mut run = Run::new(settings, sensors, flight(standing()), 400);
                    let before = run.fly(5.0025 + seed as f64 * 0.4125).pop().unwrap().1;
                    run.lose_imu_readings(lost);
                    let after = run.step();
                    let measured = after.estimate.map(|_| {
                        let (error, covariance) = (run.error(), run.estimator.covariance().unwrap());
                        (run.nees(), (0..12).map(|state| error[state].powi(2) / covariance[(state, state)]).collect())
                    });
                    let answers = [before, after].into_iter().chain(run.fly(3.0).into_iter().map(|(_, answer)| answer));
                    (measured, answers.collect())
                })
            })
            .collect();
        threads.into_iter().map(|thread| thread.join().unwrap()).collect()
    });
    let measured: Option<Vec<(f64, Vec<f64>)>> = runs.iter().map(|(measured, _)| measured.clone()).collect();
    let after = measured.map(|each| AfterAGap {
        nees: each.iter().map(|(nees, _)| nees).sum::<f64>() / 16.0,
        shares: (0..12).map(|state| each.iter().map(|(_, shares)| shares[state]).sum::<f64>() / 16.0).collect(),
    });
    (after, runs.into_iter().map(|(_, answers)| answers).collect())
}

#[test]
fn across_a_gap_up_to_the_longest_it_is_no_surer_than_it_should_be_and_refuses_nothing() {
    // Gaps of 0.05 s, 0.1975 s and the longest, 0.2 s, between two IMU readings. The held
    // reading's error is one for the whole gap, and the hold misses what the vehicle does in it:
    // at the reading after the gap the mean NEES is in the band, or below it where the jerk and
    // the angular acceleration it allows are more than the flight's, as they are of a flight that
    // does not change them. Nor is any state claimed far surer than it is: hovering, cruising and
    // turning steadily, which change nothing, no state's mean share is under 0.01, a deviation ten
    // times its error (the least is 0.020, of the pitch hovering, after 0.2 s), and tossing, whose
    // change the defaults are the deviations of, none is under 0.25 (the least is 0.41). The
    // reference legs' most, a jerk of 20 m/s³ and 10 rad/s² taken for deviations, claimed a hover's
    // attitude after 0.2 s at under a hundredth of a share. Nothing is refused, in the gap or after
    // it, and nothing is taken for the truth.
    for (name, flight) in FLIGHTS {
        let least = if name == "tossing" { 0.25 } else { 0.01 };
        for lost in [19, 78, 79] {
            let gap = f64::from(lost as u32 + 1) / 400.0;
            let (after, runs) = across_a_gap(flight, lost);
            let AfterAGap { nees, shares } =
                after.unwrap_or_else(|| panic!("{name}: no estimate after a gap of {gap} s"));
            assert!(nees < BAND.1, "{name}: after a gap of {gap} s the mean NEES is {nees}");
            for (state, share) in shares.iter().enumerate() {
                assert!(*share > least, "{name}: after a gap of {gap} s state {state}'s mean share is {share}");
            }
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
        let (after, runs) = across_a_gap(flight, 80);
        assert!(after.is_none(), "{name}");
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

/// The root mean square, over a minute from 5 s, of how fast the specific force and the rates
/// along the body change in `flight`, on each axis: its jerk, m/s³, and its angular acceleration,
/// rad/s², by differences a millisecond apart.
fn changes(flight: Flying) -> ([f64; 3], [f64; 3]) {
    let mut flight = flight(standing());
    let along =
        |truth: &Truth| (truth.attitude.inverse() * (truth.acceleration - DVec3::new(0.0, 0.0, GRAVITY)), truth.rates);
    flight.to(5.0);
    let (mut force, mut rates) = along(&flight.truth);
    let (mut jerk, mut angular, mut count) = (DVec3::ZERO, DVec3::ZERO, 0.0);
    for step in 1..=60_000 {
        flight.to(5.0 + f64::from(step) * 1e-3);
        let (now_force, now_rates) = along(&flight.truth);
        let (j, a) = ((now_force - force) / 1e-3, (now_rates - rates) / 1e-3);
        (jerk, angular, count) = (jerk + j * j, angular + a * a, count + 1.0);
        (force, rates) = (now_force, now_rates);
    }
    ((jerk / count).to_array().map(f64::sqrt), (angular / count).to_array().map(f64::sqrt))
}

#[test]
fn the_gaps_change_by_default_is_the_most_the_flights_flown_here_change_as_a_deviation() {
    // What a held reading misses is a deviation, not a most. Of the flights these tests fly,
    // hovering, cruising and turning steadily change neither along the body, swaying and
    // manoeuvring change the specific force by up to 2.0 m/s³ and the rates by up to 0.19 rad/s²
    // in the mean square, and tossing by 5.9 m/s³ and 1.28 rad/s² about its front, its most at
    // any moment 12.3 m/s³ and 1.8 rad/s². The defaults are tossing's, on its largest axis: no
    // flight here changes more, as a deviation, on any axis.
    let settings = RoscopterSettings::default();
    let flights: [Flying; 7] = [
        Flight::still,
        |start| cruising(start, 5.0),
        |start| circling(start, 5.0, 1.0),
        |start| turning(start, 5.0, 1.0),
        swaying,
        manoeuvring,
        tossing,
    ];
    let (mut jerk, mut angular) = (0.0f64, 0.0f64);
    for flight in flights {
        let (each_jerk, each_angular) = changes(flight);
        jerk = each_jerk.into_iter().fold(jerk, f64::max);
        angular = each_angular.into_iter().fold(angular, f64::max);
    }
    assert!((5.8..6.0).contains(&jerk) && (1.2..1.3).contains(&angular), "{jerk} m/s³, {angular} rad/s²");
    assert!(settings.jerk >= jerk && settings.jerk < 1.1 * jerk, "{} against {jerk}", settings.jerk);
    assert!(settings.angular_acceleration >= angular && settings.angular_acceleration < 1.1 * angular);
}

/// A thousand times the mean of a thousand draws of χ² with twelve degrees of freedom is χ² with
/// 12 000: its 0.05% and 99.95% points, over a thousand.
const STARTS_BAND: (f64, f64) = (11.497, 12.516);

/// The mean, over a thousand starts on sensors as the default settings say, of the start's own
/// NEES: of its covariance against its error from the receiver's and the barometer's accounts, at
/// the IMU reading it finds itself at.
fn mean_starting_nees(flight: Flying) -> f64 {
    mean_starting_nees_with(flight, &RoscopterSettings::default())
}

/// The same, with `settings`, on sensors as they say.
fn mean_starting_nees_with(flight: Flying, settings: &RoscopterSettings) -> f64 {
    let each: Vec<f64> = std::thread::scope(|scope| {
        let threads: Vec<_> = (0..10u64)
            .map(|thread| {
                scope.spawn(move || {
                    (0..100u64)
                        .map(|run| {
                            let errors = Errors::as_settings_say(settings, 400.0);
                            let sensors = Sensors::noisy(Origin::default(), errors, 100 * thread + run + 1);
                            let mut run = Run::new(settings.clone(), sensors, flight(standing()), 400);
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

#[test]
fn a_starts_covariance_has_what_the_gyroscopes_noise_turned_its_readings_by() {
    // With a gyroscope twenty times as noisy as this workspace's, what its white noise turned the
    // readings the start's means are made of by, a walk over the window of N²·T/3 a side on the
    // whole, is the most of the start's attitude's variance: a thousand starts at rest have the
    // mean NEES of a covariance that is right. Counted as N²·T/2, the walk's at its end, they would
    // be under the band.
    let settings = RoscopterSettings { gyroscope_noise: 20.0 * 0.00113, ..RoscopterSettings::default() };
    let nees = mean_starting_nees_with(Flight::still, &settings);
    assert!(STARTS_BAND.0 < nees && nees < STARTS_BAND.1, "the start's mean NEES is {nees}");
}
