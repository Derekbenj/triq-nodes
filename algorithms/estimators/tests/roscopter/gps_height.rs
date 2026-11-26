//! The estimator that reads the GPS's altitude all the way: what it does that ROScopter's own does
//! not. Its down is the truth as the barometer and the receiver together know it, with the slow
//! error of each a state; whatever is not tested here it shares with ROScopter's own, flown beside
//! it in the other files.
use crate::consistency::{BAND, ON_THE_SENSORS, ONE_STATE_BAND, standing, this_workspaces_sensors};
use crate::source::{Errors, Flight, Run, Sensors};
use nalgebra::SVector;
use std::sync::OnceLock;
use triq_algorithm_estimators::model::{BAROMETER_ERROR, Down, RECEIVER_ERROR, STATES};
use triq_algorithm_estimators::{Roscopter, RoscopterSettings};
use triq_models::earth::{self, Origin};

/// A run of the estimator that has its down from the barometer and the receiver both.
fn both(settings: RoscopterSettings, sensors: Sensors, flight: Flight, hz: u64) -> Run {
    let mut run = Run::new(settings.clone(), sensors, flight, hz);
    run.estimator = Roscopter::with_down(Down::Both, settings).unwrap();
    run
}

/// How far the filter's down is from the truth.
fn down_error(run: &Run) -> f64 {
    run.estimator.filter().unwrap().state()[2] - run.flight.truth.position.z
}

/// The filter's error in all fourteen of its states, against what its covariance is of: north and
/// east against the receiver's account, down against the truth, and each slow error against what
/// that sensor's account of down is truly off by.
fn own_error(run: &mut Run) -> SVector<f64, STATES> {
    let truth = run.flight.truth;
    let (state, anchor) = (*run.estimator.filter().unwrap().state(), *run.estimator.anchor().unwrap());
    let mut error = SVector::<f64, STATES>::zeros();
    error.fixed_rows_mut::<12>(0).copy_from(&run.error());
    let receivers = run.sensors.receivers_account(&truth);
    (error[0], error[1]) = (state[0] - receivers.x, state[1] - receivers.y);
    let barometers = run.sensors.barometers_account(&truth, &anchor);
    error[BAROMETER_ERROR] = state[BAROMETER_ERROR] - (barometers - truth.position.z);
    error[RECEIVER_ERROR] = state[RECEIVER_ERROR] - (receivers.z - truth.position.z);
    error
}

#[test]
fn nothing_moves_its_down_but_the_vehicle_and_its_slow_errors_wander_as_their_sensors_do() {
    // North and east are the receiver's account still, and wander as it does. Down is the truth:
    // nothing is added to it. The barometer's error walks as its bias does, 1.5 Pa/√s over a
    // slope of −10.5 Pa/m; the receiver's, a Gauss–Markov error of 3 m and 800 s, moves as
    // 3·√(2/800) m/√s, and forgets itself over the 800 s. ROScopter's own is as it was.
    let settings = RoscopterSettings {
        gnss_horizontal_sigma: 2.0,
        gnss_vertical_sigma: 3.0,
        gnss_error_time_constant: 800.0,
        barometer_bias_walk: 1.5,
        gyroscope_bias_walk: 3e-5,
        ..RoscopterSettings::default()
    };
    let noise = settings.process_as(Down::Both, -10.5);
    let receivers = 2.0 * 2.0 * 2.0 / 800.0;
    let expected = [receivers, receivers, 0.0].into_iter().chain([0.0; 6]).chain([9e-10; 3]);
    for (state, variance) in expected.chain([(1.5f64 / 10.5).powi(2), 2.0 * 9.0 / 800.0]).enumerate() {
        assert!((noise.states[state] - variance).abs() < 1e-15, "state {state}: {}", noise.states[state]);
    }
    assert_eq!(noise.receiver_time_constant, 800.0);
    let roscopters = settings.process(-10.5);
    assert_eq!(settings.process_as(Down::Barometer, -10.5), roscopters);
    assert_eq!((roscopters.states[BAROMETER_ERROR], roscopters.states[RECEIVER_ERROR]), (0.0, 0.0));
    assert_eq!(roscopters.receiver_time_constant, f64::INFINITY);
}

#[test]
fn it_starts_as_unsure_of_down_as_the_receiver_is_of_its_altitude_and_sure_of_how_its_sensors_differ() {
    // Standing, with exact readings. Its down is the fixes', which the receiver may have 2.97 m
    // off: so may the estimate of each slow error be, which starts at nothing. But the receiver's
    // account of down, down and the receiver's error together, it knows to a fix's centimetre,
    // and the barometer's account, down and the barometer's error, to the mean pressure's noise,
    // a few centimetres. What it reports for down is the filter's own: there is no account to add.
    let mut run = both(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), 400);
    run.find(2.0);
    let filter = run.estimator.filter().unwrap();
    let (state, covariance) = (filter.state(), filter.covariance());
    assert!((state[2] + 1.0).abs() < 1e-3 && state[BAROMETER_ERROR].abs() < 1e-3, "{state}");
    assert!(state[RECEIVER_ERROR].abs() < 1e-3, "{state}");
    let receivers = 2.9666f64.powi(2);
    let together = |with: usize| covariance[(2, 2)] + 2.0 * covariance[(2, with)] + covariance[(with, with)];
    assert!((covariance[(2, 2)] / receivers - 1.0).abs() < 0.01, "{}", covariance[(2, 2)]);
    assert!((covariance[(RECEIVER_ERROR, RECEIVER_ERROR)] / receivers - 1.0).abs() < 0.01, "{covariance}");
    assert!((covariance[(BAROMETER_ERROR, BAROMETER_ERROR)] / receivers - 1.0).abs() < 0.01, "{covariance}");
    assert!(
        together(RECEIVER_ERROR) > 0.0 && together(RECEIVER_ERROR) < 0.02f64.powi(2),
        "{}",
        together(RECEIVER_ERROR)
    );
    assert!(
        together(BAROMETER_ERROR) > 0.0 && together(BAROMETER_ERROR) < 0.1f64.powi(2),
        "{}",
        together(BAROMETER_ERROR)
    );
    assert_eq!(run.estimator.covariance().unwrap()[(2, 2)], covariance[(2, 2)]);
}

/// The root of the mean square of the height's error, two minutes after each of sixteen
/// estimators found itself, hovering, with a receiver good to 2 cm level and 4 cm in height and
/// every sensor as noisy as the settings say.
fn height_error_with_a_good_receiver(down: Down) -> f64 {
    let squares: Vec<f64> = std::thread::scope(|scope| {
        let threads: Vec<_> = (0..16)
            .map(|seed| {
                scope.spawn(move || {
                    let settings = RoscopterSettings {
                        gnss_horizontal_sigma: 0.02,
                        gnss_vertical_sigma: 0.04,
                        ..RoscopterSettings::default()
                    };
                    let errors = Errors {
                        gnss_altitude_noise: settings.gnss_position_noise,
                        ..Errors::as_settings_say(&settings, 200.0)
                    };
                    let sensors = Sensors::noisy(Origin::default(), errors, seed + 1);
                    let mut run = Run::new(settings.clone(), sensors, Flight::still(standing()), 200);
                    run.estimator = Roscopter::with_down(down, settings).unwrap();
                    run.find(2.0);
                    run.fly(120.0);
                    down_error(&run).powi(2)
                })
            })
            .collect();
        threads.into_iter().map(|thread| thread.join().unwrap()).collect()
    });
    (squares.iter().sum::<f64>() / 16.0).sqrt()
}

#[test]
fn with_a_receiver_good_to_centimetres_its_height_is_too_where_the_barometers_alone_walks_off() {
    // The barometer's bias walks at 1 Pa/√s, which is 0.095 m/√s of height: about a metre in two
    // minutes, whatever the receiver is. ROScopter's own, which has its height from the barometer
    // alone, is that far off by then. This one reads the receiver's altitude, good to 4 cm, and
    // so is its height.
    let (both, barometers) =
        (height_error_with_a_good_receiver(Down::Both), height_error_with_a_good_receiver(Down::Barometer));
    assert!(both < 0.08, "reading the altitude, the height is {both} m off");
    assert!(barometers > 0.6, "on the barometer alone, the height is {barometers} m off");
}

/// Stand ten seconds on this workspace's sensors, and then be 20 m higher at once, as a vehicle
/// moved by hand in a physics world is, the barometer silent for the first `silent` seconds after:
/// how far down was from the truth before, and is twelve seconds after; and what the estimator
/// said in between.
fn moved_up(down: Down, silent: f64) -> (f64, f64, Vec<String>) {
    let settings = RoscopterSettings::default();
    let sensors = Sensors::noisy(Origin::default(), this_workspaces_sensors(), 3);
    let mut run = Run::new(settings.clone(), sensors, Flight::still(standing()), 200);
    run.estimator = Roscopter::with_down(down, settings).unwrap();
    run.fly(10.0);
    let before = down_error(&run);
    run.flight.truth.position.z -= 20.0;
    run.pressures = false;
    let mut flown = run.fly(silent);
    run.pressures = true;
    flown.extend(run.fly(12.0 - silent));
    let notes = flown.into_iter().flat_map(|(_, answer)| answer.notes).collect();
    (before, down_error(&run), notes)
}

#[test]
fn a_vehicle_moved_20_m_up_is_found_where_it_is() {
    // Every fix and every pressure is refused from then, for the five seconds of `lost_after`.
    // Then the pressures are taken for what the barometer is off by, and the fix for how high the
    // vehicle is, which leaves the barometer's account where the pressures put it. The height is
    // then as far from the truth as it was before the move, by the receiver's slow error, give or
    // take what that wanders in twelve seconds; and with those two ways back it is found: seven
    // seconds on, long enough to be locked out again, it has said nothing more.
    let (before, after, notes) = moved_up(Down::Both, 0.0);
    assert!((after - before).abs() < 1.5, "{before} m off before, {after} m after: {notes:?}");
    assert_eq!(notes.len(), 2, "{notes:?}");
    assert!(notes[0].contains("what the barometer is off by"), "{notes:?}");
    assert!(notes[1].contains("above where it had itself"), "{notes:?}");
}

#[test]
fn it_is_found_as_well_when_the_fix_is_taken_before_the_pressures() {
    // The barometer says nothing for half a second after the move, so its pressures have been
    // refused for five seconds half a second after the fixes have. The fix is taken first: down
    // is where the vehicle is, and the barometer's account, which the fix does not move, is still
    // where the vehicle was, so the pressures go on being refused until they are taken in their
    // turn. Then it is found, and says nothing more.
    let (before, after, notes) = moved_up(Down::Both, 0.5);
    assert!((after - before).abs() < 1.5, "{before} m off before, {after} m after: {notes:?}");
    assert_eq!(notes.len(), 2, "{notes:?}");
    assert!(notes[0].contains("above where it had itself"), "{notes:?}");
    assert!(notes[1].contains("what the barometer is off by"), "{notes:?}");
}

#[test]
fn roscopters_own_takes_a_vehicle_moved_20_m_up_for_a_change_in_the_weather() {
    // It has its height from the barometer alone: the fixes, whose altitude it does not read, go
    // in as before, and when every pressure has been refused for five seconds it anchors its
    // barometer again where it has itself. It stays 20 m under where the vehicle is.
    let (before, after, notes) = moved_up(Down::Barometer, 0.0);
    assert!((after - before - 20.0).abs() < 1.5, "{before} m off before, {after} m after: {notes:?}");
    assert!(notes.iter().any(|note| note.contains("it anchors the barometer again")), "{notes:?}");
}

#[test]
fn when_the_weather_changes_the_barometers_error_takes_it_and_the_height_stays() {
    // At rest with exact readings, from 3 s the air's pressure is 3 hPa higher at every height, as
    // ROScopter's own is flown: each pressure is refused, for the five seconds of `lost_after`.
    // Then what the barometer is off by is taken from the newest pressures: 300 Pa is 28.6 m of
    // down. The anchor is where it was, and down stays where the vehicle is.
    let mut run = both(RoscopterSettings::default(), Sensors::exact(Origin::default()), Flight::still(standing()), 400);
    run.fly(3.0);
    let anchor = *run.estimator.anchor().unwrap();
    let air = earth::air(Origin::default().altitude + 1.0).unwrap();
    run.sensors.weather = 1.0 + 300.0 / air.pressure;
    let flown = run.fly(5.0);
    assert!(flown.iter().all(|(_, answer)| answer.notes.is_empty()), "nothing is taken before 8 s");
    let (_, taken) = run.fly(0.0025).pop().unwrap();
    assert!(taken.notes.iter().any(|note| note.contains("what the barometer is off by")), "{:?}", taken.notes);
    assert_eq!(taken.status.rejected_barometer, 500);
    let off = run.estimator.filter().unwrap().state()[BAROMETER_ERROR];
    assert!((off - 28.6).abs() < 0.5, "{off} m");
    assert_eq!(*run.estimator.anchor().unwrap(), anchor);
    for (truth, motion, status) in run.estimates(10.0) {
        assert_eq!(status.rejected_barometer, 500);
        assert!((motion.position[2] - truth.position.z).abs() < 1e-3, "{motion:?}");
    }
}

/// What sixteen runs of ten minutes on this workspace's sensors measure, at each of `times`: the
/// mean NEES of what it reports against the truth, of the filter's own fourteen against what its
/// covariance is of, and of down alone against the truth.
struct Measured {
    times: Vec<f64>,
    reported: Vec<f64>,
    own: Vec<f64>,
    down: Vec<f64>,
}

/// Each of the flights ROScopter's own is flown in, flown once, sixteen times, and read at 10 s,
/// a minute, five and ten, each half way between two fixes.
fn on_this_workspaces_sensors(flight: usize) -> &'static Measured {
    static MEASURED: [OnceLock<Measured>; ON_THE_SENSORS.len()] = [const { OnceLock::new() }; ON_THE_SENSORS.len()];
    MEASURED[flight].get_or_init(|| {
        let (_, flying) = ON_THE_SENSORS[flight];
        let times = vec![10.05, 60.05, 300.05, 600.05];
        let each: Vec<Vec<[f64; 3]>> = std::thread::scope(|scope| {
            let threads: Vec<_> = (0..16)
                .map(|seed| {
                    let times = &times;
                    scope.spawn(move || {
                        let sensors = Sensors::noisy(Origin::default(), this_workspaces_sensors(), seed + 1);
                        let mut run = both(RoscopterSettings::default(), sensors, flying(standing()), 200);
                        let mut now = 0.0;
                        times
                            .iter()
                            .map(|time| {
                                run.fly(time - now);
                                now = *time;
                                let error = own_error(&mut run);
                                let covariance = *run.estimator.filter().unwrap().covariance();
                                let own = error.dot(&covariance.cholesky().unwrap().solve(&error));
                                let down = down_error(&run).powi(2) / run.estimator.covariance().unwrap()[(2, 2)];
                                [run.nees(), own, down]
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
        Measured { reported: mean(0), own: mean(1), down: mean(2), times }
    })
}

#[test]
fn on_this_workspaces_sensors_its_errors_are_what_it_reports_in_every_flight() {
    // Against the truth, as ROScopter's own is held to: north and east are off by the receiver's
    // slow error, and down by what the filter itself says, with no account to add.
    for (flight, (name, _)) in ON_THE_SENSORS.iter().enumerate() {
        let measured = on_this_workspaces_sensors(flight);
        for (time, nees) in measured.times.iter().zip(&measured.reported) {
            assert!(BAND.0 < *nees && *nees < BAND.1, "{name}, at {time} s: the mean NEES is {nees}");
        }
    }
}

#[test]
fn on_this_workspaces_sensors_its_own_covariance_is_of_all_fourteen_states_errors() {
    // The two slow errors among them, each against what its sensor's account of down is truly
    // off by. Sixteen times the mean of sixteen draws of χ² with fourteen degrees of freedom is
    // χ² with 224: its 0.05% and 99.95% points, over sixteen, as the band for twelve is worked out.
    let band = (10.052, 18.766);
    for (flight, (name, _)) in ON_THE_SENSORS.iter().enumerate() {
        let measured = on_this_workspaces_sensors(flight);
        for (time, nees) in measured.times.iter().zip(&measured.own) {
            assert!(band.0 < *nees && *nees < band.1, "{name}, at {time} s: the mean NEES is {nees}");
        }
    }
}

#[test]
fn on_this_workspaces_sensors_down_is_as_sure_as_it_reports_for_ten_minutes() {
    // The receiver's slow error in its altitude is 2.97 m, and takes 1100 s to forget itself: ten
    // minutes on, the height is still off by most of what it started off by, and says so.
    for (flight, (name, _)) in ON_THE_SENSORS.iter().enumerate() {
        let measured = on_this_workspaces_sensors(flight);
        for (time, nees) in measured.times.iter().zip(&measured.down) {
            assert!(ONE_STATE_BAND.0 < *nees && *nees < ONE_STATE_BAND.1, "{name}, at {time} s: down's is {nees}");
        }
    }
}

#[test]
fn its_height_moves_from_where_it_found_itself_no_further_than_its_two_sensors_weighed_together_would() {
    // From where the estimator found itself its height is off by a constant, the receiver's slow
    // error then, and by how far it has moved since. The barometer alone would have moved it as
    // its bias walks, 0.0953 m/√s; the receiver's altitude alone, as far as a Gauss–Markov error
    // moves in that time, 2.9666·√(2·(1 − e^(−t/1100))) m. Two accounts of one change, each as sure
    // as that, weighed together are as sure as 1/√(1/a² + 1/b²), which `height_drift` works out:
    // 0.59 m after a minute, 1.77 m after ten and 2.76 m after thirty. Over 256 runs, hovering on
    // this workspace's sensors, it moves no further than that, and no less than two thirds of it:
    // 0.52, 1.34 and 1.96 m.
    let times = [60.0, 600.0, 1800.0];
    let each: Vec<Vec<f64>> = std::thread::scope(|scope| {
        let threads: Vec<_> = (0..256)
            .map(|seed| {
                scope.spawn(move || {
                    let sensors = Sensors::noisy(Origin::default(), this_workspaces_sensors(), seed + 1);
                    let mut run = both(RoscopterSettings::default(), sensors, Flight::still(standing()), 200);
                    run.find(2.0);
                    let first = down_error(&run);
                    let mut now = 0.0;
                    times
                        .iter()
                        .map(|time| {
                            // Ten seconds at a time: a flight keeps every answer it is given.
                            while now < *time {
                                run.fly(10.0);
                                now += 10.0;
                            }
                            (down_error(&run) - first).powi(2)
                        })
                        .collect()
                })
            })
            .collect();
        threads.into_iter().map(|thread| thread.join().unwrap()).collect()
    });
    let settings = RoscopterSettings::default();
    for (at, (time, expected)) in times.into_iter().zip([0.587, 1.772, 2.755]).enumerate() {
        let together = settings.height_drift(time).unwrap();
        assert!((together - expected).abs() < 2e-3, "after {time} s: {together} m");
        let moved = (each.iter().map(|run| run[at]).sum::<f64>() / 256.0).sqrt();
        assert!(moved < together && moved > together * 2.0 / 3.0, "after {time} s it moved {moved} m, not {together}");
    }
    // With no walk of the barometer's bias the height does not move; nor with a receiver that has
    // no slow error.
    let still = RoscopterSettings { barometer_bias_walk: 0.0, ..RoscopterSettings::default() };
    assert_eq!(still.height_drift(600.0).unwrap(), 0.0);
    let exact = RoscopterSettings { gnss_vertical_sigma: 0.0, ..RoscopterSettings::default() };
    assert_eq!(exact.height_drift(600.0).unwrap(), 0.0);
}
