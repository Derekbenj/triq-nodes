//! The signal generator: a known signal on one of a command's four values, a step at a time; and
//! a step of yaw rate flown by the cascade on the reference vehicle.
//!
//! Most tests here put a signal of 4, peak to peak, on the second value, whose default is −2, so
//! that it runs from −2 to 2, at 0.5 Hz, a period of 2 s, from 3 s of the estimates' time. Times
//! are whole 256ths of a second, which binary fractions hold exactly.
use glam::{DMat3, DQuat, DVec3};
use serde_json::json;
use triq_algorithm_controllers::{Cascade, CascadeSettings, SignalGenerator, SignalSettings, Waveform};
use triq_message_types::{ControlCommand, Motion, Wrench, modes};
use triq_models::multirotor::{self, Command, Settings, State};
use triq_models::{Actuation, rigid};

/// A 256th of a second: one sample either side of an edge.
const SAMPLE: f64 = 1.0 / 256.0;
const START: f64 = 3.0;
const DEFAULTS: [f64; 4] = [1.0, -2.0, 0.5, 3.0];

fn settings(waveform: Waveform) -> SignalSettings {
    SignalSettings {
        mode: modes::VELOCITY_ALTITUDE_YAW_RATE,
        value: 1,
        waveform,
        defaults: DEFAULTS,
        magnitude: 4.0,
        frequency: 0.5,
    }
}

/// What a new generator of `waveform`, started at 3 s, sends on its second value `elapsed`
/// seconds later; the other three are checked to be their defaults.
fn signal(waveform: Waveform, elapsed: f64) -> f64 {
    let mut generator = SignalGenerator::new(settings(waveform)).unwrap();
    generator.answer(START).unwrap();
    let command = generator.answer(START + elapsed).unwrap().expect("an estimate is answered");
    assert_eq!((command.time, command.mode, command.valid), (START + elapsed, modes::VELOCITY_ALTITUDE_YAW_RATE, true));
    let [first, second, third, fourth] = command.values;
    assert_eq!([first, third, fourth], [DEFAULTS[0], DEFAULTS[2], DEFAULTS[3]]);
    second
}

/// At each of `times` seconds since the start, what `waveform` sends.
fn at(waveform: Waveform, times: &[f64]) -> Vec<f64> {
    times.iter().map(|elapsed| signal(waveform, *elapsed)).collect()
}

#[test]
fn every_waveform_starts_at_its_default() {
    // ROScopter's and flightstack's, but for the step: the signal is added to the default, from
    // nothing at the start of a period. The step is at its top from the start: its edge is the
    // settings that ask for it.
    let mut generator = SignalGenerator::new(settings(Waveform::Square)).unwrap();
    assert_eq!(generator.answer(START).unwrap().unwrap().values, DEFAULTS);
    for waveform in [Waveform::Sawtooth, Waveform::Triangle, Waveform::Sine] {
        let mut generator = SignalGenerator::new(settings(waveform)).unwrap();
        assert_eq!(generator.answer(START).unwrap().unwrap().values, DEFAULTS, "{waveform:?}");
    }
    let mut generator = SignalGenerator::new(settings(Waveform::Step)).unwrap();
    assert_eq!(generator.answer(START).unwrap().unwrap().values, [1.0, 2.0, 0.5, 3.0]);
}

#[test]
fn a_square_is_at_its_default_for_the_first_half_of_each_period_and_its_top_for_the_second() {
    // At a quarter, a half and three quarters of the 2 s period: −2, 2 and 2.
    assert_eq!(at(Waveform::Square, &[0.5, 1.0, 1.5]), [-2.0, 2.0, 2.0]);
    // Its edges, at the half and the whole, are edges: one sample before it is one value, at the
    // edge and one sample after, the other. Nothing is between.
    assert_eq!(at(Waveform::Square, &[1.0 - SAMPLE, 1.0, 1.0 + SAMPLE]), [-2.0, 2.0, 2.0]);
    assert_eq!(at(Waveform::Square, &[2.0 - SAMPLE, 2.0, 2.0 + SAMPLE]), [2.0, -2.0, -2.0]);
}

#[test]
fn a_sawtooth_rises_from_its_default_through_each_period_and_drops_back_at_its_end() {
    // A quarter, a half and three quarters of the way up: −1, 0 and 1.
    assert_eq!(at(Waveform::Sawtooth, &[0.5, 1.0, 1.5]), [-1.0, 0.0, 1.0]);
    // A sample before the end it is a 512th of the way short of the top, 4·511/512 − 2; at the end
    // it is back at the default, and a sample after a 512th of the way up again. Its top, 2, is
    // never sent: the edge belongs to the period after it.
    assert_eq!(at(Waveform::Sawtooth, &[2.0 - SAMPLE, 2.0, 2.0 + SAMPLE]), [1.9921875, -2.0, -1.9921875]);
}

#[test]
fn a_triangle_rises_to_its_top_at_half_a_period_and_falls_back() {
    assert_eq!(at(Waveform::Triangle, &[0.5, 1.0, 1.5, 2.0]), [0.0, 2.0, 0.0, -2.0]);
    // Its corner at the top is no edge: a sample either side is as far below it, 4·(2/512).
    assert_eq!(at(Waveform::Triangle, &[1.0 - SAMPLE, 1.0, 1.0 + SAMPLE]), [1.984375, 2.0, 1.984375]);
}

#[test]
fn a_sine_rises_from_its_default_to_its_top_at_half_a_period() {
    // −2 + 4·(1 − cos 2πφ)/2: 0, 2 and 0 at a quarter, a half and three quarters.
    let values = at(Waveform::Sine, &[0.5, 1.0, 1.5, 2.0]);
    for (value, expected) in values.iter().zip([0.0, 2.0, 0.0, -2.0]) {
        assert!((value - expected).abs() < 1e-14, "{values:?}");
    }
}

#[test]
fn a_step_is_at_its_top_whenever_it_is_asked() {
    assert_eq!(at(Waveform::Step, &[0.5, 1.0, 1.5, 2.0, 1e6]), [2.0; 5]);
}

#[test]
fn the_signal_is_on_the_value_its_settings_say_and_the_others_are_their_defaults() {
    for value in 0..4 {
        let mut generator = SignalGenerator::new(SignalSettings { value, ..settings(Waveform::Step) }).unwrap();
        let mut expected = DEFAULTS;
        expected[value] += 4.0;
        assert_eq!(generator.answer(START).unwrap().unwrap().values, expected, "on value {value}");
    }
    // And the mode is what the settings say.
    let rates = SignalSettings { mode: modes::BODY_RATES_THRUST, ..settings(Waveform::Step) };
    assert_eq!(SignalGenerator::new(rates).unwrap().answer(START).unwrap().unwrap().mode, modes::BODY_RATES_THRUST);
}

#[test]
fn a_negative_magnitude_runs_below_the_default() {
    let mut generator = SignalGenerator::new(SignalSettings { magnitude: -4.0, ..settings(Waveform::Square) }).unwrap();
    generator.answer(START).unwrap();
    assert_eq!(generator.answer(START + 1.0).unwrap().unwrap().values[1], -6.0);
}

#[test]
fn its_time_is_the_estimates_from_its_first_and_a_gap_changes_nothing() {
    // Its first estimate at 3 s; one 1.5 s later, past any gap a loop steps across, is three
    // quarters of the way along its period, as its time says.
    let mut generator = SignalGenerator::new(settings(Waveform::Sawtooth)).unwrap();
    generator.answer(START).unwrap();
    assert_eq!(generator.answer(START + 1.5).unwrap().unwrap().values[1], 1.0);
    // Long after, the phase is still exact: 10⁶ s and a quarter period on.
    assert_eq!(generator.answer(START + 1e6 + 0.5).unwrap().unwrap().values[1], -1.0);
}

#[test]
fn time_that_goes_back_starts_it_again() {
    // The world starts again at 0: that estimate is the start of a new period.
    let mut generator = SignalGenerator::new(settings(Waveform::Sawtooth)).unwrap();
    generator.answer(START).unwrap();
    generator.answer(START + 0.5).unwrap();
    assert_eq!(generator.answer(0.25).unwrap().unwrap().values[1], -2.0);
    assert_eq!(generator.answer(0.75).unwrap().unwrap().values[1], -1.0);
}

#[test]
fn an_estimate_of_the_same_moment_is_passed_over_and_one_whose_time_is_not_a_number_refused() {
    let mut generator = SignalGenerator::new(settings(Waveform::Sawtooth)).unwrap();
    generator.answer(START).unwrap();
    let before = generator.clone();
    assert_eq!(generator.answer(START), Ok(None));
    for time in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let reason = generator.answer(time).expect_err("refused");
        assert!(reason.contains("time"), "{reason}");
        assert_eq!(generator, before);
    }
    assert_eq!(generator.answer(START + 0.5).unwrap().unwrap().values[1], -1.0);
}

#[test]
fn the_defaults_spin_a_hovering_vehicle_in_place() {
    // ROScopter's step of 1 at 0.2 Hz from 0, but on the yaw rate of a velocity held at none: a
    // node made with nothing typed turns a vehicle where it is, at 1 rad/s, under the cascade's
    // 60°/s, rather than flying it to the world's origin on the ground.
    let defaults = SignalSettings::default();
    assert_eq!((defaults.mode, defaults.value, defaults.waveform), (modes::VELOCITY_YAW_RATE, 3, Waveform::Step));
    assert_eq!((defaults.defaults, defaults.magnitude, defaults.frequency), ([0.0; 4], 1.0, 0.2));
    assert_eq!(SignalGenerator::new(defaults).unwrap().answer(0.0).unwrap().unwrap().values, [0.0, 0.0, 0.0, 1.0]);
}

#[test]
fn settings_arrive_as_json_and_what_is_left_out_keeps_its_default() {
    let settings: SignalSettings =
        serde_json::from_value(json!({ "waveform": "sawtooth", "value": 2, "frequency": 1.5 })).unwrap();
    let expected =
        SignalSettings { waveform: Waveform::Sawtooth, value: 2, frequency: 1.5, ..SignalSettings::default() };
    assert_eq!(settings, expected);
    for (name, waveform) in [
        ("step", Waveform::Step),
        ("square", Waveform::Square),
        ("sawtooth", Waveform::Sawtooth),
        ("triangle", Waveform::Triangle),
        ("sine", Waveform::Sine),
    ] {
        let settings: SignalSettings = serde_json::from_value(json!({ "waveform": name })).unwrap();
        assert_eq!(settings.waveform, waveform);
    }
    assert!(serde_json::from_value::<SignalSettings>(json!({ "waveform": "saw" })).is_err());
    assert!(serde_json::from_value::<SignalSettings>(json!({ "magnitud": 1.0 })).is_err());
}

#[test]
fn settings_that_make_no_signal_are_refused_by_name() {
    let fine = || settings(Waveform::Sine);
    for (settings, name) in [
        (SignalSettings { mode: 12, ..fine() }, "mode"),
        (SignalSettings { value: 4, ..fine() }, "value"),
        (SignalSettings { frequency: 0.0, ..fine() }, "frequency"),
        (SignalSettings { frequency: -1.0, ..fine() }, "frequency"),
        (SignalSettings { frequency: f64::NAN, ..fine() }, "frequency"),
        (SignalSettings { frequency: f64::INFINITY, ..fine() }, "frequency"),
        (SignalSettings { magnitude: f64::NAN, ..fine() }, "magnitude"),
        (SignalSettings { defaults: [0.0, 0.0, f64::INFINITY, 0.0], ..fine() }, "defaults"),
        (SignalSettings { defaults: [0.0, f64::MAX, 0.0, 0.0], magnitude: f64::MAX, ..fine() }, "magnitude"),
    ] {
        let reason = settings.check().expect_err(&format!("{settings:?} should be refused"));
        assert!(reason.contains(name), "{reason}");
        assert_eq!(SignalGenerator::new(settings).err(), Some(reason));
    }
}

// Closed: the generator and the cascade on its defaults flying the reference vehicle at 400 Hz,
// `triq-models`' multirotor on its free rigid body.

const DT: f64 = 1.0 / 400.0;
const GRAVITY: f64 = 9.81;

#[test]
fn a_step_of_yaw_rate_is_the_yaw_rate_the_vehicle_turns_at() {
    // Hovering 10 m up, a step of 0.5 rad/s on the yaw rate of a velocity held at none. The
    // cascade's rate loop about down is 0.5 N m per rad/s on 0.12 kg m², which nothing in the air
    // resists, so the body turns at 0.5 rad/s, to the right, within e^(−t/0.24 s) of it and the
    // rotors' 0.02 s: within 0.005 rad/s after 2 s. It stays where it is.
    let settings = Settings::default();
    let blueprint = multirotor::blueprint(&settings).unwrap();
    let mut state = State::new(&settings).unwrap();
    let speed = (blueprint.mass * GRAVITY / settings.rotors.len() as f64 / settings.thrust_constant).sqrt();
    state.speeds.iter_mut().for_each(|each| *each = speed);
    let mut body = triq_models::Motion {
        position: DVec3::new(0.0, 0.0, -10.0),
        velocity: DVec3::ZERO,
        attitude: DQuat::IDENTITY,
        rates: DVec3::ZERO,
        specific_force: DVec3::ZERO,
    };
    let step = SignalSettings {
        mode: modes::VELOCITY_YAW_RATE,
        value: 3,
        waveform: Waveform::Step,
        defaults: [0.0; 4],
        magnitude: 0.5,
        frequency: 0.2,
    };
    let mut generator = SignalGenerator::new(step).unwrap();
    let mut cascade = Cascade::new(CascadeSettings::default()).unwrap();
    let mut heading = 0.0;
    for n in 0..(10.0 / DT) as usize {
        let time = n as f64 * DT;
        let motion = Motion {
            time,
            position: body.position.to_array(),
            velocity: body.velocity.to_array(),
            attitude: body.attitude.to_array(),
            rates: body.rates.to_array(),
            specific_force: body.specific_force.to_array(),
        };
        let command: ControlCommand = generator.answer(time).unwrap().expect("every estimate is answered");
        let wrench: Wrench = cascade.step(&motion, &command, DT).unwrap();
        if time >= 2.0 {
            assert!((body.rates.z - 0.5).abs() < 0.005, "at {time} s it turns at {} rad/s", body.rates);
        }
        assert!((body.position - DVec3::new(0.0, 0.0, -10.0)).length() < 0.01, "at {time} s: {}", body.position);
        let asked =
            triq_models::Wrench { force: DVec3::from_array(wrench.force), torque: DVec3::from_array(wrench.torque) };
        let pushed = Command { wrench: Some(asked), rotors: None };
        let Actuation::Wrench(made) = multirotor::step(&settings, &mut state, &body, &pushed, DT) else {
            unreachable!("a multirotor is pushed")
        };
        body = rigid::step(blueprint.mass, blueprint.inertia, &body, &made, GRAVITY * DVec3::Z, DT);
        let front = DMat3::from_quat(body.attitude).x_axis;
        heading += (front.y.atan2(front.x) - heading + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)
            - std::f64::consts::PI;
    }
    // Turned to the right, positive, through some 4.9 rad in the 10 s: 0.5 rad/s less the quarter
    // second it took to reach it.
    assert!((heading - 4.88).abs() < 0.05, "it turned {heading} rad");
}

#[test]
fn however_high_the_frequency_or_long_the_time_it_sends_a_number_on_the_signal() {
    // A frequency times the seconds since the start can be more than any f64: at 10³⁰⁸ Hz after
    // 2 s, at 10³⁰⁰ Hz after 10⁹ s. The signal is still within its default and its top.
    for (frequency, elapsed) in [(1e308, 2.0), (1e308, 1e9), (1e300, 1e9), (f64::MAX, 3.5)] {
        for waveform in [Waveform::Square, Waveform::Sawtooth, Waveform::Triangle, Waveform::Sine] {
            let value = signal_at(SignalSettings { frequency, ..settings(waveform) }, elapsed);
            assert!((-2.0..=2.0).contains(&value), "{waveform:?} at {frequency} Hz after {elapsed} s: {value}");
        }
    }
    // A time so far from the start that the seconds between are no number is refused, by name,
    // and changes nothing.
    let mut generator = SignalGenerator::new(settings(Waveform::Sine)).unwrap();
    generator.answer(-1e308).unwrap();
    let before = generator.clone();
    let reason = generator.answer(1e308).expect_err("refused");
    assert!(reason.contains("time"), "{reason}");
    assert_eq!(generator, before);
}

/// What a new generator of `settings`, started at 3 s, sends on its second value `elapsed`
/// seconds later.
fn signal_at(settings: SignalSettings, elapsed: f64) -> f64 {
    let mut generator = SignalGenerator::new(settings).unwrap();
    generator.answer(START).unwrap();
    generator.answer(START + elapsed).unwrap().expect("an estimate is answered").values[1]
}
