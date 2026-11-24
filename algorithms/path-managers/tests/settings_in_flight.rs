//! New settings in mid-flight, an action with them: what is being flown goes on under the profile
//! and limits it was planned with, and so does any brake out of it, so that a brake always starts
//! from a state its own profile and limits made. New settings apply to what is planned after them.
use triq_algorithm_path_managers::{Action, Limits, Profile, Route, RouteSettings, SplineLimits};
use triq_message_types::{Mission, Motion, Trajectory, Waypoint};

fn length(vector: [f64; 3]) -> f64 {
    vector[0].hypot(vector[1]).hypot(vector[2])
}

/// SplitMix64, from a fixed seed.
struct Random(u64);

impl Random {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }

    fn between(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.unit()
    }
}

/// The vehicle follows exactly what it was sent, and faces as it was sent.
fn follow(vehicle: &mut Motion, trajectory: &Trajectory) {
    let half = trajectory.yaw / 2.0;
    (vehicle.position, vehicle.velocity) = (trajectory.position, trajectory.velocity);
    vehicle.attitude = [0.0, 0.0, half.sin(), half.cos()];
}

#[test]
fn told_to_hold_or_land_under_a_new_profile_it_brakes_as_its_leg_was_planned() {
    // A 2 m quintic hop at 3 m/s and 5 m/s² takes max(1.875 × 2 / 3, √(10/√3 × 2 / 5)) = 1.520 s,
    // and is at its most acceleration, 5 m/s², at (3 - √3)/6 of it, 0.321 s: 0.134 m along, at
    // 1.096 m/s. There it is told to hold, or to land, in settings that say a spline of jerk 2 m/s³
    // and leave every other setting its default, as `{"profile": {"spline": {"max_jerk": 2}},
    // "action": "hold"}` does. A spline's brake from that state, which no spline made, ran to
    // 12.8 m/s and held 88.8 m on. Its own quintic's brake stops it in 1.5 × 1.096 / 5 = 0.329 s,
    // 0.75 × 1.096² / 5 = 0.180 m on, at 0.314 m; a landing then comes straight down from there,
    // as a spline. Told to land at 0.45 s, in that brake, it brakes as that brake was planned
    // too: 0.722 m/s at 0.258 m, 0.75 × 0.722² / 5 = 0.078 m on, at 0.336 m.
    let old = Limits { max_speed: 3.0, max_acceleration: 5.0, max_yaw_rate: 0.3, max_yaw_acceleration: 0.5 };
    let hop = Waypoint { position: [2.0, 0.0, -5.0], yaw: 0.0, speed: 3.0, hold_seconds: 0.0, hold_forever: false };
    let spline = Profile::Spline(SplineLimits { max_jerk: 2.0, ..SplineLimits::default() });
    let cases = [vec![(322, Action::Hold)], vec![(322, Action::Land)], vec![(322, Action::Hold), (451, Action::Land)]];
    for told in cases {
        let mut route = Route::new(RouteSettings { limits: old, ..RouteSettings::default() }).unwrap();
        route.hear(&[hop], Mission { revision: 0, repeat: false }).unwrap();
        let mut vehicle = Motion { position: [0.0, 0.0, -5.0], ..Motion::ORIGIN };
        let (mut fastest, mut hardest, mut sharpest, mut last) = (0.0f64, 0.0f64, 0.0f64, None);
        for n in 0..=60_000 {
            if let Some(&(_, action)) = told.iter().find(|(at, _)| *at == n) {
                route.set(RouteSettings { profile: spline, action, ..RouteSettings::default() }).unwrap();
            }
            vehicle.time = f64::from(n) / 1000.0;
            let Some((trajectory, _)) = route.step(&vehicle).unwrap() else { break };
            follow(&mut vehicle, &trajectory);
            fastest = fastest.max(length(trajectory.velocity));
            hardest = hardest.max(length(trajectory.acceleration));
            sharpest = sharpest.max(length(trajectory.jerk));
            last = Some(trajectory);
        }
        assert!(
            fastest <= 1.0962 && hardest <= 5.0 * (1.0 + 1e-9) && sharpest <= 2.0 * (1.0 + 1e-9),
            "{told:?}: {fastest} m/s, {hardest} m/s², {sharpest} m/s³"
        );
        let [north, east, down] = last.unwrap().position;
        let stops = if told.len() == 1 { 0.314 } else { 0.336 };
        assert!((north - stops).abs() < 1e-3 && east == 0.0, "{told:?}: {north} m north");
        match told.last() {
            Some((_, Action::Hold)) => assert_eq!(down, -5.0),
            _ => assert!(down > 0.0 && down <= 0.5, "{down}"),
        }
    }
}

#[test]
fn told_anything_at_any_moment_in_either_of_two_settings_it_keeps_the_larger_of_their_limits() {
    // A quintic at 3 m/s and 5 m/s², and a spline at 2 m/s, 1.5 m/s², 2 m/s³ and 50 m/s⁴, with
    // yaw limits of their own, told in turn at random moments a second apart or less, with a
    // random action or a new mission. Its waypoints are 4 m up or more, so that only a landing comes near the ground.
    // A spline's brake passes its start's speed by what its acceleration adds while it is brought
    // to rest: no more than 15a²/16j or (a/2)√(10a/(√3 s)), the larger (see the README), here
    // 1.05 m/s; a brake out of a landing goes on below where it aims by no more than 0.25 m. The
    // spline's jerk is low, so that a brake of its from a quintic's state would run away. The
    // waypoints are within 3 m of the origin across, close enough that the quintic's legs are held
    // by their acceleration, and the longest brake, the spline's from 3 m/s, goes on
    // (35/16 × 3 / 1.5) × 3 / 2 = 6.6 m: nothing goes further out than 10 m.
    let quintic = RouteSettings {
        limits: Limits { max_speed: 3.0, max_acceleration: 5.0, max_yaw_rate: 0.3, max_yaw_acceleration: 0.5 },
        ..RouteSettings::default()
    };
    let spline = RouteSettings {
        profile: Profile::Spline(SplineLimits { max_jerk: 2.0, max_snap: 50.0 }),
        limits: Limits { max_speed: 2.0, max_acceleration: 1.5, max_yaw_rate: 0.6, max_yaw_acceleration: 0.8 },
        ..RouteSettings::default()
    };
    let a: f64 = 1.5;
    let over = (15.0 * a * a / (16.0 * 2.0)).max(a / 2.0 * (10.0 * a / (3f64.sqrt() * 50.0)).sqrt());
    assert!((over - 1.05).abs() < 0.005);
    let within = |value: f64, limit: f64| value <= limit * (1.0 + 1e-9) + 1e-12;
    let actions = [Action::Fly, Action::Hold, Action::GoOn, Action::Return, Action::Land];
    for seed in 0..10 {
        let mut random = Random(seed);
        let mission = |random: &mut Random| -> Vec<Waypoint> {
            (0..4)
                .map(|_| Waypoint {
                    position: [random.between(-3.0, 3.0), random.between(-3.0, 3.0), random.between(-6.0, -4.0)],
                    yaw: random.between(-4.0, 4.0),
                    speed: random.between(0.5, 4.0),
                    hold_seconds: random.between(0.0, 2.0),
                    hold_forever: random.unit() < 0.2,
                })
                .collect()
        };
        let mut route = Route::new(quintic).unwrap();
        route.hear(&mission(&mut random), Mission { revision: 0, repeat: true }).unwrap();
        let (mut vehicle, mut next, mut revision) = (Motion::ORIGIN, 0.0, 0);
        for n in 0..60_000 {
            let time = f64::from(n) / 200.0;
            if time >= next {
                if random.unit() < 0.2 {
                    revision += 1;
                    route.hear(&mission(&mut random), Mission { revision, repeat: true }).unwrap();
                } else {
                    let settings = if random.unit() < 0.5 { quintic } else { spline };
                    let action = actions[(random.unit() * 5.0) as usize];
                    route.set(RouteSettings { action, ..settings }).unwrap();
                }
                next = time + random.between(0.05, 1.0);
            }
            vehicle.time = time;
            let Some((trajectory, _)) = route.step(&vehicle).unwrap() else { continue };
            follow(&mut vehicle, &trajectory);
            assert!(within(length(trajectory.velocity), 3.0 + over), "seed {seed} at {time} s: {trajectory:?}");
            assert!(within(length(trajectory.acceleration), 5.0), "seed {seed} at {time} s: {trajectory:?}");
            assert!(
                within(length(trajectory.jerk), 2.0) && within(length(trajectory.snap), 50.0),
                "seed {seed} at {time} s: {trajectory:?}"
            );
            assert!(
                within(trajectory.yaw_rate.abs(), 0.6) && within(trajectory.yaw_acceleration.abs(), 0.8),
                "seed {seed} at {time} s: {trajectory:?}"
            );
            assert!(trajectory.position[2] <= 0.5 + 0.25, "seed {seed} at {time} s: {trajectory:?}");
            assert!(
                trajectory.position[0].abs() <= 10.0 && trajectory.position[1].abs() <= 10.0,
                "seed {seed} at {time} s: {trajectory:?}"
            );
        }
    }
}
