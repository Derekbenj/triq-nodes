//! Taking off and landing whatever its estimate says of its height: a vehicle that follows what
//! it is sent exactly, but cannot go below the ground at down 0, and whose estimate of its down is
//! off by a bias, or noisy.
//!
//! By default a path manager takes off to 2 m above the ground at 0.5 m/s, and lands to 0.5 m
//! below it at 0.4 m/s; it has landed once the vehicle has moved slower than 0.1 m/s for a second,
//! with its reference on or below the ground.
use triq_algorithm_path_managers::{Action, Route, RouteSettings};
use triq_message_types::{Mission, Motion, Trajectory, Waypoint, phases};

/// SplitMix64, from a fixed seed, with a normal variate by Box and Muller.
struct Random(u64);

impl Random {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }

    fn normal(&mut self) -> f64 {
        let (u, v) = (1.0 - self.unit(), self.unit());
        (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
    }
}

/// A vehicle on the ground at the origin whose estimate of down reads `bias` more than its own: a
/// bias of +1 says it is a metre lower than it is. As its follower drives its estimate onto what it
/// is sent, it is `bias` above that, but never below the ground.
struct Vehicle {
    position: [f64; 3],
    velocity: [f64; 3],
    bias: f64,
}

impl Vehicle {
    fn estimate(&self, time: f64, noise: f64) -> Motion {
        let [north, east, down] = self.position;
        Motion { time, position: [north, east, down + self.bias + noise], velocity: self.velocity, ..Motion::ORIGIN }
    }

    fn follow(&mut self, trajectory: &Trajectory) {
        let ([north, east, down], [ahead, aside, sinking]) = (trajectory.position, trajectory.velocity);
        let down = down - self.bias;
        (self.position, self.velocity) = if down >= 0.0 {
            ([north, east, 0.0], [ahead, aside, 0.0])
        } else {
            ([north, east, down], [ahead, aside, sinking])
        };
    }
}

/// A flight from the ground to a waypoint 3 m up and 3 m on, told to land once there, an estimate
/// every sixteenth of a second, for 250 s: the phases it went through, and where the vehicle was
/// when it had landed, if it did.
fn flight(bias: f64, mut noise: impl FnMut() -> f64) -> (Vec<u32>, Option<[f64; 3]>) {
    let mut route = Route::new(RouteSettings::default()).unwrap();
    let up = Waypoint { position: [3.0, 0.0, -3.0], yaw: 0.0, speed: 3.0, hold_seconds: 0.0, hold_forever: false };
    route.hear(&[up], Mission { revision: 0, repeat: false }).unwrap();
    let mut vehicle = Vehicle { position: [0.0; 3], velocity: [0.0; 3], bias };
    let mut seen = Vec::new();
    for n in 0..4000 {
        let time = f64::from(n) / 16.0;
        let (trajectory, navigation) = route.step(&vehicle.estimate(time, noise())).unwrap().expect("it sends");
        if seen.last() != Some(&navigation.phase) {
            seen.push(navigation.phase);
            if navigation.phase == phases::HOLDING {
                route.set(RouteSettings { action: Action::Land, ..RouteSettings::default() }).unwrap();
            }
        }
        if navigation.phase == phases::LANDED {
            return (seen, Some(vehicle.position));
        }
        vehicle.follow(&trajectory);
    }
    (seen, None)
}

const FLOWN: [u32; 6] =
    [phases::TAKING_OFF, phases::TAKEOFF_HOLDING, phases::FLYING, phases::HOLDING, phases::LANDING, phases::LANDED];

#[test]
fn it_takes_off_and_lands_on_the_ground_with_its_height_read_high_or_up_to_nearly_half_a_metre_low() {
    // Read high, the vehicle meets the ground before its reference does, stops, and has landed a
    // second after its reference reaches the ground. Read low, its reference goes on below the
    // ground until the vehicle meets it: by up to 0.48 m, as below.
    for bias in [0.0, 0.3, 0.45, -0.15, -0.3, -0.45, -1.0] {
        let (seen, landed) = flight(bias, || 0.0);
        assert_eq!(seen, FLOWN, "bias {bias}");
        assert_eq!(landed.map(|landed| landed[2]), Some(0.0), "bias {bias}");
    }
}

#[test]
fn read_high_by_more_than_its_landing_depth_it_lands_a_second_after_its_reference_reaches_the_ground() {
    // Read 1 m high, the vehicle on the ground reads 1 m up: it climbs 1 m to 2 m in 3.75 s, holds a
    // second, flies √10 m in 2.70 s, and is told to land at the first estimate that it holds, 7.5 s.
    // Its reference comes down 3.5 m in 16.41 s, as 10u³ − 15u⁴ + 6u⁵ of the way at u of the time;
    // the vehicle stops on the ground a metre before it, while its estimate says it is a metre up.
    // The reference reaches the ground 3/3.5 of the way down, at u = 0.7158, 19.243 s, and the
    // first estimate after, 19.25 s, begins the second the vehicle has stood still with its
    // reference on the ground: it has landed at 20.25 s, on the ground.
    let mut route = Route::new(RouteSettings::default()).unwrap();
    let up = Waypoint { position: [3.0, 0.0, -3.0], yaw: 0.0, speed: 3.0, hold_seconds: 0.0, hold_forever: false };
    route.hear(&[up], Mission { revision: 0, repeat: false }).unwrap();
    let mut vehicle = Vehicle { position: [0.0; 3], velocity: [0.0; 3], bias: -1.0 };
    let mut told = None;
    for n in 0..4000 {
        let time = f64::from(n) / 16.0;
        let (trajectory, navigation) = route.step(&vehicle.estimate(time, 0.0)).unwrap().expect("it sends");
        if navigation.phase == phases::HOLDING && told.is_none() {
            route.set(RouteSettings { action: Action::Land, ..RouteSettings::default() }).unwrap();
            told = Some(time);
        }
        if navigation.phase == phases::LANDED {
            assert_eq!((told, time, vehicle.position[2]), (Some(7.5), 20.25, 0.0));
            return;
        }
        vehicle.follow(&trajectory);
    }
    panic!("it never landed");
}

#[test]
fn read_low_by_more_than_its_landing_depth_it_has_landed_above_the_ground() {
    // Read 1 m low, it climbs 3 m in 11.25 s, holds a second, flies √10 m in 2.70 s, and is told
    // to land at 15 s: 3.5 m down in 16.41 s. Its vehicle, 1 m above its reference, is slower than
    // 0.1 m/s once the descent's rate 30u²(1 - u)² is below 0.1 T / 3.5, where u(1 - u) < 1/8: the
    // estimate at 29.0625 s is the first. A second later, at 30.125 s, it has landed, its
    // reference 1.7 cm short of its depth and the vehicle 0.517 m above the ground: what it sends
    // stops, and the vehicle drops. So it lands on the ground read low by up to 0.48 m.
    let (seen, landed) = flight(1.0, || 0.0);
    assert_eq!(seen, FLOWN);
    let landed = landed.expect("it landed");
    assert!((landed[2] + 0.517).abs() < 1e-3, "{landed:?}");
}

#[test]
fn with_noise_in_its_height_it_always_takes_off_and_lands_on_the_ground() {
    // 0.1 m of noise in the estimate of down: a start on the ground is always well below the
    // height it takes off to, and a landing waits for the vehicle to stop, not for a height.
    let mut random = Random(7);
    let up = Waypoint { position: [3.0, 0.0, -3.0], yaw: 0.0, speed: 3.0, hold_seconds: 0.0, hold_forever: false };
    for _ in 0..1000 {
        let mut route = Route::new(RouteSettings::default()).unwrap();
        route.hear(&[up], Mission { revision: 0, repeat: false }).unwrap();
        let estimate = Motion { position: [0.0, 0.0, 0.1 * random.normal()], ..Motion::ORIGIN };
        assert_eq!(route.step(&estimate).unwrap().unwrap().1.phase, phases::TAKING_OFF, "{estimate:?}");
    }
    for seed in 0..20 {
        let mut random = Random(seed);
        let (seen, landed) = flight(0.0, || 0.1 * random.normal());
        assert_eq!(seen, FLOWN, "seed {seed}");
        assert_eq!(landed.map(|landed| landed[2]), Some(0.0), "seed {seed}");
    }
}

#[test]
fn once_it_has_landed_it_says_so_at_rest_at_its_landing_depth() {
    // Wherever its reference was as the vehicle settled, read high, right or low, what it says once
    // it has landed is at rest where its landing ends, half a metre under the ground below the
    // waypoint: whoever follows it presses a vehicle on the ground onto it, and brings one still in
    // the air down to it, as far as the landing's depth reaches.
    for bias in [0.45, 0.0, -0.45, -1.0] {
        let mut route = Route::new(RouteSettings::default()).unwrap();
        let up = Waypoint { position: [3.0, 0.0, -3.0], yaw: 0.0, speed: 3.0, hold_seconds: 0.0, hold_forever: false };
        route.hear(&[up], Mission { revision: 0, repeat: false }).unwrap();
        let mut vehicle = Vehicle { position: [0.0; 3], velocity: [0.0; 3], bias };
        let mut said = Vec::new();
        for n in 0..4000 {
            let time = f64::from(n) / 16.0;
            let (trajectory, navigation) = route.step(&vehicle.estimate(time, 0.0)).unwrap().expect("it sends");
            if navigation.phase == phases::HOLDING {
                route.set(RouteSettings { action: Action::Land, ..RouteSettings::default() }).unwrap();
            }
            if trajectory.landed {
                said.push(trajectory);
            }
            vehicle.follow(&trajectory);
        }
        assert!(!said.is_empty(), "bias {bias}: it never landed");
        for trajectory in said {
            let at_rest =
                Trajectory { time: trajectory.time, position: [3.0, 0.0, 0.5], landed: true, ..Trajectory::default() };
            assert_eq!(trajectory, at_rest, "bias {bias}");
        }
    }
}
