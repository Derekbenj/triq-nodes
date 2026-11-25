# triq-nodes

Nodes for [triq](https://github.com/Derekbenj/triq), and the messages they send
each other: one workspace, with a crate for each peripheral, simulator, physics
engine and section of algorithms, the models of what moves, and the programs
that put them together.

```
triq-nodes/
  Cargo.toml                    the workspace: a line in `members` for every crate
  message-types/                triq-message-types: every message, and how each is looked at
  peripherals/
    xbox/                       triq-peripheral-xbox: Xbox-style game controllers
  simulators/
    bevy/                       triq-simulator-bevy: a Bevy scene that draws a world's bodies, with a rig and cameras
  models/                       triq-models: how vehicles move, and the earth they move over, as plain arithmetic
  physics/
    rapier/                     triq-physics-rapier: a world whose bodies are nodes, driven by what they hear
  algorithms/
    stereo-depth/               triq-algorithm-stereo-depth: depth from two cameras side by side
    sensors/                    triq-algorithm-sensors: an IMU, a receiver, a barometer and a magnetometer
    estimators/                 triq-algorithm-estimators: how a vehicle moves, from what its sensors read
    controllers/                triq-algorithm-controllers: a multirotor's controllers and followers
    path-managers/              triq-algorithm-path-managers: from waypoints to where to be at each moment
    path-planners/              triq-algorithm-path-planners: the mission to fly
    viewpoints/                 triq-algorithm-viewpoints: a camera that follows a body, and a body drawn from an estimate
  stacks/
    quadcopter/                 triq-stack-quadcopter: a world and a flight stack, with a whole quadcopter as one kind
    stereo-rig/                 triq-stack-stereo-rig: a rig, two cameras and their depth as one kind
```

Every crate of nodes is a library, with its tests, and a small program that
offers its nodes; some have a second, a window with their views. Run them
from anywhere in the workspace:

```sh
cargo run --release -p triq-peripheral-xbox                                              # runtime "xbox"
cargo run --release -p triq-peripheral-xbox --bin triq-peripheral-xbox-views             # window "xbox-views"
cargo run --release -p triq-simulator-bevy -- --fps 120                                  # runtime "bevy"
cargo run --release -p triq-simulator-bevy --bin triq-simulator-bevy-views               # window "bevy-views"
cargo run --release -p triq-algorithm-stereo-depth                                       # runtime "depth-cpu"
cargo run --release -p triq-algorithm-stereo-depth --bin triq-algorithm-stereo-depth-views   # window "depth-views"
cargo run --release -p triq-physics-rapier                                               # runtime "physics"
cargo run --release -p triq-stack-quadcopter                                             # runtime "quadcopter"
cargo run --release -p triq-stack-stereo-rig                                             # runtime "stereo-rig", and its window
cargo test --workspace --all-features
```

The workbench, which wires them, is in the triq repository.

## Two things to try

Each of the stacks is one program that offers a whole thing as one kind of
node, and its README has the commands from nothing to seeing it work:

- [`stacks/stereo-rig`](stacks/stereo-rig/README.md): a rig flown about a
  scene with a game controller, two cameras on it a distance apart that is one
  setting, and the depth they see.
- [`stacks/quadcopter`](stacks/quadcopter/README.md): a physics world, and a
  quadcopter with the stack that flies it, on its body's own state or on the
  estimate of its own sensors: given waypoints it takes off and flies them, and
  told to land it lands. Any number fly in the one world, and an example prints
  what each is doing for a terminal with no window.

## Why one workspace

The crates of nodes need each other only for the messages, and the messages
are here too. In one workspace a change to a message is seen by every crate at
once, they share one `Cargo.lock`, and what they have in common is built once,
in one `target/`. Each crate of nodes still depends on no other crate of
nodes: a depth node takes a camera's pictures whether the camera is a
simulator's or a real one, and a controller hears how its vehicle moves
whether a physics world says so or an estimator. Only the stacks name more
than one, since putting crates together is what they are for.

## In a program of your own

A program pulls in the crates it wants by this repository's address, makes
its own runtime, and asks each crate to offer its nodes on it. Its views go in
a second program, a window, because a window keeps the main thread of its
program, and so do Bevy and SDL:

```toml
[dependencies]
triq = { git = "ssh://git@github-derekbenj/Derekbenj/triq.git" }
triq-views = { git = "ssh://git@github-derekbenj/Derekbenj/triq.git" }
triq-peripheral-xbox = { git = "ssh://git@github-derekbenj/Derekbenj/triq-nodes.git" }
triq-algorithm-stereo-depth = { git = "ssh://git@github-derekbenj/Derekbenj/triq-nodes.git" }
```

```rust
// One program: depth and the controllers in one process.
let runtime = Runtime::new("robot")?;
triq_algorithm_stereo_depth::offer(&runtime)?;
triq_peripheral_xbox::offer(&runtime)?.run()        // keeps the main thread, which SDL must have
```

```rust
// Another: one window with every crate's views.
triq_views::run(Runtime::builder("views").pool("views", 2), |views| {
    triq_peripheral_xbox::views(views)?;
    triq_algorithm_stereo_depth::views(views)
})
```

The README of each category says more, and how to add a crate to it:
[peripherals](peripherals/README.md), [simulators](simulators/README.md),
[algorithms](algorithms/README.md). [models](models/README.md) and
[physics/rapier](physics/rapier/README.md) say how a new kind of body is
added. A new message, and its view, goes in
[message-types](message-types/README.md).

Most of it is MIT OR Apache-2.0. The models and the crates of the flight stack
(sensors, estimators, controllers, path managers and path planners) were
ported from [ROScopter](https://github.com/rosflight/roscopter) and
ROSflight's simulator, and are BSD-3-Clause, with the BYU MAGICC lab's notice
in each one's `LICENSE`.

## Where it came from

Until 2026-11-22 these were four repositories, now archived:
`triq-message-types`, `triq-peripherals`, `triq-simulators` and
`triq-algorithms`. Their history is here, each in its folder. Before that,
the same code was in `triq-xbox`, `triq-bevy`, `triq-demo` and `triq-depth`.
