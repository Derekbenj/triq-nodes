# Algorithms

Algorithms as [triq](https://github.com/Derekbenj/triq) nodes: one crate for
each section of what a robot computes.

| Crate | Folder | What it is |
| --- | --- | --- |
| `triq-algorithm-stereo-depth` | [`stereo-depth/`](stereo-depth) | depth from two cameras side by side, matched on the CPU |
| `triq-algorithm-sensors` | [`sensors/`](sensors) | an IMU, a satellite receiver, a barometer and a magnetometer, which ride a body's mount and read it with their own errors |
| `triq-algorithm-estimators` | [`estimators/`](estimators) | how a vehicle moves, worked out from what its sensors read |
| `triq-algorithm-controllers` | [`controllers/`](controllers) | two controllers of a multirotor, the two followers that tell them where to fly, a pilot's sticks as commands, and a signal generator |
| `triq-algorithm-path-managers` | [`path-managers/`](path-managers) | from a mission's waypoints to where a vehicle should be at each moment: its takeoff, legs, holds, return and landing |
| `triq-algorithm-path-planners` | [`path-planners/`](path-planners) | the mission a vehicle is to fly |
| `triq-algorithm-viewpoints` | [`viewpoints/`](viewpoints) | where to look from: a camera's place behind or around something that moves, and a body to draw where something says it is |

[`firmware-sils/`](firmware-sils) is kept for a flight controller's firmware run as a node; nothing
is there yet.

The five from the sensors to the path planners are a flight stack. Each hears and sends messages of
`triq-message-types` and knows nothing of the others, so they are put together
by connecting them, and one is exchanged for another the same way: a
controller hears how its vehicle moves as a `Motion`, whether that is a body's
own state or an estimator's estimate. [`stacks/quadcopter`](../stacks/quadcopter)
is a program that puts them together, with a physics world, as one kind of
node: a whole quadcopter.

Every crate here is a library, with its tests, and a small program that
offers its nodes. Stereo depth has a second, a window with its views.

```sh
cargo run --release -p triq-algorithm-stereo-depth                                             # the nodes
cargo run --release -p triq-algorithm-stereo-depth --bin triq-algorithm-stereo-depth-views     # the window of its views
cargo run --release -p triq-algorithm-controllers                                              # and so on, a crate at a time
cargo test -p triq-algorithm-stereo-depth
```

Stereo depth is MIT OR Apache-2.0. The crates of the flight stack were ported
from [ROScopter](https://github.com/rosflight/roscopter) and ROSflight's
simulator, by way of an earlier port to Rust, and are BSD-3-Clause, with the
BYU MAGICC lab's notice in each one's `LICENSE`. Each one's README says what
was checked against the original and what was changed.

## In a program of your own

A program that wants several crates' nodes in one process makes the runtime
itself, and asks each crate to offer its nodes on it. An algorithm's nodes
run on triq's threads, so they go in any program, beside whatever else it has:

```rust
let runtime = Runtime::new("robot")?;
triq_algorithm_stereo_depth::offer(&runtime)?;
// ... what other crates offer on the same runtime ...
runtime.wait();
```

```rust
triq_views::run(Runtime::builder("views").pool("views", 2), |views| {
    triq_algorithm_stereo_depth::views(views)?;     // adds `depth_view` and `frame_view`
    // ... the views of other crates ...
    Ok(())
})
```

```toml
# Everything: the nodes, the views, and the two programs.
triq-algorithm-stereo-depth = { git = "ssh://git@github-derekbenj/Derekbenj/triq-nodes.git" }
# The nodes alone. No window is built.
triq-algorithm-stereo-depth = { git = "ssh://git@github-derekbenj/Derekbenj/triq-nodes.git", default-features = false }
```

## Adding an algorithm

An algorithm is a folder here and a line in `members` of the
`Cargo.toml` at the top of triq-nodes. It has
the shape that `stereo-depth/` has:

```
name/
  Cargo.toml                          the crate triq-algorithm-name
  src/
    lib.rs                            offer() and views(): what a program asks the crate for
    node.rs                           the node: what it hears, what it sends
    ...                               the work, a file for each subject
    bin/
      triq-algorithm-name.rs          a program that offers the nodes
      triq-algorithm-name-views.rs    a window with its views
  tests/                              a file for each subject
```

- The messages it hears and sends are in `triq-message-types`, so that it
  needs nothing of whatever is at the other end: a depth node takes a
  camera's pictures whether the camera is a simulator's or a real one. A new
  message goes there too, with its view beside it, and `views` here names the
  views of the messages this crate sends and hears.
- The work is plain functions over plain data, apart from the node, so that
  each can be tested and timed on its own. A crate with several kinds of node
  has a file for each, `kind.rs`, with the kind's arithmetic as a plain struct,
  and the node around it in `kind/node.rs`.
- The window is behind the `views` feature. A program that only computes
  builds none.
- A module with parts is `subject.rs` beside a folder `subject/`. There is no `mod.rs`.
- `offer` takes the program's runtime and does not make one: the program may
  offer other crates' nodes on it too.
