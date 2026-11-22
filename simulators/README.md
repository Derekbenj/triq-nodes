# Simulators

Simulated worlds whose parts are [triq](https://github.com/Derekbenj/triq)
nodes: one crate for each engine. So far there is one.

| Crate | Folder | What it is |
| --- | --- | --- |
| `triq-simulator-bevy` | [`bevy/`](bevy) | a Bevy scene with a rig that a controller drives, and cameras that ride on it |

Every crate here is a library, with its tests, and two small programs: one
that offers its nodes, and one that is a window with its views.

```sh
cargo run --release -p triq-simulator-bevy -- --fps 120                          # the nodes
cargo run --release -p triq-simulator-bevy --bin triq-simulator-bevy-views       # the window of its views
cargo test -p triq-simulator-bevy
```

## In a program of your own

A program that wants several crates' nodes in one process makes the runtime
itself, offers what it likes on it, and hands it to the simulator, which
keeps it and the main thread from there on:

```rust
let runtime = Runtime::new("sim")?;
// ... what other crates offer on the same runtime ...
triq_simulator_bevy::app(runtime, false, 120.0)?.run();
```

```rust
triq_views::run(Runtime::builder("views").pool("views", 2), |views| {
    triq_simulator_bevy::views(views)?;             // adds `frame_view` and `pose_view`
    // ... the views of other crates ...
    Ok(())
})
```

```toml
# Everything: the nodes, the views, and the two programs.
triq-simulator-bevy = { git = "ssh://git@github-derekbenj/Derekbenj/triq-nodes.git" }
# The views alone, for a window of views. No Bevy is built.
triq-simulator-bevy = { git = "ssh://git@github-derekbenj/Derekbenj/triq-nodes.git", default-features = false, features = ["views"] }
```

A window keeps the main thread of its program, and an engine has a window of
its own. A simulator and a window of views are therefore two programs.

## Adding a simulator

A simulator is a folder here and a line in `members` of the
`Cargo.toml` at the top of triq-nodes: another
engine, or a renderer written with wgpu. It has the shape that `bevy/` has:

```
name/
  Cargo.toml                          the crate triq-simulator-name
  src/
    lib.rs                            app() and views(): what a program asks the crate for
    ...                               the nodes, a file for each subject
    bin/
      triq-simulator-name.rs          a program that offers the nodes
      triq-simulator-name-views.rs    a window with its views
  tests/                              a file for each subject
```

- The messages it sends and hears are in `triq-message-types`: a camera here
  sends what a real one sends, and a rig hears what any controller sends. A
  new message goes there too, with its view beside it, and `views` here names
  the views of the messages this crate sends.
- The engine is behind a feature, as Bevy is behind `engine`, and the window
  is behind `views`. A program that only shows pictures builds no engine.
- A module with parts is `subject.rs` beside a folder `subject/`. There is no `mod.rs`.
- What builds the simulator takes the program's runtime and does not make
  one: the program may offer other crates' nodes on it first.
