# Algorithms

Algorithms as [triq](https://github.com/Derekbenj/triq) nodes: one crate for
each. So far there is one.

| Crate | Folder | What it is |
| --- | --- | --- |
| `triq-algorithm-stereo-depth` | [`stereo-depth/`](stereo-depth) | depth from two cameras side by side, matched on the CPU |

Every crate here is a library, with its tests, and two small programs: one
that offers its nodes, and one that is a window with its views.

```sh
cargo run --release -p triq-algorithm-stereo-depth                                             # the nodes
cargo run --release -p triq-algorithm-stereo-depth --bin triq-algorithm-stereo-depth-views     # the window of its views
cargo test -p triq-algorithm-stereo-depth
```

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
  each can be tested and timed on its own.
- The window is behind the `views` feature. A program that only computes
  builds none.
- A module with parts is `subject.rs` beside a folder `subject/`. There is no `mod.rs`.
- `offer` takes the program's runtime and does not make one: the program may
  offer other crates' nodes on it too.
