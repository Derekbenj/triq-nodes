# Peripherals

Devices as [triq](https://github.com/Derekbenj/triq) nodes: one crate for
each kind of device. So far there is one.

| Crate | Folder | What it is |
| --- | --- | --- |
| `triq-peripheral-xbox` | [`xbox/`](xbox) | Xbox-style game controllers, read with SDL3 |

Every crate here is a library, with its tests, and two small programs: one
that offers its nodes, and one that is a window with its view.

```sh
cargo run --release -p triq-peripheral-xbox                                      # the nodes
cargo run --release -p triq-peripheral-xbox --bin triq-peripheral-xbox-views     # the window of its view
cargo test -p triq-peripheral-xbox
```

## In a program of your own

A program that wants several crates' nodes in one process makes the runtime
itself, and asks each crate to offer its nodes on it. A crate has two calls
for that, and they are the whole of what its own two programs do:

```rust
let runtime = Runtime::new("robot")?;
// ... what other crates offer on the same runtime ...
triq_peripheral_xbox::offer(&runtime)?.run()        // keeps the main thread, which SDL must have
```

```rust
triq_views::run(Runtime::builder("views"), |views| {
    triq_peripheral_xbox::views(views)?;            // adds `controller_view`, the view of what it sends
    // ... the views of other crates ...
    Ok(())
})
```

```toml
# Everything: the nodes, the view, and the two programs.
triq-peripheral-xbox = { git = "ssh://git@github-derekbenj/Derekbenj/triq-nodes.git" }
# The view alone, for a window of views. No SDL is built.
triq-peripheral-xbox = { git = "ssh://git@github-derekbenj/Derekbenj/triq-nodes.git", default-features = false, features = ["views"] }
```

A window keeps the main thread of its program, and so does SDL. A program
that reads controllers and a program that shows views are therefore two.

## Adding a peripheral

A peripheral is a folder here and a line in `members` of the
`Cargo.toml` at the top of triq-nodes. It
has the shape that `xbox/` has:

```
name/
  Cargo.toml                          the crate triq-peripheral-name
  src/
    lib.rs                            offer() and views(): what a program asks the crate for
    ...                               the nodes, a file for each subject
    bin/
      triq-peripheral-name.rs         a program that offers the nodes
      triq-peripheral-name-views.rs   a window with its view
  tests/                              a file for each subject
```

- The messages it sends go in `triq-message-types`, so that whoever hears
  them needs nothing of this crate. The view of a message is kept beside it
  there, and `views` here names the ones this crate's messages have.
- What is heavy to build is behind a feature, as SDL is behind `sdl`, and the
  window is behind `views`. A program that only shows a device then builds no
  driver, and one that only reads it builds no window.
- A module with parts is `subject.rs` beside a folder `subject/`. There is no `mod.rs`.
- `offer` takes the program's runtime and does not make one: the program may
  offer other crates' nodes on it too.
