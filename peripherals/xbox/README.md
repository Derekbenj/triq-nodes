# triq-peripheral-xbox

Xbox-style game controllers as [triq](https://github.com/Derekbenj/triq) nodes.

```sh
cargo run --release -p triq-peripheral-xbox              # runtime "xbox": the controllers this machine sees
cargo run --release -p triq-peripheral-xbox -- pads      # the same, as a runtime called "pads"
cargo run --release -p triq-peripheral-xbox --bin triq-peripheral-xbox-views   # a window that shows them
```

The first program offers one kind of node, `xbox`. Each node publishes what
one controller is doing as `state: XboxState`, two hundred times a second.
Which controller is a setting, not a wire: the factory lists the controllers
that are plugged in, and a node is given one's id, `{"device": 3}`.

```sh
triq list                                            # the factory, and the controllers it sees
triq spawn xbox xbox pad1 --params '{"device":3}'
triq fields xbox/pad1/state                          # the numbers inside a state
```

The second is a window that offers `controller_view` nodes, each of which
draws a controller's sticks, triggers and buttons. The workbench creates and
wires them like any other node.

| File | Lines | What to read it for |
| --- | ---: | --- |
| `lib.rs` | 44 | `offer` and `views`: what a program asks this crate for |
| `controllers.rs` | 180 | a device as a node, in a program that keeps its own loop |
| `sdl.rs` | 112 | reading real controllers, and the loop that does |
| `view.rs` | 68 | a view of a small message, in one call |

The message, `XboxState`, is in `triq-message-types`. Sticks are raw values,
-32768 to 32767, with positive Y pointing down, as SDL gives them.

## The view

A state is small, so the whole view is one call, in `ControllerViews::new`:
the message it listens to and how the newest one is drawn.

```rust
Latest::new(runtime, CONTROLLER_VIEW, show)   // fn show(ui: &mut Ui, state: &XboxState)
```

`triq-views` does the rest. Each view is a node with one input, called
`input`, which the window runs itself, reading it as it draws.
