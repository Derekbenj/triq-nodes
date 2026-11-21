# triq-message-types

The messages that [triq](https://github.com/Derekbenj/triq) peripherals,
simulators and algorithms send each other.

A message is kept here, and not with the crate that sends it, so that the
crate that hears it needs nothing of the sender's. A depth node takes a
camera's pictures whether the camera is a simulator's or a real one, and a
rig is driven by whatever sends a controller's state.

| File | Lines | The messages |
| --- | ---: | --- |
| `gamepad.rs` | 72 | `XboxState`: what a game controller is doing, and the names of its buttons |
| `pose.rs` | 57 | `Pose`, and `Mounts`: where a rig is, and where cameras sit on it |
| `image.rs` | 20 | `Frame`: what a camera's picture is, beside its pixels |
| `depth.rs` | 28 | `Depth`: what a depth map is, beside its metres |
| `image/view.rs` | 220 | the view of a camera's picture, with the `views` feature |

```toml
# The messages alone: plain data, and nothing but triq is built.
triq-message-types = { git = "ssh://git@github-derekbenj/Derekbenj/triq-message-types.git" }
# With the view of a camera's picture. This brings `triq-views`, without a window of its own.
triq-message-types = { git = "ssh://git@github-derekbenj/Derekbenj/triq-message-types.git", features = ["views"] }
```

## The view of a picture

Every project with a camera wants to see what it sees, whatever the camera
is, so that one view is here beside its message:

```rust
triq_views::run(Runtime::builder("views").pool("views", 2), triq_message_types::views)   // offers `frame_view` nodes
```

Several crates want this view beside their own, and each asks for it. The
first to ask adds it, and the others find it there: a program names the
crates it uses in any order.

The view draws what its camera sent, as large as fits in its pane. Where a
view is, and what is written above it, is the window's business.

A frame is 8 MB at 1920 x 1080, and a window has one thread to draw with. So
a frame view is a node the runtime runs (`Runtime::register_with`), on the
thread or pool it is placed on. It takes every frame as it arrives, where it
lies in shared memory, and scales it down for the size its picture has in the
window, by the largest whole step that leaves it as sharp there as the frame
itself would be. The window draws what its views left for it, and tells each
how large it drew its picture: that is why the program above gives its
runtime a pool for them.

A view that the window stops drawing, because its pane is closed or behind
another, still takes every frame, so that none counts as lost. It makes no
pictures of them, and asks for nothing to be drawn, until it is drawn again.

The view of any other message is with the crate that sends it.

## Adding a message

A message is plain `#[repr(C)]` data. It is called what `#[type_name]` says,
and that is what two programs agree on, so it never changes once it is in use:

```rust
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Imu")]
pub struct Imu {
    pub acceleration: [f32; 3],
    pub turning: [f32; 3],
}
```

Put it in the file of its subject, or in a new file `subject.rs` that
`lib.rs` names, and add its name to the test in `tests/messages.rs`.

```sh
cargo test --all-features
```
