# triq-message-types

The messages that [triq](https://github.com/Derekbenj/triq) peripherals,
simulators and algorithms send each other, and how each is looked at.

A message is kept here, and not with the crate that sends it, so that the
crate that hears it needs nothing of the sender's. A depth node takes a
camera's pictures whether the camera is a simulator's or a real one, a rig is
driven by whatever sends a controller's state, and a controller flies a body
by the truth the body sends or by an estimator's estimate of it.

| File | Lines | The message | Its view, in the folder beside it | Lines |
| --- | ---: | --- | --- | ---: |
| `gamepad.rs` | 77 | `XboxState`: what a game controller is doing | `controller_view`: its sticks, triggers and buttons | 76 |
| `pose.rs` | 43 | `Pose`: where something is | `pose_view`: where it is, as three numbers | 54 |
| `image.rs` | 20 | `Frame`: what a camera's picture is, beside its pixels | `frame_view`: the picture | 228 |
| `depth.rs` | 33 | `Depth`: what a depth map is, beside its metres | `depth_view`: the map, coloured warm near and cool far | 315 |
| `motion.rs` | 84 | `Motion`, and `Mounts`: how a body moves, and how each place on it where sensors and cameras sit moves with it | | |
| `body.rs` | 62 | `Body`, and `World`: one of the bodies a physics world lists for whatever draws them, and what the list is beside them | | |
| `command.rs` | 220 | `Velocity`, `Acceleration`, `Drive`, `Surfaces`, `Wrench`, `Rotors`: what each kind of body is driven by. `ControlCommand`, `AttitudeCommand`: what a controller is to hold | | |
| `sensor.rs` | 68 | `Imu`, `Gnss`, `Barometer`, `Magnetometer`: what a vehicle's sensors read | | |
| `estimate.rs` | 27 | `EstimatorStatus`: how an estimator is doing, beside its estimate | | |
| `path.rs` | 109 | `Waypoint`, `Mission`, `Trajectory`, `Navigation`: where a vehicle is to fly | | |

```toml
# The messages alone: plain data, and nothing but triq is built.
triq-message-types = { git = "ssh://git@github-derekbenj/Derekbenj/triq-nodes.git" }
# With their views. This brings `triq-views`, without a window of its own.
triq-message-types = { git = "ssh://git@github-derekbenj/Derekbenj/triq-nodes.git", features = ["views"] }
```

## Axes, units and time

Everything that moves is said the same way, so that any two nodes agree:

- The world's axes are north, east and down. A body's own are front, right
  and down. A height of two metres is a down of -2.
- Lengths are metres, times seconds, angles radians, forces newtons.
- An attitude is an x, y, z, w quaternion that turns a body's own axes into
  the world's. A yaw is positive to the right, seen from above. Where roll,
  pitch and yaw are given as angles, yaw is about down, then pitch about the
  right that leaves, then roll about the front that leaves.
- A rate of turning is about the body's own axes, as a gyroscope reads it. A
  yaw rate is that about the body's down, which is how fast yaw changes only
  while the body is level.
- A place is from the world's origin. An estimator's settings say where on
  the earth that is, so that its estimate is from the same origin as the truth.
- What a physics world sends has a `time`: seconds since that world started.
  What is worked out from it is given the same `time`, on through sensors,
  estimators, controllers and what they send back to the body. So the time
  between two messages is the time between the two motions they came from,
  however late either arrived.
- A node with nothing to say sends nothing: an estimator with no estimate
  yet, a path manager before its first mission or after it has landed, a
  controller with nothing to hold. Whoever hears it gives up when nothing
  has come for a while, and so on down to the body, which stops its rotors.
  A vehicle in the air with nowhere to go is not that: its path manager
  holds it where it is.

`Pose` is older than this and says nothing of axes: whoever sends one says
which it means. The rig of `triq-simulator-bevy` sends north, east and down.

## Why the views are here

A view is not a message. It is a way to look at one: a node with an input of
that message, which draws what arrives. All it needs is the message it draws.
It needs nothing of whoever sends it: the view of a picture knows no camera,
and the view of a controller's state reads no controller.

So a view is kept where its message is, as `view.rs` in the folder beside the
message's file, for the reason the message is here and not with its sender:

- Whoever has a message can look at it. A program that hears a camera
  depends on this crate for `Frame` already, and gets the picture's view
  without depending on the simulator the camera happens to be in.
- A new sender of a message that is here has its view the day it is written.
  A real camera needs no view of its own.
- No crate of nodes depends on another for a view, so the workspaces of
  peripherals, simulators and algorithms never need each other.

The drawing is behind the `views` feature. Without it this crate is the
messages and nothing else, and a program that only computes builds no window code.

## Adding views to a window

Each view has a call that adds it to a window of views, and a crate of nodes
adds the views of the messages it sends and hears:

```rust
// What a crate that makes depth maps from two cameras' pictures has for `views`:
pub fn views(views: &mut Views) -> triq::Result {
    triq_message_types::depth_view(views)?;
    triq_message_types::frame_view(views)
}
```

A program asks every crate it uses, in any order. Where two of them want the
same view, the first to ask adds it and the other finds it there.
`triq_message_types::views` adds all four, for a program that wants to look
at whatever comes. The messages of bodies and flight stacks have no views
yet: the workbench charts any number in them.

## Two sorts of view

A small message is drawn by the window itself, each time it draws. The whole
view is the message it listens to and how the newest one is drawn
(`gamepad/view.rs`, `pose/view.rs`):

```rust
Latest::new(runtime, CONTROLLER_VIEW, show)   // fn show(ui: &mut Ui, state: &XboxState)
```

A picture is 8 MB at 1920 x 1080, and a window has one thread to draw with.
So the view of a large message is a node the runtime runs
(`Runtime::register_with`), on the thread or pool it is placed on
(`image/view.rs`, `depth/view.rs`). It takes every message as it arrives,
where it lies in shared memory, and makes of it what the window will draw: a
picture scaled down to the size it has in the window, by the largest whole
step that leaves it as sharp there as the frame itself would be, or a depth
map coloured. The window draws what its views left for it, and tells each how
large it drew its picture. Give the program that has the window a pool for them:

```rust
triq_views::run(Runtime::builder("views").pool("views", 2), triq_message_types::views)
```

A view that the window stops drawing, because its pane is closed or behind
another, still takes every message, so that none counts as lost. It makes no
pictures of them, and asks for nothing to be drawn, until it is drawn again.

## Adding a message

A message is plain `#[repr(C)]` data. It is called what `#[type_name]` says,
and that is what two programs agree on, so it never changes once it is in use:

```rust
#[derive(Debug, Clone, Copy, Default, PartialEq, ZeroCopySend, Fields)]
#[repr(C)]
#[type_name("Range")]
pub struct Range {
    pub time: f64,
    /// Metres to whatever is in front of the sensor.
    pub distance: f64,
}
```

1. Put it in the file of its subject, or in a new file `subject.rs` that
   `lib.rs` names, and add its name to the test in `tests/messages.rs`.
2. Put its view in `subject/view.rs`, with a call that adds it to a window
   unless the window has it, as the others have. Name that call in `views`
   in `lib.rs`, and in the tests in `tests/views.rs`.

```sh
cargo test -p triq-message-types --all-features
```
