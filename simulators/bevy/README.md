# triq-simulator-bevy

A [Bevy](https://bevyengine.org) scene whose rig and cameras are
[triq](https://github.com/Derekbenj/triq) nodes: nodes inside an engine that
keeps its own main loop, with messages as large as a camera's frame.

```sh
cargo run --release -p triq-simulator-bevy                          # runtime "bevy": the scene, in a window
cargo run --release -p triq-simulator-bevy -- --headless            # the same without a window
cargo run --release -p triq-simulator-bevy -- --fps 120             # its frame rate when its window is not in front, or it has none
cargo run --release -p triq-simulator-bevy -- bevy2 --headless      # a second one, as a runtime called "bevy2"
cargo run --release -p triq-simulator-bevy --bin triq-simulator-bevy-views   # a window that shows what the cameras see
```

The first program offers two kinds of node:

- `rig`: something that moves through the scene. Wire a controller's `state`
  to its `controller`: the left stick moves it, the right stick turns it, the
  triggers lower and raise it. It sends where it is as `pose`, and its mounts,
  a row of places for cameras across it, as `mounts`.
- `camera`: rides on a mount, `{"mount": 0}`, of whatever sends the `mounts`
  wired to its own: a rig here, or a body of a physics world. It sends its
  pictures as `image: u8[] + Frame`, the pixels with their width, height and
  number beside them. With nothing wired to `image`, it copies and sends
  nothing.

What the nodes hear and send has the world's axes north, east and down, in
metres, as everything that moves in triq-nodes has: a rig a metre and a half
up is at a down of -1.5. Bevy's own axes are x to the east, y up and z to the
south, and `frames.rs` is the one place the two meet.

The window shows the scene from a view of its own, which starts above it. Hold
the left mouse button and move the mouse to look around; W, A, S and D move
the view the way it looks and sideways, E and Q raise and lower it, Shift
makes it faster. It is Bevy's free camera. What the cameras see is not in the
window: that is for a view to show.

The second program is a window that offers two kinds of view: `frame_view`,
which draws a camera's pictures, and `pose_view`, which says where a rig is.
The workbench creates and wires them like any other node.

| File | Lines | What to read it for |
| --- | ---: | --- |
| `lib.rs` | 231 | `views`; the settings of a rig and a camera; when a camera sends, and which mounts it is placed by, as plain functions |
| `rig.rs` | 104 | how a rig moves, and where its mounts are |
| `frames.rs` | 21 | north, east and down, as Bevy has them |
| `scene.rs` | 480 | `app`: nodes inside an engine's own loop |

The messages (`XboxState`, `Pose`, `Mounts`, `Frame`) are in
`triq-message-types`.

## Frame rates

A camera cannot send more pictures than the program has frames. With its
window in front the program follows the display. Otherwise it keeps time
itself, sixty frames a second unless `--fps` says otherwise, where Bevy alone
would fall back to sixty whenever its window is not in front. Asked for as
many pictures as there are frames, a camera sends every frame; asked for
fewer, it sends them evenly.

Bevy hands each frame back as bytes of its own, so a picture is copied once
more on its way into shared memory. The cameras do that copying all at once,
on Bevy's pool of threads, not one after another.

One program can only carry so many cameras: Bevy takes the frames from the GPU
one after another on a single thread. More cameras go in a second program.
Every `triq-simulator-bevy` builds the same scene, and a camera rides on whatever rig
its `mounts` input is wired to, in any program:

```sh
cargo run --release -p triq-simulator-bevy -- bevy2 --headless --fps 120
triq spawn bevy2 camera camera7 --params '{"width":1920,"height":1080,"hz":120,"mount":6}'
triq connect bevy/rig1/mounts bevy2/camera7/mounts
```

With 1920 x 1080 cameras at 120 a second, six in one program sent 111
pictures a second each, and three in each of two programs sent 120; eight in
one sent 88, and four in each of two about 115. (Measured without windows, on
a machine that was running five more such cameras at the time.)

## Tests

```sh
cargo test -p triq-simulator-bevy
```

`tests/pipeline.rs` runs the real program without a window, and
`tests/shared.rs` builds it on a runtime that offers another kind of node as
well. Both need a GPU.
