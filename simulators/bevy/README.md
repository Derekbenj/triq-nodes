# triq-simulator-bevy

A [Bevy](https://bevyengine.org) scene whose rig and cameras are
[triq](https://github.com/Derekbenj/triq) nodes: nodes inside an engine that
keeps its own main loop, with messages as large as a camera's frame. It draws
the bodies of physics worlds as well.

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

It has one node of its own, which is always there: `bodies`, which draws the
bodies of physics worlds. Wire a world's list of its bodies to it,

```sh
triq connect physics/world/bodies bevy/bodies/bodies
```

and each body is drawn where the world's newest list says, as a few plain
solids of its shape: a multirotor as two crossed arms with a rotor above each
end, a fixed wing as a fuselage, a wing, a tailplane and a fin, a unicycle as
a chassis between two wheels, a ball, or a box. A body's `size` is the width
of the smallest ball about its centre that holds all of it, and its drawing is
made to fit that ball: a ball fills it, and a box's corners touch it. A red
marker shows which way a multirotor, a unicycle, a ball and a box face, and a
yellow one on a ball and a box which way is their top, so that any turn of
them is seen; a fixed wing shows both by its tail. Every body of a shape is
drawn with the same meshes and colours, scaled to its size, so that Bevy draws
them together.

Any number of worlds may be wired to it, and the bodies of each are its own,
even with the same names. A body that is no longer in its world's list goes,
parts and all; one listed as another shape is made anew, and one listed at
another size is drawn at that size. A world that has sent no list for a second
has stopped, been unwired or gone, and its bodies go too: a world with no
bodies sends an empty list.

What it cannot draw, it says on the node. A shape it does not know is drawn as
a box. A body whose place, attitude or size is not a finite number, whose size
is not more than nothing, or whose attitude is all zeros is not drawn; an
attitude of any other length is made a turn of length one. Of two bodies of
one name in one list, one is drawn.

What the nodes hear and send has the world's axes north, east and down, in
metres, as everything that moves in triq-nodes has: a rig a metre and a half
up is at a down of -1.5. Bevy's own axes are x to the east, y up and z to the
south, and `frames.rs` is the one place the two meet.

The window shows the scene from a view of its own, which starts above it. Hold
the left mouse button and move the mouse to look around; W, A, S and D move
the view the way it looks and sideways, E and Q raise and lower it, Shift
makes it faster. It is Bevy's free camera. What the cameras see is not in the
window: that is for a view to show.

The name of each body is written over it in the window, as its world lists
it: `alpha.body` is the body of the quadcopter `alpha`. A name is over its
body however far off that is, and is not hidden by what stands before the
body, so that a body is found by it. The names are on the window's view
alone: a camera node sends what it sees, with nothing written on it, and a
program run without a window writes none.

The second program is a window that offers two kinds of view: `frame_view`,
which draws a camera's pictures, and `pose_view`, which says where a rig is.
The workbench creates and wires them like any other node.

| File | Lines | What to read it for |
| --- | ---: | --- |
| `lib.rs` | 243 | `views`; the ports of the nodes; the settings of a rig and a camera; when a camera sends, and which mounts it is placed by, as plain functions |
| `rig.rs` | 104 | how a rig moves, and where its mounts are |
| `bodies.rs` | 290 | what each shape is drawn as, and which bodies are drawn and where, as plain data |
| `frames.rs` | 21 | north, east and down, as Bevy has them |
| `scene.rs` | 670 | `app`: nodes inside an engine's own loop, the bodies drawn, and their names written over them; `runtime`, the runtime it keeps, on which a program offers a group of its kinds |

The messages (`XboxState`, `Pose`, `Mounts`, `Frame`, `Body`, `World`) are in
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
well, and offers a group of its kinds on the runtime it keeps. `tests/bodies.rs` builds it without a window in the test itself, wires
pretend worlds to its `bodies` node, and steps it there, a tenth of a second
of its time at each step. All three need a GPU.
