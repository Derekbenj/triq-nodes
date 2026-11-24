# triq-stack-stereo-rig

A rig you fly about with an Xbox controller, two cameras on it side by side, and the depth those
two cameras see, in one program. The rig is a slab in a small Bevy scene, a checkered floor and a
few coloured blocks; it goes wherever the controller sends it, with no physics in the way. The
program offers the whole rig as one kind of [triq](https://github.com/Derekbenj/triq) node,
`stereo_rig`, and makes one as it starts. A person makes one wire by hand: from the controller to
the rig.

```
controller ─▶ rig ─▶ mounts ─▶ left camera, on mount 0 ─▶ image ─▶ depth ─▶ depth
                        ├────▶ right camera, on mount 1 ─▶ image ─▶
                        └──────────────────────────────────────────▶
```

## Fly it

Three programs, each in a terminal of its own, from anywhere in the workspace:

```sh
cargo run --release -p triq-peripheral-xbox                                                   # runtime "xbox": the controllers this machine sees
cargo run --release -p triq-stack-stereo-rig                                                  # runtime "stereo-rig": the scene, in a window, and the stereo rig rig1
cargo run --release -p triq-algorithm-stereo-depth --bin triq-algorithm-stereo-depth-views    # runtime "depth-views": a window for the depth
```

Then, with the `triq` tool (triq's [README](https://github.com/Derekbenj/triq#from-another-program)
says how to install it), or by the same steps in the workbench:

```sh
triq list                                                    # the controllers the xbox runtime sees, each with an id
triq spawn xbox xbox pad1 --params '{"device": 3}'           # a node for the controller of an id it shows
triq connect xbox/pad1/state stereo-rig/rig1.rig/controller  # the one wire: the program prints it as it starts
triq spawn depth-views depth_view depth --params '{"near_m": 2, "far_m": 15}'
triq connect stereo-rig/rig1.depth/depth depth-views/depth/depth
```

The left stick moves the rig over the ground, the right stick turns and tilts it, and the triggers
raise and lower it. The depth window colours what is near warm and what is far cool, and grey what
the two cameras cannot tell; all the scene shows from where the rig starts is between 2.6 and 14 m.
The same window shows what a camera sees beside it:

```sh
triq spawn depth-views frame_view left
triq connect stereo-rig/rig1.left/image depth-views/left/image
```

`cargo run --release -p triq-stack-stereo-rig -- --headless` runs it without a window, and
`-- --fps 120` draws 120 frames a second when it keeps time itself (without a window, or with its
window not in front): sixty unless told otherwise. A first argument that is not one of those names
the runtime, `-- stereo2` for a second program beside the first.

## Move the cameras apart

How far apart the cameras are is one setting, the rig's `spacing`, 0.24 m unless told otherwise.
The depth node hears the rig's mounts as the cameras do, so it follows:

```sh
triq set stereo-rig/rig1.rig '{"spacing": 0.5}'
```

`triq set` gives a node all its settings, and those left out are their defaults. So a person who
has changed any other setting of the rig gives it again with the new spacing, in the same command,
or it goes back to its default: until triq can change one setting alone, that is up to whoever
sets it.

For a moment after the cameras move apart, the depth of pictures already on their way is wrong by
the ratio of the two spacings, as the depth crate's README says: a map or two, for as long as a
picture takes to come back from the renderer. Going from 0.24 to 0.5 m, the blue block's face
3.57 m away was seen once at 7.42 m, 0.5 / 0.24 times as far.
The depth node's `baseline_m` is for cameras that ride nothing that sends mounts; here it is used
only until the rig's first mounts arrive, and after the depth node is given its settings again,
until the next mounts, a hundredth of a second later.

## More than one

```sh
triq spawn stereo-rig stereo_rig rig2
triq spawn xbox xbox pad2 --params '{"device": 4}'           # a second controller, of the id `triq list` shows
triq connect xbox/pad2/state stereo-rig/rig2.rig/controller
```

Each stereo rig asked for under a name, `rig2`, is the nodes `rig2.rig`, `rig2.left`, `rig2.right`
and `rig2.depth`, in a group of that name, wired within it: one rig does not hear another. A node's
whole name is at most 32 characters, so a stereo rig's is at most 26. Every member takes the
settings the group gives it, not those in the request, as every triq group does; change them on
the nodes afterwards.

A stereo rig is not removed as one: `triq remove stereo-rig/rig2` finds no node of that name.
Remove its four nodes, by name:

```sh
triq remove stereo-rig/rig2.rig
triq remove stereo-rig/rig2.left
triq remove stereo-rig/rig2.right
triq remove stereo-rig/rig2.depth
```

## What each part is

| Node | Kind | From | What it is |
| --- | --- | --- | --- |
| `rig1.rig` | `rig` | [triq-simulator-bevy](../../simulators/bevy) | the slab the controller moves, and its two mounts in a row across it, `spacing` apart |
| `rig1.left`, `rig1.right` | `camera` | [triq-simulator-bevy](../../simulators/bevy) | a camera on mount 0 and one on mount 1, 320 x 240, sixty degrees from top to bottom, sending every frame |
| `rig1.depth` | `stereo_depth_cpu` | [triq-algorithm-stereo-depth](../../algorithms/stereo-depth) | depth from the two cameras' pictures, on every core, its baseline from the rig's mounts |
| `pad1` | `xbox` | [triq-peripheral-xbox](../../peripherals/xbox), another program | what a controller is doing; SDL keeps a main thread of its own, so it is in a program of its own |

Each node keeps its crate's own settings, which agree with each other: two mounts 0.24 m apart, and
the cameras' field of view the depth node's. The group says only which mount each camera rides, and
that both send every frame the program draws, so that the two pictures of a frame always pair.
Asked for fewer pictures than there are frames, each camera picks its frames by its own clock: two
made together start in step and pair, but two that fall out of step can settle on alternate
frames and never pair again. The cameras ask for 1000 a second, the most a camera's pacing takes,
which is every frame however fast the program draws.

Bevy keeps the program's main thread, and the rig and the cameras are nodes it runs in its own loop;
the depth nodes run on the runtime's threads. The messages (`XboxState`, `Mounts`, `Frame`,
`Depth`) are in [triq-message-types](../../message-types).

## In a program of your own

`program` builds this program on a runtime of your own, which may offer other crates' kinds first:

```rust
let runtime = Runtime::new("robot")?;
// ... what other crates offer on the same runtime ...
triq_stack_stereo_rig::program(runtime, false, 120.0)?.run();   // Bevy keeps the main thread
```

It is the depth crate's `offer`, the scene, this crate's `offer` and `rig1`, in that order. The
stereo rig is made of the kinds the scene and the depth crate offer, and a group can only be made
of kinds its runtime already offers; the scene offers its own as it is built, on the runtime it
keeps, and hands that runtime back. A program that wants no `rig1` makes the same calls itself:

```rust
triq_algorithm_stereo_depth::offer(&runtime)?;
let mut app = triq_simulator_bevy::app(runtime, false, 120.0)?;
triq_stack_stereo_rig::offer(triq_simulator_bevy::runtime(&app))?;
app.run();
```

| File | Lines | What to read it for |
| --- | ---: | --- |
| `src/lib.rs` | 74 | `program`, `offer`, and the group: its nodes, their settings and its wires |
| `src/bin/triq-stack-stereo-rig.rs` | 32 | the program's arguments, and the one wire it says to make |

## Tests

```sh
cargo test -p triq-stack-stereo-rig
```

`tests/group.rs` builds the program with `program`, as its `main` does, without running it, and
checks what it offers, that it has made `rig1`, and what a stereo rig is made of and wired to.

`tests/program.rs` runs the program without a window, flies a stereo rig with a pretend
controller, and holds its depth to the blue block's face in the scene, 6.3 m ahead of where a rig
starts. Bevy draws without smoothing: a pixel is the face's when the face covers its middle, so
the test works out at which pixels each picture has the face's edges, and so how many whole pixels
apart the two pictures show it. The matcher places its answer at most half a pixel from that,
with the parabola through its costs, and that is all each check allows. To make half a pixel worth
little, the rig flown has its cameras made 640 x 480 and its mounts half a metre apart before
anything is measured, and the face is measured 33 pixels apart or more: no check allows more than
5% of the face's distance, and one that would fails at once. The face is checked at rest where the
rig starts; after it has flown two metres towards it; and with the rig's `spacing` set to 0.4 m
and nothing else touched, when the depth says the new baseline. A second stereo rig hears none of
it. A depth node set to see 58 or 62 degrees, or cameras that see 64, fail it. It renders, and so
needs a GPU, as triq-simulator-bevy's own `tests/pipeline.rs` does.
