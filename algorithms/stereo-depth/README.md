# triq-algorithm-stereo-depth

Depth from two cameras side by side, as a [triq](https://github.com/Derekbenj/triq)
node. It takes `u8[] + Frame` from a camera on the left and one on the right,
and the `Mounts` the two ride, and sends metres as `f32[] + Depth`. The
matching is census and semi-global matching (SGM), on every CPU core.

```sh
cargo run --release -p triq-algorithm-stereo-depth              # runtime "depth-cpu": offers `stereo_depth_cpu` nodes
cargo run --release -p triq-algorithm-stereo-depth --bin triq-algorithm-stereo-depth-views   # runtime "depth-views": a window
```

The first program offers one kind of node, `stereo_depth_cpu`. The second is
a window that offers `depth_view`, and `frame_view` so that a camera's
picture can be seen beside the depth made from it.

## Run it live

With `triq-simulator-bevy` running as the runtime `bevy`, wire it with the
`triq` tool, or by the same steps in the workbench:

```sh
triq spawn bevy rig rig1
triq spawn bevy camera left  --params '{"mount": 0, "hz": 120}'
triq spawn bevy camera right --params '{"mount": 1, "hz": 120}'
triq connect bevy/rig1/mounts bevy/left/mounts
triq connect bevy/rig1/mounts bevy/right/mounts
triq spawn depth-cpu stereo_depth_cpu depth
triq connect bevy/left/image  depth-cpu/depth/left
triq connect bevy/right/image depth-cpu/depth/right
triq connect bevy/rig1/mounts depth-cpu/depth/mounts
triq spawn depth-views depth_view depth --params '{"near_m": 2, "far_m": 15}'
triq connect depth-cpu/depth/depth depth-views/depth/depth
```

[`triq-stack-stereo-rig`](../../stacks/stereo-rig) is one program that makes the rig, its two
cameras and this node as one kind, wired as above.

**`hz` matters.** A camera sends at most one picture a frame, so it never sends faster than its
program runs: 120 frames a second at most here. Asked for at least as many pictures as its program
has frames, it sends every frame, and so does the other camera, so every pair belongs together.
`"hz": 120` does that whether the program runs at 60 or at 120. Asked for fewer, each camera picks
its frames by a clock that starts when it is created, and two cameras can settle on alternate
frames and never send together. A node whose pictures never pair says so on its card: "left and
right pictures arrive 8.3 ms apart". For fewer depth maps than frames, let both cameras send every
frame anyway: the node always works on the newest pair and passes over the rest.

The view is `depth_view`: depth coloured warm near and cool far, unknown grey, with what the map
says about itself (its size, time in the node, how far apart its pictures were sent, how much is
known, what was skipped) and the scale.

The depth node's `fov_degrees` must match the cameras' `fov_degrees`: 60 unless it was changed. How
far apart the cameras are it hears from the rig's `mounts` (below), so the rig's `spacing` is the
one number to change. `depth_view`'s `near_m` and `far_m` set its colours:
everything triq-simulator-bevy shows from where the rig starts is between 2.6 and 14 m. Its `spacing` says how
the colours are spread between them, and the legend's middle label says what the middle colour is:

| `spacing` | Each step of colour is | With the default 0.5 to 20 m, 2.6 to 14 m takes |
| --- | --- | --- |
| `"log"` (the default) | the same ratio of distance: 1 to 2 m as much as 8 to 16 m | 46% of the colours |
| `"nearness"` | the same step of disparity, so near is spread out and far crowded together | 16% of the colours |

## How far apart the cameras are

Every depth is the focal length times the baseline, over the disparity: a baseline that is wrong
makes every depth wrong by the same ratio, and nothing in the pictures says so. So the node hears
the mounts its cameras ride, the same `mounts` the cameras hear, and the distance between the left
camera's mount and the right one's is its baseline. Which two they are is `left_mount` and
`right_mount`, 0 and 1: the cameras' own `mount` settings, typed once more. The baseline is taken
from the newest mounts heard when a pair is matched, and `Depth::baseline_m` says what it was.

Until it hears mounts it uses `baseline_m`, as it always has: everything wired as before works as
before, and two real cameras that ride nothing that sends mounts have their baseline typed. Mounts
that stop coming are kept, when their rig is paused, removed or unwired: cameras that ride nothing
stay where they were, so the mounts they last heard still say how far apart they are. New settings
forget them, and the node goes by `baseline_m` until it hears mounts again. So a node whose mounts
are unwired on purpose is given its settings again.

This is not quite what was asked of it, which was to use `baseline_m` whenever nothing is wired to
`mounts`. triq does not tell a node that an input is no longer wired, and a node cannot tell a rig
that is gone from one that is paused or sends less often, so the node keeps what it last heard
until it is told otherwise, by new settings.

| The mounts heard | The node |
| --- | --- |
| side by side, any distance apart, the rig turned, pitched or rolled however | that distance is the baseline |
| one of the two mounts not there, a number that is not finite, or the two in one place | says so on its card, and matches the pair with the last baseline mounts gave, or `baseline_m` if none have |
| not side by side, or not facing the same way | says so on its card, and makes no map of the pair |

The matching takes the right camera to be beside the left one, along the left one's own right, and
facing the same way: it searches along rows, and only to the left. Cameras one above the other, one
ahead of the other, the wrong way round or turned apart see pictures whose depths mean nothing, so
the node checks the mounts, which say where each is and which way it faces, and sends nothing for
them rather than depths that are wrong. It allows what moves a point of the picture half a pixel at
the default camera, 320 x 240 and sixty degrees, whose focal length is 207.8 pixels:

| Off side by side | Allowed | Half a pixel, because |
| --- | --- | --- |
| below, above or ahead of the row | 8e-3 of the distance between the mounts | a point moves off its row by that share of its disparity, at most 63 pixels: 8e-3 x 63 = 0.50 |
| turned, pitched or rolled apart | 2.4e-3 rad | a point moves by about the focal length times the turn: 2.4e-3 x 207.8 = 0.50 |

A millimetre off the row at 0.24 m is 0.26 pixels, and a tenth of a degree 0.36: both are matched.
Larger pictures have a longer focal length, and what is allowed moves their points further.

Of these, one moves depths all one way: two cameras turned inward or outward, about their own
down. Every disparity is then off by the same amount, the focal length times the turn, and every
depth by what that is worth: at the limit, half a pixel, about 6% at 6.3 m with the cameras 0.24 m
apart, where a point is 7.9 pixels apart; a fifth of a pixel, about 2.6%. It is more the further
off a point is. The others move points off their rows, or some nearer and some further, which
makes a pair harder to match but does not push its depths all one way.

A rig far from the world's origin places its mounts in `f32`, which takes steps of a millimetre at
10 km and of a centimetre at 100 km: its mounts are off their row, and off their spacing, by what
those numbers cannot say. Four such steps at the mounts' distance from the origin are allowed off
the row as well, and the baseline is only as exact as the mounts' numbers.

Mounts arrive sooner than pictures, which a renderer hands back a frame or more after it drew them.
So when the cameras are moved apart, the few pairs in flight, drawn with the old spacing, are
matched with the new baseline, and their depths are off by the ratio of the two for those few
frames. The maps after them are right. A rig keeps its baseline as it moves and turns, so only a
change of spacing does this, and that is made by hand.

## Cameras that change while they run

The node aligns the two cameras by when their pictures were sent, the one clock they share. Neither
camera's `Frame::number` nor triq's sequence number can do it: each counts that camera's own pictures,
so left 57 and right 57 need not be the same moment. triq-simulator-bevy sends both cameras' pictures of a frame
in the same step, within about a millisecond, and frames are 8.3 ms apart at 120 a second; two pictures
pair when they were sent at most 4 ms apart. So, with nothing to set up:

| The cameras | The node |
| --- | --- |
| both send every frame | a map for every frame it has time for, always of the newest pair |
| one at a lower rate, in step with the other (120 and 60) | a map for every frame both sent; never a picture with another frame's |
| on alternate frames, or from programs that are not in step | no maps; after a second its card says how far apart they arrive |
| a rate changed while running, out of step and back | the maps stop while they are out of step and start again when they are not |
| one wired, or one stopped or unwired | no maps; after a second: "pictures from the left camera only: nothing from the right camera for 1.2 s" |
| both wired, at any time | maps from the first pair on |
| a camera removed and made again, counting from one | maps again as soon as it sends; nothing is rewired, as triq keeps the connection |

## How fast, and how right

`cargo test --release -p triq-algorithm-stereo-depth --test timing -- --ignored --nocapture` times a
depth map from two grey pictures of the spoofed rig. On an Apple M5 (4 performance and 6 efficiency
cores), with other programs running:

| Pictures | Disparities | A depth map | Census | Cost | Aggregate | Select |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 320 x 240 | 64 | 6.7 ms | 0.6 ms | 0.7 ms | 3.0 ms | 0.9 ms |
| 640 x 480 | 128 | 38.1 ms | 1.9 ms | 5.8 ms | 21.9 ms | 8.5 ms |

At 320 x 240 the node keeps up with every pair of two cameras that send 120 pictures a second. That,
and what follows, was measured where this code was written, in the `triq-depth` repository, whose
bench tool and GPU matcher were not brought here.

**How right**, scored against the spoofed rig's truth. *Known*: pixels both cameras see that have
an answer. *Bad-1*: answers more than a pixel off. *Invented*: sky given a disparity. "As sent" is
after the node's clean-ups.

| Scene | Pictures | Output | Known | Bad-1 | Mean error | Invented sky |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| textured | 320 x 240 | matcher alone | 98.1% | 0.77% | 0.22 px | 60.3% |
| textured | 320 x 240 | as sent | 98.1% | 0.30% | 0.15 px | 13.2% |
| flat colours, as triq-simulator-bevy | 320 x 240 | matcher alone | 84.1% | 14.03% | 0.63 px | 64.1% |
| flat colours, as triq-simulator-bevy | 320 x 240 | as sent | 55.7% | 7.76% | 0.51 px | 12.9% |

## What the tests turned up

- **SGM invents the sky.** Its paths carry the floor's and the blocks' disparities into a flat sky,
  and neither the uniqueness check nor the left-right check can tell: the sky has no evidence either
  way. A flat region that runs off the edge of the picture has nothing anchoring it on that side,
  so the node drops those (`drop_open_flats`). A cube's face, enclosed by its edges, keeps its answer.
- **The sky seen through the gate stays invented.** It is framed on every side by the posts, the
  crossbar and the far edge of the floor, and to two cameras it looks exactly like a flat panel
  filling the gate. That is the 13% left in the table.
- **triq-simulator-bevy's flat colours are hard for any matcher that looks at the pictures alone.** Only edges
  carry information; about half of what both cameras see gets an answer once open flat regions are
  dropped. Texture on the scene, or a projected pattern as real depth cameras use, would change that.
- **Census cannot tell one flat colour from another**: a flat face matches a flat sky for nothing.
  `ad_cap` adds a capped brightness difference to the cost. On the spoofed flat scene it helped a
  little; on triq-simulator-bevy's own renders it helped on every count, so it is on, at 16, by
  default. `{"ad_cap": 0}` matches on census alone.
- **Small details of a loop decide its speed.** Keeping the least of a path step from the value
  computed, rather than reading it back through the reference just written, made aggregation three
  times faster; the compiler had stopped doing eight disparities at a time. Spreading the downward
  passes over all ten cores was slower than running them on one thread each: stopping every thread
  at every row cost more than the work, and the efficiency cores set the pace.

## Tests

```sh
cargo test -p triq-algorithm-stereo-depth
```

| File | What is held to what |
| --- | --- |
| `geometry.rs`, `grey.rs`, `params.rs` | lens and disparity arithmetic; grey; settings |
| `baseline.rs` | the baseline of mounts in a row, of a rig turned, pitched and rolled, and each kind of mounts that gives none; which mounts, as settings |
| `pairing.rs` | pairing by stamp: in phase, out of phase, bunched, at 120 frames a second, overloaded |
| `synthetic.rs`, `metrics.rs` | the spoofed rig against f·B/Z, and how an answer is scored |
| `census.rs`, `cost.rs`, `sgm.rs`, `select.rs` | each stage on its own: census bits, costs, every path against a slow, obvious version of the recurrence, the choice of disparity |
| `post.rs` | the clean-ups |
| `scenes.rs` | whole scenes scored against the truth |
| `node.rs` | the node in a runtime, with a matcher that is told its answers |
| `mounts.rs` | the same, hearing mounts: the baseline they say, `baseline_m` without them, mounts that stop coming and new settings, mounts it cannot use, and runs that bring only mounts |
| `offer.rs` | the node as the crate offers it, on a runtime that offers other kinds too, fed rendered pictures |
| `views.rs` | both kinds of view as the crate adds them to a window, each drawing what it is wired to |

## Where the code is

| File | Lines | What it holds |
| --- | ---: | --- |
| `lib.rs` | 244 | `offer` and `views`; `MatchParams`, `StereoParams`; `baseline_m`, the baseline from the mounts |
| `node.rs` | 243 | the node, written over a `Matcher` |
| `pairing.rs` | 88 | which left picture goes with which right one |
| `matcher.rs`, `matcher/{census,cost,sgm,select}.rs` | 400 | the CPU matcher and its four stages |
| `post.rs` | 132 | median, open flat regions, small islands |
| `geometry.rs`, `grey.rs` | 56 | disparity and metres; a picture as grey |
| `synthetic.rs`, `metrics.rs` | 373 | the spoofed rig, a ray tracer of the simulator's world, and how an answer is scored |

The messages (`Frame`, `Depth`) are in `triq-message-types`, each with its view beside it.

## Settings

All of them can change while the node runs:

| Setting | Default | Meaning |
| --- | --- | --- |
| `fov_degrees` | 60 | the cameras' vertical field of view |
| `baseline_m` | 0.24 | how far apart the cameras are until mounts are heard, and after new settings, which forget them |
| `left_mount`, `right_mount` | 0, 1 | the mounts the cameras ride, two different ones of the eight a body may have |
| `pair_within_ms` | 4 | two pictures pair when sent at most this far apart |
| `disparities` | 64 | searched from 0 to one less; a multiple of 4 up to 256. 64 sees as near as 0.8 m at 320 x 240 |
| `p1`, `p2` | 10, 120 | the penalties for a step of one pixel in disparity, and for a bigger jump |
| `paths` | 8 | 4 or 8 directions |
| `uniqueness` | 10 | percent by which the best match must beat any other but its neighbours |
| `lr_check` | true | keep a match only if the right picture agrees |
| `ad_cap` | 16 | the most a difference in brightness adds to a cost |
| `median`, `drop_open_flats`, `speckle_px` | true, true, 0 | the clean-ups |
