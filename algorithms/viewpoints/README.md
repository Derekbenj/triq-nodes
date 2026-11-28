# triq-algorithm-viewpoints

Where to look from, as [triq](https://github.com/Derekbenj/triq) nodes: a camera's place behind or
around something that moves, and a body to draw where something says it is.

Neither kind draws anything, and neither needs whatever does. Each hears a `Motion`, which is
what a body of a physics world sends as its `state` and what an estimator sends as its
`estimate`, and each sends what a renderer already takes: `chase` the `Mounts` a camera rides,
and `shown` the list of bodies a world sends. So a vehicle is followed and drawn the same way
whether a physics world moves it or it is a real one whose estimator says where it is.

```sh
cargo run -p triq-algorithm-viewpoints [runtime name]    # runtime "viewpoints": offers chase and shown
cargo test -p triq-algorithm-viewpoints
```

The quadcopter stack's program offers both kinds too, so that no other program is needed
beside it and a renderer.

## `chase`: a camera that follows a body

It hears `motion: Motion`, and `controller: XboxState` if one is wired, and sends
`mounts: Mounts`, with one mount: where the camera is, and which way it looks, for each motion,
with the motion's time. A camera that rides a body's mount rides it the same way:

```sh
triq spawn quadcopter chase eye                                     # behind and above what it follows
triq connect quadcopter/alpha.body/state quadcopter/eye/motion      # follow alpha's body: or .estimator/estimate
triq spawn bevy camera view --params '{"mount": 0}'                 # a camera of the Bevy simulator
triq connect quadcopter/eye/mounts bevy/view/mounts                 # rides the chase's one mount
triq connect xbox/pad1/state quadcopter/eye/controller              # and a controller takes it round, if wanted
triq change quadcopter/eye '{"distance": 8, "follows_heading": false}'   # one setting or two, as it flies
triq change quadcopter/eye '{"reverse_round": true}'                # the stick takes it round the other way
```

The camera's pictures are the Bevy camera's `image`, for a `frame_view` to show, or anything else
that takes pictures.

The camera is `distance` from the body, `elevation` above it and at `bearing` round it. It
looks at the body. It is level: its right is along the ground whatever the body's tilt, so the
horizon is level in its picture and the body's roll and pitch are seen, not hidden by a camera
that tilts with it. It comes to where it should be with a `lag`, so that a body that jumps, or
an estimate that is noisy, does not shake the picture.

| Setting | Default | What it is |
| --- | --- | --- |
| `distance` | 4 | metres from the body to the camera, more than 0 |
| `bearing` | π | where the camera is round the body, in radians to the right of the way the body faces, or of north if it does not follow the heading: 0 in front of it, π behind it, π/2 to its right |
| `elevation` | 20° in radians | how far above the body it is, as an angle seen from the body; less than 0 is below it; within 85° of level |
| `follows_heading` | true | whether the bearing is from the way the body faces, so that the camera stays behind a body that turns; false keeps it on one side, from north, so that the body is seen to turn |
| `lag` | 0.3 | seconds to close all but e⁻¹ of the way to where it should be, whatever the motions' rate; 0 puts it there at once |
| `orbit_speed` | 1.5 | radians a second a controller's right stick takes it round the body and above it |
| `zoom_speed` | 3 | metres a second a controller's triggers bring it nearer (right) and take it further (left), no nearer than 0.5 m |
| `deadzone` | 0.1 | how far a stick or trigger may be from rest and count as at rest |
| `reverse_round` | false | whether the stick takes it round the body the other way. As it is, the stick held right takes it clockwise seen from above: from behind the body toward the body's left, so the picture turns to the right. Reversed, the camera goes the way the stick does |
| `reverse_up` | false | whether the stick takes it up the other way. As it is, the stick held up takes it higher |

`triq change` changes the settings it names and leaves the rest; new settings put the camera
round the body where they say, whatever a controller did before. A setting that puts it nowhere
is refused, and the old ones kept.

A body pitched straight up or down faces no way over the ground, and the camera stays on the
side it was. A motion older than the last is of a world that started again, and the camera is
where it should be at once. A motion that is not all numbers is reported as the node's error.
The mount's velocity, rates and specific force are nothing: a camera does not need them, and
nothing that does should ride this.

## `shown`: a body where something says it is

It hears `motion: Motion` and sends `bodies: [Body] + World`, a list of one body where the newest
motion is, as a physics world sends the list of its bodies. Whatever draws a world's bodies
draws this one:

```sh
triq spawn quadcopter shown ghost --params '{"name": "alpha by its estimate"}'
triq connect quadcopter/alpha.estimator/estimate quadcopter/ghost/motion
triq connect quadcopter/ghost/bodies bevy/bodies/bodies             # drawn beside alpha's own body
```

In a physics world that shows how far a vehicle's estimate is from the vehicle. With a real
vehicle there is no world to list it, and this is what draws it.

| Setting | Default | What it is |
| --- | --- | --- |
| `name` | `shown` | what the body is called in the list, 1 to 32 characters |
| `shape` | `multirotor` | what it is drawn as: `ball`, `box`, `unicycle`, `multirotor` or `fixed_wing` |
| `size` | 1.0655 | metres: the width of the smallest ball about its centre that holds it; the default is the reference multirotor's |

Whatever draws it takes a list that has stopped coming for a second as a world that has gone,
and stops drawing its body.

## Files

| File | What it is |
| --- | --- |
| `src/lib.rs` | `offer`, and the kinds' names |
| `src/chase.rs` | `Chase`, `ChaseSettings`: where the camera is and which way it looks, as plain arithmetic |
| `src/chase/node.rs` | `ChaseNode`: the chase as a node |
| `src/shown.rs` | `Shown`, `ShownSettings`: a motion as a body to draw |
| `src/shown/node.rs` | `ShownNode`: that as a node |
| `tests/chase.rs` | the camera's place and attitude: the defaults, each setting, the lag at two rates, the controller, the edges |
| `tests/shown.rs` | the body made of a motion, each shape, settings refused |
| `tests/offer.rs` | both kinds over triq |

## What was looked at first

rviz, Foxglove and Gazebo's window each follow something with the viewer's own camera: a mode
of the window, turned with the mouse, and nothing on the message graph. Games keep a camera as a
thing in the world, on an arm behind what it follows, with a lag, level, and turned by a stick.
This is the second: a node, so that its pictures are on the graph for anything to take, it
follows whatever motion it is wired to, and its arithmetic is tested with no renderer. A
follow mode of the Bevy window's own view would be quicker to reach for someone at the window,
and is not here.
