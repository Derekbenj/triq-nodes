# triq-peripheral-xbox

Xbox-style game controllers as [triq](https://github.com/Derekbenj/triq) nodes.

```sh
cargo run --release -p triq-peripheral-xbox              # runtime "xbox": the controllers this machine sees
cargo run --release -p triq-peripheral-xbox -- pads      # the same, as a runtime called "pads"
cargo run --release -p triq-peripheral-xbox --bin triq-peripheral-xbox-views   # a window that shows them
```

The first program offers one kind of node, `xbox`. Each node publishes what
one controller is doing as `state: XboxState`, once for each message from it.
Which controller is a setting, not a wire: the factory lists the controllers
that are plugged in, and a node is given one's id, `{"device": 3}`.

```sh
triq list                                            # the factory, and the controllers it sees
triq spawn xbox xbox pad1 --params '{"device":3}'
triq fields xbox/pad1/state                          # the numbers inside a state
```

## When a node sends

A node sends one state for each message from its controller, whatever the
message says: it compares nothing. The program waits on SDL for them, and
SDL reads its controllers a thousand times a second while it is waited on.
Of what a controller reports, SDL passes on a stick, a trigger or a button
that is not where it was, and nothing of a report that says what the last
one did: so a message, here, is a report in which something moved, and
whether a controller sends any others cannot be told through SDL. Reports
that reach SDL in the same millisecond are one message, and the state sent
is what the controller is doing after the last of them. A stick on its way
is sent as often as the controller reports it, and one held still, at rest
or hard over, sends nothing.

Held still is not gone, and whoever hears a controller must be able to tell
the two apart: the rig of `triq-simulator-bevy` and the velocity commander
of `triq-algorithm-controllers` take a controller they have not heard from
for 250 ms as let go. So a controller that has sent nothing is said again
`repeat_hz` times a second, twenty unless told otherwise:

```sh
triq change xbox/pad1 '{"repeat_hz": 100}'   # a hundred times a second
triq change xbox/pad1 '{"repeat_hz": 0}'     # never: only the controller's own messages
```

With 0 a node says nothing while its controller is held still, so that the
rig and the velocity commander stop a quarter of a second after a stick
comes to rest hard over; it is for listeners that keep what they last heard,
as the view and the chase camera do. The program turns to what was asked of
it, and to what is due again, every 5 ms at the longest, so a state is sent
again up to 5 ms late, and no more often than that however many times are
asked for. The velocity commander counts its 250 ms in its world's time: in
a world that runs faster than the wall clock, ask for more.

A node also sends at once what its controller is doing when it is given
one and when it is resumed, message or none, and one all-zero state, not
`connected`, when its controller is unplugged or taken from it.

## The view

The second program is a window that offers `controller_view` nodes, each of which
draws a controller's sticks, triggers and buttons. The workbench creates and
wires them like any other node.

| File | Lines | What to read it for |
| --- | ---: | --- |
| `lib.rs` | 40 | `offer` and `views`: what a program asks this crate for |
| `controllers.rs` | 231 | a device as a node, in a program that keeps its own loop; a state for each message, and what is due again |
| `sdl.rs` | 146 | reading real controllers, what counts as a message from one, and the loop that waits on them |

The message, `XboxState`, is in `triq-message-types`, and its view is beside
it there. Sticks are raw values, -32768 to 32767, with positive Y pointing
down, as SDL gives them.
