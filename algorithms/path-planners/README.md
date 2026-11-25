# triq-algorithm-path-planners

Path planners, as [triq](https://github.com/Derekbenj/triq) nodes: the mission a vehicle is to
fly. So far there is one kind, `path_planner`, whose settings are its mission. It hears nothing,
and sends its mission to a path manager (`triq-algorithm-path-managers`) once a second.

```
path_planner ─▶ mission ([Waypoint], header Mission) ─▶ path_manager
```

| File | What it is |
| --- | --- |
| `plan.rs` | `Plan`, `PlannerSettings`, `WaypointSettings`, `MOST_WAYPOINTS`: a mission typed as settings, and its revision |
| `plan/node.rs` | `PlannerNode`, `PlannerPorts`: the plan as the node `path_planner` |
| `bin/triq-algorithm-path-planners.rs` | a program that offers `path_planner` nodes |

## Its settings are its mission

```json
{"waypoints": [{"position": [4, 0, -2]}, {"position": [4, 4, -2], "yaw": 1.57, "hold_seconds": 2}], "repeat": true}
```

A waypoint is typed as its place alone: the rest takes its default.

| Field | Default | Unit | Must be |
| --- | --- | --- | --- |
| `position` | `[0, 0, -2]`, 2 m over the origin | metres north, east and down from the world's origin | finite |
| `yaw` | 0, north | radians, positive to the right seen from above | finite |
| `speed` | 3, flightstack's speed for the waypoints it loads | metres per second | more than zero |
| `hold_seconds` | 0 | seconds | 0 or more |
| `hold_forever` | `false` | | stay until a path manager is told to go on |

`repeat`, `false` by default, goes to the first waypoint again after the last. With no
waypoints, the default, there is no mission and it sends nothing.

Settings are checked when they arrive. A name it does not know is an error, not a default, and a
waypoint that cannot be flown is refused by its place in the list, as a path manager would refuse
it: `waypoints[1].speed is 0: it must be a finite number more than zero`. Refused settings leave
the old mission as it was.

**At most 1024 waypoints** (`MOST_WAYPOINTS`), a choice. triq declares no most for a list, and
delivered 4096 when the review tried: an output of one, as `Output<[Waypoint], Mission>` is,
starts with room for 1024 and grows by powers of two when a longer list is sent or loaned
(`Output::loan(len)`), and growing makes new shared memory that each listener must open. No
`#[port(...)]` option sets a length. A mission longer than 1024 is refused, so that the output
never grows.

**Its revision counts the changes to its settings**, from 0 when it is made. Settings that make
the same mission again are not a change: a path manager takes the same revision, repeat and
waypoints as the same mission, and goes on flying it as it was. A planner that starts again
counts from 0 again; a manager hears its mission as a new one if its waypoints or its repeat are
not the ones it flies.

**It sends once a second**, the same revision again and again, so that a path manager that
starts late, or starts again after its world did, hears it. New settings go out at the next
second.

```sh
cargo run -p triq-algorithm-path-planners      # a runtime that offers path_planner nodes
cargo test -p triq-algorithm-path-planners
```

`tests/plan.rs` checks the settings, the refusals, the most and the revision with no runtime;
`tests/offer.rs` does it over triq, and flies a mission with a path manager that a test node
feeds estimates of a vehicle that follows exactly what it is sent.

## What was checked and changed

From flightstack's `crates/navigation/src/plan.rs` and `mission.rs`, and ROScopter's
`roscopter/src/navigation/path_planner.cpp`.

- **Defaults.** flightstack's planner has none of its own: a waypoint loaded from its settings
  takes `RouteConfig::waypoint_speed`, 3 m/s (`mission.rs:203`), and `Waypoint::goto` holds for no
  time and not for ever (`mission.rs:26-33`). Here the same are the defaults of a waypoint typed.
  ROScopter's missions are YAML with every field typed (`params/multirotor_mission.yaml`).
- **Checks.** flightstack's `Waypoint::valid` (`mission.rs:34-40`) asks for a finite pose, a
  finite speed more than zero and a finite hold of 0 or more, and `Mission::validate`
  (`mission.rs:77-82`) for at most 10 000 waypoints. Here the same, but for at most 1024, for the
  reason above; and each refusal says which waypoint and why, where flightstack's says only that
  the mission is not valid. ROScopter checks nothing (`path_planner.cpp:126-170`, `236-270`).
- **Sending.** ROScopter publishes waypoints one at a time, the first five at its start
  (`path_planner.cpp:69-82`, `320`), on a topic that keeps the last ten for a late subscriber
  (`:24-28`).
  flightstack sends whole revisioned missions on change and on request. Here the whole mission
  goes as one list with its revision, once a second, which a late or restarted path manager hears
  and one already flying it passes over.
- **Revision.** flightstack's edits each count one (`mission.rs:112`). Here each change to the
  settings counts one, and settings that change nothing count none.

Left out: flightstack's staged waypoints, edits, waypoint identities and checkpoints, and
ROScopter's waypoints given as latitude and longitude.
