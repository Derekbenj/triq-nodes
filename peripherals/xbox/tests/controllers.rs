//! The controllers' loop, with pretend controllers in place of SDL, and a pretend clock: a node
//! says what its controller is doing once for each message from it, and says again one that has
//! sent nothing, its `repeat_hz` times a second.
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq::{NodeInfo, NodeState, Remote};
use triq_message_types::{XboxState, buttons};
use triq_peripheral_xbox::{Controllers, FACTORY, Pads};

/// Controllers that tests plug in, move and unplug.
#[derive(Clone, Default)]
struct FakePads(Arc<Mutex<Fake>>);

#[derive(Default)]
struct Fake {
    plugged: BTreeMap<u32, (String, XboxState)>,
    open: Vec<u32>,
    /// The controllers a message has come from that nobody has asked after yet.
    spoke: Vec<u32>,
}

impl FakePads {
    fn plug(&self, id: u32, name: &str) {
        let state = XboxState { connected: true, ..Default::default() };
        self.0.lock().unwrap().plugged.insert(id, (name.into(), state));
    }
    fn unplug(&self, id: u32) {
        self.0.lock().unwrap().plugged.remove(&id);
    }
    /// A message from a controller: what it is doing now, which may be what it was doing.
    fn hold(&self, id: u32, state: XboxState) {
        let mut fake = self.0.lock().unwrap();
        fake.plugged.get_mut(&id).unwrap().1 = state;
        fake.spoke.push(id);
    }
    fn open(&self) -> Vec<u32> {
        self.0.lock().unwrap().open.clone()
    }
}

impl Pads for FakePads {
    fn devices(&mut self) -> Vec<(u32, String)> {
        self.0.lock().unwrap().plugged.iter().map(|(id, (name, _))| (*id, name.clone())).collect()
    }
    fn open(&mut self, id: u32) -> triq::Result {
        let mut fake = self.0.lock().unwrap();
        if !fake.plugged.contains_key(&id) {
            return Err(Error::Unknown(format!("controller {id}: it is not plugged in")));
        }
        fake.open.push(id);
        Ok(())
    }
    fn close(&mut self, id: u32) {
        self.0.lock().unwrap().open.retain(|open| *open != id);
    }
    fn read(&mut self, id: u32) -> Option<XboxState> {
        self.0.lock().unwrap().plugged.get(&id).map(|(_, state)| *state)
    }
    fn heard(&mut self, id: u32) -> bool {
        let mut fake = self.0.lock().unwrap();
        let spoke = fake.spoke.contains(&id);
        fake.spoke.retain(|other| *other != id);
        spoke
    }
}

#[derive(Ports)]
struct Probe {
    state: Input<XboxState>,
}

fn unique(tag: &str) -> String {
    static NEXT: AtomicU32 = AtomicU32::new(0);
    format!("x{}-{}-{tag}", std::process::id(), NEXT.fetch_add(1, Ordering::Relaxed))
}

/// A runtime for one test. The controllers are offered on it, and it is the test's to keep.
fn runtime(tag: &str) -> triq::Result<Runtime> {
    Runtime::new(&unique(tag))
}

/// A turn of the controllers' loop is 5 ms after the last: the longest the real one waits for a
/// controller to do something.
const TURN: Duration = Duration::from_millis(5);

/// A controller plugged in, with nothing held.
fn rest() -> XboxState {
    XboxState { connected: true, ..Default::default() }
}

struct Bench<'r> {
    pads: FakePads,
    controllers: Controllers<'r, FakePads>,
    remote: Remote,
    probe: Probe,
    now: Instant,
}

impl<'r> Bench<'r> {
    fn new(rt: &'r Runtime) -> triq::Result<Self> {
        let pads = FakePads::default();
        let probe: Probe = rt.attach("probe")?;
        let controllers = Controllers::new(rt, pads.clone())?;
        Ok(Self { pads, controllers, remote: Remote::open(rt.name())?, probe, now: Instant::now() })
    }

    /// The next turn of the controllers' loop, 5 ms after the last.
    fn turn(&mut self) -> triq::Result {
        self.now += TURN;
        self.controllers.step(self.now)
    }

    /// How many states the probe hears in each of the next `turns` turns.
    fn heard_in(&mut self, turns: usize) -> triq::Result<Vec<usize>> {
        (0..turns).map(|_| self.turn().and_then(|()| Ok(self.heard()?.len()))).collect()
    }

    /// What the factory tells the world about the controllers it sees.
    fn devices(&self) -> triq::Result<Value> {
        Ok(self.remote.inventory()?.factories[0].info["devices"].clone())
    }

    fn node(&self, name: &str) -> triq::Result<NodeInfo> {
        Ok(self.remote.inventory()?.nodes.into_iter().find(|node| node.name == name).expect("the node"))
    }

    /// Create a controller node and listen to it.
    fn controller(&mut self, name: &str, params: Value) -> triq::Result {
        self.remote.spawn(FACTORY, name, Placement::Dedicated, params)?;
        self.remote.connect(&format!("{name}/state"), "probe/state")?;
        self.turn()
    }

    /// Everything the probe has received since the last call.
    fn heard(&self) -> triq::Result<Vec<XboxState>> {
        let mut heard = Vec::new();
        while let Some(state) = self.probe.state.recv()? {
            heard.push(*state);
        }
        Ok(heard)
    }
}

#[test]
fn the_factory_advertises_the_controllers_it_sees() -> triq::Result {
    let rt = runtime("detect")?;
    let mut bench = Bench::new(&rt)?;
    bench.turn()?;
    let factory = &bench.remote.inventory()?.factories[0];
    assert_eq!((factory.kind.as_str(), factory.local), (FACTORY, true));
    assert_eq!(factory.params, json!({ "device": null, "repeat_hz": 20.0 }));
    assert_eq!(bench.devices()?, json!([]));

    bench.pads.plug(7, "Xbox Wireless Controller");
    bench.pads.plug(9, "Xbox Elite");
    bench.turn()?;
    assert_eq!(
        bench.devices()?,
        json!([
            { "id": 7, "name": "Xbox Wireless Controller", "claimed_by": null },
            { "id": 9, "name": "Xbox Elite", "claimed_by": null },
        ])
    );
    bench.pads.unplug(9);
    bench.turn()?;
    assert_eq!(bench.devices()?.as_array().unwrap().len(), 1);
    Ok(())
}

#[test]
fn a_node_publishes_the_controller_it_was_given() -> triq::Result {
    let rt = runtime("publish")?;
    let mut bench = Bench::new(&rt)?;
    bench.pads.plug(7, "Xbox Wireless Controller");
    bench.controller("pad1", json!({ "device": 7 }))?;
    assert_eq!(bench.devices()?[0]["claimed_by"], "pad1");
    assert_eq!(bench.heard()?, [rest()], "what it is doing when the node is given it");

    let held = XboxState { buttons: buttons::A | buttons::LEFT_BUMPER, left_x: 1200, ..rest() };
    bench.pads.hold(7, held);
    bench.turn()?;
    assert_eq!(bench.heard()?, [held]);
    assert!(held.pressed(buttons::A) && !held.pressed(buttons::B));
    assert_eq!(held.pressed_names(), ["A", "LB"]);

    // A node created without a controller says nothing until it is given one, whatever that
    // one does meanwhile; given it, it says at once what it is doing.
    bench.pads.plug(9, "Xbox Elite");
    bench.controller("pad2", json!(null))?;
    let pulled = XboxState { right_trigger: 32767, ..rest() };
    bench.pads.hold(9, pulled);
    bench.turn()?;
    assert!(bench.heard()?.is_empty(), "pad1's sent nothing, and pad2 has no controller");
    bench.remote.set_params("pad2", json!({ "device": 9 }))?;
    bench.turn()?;
    assert_eq!(bench.heard()?, [pulled]);
    assert_eq!(bench.devices()?[1]["claimed_by"], "pad2");
    Ok(())
}

#[test]
fn a_node_says_each_message_from_its_controller_and_says_again_a_quiet_one_twenty_times_a_second() -> triq::Result {
    let rt = runtime("news")?;
    let mut bench = Bench::new(&rt)?;
    bench.pads.plug(7, "Xbox Wireless Controller");
    bench.controller("pad1", json!({ "device": 7 }))?;
    assert_eq!(bench.node("pad1")?.params, json!({ "device": 7, "repeat_hz": 20.0 }));
    assert_eq!(bench.heard()?, [rest()]);

    // No message from the controller: nothing is said, turn after turn. Whoever hears a
    // controller takes one it has not heard from as let go, the rig after 250 ms, so it is said
    // again twenty times a second: 50 ms after it was last said, ten turns.
    assert_eq!(bench.heard_in(9)?, [0; 9]);
    bench.turn()?;
    assert_eq!(bench.heard()?, [rest()]);
    assert_eq!(bench.heard_in(20)?, [0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1]);

    // A message is said in the turn it comes in, and the 50 ms are counted from then.
    bench.heard_in(4)?;
    let held = XboxState { left_y: -32768, ..rest() };
    bench.pads.hold(7, held);
    bench.turn()?;
    assert_eq!(bench.heard()?, [held]);
    assert_eq!(bench.heard_in(10)?, [0, 0, 0, 0, 0, 0, 0, 0, 0, 1]);

    // One state for one message, whatever it says: the same as the last is not held back.
    for _ in 0..3 {
        bench.pads.hold(7, held);
        bench.turn()?;
        assert_eq!(bench.heard()?, [held]);
    }

    // A stick on its way sends a message in every turn; let go, it sends one more.
    for left_y in [-30000, -20000, -10000, 0] {
        bench.pads.hold(7, XboxState { left_y, ..rest() });
        bench.turn()?;
        assert_eq!(bench.heard()?, [XboxState { left_y, ..rest() }]);
    }
    assert_eq!(bench.heard_in(10)?, [0, 0, 0, 0, 0, 0, 0, 0, 0, 1]);

    // Messages that come between two turns are one state: what the controller is doing now.
    bench.pads.hold(7, held);
    bench.pads.hold(7, rest());
    bench.turn()?;
    assert_eq!(bench.heard()?, [rest()]);
    Ok(())
}

#[test]
fn how_often_a_node_says_a_quiet_controller_again_is_its_setting() -> triq::Result {
    let rt = runtime("repeat")?;
    let mut bench = Bench::new(&rt)?;
    bench.pads.plug(7, "Xbox Wireless Controller");
    // Fifty times a second: every 20 ms, four turns.
    bench.controller("pad1", json!({ "device": 7, "repeat_hz": 50 }))?;
    bench.heard()?;
    assert_eq!(bench.heard_in(8)?, [0, 0, 0, 1, 0, 0, 0, 1]);

    // Never: it says only the controller's own messages. Nothing for ten seconds, and then a
    // button.
    bench.remote.change_params("pad1", json!({ "repeat_hz": 0 }))?;
    assert_eq!(bench.heard_in(2000)?, [0; 2000]);
    let pressed = XboxState { buttons: buttons::B, ..rest() };
    bench.pads.hold(7, pressed);
    bench.turn()?;
    assert_eq!(bench.heard()?, [pressed]);
    assert_eq!(bench.heard_in(2000)?, [0; 2000]);

    // More often than its loop turns: in every turn, as it did before it waited for messages.
    bench.remote.change_params("pad1", json!({ "repeat_hz": 1000 }))?;
    assert_eq!(bench.heard_in(5)?, [1; 5]);
    assert_eq!(bench.node("pad1")?.params, json!({ "device": 7, "repeat_hz": 1000.0 }), "it kept its controller");
    Ok(())
}

#[test]
fn a_controller_belongs_to_one_node_and_bad_choices_are_reported() -> triq::Result {
    let rt = runtime("claims")?;
    let mut bench = Bench::new(&rt)?;
    bench.pads.plug(7, "Xbox Wireless Controller");
    bench.controller("pad1", json!({ "device": 7 }))?;

    bench.controller("pad2", json!({ "device": 7 }))?;
    assert_eq!(bench.node("pad2")?.last_error.as_deref(), Some("controller 7 is already assigned to pad1"));
    assert_eq!(bench.devices()?[0]["claimed_by"], "pad1");

    bench.remote.set_params("pad2", json!({ "device": 42 }))?;
    bench.turn()?;
    assert!(bench.node("pad2")?.last_error.unwrap().contains("42"));
    assert_eq!(bench.pads.open(), [7], "nothing was opened for pad2");
    Ok(())
}

#[test]
fn losing_a_controller_sends_one_neutral_state_and_frees_the_node() -> triq::Result {
    let rt = runtime("unplug")?;
    let mut bench = Bench::new(&rt)?;
    bench.pads.plug(7, "Xbox Wireless Controller");
    bench.controller("pad1", json!({ "device": 7 }))?;
    bench.pads.hold(7, XboxState { left_y: -32768, ..rest() });
    bench.turn()?;
    bench.heard()?;

    // Unplugged: whoever listens must not keep steering on the last value.
    bench.pads.unplug(7);
    bench.turn()?;
    assert_eq!(bench.heard()?, [XboxState::default()]);
    assert_eq!(bench.heard_in(40)?, [0; 40], "and then silence: there is nothing to say again");
    assert!(bench.node("pad1")?.last_error.unwrap().contains("unplugged"));
    assert!(bench.pads.open().is_empty());

    // It comes back under a new id; the node is pointed at it, and says at once what it is doing.
    bench.pads.plug(8, "Xbox Wireless Controller");
    bench.remote.set_params("pad1", json!({ "device": 8 }))?;
    bench.turn()?;
    assert_eq!(bench.heard()?, [rest()]);

    // Letting go of it on purpose does the same.
    bench.remote.set_params("pad1", json!({ "device": null }))?;
    bench.turn()?;
    assert_eq!(bench.heard()?, [XboxState::default()]);
    assert_eq!(bench.devices()?[0]["claimed_by"], Value::Null);
    Ok(())
}

#[test]
fn pausing_silences_a_node_and_removing_it_releases_its_controller() -> triq::Result {
    let rt = runtime("pause")?;
    let mut bench = Bench::new(&rt)?;
    bench.pads.plug(7, "Xbox Wireless Controller");
    bench.controller("pad1", json!({ "device": 7 }))?;
    bench.heard()?;

    // Paused, it says nothing, whatever its controller sends, however long.
    bench.remote.pause("pad1")?;
    assert_eq!(bench.node("pad1")?.state, NodeState::Paused);
    bench.pads.hold(7, XboxState { left_x: 1200, ..rest() });
    assert_eq!(bench.heard_in(40)?, [0; 40]);
    // Resumed, it says at once what its controller is doing, message or none: whoever heard
    // nothing meanwhile has let go of it.
    bench.pads.hold(7, rest());
    bench.remote.resume("pad1")?;
    bench.turn()?;
    assert_eq!(bench.heard()?, [rest()]);

    bench.remote.remove("pad1")?;
    bench.turn()?;
    assert!(bench.pads.open().is_empty());
    assert_eq!(bench.devices()?[0]["claimed_by"], Value::Null);
    assert!(bench.remote.inventory()?.nodes.iter().all(|node| node.name != "pad1"));
    Ok(())
}

/// A kind of node of some other crate, which the same program offers.
struct Other;

impl Node for Other {
    type Ports = Probe;
    type Params = ();
    fn new(_: ()) -> triq::Result<Self> {
        Ok(Self)
    }
    fn run(&mut self, _: &mut Probe) -> triq::Result {
        Ok(())
    }
}

#[test]
fn controllers_are_offered_on_a_runtime_that_offers_other_kinds_as_well() -> triq::Result {
    // The runtime is the program's, and so is what else it offers on it: before or after.
    let rt = runtime("shared")?;
    rt.register::<Other>("before")?;
    let mut bench = Bench::new(&rt)?;
    rt.register::<Other>("after")?;
    let kinds = || -> Vec<String> { rt.inventory().factories.into_iter().map(|factory| factory.kind).collect() };
    assert_eq!(kinds(), ["after", "before", FACTORY]);

    // A controller and a node of another kind, side by side, in the one runtime.
    bench.pads.plug(7, "Xbox Wireless Controller");
    bench.controller("pad1", json!({ "device": 7 }))?;
    bench.remote.spawn("after", "other", Placement::Dedicated, json!(null))?;
    bench.remote.connect("pad1/state", "other/state")?;
    bench.turn()?;
    assert_eq!(bench.heard()?, [rest()], "what it said when it was made");
    let nodes: Vec<String> = rt.inventory().nodes.into_iter().map(|node| node.name).collect();
    assert_eq!(nodes, ["other", "pad1", "probe"]);
    Ok(())
}
