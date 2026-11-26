//! Controllers as nodes, in a program that keeps its own loop.
//!
//! [`Controllers`] offers a factory on the program's runtime, and is stepped
//! by the program: do what was asked, publish what each node's controller is
//! doing, advertise what is plugged in.
//!
//! A node publishes one state for each message from its controller, whatever
//! the message says: nothing is compared. A controller that sends nothing it
//! says again `repeat_hz` times a second, so that whoever hears it can tell
//! one held still from one that is gone.
//!
//! Which controller a node reads is not a connection in the graph. It is a
//! setting of the node, `{"device": id}`, chosen when the node is created and
//! changeable while it runs. The factory advertises the controllers it sees,
//! and which node has each, as its information.
use serde::{Deserialize, Serialize};
use serde_json::json;
use std::collections::BTreeMap;
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq::{Local, LocalFactory};
use triq_message_types::XboxState;

/// The kind of node this offers.
pub const FACTORY: &str = "xbox";

#[derive(Ports)]
pub struct ControllerPorts {
    pub state: Output<XboxState>,
}

/// A controller node's settings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ControllerParams {
    /// The controller to read, by the id the factory advertises; none to stay silent.
    pub device: Option<u32>,
    /// How many times a second a controller that sends nothing is said again; 0 for never,
    /// so that only its own messages are sent on.
    pub repeat_hz: f64,
}

impl Default for ControllerParams {
    /// No controller, and one said again every 50 ms: a fifth of the 250 ms after which the
    /// rig and the velocity commander take a controller they have not heard from as let go.
    fn default() -> Self {
        Self { device: None, repeat_hz: 20.0 }
    }
}

/// A controller this machine sees, as advertised by the factory.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Device {
    /// Changes when a controller is unplugged and plugged in again.
    pub id: u32,
    pub name: String,
    /// The node that reads it, if any.
    pub claimed_by: Option<String>,
}

/// Where controller states come from: SDL in the real program, a pretend set in tests.
pub trait Pads {
    /// The controllers plugged in right now, by id and name.
    fn devices(&mut self) -> Vec<(u32, String)>;
    /// Start reading a controller.
    fn open(&mut self, id: u32) -> triq::Result;
    fn close(&mut self, id: u32);
    /// What an open controller is doing; `None` once it is gone.
    fn read(&mut self, id: u32) -> Option<XboxState>;
    /// Whether a message has come from a controller since this was last asked.
    fn heard(&mut self, id: u32) -> bool;
}

/// The controller nodes of one program, and the controllers they read.
pub struct Controllers<'r, P: Pads> {
    /// The program's runtime, which may offer other kinds of node as well.
    runtime: &'r Runtime,
    requests: LocalFactory<ControllerPorts, ControllerParams>,
    pads: P,
    controllers: BTreeMap<String, Controller>,
    /// What the factory last advertised.
    advertised: Option<Vec<Device>>,
}

struct Controller {
    ports: ControllerPorts,
    device: Option<u32>,
    /// How long after it sent a state it says its controller again, if ever.
    repeat: Option<Duration>,
    paused: bool,
    /// Its controller went away: send one all-zero state so nobody keeps acting on the last one.
    neutral_due: bool,
    /// When it last sent what its controller is doing; never yet of one it was just given, and
    /// never after a pause.
    sent: Option<Instant>,
}

impl Controller {
    /// Whether it is to say its controller at `now` with no message from it: it has not yet,
    /// or what it sent is `repeat` old.
    fn is_due(&self, now: Instant) -> bool {
        self.sent.is_none_or(|at| self.repeat.is_some_and(|repeat| now.duration_since(at) >= repeat))
    }
}

impl<'r, P: Pads> Controllers<'r, P> {
    /// Offer `xbox` nodes on `runtime`, each of which reads one of `pads`.
    pub fn new(runtime: &'r Runtime, pads: P) -> triq::Result<Self> {
        let requests = runtime.local_factory(FACTORY)?;
        Ok(Self { runtime, requests, pads, controllers: BTreeMap::new(), advertised: None })
    }

    pub fn runtime(&self) -> &'r Runtime {
        self.runtime
    }

    pub fn pads_mut(&mut self) -> &mut P {
        &mut self.pads
    }

    /// One turn of the program's loop, at `now`: do what was asked, notice
    /// controllers that went away, publish those a message came from or that
    /// are due again, and advertise what is plugged in.
    pub fn step(&mut self, now: Instant) -> triq::Result {
        while let Some(request) = self.requests.try_next() {
            match request {
                Local::Spawn { name, params, ports } => {
                    let (paused, neutral_due) = (false, false);
                    let controller = Controller { ports, device: None, repeat: None, paused, neutral_due, sent: None };
                    self.controllers.insert(name.clone(), controller);
                    self.set(&name, params);
                }
                Local::Params { name, params } => self.set(&name, params),
                Local::Pause { name } => self.set_paused(&name, true),
                Local::Resume { name } => self.set_paused(&name, false),
                // Dropping the node's ports is what ends it.
                Local::Remove { name } => {
                    if let Some(id) = self.controllers.remove(&name).and_then(|controller| controller.device) {
                        self.pads.close(id);
                    }
                }
            }
        }
        self.publish(now)?;
        self.advertise()
    }

    /// A node resumed sends what its controller is doing at once, message or none.
    fn set_paused(&mut self, node: &str, paused: bool) {
        if let Some(controller) = self.controllers.get_mut(node) {
            controller.paused = paused;
            controller.sent = None;
        }
    }

    /// Give a node its settings.
    fn set(&mut self, node: &str, params: ControllerParams) {
        if let Some(controller) = self.controllers.get_mut(node) {
            // Never, for 0 times a second: its period is no length of time.
            controller.repeat = Duration::try_from_secs_f64(1.0 / params.repeat_hz).ok();
        }
        self.assign(node, params.device);
    }

    /// Point a node at a controller, or at none. A choice that cannot be
    /// honoured is reported on the node, which keeps the controller it had.
    fn assign(&mut self, node: &str, device: Option<u32>) {
        let Some(current) = self.controllers.get(node).map(|controller| controller.device) else { return };
        if current == device {
            return;
        }
        if let Some(id) = device {
            let owner = self.controllers.iter().find(|(_, other)| other.device == Some(id)).map(|(name, _)| name);
            let refused = match owner {
                Some(owner) => Some(format!("controller {id} is already assigned to {owner}")),
                None => self.pads.open(id).err().map(|error| error.to_string()),
            };
            if let Some(problem) = refused {
                let _ = self.runtime.report(node, &problem);
                return;
            }
        }
        if let Some(old) = current {
            self.pads.close(old);
        }
        let controller = self.controllers.get_mut(node).expect("looked up above");
        controller.device = device;
        controller.neutral_due = device.is_none() && current.is_some();
        controller.sent = None;
    }

    fn publish(&mut self, now: Instant) -> triq::Result {
        for (name, controller) in &mut self.controllers {
            let read = controller.device.map(|id| (id, self.pads.heard(id), self.pads.read(id)));
            if let Some((id, _, None)) = read {
                self.pads.close(id);
                controller.device = None;
                controller.neutral_due = true;
                let _ = self.runtime.report(name, &format!("controller {id} was unplugged"));
            }
            if controller.paused {
                continue;
            }
            match read {
                Some((_, heard, Some(state))) => {
                    if heard || controller.is_due(now) {
                        controller.ports.state.send(state)?;
                        controller.sent = Some(now);
                    }
                }
                _ if controller.neutral_due => _ = controller.ports.state.send(XboxState::default())?,
                _ => {}
            }
            controller.neutral_due = false;
        }
        Ok(())
    }

    /// Tell the world which controllers are plugged in and who has them, when that changes.
    fn advertise(&mut self) -> triq::Result {
        let claimed =
            |id: u32| self.controllers.iter().find(|(_, c)| c.device == Some(id)).map(|(name, _)| name.clone());
        let devices: Vec<Device> =
            self.pads.devices().into_iter().map(|(id, name)| Device { claimed_by: claimed(id), id, name }).collect();
        if self.advertised.as_ref() != Some(&devices) {
            self.runtime.set_factory_info(FACTORY, json!({ "devices": devices }))?;
            self.advertised = Some(devices);
        }
        Ok(())
    }
}
