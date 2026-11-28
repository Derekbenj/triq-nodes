//! A pilot over a mission: something else flies the vehicle, and a game controller takes it
//! while a stick is moved.
//!
//! It is the velocity commander (`pilot.rs`) with one input more, `mission`: the commands of
//! whatever flies the vehicle by itself, a trajectory follower's as a rule. While the sticks
//! and triggers are at rest those are passed on as they come, and the vehicle flies its
//! mission. A stick or a trigger out of its dead zone takes the vehicle: from that estimate on
//! the commander's own commands are sent, and the mission's are not. Let go, the commander
//! stops the vehicle where it is, as it does by itself, and `resume_after` seconds later the
//! mission has it again.
//!
//! A mission is given the vehicle back only if it has something for it to hold. One whose
//! commands say there is nothing to hold, as a mission that has landed says, would let go of
//! a vehicle the pilot has flown up from the ground, in the air; and one that has gone quiet
//! says nothing at all. The vehicle then stays the pilot's, held where it is, until the mission
//! flies again.
//!
//! The two are one node, and not a commander with a switch after it, because of what the
//! commander holds: a height, and a place to stop at. It takes them where the vehicle is when
//! it begins, and keeps them while its commands are heard. Behind a switch its commands would
//! be heard all the while the mission flew, and a stick touched an hour later would send the
//! vehicle to the height of an hour ago. Here the commander holds nothing while the mission
//! flies, and takes both afresh, where the vehicle is, when it takes the vehicle.
mod node;

pub use node::{OverrideNode, OverridePorts};

use crate::{Pilot, PilotSettings};
use serde::{Deserialize, Serialize};
use triq_message_types::{ControlCommand, Motion, XboxState};

/// The settings of a pilot over a mission: the velocity commander's, each as [`PilotSettings`]
/// says, and how soon the mission flies again.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct OverrideSettings {
    pub deadzone: f64,
    pub max_speed: f64,
    pub max_climb: f64,
    pub max_descent: f64,
    pub max_yaw_rate: f64,
    /// Seconds of the estimates' time a controller is believed for after it was last heard,
    /// and a command of the mission after it was made.
    pub timeout: f64,
    /// Seconds of the estimates' time from when the sticks and triggers are let go to when the
    /// mission has the vehicle again: 0 or more. In that time the commander stops the vehicle.
    pub resume_after: f64,
}

impl Default for OverrideSettings {
    /// The commander's own, and two seconds: from 3 m/s the commander has the vehicle slower
    /// than 0.1 m/s some three seconds after the stick is let go, and most of the way there in
    /// two.
    fn default() -> Self {
        let PilotSettings { deadzone, max_speed, max_climb, max_descent, max_yaw_rate, timeout } =
            PilotSettings::default();
        Self { deadzone, max_speed, max_climb, max_descent, max_yaw_rate, timeout, resume_after: 2.0 }
    }
}

impl OverrideSettings {
    /// The settings of the commander in it.
    pub fn pilot(&self) -> PilotSettings {
        PilotSettings {
            deadzone: self.deadzone,
            max_speed: self.max_speed,
            max_climb: self.max_climb,
            max_descent: self.max_descent,
            max_yaw_rate: self.max_yaw_rate,
            timeout: self.timeout,
        }
    }

    /// Why these settings make no pilot over a mission, if they do not.
    pub fn check(&self) -> Result<(), String> {
        self.pilot().check()?;
        if !(self.resume_after.is_finite() && self.resume_after >= 0.0) {
            return Err(format!("resume_after is {} s: it must be 0 or more", self.resume_after));
        }
        Ok(())
    }
}

/// A commander, the mission it flies over, and which of the two has the vehicle.
#[derive(Debug, Clone, PartialEq)]
pub struct Override {
    pilot: Pilot,
    settings: OverrideSettings,
    /// The mission's newest command.
    mission: Option<ControlCommand>,
    /// While the pilot has the vehicle: the time of the last estimate at which a stick or a
    /// trigger was out of its dead zone.
    asked: Option<f64>,
}

impl Override {
    pub fn new(settings: OverrideSettings) -> Result<Self, String> {
        settings.check()?;
        Ok(Self { pilot: Pilot::new(settings.pilot())?, settings, mission: None, asked: None })
    }

    /// Take `settings` from the next estimate on, keeping whose the vehicle is and what was
    /// heard; or why they make no pilot over a mission, changing nothing.
    pub fn set_settings(&mut self, settings: OverrideSettings) -> Result<(), String> {
        settings.check()?;
        self.pilot.set_settings(settings.pilot())?;
        self.settings = settings;
        Ok(())
    }

    /// Take `state` as the controller's from the next estimate on, in place of anything older.
    pub fn hear(&mut self, state: XboxState) {
        self.pilot.hear(state);
    }

    /// A command of the mission. It is passed on, as it is, while the mission has the vehicle.
    pub fn told(&mut self, command: ControlCommand) -> Option<ControlCommand> {
        self.mission = Some(command);
        self.asked.is_none().then_some(command)
    }

    /// Whether the pilot has the vehicle, as of the last estimate.
    pub fn piloted(&self) -> bool {
        self.asked.is_some()
    }

    /// Nothing heard the last command: the commander holds nothing, and takes its height and
    /// its place afresh at the next estimate.
    pub fn unheard(&mut self) {
        self.pilot.unheard();
    }

    /// What the pilot sends for a vehicle that moves as `motion` does, while the pilot has
    /// the vehicle: the commander's command. None while the mission has it; and, as from the
    /// commander, for an estimate of the same moment as the last.
    ///
    /// The pilot has the vehicle from an estimate at which a stick or a trigger is out of its
    /// dead zone until `resume_after` seconds of the estimates' time after the last such, and
    /// beyond that for as long as the mission has nothing for it to hold. An estimate the
    /// commander refuses is refused with its reason, and changes nothing.
    pub fn answer(&mut self, motion: &Motion) -> Result<Option<ControlCommand>, String> {
        let Some(command) = self.pilot.answer(motion)? else { return Ok(None) };
        let time = motion.time;
        if self.pilot.asks(time) {
            self.asked = Some(time);
        } else if let Some(asked) = self.asked {
            // Time that went back is another world's: nothing was asked in this one.
            let waited = !(0.0..=self.settings.resume_after).contains(&(time - asked));
            if waited && self.mission_holds(time) {
                self.asked = None;
            }
        }
        if self.asked.is_none() {
            // The mission flies: the commander holds nothing meanwhile.
            self.pilot.unheard();
            return Ok(None);
        }
        Ok(Some(command))
    }

    /// Whether the mission has something for the vehicle to hold at `time`: its newest
    /// command says so, and is no older than `timeout`.
    fn mission_holds(&self, time: f64) -> bool {
        let fresh = |told: &ControlCommand| (0.0..=self.settings.timeout).contains(&(time - told.time));
        self.mission.is_some_and(|told| told.valid && fresh(&told))
    }
}
