//! What an input last heard, and at which step: an input gives nothing when nothing new has
//! come, so a body remembers, and acts on it until it is too old.
use triq::{Input, Payload};

/// The last thing an input heard, and the step it was heard at.
pub struct Held<T> {
    last: Option<(T, u64)>,
}

/// The step a body is driven at, and how many steps old what it heard may be: fewer than this.
#[derive(Debug, Clone, Copy)]
pub struct Now {
    pub step: u64,
    pub patience: u64,
}

impl Now {
    /// What a timeout of `timeout` seconds is in steps of `dt`: to the nearest step, and at
    /// least one, so that what is heard is acted on at least at the step it is heard.
    pub fn new(step: u64, timeout: f64, dt: f64) -> Self {
        Self { step, patience: ((timeout / dt).round() as u64).max(1) }
    }
}

impl<T> Default for Held<T> {
    fn default() -> Self {
        Self { last: None }
    }
}

impl<T: Copy + Payload> Held<T> {
    /// Take the newest thing `input` has heard since the last call, if any, as heard at `step`.
    pub fn listen(&mut self, input: &Input<T>, step: u64) -> triq::Result {
        if let Some(newest) = input.latest()? {
            self.last = Some((*newest, step));
        }
        Ok(())
    }
}

impl<T> Held<T> {
    /// What was heard, if it was heard fewer than `now.patience` steps before `now.step`.
    pub fn lately(&self, now: Now) -> Option<&T> {
        let (value, step) = self.last.as_ref()?;
        (now.step.saturating_sub(*step) < now.patience).then_some(value)
    }
}
