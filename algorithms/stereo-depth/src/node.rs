//! The depth node: two cameras' pictures in, metres out. Whatever does the matching is a [`Matcher`].
//!
//! Every picture is copied out as grey the moment it arrives: an input may hold only two samples
//! of a camera at once, and grey is all the matching needs, at a quarter of the bytes. The newest
//! pair is matched and anything older is dropped, never queued: a queue cannot make a matcher
//! that is slower than the cameras catch up, it only makes every answer later.
//!
//! The baseline is what the newest mounts heard say when a pair is matched. Mounts arrive
//! sooner than pictures, which a renderer hands back a frame or more after it drew them, so
//! the few pairs in flight when the cameras are moved apart are matched with the new baseline:
//! their depths are off by the ratio of the new to the old. That lasts a few frames, and the
//! maps after them are right. A rig keeps its baseline as it moves and turns, so only a change
//! of spacing does it, which is made by hand and seldom.
//!
//! Mounts that stop coming are kept: cameras that ride nothing stay where they were, so the
//! mounts they last heard still say how far apart they are. triq does not tell a node that an
//! input is no longer wired, so a node whose mounts are unwired on purpose is given its settings
//! again, which forget the mounts, and goes by `baseline_m` until it hears more.
use crate::grey::Grey;
use crate::pairing::{Pair, Pairing, Side};
use crate::post::clean;
use crate::{INVALID, MatchParams, SUBPIXEL, StereoParams, Unusable, baseline_m, focal_px};
use std::time::{Duration, Instant};
use triq::prelude::*;
use triq_message_types::{Depth, Frame, Mounts};

/// What a matcher gives back: the disparity of every left pixel, or why it could not.
pub type Matched = std::result::Result<Vec<u16>, String>;

/// Finds every pixel of the left picture in the right one. The node is written over this, so
/// that another matcher can take the place of the CPU's, as the one in the tests does.
pub trait Matcher: Send + 'static {
    /// The disparity of every left pixel in sixteenths of a pixel, [`crate::INVALID`] where it has
    /// no answer. The two pictures are the same size.
    fn disparities(&mut self, left: &Grey, right: &Grey, params: &MatchParams) -> Matched;

    /// How long each stage of the last call took, where the matcher can tell.
    fn stages(&self) -> Vec<Stage> {
        Vec::new()
    }
}

/// One stage of a matcher, and how long it took.
#[derive(Debug, Clone, PartialEq)]
pub struct Stage {
    pub name: &'static str,
    pub took: Duration,
}

#[derive(Ports)]
pub struct StereoPorts {
    /// The left camera and the right one: triq-simulator-bevy's `camera` on mount `left_mount`,
    /// and the one on `right_mount`.
    pub left: Input<[u8], Frame>,
    pub right: Input<[u8], Frame>,
    /// The mounts the two cameras ride, as they hear them. Once mounts are heard, the distance
    /// between the two cameras' mounts is the baseline, until new settings forget them.
    pub mounts: Input<Mounts>,
    /// Maps are large: each listener keeps only the newest two.
    #[port(queue = 2)]
    pub depth: Output<[f32], Depth>,
}

/// Pictures that keep arriving without pairing for this long are worth a complaint.
const PATIENCE: Duration = Duration::from_secs(1);
/// Pictures kept per side while they wait for a partner.
const KEEP: usize = 3;

/// A picture as the node keeps it.
struct Picture {
    frame: Frame,
    grey: Grey,
}

/// A depth node, matching with `M`.
pub struct Stereo<M: Matcher> {
    matcher: M,
    params: StereoParams,
    pairing: Pairing<Picture>,
    sent: u64,
    /// When the last pair was taken, or the node was made.
    paired_at: Instant,
    /// When a picture last came from the left camera and from the right one.
    heard: [Option<Instant>; 2],
    /// The newest mounts heard, and the baseline of the last that gave one.
    mounts: Option<Mounts>,
    mounted_m: Option<f32>,
}

impl<M: Matcher> Stereo<M> {
    /// A node that matches with `matcher`.
    pub fn with(matcher: M, params: StereoParams) -> triq::Result<Self> {
        params.check().map_err(Error::Mismatch)?;
        let pairing = Pairing::new(KEEP, within(&params));
        let heard = [None; 2];
        Ok(Self { matcher, params, pairing, sent: 0, paired_at: Instant::now(), heard, mounts: None, mounted_m: None })
    }

    /// Match a pair and send its depth map.
    fn send(&mut self, pair: Pair<Picture>, depth: &Output<[f32], Depth>) -> triq::Result {
        let started = Instant::now();
        let (left, right) = (&pair.left.grey, &pair.right.grey);
        if (left.width, left.height) != (right.width, right.height) {
            let problem = format!(
                "the left picture is {} x {} and the right one {} x {}: the two cameras must be the same size",
                left.width, left.height, right.width, right.height
            );
            return Err(Error::Other(problem));
        }
        let (left_mount, right_mount) = (self.params.left_mount, self.params.right_mount);
        let mut unusable = None;
        let baseline = match self.mounts.map(|mounts| baseline_m(&mounts, left_mount, right_mount)) {
            None => self.params.baseline_m,
            Some(Ok(baseline)) => {
                self.mounted_m = Some(baseline);
                baseline
            }
            // The pair is matched as the last mounts that gave a baseline said, and what is wrong
            // with these is said on the node.
            Some(Err(Unusable::NoDistance(problem))) => {
                unusable = Some(problem);
                self.mounted_m.unwrap_or(self.params.baseline_m)
            }
            // What two cameras that are not side by side see means nothing to the matching.
            Some(Err(Unusable::NotSideBySide(problem))) => return Err(Error::Other(problem)),
        };
        let disparity = self.matcher.disparities(left, right, &self.params.matching).map_err(Error::Other)?;
        let disparity = clean(disparity, left, &self.params);
        let focal = focal_px(left.height as u32, self.params.fov_degrees);
        let scale = focal * baseline * SUBPIXEL as f32;
        let mut map = depth.loan(disparity.len())?;
        let mut known = 0;
        for (metres, &d) in map.iter_mut().zip(&disparity) {
            *metres = if d == INVALID { f32::NAN } else { scale / d as f32 };
            known += (d != INVALID) as u64;
        }
        self.sent += 1;
        *map.header_mut() = Depth {
            width: left.width as u32,
            height: left.height as u32,
            number: self.sent,
            left: pair.left.frame.number,
            right: pair.right.frame.number,
            skew_us: (pair.apart_ns / 1000).min(u64::from(u32::MAX)) as u32,
            compute_us: started.elapsed().as_micros().min(u128::from(u32::MAX)) as u32,
            dropped: pair.dropped.min(u64::from(u32::MAX)) as u32,
            known_permille: (known * 1000 / disparity.len().max(1) as u64) as u32,
            focal_px: focal,
            baseline_m: baseline,
        };
        map.send()?;
        unusable.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }
}

fn within(params: &StereoParams) -> Duration {
    Duration::from_secs_f32(params.pair_within_ms.max(0.0) / 1000.0)
}

impl<M: Matcher + Default> Node for Stereo<M> {
    type Ports = StereoPorts;
    type Params = StereoParams;

    fn new(params: StereoParams) -> triq::Result<Self> {
        Self::with(M::default(), params)
    }

    /// Called when a picture arrives from either camera, or mounts from what they ride.
    fn run(&mut self, ports: &mut StereoPorts) -> triq::Result {
        if let Some(mounts) = ports.mounts.latest()? {
            self.mounts = Some(*mounts);
        }
        let (mut refused, mut pictures) = (None, 0);
        for (side, input) in [(Side::Left, &ports.left), (Side::Right, &ports.right)] {
            while let Some(sample) = input.recv()? {
                pictures += 1;
                let frame = *sample.header();
                // The header is another program's word for what the bytes are. Check it before trusting it.
                self.heard[side as usize] = Some(Instant::now());
                match Grey::from_rgba(&sample, frame.width as usize, frame.height as usize) {
                    Some(grey) => self.pairing.push(side, sample.stamp().sent_ns, Picture { frame, grey }),
                    None => {
                        let size = format!("{} bytes is not {} x {} pixels", sample.len(), frame.width, frame.height);
                        refused = Some(format!("{side:?} frame {}: {size}", frame.number));
                    }
                }
            }
        }
        // Mounts come several times for every picture: a run that brought only them has nothing
        // new to pair, and nothing new to say of the cameras.
        if pictures == 0 {
            return Ok(());
        }
        match self.pairing.take() {
            Some(pair) => {
                self.paired_at = Instant::now();
                // Nobody listening means nothing to compute.
                if ports.depth.subscribers() > 0 {
                    self.send(pair, &ports.depth)?;
                }
            }
            None if self.paired_at.elapsed() > PATIENCE => {
                // One camera sends and the other does not: unwired, paused or gone.
                let lately = |side: Side| self.heard[side as usize].is_some_and(|heard| heard.elapsed() <= PATIENCE);
                let name = |side: Side| if side == Side::Left { "left" } else { "right" };
                for (missing, sending) in [(Side::Right, Side::Left), (Side::Left, Side::Right)] {
                    if lately(sending) && !lately(missing) {
                        let since = match self.heard[missing as usize] {
                            Some(heard) => format!("for {:.1} s", heard.elapsed().as_secs_f32()),
                            None => "yet".to_owned(),
                        };
                        let (missing, sending) = (name(missing), name(sending));
                        let problem = format!(
                            "pictures from the {sending} camera only: nothing from the {missing} camera {since}"
                        );
                        return Err(Error::Other(problem));
                    }
                }
                // Both sides have pictures, and none pair: the cameras are not sending together.
                if let Some(apart) = self.pairing.apart_ns() {
                    let problem = format!(
                        "left and right pictures arrive {:.1} ms apart, more than the {} ms allowed: \
                         are both cameras sending every frame of the same program?",
                        apart as f64 / 1e6,
                        self.params.pair_within_ms
                    );
                    return Err(Error::Other(problem));
                }
            }
            None => {}
        }
        refused.map_or(Ok(()), |problem| Err(Error::Other(problem)))
    }

    /// New settings forget the mounts heard: see the top of this file.
    fn set_params(&mut self, params: StereoParams) -> triq::Result {
        params.check().map_err(Error::Mismatch)?;
        self.pairing.set_within(within(&params));
        self.params = params;
        (self.mounts, self.mounted_m) = (None, None);
        Ok(())
    }
}
