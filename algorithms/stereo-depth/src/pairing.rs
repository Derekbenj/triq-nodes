//! Which left picture goes with which right one.
//!
//! The two cameras are separate nodes and send when they like. Pictures that one Bevy program
//! rendered in the same frame are sent within about a millisecond of each other, and that is the
//! only sign that they belong together: triq stamps every sample with when it was sent. So each
//! side keeps its newest few pictures, and a pair is a left and a right picture sent close enough
//! together. Only the newest pair is worth anything; older ones are dropped, never queued.
use std::collections::VecDeque;
use std::time::Duration;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    Left,
    Right,
}

/// A left and a right picture that belong together.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Pair<T> {
    pub left: T,
    pub right: T,
    /// How far apart the two were sent.
    pub apart_ns: u64,
    /// Pictures taken in and never used since the last pair.
    pub dropped: u64,
}

/// The newest pictures of each side, until they pair or are pushed out.
pub struct Pairing<T> {
    /// Oldest first, each with when it was sent.
    sides: [VecDeque<(u64, T)>; 2],
    keep: usize,
    within_ns: u64,
    dropped: u64,
}

impl<T> Pairing<T> {
    /// Keep the newest `keep` pictures of each side, and pair two sent at most `within` apart.
    pub fn new(keep: usize, within: Duration) -> Self {
        let mut pairing =
            Self { sides: [VecDeque::new(), VecDeque::new()], keep: keep.max(1), within_ns: 0, dropped: 0 };
        pairing.set_within(within);
        pairing
    }

    pub fn set_within(&mut self, within: Duration) {
        self.within_ns = within.as_nanos().min(u128::from(u64::MAX)) as u64;
    }

    /// A picture sent at `sent_ns`. The oldest of its side goes if there are too many.
    pub fn push(&mut self, side: Side, sent_ns: u64, picture: T) {
        let queue = &mut self.sides[side as usize];
        let at = queue.partition_point(|(sent, _)| *sent <= sent_ns);
        queue.insert(at, (sent_ns, picture));
        while queue.len() > self.keep {
            queue.pop_front();
            self.dropped += 1;
        }
    }

    /// The newest pair, if any two pictures pair. It and everything older on both sides is
    /// taken; pictures newer than it wait for their partners.
    pub fn take(&mut self) -> Option<Pair<T>> {
        let [left, right] = &self.sides;
        let mut best: Option<((u64, u64), usize, usize)> = None;
        for (i, (l, _)) in left.iter().enumerate() {
            for (j, (r, _)) in right.iter().enumerate() {
                // The newest pair is the one whose older picture is newest.
                let newness = ((*l).min(*r), (*l).max(*r));
                if l.abs_diff(*r) <= self.within_ns && best.is_none_or(|(seen, ..)| newness > seen) {
                    best = Some((newness, i, j));
                }
            }
        }
        let (_, i, j) = best?;
        let [left, right] = &mut self.sides;
        let (left_ns, left) = left.drain(..=i).last()?;
        let (right_ns, right) = right.drain(..=j).last()?;
        let dropped = std::mem::take(&mut self.dropped) + i as u64 + j as u64;
        Some(Pair { left, right, apart_ns: left_ns.abs_diff(right_ns), dropped })
    }

    /// How close together the closest left and right pictures waiting were sent: why nothing pairs.
    pub fn apart_ns(&self) -> Option<u64> {
        let [left, right] = &self.sides;
        left.iter().flat_map(|(l, _)| right.iter().map(move |(r, _)| l.abs_diff(*r))).min()
    }
}
