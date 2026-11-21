//! Finding every left pixel in the right picture, on the CPU: census, semi-global matching, and
//! a careful choice of answers. Each stage is a plain function over plain arrays, run on all
//! cores with rayon, so each can be tested on its own and timed on its own.
pub mod census;
pub mod cost;
pub mod select;
pub mod sgm;

use crate::grey::Grey;
use crate::{MatchParams, Matched, Matcher, Stage, Stereo};
use std::time::Instant;

/// A depth node that matches on the CPU.
pub type CpuStereo = Stereo<CpuMatcher>;

/// Census and semi-global matching, on every core.
#[derive(Debug, Default)]
pub struct CpuMatcher {
    stages: Vec<Stage>,
}

impl Matcher for CpuMatcher {
    fn disparities(&mut self, left: &Grey, right: &Grey, params: &MatchParams) -> Matched {
        params.check()?;
        if (left.width, left.height) != (right.width, right.height) {
            return Err("the two pictures are not the same size".into());
        }
        let (width, height, disparities) = (left.width, left.height, params.disparities as usize);
        let mut lap = Lap::new();
        let (census_left, census_right) = rayon::join(|| census::census(left), || census::census(right));
        lap.done("census", &mut self.stages);
        let cost = cost::costs(left, right, &census_left, &census_right, disparities, params.ad_cap);
        lap.done("cost", &mut self.stages);
        let sum = sgm::aggregate(&cost, width, height, disparities, params.p1, params.p2, params.paths);
        lap.done("aggregate", &mut self.stages);
        let disparity = select::select(&sum, width, height, disparities, params.uniqueness, params.lr_check);
        lap.done("select", &mut self.stages);
        Ok(disparity)
    }

    fn stages(&self) -> Vec<Stage> {
        self.stages.clone()
    }
}

/// Times stages one after another.
struct Lap(Instant);

impl Lap {
    fn new() -> Self {
        Self(Instant::now())
    }

    /// The stage just finished; the first of a call starts the list afresh.
    fn done(&mut self, name: &'static str, stages: &mut Vec<Stage>) {
        if name == "census" {
            stages.clear();
        }
        stages.push(Stage { name, took: self.0.elapsed() });
        self.0 = Instant::now();
    }
}
