//! What an estimator waits for, said: a kind of reading that comes too late to be put in, and,
//! while it cannot find itself, a kind that has not come.
use crate::readings::Kind;

/// The sensor that reads each kind, and what it calls one reading.
fn names(kind: Kind) -> (&'static str, &'static str) {
    match kind {
        Kind::Gnss => ("receiver", "fix"),
        Kind::Barometer => ("barometer", "pressure"),
        Kind::Magnetometer => ("magnetometer", "field"),
    }
}

/// Readings that come after the estimator has gone on past their time. An estimator that runs on
/// the IMU puts a reading in at its own time only if it comes before the IMU reading after its
/// time is stepped to; one later than that is older than the time it has reached, and is refused.
/// A sensor whose readings all come so late cannot be used by it at all: one with a history of its
/// states, which could go back and put them in, could.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Late {
    /// At each kind's place in [`Kind`]: since when every reading of it has come late, and whether
    /// that has been said.
    since: [Option<f64>; 3],
    said: [bool; 3],
}

impl Late {
    /// A reading of `kind` and of `time` came late. Once every reading of its kind has come so for
    /// `lost_after` seconds, what is wrong, said once.
    pub fn late(&mut self, kind: Kind, time: f64, lost_after: f64) -> Option<String> {
        let place = kind as usize;
        let since = *self.since[place].get_or_insert(time);
        if time - since < lost_after || self.said[place] {
            return None;
        }
        self.said[place] = true;
        let (sensor, reading) = names(kind);
        Some(format!(
            "every {reading} since {since} s came late, after the IMU reading after its time, and was refused: this \
             estimator cannot put in a reading older than the time it has reached, so it cannot use a {sensor} whose \
             readings come more than one IMU interval after their time"
        ))
    }

    /// A reading of `kind` came in time: it is said again if they come late again.
    pub fn in_time(&mut self, kind: Kind) {
        (self.since[kind as usize], self.said[kind as usize]) = (None, false);
    }
}

/// While an estimator cannot find itself: when it began to wait, and when each kind of reading last
/// came, so that a kind none of which has come for long enough is named.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Silent {
    began: Option<f64>,
    /// At each kind's place in [`Kind`]: the time of the last that came, in time or late, and
    /// whether it has been named since.
    heard: [Option<f64>; 3],
    named: [bool; 3],
}

impl Silent {
    /// A reading of `kind` and of `time` came.
    pub fn heard(&mut self, kind: Kind, time: f64) {
        (self.heard[kind as usize], self.named[kind as usize]) = (Some(time), false);
    }

    /// At the IMU reading of `time`, while it cannot find itself: each kind of which none has come
    /// for `lost_after` seconds, since it began to wait or since the last, named once.
    pub fn waiting(&mut self, time: f64, lost_after: f64) -> Vec<String> {
        let began = *self.began.get_or_insert(time);
        let mut notes = Vec::new();
        for kind in [Kind::Magnetometer, Kind::Barometer, Kind::Gnss] {
            let place = kind as usize;
            let since = self.heard[place].unwrap_or(began);
            if time - since >= lost_after && !self.named[place] {
                self.named[place] = true;
                let (sensor, reading) = names(kind);
                notes.push(format!(
                    "it cannot find itself without the {sensor}: no {reading} has come for {} s",
                    time - since
                ));
            }
        }
        notes
    }
}
