//! ROScopter's estimator as a plain struct, flown by a source of readings with no runtime: how it
//! finds itself, what it estimates at rest and in flight, whether it is as sure as it says, when
//! it puts readings in, and what it refuses.
mod consistency;
mod estimating;
mod gps_height;
mod refusing;
mod source;
mod starting;
mod timing;
mod waiting;
