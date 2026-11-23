//! ROScopter's estimator as a plain struct, flown by a source of readings with no runtime: how it
//! finds itself, what it estimates at rest and in flight, when it puts readings in, and what it
//! refuses.
mod estimating;
mod refusing;
mod source;
mod starting;
mod timing;
