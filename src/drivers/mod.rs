//! Hardware-independent bus, sensor, and board device drivers.
//!
//! All drivers depend solely on traits from [`crate::hal`] and `embedded-hal`.

pub mod board;
pub mod bus;
pub mod sensors;
