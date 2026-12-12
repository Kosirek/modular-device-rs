//! Hardware Abstraction Layer.
//!
//! Drivers are written against the standard [`embedded-hal`](embedded_hal) 1.0
//! traits instead of touching LPC17xx registers directly. On the real target
//! you provide an `embedded-hal` implementation for the MCU peripherals (any
//! LPC HAL crate); in unit tests we substitute
//! [`embedded-hal-mock`](https://docs.rs/embedded-hal-mock) fakes. Storage uses
//! [embedded-sdmmc](https://docs.rs/embedded-sdmmc), whose own
//! `BlockDevice`/`TimeSource` traits live in that crate.
//!
//! A couple of capabilities have no `embedded-hal` equivalent — a one-shot ADC
//! read and an append-only log sink — so those stay as small local traits with
//! `#[automock]` for testing.
//!
//! This is the *Dependency Inversion* seam that lets the whole application be
//! tested on a PC.

pub mod config;
pub mod traits;

pub use config::*;
pub use traits::*;
