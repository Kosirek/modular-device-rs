//! Top-level application super-loop coordinator, safety alert engine, and remote UDP commands.

pub mod alerts;
pub mod commands;
pub mod coordinator;

// Re-export coordinator types at `crate::app::*`.
pub use coordinator::*;
