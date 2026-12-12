//! Persistent storage, FAT SD card logging, NVRAM EEPROM/FRAM, and telemetry formatting.

pub mod logs;
pub mod nvram;
pub mod sd;
pub mod telemetry;

// Re-export SD card sink and rotation API at `crate::storage::*`.
pub use sd::*;
