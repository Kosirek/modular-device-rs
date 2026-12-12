//! Persistent storage, FAT SD card logging, NVRAM EEPROM/FRAM, and telemetry formatting.

/// Timestamped application log formatting and output.
pub mod logs;
/// EEPROM configuration and crash/telemetry record storage.
pub mod nvram;
/// FAT filesystem-backed SD card log storage.
pub mod sd;
/// Sensor and timestamp telemetry string formatting and batching.
pub mod telemetry;

// Re-export SD card sink and rotation API at `crate::storage::*`.
pub use sd::*;
