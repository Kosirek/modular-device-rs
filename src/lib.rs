//! Rust port of the LPC1768 **UM** sensor-logging firmware.
//!
//! Structured in clean architectural layers:
//! * [`hal`] – hardware abstraction traits (`embedded-hal` 1.0 + local traits) and configs.
//! * [`platform`] – MCU-specific memory-mapped I/O BSP adapters (`lpc17xx`).
//! * [`drivers`] – platform-agnostic bus, sensor, and on-board IC drivers.
//! * [`net`] – self-contained Ethernet/IPv4/ARP/DHCP/ICMP/SNTP/UDP network stack.
//! * [`storage`] – FAT32/FAT16 SD logging (`embedded-sdmmc`), NVRAM EEPROM, and telemetry formatting.
//! * [`app`] – application super-loop coordinator, safety alert engine, and remote UDP commands.

#![cfg_attr(not(test), no_std)]
#![warn(missing_docs)]

extern crate alloc;

pub mod app;
pub mod drivers;
pub mod hal;
pub mod net;
pub mod platform;
pub mod storage;

// Convenience & compatibility re-exports at crate root so both canonical layered paths
// (`um_rust::drivers::sensors::gps`) and short module names (`um_rust::gps`) work.
pub use app::{alerts, commands};
pub use drivers::board::{eeprom, keys, leds, phy, power, rtc, timer, watchdog};
pub use drivers::bus::onewire;
pub use drivers::sensors::{accelerometer, compass, ds18b20, gps, nmea, pressure, temperature};
pub use net::{arp, dhcp, icmp, sntp, stack as net_stack, udp};
pub use platform::lpc17xx;
pub use storage::{logs, nvram, telemetry};
