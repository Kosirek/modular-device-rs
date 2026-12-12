//! Self-contained TCP/IP & Ethernet protocol stack (`ARP`, `DHCP`, `ICMP`, `SNTP`, `UDP`).

/// Address Resolution Protocol frame and cache support.
pub mod arp;
/// Shared Ethernet, IPv4, and MAC helpers.
pub mod common;
/// Dynamic Host Configuration Protocol client support.
pub mod dhcp;
/// Internet Control Message Protocol echo support.
pub mod icmp;
/// Simple Network Time Protocol client support.
pub mod sntp;
/// Integrated Ethernet and UDP network stack.
pub mod stack;
/// IPv4/UDP packet construction and parsing.
pub mod udp;

// Re-export helpers from `common` at `crate::net::*` so callers keep concise imports.
pub use common::*;
