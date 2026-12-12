//! Internet Control Message Protocol (ICMP) Echo (Ping) handler.
//!
//! Provides RFC 792 ICMP Echo Request parsing and Echo Reply construction.
//! Enables standard network diagnostic tools (`ping <ip>`) to query the device.

use crate::net::{chksum16, IPV4_ADDRESS_LENGTH, MAC_ADDRESS_LENGTH};
use alloc::vec::Vec;

/// Ethernet EtherType for IPv4.
pub const ETHERTYPE_IPV4: u16 = 0x0800;
/// IPv4 protocol number for ICMP.
pub const IP_PROTO_ICMP: u8 = 0x01;
/// ICMP Echo Reply message type.
pub const ICMP_TYPE_ECHO_REPLY: u8 = 0;
/// ICMP Echo Request message type.
pub const ICMP_TYPE_ECHO_REQUEST: u8 = 8;
/// Echo request/reply ICMP code.
pub const ICMP_CODE_ECHO: u8 = 0;

/// Parsed view of an ICMP Echo Request frame.
#[derive(Debug, PartialEq, Eq)]
pub struct IcmpEchoRequest<'a> {
    /// Source Ethernet MAC address.
    pub src_mac: &'a [u8; MAC_ADDRESS_LENGTH],
    /// Destination Ethernet MAC address.
    pub dest_mac: &'a [u8; MAC_ADDRESS_LENGTH],
    /// Source IPv4 address.
    pub src_ip: &'a [u8; IPV4_ADDRESS_LENGTH],
    /// Destination IPv4 address.
    pub dest_ip: &'a [u8; IPV4_ADDRESS_LENGTH],
    /// Echo identifier copied into the reply.
    pub identifier: u16,
    /// Echo sequence number copied into the reply.
    pub sequence_number: u16,
    /// Echo payload bytes.
    pub payload: &'a [u8],
}

/// Parse an incoming raw Ethernet frame as an ICMP Echo Request.
///
/// Returns `Some(IcmpEchoRequest)` if the frame is a valid IPv4 ICMP Echo Request,
/// or `None` if it is malformed, not IPv4, not ICMP, or not an Echo Request.
pub fn parse_icmp_echo_request(frame: &[u8]) -> Option<IcmpEchoRequest<'_>> {
    if frame.len() < 14 + 20 + 8 {
        return None;
    }

    // 1. Check EtherType (IPv4 = 0x0800)
    let ethertype = u16::from_be_bytes([frame[12], frame[13]]);
    if ethertype != ETHERTYPE_IPV4 {
        return None;
    }

    // 2. Validate IPv4 Header
    let version_ihl = frame[14];
    if (version_ihl >> 4) != 4 {
        return None;
    }
    let ihl = (version_ihl & 0x0F) as usize * 4;
    if ihl < 20 || frame.len() < 14 + ihl + 8 {
        return None;
    }

    let protocol = frame[23];
    if protocol != IP_PROTO_ICMP {
        return None;
    }

    let total_len = u16::from_be_bytes([frame[16], frame[17]]) as usize;
    if total_len < ihl + 8 || frame.len() < 14 + total_len {
        return None;
    }

    // 3. Validate ICMP Echo Request
    let icmp_start = 14 + ihl;
    let icmp_len = total_len - ihl;
    let icmp_buf = &frame[icmp_start..icmp_start + icmp_len];

    let icmp_type = icmp_buf[0];
    let icmp_code = icmp_buf[1];
    if icmp_type != ICMP_TYPE_ECHO_REQUEST || icmp_code != ICMP_CODE_ECHO {
        return None;
    }

    let identifier = u16::from_be_bytes([icmp_buf[4], icmp_buf[5]]);
    let sequence_number = u16::from_be_bytes([icmp_buf[6], icmp_buf[7]]);
    let payload = &icmp_buf[8..];

    let dest_mac = frame[0..6].try_into().ok()?;
    let src_mac = frame[6..12].try_into().ok()?;
    let src_ip = frame[26..30].try_into().ok()?;
    let dest_ip = frame[30..34].try_into().ok()?;

    Some(IcmpEchoRequest {
        src_mac,
        dest_mac,
        src_ip,
        dest_ip,
        identifier,
        sequence_number,
        payload,
    })
}

/// Construct an ICMP Echo Reply frame answering an incoming ICMP Echo Request.
///
/// Returns the full Ethernet frame bytes ready for transmission.
pub fn build_icmp_echo_reply(
    request: &IcmpEchoRequest<'_>,
    our_mac: &[u8; MAC_ADDRESS_LENGTH],
    our_ip: &[u8; IPV4_ADDRESS_LENGTH],
) -> Vec<u8> {
    let icmp_body_len = 8 + request.payload.len();
    let total_ip_len = 20 + icmp_body_len;
    let total_frame_len = 14 + total_ip_len;

    let mut frame = alloc::vec![0u8; total_frame_len];

    // Ethernet Header (14 bytes)
    frame[0..6].copy_from_slice(request.src_mac); // Destination MAC
    frame[6..12].copy_from_slice(our_mac); // Source MAC
    frame[12..14].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());

    // IPv4 Header (20 bytes)
    frame[14] = 0x45; // Version 4, IHL 5
    frame[15] = 0x00; // DSCP/ECN
    frame[16..18].copy_from_slice(&(total_ip_len as u16).to_be_bytes());
    frame[18..20].copy_from_slice(&0u16.to_be_bytes()); // ID
    frame[20..22].copy_from_slice(&0u16.to_be_bytes()); // Flags/Fragment
    frame[22] = 64; // TTL
    frame[23] = IP_PROTO_ICMP;
    frame[24..26].copy_from_slice(&[0, 0]); // Checksum placeholder
    frame[26..30].copy_from_slice(our_ip); // Source IP
    frame[30..34].copy_from_slice(request.src_ip); // Destination IP

    let ip_cksum = chksum16(&frame[14..34]);
    frame[24..26].copy_from_slice(&ip_cksum.to_be_bytes());

    // ICMP Header and Payload
    let icmp_start = 34;
    frame[icmp_start] = ICMP_TYPE_ECHO_REPLY;
    frame[icmp_start + 1] = ICMP_CODE_ECHO;
    frame[icmp_start + 2..icmp_start + 4].copy_from_slice(&[0, 0]); // Checksum placeholder
    frame[icmp_start + 4..icmp_start + 6].copy_from_slice(&request.identifier.to_be_bytes());
    frame[icmp_start + 6..icmp_start + 8].copy_from_slice(&request.sequence_number.to_be_bytes());
    frame[icmp_start + 8..icmp_start + 8 + request.payload.len()].copy_from_slice(request.payload);

    let icmp_cksum = chksum16(&frame[icmp_start..total_frame_len]);
    frame[icmp_start + 2..icmp_start + 4].copy_from_slice(&icmp_cksum.to_be_bytes());

    frame
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_and_reply_echo_roundtrip() {
        let request_frame = [
            // Ethernet header: dest MAC, src MAC, EtherType (0x0800)
            0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x08, 0x00,
            // IPv4 header (20 bytes): 192.168.2.50 -> 192.168.2.101, protocol 1 (ICMP)
            0x45, 0x00, 0x00, 0x20, 0x12, 0x34, 0x00, 0x00, 0x40, 0x01, 0x00, 0x00, 192, 168, 2, 50,
            192, 168, 2, 101,
            // ICMP header: Type 8, Code 0, cksum, ID 0x1234, Seq 0x0001
            0x08, 0x00, 0x00, 0x00, 0x12, 0x34, 0x00, 0x01, // Payload: "PING"
            b'P', b'I', b'N', b'G',
        ];

        let req = parse_icmp_echo_request(&request_frame).expect("valid echo request");
        assert_eq!(req.identifier, 0x1234);
        assert_eq!(req.sequence_number, 0x0001);
        assert_eq!(req.payload, b"PING");
        assert_eq!(req.src_ip, &[192, 168, 2, 50]);
        assert_eq!(req.dest_ip, &[192, 168, 2, 101]);

        let our_mac = [0x00, 0x11, 0x22, 0x33, 0x44, 0x55];
        let our_ip = [192, 168, 2, 101];
        let reply = build_icmp_echo_reply(&req, &our_mac, &our_ip);

        // Check destination is requester's MAC & IP
        assert_eq!(&reply[0..6], &[0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF]);
        assert_eq!(&reply[6..12], &our_mac);
        assert_eq!(&reply[26..30], &our_ip);
        assert_eq!(&reply[30..34], &[192, 168, 2, 50]);

        // Check ICMP type 0 (Echo Reply)
        assert_eq!(reply[34], 0);
        assert_eq!(reply[35], 0);
        assert_eq!(&reply[38..40], &0x1234u16.to_be_bytes());
        assert_eq!(&reply[40..42], &0x0001u16.to_be_bytes());
        assert_eq!(&reply[42..46], b"PING");

        // Verify IPv4 and ICMP checksums are valid (sum folds to 0)
        assert_eq!(chksum16(&reply[14..34]), 0);
        assert_eq!(chksum16(&reply[34..]), 0);
    }
}
