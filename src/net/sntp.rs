//! Simple Network Time Protocol (SNTP) client over UDP (port 123).
//!
//! Conforms to RFC 4330. Generates 48-byte NTPv4 Client requests and decodes
//! Transmit Timestamps from NTP servers to synchronize the system
//! [`crate::rtc::TimeStruct`] / RTC.

use crate::rtc::TimeStruct;

/// Standard NTP UDP port.
pub const NTP_PORT: u16 = 123;

/// Difference between NTP epoch (1900-01-01) and Unix epoch (1970-01-01) in seconds.
pub const NTP_TO_UNIX_SECONDS: u64 = 2_208_988_800;

/// Standard NTP packet length in bytes.
pub const NTP_PACKET_LENGTH: usize = 48;

/// Generate an outbound 48-byte SNTPv4 client request packet.
///
/// Configures `LI=0` (no warning), `VN=4` (version 4), and `Mode=3` (Client),
/// resulting in header byte `0x23`.
pub fn build_sntp_request() -> [u8; NTP_PACKET_LENGTH] {
    let mut packet = [0u8; NTP_PACKET_LENGTH];
    // LI = 0, VN = 4 (bits 5..3: 0b100 = 4), Mode = 3 (bits 2..0: 0b011 = 3) -> 0x23
    packet[0] = 0x23;
    packet
}

/// Parse an incoming 48-byte SNTP response and extract Unix timestamp (seconds since 1970-01-01).
///
/// Returns `Some(unix_seconds)` if the response is valid and stratum is 1..15, or `None` if invalid.
pub fn parse_sntp_response_timestamp(payload: &[u8]) -> Option<u64> {
    if payload.len() < NTP_PACKET_LENGTH {
        return None;
    }

    // Verify mode is Server (4) or Broadcast (5)
    let mode = payload[0] & 0x07;
    if mode != 4 && mode != 5 {
        return None;
    }

    // Stratum 0 = Kiss-o'-Death, 16+ = unsynchronized
    let stratum = payload[1];
    if stratum == 0 || stratum >= 16 {
        return None;
    }

    // Transmit Timestamp is at offset 40..44 (seconds) and 44..48 (fraction)
    let ntp_seconds =
        u32::from_be_bytes([payload[40], payload[41], payload[42], payload[43]]) as u64;

    if ntp_seconds < NTP_TO_UNIX_SECONDS {
        return None;
    }

    Some(ntp_seconds - NTP_TO_UNIX_SECONDS)
}

/// Parse an incoming SNTP response directly into a [`TimeStruct`].
pub fn parse_sntp_response(payload: &[u8]) -> Option<TimeStruct> {
    let unix_secs = parse_sntp_response_timestamp(payload)?;
    Some(TimeStruct::from_unix_timestamp(unix_secs))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sntp_request_structure() {
        let req = build_sntp_request();
        assert_eq!(req.len(), 48);
        assert_eq!(req[0], 0x23);
        for &byte in &req[1..] {
            assert_eq!(byte, 0);
        }
    }

    #[test]
    fn sntp_response_parsing() {
        let mut resp = [0u8; 48];
        resp[0] = 0x24; // LI=0, VN=4, Mode=4 (Server)
        resp[1] = 1; // Stratum 1 (Primary reference)

        // Unix time: 1731023130 (2024-11-07 23:45:30)
        // NTP time: 1731023130 + 2208988800 = 3940011930 = 0xEA853B9A
        let ntp_time: u32 = (1_731_023_130u64 + NTP_TO_UNIX_SECONDS) as u32;
        resp[40..44].copy_from_slice(&ntp_time.to_be_bytes());

        let ts = parse_sntp_response(&resp).expect("valid sntp response");
        assert_eq!(ts.year, 2024);
        assert_eq!(ts.month, 11);
        assert_eq!(ts.day_of_month, 7);
        assert_eq!(ts.hour, 23);
        assert_eq!(ts.minute, 45);
        assert_eq!(ts.second, 30);
    }

    #[test]
    fn sntp_rejects_invalid_mode_or_stratum() {
        let mut resp = [0u8; 48];
        resp[0] = 0x23; // Mode=3 (Client) - not Server
        resp[1] = 1;
        assert_eq!(parse_sntp_response(&resp), None);

        resp[0] = 0x24; // Mode=4
        resp[1] = 0; // Stratum 0 (Kiss-o'-Death)
        assert_eq!(parse_sntp_response(&resp), None);

        resp[1] = 16; // Stratum 16 (Unsynchronized)
        assert_eq!(parse_sntp_response(&resp), None);
    }
}
