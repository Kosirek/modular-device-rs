//! LPC1768 silicon identity and stable locally administered MAC generation.

use crate::hal::DEFAULT_LOCAL_MAC_ADDRESS;

const LEGACY_DEFAULT_MAC_ADDRESS: [u8; 6] = [0x00, 0x11, 0x22, 0x33, 0x44, 0x55];

/// Error returned when the LPC17xx IAP ROM cannot read the silicon UID.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IapError {
    /// The IAP ROM returned a non-success status code.
    CommandFailed(u32),
}

/// Read the LPC1768's four-word unique identifier through the IAP ROM.
///
/// # Safety
/// This function calls the LPC17xx IAP ROM entry point and is only valid on
/// LPC17xx hardware. Call with interrupts disabled and RAM-resident command
/// and result buffers; the buffers used here are stack allocated.
#[cfg(target_arch = "arm")]
pub unsafe fn read_device_uid() -> Result<[u32; 4], IapError> {
    const IAP_ENTRY_ADDRESS: usize = 0x1FFF_1FF1;
    const IAP_READ_UID_COMMAND: u32 = 58;
    type IapEntry = unsafe extern "C" fn(*mut u32, *mut u32);

    let mut command = [0_u32; 5];
    command[0] = IAP_READ_UID_COMMAND;
    let mut result = [0_u32; 5];
    let iap_entry: IapEntry = core::mem::transmute(IAP_ENTRY_ADDRESS);

    iap_entry(command.as_mut_ptr(), result.as_mut_ptr());

    if result[0] != 0 {
        return Err(IapError::CommandFailed(result[0]));
    }

    Ok([result[1], result[2], result[3], result[4]])
}

/// Derive a stable, random-looking locally administered unicast MAC address
/// from the LPC1768's silicon UID.
///
/// The first octet is masked so bit 0 (multicast) is clear and bit 1
/// (locally administered) is set. The remaining 46 address bits are derived
/// from a non-cryptographic hash of the UID; this provides stable
/// per-device-looking addresses, not cryptographic randomness.
pub fn local_mac_from_uid(uid: [u32; 4]) -> [u8; 6] {
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    for word in uid {
        for byte in word.to_be_bytes() {
            hash ^= u64::from(byte);
            hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
        }
    }

    let bytes = hash.to_be_bytes();
    [
        (bytes[2] & 0xFC) | 0x02,
        bytes[3],
        bytes[4],
        bytes[5],
        bytes[6],
        bytes[7],
    ]
}

/// Return whether `mac` is a factory placeholder that should be replaced by a
/// device-specific address during firmware startup.
pub fn should_provision_device_mac(mac: [u8; 6]) -> bool {
    mac == DEFAULT_LOCAL_MAC_ADDRESS || mac == LEGACY_DEFAULT_MAC_ADDRESS
}

#[cfg(test)]
mod tests {
    use super::{local_mac_from_uid, should_provision_device_mac};
    use crate::hal::DEFAULT_LOCAL_MAC_ADDRESS;

    #[test]
    fn derived_mac_is_stable_and_locally_administered_unicast() {
        let uid = [0x0123_4567, 0x89AB_CDEF, 0x1020_3040, 0x5060_7080];
        let mac = local_mac_from_uid(uid);

        assert_eq!(mac, local_mac_from_uid(uid));
        assert_eq!(mac[0] & 0x03, 0x02);
    }

    #[test]
    fn different_uids_produce_different_addresses() {
        assert_ne!(local_mac_from_uid([0; 4]), local_mac_from_uid([1, 0, 0, 0]));
    }

    #[test]
    fn only_factory_mac_values_are_replaced() {
        assert!(should_provision_device_mac(DEFAULT_LOCAL_MAC_ADDRESS));
        assert!(should_provision_device_mac([
            0x00, 0x11, 0x22, 0x33, 0x44, 0x55
        ]));
        assert!(!should_provision_device_mac([
            0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE
        ]));
    }
}
