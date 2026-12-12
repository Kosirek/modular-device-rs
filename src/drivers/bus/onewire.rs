//! 1-Wire bit-banged master protocol driver.
//!
//! Provides reset/presence timing, bit and byte read/write, and Dallas/Maxim CRC8
//! calculation over any [`InputPin`] + [`OutputPin`] using [`DelayNs`].

use crate::hal::HalError;
use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin};

/// Calculate standard 1-Wire Dallas/Maxim CRC8 (polynomial X^8 + X^5 + X^4 + 1, reversed 0x8C).
pub fn crc8_dallas(data: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &byte in data {
        let mut b = byte;
        for _ in 0..8 {
            let mix = (crc ^ b) & 0x01;
            crc >>= 1;
            if mix != 0 {
                crc ^= 0x8C;
            }
            b >>= 1;
        }
    }
    crc
}

/// Bit-banged 1-Wire master interface.
pub struct OneWire<P: InputPin + OutputPin> {
    pin: P,
}

impl<P: InputPin + OutputPin> OneWire<P> {
    /// Create a new 1-Wire bus instance for the given bidirectional open-drain pin.
    pub fn new(pin: P) -> Self {
        Self { pin }
    }

    /// Access underlying pin.
    pub fn pin(&self) -> &P {
        &self.pin
    }

    /// Mutably access underlying pin.
    pub fn pin_mut(&mut self) -> &mut P {
        &mut self.pin
    }

    /// Issue a 1-Wire Reset pulse and check for device presence.
    ///
    /// Drives line low for 480 µs, releases line, waits 70 µs, and samples presence pulse.
    /// Returns `Ok(true)` if at least one device responded with presence.
    pub fn reset(&mut self, delay: &mut impl DelayNs) -> Result<bool, HalError> {
        self.pin.set_low().map_err(|_| HalError::Bus)?;
        delay.delay_us(480);

        self.pin.set_high().map_err(|_| HalError::Bus)?;
        delay.delay_us(70);

        let presence = self.pin.is_low().map_err(|_| HalError::Bus)?;
        delay.delay_us(410);

        Ok(presence)
    }

    /// Write a single bit onto the 1-Wire bus.
    pub fn write_bit(&mut self, bit: bool, delay: &mut impl DelayNs) -> Result<(), HalError> {
        if bit {
            // Write 1: pull low for 6 µs, release for 64 µs
            self.pin.set_low().map_err(|_| HalError::Bus)?;
            delay.delay_us(6);
            self.pin.set_high().map_err(|_| HalError::Bus)?;
            delay.delay_us(64);
        } else {
            // Write 0: pull low for 60 µs, release for 10 µs
            self.pin.set_low().map_err(|_| HalError::Bus)?;
            delay.delay_us(60);
            self.pin.set_high().map_err(|_| HalError::Bus)?;
            delay.delay_us(10);
        }
        Ok(())
    }

    /// Read a single bit from the 1-Wire bus.
    pub fn read_bit(&mut self, delay: &mut impl DelayNs) -> Result<bool, HalError> {
        self.pin.set_low().map_err(|_| HalError::Bus)?;
        delay.delay_us(6);
        self.pin.set_high().map_err(|_| HalError::Bus)?;
        delay.delay_us(9);

        let bit = self.pin.is_high().map_err(|_| HalError::Bus)?;
        delay.delay_us(55);

        Ok(bit)
    }

    /// Write a full byte (8 bits, LSB first) onto the 1-Wire bus.
    pub fn write_byte(&mut self, mut byte: u8, delay: &mut impl DelayNs) -> Result<(), HalError> {
        for _ in 0..8 {
            self.write_bit((byte & 0x01) != 0, delay)?;
            byte >>= 1;
        }
        Ok(())
    }

    /// Read a full byte (8 bits, LSB first) from the 1-Wire bus.
    pub fn read_byte(&mut self, delay: &mut impl DelayNs) -> Result<u8, HalError> {
        let mut byte = 0u8;
        for i in 0..8 {
            if self.read_bit(delay)? {
                byte |= 1 << i;
            }
        }
        Ok(byte)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dallas_crc8_known_vectors() {
        // Known 1-Wire ROM test vector: 0x02, 0x1C, 0xB8, 0x01, 0x00, 0x00, 0x00 -> CRC = 0xA2
        let rom = [0x02, 0x1C, 0xB8, 0x01, 0x00, 0x00, 0x00];
        assert_eq!(crc8_dallas(&rom), 0xA2);

        // When CRC byte is included at end, total CRC calculation must fold to 0x00
        let rom_with_crc = [0x02, 0x1C, 0xB8, 0x01, 0x00, 0x00, 0x00, 0xA2];
        assert_eq!(crc8_dallas(&rom_with_crc), 0x00);
    }
}
