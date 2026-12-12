//! DS18B20 / DS1820 digital temperature sensor driver.
//!
//! Communicates over 1-Wire using [`OneWire`]. Computes 12-bit temperatures
//! and verifies 9-byte scratchpad integrity via Dallas/Maxim CRC8.

use crate::hal::HalError;
use crate::onewire::{crc8_dallas, OneWire};
use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin};

/// Skip-ROM command.
pub const CMD_SKIP_ROM: u8 = 0xCC;
/// Start-temperature-conversion command.
pub const CMD_CONVERT_T: u8 = 0x44;
/// Read-scratchpad command.
pub const CMD_READ_SCRATCHPAD: u8 = 0xBE;

/// DS18B20 1-Wire digital thermometer driver.
pub struct Ds18b20<P: InputPin + OutputPin> {
    wire: OneWire<P>,
}

impl<P: InputPin + OutputPin> Ds18b20<P> {
    /// Create a new DS18B20 sensor bound to the given pin.
    pub fn new(pin: P) -> Self {
        Self {
            wire: OneWire::new(pin),
        }
    }

    /// Access underlying 1-Wire bus master.
    pub fn wire(&self) -> &OneWire<P> {
        &self.wire
    }

    /// Mutably access underlying 1-Wire bus master.
    pub fn wire_mut(&mut self) -> &mut OneWire<P> {
        &mut self.wire
    }

    /// Trigger temperature conversion on the bus (`SKIP ROM` -> `CONVERT T`).
    ///
    /// The sensor requires up to 750 ms for maximum 12-bit conversion resolution.
    pub fn start_conversion(&mut self, delay: &mut impl DelayNs) -> Result<(), HalError> {
        if !self.wire.reset(delay)? {
            return Err(HalError::Nack);
        }
        self.wire.write_byte(CMD_SKIP_ROM, delay)?;
        self.wire.write_byte(CMD_CONVERT_T, delay)?;
        Ok(())
    }

    /// Read raw 9-byte scratchpad and compute temperature in degrees Celsius (°C).
    ///
    /// Validates scratchpad CRC8 checksum before returning.
    pub fn read_temperature(&mut self, delay: &mut impl DelayNs) -> Result<f32, HalError> {
        if !self.wire.reset(delay)? {
            return Err(HalError::Nack);
        }
        self.wire.write_byte(CMD_SKIP_ROM, delay)?;
        self.wire.write_byte(CMD_READ_SCRATCHPAD, delay)?;

        let mut scratchpad = [0u8; 9];
        for b in &mut scratchpad {
            *b = self.wire.read_byte(delay)?;
        }

        if crc8_dallas(&scratchpad) != 0 {
            return Err(HalError::Bus);
        }

        let raw = i16::from_le_bytes([scratchpad[0], scratchpad[1]]);
        let temp_c = (raw as f32) / 16.0;

        Ok(temp_c)
    }
}

/// Convert raw 16-bit signed temperature word to Celsius.
pub fn raw_to_celsius(raw: i16) -> f32 {
    (raw as f32) / 16.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn raw_conversion_calculations() {
        // +125.0 °C -> 0x07D0 (2000)
        assert_eq!(raw_to_celsius(0x07D0), 125.0);

        // +85.0 °C (power-on reset value) -> 0x0550 (1360)
        assert_eq!(raw_to_celsius(0x0550), 85.0);

        // +25.0625 °C -> 0x0191 (401)
        assert_eq!(raw_to_celsius(0x0191), 25.0625);

        // 0.0 °C -> 0x0000
        assert_eq!(raw_to_celsius(0x0000), 0.0);

        // -0.5 °C -> 0xFFF8 (-8)
        assert_eq!(raw_to_celsius(-8), -0.5);

        // -10.125 °C -> 0xFF5E (-162)
        assert_eq!(raw_to_celsius(-162), -10.125);

        // -55.0 °C -> 0xFC90 (-880)
        assert_eq!(raw_to_celsius(-880), -55.0);
    }

    #[test]
    fn scratchpad_crc_validation() {
        // Sample scratchpad for +85°C: 0x50, 0x05, 0x4B, 0x46, 0x7F, 0xFF, 0x0C, 0x10, 0x1C (CRC=0x1C)
        let scratchpad = [0x50, 0x05, 0x4B, 0x46, 0x7F, 0xFF, 0x0C, 0x10, 0x1C];
        assert_eq!(crc8_dallas(&scratchpad), 0);

        let raw = i16::from_le_bytes([scratchpad[0], scratchpad[1]]);
        assert_eq!(raw_to_celsius(raw), 85.0);
    }
}
