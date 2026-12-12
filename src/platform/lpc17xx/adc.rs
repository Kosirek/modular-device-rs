//! LPC1768 12-bit ADC MMIO adapter.

use super::regs::{AdcBlock, ADC_BASE};
use core::ptr::{read_volatile, write_volatile};

/// LPC1768 12-bit ADC adapter implementing [`crate::hal::Adc`].
pub struct Lpc17xxAdc {
    raw: *mut AdcBlock,
}

impl Lpc17xxAdc {
    /// Point to LPC1768 physical `ADC_BASE`.
    ///
    /// # Safety
    /// Must only be called on target hardware where `ADC_BASE` exists.
    pub const unsafe fn hardware() -> Self {
        Self {
            raw: ADC_BASE as *mut AdcBlock,
        }
    }

    /// Create from raw pointer for testing.
    ///
    /// # Safety
    /// `raw` must point to a valid, aligned [`AdcBlock`].
    pub const unsafe fn from_raw(raw: *mut AdcBlock) -> Self {
        Self { raw }
    }

    /// Initialize ADC power (`PDN` bit 21) and configure clock divider.
    pub fn init(&mut self, clkdiv: u8) {
        unsafe {
            let cr = (1 << 21) | ((clkdiv as u32) << 8);
            write_volatile(&mut (*self.raw).cr, cr);
        }
    }

    /// Read raw 12-bit conversion result from specified channel (0..7).
    pub fn read_channel_raw(&mut self, channel: u8) -> u16 {
        let ch = (channel & 0x07) as usize;
        unsafe {
            let cr = read_volatile(&(*self.raw).cr);
            let start_cr = (cr & !0x0700_00FF) | (1 << ch) | (1 << 24);
            write_volatile(&mut (*self.raw).cr, start_cr);

            let mut timeout = 100_000;
            while (read_volatile(&(*self.raw).dr[ch]) & (1 << 31)) == 0 {
                timeout -= 1;
                if timeout == 0 {
                    break;
                }
            }

            let dr = read_volatile(&(*self.raw).dr[ch]);
            ((dr >> 4) & 0x0FFF) as u16
        }
    }
}

impl crate::hal::Adc for Lpc17xxAdc {
    fn read_channel(&mut self, channel: u8) -> u16 {
        self.read_channel_raw(channel)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn adc_conversion_read() {
        use crate::hal::Adc;

        let mut block = AdcBlock {
            cr: 0,
            gdr: 0,
            _pad0: 0,
            inten: 0,
            dr: [
                (1 << 31) | (2048 << 4),
                (1 << 31) | (1000 << 4),
                0,
                0,
                0,
                0,
                0,
                0,
            ],
            stat: 0,
            trim: 0,
        };

        let mut adc = unsafe { Lpc17xxAdc::from_raw(&mut block) };
        adc.init(4);
        assert_eq!(block.cr & (1 << 21), 1 << 21);

        assert_eq!(adc.read_channel(0), 2048);
        assert_eq!(adc.read_channel(1), 1000);
    }
}
