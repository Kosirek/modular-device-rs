//! LPC1768 GPIO pin, power-rail, and status-LED MMIO adapters.

use super::regs::{GpioBlock, GPIO2_BASE, GPIO3_BASE, GPIO4_BASE};
use crate::hal::{HalResult, InputPin, OutputPin};
use crate::leds::{Led, LedDriver};
use crate::power::PowerPort;
use core::ptr::{read_volatile, write_volatile};

/// Individual GPIO pin wrapper implementing [`InputPin`] and [`OutputPin`].
#[derive(Clone, Copy)]
pub struct Lpc17xxPin {
    raw: *mut GpioBlock,
    pin: u8,
}

impl Lpc17xxPin {
    /// Create a pin wrapper around a raw [`GpioBlock`] pointer.
    ///
    /// # Safety
    /// `raw` must point to a valid, aligned [`GpioBlock`].
    pub const unsafe fn from_raw(raw: *mut GpioBlock, pin: u8) -> Self {
        Self { raw, pin }
    }

    /// Set pin direction (true = output, false = input).
    pub fn set_direction(&mut self, is_output: bool) {
        unsafe {
            let mask = 1 << self.pin;
            let current = read_volatile(&(*self.raw).dir);
            if is_output {
                write_volatile(&mut (*self.raw).dir, current | mask);
            } else {
                write_volatile(&mut (*self.raw).dir, current & !mask);
            }
        }
    }
}

impl embedded_hal::digital::ErrorType for Lpc17xxPin {
    type Error = core::convert::Infallible;
}

impl InputPin for Lpc17xxPin {
    fn is_high(&mut self) -> Result<bool, Self::Error> {
        let val = unsafe { read_volatile(&(*self.raw).pin) };
        Ok((val & (1 << self.pin)) != 0)
    }

    fn is_low(&mut self) -> Result<bool, Self::Error> {
        Ok(!self.is_high()?)
    }
}

impl OutputPin for Lpc17xxPin {
    fn set_low(&mut self) -> Result<(), Self::Error> {
        unsafe {
            write_volatile(&mut (*self.raw).clr, 1 << self.pin);
        }
        Ok(())
    }

    fn set_high(&mut self) -> Result<(), Self::Error> {
        unsafe {
            write_volatile(&mut (*self.raw).set, 1 << self.pin);
        }
        Ok(())
    }
}

/// Power rail domain controller implementing [`PowerPort`] on GPIO2 bits 0..7.
#[derive(Clone, Copy)]
pub struct Lpc17xxPowerPort {
    raw: *mut GpioBlock,
}

impl Lpc17xxPowerPort {
    /// Point to LPC1768 physical `GPIO2_BASE`.
    ///
    /// # Safety
    /// Must only be called on target hardware where `GPIO2_BASE` is mapped.
    pub const unsafe fn hardware() -> Self {
        Self {
            raw: GPIO2_BASE as *mut GpioBlock,
        }
    }

    /// Create from an arbitrary pointer (for testing or re-mapped registers).
    ///
    /// # Safety
    /// `raw` must point to a valid, aligned [`GpioBlock`].
    pub const unsafe fn from_raw(raw: *mut GpioBlock) -> Self {
        Self { raw }
    }
}

impl PowerPort for Lpc17xxPowerPort {
    fn write_mask(&mut self, mask: u8) -> HalResult<()> {
        let set_bits = (mask as u32) & 0xFF;
        let clr_bits = ((!mask) as u32) & 0xFF;
        unsafe {
            let dir = read_volatile(&(*self.raw).dir);
            write_volatile(&mut (*self.raw).dir, dir | 0xFF);

            if set_bits != 0 {
                write_volatile(&mut (*self.raw).set, set_bits);
            }
            if clr_bits != 0 {
                write_volatile(&mut (*self.raw).clr, clr_bits);
            }
        }
        Ok(())
    }

    fn read_mask(&self) -> u8 {
        let pin = unsafe { read_volatile(&(*self.raw).pin) };
        (pin & 0xFF) as u8
    }
}

/// Status LED controller implementing [`LedDriver`] for the 4 on-board LEDs.
///
/// * LED1: P3.25
/// * LED2: P3.26 (heartbeat)
/// * LED3: P4.28 (signaling)
/// * LED4: P4.29
#[derive(Clone, Copy)]
pub struct Lpc17xxLedDriver {
    gpio3: *mut GpioBlock,
    gpio4: *mut GpioBlock,
}

impl Lpc17xxLedDriver {
    /// Point to LPC1768 physical `GPIO3_BASE` and `GPIO4_BASE`.
    ///
    /// # Safety
    /// Must only be called on target hardware where the GPIO blocks exist.
    pub const unsafe fn hardware() -> Self {
        Self {
            gpio3: GPIO3_BASE as *mut GpioBlock,
            gpio4: GPIO4_BASE as *mut GpioBlock,
        }
    }

    /// Create from arbitrary pointers (for testing).
    ///
    /// # Safety
    /// `gpio3` and `gpio4` must point to valid, aligned [`GpioBlock`] instances.
    pub const unsafe fn from_raw(gpio3: *mut GpioBlock, gpio4: *mut GpioBlock) -> Self {
        Self { gpio3, gpio4 }
    }

    /// Configure LED pins as outputs.
    pub fn init_pins(&mut self) {
        unsafe {
            let d3 = read_volatile(&(*self.gpio3).dir);
            write_volatile(&mut (*self.gpio3).dir, d3 | (1 << 25) | (1 << 26));

            let d4 = read_volatile(&(*self.gpio4).dir);
            write_volatile(&mut (*self.gpio4).dir, d4 | (1 << 28) | (1 << 29));
        }
    }
}

impl LedDriver for Lpc17xxLedDriver {
    fn set_led(&mut self, led: Led, on: bool) -> HalResult<()> {
        unsafe {
            match led {
                Led::Led1 => {
                    let reg = if on {
                        &mut (*self.gpio3).set
                    } else {
                        &mut (*self.gpio3).clr
                    };
                    write_volatile(reg, 1 << 25);
                }
                Led::Led2 => {
                    let reg = if on {
                        &mut (*self.gpio3).set
                    } else {
                        &mut (*self.gpio3).clr
                    };
                    write_volatile(reg, 1 << 26);
                }
                Led::Led3 => {
                    let reg = if on {
                        &mut (*self.gpio4).set
                    } else {
                        &mut (*self.gpio4).clr
                    };
                    write_volatile(reg, 1 << 28);
                }
                Led::Led4 => {
                    let reg = if on {
                        &mut (*self.gpio4).set
                    } else {
                        &mut (*self.gpio4).clr
                    };
                    write_volatile(reg, 1 << 29);
                }
            }
        }
        Ok(())
    }

    fn is_led_on(&self, led: Led) -> bool {
        unsafe {
            match led {
                Led::Led1 => (read_volatile(&(*self.gpio3).pin) & (1 << 25)) != 0,
                Led::Led2 => (read_volatile(&(*self.gpio3).pin) & (1 << 26)) != 0,
                Led::Led3 => (read_volatile(&(*self.gpio4).pin) & (1 << 28)) != 0,
                Led::Led4 => (read_volatile(&(*self.gpio4).pin) & (1 << 29)) != 0,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pin_set_high_low_and_read() {
        let mut block = GpioBlock {
            dir: 0,
            _pad0: [0; 3],
            mask: 0,
            pin: 0,
            set: 0,
            clr: 0,
        };

        let mut pin = unsafe { Lpc17xxPin::from_raw(&mut block, 3) };
        pin.set_direction(true);
        assert_eq!(block.dir, 1 << 3);

        pin.set_high().unwrap();
        assert_eq!(block.set, 1 << 3);

        pin.set_low().unwrap();
        assert_eq!(block.clr, 1 << 3);

        unsafe { write_volatile(&mut block.pin, 1 << 3) };
        assert!(pin.is_high().unwrap());
        assert!(!pin.is_low().unwrap());

        unsafe { write_volatile(&mut block.pin, 0) };
        assert!(pin.is_low().unwrap());
        assert!(!pin.is_high().unwrap());
    }

    #[test]
    fn power_port_mask_write_and_read() {
        let mut block = GpioBlock {
            dir: 0,
            _pad0: [0; 3],
            mask: 0,
            pin: 0,
            set: 0,
            clr: 0,
        };

        let mut port = unsafe { Lpc17xxPowerPort::from_raw(&mut block) };
        port.write_mask(0b1010_0101).unwrap();

        assert_eq!(block.dir & 0xFF, 0xFF);
        assert_eq!(block.set, 0b1010_0101);
        assert_eq!(block.clr, 0b0101_1010);

        unsafe { write_volatile(&mut block.pin, 0xAA) };
        assert_eq!(port.read_mask(), 0xAA);
    }

    #[test]
    fn led_driver_sets_correct_pins_on_ports_3_and_4() {
        let mut g3 = GpioBlock {
            dir: 0,
            _pad0: [0; 3],
            mask: 0,
            pin: 0,
            set: 0,
            clr: 0,
        };
        let mut g4 = GpioBlock {
            dir: 0,
            _pad0: [0; 3],
            mask: 0,
            pin: 0,
            set: 0,
            clr: 0,
        };

        let mut driver = unsafe { Lpc17xxLedDriver::from_raw(&mut g3, &mut g4) };
        driver.init_pins();
        assert_eq!(g3.dir, (1 << 25) | (1 << 26));
        assert_eq!(g4.dir, (1 << 28) | (1 << 29));

        driver.set_led(Led::Led1, true).unwrap();
        assert_eq!(g3.set, 1 << 25);
        driver.set_led(Led::Led2, false).unwrap();
        assert_eq!(g3.clr, 1 << 26);

        driver.set_led(Led::Led3, true).unwrap();
        assert_eq!(g4.set, 1 << 28);
        driver.set_led(Led::Led4, false).unwrap();
        assert_eq!(g4.clr, 1 << 29);

        unsafe { write_volatile(&mut g3.pin, 1 << 25) };
        assert!(driver.is_led_on(Led::Led1));
        assert!(!driver.is_led_on(Led::Led2));
    }
}
