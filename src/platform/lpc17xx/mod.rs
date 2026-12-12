//! Hardware register adapters and PAC layer for LPC1768 (Cortex-M3).
//!
//! Provides zero-cost memory-mapped I/O (MMIO) wrappers implementing
//! the core application traits ([`crate::hal::PowerPort`],
//! [`crate::leds::LedDriver`], [`crate::hal::WatchdogFeed`],
//! [`crate::hal::RtcRegisters`], [`crate::hal::MonotonicClock`],
//! [`crate::hal::EthernetDevice`], [`crate::hal::Adc`], and
//! `embedded-hal` bus/pin traits).

pub mod adc;
pub mod buses;
pub mod emac;
pub mod gpio;
pub mod regs;
pub mod timing;

pub use adc::*;
pub use buses::*;
pub use emac::*;
pub use gpio::*;
pub use regs::*;
pub use timing::*;

/// Unified LPC1768 peripherals container.
pub struct Lpc17xxPeripherals {
    pub power_port: Lpc17xxPowerPort,
    pub leds: Lpc17xxLedDriver,
    pub watchdog: Lpc17xxWatchdog,
    pub rtc: Lpc17xxRtc,
    pub timer: Lpc17xxTimer,
    pub emac: Lpc17xxEmac,
    pub uart: Lpc17xxUart,
    pub adc: Lpc17xxAdc,
    pub ssp: Lpc17xxSsp,
    pub i2c: Lpc17xxI2c,
}

impl Lpc17xxPeripherals {
    /// Instantiate wrappers referencing the physical LPC1768 MMIO peripheral registers.
    ///
    /// # Safety
    /// Must only be called once during bare-metal startup on LPC1768 hardware.
    pub unsafe fn hardware() -> Self {
        Self {
            power_port: Lpc17xxPowerPort::hardware(),
            leds: Lpc17xxLedDriver::hardware(),
            watchdog: Lpc17xxWatchdog::hardware(),
            rtc: Lpc17xxRtc::hardware(),
            timer: Lpc17xxTimer::hardware(),
            emac: Lpc17xxEmac::hardware(),
            uart: Lpc17xxUart::hardware(1), // Default GPS UART1
            adc: Lpc17xxAdc::hardware(),
            ssp: Lpc17xxSsp::hardware(0), // Default SSP0
            i2c: Lpc17xxI2c::hardware(0), // Default I2C0
        }
    }
}
