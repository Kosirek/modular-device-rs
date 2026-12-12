//! Hardware register adapters and PAC layer for LPC1768 (Cortex-M3).
//!
//! Provides zero-cost memory-mapped I/O (MMIO) wrappers implementing
//! the core application traits ([`crate::power::PowerPort`],
//! [`crate::leds::LedDriver`], [`crate::hal::WatchdogFeed`],
//! [`crate::hal::RtcRegisters`], [`crate::hal::MonotonicClock`],
//! [`crate::hal::EthernetDevice`], [`crate::hal::Adc`], and
//! `embedded-hal` bus/pin traits).

/// LPC1768 analog-to-digital converter adapter.
pub mod adc;
/// UART, SPI/SSP, and I2C bus adapters.
pub mod buses;
/// LPC1768 Ethernet MAC adapter.
pub mod emac;
/// GPIO, power-port, and LED adapters.
pub mod gpio;
/// LPC1768 silicon identity and local MAC address generation.
pub mod identity;
/// LPC1768 memory-mapped register layouts and base addresses.
pub mod regs;
/// RTC and timer/Watchdog adapters.
pub mod timing;

pub use adc::*;
pub use buses::*;
pub use emac::*;
pub use gpio::*;
pub use identity::*;
pub use regs::*;
pub use timing::*;

/// Unified LPC1768 peripherals container.
pub struct Lpc17xxPeripherals {
    /// Power-domain GPIO controller.
    pub power_port: Lpc17xxPowerPort,
    /// Status LED GPIO driver.
    pub leds: Lpc17xxLedDriver,
    /// LPC1768 watchdog adapter.
    pub watchdog: Lpc17xxWatchdog,
    /// Real-time clock adapter.
    pub rtc: Lpc17xxRtc,
    /// Timer0 adapter.
    pub timer: Lpc17xxTimer,
    /// Ethernet MAC and DMA adapter.
    pub emac: Lpc17xxEmac,
    /// GPS UART adapter.
    pub uart: Lpc17xxUart,
    /// Analog-to-digital converter adapter.
    pub adc: Lpc17xxAdc,
    /// SSP0 SPI bus adapter.
    pub ssp: Lpc17xxSsp,
    /// I2C0 master adapter.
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
