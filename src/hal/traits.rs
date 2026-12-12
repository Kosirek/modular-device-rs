//! Core HAL traits and error types without `embedded-hal` equivalents.

// Re-export the embedded-hal traits the drivers use, so the rest of the crate
// refers to them through `crate::hal::*` from a single import site.
pub use embedded_hal::delay::DelayNs;
pub use embedded_hal::digital::{InputPin, OutputPin};
pub use embedded_hal::i2c::{I2c, SevenBitAddress};
pub use embedded_hal::spi::{Operation as SpiOperation, SpiDevice};

/// Result alias used by the local traits and by drivers that collapse the
/// (generic) `embedded-hal` bus error into one small concrete type.
pub type HalResult<T> = Result<T, HalError>;

/// Minimal error type for peripheral operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HalError {
    /// A peripheral did not respond / NACKed.
    Nack,
    /// Operation timed out.
    Timeout,
    /// Generic bus fault.
    Bus,
}

impl embedded_hal::spi::Error for HalError {
    fn kind(&self) -> embedded_hal::spi::ErrorKind {
        embedded_hal::spi::ErrorKind::Other
    }
}

impl embedded_hal::i2c::Error for HalError {
    fn kind(&self) -> embedded_hal::i2c::ErrorKind {
        match self {
            HalError::Nack => embedded_hal::i2c::ErrorKind::NoAcknowledge(
                embedded_hal::i2c::NoAcknowledgeSource::Unknown,
            ),
            _ => embedded_hal::i2c::ErrorKind::Other,
        }
    }
}

/// Single-channel ADC read (temperature / supply voltage sensing).
///
/// `embedded-hal` 1.0 has no blocking ADC trait, so this stays local.
#[cfg_attr(test, mockall::automock)]
pub trait Adc {
    /// Start a conversion on `channel` and return the raw 12-bit value.
    fn read_channel(&mut self, channel: u8) -> u16;
}

/// Append-only log sink (a FatFs file in the firmware, an in-memory buffer or
/// SD-card file in tests). No `embedded-hal` equivalent exists.
#[cfg_attr(test, mockall::automock)]
pub trait LogSink {
    /// Append a line of text to the log.
    fn write_line(&mut self, line: &str) -> HalResult<()>;
    /// Flush buffered data to the backing store.
    fn flush(&mut self) -> HalResult<()>;
    /// Check log rotation policy and switch target file if needed.
    fn rotate_if_needed(&mut self, _rtc: Option<crate::rtc::TimeStruct>) -> HalResult<bool> {
        Ok(false)
    }
}

// ---------------------------------------------------------------------------
// Traits without an embedded-hal equivalent — one per subsystem that could not
// be covered by the re-exports above.
// ---------------------------------------------------------------------------

/// Byte-by-byte serial / UART source for the GPS receiver.
///
/// The GPS module feeds raw bytes into [`crate::gps::GpsReceiver`]. On
/// hardware this is backed by the LPC17xx UART0 FIFO; in tests you can mock it
/// to replay arbitrary byte sequences.
///
/// Returns `None` when the FIFO is empty (non-blocking read).
#[cfg_attr(test, mockall::automock)]
pub trait UartRead {
    /// Read one byte from the receive FIFO, or `None` if no data is available.
    fn read_byte(&mut self) -> Option<u8>;
}

/// Monotonic µs tick counter used by the system timer / delay logic.
///
/// [`crate::timer::TimerDelay`] currently accepts any `FnMut() -> u64` closure.
/// This trait is the named equivalent that firmware code and tests can implement
/// explicitly instead of relying on a raw closure.
#[cfg_attr(test, mockall::automock)]
pub trait MonotonicClock {
    /// Return the current tick count in microseconds since boot (wraps at `u64::MAX`).
    fn now_us(&mut self) -> u64;
}

/// Access to the LPC17xx Real-Time Clock consolidated-time registers.
///
/// The three hardware registers (`CTIME0`, `CTIME1`, `CTIME2`) are decoded by
/// [`crate::rtc::TimeStruct::from_ctime`]. Abstracting the register read here
/// keeps `rtc.rs` a pure decoder and lets you mock the hardware in tests.
#[cfg_attr(test, mockall::automock)]
pub trait RtcRegisters {
    /// Read `(CTIME0, CTIME1, CTIME2)` as a tuple of raw 32-bit words.
    fn read_ctime(&mut self) -> (u32, u32, u32);
    /// Write calendar/clock fields to the RTC peripheral registers (e.g. after SNTP sync).
    fn write_time(&mut self, _time: crate::rtc::TimeStruct) {}
}

/// Hardware watchdog feeder.
///
/// The LPC17xx watchdog requires writing `0xAA` then `0x55` to the `WDFEED`
/// register to restart the timer. [`crate::watchdog::Watchdog`] currently
/// accepts any `FnMut(u8)` closure; this trait is the named equivalent for code
/// that prefers explicit trait bounds over anonymous closures.
#[cfg_attr(test, mockall::automock)]
pub trait WatchdogFeed {
    /// Write one byte of the feed sequence to the watchdog peripheral.
    ///
    /// Must be called first with [`crate::watchdog::WDT_FEED_1`] (`0xAA`) and
    /// immediately after with [`crate::watchdog::WDT_FEED_2`] (`0x55`).
    fn write_byte(&mut self, byte: u8);
}

/// Physical Ethernet MAC frame transceiver.
///
/// Backed on hardware by the LPC1768 EMAC peripheral (DMA descriptor rings).
#[cfg_attr(test, mockall::automock)]
pub trait EthernetDevice {
    /// Transmit a raw Ethernet frame onto the wire.
    fn transmit(&mut self, packet: &[u8]) -> HalResult<()>;
    /// Receive a raw Ethernet frame into `buffer`, returning the number of bytes read.
    /// Returns `Ok(None)` if no frame is currently available in the receive ring.
    fn receive(&mut self, buffer: &mut [u8]) -> HalResult<Option<usize>>;
}

/// Hardware interface for reading the MS5534 barometric pressure sensor.
///
/// On hardware, this handles the 3-wire synchronous protocol to read factory calibration
/// words and start/read 16-bit ADC conversions for pressure and temperature.
#[cfg_attr(test, mockall::automock)]
pub trait PressureSensorDevice {
    /// Read factory calibration parameters from the sensor.
    fn read_calibration(&mut self) -> HalResult<crate::pressure::PressureCalibration>;
    /// Start a conversion and read the raw 16-bit ADC conversion result.
    fn read_raw_conversion(&mut self, step: crate::pressure::PressureStep) -> HalResult<u16>;
}
