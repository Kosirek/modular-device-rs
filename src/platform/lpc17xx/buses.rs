//! LPC1768 serial bus MMIO adapters: UART, SSP (SPI), chip-select wrapper, and I2C.

use super::regs::{
    I2cBlock, SspBlock, UartBlock, I2C0_BASE, I2C1_BASE, I2C2_BASE, SSP0_BASE, SSP1_BASE,
    UART0_BASE, UART1_BASE, UART2_BASE, UART3_BASE,
};
use crate::hal::{HalError, HalResult, OutputPin};
use core::ptr::{read_volatile, write_volatile};

/// LPC1768 UART serial port adapter (for GPS / NMEA and debugging).
pub struct Lpc17xxUart {
    raw: *mut UartBlock,
}

impl Lpc17xxUart {
    /// Instantiate hardware UART adapter for a specific port (0..3).
    ///
    /// # Safety
    /// Must only be called on target hardware where `port` registers exist.
    pub const unsafe fn hardware(port: u8) -> Self {
        let base = match port {
            0 => UART0_BASE,
            1 => UART1_BASE,
            2 => UART2_BASE,
            _ => UART3_BASE,
        };
        Self {
            raw: base as *mut UartBlock,
        }
    }

    /// Create from raw pointer for testing.
    ///
    /// # Safety
    /// `raw` must point to a valid, aligned [`UartBlock`].
    pub const unsafe fn from_raw(raw: *mut UartBlock) -> Self {
        Self { raw }
    }

    /// Check if a byte is available in the receive buffer (`LSR` bit 0, RDR).
    pub fn has_rx_data(&self) -> bool {
        unsafe { (read_volatile(&(*self.raw).lsr) & 0x01) != 0 }
    }

    /// Read a single byte from the receiver buffer if available.
    pub fn read_byte(&mut self) -> Option<u8> {
        if self.has_rx_data() {
            unsafe { Some((read_volatile(&(*self.raw).rbr_thr_dll) & 0xFF) as u8) }
        } else {
            None
        }
    }

    /// Check if the transmitter holding register is empty (`LSR` bit 5, THRE).
    pub fn is_tx_ready(&self) -> bool {
        unsafe { (read_volatile(&(*self.raw).lsr) & 0x20) != 0 }
    }

    /// Transmit a single byte, busy-waiting until transmitter is ready.
    pub fn write_byte(&mut self, byte: u8) {
        while !self.is_tx_ready() {
            core::hint::spin_loop();
        }
        unsafe {
            write_volatile(&mut (*self.raw).rbr_thr_dll, byte as u32);
        }
    }

    /// Transmit a slice of bytes.
    pub fn write_all(&mut self, data: &[u8]) {
        for &b in data {
            self.write_byte(b);
        }
    }
}

impl crate::hal::UartRead for Lpc17xxUart {
    fn read_byte(&mut self) -> Option<u8> {
        Lpc17xxUart::read_byte(self)
    }
}

/// LPC1768 Synchronous Serial Port adapter (SPI mode for EEPROM, SD card, sensors).
#[derive(Clone, Copy)]
pub struct Lpc17xxSsp {
    raw: *mut SspBlock,
}

impl Lpc17xxSsp {
    /// Point to LPC1768 physical SSP0 or SSP1.
    ///
    /// # Safety
    /// Must only be called on target hardware where `port` (0 or 1) registers exist.
    pub const unsafe fn hardware(port: u8) -> Self {
        let base = match port {
            0 => SSP0_BASE,
            _ => SSP1_BASE,
        };
        Self {
            raw: base as *mut SspBlock,
        }
    }

    /// Create from raw pointer for testing.
    ///
    /// # Safety
    /// `raw` must point to a valid, aligned [`SspBlock`].
    pub const unsafe fn from_raw(raw: *mut SspBlock) -> Self {
        Self { raw }
    }

    /// Transfer a single byte over SPI, returning received byte.
    pub fn transfer_byte(&mut self, byte: u8) -> HalResult<u8> {
        unsafe {
            let mut timeout = 100_000;
            while (read_volatile(&(*self.raw).sr) & (1 << 1)) == 0 {
                timeout -= 1;
                if timeout == 0 {
                    return Err(HalError::Timeout);
                }
            }

            write_volatile(&mut (*self.raw).dr, byte as u32);

            timeout = 100_000;
            while (read_volatile(&(*self.raw).sr) & (1 << 2)) == 0 {
                timeout -= 1;
                if timeout == 0 {
                    return Err(HalError::Timeout);
                }
            }

            let rx = read_volatile(&(*self.raw).dr);
            Ok((rx & 0xFF) as u8)
        }
    }

    /// Full-duplex transfer of a buffer.
    pub fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> HalResult<()> {
        let len = read.len().min(write.len());
        for i in 0..len {
            read[i] = self.transfer_byte(write[i])?;
        }
        Ok(())
    }

    /// Half-duplex write of a slice.
    pub fn write_all(&mut self, data: &[u8]) -> HalResult<()> {
        for &b in data {
            self.transfer_byte(b)?;
        }
        Ok(())
    }
}

impl embedded_hal::spi::ErrorType for Lpc17xxSsp {
    type Error = HalError;
}

impl embedded_hal::spi::SpiDevice for Lpc17xxSsp {
    fn transaction(
        &mut self,
        operations: &mut [embedded_hal::spi::Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        for op in operations {
            match op {
                embedded_hal::spi::Operation::Read(buf) => {
                    for b in buf.iter_mut() {
                        *b = self.transfer_byte(0xFF)?;
                    }
                }
                embedded_hal::spi::Operation::Write(buf) => {
                    self.write_all(buf)?;
                }
                embedded_hal::spi::Operation::Transfer(read, write) => {
                    self.transfer(read, write)?;
                }
                embedded_hal::spi::Operation::TransferInPlace(buf) => {
                    for b in buf.iter_mut() {
                        *b = self.transfer_byte(*b)?;
                    }
                }
                embedded_hal::spi::Operation::DelayNs(_) => {}
            }
        }
        Ok(())
    }
}

/// SPI device wrapper combining an [`SpiDevice`](embedded_hal::spi::SpiDevice) bus controller
/// with an active-low chip-select [`OutputPin`].
pub struct Lpc17xxSpiDevice<S, CS> {
    bus: S,
    cs: CS,
}

impl<S, CS: OutputPin> Lpc17xxSpiDevice<S, CS> {
    /// Wrap `bus` and drive `cs` high (deasserted) initially.
    pub fn new(bus: S, mut cs: CS) -> Self {
        let _ = cs.set_high();
        Self { bus, cs }
    }
}

impl<S: embedded_hal::spi::ErrorType, CS> embedded_hal::spi::ErrorType for Lpc17xxSpiDevice<S, CS> {
    type Error = S::Error;
}

impl<S: embedded_hal::spi::SpiDevice, CS: OutputPin> embedded_hal::spi::SpiDevice
    for Lpc17xxSpiDevice<S, CS>
{
    fn transaction(
        &mut self,
        operations: &mut [embedded_hal::spi::Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        let _ = self.cs.set_low();
        let res = self.bus.transaction(operations);
        let _ = self.cs.set_high();
        res
    }
}

/// LPC1768 I2C Master peripheral adapter (`LPC_I2C0..2`) implementing [`embedded_hal::i2c::I2c`].
#[derive(Clone, Copy)]
pub struct Lpc17xxI2c {
    raw: *mut I2cBlock,
}

impl Lpc17xxI2c {
    /// Assert acknowledge control bit.
    pub const I2C_AA: u32 = 1 << 2;
    /// Serial interrupt status control bit.
    pub const I2C_SI: u32 = 1 << 3;
    /// Stop condition control bit.
    pub const I2C_STO: u32 = 1 << 4;
    /// Start condition control bit.
    pub const I2C_STA: u32 = 1 << 5;
    /// Enable I2C interface control bit.
    pub const I2C_EN: u32 = 1 << 6;

    /// Point to LPC1768 physical `I2C0..2`.
    ///
    /// # Safety
    /// Must only be called on target hardware where `port` (0..=2) exists.
    pub const unsafe fn hardware(port: u8) -> Self {
        let base = match port {
            0 => I2C0_BASE,
            1 => I2C1_BASE,
            _ => I2C2_BASE,
        };
        Self {
            raw: base as *mut I2cBlock,
        }
    }

    /// Create from raw pointer for testing.
    ///
    /// # Safety
    /// `raw` must point to a valid, aligned [`I2cBlock`].
    pub const unsafe fn from_raw(raw: *mut I2cBlock) -> Self {
        Self { raw }
    }

    /// Initialize I2C peripheral clock dividers and enable master controller.
    pub fn init(&mut self, pclk_hz: u32, scl_hz: u32) {
        let scl_hz = scl_hz.max(1);
        let half = (pclk_hz / (2 * scl_hz)).max(4);
        unsafe {
            write_volatile(&mut (*self.raw).conclr, 0x6C);
            write_volatile(&mut (*self.raw).sclh, half);
            write_volatile(&mut (*self.raw).scll, half);
            write_volatile(&mut (*self.raw).conset, Self::I2C_EN);
        }
    }

    fn wait_si(&self) -> HalResult<u32> {
        let mut timeout = 100_000;
        unsafe {
            while (read_volatile(&(*self.raw).conset) & Self::I2C_SI) == 0 {
                timeout -= 1;
                if timeout == 0 {
                    return Err(HalError::Timeout);
                }
            }
            Ok(read_volatile(&(*self.raw).stat) & 0xF8)
        }
    }

    fn send_start(&mut self) -> HalResult<u32> {
        unsafe {
            write_volatile(&mut (*self.raw).conclr, Self::I2C_SI | Self::I2C_STO);
            write_volatile(&mut (*self.raw).conset, Self::I2C_STA | Self::I2C_EN);
            let stat = self.wait_si()?;
            write_volatile(&mut (*self.raw).conclr, Self::I2C_STA);
            if stat != 0x08 && stat != 0x10 {
                return Err(HalError::Bus);
            }
            Ok(stat)
        }
    }

    fn send_stop(&mut self) {
        unsafe {
            write_volatile(&mut (*self.raw).conset, Self::I2C_STO);
            write_volatile(&mut (*self.raw).conclr, Self::I2C_SI);
        }
    }
}

impl embedded_hal::i2c::ErrorType for Lpc17xxI2c {
    type Error = HalError;
}

impl embedded_hal::i2c::I2c for Lpc17xxI2c {
    fn transaction(
        &mut self,
        address: u8,
        operations: &mut [embedded_hal::i2c::Operation<'_>],
    ) -> Result<(), Self::Error> {
        if operations.is_empty() {
            return Ok(());
        }

        let res = (|| -> HalResult<()> {
            for op in operations {
                self.send_start()?;
                match op {
                    embedded_hal::i2c::Operation::Write(bytes) => unsafe {
                        write_volatile(&mut (*self.raw).dat, ((address << 1) & 0xFE) as u32);
                        write_volatile(&mut (*self.raw).conclr, Self::I2C_SI);
                        let stat = self.wait_si()?;
                        if stat != 0x18 {
                            return Err(HalError::Nack);
                        }
                        for &b in bytes.iter() {
                            write_volatile(&mut (*self.raw).dat, b as u32);
                            write_volatile(&mut (*self.raw).conclr, Self::I2C_SI);
                            let dstat = self.wait_si()?;
                            if dstat != 0x28 {
                                return Err(HalError::Nack);
                            }
                        }
                    },
                    embedded_hal::i2c::Operation::Read(buf) => unsafe {
                        write_volatile(&mut (*self.raw).dat, ((address << 1) | 0x01) as u32);
                        write_volatile(&mut (*self.raw).conclr, Self::I2C_SI);
                        let stat = self.wait_si()?;
                        if stat != 0x40 {
                            return Err(HalError::Nack);
                        }
                        let len = buf.len();
                        for (idx, byte_out) in buf.iter_mut().enumerate() {
                            if idx + 1 < len {
                                write_volatile(&mut (*self.raw).conset, Self::I2C_AA);
                            } else {
                                write_volatile(&mut (*self.raw).conclr, Self::I2C_AA);
                            }
                            write_volatile(&mut (*self.raw).conclr, Self::I2C_SI);
                            let dstat = self.wait_si()?;
                            if dstat != 0x50 && dstat != 0x58 {
                                return Err(HalError::Nack);
                            }
                            *byte_out = (read_volatile(&(*self.raw).dat) & 0xFF) as u8;
                        }
                    },
                }
            }
            Ok(())
        })();

        self.send_stop();
        res
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::platform::lpc17xx::gpio::Lpc17xxPin;
    use crate::platform::lpc17xx::regs::{GpioBlock, TimerBlock};
    use crate::platform::lpc17xx::timing::Lpc17xxTimer;

    #[test]
    fn uart_rx_and_tx() {
        let mut block = UartBlock {
            rbr_thr_dll: b'A' as u32,
            ier_dlm: 0,
            iir_fcr: 0,
            lcr: 0,
            mcr: 0,
            lsr: 0x01 | 0x20,
            msr: 0,
            scr: 0,
            acr: 0,
            icr: 0,
            fdr: 0,
            _pad0: 0,
            ter: 0,
        };

        let mut uart = unsafe { Lpc17xxUart::from_raw(&mut block) };
        assert!(uart.has_rx_data());
        assert_eq!(uart.read_byte(), Some(b'A'));

        unsafe {
            write_volatile(&mut block.lsr, 0x20);
        }
        assert!(!uart.has_rx_data());
        assert_eq!(uart.read_byte(), None);

        uart.write_byte(b'Z');
        assert_eq!(block.rbr_thr_dll, b'Z' as u32);
    }

    #[test]
    fn ssp_byte_transfer() {
        let mut block = SspBlock {
            cr0: 0,
            cr1: 0,
            dr: 0,
            sr: (1 << 1) | (1 << 2),
            cpsr: 0,
            imsc: 0,
            ris: 0,
            mis: 0,
            icr: 0,
            dmacr: 0,
        };

        let mut ssp = unsafe { Lpc17xxSsp::from_raw(&mut block) };
        let rx = ssp.transfer_byte(0x5A).unwrap();
        assert_eq!(rx, 0x5A);
        assert_eq!(block.dr, 0x5A);
    }

    #[test]
    fn i2c_init_and_spi_device_cs() {
        use embedded_hal::delay::DelayNs;
        use embedded_hal::i2c::I2c;
        use embedded_hal::spi::SpiDevice;

        let mut i2c_block = I2cBlock {
            conset: 0,
            stat: 0,
            dat: 0,
            adr0: 0,
            sclh: 0,
            scll: 0,
            conclr: 0,
            mmctrl: 0,
            adr1: 0,
            adr2: 0,
            adr3: 0,
            data_buffer: 0,
            mask: [0; 4],
        };
        let mut i2c = unsafe { Lpc17xxI2c::from_raw(&mut i2c_block) };
        i2c.init(24_000_000, 100_000);
        assert_eq!(i2c_block.sclh, 120);
        assert_eq!(i2c_block.conset, Lpc17xxI2c::I2C_EN);
        i2c.transaction(0x19, &mut []).unwrap();

        let mut timer_block = TimerBlock {
            ir: 0,
            tcr: 0,
            tc: 500,
            pr: 0,
            pc: 0,
            mcr: 0,
            mr0: 0,
        };
        let mut timer = unsafe { Lpc17xxTimer::from_raw(&mut timer_block) };
        timer.delay_ns(0);

        let mut ssp_block = SspBlock {
            cr0: 0,
            cr1: 0,
            dr: 0,
            sr: (1 << 1) | (1 << 2),
            cpsr: 0,
            imsc: 0,
            ris: 0,
            mis: 0,
            icr: 0,
            dmacr: 0,
        };
        let mut gpio_block = GpioBlock {
            dir: 0,
            _pad0: [0; 3],
            mask: 0,
            pin: 0,
            set: 0,
            clr: 0,
        };
        let ssp = unsafe { Lpc17xxSsp::from_raw(&mut ssp_block) };
        let cs = unsafe { Lpc17xxPin::from_raw(&mut gpio_block, 16) };
        let mut dev = Lpc17xxSpiDevice::new(ssp, cs);
        let mut buf = [0x9F];
        dev.transfer_in_place(&mut buf).unwrap();
        assert_eq!(gpio_block.clr, 1 << 16);
        assert_eq!(gpio_block.set, 1 << 16);
    }
}
