//! Hardware register adapters and PAC layer for LPC1768 (Cortex-M3).
//!
//! Provides zero-cost memory-mapped I/O (MMIO) wrappers implementing
//! the core application traits ([`PowerPort`], [`LedDriver`], [`WatchdogFeed`],
//! [`RtcRegisters`], [`MonotonicClock`], [`EthernetDevice`], and [`InputPin`]/[`OutputPin`]).
//!
//! On target hardware, peripherals reside at fixed addresses in the LPC1768 memory map:
//! * `GPIO0..GPIO4`: `0x2009_C000` .. `0x2009_C080`
//! * `RTC`: `0x4002_4000`
//! * `TIMER0`: `0x4000_4000`
//! * `WDT`: `0x4000_0000`
//! * `EMAC`: `0x5000_0000`

use crate::hal::{
    EthernetDevice, HalError, HalResult, InputPin, MonotonicClock, OutputPin, RtcRegisters,
    WatchdogFeed,
};
use crate::leds::{Led, LedDriver};
use crate::power::PowerPort;
use crate::rtc::TimeStruct;
use core::ptr::{read_volatile, write_volatile};

// ---------------------------------------------------------------------------
// Hardware Peripheral MMIO Base Addresses (LPC1768 User Manual UM10360)
// ---------------------------------------------------------------------------

pub const GPIO0_BASE: usize = 0x2009_C000;
pub const GPIO1_BASE: usize = 0x2009_C020;
pub const GPIO2_BASE: usize = 0x2009_C040;
pub const GPIO3_BASE: usize = 0x2009_C060;
pub const GPIO4_BASE: usize = 0x2009_C080;

pub const RTC_BASE: usize = 0x4002_4000;
pub const TIMER0_BASE: usize = 0x4000_4000;
pub const WDT_BASE: usize = 0x4000_0000;
pub const EMAC_BASE: usize = 0x5000_0000;

pub const UART0_BASE: usize = 0x4000_C000;
pub const UART1_BASE: usize = 0x4001_0000;
pub const UART2_BASE: usize = 0x4009_8000;
pub const UART3_BASE: usize = 0x4009_C000;

pub const ADC_BASE: usize = 0x4003_4000;

pub const SSP0_BASE: usize = 0x4008_8000;
pub const SSP1_BASE: usize = 0x4003_0000;

pub const I2C0_BASE: usize = 0x4001_C000;
pub const I2C1_BASE: usize = 0x4005_C000;
pub const I2C2_BASE: usize = 0x400A_0000;

// ---------------------------------------------------------------------------
// Hardware Register Block Layouts
// ---------------------------------------------------------------------------

/// LPC1768 Fast GPIO register block (`LPC_GPIO0..4`).
#[repr(C)]
pub struct GpioBlock {
    /// Direction: 0 = input, 1 = output.
    pub dir: u32,
    _pad0: [u32; 3],
    /// Mask: 0 = pin read/write allowed, 1 = masked.
    pub mask: u32,
    /// Current pin level (read) or written value.
    pub pin: u32,
    /// Fast pin set: write 1 to drive pin high.
    pub set: u32,
    /// Fast pin clear: write 1 to drive pin low.
    pub clr: u32,
}

/// LPC1768 Real-Time Clock register block (`LPC_RTC`).
#[repr(C)]
pub struct RtcBlock {
    pub ilr: u32,
    _pad0: u32,
    pub ccr: u32,
    pub ciir: u32,
    pub amr: u32,
    /// Consolidated Time 0: `[30:24]=DOW, [20:16]=HOUR, [13:8]=MIN, [5:0]=SEC`.
    pub ctime0: u32,
    /// Consolidated Time 1: `[27:16]=YEAR, [11:8]=MONTH, [4:0]=DOM`.
    pub ctime1: u32,
    /// Consolidated Time 2: `[11:0]=DOY`.
    pub ctime2: u32,
    pub sec: u32,
    pub min: u32,
    pub hour: u32,
    pub dom: u32,
    pub dow: u32,
    pub doy: u32,
    pub month: u32,
    pub year: u32,
}

/// LPC1768 Timer register block (`LPC_TIM0`).
#[repr(C)]
pub struct TimerBlock {
    pub ir: u32,
    pub tcr: u32,
    /// Timer Counter: current timer value in ticks.
    pub tc: u32,
    pub pr: u32,
    pub pc: u32,
    pub mcr: u32,
    pub mr0: u32,
}

/// LPC1768 Watchdog register block (`LPC_WDT`).
#[repr(C)]
pub struct WatchdogBlock {
    pub mod_: u32,
    pub tc: u32,
    /// Feed register: write 0xAA then 0x55 to restart.
    pub feed: u32,
    pub tv: u32,
}

/// LPC1768 Ethernet MAC register block (`LPC_EMAC`).
#[repr(C)]
pub struct EmacBlock {
    pub mac1: u32,
    pub mac2: u32,
    pub ipgt: u32,
    pub ipgr: u32,
    pub clrt: u32,
    pub maxf: u32,
    pub supp: u32,
    pub test: u32,
    pub mcfg: u32,
    pub mcmd: u32,
    pub madr: u32,
    pub mwtd: u32,
    pub mrdd: u32,
    pub mind: u32,
    _pad0: [u32; 2],
    pub command: u32,
    pub status: u32,
    pub rx_descriptor: u32,
    pub rx_status: u32,
    pub rx_descriptor_number: u32,
    pub rx_produce_index: u32,
    pub rx_consume_index: u32,
    pub tx_descriptor: u32,
    pub tx_status: u32,
    pub tx_descriptor_number: u32,
    pub tx_produce_index: u32,
    pub tx_consume_index: u32,
}

/// LPC1768 UART register block (`LPC_UART0..3`).
#[repr(C)]
pub struct UartBlock {
    /// RBR (read), THR (write), DLL (when DLAB=1).
    pub rbr_thr_dll: u32,
    /// IER (when DLAB=0), DLM (when DLAB=1).
    pub ier_dlm: u32,
    /// IIR (read), FCR (write).
    pub iir_fcr: u32,
    /// Line Control Register.
    pub lcr: u32,
    /// Modem Control Register.
    pub mcr: u32,
    /// Line Status Register.
    pub lsr: u32,
    /// Modem Status Register.
    pub msr: u32,
    /// Scratch Pad Register.
    pub scr: u32,
    /// Auto-baud Control Register.
    pub acr: u32,
    /// IrDA Control Register.
    pub icr: u32,
    /// Fractional Divider Register.
    pub fdr: u32,
    _pad0: u32,
    /// Transmit Enable Register.
    pub ter: u32,
}

/// LPC1768 Analog-to-Digital Converter register block (`LPC_ADC`).
#[repr(C)]
pub struct AdcBlock {
    /// A/D Control Register.
    pub cr: u32,
    /// A/D Global Data Register.
    pub gdr: u32,
    _pad0: u32,
    /// A/D Interrupt Enable Register.
    pub inten: u32,
    /// A/D Channel Data Registers 0..7.
    pub dr: [u32; 8],
    /// A/D Status Register.
    pub stat: u32,
    /// A/D Trim Register.
    pub trim: u32,
}

/// LPC1768 Synchronous Serial Port register block (`LPC_SSP0..1`).
#[repr(C)]
pub struct SspBlock {
    /// Control Register 0.
    pub cr0: u32,
    /// Control Register 1.
    pub cr1: u32,
    /// Data Register (Rx/Tx FIFO).
    pub dr: u32,
    /// Status Register.
    pub sr: u32,
    /// Clock Prescale Register.
    pub cpsr: u32,
    /// Interrupt Mask Set/Clear Register.
    pub imsc: u32,
    /// Raw Interrupt Status Register.
    pub ris: u32,
    /// Masked Interrupt Status Register.
    pub mis: u32,
    /// Interrupt Clear Register.
    pub icr: u32,
    /// DMA Control Register.
    pub dmacr: u32,
}

/// LPC1768 I2C Controller register block (`LPC_I2C0..2`).
#[repr(C)]
pub struct I2cBlock {
    /// I2C Control Set Register (`CONSET`: bit 6=I2EN, 5=STA, 4=STO, 3=SI, 2=AA).
    pub conset: u32,
    /// I2C Status Register (`STAT`).
    pub stat: u32,
    /// I2C Data Register (`DAT`).
    pub dat: u32,
    /// I2C Slave Address Register 0.
    pub adr0: u32,
    /// SCH Duty Cycle Register High Half Word.
    pub sclh: u32,
    /// SCL Duty Cycle Register Low Half Word.
    pub scll: u32,
    /// I2C Control Clear Register (`CONCLR`).
    pub conclr: u32,
    /// Monitor mode control register.
    pub mmctrl: u32,
    /// I2C Slave Address Registers 1..3.
    pub adr1: u32,
    pub adr2: u32,
    pub adr3: u32,
    /// Data buffer register.
    pub data_buffer: u32,
    /// I2C Slave Address Mask Registers 0..3.
    pub mask: [u32; 4],
}

// ---------------------------------------------------------------------------
// Hardware Adapters
// ---------------------------------------------------------------------------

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
            // Ensure bits 0..7 are configured as outputs
            let dir = read_volatile(&(*self.raw).dir);
            write_volatile(&mut (*self.raw).dir, dir | 0xFF);

            // Drive pins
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
            // Port 3 pins 25, 26
            let d3 = read_volatile(&(*self.gpio3).dir);
            write_volatile(&mut (*self.gpio3).dir, d3 | (1 << 25) | (1 << 26));

            // Port 4 pins 28, 29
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

/// Watchdog feeder adapter implementing [`WatchdogFeed`].
#[derive(Clone, Copy)]
pub struct Lpc17xxWatchdog {
    raw: *mut WatchdogBlock,
}

impl Lpc17xxWatchdog {
    /// Point to LPC1768 physical `WDT_BASE`.
    ///
    /// # Safety
    /// Must only be called on target hardware where `WDT_BASE` exists.
    pub const unsafe fn hardware() -> Self {
        Self {
            raw: WDT_BASE as *mut WatchdogBlock,
        }
    }

    /// Create from raw pointer for testing.
    ///
    /// # Safety
    /// `raw` must point to a valid, aligned [`WatchdogBlock`].
    pub const unsafe fn from_raw(raw: *mut WatchdogBlock) -> Self {
        Self { raw }
    }
}

impl WatchdogFeed for Lpc17xxWatchdog {
    fn write_byte(&mut self, byte: u8) {
        unsafe {
            write_volatile(&mut (*self.raw).feed, byte as u32);
        }
    }
}

/// Real-Time Clock adapter implementing [`RtcRegisters`].
#[derive(Clone, Copy)]
pub struct Lpc17xxRtc {
    raw: *mut RtcBlock,
}

impl Lpc17xxRtc {
    /// Point to LPC1768 physical `RTC_BASE`.
    ///
    /// # Safety
    /// Must only be called on target hardware where `RTC_BASE` exists.
    pub const unsafe fn hardware() -> Self {
        Self {
            raw: RTC_BASE as *mut RtcBlock,
        }
    }

    /// Create from raw pointer for testing.
    ///
    /// # Safety
    /// `raw` must point to a valid, aligned [`RtcBlock`].
    pub const unsafe fn from_raw(raw: *mut RtcBlock) -> Self {
        Self { raw }
    }

    /// Read and decode current real-time clock structure without requiring mutable access.
    pub fn peek_time(&self) -> TimeStruct {
        unsafe {
            let c0 = read_volatile(&(*self.raw).ctime0);
            let c1 = read_volatile(&(*self.raw).ctime1);
            let c2 = read_volatile(&(*self.raw).ctime2);
            TimeStruct::from_ctime(c0, c1, c2)
        }
    }

    /// Read and decode current real-time clock structure.
    pub fn current_time(&mut self) -> TimeStruct {
        self.peek_time()
    }

    /// Program the hardware RTC counters from `time`, halting/resetting the prescaler cleanly.
    pub fn set_time(&mut self, time: &TimeStruct) {
        unsafe {
            // Halt clock counter and reset internal Clock Tick Counter (CTCRST = bit 1)
            write_volatile(&mut (*self.raw).ccr, 0x02);
            write_volatile(&mut (*self.raw).sec, time.second as u32);
            write_volatile(&mut (*self.raw).min, time.minute as u32);
            write_volatile(&mut (*self.raw).hour, time.hour as u32);
            write_volatile(&mut (*self.raw).dom, time.day_of_month as u32);
            write_volatile(&mut (*self.raw).dow, time.day_of_week as u32);
            write_volatile(&mut (*self.raw).doy, time.day_of_year as u32);
            write_volatile(&mut (*self.raw).month, time.month as u32);
            write_volatile(&mut (*self.raw).year, time.year as u32);
            // Release reset and enable clock (CLKEN = bit 0)
            write_volatile(&mut (*self.raw).ccr, 0x01);
        }
    }
}

impl RtcRegisters for Lpc17xxRtc {
    fn read_ctime(&mut self) -> (u32, u32, u32) {
        unsafe {
            let c0 = read_volatile(&(*self.raw).ctime0);
            let c1 = read_volatile(&(*self.raw).ctime1);
            let c2 = read_volatile(&(*self.raw).ctime2);
            (c0, c1, c2)
        }
    }

    fn write_time(&mut self, time: TimeStruct) {
        self.set_time(&time);
    }
}

/// System Timer adapter implementing [`MonotonicClock`].
#[derive(Clone, Copy)]
pub struct Lpc17xxTimer {
    raw: *mut TimerBlock,
}

impl Lpc17xxTimer {
    /// Point to LPC1768 physical `TIMER0_BASE`.
    ///
    /// # Safety
    /// Must only be called on target hardware where `TIMER0_BASE` exists.
    pub const unsafe fn hardware() -> Self {
        Self {
            raw: TIMER0_BASE as *mut TimerBlock,
        }
    }

    /// Create from raw pointer for testing.
    ///
    /// # Safety
    /// `raw` must point to a valid, aligned [`TimerBlock`].
    pub const unsafe fn from_raw(raw: *mut TimerBlock) -> Self {
        Self { raw }
    }
}

impl MonotonicClock for Lpc17xxTimer {
    fn now_us(&mut self) -> u64 {
        unsafe { read_volatile(&(*self.raw).tc) as u64 }
    }
}

impl embedded_hal::delay::DelayNs for Lpc17xxTimer {
    fn delay_ns(&mut self, ns: u32) {
        if ns == 0 {
            return;
        }
        let us = (ns as u64).div_ceil(1000);
        let start = self.now_us();
        while self.now_us().wrapping_sub(start) < us {
            core::hint::spin_loop();
        }
    }
}

/// LPC1768 EMAC DMA frame descriptor entry (`RX` / `TX`).
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct EmacDescriptor {
    /// Physical pointer to frame data buffer in AHB SRAM.
    pub packet: u32,
    /// Control word (`[10:0]=SIZE-1`, TX flags: `INT` bit 31, `LAST` bit 30, `CRC` bit 29, `PAD` bit 28).
    pub control: u32,
}

/// LPC1768 EMAC RX DMA status word entry.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct EmacRxStatus {
    /// Status flags + received size (`[10:0]=RxSize-1`).
    pub info: u32,
    pub hash_crc: u32,
}

/// LPC1768 EMAC TX DMA status word entry.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct EmacTxStatus {
    pub info: u32,
}

/// Descriptor pointers and ring sizes attached to [`Lpc17xxEmac`] for hardware DMA transfers.
#[derive(Debug, Clone, Copy)]
pub struct EmacDmaRings {
    pub rx_descriptors: *mut EmacDescriptor,
    pub rx_statuses: *mut EmacRxStatus,
    pub rx_count: usize,
    /// Optional contiguous RX buffer pool base (avoids `u32` pointer truncation on 64-bit host tests).
    pub rx_pool: *mut u8,
    pub rx_buf_stride: usize,
    pub tx_descriptors: *mut EmacDescriptor,
    pub tx_statuses: *mut EmacTxStatus,
    pub tx_count: usize,
    /// Optional contiguous TX buffer pool base (avoids `u32` pointer truncation on 64-bit host tests).
    pub tx_pool: *mut u8,
    pub tx_buf_stride: usize,
}

/// EMAC Ethernet transceiver implementing [`EthernetDevice`].
pub struct Lpc17xxEmac {
    raw: *mut EmacBlock,
    tx_buf: [u8; 1536],
    rx_buf: [u8; 1536],
    rx_len: usize,
    dma: Option<EmacDmaRings>,
}

impl Lpc17xxEmac {
    /// Point to LPC1768 physical `EMAC_BASE`.
    ///
    /// # Safety
    /// Must only be called on target hardware where `EMAC_BASE` exists.
    pub const unsafe fn hardware() -> Self {
        Self {
            raw: EMAC_BASE as *mut EmacBlock,
            tx_buf: [0; 1536],
            rx_buf: [0; 1536],
            rx_len: 0,
            dma: None,
        }
    }

    /// Create from raw pointer for testing.
    ///
    /// # Safety
    /// `raw` must point to a valid, aligned [`EmacBlock`].
    pub const unsafe fn from_raw(raw: *mut EmacBlock) -> Self {
        Self {
            raw,
            tx_buf: [0; 1536],
            rx_buf: [0; 1536],
            rx_len: 0,
            dma: None,
        }
    }

    /// Initialize EMAC hardware DMA descriptor rings in AHB SRAM.
    ///
    /// # Safety
    /// All pointers inside `rings` must point to valid DMA-accessible memory
    /// living for the lifetime of the [`Lpc17xxEmac`] instance, with each
    /// descriptor's `.packet` pointing to at least a 1536-byte buffer.
    pub unsafe fn init_dma_rings(&mut self, rings: EmacDmaRings) {
        if rings.rx_count == 0 || rings.tx_count == 0 {
            return;
        }
        write_volatile(&mut (*self.raw).rx_descriptor, rings.rx_descriptors as u32);
        write_volatile(&mut (*self.raw).rx_status, rings.rx_statuses as u32);
        write_volatile(
            &mut (*self.raw).rx_descriptor_number,
            (rings.rx_count - 1) as u32,
        );
        write_volatile(&mut (*self.raw).rx_consume_index, 0);

        write_volatile(&mut (*self.raw).tx_descriptor, rings.tx_descriptors as u32);
        write_volatile(&mut (*self.raw).tx_status, rings.tx_statuses as u32);
        write_volatile(
            &mut (*self.raw).tx_descriptor_number,
            (rings.tx_count - 1) as u32,
        );
        write_volatile(&mut (*self.raw).tx_produce_index, 0);
        self.dma = Some(rings);
    }

    /// Access raw transmit buffer (for tests/driver setup).
    pub fn tx_buffer(&self) -> &[u8] {
        &self.tx_buf
    }

    /// Inject an incoming frame into the internal receive buffer (for tests).
    pub fn inject_rx_frame(&mut self, frame: &[u8]) {
        let len = frame.len().min(self.rx_buf.len());
        self.rx_buf[..len].copy_from_slice(&frame[..len]);
        self.rx_len = len;
    }
}

impl EthernetDevice for Lpc17xxEmac {
    fn transmit(&mut self, packet: &[u8]) -> HalResult<()> {
        if packet.is_empty() || packet.len() > self.tx_buf.len() {
            return Err(HalError::Bus);
        }
        unsafe {
            if let Some(rings) = self.dma {
                let prod = (read_volatile(&(*self.raw).tx_produce_index) as usize) % rings.tx_count;
                let desc = &mut *rings.tx_descriptors.add(prod);
                let dst_ptr = if !rings.tx_pool.is_null() && rings.tx_buf_stride > 0 {
                    if packet.len() > rings.tx_buf_stride {
                        return Err(HalError::Bus);
                    }
                    rings.tx_pool.add(prod * rings.tx_buf_stride)
                } else {
                    desc.packet as usize as *mut u8
                };
                if !dst_ptr.is_null() {
                    let dst = core::slice::from_raw_parts_mut(dst_ptr, packet.len());
                    dst.copy_from_slice(packet);
                }
                // SIZE - 1 | LAST (bit 30) | INT (bit 31) | PAD (bit 28) | CRC (bit 29)
                desc.control = ((packet.len() as u32 - 1) & 0x7FF) | 0xF000_0000;
                let next_prod = (prod + 1) % rings.tx_count;
                write_volatile(&mut (*self.raw).tx_produce_index, next_prod as u32);
                return Ok(());
            }

            self.tx_buf[..packet.len()].copy_from_slice(packet);
            // Signal produce index update to hardware DMA
            let prod = read_volatile(&(*self.raw).tx_produce_index);
            write_volatile(&mut (*self.raw).tx_produce_index, prod.wrapping_add(1));
        }
        Ok(())
    }

    fn receive(&mut self, buffer: &mut [u8]) -> HalResult<Option<usize>> {
        unsafe {
            if let Some(rings) = self.dma {
                let prod = (read_volatile(&(*self.raw).rx_produce_index) as usize) % rings.rx_count;
                let cons = (read_volatile(&(*self.raw).rx_consume_index) as usize) % rings.rx_count;
                if prod == cons {
                    return Ok(None);
                }
                let status = read_volatile(rings.rx_statuses.add(cons));
                let frame_len = ((status.info & 0x7FF) as usize) + 1;
                let desc = *rings.rx_descriptors.add(cons);
                let src_ptr = if !rings.rx_pool.is_null() && rings.rx_buf_stride > 0 {
                    rings.rx_pool.add(cons * rings.rx_buf_stride) as *const u8
                } else {
                    desc.packet as usize as *const u8
                };
                let copy_len = frame_len.min(buffer.len());
                if !src_ptr.is_null() && copy_len > 0 {
                    let src = core::slice::from_raw_parts(src_ptr, copy_len);
                    buffer[..copy_len].copy_from_slice(src);
                }
                let next_cons = (cons + 1) % rings.rx_count;
                write_volatile(&mut (*self.raw).rx_consume_index, next_cons as u32);
                return Ok(Some(copy_len));
            }
        }

        if self.rx_len > 0 {
            let len = self.rx_len.min(buffer.len());
            buffer[..len].copy_from_slice(&self.rx_buf[..len]);
            self.rx_len = 0;
            unsafe {
                let cons = read_volatile(&(*self.raw).rx_consume_index);
                write_volatile(&mut (*self.raw).rx_consume_index, cons.wrapping_add(1));
            }
            Ok(Some(len))
        } else {
            Ok(None)
        }
    }
}

impl crate::phy::MiiBus for Lpc17xxEmac {
    fn read_phy(&mut self, phy_addr: u8, reg_addr: u8) -> HalResult<u16> {
        unsafe {
            write_volatile(
                &mut (*self.raw).madr,
                ((phy_addr as u32 & 0x1F) << 8) | (reg_addr as u32 & 0x1F),
            );
            write_volatile(&mut (*self.raw).mcmd, 1);

            let mut timeout = 100_000;
            while (read_volatile(&(*self.raw).mind) & 1) != 0 {
                timeout -= 1;
                if timeout == 0 {
                    write_volatile(&mut (*self.raw).mcmd, 0);
                    return Err(HalError::Timeout);
                }
            }

            write_volatile(&mut (*self.raw).mcmd, 0);
            let val = read_volatile(&(*self.raw).mrdd);
            Ok((val & 0xFFFF) as u16)
        }
    }

    fn write_phy(&mut self, phy_addr: u8, reg_addr: u8, value: u16) -> HalResult<()> {
        unsafe {
            write_volatile(
                &mut (*self.raw).madr,
                ((phy_addr as u32 & 0x1F) << 8) | (reg_addr as u32 & 0x1F),
            );
            write_volatile(&mut (*self.raw).mwtd, value as u32);

            let mut timeout = 100_000;
            while (read_volatile(&(*self.raw).mind) & 1) != 0 {
                timeout -= 1;
                if timeout == 0 {
                    return Err(HalError::Timeout);
                }
            }
            Ok(())
        }
    }
}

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

/// SPI device wrapper combining an [`SpiDevice`] bus controller with an active-low chip-select [`OutputPin`].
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
    const I2C_AA: u32 = 1 << 2;
    const I2C_SI: u32 = 1 << 3;
    const I2C_STO: u32 = 1 << 4;
    const I2C_STA: u32 = 1 << 5;
    const I2C_EN: u32 = 1 << 6;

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

// ---------------------------------------------------------------------------
// Unit Tests (using simulated MMIO blocks)
// ---------------------------------------------------------------------------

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

    #[test]
    fn watchdog_feed_sequence() {
        let mut block = WatchdogBlock {
            mod_: 0,
            tc: 0,
            feed: 0,
            tv: 0,
        };

        let mut wdt = unsafe { Lpc17xxWatchdog::from_raw(&mut block) };
        wdt.write_byte(0xAA);
        assert_eq!(block.feed, 0xAA);
        wdt.write_byte(0x55);
        assert_eq!(block.feed, 0x55);
    }

    #[test]
    fn rtc_ctime_read_and_decode() {
        let mut block = RtcBlock {
            ilr: 0,
            _pad0: 0,
            ccr: 0,
            ciir: 0,
            amr: 0,
            ctime0: (6 << 24) | (14 << 16) | (30 << 8) | 15,
            ctime1: (2024 << 16) | (11 << 8) | 7,
            ctime2: 312,
            sec: 0,
            min: 0,
            hour: 0,
            dom: 0,
            dow: 0,
            doy: 0,
            month: 0,
            year: 0,
        };

        let mut rtc = unsafe { Lpc17xxRtc::from_raw(&mut block) };
        let (c0, c1, c2) = rtc.read_ctime();
        assert_eq!(c0, (6 << 24) | (14 << 16) | (30 << 8) | 15);
        assert_eq!(c1, (2024 << 16) | (11 << 8) | 7);
        assert_eq!(c2, 312);

        let t = rtc.current_time();
        assert_eq!(t.year, 2024);
        assert_eq!(t.month, 11);
        assert_eq!(t.day_of_month, 7);
        assert_eq!(t.hour, 14);
        assert_eq!(t.minute, 30);
        assert_eq!(t.second, 15);

        let new_time = TimeStruct {
            year: 2026,
            month: 12,
            day_of_month: 3,
            day_of_week: 4,
            day_of_year: 337,
            hour: 18,
            minute: 15,
            second: 42,
        };
        rtc.set_time(&new_time);
        assert_eq!(block.year, 2026);
        assert_eq!(block.month, 12);
        assert_eq!(block.dom, 3);
        assert_eq!(block.dow, 4);
        assert_eq!(block.doy, 337);
        assert_eq!(block.hour, 18);
        assert_eq!(block.min, 15);
        assert_eq!(block.sec, 42);
        assert_eq!(block.ccr, 0x01);
    }

    #[test]
    fn timer_counter_read() {
        let mut block = TimerBlock {
            ir: 0,
            tcr: 0,
            tc: 1234567,
            pr: 0,
            pc: 0,
            mcr: 0,
            mr0: 0,
        };

        let mut timer = unsafe { Lpc17xxTimer::from_raw(&mut block) };
        assert_eq!(timer.now_us(), 1234567);
    }

    #[test]
    fn emac_transmit_and_receive() {
        let mut block = EmacBlock {
            mac1: 0,
            mac2: 0,
            ipgt: 0,
            ipgr: 0,
            clrt: 0,
            maxf: 0,
            supp: 0,
            test: 0,
            mcfg: 0,
            mcmd: 0,
            madr: 0,
            mwtd: 0,
            mrdd: 0,
            mind: 0,
            _pad0: [0; 2],
            command: 0,
            status: 0,
            rx_descriptor: 0,
            rx_status: 0,
            rx_descriptor_number: 0,
            rx_produce_index: 0,
            rx_consume_index: 0,
            tx_descriptor: 0,
            tx_status: 0,
            tx_descriptor_number: 0,
            tx_produce_index: 0,
            tx_consume_index: 0,
        };

        let mut emac = unsafe { Lpc17xxEmac::from_raw(&mut block) };
        emac.transmit(b"HELLO PACKET").unwrap();
        assert_eq!(&emac.tx_buffer()[..12], b"HELLO PACKET");
        assert_eq!(block.tx_produce_index, 1);

        emac.inject_rx_frame(b"INCOMING PACKET");
        let mut buf = [0u8; 64];
        let len = emac.receive(&mut buf).unwrap().unwrap();
        assert_eq!(&buf[..len], b"INCOMING PACKET");
        assert_eq!(block.rx_consume_index, 1);

        assert_eq!(emac.receive(&mut buf).unwrap(), None);
    }

    #[test]
    fn emac_mii_read_and_write() {
        use crate::phy::MiiBus;

        let mut block = EmacBlock {
            mac1: 0,
            mac2: 0,
            ipgt: 0,
            ipgr: 0,
            clrt: 0,
            maxf: 0,
            supp: 0,
            test: 0,
            mcfg: 0,
            mcmd: 0,
            madr: 0,
            mwtd: 0,
            mrdd: 0x5C90,
            mind: 0, // Not busy
            _pad0: [0; 2],
            command: 0,
            status: 0,
            rx_descriptor: 0,
            rx_status: 0,
            rx_descriptor_number: 0,
            rx_produce_index: 0,
            rx_consume_index: 0,
            tx_descriptor: 0,
            tx_status: 0,
            tx_descriptor_number: 0,
            tx_produce_index: 0,
            tx_consume_index: 0,
        };

        let mut emac = unsafe { Lpc17xxEmac::from_raw(&mut block) };

        // Test read
        let val = emac.read_phy(1, 0x03).unwrap();
        assert_eq!(val, 0x5C90);
        assert_eq!(block.madr, (1 << 8) | 0x03);
        assert_eq!(block.mcmd, 0); // read cleared

        // Test write
        emac.write_phy(1, 0x00, 0x1200).unwrap();
        assert_eq!(block.madr, 1 << 8);
        assert_eq!(block.mwtd, 0x1200);
    }

    #[test]
    fn uart_rx_and_tx() {
        let mut block = UartBlock {
            rbr_thr_dll: b'A' as u32,
            ier_dlm: 0,
            iir_fcr: 0,
            lcr: 0,
            mcr: 0,
            lsr: 0x01 | 0x20, // RDR (bit 0) and THRE (bit 5)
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
            write_volatile(&mut block.lsr, 0x20); // No RX data, but TX ready
        }
        assert!(!uart.has_rx_data());
        assert_eq!(uart.read_byte(), None);

        uart.write_byte(b'Z');
        assert_eq!(block.rbr_thr_dll, b'Z' as u32);
    }

    #[test]
    fn adc_conversion_read() {
        use crate::hal::Adc;

        let mut block = AdcBlock {
            cr: 0,
            gdr: 0,
            _pad0: 0,
            inten: 0,
            dr: [
                (1 << 31) | (2048 << 4), // Channel 0: DONE=1, RESULT=2048
                (1 << 31) | (1000 << 4), // Channel 1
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
        assert_eq!(block.cr & (1 << 21), 1 << 21); // PDN set

        let val = adc.read_channel(0);
        assert_eq!(val, 2048);

        let val1 = adc.read_channel(1);
        assert_eq!(val1, 1000);
    }

    #[test]
    fn ssp_byte_transfer() {
        let mut block = SspBlock {
            cr0: 0,
            cr1: 0,
            dr: 0,
            sr: (1 << 1) | (1 << 2), // TNF (bit 1) and RNE (bit 2)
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
    fn emac_dma_ring_transmit_and_receive() {
        let mut block = EmacBlock {
            mac1: 0,
            mac2: 0,
            ipgt: 0,
            ipgr: 0,
            clrt: 0,
            maxf: 0,
            supp: 0,
            test: 0,
            mcfg: 0,
            mcmd: 0,
            madr: 0,
            mwtd: 0,
            mrdd: 0,
            mind: 0,
            _pad0: [0; 2],
            command: 0,
            status: 0,
            rx_descriptor: 0,
            rx_status: 0,
            rx_descriptor_number: 0,
            rx_produce_index: 0,
            rx_consume_index: 0,
            tx_descriptor: 0,
            tx_status: 0,
            tx_descriptor_number: 0,
            tx_produce_index: 0,
            tx_consume_index: 0,
        };

        let mut tx_bufs = [[0u8; 64]; 2];
        let mut rx_bufs = [[0u8; 64]; 2];
        let mut tx_descs = [
            EmacDescriptor {
                packet: tx_bufs[0].as_mut_ptr() as u32,
                control: 0,
            },
            EmacDescriptor {
                packet: tx_bufs[1].as_mut_ptr() as u32,
                control: 0,
            },
        ];
        let mut rx_descs = [
            EmacDescriptor {
                packet: rx_bufs[0].as_mut_ptr() as u32,
                control: 63,
            },
            EmacDescriptor {
                packet: rx_bufs[1].as_mut_ptr() as u32,
                control: 63,
            },
        ];
        let mut tx_stats = [EmacTxStatus::default(); 2];
        let mut rx_stats = [EmacRxStatus::default(); 2];

        let mut emac = unsafe { Lpc17xxEmac::from_raw(&mut block) };
        unsafe {
            emac.init_dma_rings(EmacDmaRings {
                rx_descriptors: rx_descs.as_mut_ptr(),
                rx_statuses: rx_stats.as_mut_ptr(),
                rx_count: 2,
                rx_pool: rx_bufs.as_mut_ptr() as *mut u8,
                rx_buf_stride: 64,
                tx_descriptors: tx_descs.as_mut_ptr(),
                tx_statuses: tx_stats.as_mut_ptr(),
                tx_count: 2,
                tx_pool: tx_bufs.as_mut_ptr() as *mut u8,
                tx_buf_stride: 64,
            });
        }

        emac.transmit(b"DMA_TX").unwrap();
        assert_eq!(&tx_bufs[0][..6], b"DMA_TX");
        assert_eq!(block.tx_produce_index, 1);

        // Inject RX frame into descriptor 0
        rx_bufs[0][..6].copy_from_slice(b"DMA_RX");
        unsafe {
            write_volatile(&mut rx_stats[0].info, 5); // length - 1
            write_volatile(&mut block.rx_produce_index, 1);
        }

        let mut out = [0u8; 32];
        let len = emac.receive(&mut out).unwrap().expect("rx frame");
        assert_eq!(&out[..len], b"DMA_RX");
        assert_eq!(block.rx_consume_index, 1);
        assert_eq!(emac.receive(&mut out).unwrap(), None);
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
        // Empty transaction clears STOP/SI cleanly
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
