//! LPC1768 MMIO peripheral base addresses and `#[repr(C)]` register block layouts (UM10360).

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

/// LPC1768 Fast GPIO register block (`LPC_GPIO0..4`).
#[repr(C)]
pub struct GpioBlock {
    /// Direction: 0 = input, 1 = output.
    pub dir: u32,
    pub _pad0: [u32; 3],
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
    pub _pad0: u32,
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
    pub _pad0: [u32; 2],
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
    pub _pad0: u32,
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
    pub _pad0: u32,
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
