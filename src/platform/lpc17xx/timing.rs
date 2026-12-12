//! LPC1768 Watchdog, Real-Time Clock (RTC), and System Timer (TIMER0) MMIO adapters.

use super::regs::{RtcBlock, TimerBlock, WatchdogBlock, RTC_BASE, TIMER0_BASE, WDT_BASE};
use crate::hal::{MonotonicClock, RtcRegisters, WatchdogFeed};
use crate::rtc::TimeStruct;
use core::ptr::{read_volatile, write_volatile};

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
            write_volatile(&mut (*self.raw).ccr, 0x02);
            write_volatile(&mut (*self.raw).sec, time.second as u32);
            write_volatile(&mut (*self.raw).min, time.minute as u32);
            write_volatile(&mut (*self.raw).hour, time.hour as u32);
            write_volatile(&mut (*self.raw).dom, time.day_of_month as u32);
            write_volatile(&mut (*self.raw).dow, time.day_of_week as u32);
            write_volatile(&mut (*self.raw).doy, time.day_of_year as u32);
            write_volatile(&mut (*self.raw).month, time.month as u32);
            write_volatile(&mut (*self.raw).year, time.year as u32);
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

/// System Timer adapter implementing [`MonotonicClock`] and [`embedded_hal::delay::DelayNs`].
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

#[cfg(test)]
mod tests {
    use super::*;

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
}
