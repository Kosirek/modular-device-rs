//! SD card + FAT filesystem storage, built on the
//! [`embedded_sdmmc`](https://docs.rs/embedded-sdmmc/0.10.0/) crate.
//!
//! This replaces the hand-written `sdcard` (a port of `mmcbb.c`) and `fat16`
//! (a port of `ff.c`) modules with the maintained `embedded-sdmmc` stack: an
//! SD-over-SPI block driver plus a FAT16/FAT32 filesystem. The original C
//! firmware did the same thing with ChaN's `mmcbb.c` + FatFs (`ff.c`).
//!
//! The firmware only needs to append timestamped lines to a single
//! root-directory file (`DEBUG.LOG`); [`SdLogSink`] provides that on top of a
//! [`embedded_sdmmc::VolumeManager`] and implements [`crate::hal::LogSink`] so
//! [`crate::logs::Logger`] can
//! write straight to the card.
//!
//! As in the original, the card must already be FAT-formatted with a partition
//! table (the user formats it on a PC) — `embedded-sdmmc` mounts, it does not
//! format.
//!
//! On real hardware you construct the `VolumeManager` from
//! `embedded_sdmmc::SdCard::new(spi_device, delay)` where `spi_device`
//! implements [`crate::hal::SpiDevice`] and `delay` implements
//! [`crate::hal::DelayNs`]. Tests use an in-RAM block device.

use crate::hal::{HalError, HalResult, LogSink};
use embedded_sdmmc::{
    BlockDevice, Mode, RawDirectory, RawVolume, TimeSource, Timestamp, VolumeIdx, VolumeManager,
};

#[cfg(not(test))]
use alloc::{string::String, vec, vec::Vec};

/// A [`TimeSource`] that reports a fixed epoch.
///
/// FatFs file timestamps are not used by the firmware's logic, so a constant is
/// sufficient; swap in an RTC-backed implementation if real timestamps matter.
#[derive(Debug, Default, Clone, Copy)]
pub struct FixedTime;

impl TimeSource for FixedTime {
    fn get_timestamp(&self) -> Timestamp {
        Timestamp {
            year_since_1970: 0,
            zero_indexed_month: 0,
            zero_indexed_day: 0,
            hours: 0,
            minutes: 0,
            seconds: 0,
        }
    }
}

/// A [`TimeSource`] backed by an RTC timestamp query function/closure.
#[derive(Debug, Clone, Copy)]
pub struct RtcTimeSource<F: Fn() -> crate::rtc::TimeStruct> {
    /// Closure used to obtain the current RTC timestamp.
    pub get_time: F,
}

impl<F: Fn() -> crate::rtc::TimeStruct> RtcTimeSource<F> {
    /// Create a new RTC-backed time source.
    pub fn new(get_time: F) -> Self {
        Self { get_time }
    }
}

impl<F: Fn() -> crate::rtc::TimeStruct> TimeSource for RtcTimeSource<F> {
    fn get_timestamp(&self) -> Timestamp {
        let t = (self.get_time)();
        Timestamp {
            year_since_1970: t.year.saturating_sub(1970) as u8,
            zero_indexed_month: t.month.saturating_sub(1),
            zero_indexed_day: t.day_of_month.saturating_sub(1),
            hours: t.hour,
            minutes: t.minute,
            seconds: t.second,
        }
    }
}

/// Log file rotation strategy for SD card storage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogRotationPolicy {
    /// No rotation; continuously append to configured path.
    None,
    /// Rotate daily based on RTC calendar date (FAT 8.3 filename `YYYYMMDD.LOG`).
    Daily,
    /// Rotate when current file size exceeds threshold in bytes.
    SizeLimit(u32),
}

/// Format a compliant 8.3 FAT filename for daily rotation e.g. `"20241107.LOG"`.
pub fn format_daily_filename(date: &crate::rtc::TimeStruct) -> String {
    alloc::format!(
        "{:04}{:02}{:02}.LOG",
        date.year,
        date.month,
        date.day_of_month
    )
}

/// Format a compliant 8.3 FAT indexed filename e.g. `"LOG_001.LOG"`.
pub fn format_indexed_filename(prefix: &str, index: u32) -> String {
    let p = if prefix.len() > 4 {
        &prefix[..4]
    } else {
        prefix
    };
    alloc::format!("{}_{:03}.LOG", p, index % 1000)
}

/// Append-only log file on a FAT volume — the equivalent of `logs.c` writing
/// `debug.log` through FatFs.
///
/// Wraps an `embedded-sdmmc` [`VolumeManager`]. Each line opens the file in
/// append mode, writes, and closes again, so no filesystem handles are held
/// between calls (mirrors the open/seek-end/write/close the C code performs).
pub struct SdLogSink<D, T>
where
    D: BlockDevice,
    D::Error: core::fmt::Debug,
    T: TimeSource,
{
    vm: VolumeManager<D, T>,
    path: String,
    volume_idx: usize,
    rotation_policy: LogRotationPolicy,
    size_rotation_index: u32,
}

impl<D, T> SdLogSink<D, T>
where
    D: BlockDevice,
    D::Error: core::fmt::Debug,
    T: TimeSource,
{
    /// Wrap a `VolumeManager` and target `path` (e.g. `"DEBUG.LOG"`).
    pub fn new(vm: VolumeManager<D, T>, path: &str) -> Self {
        Self {
            vm,
            path: String::from(path),
            volume_idx: 0,
            rotation_policy: LogRotationPolicy::None,
            size_rotation_index: 1,
        }
    }

    /// Wrap a `VolumeManager` configured according to [`crate::hal::StorageConfig`].
    pub fn with_config(vm: VolumeManager<D, T>, config: &crate::hal::StorageConfig) -> Self {
        Self {
            vm,
            path: String::from(config.log_filename),
            volume_idx: config.volume_idx,
            rotation_policy: LogRotationPolicy::None,
            size_rotation_index: 1,
        }
    }

    /// Attach a log rotation policy to this sink.
    pub fn with_rotation_policy(mut self, policy: LogRotationPolicy) -> Self {
        self.rotation_policy = policy;
        self
    }

    /// Update the active log rotation policy.
    pub fn set_rotation_policy(&mut self, policy: LogRotationPolicy) {
        self.rotation_policy = policy;
    }

    /// Query the active log rotation policy.
    pub fn rotation_policy(&self) -> LogRotationPolicy {
        self.rotation_policy
    }

    /// Open configured volume and its root directory, returning both raw handles.
    fn open_root(&self) -> HalResult<(RawVolume, RawDirectory)> {
        let volume = self
            .vm
            .open_raw_volume(VolumeIdx(self.volume_idx))
            .map_err(|_| HalError::Bus)?;
        let root = self.vm.open_root_dir(volume).map_err(|_| HalError::Bus)?;
        Ok((volume, root))
    }

    /// Append raw bytes to the log file, creating it if necessary.
    pub fn append(&self, data: &[u8]) -> HalResult<()> {
        self.append_slices(&[data])
    }

    /// Append multiple slices sequentially without intermediate heap allocations.
    pub fn append_slices(&self, slices: &[&[u8]]) -> HalResult<()> {
        let (volume, root) = self.open_root()?;
        let result = (|| -> HalResult<()> {
            let file = self
                .vm
                .open_file_in_dir(root, self.path.as_str(), Mode::ReadWriteCreateOrAppend)
                .map_err(|_| HalError::Bus)?;

            let mut write_err = false;
            for slice in slices {
                if self.vm.write(file, slice).is_err() {
                    write_err = true;
                    break;
                }
            }

            // Always close file handle, preserving any write error
            let close_res = self.vm.close_file(file).map_err(|_| HalError::Bus);
            if write_err {
                return Err(HalError::Bus);
            }
            close_res
        })();
        // Always release the directory/volume handles, even on error.
        let _ = self.vm.close_dir(root);
        let _ = self.vm.close_volume(volume);
        result
    }

    /// Read the whole log file back (used by tests / diagnostics).
    pub fn read_all(&self) -> HalResult<Vec<u8>> {
        let (volume, root) = self.open_root()?;
        let result = (|| -> HalResult<Vec<u8>> {
            let file = self
                .vm
                .open_file_in_dir(root, self.path.as_str(), Mode::ReadOnly)
                .map_err(|_| HalError::Bus)?;
            let len = self.vm.file_length(file).map_err(|_| HalError::Bus)? as usize;
            let mut out = vec![0u8; len];
            let mut got = 0;
            while got < len {
                let n = self
                    .vm
                    .read(file, &mut out[got..])
                    .map_err(|_| HalError::Bus)?;
                if n == 0 {
                    break;
                }
                got += n;
            }
            out.truncate(got);
            self.vm.close_file(file).map_err(|_| HalError::Bus)?;
            Ok(out)
        })();
        let _ = self.vm.close_dir(root);
        let _ = self.vm.close_volume(volume);
        result
    }

    /// Consume the sink and return the underlying `VolumeManager`.
    pub fn into_inner(self) -> VolumeManager<D, T> {
        self.vm
    }

    /// Return the active target log file path.
    pub fn current_path(&self) -> &str {
        &self.path
    }

    /// Change the active target log file path.
    pub fn set_path(&mut self, path: &str) {
        self.path = String::from(path);
    }

    /// Query the current size of the active log file in bytes.
    pub fn file_size(&self) -> HalResult<u32> {
        let (volume, root) = self.open_root()?;
        let result = (|| -> HalResult<u32> {
            let file = self
                .vm
                .open_file_in_dir(root, self.path.as_str(), Mode::ReadOnly)
                .map_err(|_| HalError::Bus)?;
            let len = self.vm.file_length(file).map_err(|_| HalError::Bus)?;
            self.vm.close_file(file).map_err(|_| HalError::Bus)?;
            Ok(len)
        })();
        let _ = self.vm.close_dir(root);
        let _ = self.vm.close_volume(volume);
        result
    }

    /// Check if rotation is warranted under `policy` and switch path if needed.
    ///
    /// Returns `Ok(true)` if the file was rotated to a new name.
    pub fn check_and_rotate(
        &mut self,
        policy: LogRotationPolicy,
        date: &crate::rtc::TimeStruct,
    ) -> HalResult<bool> {
        match policy {
            LogRotationPolicy::None => Ok(false),
            LogRotationPolicy::Daily => {
                let expected = format_daily_filename(date);
                if self.path != expected {
                    self.path = expected;
                    Ok(true)
                } else {
                    Ok(false)
                }
            }
            LogRotationPolicy::SizeLimit(limit) => {
                if limit == 0 {
                    return Ok(false);
                }
                let mut rotated = false;
                // Advance monotonically past any file already at/above the limit
                // (limit probing to 1000 iterations for 8.3 `_001`..`_999`).
                for _ in 0..1000 {
                    let size = self.file_size().unwrap_or(0);
                    if size < limit {
                        break;
                    }
                    self.size_rotation_index = self.size_rotation_index.saturating_add(1);
                    self.path = format_indexed_filename("LOG", self.size_rotation_index);
                    rotated = true;
                }
                Ok(rotated)
            }
        }
    }
}

impl<D, T> LogSink for SdLogSink<D, T>
where
    D: BlockDevice,
    D::Error: core::fmt::Debug,
    T: TimeSource,
{
    fn write_line(&mut self, line: &str) -> HalResult<()> {
        self.append_slices(&[line.as_bytes(), b"\n"])
    }

    fn flush(&mut self) -> HalResult<()> {
        // Each append closes the file, committing the FAT + directory entry, so
        // there is nothing buffered to flush.
        Ok(())
    }

    fn rotate_if_needed(&mut self, rtc: Option<crate::rtc::TimeStruct>) -> HalResult<bool> {
        match self.rotation_policy {
            LogRotationPolicy::None => Ok(false),
            LogRotationPolicy::Daily => match rtc {
                Some(ref date) => self.check_and_rotate(LogRotationPolicy::Daily, date),
                None => Ok(false),
            },
            LogRotationPolicy::SizeLimit(limit) => {
                let dummy = crate::rtc::TimeStruct::default();
                let date = rtc.as_ref().unwrap_or(&dummy);
                self.check_and_rotate(LogRotationPolicy::SizeLimit(limit), date)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::RefCell;
    use embedded_sdmmc::{Block, BlockCount, BlockIdx};

    const SECTOR: usize = 512;
    const PART_START_LBA: u32 = 2048;
    const PART_SECTORS: u32 = 98_304; // 48 MiB -> comfortably FAT16
    const TOTAL_SECTORS: u32 = PART_START_LBA + PART_SECTORS;

    /// In-RAM block device for `embedded-sdmmc`. `read`/`write` take `&self`,
    /// so the backing buffer lives behind a `RefCell`.
    struct RamDisk {
        data: RefCell<Vec<u8>>,
    }

    impl RamDisk {
        fn new(image: Vec<u8>) -> Self {
            Self {
                data: RefCell::new(image),
            }
        }
    }

    impl BlockDevice for RamDisk {
        type Error = core::convert::Infallible;

        fn read(&self, blocks: &mut [Block], start: BlockIdx) -> Result<(), Self::Error> {
            let data = self.data.borrow();
            for (i, block) in blocks.iter_mut().enumerate() {
                let off = (start.0 as usize + i) * SECTOR;
                block.contents.copy_from_slice(&data[off..off + SECTOR]);
            }
            Ok(())
        }

        fn write(&self, blocks: &[Block], start: BlockIdx) -> Result<(), Self::Error> {
            let mut data = self.data.borrow_mut();
            for (i, block) in blocks.iter().enumerate() {
                let off = (start.0 as usize + i) * SECTOR;
                data[off..off + SECTOR].copy_from_slice(&block.contents);
            }
            Ok(())
        }

        fn num_blocks(&self) -> Result<BlockCount, Self::Error> {
            Ok(BlockCount((self.data.borrow().len() / SECTOR) as u32))
        }
    }

    /// Build a disk image: an MBR with one FAT16 partition entry, followed by a
    /// partition formatted with the `fatfs` crate (embedded-sdmmc can't
    /// format, so we prepare a realistic pre-formatted card here).
    fn formatted_image() -> Vec<u8> {
        // Format the partition region in isolation; a fresh Cursor sits at 0,
        // which `format_volume` requires.
        let mut part = vec![0u8; PART_SECTORS as usize * SECTOR];
        fatfs::format_volume(
            std::io::Cursor::new(&mut part[..]),
            fatfs::FormatVolumeOptions::new().fat_type(fatfs::FatType::Fat16),
        )
        .expect("format fat16");

        // Assemble the full image and write a minimal MBR partition entry 1.
        let mut image = vec![0u8; TOTAL_SECTORS as usize * SECTOR];
        let p = 446; // first partition table entry
        image[p] = 0x00; // not bootable
        image[p + 4] = 0x06; // partition type: FAT16
        image[p + 8..p + 12].copy_from_slice(&PART_START_LBA.to_le_bytes());
        image[p + 12..p + 16].copy_from_slice(&PART_SECTORS.to_le_bytes());
        image[510] = 0x55;
        image[511] = 0xAA;
        let start = PART_START_LBA as usize * SECTOR;
        image[start..start + part.len()].copy_from_slice(&part);
        image
    }

    fn make_sink() -> SdLogSink<RamDisk, FixedTime> {
        let disk = RamDisk::new(formatted_image());
        let vm = VolumeManager::new(disk, FixedTime);
        SdLogSink::new(vm, "DEBUG.LOG")
    }

    #[test]
    fn appends_and_reads_back_lines() {
        let mut sink = make_sink();
        sink.write_line("first").unwrap();
        sink.write_line("second").unwrap();
        assert_eq!(sink.read_all().unwrap(), b"first\nsecond\n");
    }

    #[test]
    fn data_survives_new_sink_on_same_disk() {
        let mut sink = make_sink();
        sink.write_line("persisted").unwrap();
        // Re-wrap the same volume manager: the file is still there.
        let vm = sink.into_inner();
        let sink2 = SdLogSink::new(vm, "DEBUG.LOG");
        assert_eq!(sink2.read_all().unwrap(), b"persisted\n");
    }

    #[test]
    fn integrates_with_logger() {
        use crate::logs::Logger;
        use crate::rtc::TimeStruct;

        let sink = make_sink();
        let mut logger = Logger::new(sink);
        logger.init();
        logger.open().unwrap();
        let t = TimeStruct {
            year: 2024,
            month: 11,
            day_of_month: 7,
            hour: 1,
            minute: 2,
            second: 3,
            ..Default::default()
        };
        logger.add("event", &t, 99).unwrap();

        let sink = logger.into_sink();
        let text = String::from_utf8(sink.read_all().unwrap()).unwrap();
        assert!(text.starts_with("Start logging ..."));
        assert!(text.contains("#99 :: event"));
    }

    #[test]
    fn with_config_uses_custom_filename() {
        let config = crate::hal::StorageConfig {
            log_filename: "CUSTOM.LOG",
            volume_idx: 0,
            ..crate::hal::StorageConfig::default()
        };
        let disk = RamDisk::new(formatted_image());
        let vm = VolumeManager::new(disk, FixedTime);
        let mut sink = SdLogSink::with_config(vm, &config);
        sink.write_line("custom line").unwrap();
        assert_eq!(sink.read_all().unwrap(), b"custom line\n");
    }

    #[test]
    fn integrates_with_data_logger() {
        use crate::accelerometer::AccSample;
        use crate::rtc::TimeStruct;
        use crate::telemetry::{DataLogger, TelemetryRecord};

        let sink = make_sink();
        let mut logger = DataLogger::with_batching(sink, 2);
        let t = TimeStruct {
            year: 2024,
            month: 11,
            day_of_month: 7,
            hour: 14,
            minute: 30,
            second: 15,
            ..Default::default()
        };
        logger.open(&t).unwrap();
        logger
            .log_record(&TelemetryRecord::Accelerometer(AccSample {
                x: 10,
                y: -20,
                z: 30,
            }))
            .unwrap();
        logger.sync().unwrap();

        let sink = logger.into_sink().unwrap();
        let text = String::from_utf8(sink.read_all().unwrap()).unwrap();
        assert!(text.contains("2024-11-07 14:30:15  Start logging ..."));
        assert!(text.contains("Accelerometer-X10,Y-20,Z30*"));
    }

    #[test]
    fn rtc_time_source_conversion() {
        use crate::rtc::TimeStruct;

        let rtc = TimeStruct {
            year: 2024,
            month: 11,
            day_of_month: 20,
            hour: 15,
            minute: 30,
            second: 45,
            ..Default::default()
        };

        let ts = RtcTimeSource::new(|| rtc);
        let stamp = ts.get_timestamp();
        assert_eq!(stamp.year_since_1970, 54);
        assert_eq!(stamp.zero_indexed_month, 10);
        assert_eq!(stamp.zero_indexed_day, 19);
        assert_eq!(stamp.hours, 15);
        assert_eq!(stamp.minutes, 30);
        assert_eq!(stamp.seconds, 45);
    }

    #[test]
    fn log_rotation_daily_and_size_policy() {
        use crate::rtc::TimeStruct;

        let rtc = TimeStruct {
            year: 2026,
            month: 11,
            day_of_month: 26,
            hour: 12,
            minute: 0,
            second: 0,
            ..Default::default()
        };

        assert_eq!(format_daily_filename(&rtc), "20261126.LOG");
        assert_eq!(format_indexed_filename("DATA", 5), "DATA_005.LOG");

        let mut sink = make_sink();
        assert_eq!(sink.current_path(), "DEBUG.LOG");

        // Rotate daily
        let rotated = sink
            .check_and_rotate(LogRotationPolicy::Daily, &rtc)
            .unwrap();
        assert!(rotated);
        assert_eq!(sink.current_path(), "20261126.LOG");

        // Same day -> no rotation
        let rotated_again = sink
            .check_and_rotate(LogRotationPolicy::Daily, &rtc)
            .unwrap();
        assert!(!rotated_again);

        // Next day -> rotates
        let mut rtc_next = rtc;
        rtc_next.day_of_month = 27;
        let rotated_next = sink
            .check_and_rotate(LogRotationPolicy::Daily, &rtc_next)
            .unwrap();
        assert!(rotated_next);
        assert_eq!(sink.current_path(), "20261127.LOG");

        // SizeLimit multi-step rotation
        let mut sized_sink = make_sink().with_rotation_policy(LogRotationPolicy::SizeLimit(20));
        sized_sink.write_line("12345678901234567890").unwrap(); // 21 bytes >= 20
        assert!(sized_sink.rotate_if_needed(None).unwrap());
        assert_eq!(sized_sink.current_path(), "LOG_002.LOG");

        sized_sink.write_line("12345678901234567890").unwrap(); // 21 bytes >= 20 in LOG_002.LOG
        assert!(sized_sink.rotate_if_needed(None).unwrap());
        assert_eq!(sized_sink.current_path(), "LOG_003.LOG");

        // Below threshold -> does not rotate further
        sized_sink.write_line("short").unwrap();
        assert!(!sized_sink.rotate_if_needed(None).unwrap());
        assert_eq!(sized_sink.current_path(), "LOG_003.LOG");
    }
}
