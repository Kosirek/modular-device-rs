# Storage module

This module provides the persistence and logging services used by the
application. It handles three distinct concerns: human-readable timestamped
logs, structured sensor telemetry, and non-volatile configuration or
emergency records. Hardware access is abstracted behind storage and logging
interfaces so formatting, serialization, and record handling can be tested
independently.

| Source module | Responsibility |
| --- | --- |
| [`logs.rs`](logs.rs) | Adds RTC timestamps and monotonic ticks to application log messages. |
| [`sd.rs`](sd.rs) | FAT filesystem-backed SD log sink and log-rotation helpers, built on `embedded-sdmmc`. |
| [`nvram.rs`](nvram.rs) | Persistent device configuration, boot/crash records, and a circular offline-telemetry buffer with CRC protection. |
| [`telemetry.rs`](telemetry.rs) | Formats sensor readings and RTC timestamps, and batches records for configured output sinks. |

The SD card must already contain a supported FAT filesystem and partition
table; this module mounts and writes to it but does not format it. NVRAM
access is abstracted by a device interface, with an in-memory implementation
available for tests and the host demo.

## Data paths

### Timestamped logs and sensor telemetry

`logs::Logger` prefixes messages with the RTC date/time and monotonic tick
count, then writes through the `hal::LogSink` interface. The telemetry module
represents readings as `TelemetryRecord` values, formats them into the
firmware's established text records, and passes them to `DataLogger`.
`DataLogger` can be enabled or disabled, buffers lines up to a configurable
batch threshold, and provides explicit open, sync, rotation, and extraction
operations. It is the application-facing path for sensor data destined for
the configured logging sink.

### SD card files

`SdLogSink` wraps an `embedded_sdmmc::VolumeManager` and implements the
append-only sink contract. For each append it opens the volume and root
directory, opens or creates the target file, writes the supplied bytes, and
closes the file and filesystem handles. This avoids retaining open handles
between calls and makes cleanup behavior explicit when an operation fails.

The default rotation policy is no rotation. Optional policies support daily
date-based filenames or rotation after a configured size limit, with indexed
FAT 8.3 filenames for size-based files. A `TimeSource` supplies FAT
timestamps; `FixedTime` is sufficient where file metadata time is not used,
while `RtcTimeSource` adapts an RTC query. The card must be preformatted with
a partition table and FAT volume before the firmware mounts it.

### Non-volatile records

`NvramManager` serializes configuration, panic records, and offline telemetry
into fixed-size EEPROM pages. The configuration stores network parameters,
ports, sample/sync intervals, power defaults, and boot/crash counters. A
magic header and CRC16-CCITT detect invalid or corrupted pages; missing or
invalid configuration falls back to board defaults.

The first page stores configuration, the next page stores the last panic
record, and the remaining 510 pages form a circular offline-telemetry buffer.
New records use a sequence-derived slot, so old entries are replaced as the
ring wraps. The manager exposes methods to count, read, dump, and clear these
records; `NvramBackend` is the object-safe interface used by the application.
`InMemoryNvram` provides a host-side implementation for tests and the demo.

## Practical constraints

- SD card file operations can fail due to bus, volume, or filesystem errors;
  callers receive `HalResult` and should decide how the application responds.
- FAT filenames must respect the filesystem's naming rules; the rotation
  helpers generate 8.3-compatible names.
- Offline telemetry is bounded by the EEPROM page allocation. It is an
  emergency buffer, not an unlimited replacement for SD logging.
- Keep telemetry representation and text formatting separate from sensor
  acquisition so protocol or storage-format changes do not alter device
  drivers.

The SD backend is exercised with an in-memory block device and preformatted
FAT image; NVRAM serialization and ring-buffer behavior can be tested with
`InMemoryNvram`, without board hardware.
