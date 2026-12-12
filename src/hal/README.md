# Hardware Abstraction Layer

The HAL is the dependency boundary between application/driver logic and
physical hardware. Drivers use standard `embedded-hal` traits wherever
available; local traits cover firmware-specific capabilities. This makes the
same logic usable with LPC1768 adapters and host test doubles.

## Source modules

| Module | Responsibility |
| --- | --- |
| [`traits.rs`](traits.rs) | Local peripheral interfaces and error types, including ADC, log sink, UART reads, RTC registers, watchdog, Ethernet, and pressure-sensor access. |
| [`config.rs`](config.rs) | Bus, sensor, storage, timer, and board-level configuration structures. |

The LPC1768 implementations live in
[`platform/lpc17xx/`](../platform/lpc17xx/README.md). Storage also relies on
the `BlockDevice` and `TimeSource` interfaces provided by `embedded-sdmmc`.

## Interface groups

The re-exported `embedded-hal` interfaces cover digital input/output, delay,
I2C, and SPI. Local traits fill gaps or express application-facing
capabilities:

- `Adc` supplies raw single-channel readings.
- `LogSink` accepts lines, flushes data, and optionally handles rotation.
- `UartRead` supplies non-blocking bytes to the GPS framer.
- `MonotonicClock`, `RtcRegisters`, and `WatchdogFeed` expose timekeeping and
  system-control operations.
- `EthernetDevice` sends and receives complete Ethernet frames.
- `PressureSensorDevice` exposes the MS5534 calibration and conversion
  operations.

`HalError` and `HalResult` provide a small concrete error surface for local
interfaces and drivers that need to collapse generic bus errors. The
configuration module describes peripheral settings and aggregate board
configuration; platform initialization consumes those settings to configure
concrete hardware.

## Testing and implementation

Local traits with `automock` support can be mocked in unit tests. Standard
`embedded-hal` traits can use `embedded-hal-mock` or a small fake. A new
hardware capability should be represented by the narrowest trait that
expresses what a driver needs, then implemented by the platform adapter;
application code should depend on that interface, not on MMIO types.
