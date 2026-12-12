# LPC17xx platform support

This module provides memory-mapped register definitions and hardware adapters
for the LPC1768 (Cortex-M3). The adapters implement HAL and `embedded-hal`
interfaces so the higher-level application and drivers can remain
platform-independent. The implementation is tailored to the LPC1768
peripheral map; it is not a portable register-access layer for other MCUs.

| Source module | Responsibility |
| --- | --- |
| [`regs.rs`](regs.rs) | Peripheral base addresses and `#[repr(C)]` register-block layouts. |
| [`gpio.rs`](gpio.rs) | GPIO pins, board power rails, and status LEDs. |
| [`timing.rs`](timing.rs) | Timer0, RTC-register, and watchdog adapters. |
| [`buses.rs`](buses.rs) | UART, SSP/SPI, chip-select, and I2C adapters. |
| [`adc.rs`](adc.rs) | 12-bit ADC adapter. |
| [`emac.rs`](emac.rs) | Ethernet MAC, DMA descriptor rings, and MII management. |
| [`identity.rs`](identity.rs) | Reads the silicon UID through IAP and derives a stable locally administered MAC address. |

[`mod.rs`](mod.rs) re-exports the adapters and provides
`Lpc17xxPeripherals` as a unified peripheral container. Its
`hardware()` constructor accesses physical MMIO addresses and is unsafe:
call it only once during bare-metal startup on LPC1768 hardware. These
adapters are not suitable for host execution.

## Adapter responsibilities

- The register module defines the peripheral address map and C-compatible
  register blocks used by the adapters.
- GPIO adapters expose individual pins as digital I/O and group board
  functions such as power rails and status LEDs.
- Timing adapters bridge Timer0, the RTC consolidated-time registers, and the
  watchdog feed sequence to the HAL interfaces.
- Bus adapters expose UART, SSP/SPI (including chip-select handling), and I2C
  operations to the drivers.
- The ADC adapter provides raw channel conversions.
- The EMAC adapter connects the Ethernet device abstraction to the hardware
  MAC and its DMA descriptor rings, and exposes MII management for the PHY.

The unified peripheral container is a convenience for firmware startup; it
does not make the hardware singleton safe to construct repeatedly. Keep its
unsafe initialization in the bare-metal composition root, configure the
required clocks/pin multiplexing before use, and pass the resulting adapter
interfaces to the rest of the system. Host tests should use mocks rather than
these MMIO adapters.

The firmware uses the LPC1768 IAP Read UID command to derive a stable,
random-looking LAA on first provisioning, then stores it in NVRAM for later
boots. The derivation is deterministic and non-cryptographic; the address bits
are set for locally administered unicast operation. Replace the platform
identity source if porting this firmware to a chip with a different UID
mechanism.
