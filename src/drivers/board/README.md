# Board drivers

This module groups drivers for devices and controls attached to the UM board.
The APIs abstract pin, bus, timing, or register operations behind HAL and
`embedded-hal` interfaces.

| Source module | Responsibility |
| --- | --- |
| [`eeprom.rs`](eeprom.rs) | SPI access to the 25LC1024 serial EEPROM. |
| [`keys.rs`](keys.rs) | Reads and combines the five user-switch inputs. |
| [`leds.rs`](leds.rs) | Controls the four status LEDs and their signal patterns. |
| [`phy.rs`](phy.rs) | Ethernet PHY management, including the DP83848 MII management interface. |
| [`power.rs`](power.rs) | Controls board power-domain rails through the `PowerPort` abstraction. |
| [`rtc.rs`](rtc.rs) | Decodes RTC time and provides firmware-compatible time formatting. |
| [`timer.rs`](timer.rs) | System timer and delay helpers, including tick-based scheduling support. |
| [`watchdog.rs`](watchdog.rs) | Watchdog reload calculations and the required feed sequence. |

These are platform-agnostic device drivers; LPC1768-specific implementations
of their hardware interfaces are in
[`platform/lpc17xx/`](../../platform/lpc17xx/README.md).

## Responsibilities and interactions

- `eeprom` provides serial EEPROM access used by
  [`storage/nvram.rs`](../../storage/nvram.rs) for configuration, crash
  information, and offline records.
- `keys` and `leds` expose the user controls and status indicators that the
  application coordinator scans or updates.
- `power` models independently controlled board power domains; the
  coordinator can apply a saved mask or change a domain in response to
  runtime commands.
- `phy` deals with Ethernet PHY management, while the platform EMAC adapter
  provides the underlying MII access and frame transport.
- `rtc`, `timer`, and `watchdog` provide time, scheduling, and liveness
  primitives used by the application and logging paths.

This layer describes operations in terms of device behavior. Pin numbers,
register layouts, and target-specific peripheral setup are owned by the
LPC17xx platform module. That separation lets driver tests use mock pins,
buses, and clocks while preserving the same device behavior as firmware.
