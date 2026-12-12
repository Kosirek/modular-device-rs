# Drivers module

The driver layer contains device and bus logic that is independent of the
LPC1768 register layout. Drivers use [`hal/`](../hal/README.md) traits and
`embedded-hal` interfaces, allowing the same logic to run with real hardware
adapters or host-side mocks. A driver owns device-level operations and
conversions; it should not select MMIO addresses or depend on a particular
board adapter.

## Submodules

| Module | Responsibility |
| --- | --- |
| [`board/`](board/README.md) | Board peripherals and on-board devices, including EEPROM, PHY, power, RTC, and user I/O. |
| [`bus/`](bus/README.md) | Software-driven communication buses, currently the bit-banged 1-Wire master. |
| [`sensors/`](sensors/README.md) | Sensor transport, parsing, conversion, and filtering for motion, temperature, pressure, and GNSS devices. |

Keep protocol and conversion logic here when it should be reusable across
hardware platforms. Register access and LPC1768-specific timing belong in the
[`platform/`](../platform/README.md) layer.

## Design and testing

Bus and device types are generally parameterized by the traits they need
(for example, an SPI device, I2C bus, GPIO pin, delay, or local HAL
interface). Tests can pass `embedded-hal-mock` implementations or small
fakes to exercise transactions and conversion behavior without hardware.
Pure helpers such as axis conversion, checksums, and unit conversion are
especially suitable for focused tests.

The module tree distinguishes board-specific device APIs from sensor
protocols and reusable software buses. If a new device requires an existing
bus, keep its command sequence in the sensor or board driver and reuse the
bus abstraction rather than duplicating pin-level signaling.
