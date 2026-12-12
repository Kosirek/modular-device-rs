# Bus drivers

This module contains software-driven communication buses whose protocol logic
is reusable across boards.

| Source module | Responsibility |
| --- | --- |
| [`onewire.rs`](onewire.rs) | Bit-banged Dallas 1-Wire reset, presence detection, bit/byte transfers, and CRC-8. |

The 1-Wire driver uses input/output pin and delay traits; device-specific
commands and conversions, such as those for the DS18B20 thermometer, live in
[`sensors/`](../sensors/README.md).

## 1-Wire operation

`OneWire` implements the master-side signaling sequence: reset and presence
detection, timed read/write slots, and byte-oriented helpers. The Dallas/Maxim
CRC-8 helper is available to device drivers when validating bus data. Pin
state and timing are supplied externally, so this module does not configure
GPIO registers or choose a particular microcontroller timer.

The bus implementation is deliberately separate from device commands. For
example, `sensors/ds18b20.rs` builds the thermometer's ROM/command and
scratchpad transactions using this bus, then performs sensor-specific
temperature conversion and integrity checks. Keep new 1-Wire device
protocols in their device modules and reuse the common bus operations.
