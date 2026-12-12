# Platform module

The platform layer contains hardware-specific Board Support Packages. Unlike
the reusable drivers, modules here may depend on the target MCU's register
layout and memory-mapped I/O. It is the only layer that should translate
hardware-independent HAL operations into LPC17xx register reads, writes, or
DMA operations.

## Submodules

| Module | Responsibility |
| --- | --- |
| [`lpc17xx/`](lpc17xx/README.md) | LPC1768/Cortex-M3 register definitions and adapters for the system's peripherals. |

The platform adapters implement interfaces defined in
[`hal/`](../hal/README.md) and used by
[`drivers/`](../drivers/README.md). Construct hardware-backed peripherals only
during firmware startup on the target device.

## Boundary and safety

The platform module should remain narrow: it configures and operates the
target's peripherals, while protocol state, sensor conversion, and application
scheduling remain in their reusable layers. Keep register layouts and base
addresses with the corresponding target implementation rather than spreading
them into drivers.

MMIO access is valid only on the matching MCU and memory map. Use the host
demo and mock-backed unit tests for non-hardware validation; do not invoke
hardware constructors or dereference peripheral registers on a host.
