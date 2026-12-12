# Rust source tree

This directory contains the `um_rust` library modules and the two executable
entry points in `bin/`. The library separates application policy and device
logic from physical hardware access: the application coordinates work, drivers
and protocol modules implement reusable behavior, and platform adapters bind
those abstractions to the LPC1768.

The crate is `no_std` outside tests and uses `alloc` for owned strings and
collections. The default `std` feature supports the host demo; the optional
`firmware` feature enables the Cortex-M firmware entry point and its runtime
dependencies. See the [project README](../README.md) for complete build and
test commands.

## Library modules

| Module | Responsibility |
| --- | --- |
| [`app/`](app/README.md) | Super-loop coordination, safety alerts, and remote commands. |
| [`drivers/`](drivers/README.md) | Board peripherals, software buses, and sensor drivers. |
| [`hal/`](hal/README.md) | Hardware abstractions and peripheral configuration. |
| [`net/`](net/README.md) | Ethernet, IPv4, and application protocol handling. |
| [`platform/`](platform/README.md) | MCU-specific board support and MMIO adapters. |
| [`storage/`](storage/README.md) | SD logging, NVRAM persistence, and telemetry formatting. |

[`lib.rs`](lib.rs) declares these modules and provides compatibility
re-exports for commonly used modules. The canonical paths are layered paths
such as `um_rust::drivers::sensors::gps`; selected aliases at the crate root
are kept for shorter imports and compatibility.

## How the layers fit together

The executable entry point assembles concrete peripherals and passes them to
the application. `app` accepts readings and time values, then coordinates
driver, network, and storage work through traits. `hal` defines shared
interfaces and configuration types; `platform` implements hardware-facing
interfaces for the target. This keeps register access out of application
logic and lets host tests substitute mocks or in-memory implementations.

When adding functionality, keep hardware-independent parsing, conversion, and
state transitions in the relevant driver or protocol module. Put board
register access in `platform`, expose only the required operations through
`hal`, and connect the operation to scheduling or user commands in `app`.

## Executables

- [`bin/um_demo.rs`](bin/um_demo.rs) wires the modules together for a host-side
  demonstration.
- [`bin/um_firmware.rs`](bin/um_firmware.rs) is the bare-metal firmware entry
  point, enabled with the `firmware` feature.

Both entry points are composition roots rather than alternate implementations
of the subsystem logic: the same library modules are used by the host demo
and firmware.
