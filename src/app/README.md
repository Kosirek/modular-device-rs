# Application module

The application layer coordinates the firmware's scheduled work without
depending directly on LPC1768 registers. It combines sensor readings,
networking, logging, runtime configuration, and safety monitoring. Its main
unit is `App`, which owns the network stack, data logger, configuration,
runtime state, and alert engine; hardware objects are passed in or represented
by HAL interfaces rather than accessed through MMIO here.

## Source modules

| Module | Responsibility |
| --- | --- |
| [`coordinator.rs`](coordinator.rs) | Owns the application state and super-loop. Schedules sensor emission, keypad scans, storage sync, network polling, and SNTP; routes telemetry and remote commands. |
| [`alerts.rs`](alerts.rs) | Evaluates battery, temperature, shock, and sensor-fault readings. Battery and temperature alarms are edge-triggered and use hysteresis to avoid repeated alerts. |
| [`commands.rs`](commands.rs) | Parses and executes text commands received over UDP for status, logging, network, power, timing, and other runtime controls. |

`coordinator.rs` re-exports its public types from `app`, so the main runtime
entry point is `App`. It accepts hardware-independent inputs and delegates
peripheral operations to the HAL, drivers, network stack, and storage layer.

## Typical data flow

1. The caller starts the app with the current tick count and RTC time, then
   supplies the latest sensor readings, keypad state, and peripheral status in
   `SensorInputs`.
2. `App::step` checks due intervals and processes enabled work. Sensor events
   can update alerts and become structured telemetry records; the logger and
   network stack handle their respective outputs.
3. Network polling yields queued UDP datagrams. The application passes command
   text through `commands` and applies parsed operations to its runtime state.
4. The returned `StepReport` summarizes work performed during the iteration;
   peripheral and sink failures are represented by `HalResult`.

The coordinator also exposes focused operations for callers that do not use
the combined `step` path, including individual sensor emissions, key scans,
network polling, storage synchronization, watchdog feeding, and configuration
import/export. Scheduling periods and port defaults are collected in
`AppConfig` and its related defaults rather than hidden in the platform layer.

## Safety alerts and remote control

`AlertEngine` separates threshold evaluation from logging or transmission.
Battery and temperature alarms are edge-triggered and remain active until
their hysteresis recovery thresholds are met; this avoids emitting the same
alarm every sample. Shock and sensor-fault events are reported when detected
and do not keep the active-alarm state set.

The command module separates parsing from effects. `Command::parse` converts
incoming text into a typed command, while `execute_command` applies it through
a `CommandHandler`. This allows command syntax and replies to be tested
without coupling the parser to the network device or physical controls.

## Extension points

- Add a new scheduled reading to `SensorInputs` and the coordinator's
  scheduling path.
- Represent a new output record in
  [`storage/telemetry.rs`](../storage/telemetry.rs) so formatting stays
  separate from acquisition.
- Add remote control syntax in `commands.rs`, keeping its state-changing
  operation behind `CommandHandler`.

See the [project README](../../README.md) for the application feature mapping.
