# Sensor drivers

Sensor modules contain hardware-independent device access and data handling.
The concrete pins, buses, and ADC reads are supplied through HAL or
`embedded-hal` interfaces. The modules expose decoded readings and reusable
conversion or parsing logic so the application does not need to understand
device registers or wire formats.

| Source module | Responsibility |
| --- | --- |
| [`accelerometer.rs`](accelerometer.rs) | SPI accelerometer register access, axis conversion, and shock-event support. |
| [`compass.rs`](compass.rs) | I2C electronic-compass reads and heading, pitch, and roll decoding. |
| [`ds18b20.rs`](ds18b20.rs) | DS18B20/DS1820 temperature conversion and scratchpad CRC validation over 1-Wire. |
| [`gps.rs`](gps.rs) | GPS state and UART byte-stream framing for incoming NMEA sentences. |
| [`nmea.rs`](nmea.rs) | NMEA sentence checksums, parsing, registry, and standard sentence handlers. |
| [`pressure.rs`](pressure.rs) | MS5534 calibration, pressure/temperature conversion, and conversion sequencing. |
| [`temperature.rs`](temperature.rs) | ADC temperature and supply-voltage conversion with IIR filtering. |

`gps.rs` uses the parser and sentence types from `nmea.rs`. The DS18B20 driver
uses the shared 1-Wire bus implementation in
[`bus/`](../bus/README.md).

## Reading and conversion flow

- Motion and orientation data are read through SPI or I2C and decoded into
  typed axis or angle values. The accelerometer also exposes shock-related
  data for the application alert engine.
- The temperature module converts raw ADC codes into engineering values and
  applies a first-order IIR filter; channel configuration and filter state
  stay with the sensor logic.
- The pressure driver separates calibration and pure conversion from the
  sequenced raw pressure/temperature acquisition. That makes the conversion
  polynomial testable independently of an attached sensor.
- GPS bytes are framed by `GpsReceiver`; complete sentences then go through
  the NMEA parser and update aggregate `GpsData`. Strict parsing can verify
  checksums, while individual sentence handlers remain extensible through
  the registry.

When adding a sensor, keep the low-level transaction and data validation in
its driver, return a typed reading where practical, and let `app` decide when
to sample it or how to react to faults. Place formatting for persistent or
network telemetry in the storage/output layer rather than in the sensor
driver.
