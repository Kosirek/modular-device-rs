//! System threshold monitor and safety alert engine.
//!
//! Evaluates incoming sensor telemetry against safety thresholds:
//! * Supply battery undervoltage (e.g. `< 10.8V`).
//! * Channel over-temperature (e.g. `> 60.0°C`).
//! * Excessive shock / impact deceleration (e.g. `> 2.5g`).
//! * Sensor communication faults.
//!
//! Edge-triggered to avoid log flooding, generating formatted alert strings
//! for immediate logging to SD card and high-priority UDP dispatch.

use crate::rtc::TimeStruct;
use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;

/// Configurable safety limits used by [`AlertEngine`].
///
/// The defaults are 10.8 V for the battery, 60.0 degrees C for temperature,
/// and 2.5 g for acceleration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AlertThresholds {
    /// Minimum power supply battery voltage before alarm (Volts).
    pub min_battery_voltage: f32,
    /// Maximum temperature before alarm (degrees Celsius).
    pub max_temperature_c: f32,
    /// Maximum acceleration magnitude before impact alarm (g).
    pub max_shock_g: f32,
}

impl Default for AlertThresholds {
    fn default() -> Self {
        Self {
            min_battery_voltage: 10.8,
            max_temperature_c: 60.0,
            max_shock_g: 2.5,
        }
    }
}

/// Category and measured values associated with a detected safety alert.
#[derive(Debug, Clone, PartialEq)]
pub enum AlertKind {
    /// Battery voltage dropped below minimum threshold.
    LowBattery {
        /// Measured battery voltage in volts.
        voltage: f32,
        /// Configured minimum battery voltage in volts.
        threshold: f32,
    },
    /// ADC temperature exceeded maximum threshold on specified channel (0..2).
    OverTemperature {
        /// Temperature channel; channel 3 denotes the external 1-Wire sensor.
        channel: u8,
        /// Measured temperature in degrees Celsius.
        temp: f32,
        /// Configured maximum temperature in degrees Celsius.
        threshold: f32,
    },
    /// Acceleration exceeded maximum threshold.
    ShockDetected {
        /// Measured acceleration magnitude in g.
        g: f32,
        /// Configured maximum acceleration in g.
        threshold: f32,
    },
    /// Hardware accelerometer INT1 shock interrupt detected.
    HardwareShock {
        /// Whether the hardware reports the X axis above its configured limit.
        x_high: bool,
        /// Whether the hardware reports the Y axis above its configured limit.
        y_high: bool,
        /// Whether the hardware reports the Z axis above its configured limit.
        z_high: bool,
    },
    /// Sensor hardware communication failure.
    SensorFault {
        /// Caller-provided name of the sensor that failed.
        sensor: &'static str,
    },
}

/// A safety alert together with the time at which it was detected, when available.
#[derive(Debug, Clone, PartialEq)]
pub struct AlertEvent {
    /// Alert category and its measurement/threshold data.
    pub kind: AlertKind,
    /// RTC time when the alert was detected, or `None` if no time was supplied.
    pub timestamp: Option<TimeStruct>,
}

impl AlertEvent {
    /// Format the event as a telemetry line ending in `*`.
    ///
    /// When a timestamp is present it is formatted as ISO time, followed by a
    /// space. The alert payload includes the measured value and threshold.
    pub fn format_line(&self) -> String {
        let ts = self
            .timestamp
            .as_ref()
            .map(|t| format!("{} ", t.to_iso()))
            .unwrap_or_default();

        match &self.kind {
            AlertKind::LowBattery { voltage, threshold } => {
                format!(
                    "{}ALERT: LOW_VOLTAGE {:.2}V (min {:.2}V)*",
                    ts, voltage, threshold
                )
            }
            AlertKind::OverTemperature {
                channel,
                temp,
                threshold,
            } => {
                format!(
                    "{}ALERT: OVER_TEMP ch{}={:.1}C (max {:.1}C)*",
                    ts, channel, temp, threshold
                )
            }
            AlertKind::ShockDetected { g, threshold } => {
                format!("{}ALERT: SHOCK {:.2}g (max {:.2}g)*", ts, g, threshold)
            }
            AlertKind::HardwareShock {
                x_high,
                y_high,
                z_high,
            } => {
                format!(
                    "{}ALERT: SHOCK_INT X={} Y={} Z={}*",
                    ts,
                    if *x_high { 1 } else { 0 },
                    if *y_high { 1 } else { 0 },
                    if *z_high { 1 } else { 0 }
                )
            }
            AlertKind::SensorFault { sensor } => {
                format!("{}ALERT: SENSOR_FAULT {}*", ts, sensor)
            }
        }
    }
}

/// Monitors sensor readings and tracks active battery and temperature alarms.
///
/// Battery and temperature alerts are edge-triggered: a new event is emitted
/// when a reading crosses its limit, and the active state clears only after
/// the corresponding hysteresis threshold is reached. Shock and sensor-fault
/// events are reported per call and do not affect [`Self::has_active_alarm`].
#[derive(Debug, Clone, Default)]
pub struct AlertEngine {
    /// Thresholds applied to battery voltage, temperature, and shock readings.
    pub thresholds: AlertThresholds,
    battery_alarm_active: bool,
    temp_alarm_active: [bool; 3],
    ext_temp_alarm_active: bool,
}

impl AlertEngine {
    /// Create an alert engine with the supplied threshold limits.
    ///
    /// All alarm states start inactive.
    pub fn new(thresholds: AlertThresholds) -> Self {
        Self {
            thresholds,
            battery_alarm_active: false,
            temp_alarm_active: [false; 3],
            ext_temp_alarm_active: false,
        }
    }

    /// Check battery voltage and report the transition below the minimum limit.
    ///
    /// After triggering, another alert is suppressed until voltage reaches at
    /// least 0.3 V above the minimum. The supplied time is copied into any
    /// returned event.
    pub fn check_battery(&mut self, voltage: f32, time: Option<&TimeStruct>) -> Option<AlertEvent> {
        if voltage < self.thresholds.min_battery_voltage {
            if !self.battery_alarm_active {
                self.battery_alarm_active = true;
                return Some(AlertEvent {
                    kind: AlertKind::LowBattery {
                        voltage,
                        threshold: self.thresholds.min_battery_voltage,
                    },
                    timestamp: time.cloned(),
                });
            }
        } else {
            // Hysteresis of +0.3V before clearing alarm state
            if voltage >= self.thresholds.min_battery_voltage + 0.3 {
                self.battery_alarm_active = false;
            }
        }
        None
    }

    /// Check the three onboard temperature channels against the maximum limit.
    ///
    /// Returns one event per newly over-limit channel. Each channel's alarm
    /// clears when its reading is at least 2.0 degrees C below the limit.
    pub fn check_temperatures(
        &mut self,
        temps: &[f32; 3],
        time: Option<&TimeStruct>,
    ) -> Vec<AlertEvent> {
        let mut alerts = Vec::new();
        for (i, &temp) in temps.iter().enumerate() {
            if temp > self.thresholds.max_temperature_c {
                if !self.temp_alarm_active[i] {
                    self.temp_alarm_active[i] = true;
                    alerts.push(AlertEvent {
                        kind: AlertKind::OverTemperature {
                            channel: i as u8,
                            temp,
                            threshold: self.thresholds.max_temperature_c,
                        },
                        timestamp: time.cloned(),
                    });
                }
            } else {
                // Hysteresis of 2.0°C
                if temp <= self.thresholds.max_temperature_c - 2.0 {
                    self.temp_alarm_active[i] = false;
                }
            }
        }
        alerts
    }

    /// Check the external 1-Wire (DS18B20) temperature against the maximum limit.
    ///
    /// The external sensor is reported as channel 3. Its alarm clears when the
    /// reading is at least 2.0 degrees C below the limit.
    pub fn check_ext_temperature(
        &mut self,
        temp: f32,
        time: Option<&TimeStruct>,
    ) -> Option<AlertEvent> {
        if temp > self.thresholds.max_temperature_c {
            if !self.ext_temp_alarm_active {
                self.ext_temp_alarm_active = true;
                return Some(AlertEvent {
                    kind: AlertKind::OverTemperature {
                        channel: 3,
                        temp,
                        threshold: self.thresholds.max_temperature_c,
                    },
                    timestamp: time.cloned(),
                });
            }
        } else if temp <= self.thresholds.max_temperature_c - 2.0 {
            self.ext_temp_alarm_active = false;
        }
        None
    }

    /// Compare acceleration magnitude with the shock limit.
    ///
    /// Returns an event for every call whose value is above the limit; this
    /// check does not maintain an active-alarm state.
    pub fn check_shock(&self, g: f32, time: Option<&TimeStruct>) -> Option<AlertEvent> {
        if g > self.thresholds.max_shock_g {
            Some(AlertEvent {
                kind: AlertKind::ShockDetected {
                    g,
                    threshold: self.thresholds.max_shock_g,
                },
                timestamp: time.cloned(),
            })
        } else {
            None
        }
    }

    /// Convert an active accelerometer INT1 event into an alert.
    ///
    /// Returns `None` when the hardware event is inactive.
    pub fn check_hardware_shock(
        &self,
        event: &crate::accelerometer::ShockEvent,
        time: Option<&TimeStruct>,
    ) -> Option<AlertEvent> {
        if event.active {
            Some(AlertEvent {
                kind: AlertKind::HardwareShock {
                    x_high: event.x_high,
                    y_high: event.y_high,
                    z_high: event.z_high,
                },
                timestamp: time.cloned(),
            })
        } else {
            None
        }
    }

    /// Create an event describing a sensor communication fault.
    ///
    /// The sensor name is stored in the event and the supplied time is copied.
    pub fn report_sensor_fault(
        &self,
        sensor: &'static str,
        time: Option<&TimeStruct>,
    ) -> AlertEvent {
        AlertEvent {
            kind: AlertKind::SensorFault { sensor },
            timestamp: time.cloned(),
        }
    }

    /// Return whether a battery or temperature alarm is currently active.
    ///
    /// Shock and sensor-fault events are transient and are not included.
    pub fn has_active_alarm(&self) -> bool {
        self.battery_alarm_active
            || self.temp_alarm_active.iter().any(|&a| a)
            || self.ext_temp_alarm_active
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn battery_undervoltage_edge_triggering_and_hysteresis() {
        let mut engine = AlertEngine::default();
        let time = TimeStruct {
            year: 2026,
            month: 11,
            day_of_month: 26,
            hour: 14,
            minute: 0,
            second: 0,
            ..Default::default()
        };

        // Normal voltage -> no alert
        assert_eq!(engine.check_battery(12.2, Some(&time)), None);
        assert!(!engine.has_active_alarm());

        // Drops to 10.5V (< 10.8V) -> alert emitted!
        let ev = engine
            .check_battery(10.5, Some(&time))
            .expect("undervoltage alert");
        assert_eq!(
            ev.format_line(),
            "2026-11-26 14:00:00 ALERT: LOW_VOLTAGE 10.50V (min 10.80V)*"
        );
        assert!(engine.has_active_alarm());

        // Remains low (10.4V) -> no duplicate alert (edge-triggered)
        assert_eq!(engine.check_battery(10.4, Some(&time)), None);

        // Recovers slightly to 10.9V (< 10.8 + 0.3V hysteresis) -> alarm still held
        assert_eq!(engine.check_battery(10.9, Some(&time)), None);
        assert!(engine.has_active_alarm());

        // Recovers fully to 11.2V -> alarm cleared
        assert_eq!(engine.check_battery(11.2, Some(&time)), None);
        assert!(!engine.has_active_alarm());
    }

    #[test]
    fn over_temperature_alert() {
        let mut engine = AlertEngine::default();
        let alerts = engine.check_temperatures(&[25.0, 65.5, 30.0], None);
        assert_eq!(alerts.len(), 1);
        assert_eq!(
            alerts[0].format_line(),
            "ALERT: OVER_TEMP ch1=65.5C (max 60.0C)*"
        );
        assert!(engine.has_active_alarm());
    }

    #[test]
    fn shock_alert() {
        let engine = AlertEngine::default();
        let alert = engine.check_shock(3.2, None).expect("shock event");
        assert_eq!(alert.format_line(), "ALERT: SHOCK 3.20g (max 2.50g)*");
    }
}
