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

/// Configurable safety thresholds.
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

/// Category and parameters of a detected safety alert.
#[derive(Debug, Clone, PartialEq)]
pub enum AlertKind {
    /// Battery voltage dropped below minimum threshold.
    LowBattery { voltage: f32, threshold: f32 },
    /// ADC temperature exceeded maximum threshold on specified channel (0..2).
    OverTemperature {
        channel: u8,
        temp: f32,
        threshold: f32,
    },
    /// Acceleration exceeded maximum threshold.
    ShockDetected { g: f32, threshold: f32 },
    /// Hardware accelerometer INT1 shock interrupt detected.
    HardwareShock {
        x_high: bool,
        y_high: bool,
        z_high: bool,
    },
    /// Sensor hardware communication failure.
    SensorFault { sensor: &'static str },
}

/// A timestamped alert event.
#[derive(Debug, Clone, PartialEq)]
pub struct AlertEvent {
    pub kind: AlertKind,
    pub timestamp: Option<TimeStruct>,
}

impl AlertEvent {
    /// Format alert into a standard telemetry protocol line ending with `*`.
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

/// Edge-triggered state machine monitoring sensor readings for threshold breaches.
#[derive(Debug, Clone, Default)]
pub struct AlertEngine {
    pub thresholds: AlertThresholds,
    battery_alarm_active: bool,
    temp_alarm_active: [bool; 3],
    ext_temp_alarm_active: bool,
}

impl AlertEngine {
    /// Create a new alert engine with the given threshold limits.
    pub fn new(thresholds: AlertThresholds) -> Self {
        Self {
            thresholds,
            battery_alarm_active: false,
            temp_alarm_active: [false; 3],
            ext_temp_alarm_active: false,
        }
    }

    /// Check power supply voltage, triggering an alert on the transition to undervoltage.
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

    /// Check all 3 temperature channels against maximum temperature limit.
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

    /// Check external 1-Wire (DS18B20) temperature against maximum temperature limit.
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

    /// Check acceleration magnitude against shock limit.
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

    /// Evaluate a hardware accelerometer INT1 shock event.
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

    /// Report a sensor communication fault.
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

    /// `true` if any alarm state is currently active.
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
