//! Application super-loop coordinator, port of `main()` from `mainPrg.c`.
//!
//! Integrates all subsystem drivers into a single cohesive runtime:
//! * Periodic scheduling based on [`crate::timer::SystemTimer`] tick counts.
//! * Sensor reading and dual-path telemetry emission (SD card + Ethernet UDP).
//! * Dynamic runtime control via 5-key keypad (SW1..SW5 toggling SD/Ethernet).
//! * Periodic SD card metadata sync (`f_sync`) and RTC timestamping.
//! * Ethernet network polling (ARP, DHCP, and incoming UDP packet queue).
//! * Status LED toggling on compass/GPS emission ticks.

use crate::accelerometer::{AccSample, ShockEvent};
use crate::compass::Orientation;
use crate::gps::GpsData;
use crate::hal::{EthernetDevice, HalResult, LogSink, WatchdogFeed};
use crate::keys::{KEY_SW1, KEY_SW2, KEY_SW3, KEY_SW4, KEY_SW5};
use crate::net_stack::{NetworkStack, ReceivedUdpPacket};
use crate::nvram::NvramBackend;
use crate::pressure::PressureReading;
use crate::rtc::TimeStruct;
use crate::telemetry::{DataLogger, TelemetryRecord};

#[cfg(not(test))]
use alloc::{boxed::Box, format, vec::Vec};
#[cfg(test)]
use std::boxed::Box;

/// Accelerometer sample emission interval matching `ACC_TIME` in `mainPgr.h` (5000 ticks = 500 ms).
pub const DEFAULT_ACC_INTERVAL: u64 = 5000;

/// Compass, GPS, and LED2 toggle interval matching `LED_TIME` in `mainPgr.h` (5000 ticks = 500 ms).
pub const DEFAULT_LED_INTERVAL: u64 = 5000;

/// Temperature and power voltage acquisition interval matching `TEMP_TIME` (3333 ticks = ~333 ms).
pub const DEFAULT_TEMP_INTERVAL: u64 = 3333;

/// Barometric pressure acquisition interval (5000 ticks = 500 ms).
pub const DEFAULT_PRESSURE_INTERVAL: u64 = 5000;

/// Keypad scanning interval matching `KEY_TIME` in `mainPgr.h` (300 ticks = 30 ms).
pub const DEFAULT_KEY_INTERVAL: u64 = 300;

/// SD card sync and timestamp emission interval matching `FILE_RELOAD_TIME` (50000 ticks = 5000 ms).
pub const DEFAULT_FILE_SYNC_INTERVAL: u64 = 50000;

/// Network link check interval matching `LINK_TIME` in `mainPgr.h` (5000 ticks = 500 ms).
pub const DEFAULT_LINK_INTERVAL: u64 = 5000;

/// Default periodic SNTP synchronization interval (36,000,000 ticks = 1 hour at 100 us/tick).
pub const DEFAULT_NTP_SYNC_INTERVAL: u64 = 36_000_000;

/// Default UDP local source port matching `mainPrg.c`.
pub const DEFAULT_LOCAL_PORT: u16 = 22223;

/// Default UDP remote destination port matching `mainPrg.c`.
pub const DEFAULT_REMOTE_PORT: u16 = 22223;

/// Default UDP port for receiving remote control commands.
pub const DEFAULT_COMMAND_PORT: u16 = 22223;

/// Configuration parameters for the application super-loop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AppConfig {
    /// Interval between accelerometer emissions (ticks).
    pub acc_interval: u64,
    /// Interval between compass/GPS readings and LED toggle (ticks).
    pub led_interval: u64,
    /// Interval between temperature readings (ticks).
    pub temp_interval: u64,
    /// Interval between barometric pressure readings (ticks).
    pub pressure_interval: u64,
    /// Interval between keypad scans (ticks).
    pub key_interval: u64,
    /// Interval between SD card file syncs and RTC timestamps (ticks).
    pub file_sync_interval: u64,
    /// Interval between network link status checks (ticks).
    pub link_interval: u64,
    /// Local UDP port for telemetry transmissions.
    pub local_port: u16,
    /// Remote destination UDP port for telemetry transmissions.
    pub remote_port: u16,
    /// Local UDP port listening for remote control commands.
    pub command_port: u16,
    /// Optional SNTP server IPv4 address for periodic time synchronization.
    pub ntp_server: Option<[u8; 4]>,
    /// Interval between automatic SNTP requests (ticks). Zero disables periodic requests.
    pub ntp_sync_interval: u64,
}

impl Default for AppConfig {
    fn default() -> Self {
        Self {
            acc_interval: DEFAULT_ACC_INTERVAL,
            led_interval: DEFAULT_LED_INTERVAL,
            temp_interval: DEFAULT_TEMP_INTERVAL,
            pressure_interval: DEFAULT_PRESSURE_INTERVAL,
            key_interval: DEFAULT_KEY_INTERVAL,
            file_sync_interval: DEFAULT_FILE_SYNC_INTERVAL,
            link_interval: DEFAULT_LINK_INTERVAL,
            local_port: DEFAULT_LOCAL_PORT,
            remote_port: DEFAULT_REMOTE_PORT,
            command_port: DEFAULT_COMMAND_PORT,
            ntp_server: None,
            ntp_sync_interval: DEFAULT_NTP_SYNC_INTERVAL,
        }
    }
}

impl From<&crate::nvram::NvramConfig> for AppConfig {
    fn from(cfg: &crate::nvram::NvramConfig) -> Self {
        Self {
            acc_interval: cfg.acc_interval,
            led_interval: cfg.led_interval,
            temp_interval: cfg.temp_interval,
            pressure_interval: cfg.pressure_interval,
            key_interval: DEFAULT_KEY_INTERVAL,
            file_sync_interval: cfg.file_sync_interval,
            link_interval: DEFAULT_LINK_INTERVAL,
            local_port: cfg.local_port,
            remote_port: cfg.remote_port,
            command_port: cfg.command_port,
            ntp_server: None,
            ntp_sync_interval: DEFAULT_NTP_SYNC_INTERVAL,
        }
    }
}

/// Dynamic runtime state of the application super-loop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AppState {
    /// Logging to SD card active (`sd_on`).
    pub sd_on: bool,
    /// UDP broadcast active (`eth_on`).
    pub eth_on: bool,
    /// Current logical state of status LED2 (toggled periodically).
    pub led_state: bool,
    /// Previous key bitmask for rising-edge detection.
    pub last_keys: u8,
    /// Next scheduled tick for accelerometer emission.
    pub acc_deadline: u64,
    /// Next scheduled tick for compass/GPS/LED update.
    pub led_deadline: u64,
    /// Next scheduled tick for temperature reading.
    pub temp_deadline: u64,
    /// Next scheduled tick for barometric pressure reading.
    pub pressure_deadline: u64,
    /// Next scheduled tick for keypad scan.
    pub key_deadline: u64,
    /// Next scheduled tick for SD card sync and timestamp emission.
    pub file_sync_deadline: u64,
    /// Next scheduled tick for periodic SNTP request.
    pub ntp_sync_deadline: u64,
}

impl AppState {
    /// Initialize state with all task deadlines scheduled relative to `start_ticks`.
    pub fn new(start_ticks: u64, config: &AppConfig) -> Self {
        Self {
            sd_on: true,
            eth_on: true,
            led_state: false,
            last_keys: 0,
            acc_deadline: start_ticks + config.acc_interval,
            led_deadline: start_ticks + config.led_interval,
            temp_deadline: start_ticks + config.temp_interval,
            pressure_deadline: start_ticks + config.pressure_interval,
            key_deadline: start_ticks + config.key_interval,
            file_sync_deadline: start_ticks + config.file_sync_interval,
            ntp_sync_deadline: start_ticks + config.ntp_sync_interval,
        }
    }

    /// Process raw key input using rising-edge detection matching `mainPrg.c`:
    /// * SW1 -> enable SD logging (`sd_on = 1`)
    /// * SW2 -> disable SD logging (`sd_on = 0`)
    /// * SW3 -> enable Ethernet UDP broadcast (`eth_on = 1`)
    /// * SW4 -> disable Ethernet UDP broadcast (`eth_on = 0`)
    /// * SW5 -> disable both SD and Ethernet (`sd_on = 0, eth_on = 0`)
    pub fn process_keys(&mut self, keys: u8) -> KeyAction {
        let newly_pressed = keys & !self.last_keys;
        self.last_keys = keys;

        let action = KeyAction {
            sw1_pressed: newly_pressed & KEY_SW1 != 0,
            sw2_pressed: newly_pressed & KEY_SW2 != 0,
            sw3_pressed: newly_pressed & KEY_SW3 != 0,
            sw4_pressed: newly_pressed & KEY_SW4 != 0,
            sw5_pressed: newly_pressed & KEY_SW5 != 0,
        };

        if action.sw1_pressed {
            self.sd_on = true;
        }
        if action.sw2_pressed {
            self.sd_on = false;
        }
        if action.sw3_pressed {
            self.eth_on = true;
        }
        if action.sw4_pressed {
            self.eth_on = false;
        }
        if action.sw5_pressed {
            self.sd_on = false;
            self.eth_on = false;
        }

        action
    }
}

/// Newly pressed keys detected during a keypad scan.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct KeyAction {
    /// Whether switch SW1 was newly pressed during this scan.
    pub sw1_pressed: bool,
    /// Whether switch SW2 was newly pressed during this scan.
    pub sw2_pressed: bool,
    /// Whether switch SW3 was newly pressed during this scan.
    pub sw3_pressed: bool,
    /// Whether switch SW4 was newly pressed during this scan.
    pub sw4_pressed: bool,
    /// Whether switch SW5 was newly pressed during this scan.
    pub sw5_pressed: bool,
}

/// Summary report of actions performed during an [`App::step`] iteration.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct StepReport {
    /// Ethernet network was polled during this step.
    pub network_polled: bool,
    /// Keypad was scanned and processed during this step.
    pub keys_scanned: bool,
    /// Accelerometer telemetry was formatted and dispatched.
    pub acc_emitted: bool,
    /// Compass and GPS telemetry were formatted and dispatched.
    pub compass_gps_emitted: bool,
    /// Temperature telemetry was formatted and dispatched.
    pub temp_emitted: bool,
    /// Barometric pressure telemetry was formatted and dispatched.
    pub pressure_emitted: bool,
    /// SD card sync and RTC timestamp were written.
    pub file_synced: bool,
    /// Watchdog timer was fed during this step.
    pub watchdog_fed: bool,
    /// Number of incoming UDP packets received from the network.
    pub received_packets: usize,
    /// Number of remote control commands parsed and executed during this step.
    pub commands_executed: usize,
    /// Number of threshold safety alerts generated during this step.
    pub alerts_generated: usize,
    /// New RTC timestamp received via SNTP during this step, if any.
    pub sntp_synced: Option<TimeStruct>,
}

/// Sensor inputs and peripheral readings passed into a super-loop step.
#[derive(Debug, Default, Clone)]
pub struct SensorInputs<'a> {
    /// Current keypad bitmask (e.g. from [`crate::keys::Keypad::read`]).
    pub keys: Option<u8>,
    /// Latest accelerometer reading.
    pub acc: Option<AccSample>,
    /// Hardware shock/impact event detected by accelerometer INT1.
    pub shock: Option<ShockEvent>,
    /// Latest electronic compass orientation.
    pub compass: Option<Orientation>,
    /// Latest decoded GPS data.
    pub gps: Option<&'a GpsData>,
    /// Latest 3-channel temperatures and supply voltage.
    pub temp: Option<([f32; 3], f32)>,
    /// Latest external 1-Wire (DS18B20) temperature reading in °C.
    pub ext_temp_c: Option<f32>,
    /// Latest barometric pressure and sensor temperature.
    pub pressure: Option<PressureReading>,
    /// Optional sensor communication fault indicator to emit an alert for.
    pub sensor_fault: Option<&'static str>,
    /// Current RTC timestamp for periodic log sync.
    pub rtc: Option<&'a TimeStruct>,
}

/// Application super-loop combining networking, data logging, and sensor dispatch.
pub struct App<D: EthernetDevice, S: LogSink> {
    net: NetworkStack<D>,
    logger: DataLogger<S>,
    config: AppConfig,
    state: AppState,
    power_mask: u8,
    reboot_requested: bool,
    phy_link_up: bool,
    alerts: crate::alerts::AlertEngine,
    nvram: Option<Box<dyn NvramBackend>>,
    offline_seq: u32,
    last_synced_rtc: Option<TimeStruct>,
}

impl<D: EthernetDevice, S: LogSink> App<D, S> {
    /// Create a new application instance with the given network stack, data logger, and configuration.
    pub fn new(mut net: NetworkStack<D>, logger: DataLogger<S>, config: AppConfig) -> Self {
        let state = AppState::new(0, &config);
        net.set_sntp_server(config.ntp_server);
        Self {
            net,
            logger,
            config,
            state,
            power_mask: crate::power::DEFAULT_BOARD_POWER_MASK,
            reboot_requested: false,
            phy_link_up: true,
            alerts: crate::alerts::AlertEngine::default(),
            nvram: None,
            offline_seq: 0,
            last_synced_rtc: None,
        }
    }

    /// Configure the SNTP server IPv4 address for time synchronization.
    pub fn set_ntp_server(&mut self, ip: Option<[u8; 4]>) {
        self.config.ntp_server = ip;
        self.net.set_sntp_server(ip);
    }

    /// Latest RTC time synchronized via SNTP, if any.
    pub fn last_synced_rtc(&self) -> Option<TimeStruct> {
        self.last_synced_rtc
    }

    /// Attach a persistent NVRAM backend (EEPROM/FRAM) during construction.
    pub fn with_nvram<B: NvramBackend + 'static>(mut self, nvram: B) -> Self {
        self.nvram = Some(Box::new(nvram));
        self
    }

    /// Attach or replace the persistent NVRAM backend at runtime.
    pub fn attach_nvram<B: NvramBackend + 'static>(&mut self, nvram: B) {
        self.nvram = Some(Box::new(nvram));
    }

    /// Check whether an NVRAM backend is currently attached.
    pub fn has_nvram(&self) -> bool {
        self.nvram.is_some()
    }

    /// Access the threshold alert engine.
    pub fn alerts(&self) -> &crate::alerts::AlertEngine {
        &self.alerts
    }

    /// Mutably access the threshold alert engine.
    pub fn alerts_mut(&mut self) -> &mut crate::alerts::AlertEngine {
        &mut self.alerts
    }

    /// Access the network stack.
    pub fn net(&self) -> &NetworkStack<D> {
        &self.net
    }

    /// Mutably access the network stack.
    pub fn net_mut(&mut self) -> &mut NetworkStack<D> {
        &mut self.net
    }

    /// Access the data logger.
    pub fn logger(&self) -> &DataLogger<S> {
        &self.logger
    }

    /// Mutably access the data logger.
    pub fn logger_mut(&mut self) -> &mut DataLogger<S> {
        &mut self.logger
    }

    /// Access the configuration.
    pub fn config(&self) -> &AppConfig {
        &self.config
    }

    /// Access the current runtime state.
    pub fn state(&self) -> &AppState {
        &self.state
    }

    /// `true` if SD card logging is currently enabled.
    pub fn is_sd_enabled(&self) -> bool {
        self.state.sd_on
    }

    /// `true` if Ethernet UDP telemetry is currently enabled.
    pub fn is_eth_enabled(&self) -> bool {
        self.state.eth_on
    }

    /// Current logical state of status LED2.
    pub fn led_state(&self) -> bool {
        self.state.led_state
    }

    /// Manually enable or disable SD card logging.
    pub fn set_sd_enabled(&mut self, enabled: bool) {
        self.state.sd_on = enabled;
        self.logger.set_enabled(enabled);
    }

    /// Manually enable or disable Ethernet UDP broadcasting.
    pub fn set_eth_enabled(&mut self, enabled: bool) {
        self.state.eth_on = enabled;
    }

    /// Current peripheral power rails bitmask.
    pub fn power_mask(&self) -> u8 {
        self.power_mask
    }

    /// Set peripheral power rails bitmask.
    pub fn set_power_mask(&mut self, mask: u8) {
        self.power_mask = mask;
    }

    /// Toggle a specific peripheral power domain.
    pub fn set_power_domain(&mut self, domain: crate::power::PowerDomain, on: bool) {
        if on {
            self.power_mask |= domain.mask();
        } else {
            self.power_mask &= !domain.mask();
        }
    }

    /// Turn all peripheral power rails on or off.
    pub fn set_all_power(&mut self, on: bool) {
        self.power_mask = if on { 0xFF } else { 0x00 };
    }

    /// Check if a software reboot has been requested via remote command.
    pub fn is_reboot_requested(&self) -> bool {
        self.reboot_requested
    }

    /// Request a software reboot.
    pub fn request_reboot(&mut self) {
        self.reboot_requested = true;
    }

    /// Clear the pending software reboot flag.
    pub fn clear_reboot_request(&mut self) {
        self.reboot_requested = false;
    }

    /// Physical Ethernet PHY link state.
    pub fn phy_link_up(&self) -> bool {
        self.phy_link_up
    }

    /// Update physical Ethernet PHY link state.
    pub fn set_phy_link_up(&mut self, up: bool) {
        self.phy_link_up = up;
    }

    /// Update a task or telemetry scheduling interval.
    pub fn set_interval(&mut self, target: crate::commands::IntervalTarget, val: u64) {
        match target {
            crate::commands::IntervalTarget::Acc => self.config.acc_interval = val,
            crate::commands::IntervalTarget::Led => self.config.led_interval = val,
            crate::commands::IntervalTarget::Temp => self.config.temp_interval = val,
            crate::commands::IntervalTarget::Pressure => self.config.pressure_interval = val,
            crate::commands::IntervalTarget::Sync => self.config.file_sync_interval = val,
        }
    }

    /// Update runtime IPv4 address, subnet mask, and gateway.
    pub fn set_ip_config(
        &mut self,
        ip: [u8; 4],
        subnet: Option<[u8; 4]>,
        gateway: Option<[u8; 4]>,
    ) {
        self.net.set_current_ip(ip);
        if let Some(sub) = subnet {
            self.net.set_subnet_mask(sub);
        }
        if let Some(gw) = gateway {
            self.net.set_gateway(gw);
        }
    }

    /// Apply persistent settings loaded from NVRAM configuration.
    pub fn apply_nvram_config(&mut self, nvram: &crate::nvram::NvramConfig) {
        self.config = AppConfig::from(nvram);
        self.power_mask = nvram.default_power_mask;
        self.net.set_current_ip(nvram.ip);
        self.net.set_subnet_mask(nvram.subnet);
        self.net.set_gateway(nvram.gateway);
    }

    /// Export current active settings into an NVRAM configuration structure.
    pub fn export_nvram_config(
        &self,
        base: Option<&crate::nvram::NvramConfig>,
    ) -> crate::nvram::NvramConfig {
        let mut cfg = base
            .cloned()
            .unwrap_or_else(crate::nvram::NvramConfig::default_board);
        cfg.ip = self.net.current_ip();
        cfg.subnet = self.net.subnet_mask();
        cfg.gateway = self.net.gateway();
        cfg.mac = self.net.config().mac_address;
        cfg.local_port = self.config.local_port;
        cfg.remote_port = self.config.remote_port;
        cfg.command_port = self.config.command_port;
        cfg.acc_interval = self.config.acc_interval;
        cfg.led_interval = self.config.led_interval;
        cfg.temp_interval = self.config.temp_interval;
        cfg.pressure_interval = self.config.pressure_interval;
        cfg.file_sync_interval = self.config.file_sync_interval;
        cfg.default_power_mask = self.power_mask;
        cfg
    }

    /// Formatted configuration summary string for remote inspection.
    pub fn config_summary(&self) -> alloc::string::String {
        let ip = self.net.current_ip();
        let sub = self.net.subnet_mask();
        let gw = self.net.gateway();
        let mac = self.net.config().mac_address;
        alloc::format!(
            "CONFIG ip={}.{}.{}.{} sub={}.{}.{}.{} gw={}.{}.{}.{} mac={:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X} acc={} led={} temp={} press={} sync={} pwr=0x{:02X}",
            ip[0], ip[1], ip[2], ip[3],
            sub[0], sub[1], sub[2], sub[3],
            gw[0], gw[1], gw[2], gw[3],
            mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
            self.config.acc_interval,
            self.config.led_interval,
            self.config.temp_interval,
            self.config.pressure_interval,
            self.config.file_sync_interval,
            self.power_mask
        )
    }

    /// Start application services (initiates DHCP if enabled and opens SD card log with RTC banner).
    pub fn start(&mut self, now_ticks: u64, rtc: &TimeStruct) -> HalResult<()> {
        self.state = AppState::new(now_ticks, &self.config);
        self.net.start(now_ticks)?;
        self.logger.open(rtc)?;
        Ok(())
    }

    /// Feed an active watchdog timer instance.
    pub fn feed_watchdog<F: FnMut(u8)>(
        &mut self,
        watchdog: &mut crate::watchdog::Watchdog<F>,
    ) -> bool {
        watchdog.feed()
    }

    /// Feed hardware watchdog directly via [`WatchdogFeed`].
    pub fn feed_watchdog_feed<W: WatchdogFeed>(&mut self, hw: &mut W) {
        hw.write_byte(crate::watchdog::WDT_FEED_1);
        hw.write_byte(crate::watchdog::WDT_FEED_2);
    }

    /// Poll incoming Ethernet frames and advance internal network state machines (DHCP/ARP).
    ///
    /// Drains and returns all received UDP datagrams.
    pub fn poll_network(&mut self, now_ticks: u64) -> HalResult<Vec<ReceivedUdpPacket>> {
        self.net.poll(now_ticks)?;
        let mut packets = Vec::new();
        while let Some(pkt) = self.net.pop_received_udp() {
            packets.push(pkt);
        }
        Ok(packets)
    }

    /// Scan keypad bitmask if scheduled, applying SW1..SW5 controls.
    ///
    /// Returns `true` if keypad scanning was performed.
    pub fn scan_keys(&mut self, now_ticks: u64, raw_keys: u8) -> bool {
        if now_ticks >= self.state.key_deadline {
            self.state.key_deadline = now_ticks + self.config.key_interval;
            self.state.process_keys(raw_keys);
            self.logger.set_enabled(self.state.sd_on);
            true
        } else {
            false
        }
    }

    /// Emit an accelerometer telemetry reading if scheduled.
    ///
    /// Returns `Ok(true)` if the sample was formatted and emitted.
    pub fn emit_accelerometer(&mut self, now_ticks: u64, sample: &AccSample) -> HalResult<bool> {
        if now_ticks >= self.state.acc_deadline {
            self.state.acc_deadline = now_ticks + self.config.acc_interval;
            let record = TelemetryRecord::Accelerometer(*sample);
            self.dispatch_record(&record)?;
            Ok(true)
        } else {
            Ok(false)
        }
    }

    /// Emit compass and GPS telemetry readings and toggle status LED if scheduled.
    ///
    /// Returns `Ok(true)` if readings were formatted and emitted.
    pub fn emit_compass_and_gps(
        &mut self,
        now_ticks: u64,
        orientation: &Orientation,
        gps: &GpsData,
    ) -> HalResult<bool> {
        if now_ticks >= self.state.led_deadline {
            self.state.led_deadline = now_ticks + self.config.led_interval;
            self.state.led_state = !self.state.led_state;

            let comp_rec = TelemetryRecord::Compass(*orientation);
            self.dispatch_record(&comp_rec)?;

            let gps_rec = TelemetryRecord::Gps(gps.clone());
            self.dispatch_record(&gps_rec)?;

            Ok(true)
        } else {
            Ok(false)
        }
    }

    /// Emit temperature and power supply voltage readings if scheduled.
    ///
    /// Returns `Ok(true)` if readings were formatted and emitted.
    pub fn emit_temperature(
        &mut self,
        now_ticks: u64,
        temp: &[f32; 3],
        power_volt: f32,
    ) -> HalResult<bool> {
        if now_ticks >= self.state.temp_deadline {
            self.state.temp_deadline = now_ticks + self.config.temp_interval;
            let record = TelemetryRecord::Temperature {
                temp: *temp,
                power_volt,
            };
            self.dispatch_record(&record)?;
            Ok(true)
        } else {
            Ok(false)
        }
    }

    /// Emit barometric pressure telemetry reading if scheduled.
    ///
    /// Returns `Ok(true)` if reading was formatted and emitted.
    pub fn emit_pressure(&mut self, now_ticks: u64, reading: &PressureReading) -> HalResult<bool> {
        if now_ticks >= self.state.pressure_deadline {
            self.state.pressure_deadline = now_ticks + self.config.pressure_interval;
            let record = TelemetryRecord::Pressure(*reading);
            self.dispatch_record(&record)?;
            Ok(true)
        } else {
            Ok(false)
        }
    }

    /// Perform periodic SD card sync, log rotation check, and timestamp write if scheduled and `sd_on` is active.
    ///
    /// Returns `Ok(true)` if sync was performed.
    pub fn sync_storage(&mut self, now_ticks: u64, rtc: &TimeStruct) -> HalResult<bool> {
        if now_ticks >= self.state.file_sync_deadline && self.state.sd_on {
            self.state.file_sync_deadline = now_ticks + self.config.file_sync_interval;
            self.logger.sync()?;
            let _ = self.logger.rotate_if_needed(Some(rtc))?;
            self.logger.log_timestamp(rtc)?;
            Ok(true)
        } else {
            Ok(false)
        }
    }

    /// Execute a remote control command parsed from a UDP packet, updating application state
    /// and returning the response string to send back.
    pub fn execute_remote_command(
        &mut self,
        cmd: &crate::commands::Command,
        rtc: Option<&TimeStruct>,
    ) -> HalResult<alloc::string::String> {
        struct Handler<'a, D: EthernetDevice, S: LogSink> {
            app: &'a mut App<D, S>,
            rtc: Option<&'a TimeStruct>,
        }

        impl<'a, D: EthernetDevice, S: LogSink> crate::commands::CommandHandler for Handler<'a, D, S> {
            fn is_sd_enabled(&self) -> bool {
                self.app.is_sd_enabled()
            }
            fn set_sd_enabled(&mut self, enabled: bool) {
                self.app.set_sd_enabled(enabled);
            }
            fn is_eth_enabled(&self) -> bool {
                self.app.is_eth_enabled()
            }
            fn set_eth_enabled(&mut self, enabled: bool) {
                self.app.set_eth_enabled(enabled);
            }
            fn current_ip(&self) -> [u8; 4] {
                self.app.net.current_ip()
            }
            fn rtc_string(&self) -> Option<alloc::string::String> {
                self.rtc.map(|r| r.to_iso())
            }
            fn sync_storage(&mut self) -> Result<(), crate::hal::HalError> {
                self.app.logger.sync()
            }
            fn power_mask(&self) -> u8 {
                self.app.power_mask()
            }
            fn set_power_domain(
                &mut self,
                domain: crate::power::PowerDomain,
                on: bool,
            ) -> Result<(), crate::hal::HalError> {
                self.app.set_power_domain(domain, on);
                Ok(())
            }
            fn set_all_power(&mut self, on: bool) -> Result<(), crate::hal::HalError> {
                self.app.set_all_power(on);
                Ok(())
            }
            fn config_string(&self) -> Option<alloc::string::String> {
                Some(self.app.config_summary())
            }
            fn save_config(&mut self) -> Result<(), crate::hal::HalError> {
                let base = self.app.nvram.as_mut().map(|nv| nv.load_config());
                let cfg = self.app.export_nvram_config(base.as_ref());
                if let Some(ref mut nv) = self.app.nvram {
                    nv.save_config(&cfg)
                } else {
                    Err(crate::hal::HalError::Nack)
                }
            }
            fn reset_config(&mut self) -> Result<(), crate::hal::HalError> {
                let defaults = crate::nvram::NvramConfig::default_board();
                self.app.apply_nvram_config(&defaults);
                if let Some(ref mut nv) = self.app.nvram {
                    nv.save_config(&defaults)
                } else {
                    Ok(())
                }
            }
            fn request_reboot(&mut self) {
                self.app.request_reboot();
            }
            fn set_interval(
                &mut self,
                target: crate::commands::IntervalTarget,
                val: u64,
            ) -> Result<(), crate::hal::HalError> {
                self.app.set_interval(target, val);
                Ok(())
            }
            fn set_ip_config(
                &mut self,
                ip: [u8; 4],
                subnet: Option<[u8; 4]>,
                gateway: Option<[u8; 4]>,
            ) -> Result<(), crate::hal::HalError> {
                self.app.set_ip_config(ip, subnet, gateway);
                Ok(())
            }
            fn link_status_string(&self) -> Option<alloc::string::String> {
                Some(if self.app.phy_link_up() {
                    alloc::string::String::from("UP")
                } else {
                    alloc::string::String::from("DOWN")
                })
            }
            fn offline_count(&mut self) -> u32 {
                self.app
                    .nvram
                    .as_mut()
                    .map(|nv| nv.count_offline_records())
                    .unwrap_or(0)
            }
            fn offline_dump(&mut self, max: usize) -> alloc::vec::Vec<alloc::string::String> {
                self.offline_dump_range(0, max)
            }
            fn offline_dump_range(
                &mut self,
                offset: usize,
                max: usize,
            ) -> alloc::vec::Vec<alloc::string::String> {
                let Some(ref mut nv) = self.app.nvram else {
                    return alloc::vec::Vec::new();
                };
                nv.dump_offline_telemetry_range(offset, max)
                    .into_iter()
                    .map(|rec| {
                        if let Some(ts) = rec.timestamp {
                            format!("#{} [{}] {}", rec.sequence, ts.to_iso(), rec.data)
                        } else {
                            format!("#{} {}", rec.sequence, rec.data)
                        }
                    })
                    .collect()
            }
            fn offline_clear(&mut self) -> Result<(), crate::hal::HalError> {
                if let Some(ref mut nv) = self.app.nvram {
                    nv.clear_offline_telemetry()?;
                    self.app.offline_seq = 0;
                    Ok(())
                } else {
                    Err(crate::hal::HalError::Nack)
                }
            }
            fn ntp_server(&self) -> Option<[u8; 4]> {
                self.app.config.ntp_server
            }
            fn set_ntp_server(&mut self, ip: [u8; 4]) -> Result<(), crate::hal::HalError> {
                self.app.set_ntp_server(Some(ip));
                Ok(())
            }
            fn sync_ntp(
                &mut self,
                server: Option<[u8; 4]>,
            ) -> Result<[u8; 4], crate::hal::HalError> {
                let target = server
                    .or(self.app.config.ntp_server)
                    .unwrap_or_else(|| self.app.net.gateway());
                self.app.net.send_sntp_request(&target)?;
                Ok(target)
            }
        }

        let mut handler = Handler { app: self, rtc };
        Ok(crate::commands::execute_command(cmd, &mut handler))
    }

    /// Execute one comprehensive iteration of the application super-loop.
    pub fn step<'a>(&mut self, now_ticks: u64, inputs: SensorInputs<'a>) -> HalResult<StepReport> {
        let mut report = StepReport::default();

        // 1. Network polling (DHCP/ARP/ICMP/SNTP + packet dispatch)
        let rx_pkts = self.poll_network(now_ticks)?;
        report.network_polled = true;
        report.received_packets = rx_pkts.len();

        // 1a. Check if an SNTP time synchronization response arrived
        if let Some(synced) = self.net.pop_sntp_sync() {
            self.last_synced_rtc = Some(synced);
            report.sntp_synced = Some(synced);
        }

        // 1b. Periodic SNTP request if configured and interval elapsed
        if let Some(ntp_ip) = self.config.ntp_server {
            if self.config.ntp_sync_interval > 0
                && self.state.eth_on
                && self.phy_link_up
                && now_ticks >= self.state.ntp_sync_deadline
            {
                self.state.ntp_sync_deadline = now_ticks + self.config.ntp_sync_interval;
                let _ = self.net.send_sntp_request(&ntp_ip);
            }
        }

        // 1c. Remote command execution
        let effective_rtc = inputs.rtc.copied().or(self.last_synced_rtc);
        for pkt in &rx_pkts {
            if pkt.dest_port == self.config.command_port || pkt.dest_port == self.config.local_port
            {
                if let Ok(cmd_str) = pkt.as_str() {
                    let cmd = crate::commands::Command::parse(cmd_str);
                    let reply = self.execute_remote_command(&cmd, effective_rtc.as_ref())?;
                    self.net
                        .send_udp_reply(reply.as_bytes(), pkt, self.config.local_port)?;
                    report.commands_executed += 1;
                }
            }
        }

        // 2. Keypad scanning
        if let Some(keys) = inputs.keys {
            report.keys_scanned = self.scan_keys(now_ticks, keys);
        }

        // 3. Accelerometer telemetry & shock interrupt alert
        if let Some(ref sample) = inputs.acc {
            report.acc_emitted = self.emit_accelerometer(now_ticks, sample)?;
        }
        if let Some(ref shock) = inputs.shock {
            if let Some(alert) = self.alerts.check_hardware_shock(shock, inputs.rtc) {
                let rec = TelemetryRecord::Custom(alert.format_line());
                let _ = self.dispatch_record_with_rtc(&rec, inputs.rtc);
                report.alerts_generated += 1;
            }
        }

        // 4. Compass, GPS, and LED toggling
        if let (Some(ref compass), Some(gps)) = (inputs.compass, inputs.gps) {
            report.compass_gps_emitted = self.emit_compass_and_gps(now_ticks, compass, gps)?;
        }

        // 5. Temperature telemetry & safety threshold alerts
        if let Some((temp, pwr)) = inputs.temp {
            report.temp_emitted = self.emit_temperature(now_ticks, &temp, pwr)?;

            if let Some(alert) = self.alerts.check_battery(pwr, inputs.rtc) {
                let rec = TelemetryRecord::Custom(alert.format_line());
                let _ = self.dispatch_record_with_rtc(&rec, inputs.rtc);
                report.alerts_generated += 1;
            }

            for alert in self.alerts.check_temperatures(&temp, inputs.rtc) {
                let rec = TelemetryRecord::Custom(alert.format_line());
                let _ = self.dispatch_record_with_rtc(&rec, inputs.rtc);
                report.alerts_generated += 1;
            }
        }

        // 5b. External 1-Wire (DS18B20) temperature threshold alert
        if let Some(ext_temp) = inputs.ext_temp_c {
            if let Some(alert) = self.alerts.check_ext_temperature(ext_temp, inputs.rtc) {
                let rec = TelemetryRecord::Custom(alert.format_line());
                let _ = self.dispatch_record_with_rtc(&rec, inputs.rtc);
                report.alerts_generated += 1;
            }
        }

        // 5c. Sensor communication fault alert
        if let Some(sensor_name) = inputs.sensor_fault {
            let alert = self.alerts.report_sensor_fault(sensor_name, inputs.rtc);
            let rec = TelemetryRecord::Custom(alert.format_line());
            let _ = self.dispatch_record_with_rtc(&rec, inputs.rtc);
            report.alerts_generated += 1;
        }

        // 6. Barometric pressure telemetry
        if let Some(ref pressure) = inputs.pressure {
            report.pressure_emitted = self.emit_pressure(now_ticks, pressure)?;
        }

        // 7. Periodic SD sync & RTC timestamp
        if let Some(rtc) = inputs.rtc {
            report.file_synced = self.sync_storage(now_ticks, rtc)?;
        }

        Ok(report)
    }

    /// Internal dispatch routing a telemetry record to SD card, Ethernet, and/or offline NVRAM fallback.
    fn dispatch_record(&mut self, record: &TelemetryRecord) -> HalResult<()> {
        self.dispatch_record_with_rtc(record, None)
    }

    fn dispatch_record_with_rtc(
        &mut self,
        record: &TelemetryRecord,
        rtc: Option<&TimeStruct>,
    ) -> HalResult<()> {
        let mut sd_failed = false;
        let mut eth_failed = false;
        let mut sd_err = None;

        if self.state.sd_on {
            if let Err(e) = self.logger.log_record(record) {
                sd_failed = true;
                sd_err = Some(e);
            }
        }
        if self.state.eth_on && self.phy_link_up {
            let s = record.to_telemetry_string();
            if self
                .net
                .send_str(&s, self.config.local_port, self.config.remote_port)
                .is_err()
            {
                eth_failed = true;
            }
        }

        let need_offline_fallback = sd_failed
            || (!self.state.sd_on && (!self.state.eth_on || !self.phy_link_up || eth_failed));

        if need_offline_fallback {
            if let Some(ref mut nv) = self.nvram {
                let seq = self.offline_seq;
                self.offline_seq = self.offline_seq.wrapping_add(1);
                let _ = nv.log_offline_telemetry(seq, &record.to_telemetry_string(), rtc);
            }
        }

        if let Some(err) = sd_err {
            return Err(err);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hal::EthernetConfig;
    use crate::rtc::TimeStruct;
    use std::cell::RefCell;
    use std::collections::VecDeque;
    use std::rc::Rc;

    #[derive(Clone, Default)]
    struct MockEthernet {
        rx_queue: Rc<RefCell<VecDeque<Vec<u8>>>>,
        tx_frames: Rc<RefCell<Vec<Vec<u8>>>>,
    }

    impl EthernetDevice for MockEthernet {
        fn transmit(&mut self, packet: &[u8]) -> HalResult<()> {
            self.tx_frames.borrow_mut().push(packet.to_vec());
            Ok(())
        }

        fn receive(&mut self, buffer: &mut [u8]) -> HalResult<Option<usize>> {
            if let Some(pkt) = self.rx_queue.borrow_mut().pop_front() {
                let len = pkt.len().min(buffer.len());
                buffer[..len].copy_from_slice(&pkt[..len]);
                Ok(Some(len))
            } else {
                Ok(None)
            }
        }
    }

    #[derive(Clone, Default)]
    struct MockSink {
        lines: Rc<RefCell<Vec<String>>>,
        sync_count: Rc<RefCell<usize>>,
    }

    impl LogSink for MockSink {
        fn write_line(&mut self, line: &str) -> HalResult<()> {
            self.lines.borrow_mut().push(line.to_string());
            Ok(())
        }

        fn flush(&mut self) -> HalResult<()> {
            *self.sync_count.borrow_mut() += 1;
            Ok(())
        }
    }

    struct MockWatchdogFeed {
        bytes: Vec<u8>,
    }

    impl WatchdogFeed for MockWatchdogFeed {
        fn write_byte(&mut self, byte: u8) {
            self.bytes.push(byte);
        }
    }

    fn test_app() -> (App<MockEthernet, MockSink>, MockEthernet, MockSink) {
        let mock_eth = MockEthernet::default();
        let mock_sink = MockSink::default();

        let eth_cfg = EthernetConfig {
            mac_address: [0x00, 0x11, 0x22, 0x33, 0x44, 0x55],
            ip_address: [192, 168, 2, 101],
            subnet_mask: [255, 255, 255, 0],
            gateway: [192, 168, 2, 1],
            dhcp_enabled: false,
            phy_address: 1,
            rmii: true,
            speed_mbps: 100,
            full_duplex: true,
        };

        let net = NetworkStack::new(mock_eth.clone(), eth_cfg);
        let logger = DataLogger::new(mock_sink.clone());
        let config = AppConfig::default();

        let app = App::new(net, logger, config);
        (app, mock_eth, mock_sink)
    }

    fn sample_rtc() -> TimeStruct {
        TimeStruct {
            year: 2024,
            month: 11,
            day_of_month: 7,
            hour: 14,
            minute: 30,
            second: 15,
            ..Default::default()
        }
    }

    #[test]
    fn app_start_opens_logger_and_initializes_state() {
        let (mut app, _eth, sink) = test_app();
        let rtc = sample_rtc();

        app.start(100, &rtc).unwrap();

        assert!(app.is_sd_enabled());
        assert!(app.is_eth_enabled());
        assert_eq!(app.state().acc_deadline, 100 + DEFAULT_ACC_INTERVAL);

        let lines = sink.lines.borrow();
        assert_eq!(lines.len(), 1);
        assert!(lines[0].contains("Start logging ..."));
    }

    #[test]
    fn keypad_switches_toggle_sd_and_eth_correctly() {
        let (mut app, _eth, _sink) = test_app();
        app.start(0, &sample_rtc()).unwrap();

        // Initially both on
        assert!(app.is_sd_enabled());
        assert!(app.is_eth_enabled());

        // Press SW2 (disable SD)
        assert!(app.scan_keys(300, KEY_SW2));
        assert!(!app.is_sd_enabled());
        assert!(app.is_eth_enabled());

        // Release keys
        assert!(app.scan_keys(600, 0));

        // Press SW4 (disable ETH)
        assert!(app.scan_keys(900, KEY_SW4));
        assert!(!app.is_sd_enabled());
        assert!(!app.is_eth_enabled());

        // Release keys
        assert!(app.scan_keys(1200, 0));

        // Press SW1 (enable SD)
        assert!(app.scan_keys(1500, KEY_SW1));
        assert!(app.is_sd_enabled());
        assert!(!app.is_eth_enabled());

        // Release keys
        assert!(app.scan_keys(1800, 0));

        // Press SW3 (enable ETH)
        assert!(app.scan_keys(2100, KEY_SW3));
        assert!(app.is_sd_enabled());
        assert!(app.is_eth_enabled());

        // Release keys
        assert!(app.scan_keys(2400, 0));

        // Press SW5 (disable both)
        assert!(app.scan_keys(2700, KEY_SW5));
        assert!(!app.is_sd_enabled());
        assert!(!app.is_eth_enabled());
    }

    #[test]
    fn accelerometer_emission_dispatches_to_both_sd_and_udp() {
        let (mut app, eth, sink) = test_app();
        app.start(0, &sample_rtc()).unwrap();

        let acc = AccSample {
            x: 10,
            y: -20,
            z: 30,
        };

        // Before deadline (tick 4000 < 5000) -> should not emit
        let emitted = app.emit_accelerometer(4000, &acc).unwrap();
        assert!(!emitted);
        assert_eq!(sink.lines.borrow().len(), 1); // only header
        assert_eq!(eth.tx_frames.borrow().len(), 0);

        // At deadline (tick 5000) -> should emit
        let emitted = app.emit_accelerometer(5000, &acc).unwrap();
        assert!(emitted);

        // SD verified
        let lines = sink.lines.borrow();
        assert_eq!(lines.len(), 2);
        assert_eq!(lines[1], "Accelerometer-X10,Y-20,Z30*");

        // UDP frame verified
        let tx = eth.tx_frames.borrow();
        assert_eq!(tx.len(), 1);
        let frame = &tx[0];
        assert_eq!(frame[23], 0x11); // UDP
    }

    #[test]
    fn compass_and_gps_emission_toggles_led() {
        let (mut app, eth, sink) = test_app();
        app.start(0, &sample_rtc()).unwrap();

        let orientation = Orientation {
            heading: 120.5,
            pitch: 5.0,
            roll: -2.0,
        };
        let gps = GpsData::default();

        assert!(!app.led_state());

        let emitted = app.emit_compass_and_gps(5000, &orientation, &gps).unwrap();
        assert!(emitted);
        assert!(app.led_state()); // LED toggled

        // Both compass and GPS written to SD and transmitted over UDP
        assert_eq!(sink.lines.borrow().len(), 3);
        assert!(sink.lines.borrow()[1].starts_with("Compass-120.50,5.00,-2.00*"));
        assert!(sink.lines.borrow()[2].starts_with("GPS_time-"));
        assert_eq!(eth.tx_frames.borrow().len(), 2);
    }

    #[test]
    fn temperature_emission_dispatches_at_deadline() {
        let (mut app, eth, sink) = test_app();
        app.start(0, &sample_rtc()).unwrap();

        let temp = [22.5, 23.0, 24.5];
        let pwr = 12.0;

        let emitted = app.emit_temperature(3333, &temp, pwr).unwrap();
        assert!(emitted);

        let lines = sink.lines.borrow();
        assert_eq!(lines.len(), 2);
        assert_eq!(lines[1], "Temperature-22.5,23.0,24.5,12.0*");
        assert_eq!(eth.tx_frames.borrow().len(), 1);
    }

    #[test]
    fn pressure_emission_dispatches_at_deadline() {
        let (mut app, eth, sink) = test_app();
        app.start(0, &sample_rtc()).unwrap();

        let reading = PressureReading {
            pressure: 1013.2,
            temperature: 24.5,
        };

        // Before deadline (tick 4000 < 5000) -> should not emit
        let emitted = app.emit_pressure(4000, &reading).unwrap();
        assert!(!emitted);

        // At deadline (tick 5000) -> should emit
        let emitted = app.emit_pressure(5000, &reading).unwrap();
        assert!(emitted);

        let lines = sink.lines.borrow();
        assert_eq!(lines.len(), 2);
        assert_eq!(lines[1], "Pressure-1013.2,24.5*");
        assert_eq!(eth.tx_frames.borrow().len(), 1);
    }

    #[test]
    fn file_sync_storage_at_file_reload_time() {
        let (mut app, _eth, sink) = test_app();
        let rtc = sample_rtc();
        app.start(0, &rtc).unwrap();

        // At 50000 ticks -> sync + timestamp
        let synced = app.sync_storage(50000, &rtc).unwrap();
        assert!(synced);

        assert_eq!(*sink.sync_count.borrow(), 1);
        let lines = sink.lines.borrow();
        assert_eq!(lines.len(), 2);
        assert_eq!(lines[1], "2024-11-07 14:30:15  ");
    }

    #[test]
    fn comprehensive_step_execution() {
        let (mut app, _eth, sink) = test_app();
        let rtc = sample_rtc();
        app.start(0, &rtc).unwrap();

        let inputs = SensorInputs {
            keys: Some(0),
            acc: Some(AccSample { x: 1, y: 2, z: 3 }),
            compass: Some(Orientation::default()),
            gps: Some(&GpsData::default()),
            temp: Some(([20.0, 21.0, 22.0], 12.0)),
            pressure: Some(PressureReading {
                pressure: 1013.2,
                temperature: 24.5,
            }),
            rtc: Some(&rtc),
            ..Default::default()
        };

        // Advance to tick 50000 (triggers all periodic tasks)
        let report = app.step(50000, inputs).unwrap();

        assert!(report.network_polled);
        assert!(report.keys_scanned);
        assert!(report.acc_emitted);
        assert!(report.compass_gps_emitted);
        assert!(report.temp_emitted);
        assert!(report.pressure_emitted);
        assert!(report.file_synced);
        assert_eq!(report.received_packets, 0);

        // Multiple lines written to SD
        assert!(sink.lines.borrow().len() >= 6);
    }

    #[test]
    fn watchdog_feeding() {
        let (mut app, _eth, _sink) = test_app();
        let mut log = Vec::new();
        let mut wdt = crate::watchdog::Watchdog::new(|b| log.push(b));
        wdt.set_enabled(true);
        assert!(app.feed_watchdog(&mut wdt));
        assert_eq!(log, vec![0xAA, 0x55]);

        let mut hw = MockWatchdogFeed { bytes: Vec::new() };
        app.feed_watchdog_feed(&mut hw);
        assert_eq!(hw.bytes, vec![0xAA, 0x55]);
    }

    #[test]
    fn remote_command_execution_via_udp() {
        let (mut app, eth, _sink) = test_app();
        let rtc = sample_rtc();
        app.start(0, &rtc).unwrap();

        // Queue an incoming UDP packet containing "PING"
        let ep = crate::udp::Endpoint {
            local_mac: [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF],
            remote_mac: [0x00, 0x11, 0x22, 0x33, 0x44, 0x55],
            local_ip: [192, 168, 2, 50],
            remote_ip: [192, 168, 2, 101],
        };
        let frame = crate::udp::build_udp_frame(b"PING\r\n", 50000, 22223, &ep).unwrap();
        eth.rx_queue.borrow_mut().push_back(frame);

        let report = app.step(100, SensorInputs::default()).unwrap();
        assert_eq!(report.received_packets, 1);
        assert_eq!(report.commands_executed, 1);

        // Check reply transmitted
        let tx = eth.tx_frames.borrow();
        assert_eq!(tx.len(), 1);
        let reply_frame = &tx[0];
        let reply_view = crate::udp::parse_frame(reply_frame).unwrap();
        assert_eq!(reply_view.payload, b"PONG\r\n");
    }

    #[test]
    fn remote_power_and_config_commands() {
        let (mut app, _eth, _sink) = test_app();
        let rtc = sample_rtc();

        // 1. Initial power state
        assert_eq!(app.power_mask(), crate::power::DEFAULT_BOARD_POWER_MASK);

        // 2. Execute POWER GPS OFF
        let cmd = crate::commands::Command::PowerSet(crate::power::PowerDomain::Gps, false);
        let res = app.execute_remote_command(&cmd, Some(&rtc)).unwrap();
        assert_eq!(res, "OK POWER Gps OFF");
        assert_eq!(app.power_mask() & crate::power::GPS_ON_MASK, 0);

        // 3. Execute POWER ALL ON
        let cmd = crate::commands::Command::PowerAll(true);
        let res = app.execute_remote_command(&cmd, Some(&rtc)).unwrap();
        assert_eq!(res, "OK POWER ALL ON");
        assert_eq!(app.power_mask(), 0xFF);

        // 4. Execute CONFIG GET
        let cmd = crate::commands::Command::ConfigGet;
        let res = app.execute_remote_command(&cmd, Some(&rtc)).unwrap();
        assert!(res.starts_with("CONFIG ip=192.168.2.101"));

        // 5. Execute REBOOT
        assert!(!app.is_reboot_requested());
        let cmd = crate::commands::Command::Reboot;
        let res = app.execute_remote_command(&cmd, Some(&rtc)).unwrap();
        assert_eq!(res, "OK REBOOTING");
        assert!(app.is_reboot_requested());

        // 6. Test NVRAM import & export
        let mut nvram = crate::nvram::NvramConfig::default_board();
        nvram.ip = [10, 0, 0, 99];
        nvram.acc_interval = 2500;
        app.apply_nvram_config(&nvram);
        assert_eq!(app.net().current_ip(), [10, 0, 0, 99]);
        assert_eq!(app.config.acc_interval, 2500);

        let exported = app.export_nvram_config(None);
        assert_eq!(exported.ip, [10, 0, 0, 99]);
        assert_eq!(exported.acc_interval, 2500);

        // 7. Test SET INTERVAL command
        let cmd = crate::commands::Command::SetInterval(crate::commands::IntervalTarget::Acc, 1234);
        let res = app.execute_remote_command(&cmd, Some(&rtc)).unwrap();
        assert_eq!(res, "OK INTERVAL Acc 1234");
        assert_eq!(app.config().acc_interval, 1234);

        // 8. Test SET IP command
        let cmd = crate::commands::Command::SetIp {
            ip: [192, 168, 5, 20],
            subnet: Some([255, 255, 0, 0]),
            gateway: Some([192, 168, 5, 1]),
        };
        let res = app.execute_remote_command(&cmd, Some(&rtc)).unwrap();
        assert_eq!(res, "OK IP 192.168.5.20");
        assert_eq!(app.net().current_ip(), [192, 168, 5, 20]);
        assert_eq!(app.net().subnet_mask(), [255, 255, 0, 0]);
        assert_eq!(app.net().gateway(), [192, 168, 5, 1]);
    }

    #[test]
    fn alert_generation_on_undervoltage_and_overtemperature() {
        let (mut app, _eth, sink) = test_app();
        let rtc = sample_rtc();
        app.start(0, &rtc).unwrap();

        // Feed an undervoltage (10.2V < 10.8V) and over-temperature (65.0C > 60.0C)
        let inputs = SensorInputs {
            temp: Some(([22.0, 65.0, 24.0], 10.2)),
            rtc: Some(&rtc),
            ..Default::default()
        };

        let report = app.step(3500, inputs).unwrap();
        assert!(report.temp_emitted);
        assert_eq!(report.alerts_generated, 2); // 1 low voltage + 1 over temp

        let lines = sink.lines.borrow();
        let text = lines.join("\n");
        assert!(text.contains("ALERT: LOW_VOLTAGE 10.20V"));
        assert!(text.contains("ALERT: OVER_TEMP ch1=65.0C"));
    }

    #[test]
    fn nvram_commands_and_offline_fallback_work_through_app() {
        let (mut app, _eth, _sink) = test_app();
        let nvram = crate::nvram::NvramManager::new(crate::nvram::InMemoryNvram::default());
        app.attach_nvram(nvram);

        let rtc = sample_rtc();
        app.start(0, &rtc).unwrap();

        // Modify interval and save to NVRAM via command
        let _ = app
            .execute_remote_command(
                &crate::commands::Command::SetInterval(crate::commands::IntervalTarget::Acc, 777),
                Some(&rtc),
            )
            .unwrap();
        assert_eq!(
            app.execute_remote_command(&crate::commands::Command::ConfigSave, Some(&rtc))
                .unwrap(),
            "OK CONFIG SAVED"
        );

        // Disable SD and bring PHY link down -> telemetry should fall back to offline NVRAM buffer
        app.set_sd_enabled(false);
        app.set_phy_link_up(false);
        let inputs = SensorInputs {
            acc: Some(AccSample {
                x: 11,
                y: 22,
                z: 33,
            }),
            rtc: Some(&rtc),
            ..Default::default()
        };
        let report = app.step(5000, inputs).unwrap();
        assert!(report.acc_emitted);

        // Remote OFFLINE COUNT and OFFLINE DUMP should return actual stored record!
        assert_eq!(
            app.execute_remote_command(&crate::commands::Command::OfflineCount, Some(&rtc))
                .unwrap(),
            "OFFLINE count=1"
        );
        let dumped = app
            .execute_remote_command(&crate::commands::Command::OfflineDump(Some(5)), Some(&rtc))
            .unwrap();
        assert!(dumped.contains("Accelerometer-X11,Y22,Z33*"));

        // Clear offline buffer
        assert_eq!(
            app.execute_remote_command(&crate::commands::Command::OfflineClear, Some(&rtc))
                .unwrap(),
            "OK OFFLINE CLEARED"
        );
        assert_eq!(
            app.execute_remote_command(&crate::commands::Command::OfflineCount, Some(&rtc))
                .unwrap(),
            "OFFLINE count=0"
        );

        // CONFIG RESET restores defaults
        assert_eq!(
            app.execute_remote_command(&crate::commands::Command::ConfigReset, Some(&rtc))
                .unwrap(),
            "OK CONFIG RESET TO DEFAULTS"
        );
        assert_ne!(app.config().acc_interval, 777);
    }

    #[test]
    fn shock_ext_temp_and_sensor_fault_alerts_in_step() {
        let (mut app, _eth, sink) = test_app();
        let rtc = sample_rtc();
        app.start(0, &rtc).unwrap();

        let inputs = SensorInputs {
            shock: Some(ShockEvent {
                active: true,
                x_high: true,
                y_high: false,
                z_high: true,
            }),
            ext_temp_c: Some(72.5),
            sensor_fault: Some("DS18B20"),
            rtc: Some(&rtc),
            ..Default::default()
        };

        let report = app.step(1000, inputs).unwrap();
        assert_eq!(report.alerts_generated, 3);

        let text = sink.lines.borrow().join("\n");
        assert!(text.contains("ALERT: SHOCK_INT X=1 Y=0 Z=1*"));
        assert!(text.contains("ALERT: OVER_TEMP ch3=72.5C"));
        assert!(text.contains("ALERT: SENSOR_FAULT DS18B20*"));
    }

    #[test]
    fn sntp_remote_sync_and_automatic_poll_updates_report() {
        let (mut app, eth, _sink) = test_app();
        app.start(0, &sample_rtc()).unwrap();

        // Set NTP server remotely via command
        let res = app
            .execute_remote_command(&crate::commands::Command::SetNtp([192, 168, 2, 10]), None)
            .unwrap();
        assert_eq!(res, "OK NTP 192.168.2.10");

        // Trigger immediate sync
        let res = app
            .execute_remote_command(&crate::commands::Command::TimeSync(None), None)
            .unwrap();
        assert_eq!(res, "OK NTP SYNC 192.168.2.10");
        assert_eq!(eth.tx_frames.borrow().len(), 1);

        // Push simulated SNTP response into RX queue
        let mut ntp_resp = [0u8; 48];
        ntp_resp[0] = 0x24;
        ntp_resp[1] = 2;
        let ntp_time: u32 = (1_731_023_130u64 + crate::sntp::NTP_TO_UNIX_SECONDS) as u32;
        ntp_resp[40..44].copy_from_slice(&ntp_time.to_be_bytes());
        let ep = crate::udp::Endpoint {
            local_mac: [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF],
            remote_mac: [0x00, 0x11, 0x22, 0x33, 0x44, 0x55],
            local_ip: [192, 168, 2, 10],
            remote_ip: [192, 168, 2, 101],
        };
        let frame = crate::udp::build_udp_raw_frame(&ntp_resp, 123, 123, &ep).unwrap();
        eth.rx_queue.borrow_mut().push_back(frame);

        let report = app.step(500, SensorInputs::default()).unwrap();
        let synced = report.sntp_synced.expect("sntp sync event in StepReport");
        assert_eq!(synced.year, 2024);
        assert_eq!(synced.month, 11);
        assert_eq!(synced.day_of_month, 7);
        assert_eq!(app.last_synced_rtc(), Some(synced));
    }
}
