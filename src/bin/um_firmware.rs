//! Bare-metal firmware entry point for the LPC1768 (Cortex-M3).
//!
//! This is the real `no_std` binary that gets flashed to hardware.
//! Build with:  cargo make release  (or cargo make debug)

#![cfg_attr(all(feature = "firmware", target_arch = "arm", not(test)), no_std)]
#![cfg_attr(all(feature = "firmware", target_arch = "arm", not(test)), no_main)]

#[cfg(all(feature = "firmware", target_arch = "arm", not(test)))]
extern crate alloc;

#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use cortex_m_rt::entry;
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use embedded_alloc::LlffHeap as Heap;
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use embedded_sdmmc::{SdCard, VolumeManager};
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use um_rust::accelerometer::Accelerometer;
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use um_rust::app::{App, AppConfig, SensorInputs};
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use um_rust::compass::Compass;
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use um_rust::eeprom::Eeprom;
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use um_rust::gps::GpsReceiver;
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use um_rust::hal::{EthernetConfig, MonotonicClock, StorageConfig};
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use um_rust::keys::Keypad;
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use um_rust::leds::{Led, LedManager};
#[cfg(all(feature = "firmware", target_arch = "arm", not(test)))]
use um_rust::lpc17xx::read_device_uid;
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use um_rust::lpc17xx::{
    local_mac_from_uid, should_provision_device_mac, GpioBlock, Lpc17xxPeripherals, Lpc17xxPin,
    Lpc17xxRtc, Lpc17xxSpiDevice, GPIO0_BASE, GPIO1_BASE, GPIO2_BASE,
};
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use um_rust::net_stack::NetworkStack;
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use um_rust::nvram::NvramManager;
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use um_rust::phy::{Dp83848, DP83848_DEFAULT_ADDR};
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use um_rust::power::PowerManager;
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use um_rust::storage::{LogRotationPolicy, RtcTimeSource, SdLogSink};
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use um_rust::telemetry::DataLogger;
#[allow(unused_imports)]
#[cfg(any(feature = "firmware", test))]
use um_rust::temperature::TemperatureSensor;

#[cfg(all(feature = "firmware", target_arch = "arm", not(test)))]
#[global_allocator]
static HEAP: Heap = Heap::empty();

/// Size of the heap in bytes. Adjust based on available RAM.
#[cfg(all(feature = "firmware", target_arch = "arm", not(test)))]
const HEAP_SIZE: usize = 8192;

/// Advanced panic handler for LPC1768 bare-metal runtime.
///
/// Illuminates fatal fault indicator LEDs (LED3 and LED4), disables interrupts,
/// and halts the core in a low-power WFI loop.
#[cfg(all(feature = "firmware", target_arch = "arm", not(test)))]
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    // 1. Immediately drive LEDs: LED3 and LED4 high to signal fatal fault / HardFault
    unsafe {
        use um_rust::leds::LedDriver;
        let mut leds = um_rust::lpc17xx::Lpc17xxLedDriver::hardware();
        leds.init_pins();
        let _ = leds.set_led(Led::Led3, true); // LED3 on P4.28
        let _ = leds.set_led(Led::Led4, true); // LED4 on P4.29
    }

    // 2. Disable interrupts to prevent nested exception handling
    cortex_m::interrupt::disable();

    // 3. Halt processor in low-power WFI state with LED indicator active
    loop {
        cortex_m::asm::wfi();
    }
}

#[cfg(any(test, not(target_arch = "arm")))]
fn main() {}

#[cfg(all(feature = "firmware", target_arch = "arm", not(test)))]
#[entry]
fn main() -> ! {
    // Initialise the heap allocator with a static buffer.
    {
        static mut HEAP_MEM: [u8; HEAP_SIZE] = [0; HEAP_SIZE];
        #[allow(static_mut_refs)]
        unsafe {
            HEAP.init(HEAP_MEM.as_mut_ptr() as usize, HEAP_SIZE);
        }
    }

    // 1. Initialise LPC1768 hardware peripheral wrappers
    let mut periph = unsafe { Lpc17xxPeripherals::hardware() };
    periph.leds.init_pins();
    periph.adc.init(4);
    periph.i2c.init(24_000_000, 100_000);

    // 2. Power up default sensor rails (GPIO2.0..7)
    let mut power = match PowerManager::with_default_board_power(periph.power_port) {
        Ok(p) => p,
        Err(_) => loop {
            cortex_m::asm::wfi();
        },
    };

    // 3. Status signaling (turn on heartbeat LED)
    let mut leds = LedManager::new(periph.leds);
    let _ = leds.on(Led::Led2);

    // 4. Initialise real-time clock and read boot time
    let rtc_time = periph.rtc.current_time();

    // 5. Initialise PHY link check before moving EMAC into network stack
    let initial_phy_link = {
        let mut phy = Dp83848::new(&mut periph.emac, DP83848_DEFAULT_ADDR);
        phy.is_link_up().unwrap_or(true)
    };

    // 6. Wire SD card FAT logger via embedded-sdmmc over SSP + Timer delay
    let sd_cs = unsafe { Lpc17xxPin::from_raw(GPIO0_BASE as *mut GpioBlock, 16) };
    let sd_spi = Lpc17xxSpiDevice::new(periph.ssp, sd_cs);
    let sd_card = SdCard::new(sd_spi, periph.timer);
    let rtc_for_sd = unsafe { Lpc17xxRtc::hardware() };
    let vm = VolumeManager::new(sd_card, RtcTimeSource::new(move || rtc_for_sd.peek_time()));
    let sd_sink = SdLogSink::with_config(vm, &StorageConfig::default())
        .with_rotation_policy(LogRotationPolicy::Daily);

    // 7. Load persistent settings from NVRAM EEPROM and attach backend to App
    let eeprom_cs = unsafe { Lpc17xxPin::from_raw(GPIO0_BASE as *mut GpioBlock, 6) };
    let eeprom = Eeprom::new(Lpc17xxSpiDevice::new(periph.ssp, eeprom_cs));
    let mut nvram = NvramManager::new(eeprom);
    let mut config = nvram.load_config();
    if should_provision_device_mac(config.mac) {
        let uid = cortex_m::interrupt::free(|_| unsafe { read_device_uid() })
            .unwrap_or_else(|_| panic!("LPC1768 IAP Read UID failed"));
        config.mac = local_mac_from_uid(uid);
        if nvram.save_config(&config).is_err() {
            panic!("failed to persist the UID-derived MAC address");
        }
    }
    let _ = nvram.increment_boot_count();

    let mut eth_config = EthernetConfig::default();
    eth_config.mac_address = config.mac;
    let net = NetworkStack::new(periph.emac, eth_config);
    let logger = DataLogger::new(sd_sink);
    let mut app = App::new(net, logger, AppConfig::default());
    app.set_phy_link_up(initial_phy_link);
    app.apply_nvram_config(&config);
    app.attach_nvram(nvram);

    // 8. Sensor & HMI drivers
    let mut gps = GpsReceiver::new();
    let mut temp_sensor = TemperatureSensor::new();
    let mut compass = Compass::new(periph.i2c);
    let acc_cs = unsafe { Lpc17xxPin::from_raw(GPIO1_BASE as *mut GpioBlock, 21) };
    let mut acc = Accelerometer::new(Lpc17xxSpiDevice::new(periph.ssp, acc_cs));
    let _ = acc.configure();
    let _ = acc.configure_shock_detection(2.5, 2);

    let mut keypad = Keypad::new(
        unsafe { Lpc17xxPin::from_raw(GPIO2_BASE as *mut GpioBlock, 10) },
        unsafe { Lpc17xxPin::from_raw(GPIO2_BASE as *mut GpioBlock, 11) },
        unsafe { Lpc17xxPin::from_raw(GPIO2_BASE as *mut GpioBlock, 12) },
        unsafe { Lpc17xxPin::from_raw(GPIO2_BASE as *mut GpioBlock, 13) },
        unsafe { Lpc17xxPin::from_raw(GPIO0_BASE as *mut GpioBlock, 22) },
    );

    let _ = app.start(0, &rtc_time);

    // 9. Super-loop execution
    let mut last_link_check = 0u64;
    let mut timer = periph.timer;
    loop {
        let now_ticks = timer.now_us();

        // Feed hardware watchdog on every loop iteration
        app.feed_watchdog_feed(&mut periph.watchdog);

        // Drain GPS NMEA stream from UART FIFO
        gps.poll(&mut periph.uart);

        // Periodic PHY link status monitor
        if now_ticks.saturating_sub(last_link_check) >= app.config().link_interval {
            last_link_check = now_ticks;
            let mut phy = Dp83848::new(app.net_mut().device_mut(), DP83848_DEFAULT_ADDR);
            if let Ok(up) = phy.is_link_up() {
                app.set_phy_link_up(up);
            }
        }

        // Read onboard sensors
        temp_sensor.update(&mut periph.adc);
        let acc_sample = acc.read_sample().ok();
        let shock_event = acc.read_shock_event().ok().flatten();
        let compass_sample = compass.read().ok();
        let keys_mask = keypad.read().ok();
        let now_rtc = periph.rtc.current_time();

        let inputs = SensorInputs {
            keys: keys_mask,
            acc: acc_sample,
            shock: shock_event,
            compass: compass_sample,
            gps: Some(gps.data()),
            temp: Some((temp_sensor.temp, temp_sensor.power_volt)),
            rtc: Some(&now_rtc),
            ..Default::default()
        };

        if let Ok(report) = app.step(now_ticks, inputs) {
            if let Some(synced) = report.sntp_synced {
                periph.rtc.set_time(&synced);
            }
        }

        // Synchronize hardware GPIO power rails and LED2 heartbeat
        if power.current_mask() != app.power_mask() {
            let _ = power.set_mask(app.power_mask());
        }
        let _ = if app.led_state() {
            leds.on(Led::Led2)
        } else {
            leds.off(Led::Led2)
        };

        // Check if remote UDP command requested a reboot
        if app.is_reboot_requested() {
            cortex_m::peripheral::SCB::sys_reset();
        }

        cortex_m::asm::wfi();
    }
}
