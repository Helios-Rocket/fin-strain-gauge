#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]

use core::fmt::Write as CWrite;

use alloc::format;
use defmt::{error, info, warn};
use esp_firmware::fin_driver::Fins;
use esp_firmware::logging::Logger;
use esp_firmware::lsm::Lsm;
use esp_firmware::mpl::Mpl;
use esp_firmware::now_ms;
use esp_firmware::sd::{pins::PinsBuilder as SdPinsBuilder, SdHost};
use esp_hal::analog::adc::{Adc, AdcConfig};
use esp_hal::clock::CpuClock;
use esp_hal::delay::Delay;
use esp_hal::gpio::{Level, Output, OutputConfig, Pin};
use esp_hal::i2c::master::I2c;
use esp_hal::spi::{
    master::{Config, Spi},
    Mode,
};
use esp_hal::time::{Duration, Instant, Rate};
use esp_hal::timer::timg::TimerGroup;
use esp_hal::uart::{self, Uart};
use esp_hal::{i2c, main, ram};
use esp_networking::{CommandResponse, Message, MessageType, RemoteCommand};
use esp_radio::esp_now::PeerInfo;
use esp_radio::wifi::{self, WifiController};
use fatfs::{FileSystem, FsOptions, Write};
use panic_rtt_target as _;
use postcard::{from_bytes, to_slice};
use shared::remote_commands::{self, REMOTE_HEADER};
use static_cell::StaticCell;

extern crate alloc;

// This creates a default app-descriptor required by the esp-idf bootloader.
// For more information see: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/app_image_format.html#application-description>
esp_bootloader_esp_idf::esp_app_desc!();

static FS: StaticCell<Option<FileSystem<SdHost<'static>>>> = StaticCell::new();

#[main]
fn main() -> ! {
    rtt_target::rtt_init_defmt!();

    esp_alloc::heap_allocator!(#[ram(reclaimed)] size: 64 * 1024);
    esp_alloc::heap_allocator!(size: 64 * 1024);

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let mut p = esp_hal::init(config);

    let mut led = Output::new(p.GPIO2, Level::Low, OutputConfig::default());

    // let delay = Delay::new();

    // loop {
    //     delay.delay_millis(200);
    //     info!("toggle");
    //     led.toggle();
    // }

    // let mut led = Output::new(p.GPIO2, Level::Low, OutputConfig::default());
    // let mut led2 = Output::new(p.GPIO2, Level::Low, OutputConfig::default());

    let mut fin_controller = Fins::new(
        p.UART1,
        p.GPIO_DEDICATED,
        p.PCNT0_UNIT0,
        p.PCNT0_UNIT1,
        p.PCNT0_UNIT2,
        p.PCNT0_UNIT3,
        p.GPIO4.degrade(),
        p.GPIO5.degrade(),
        p.GPIO6.degrade(),
        p.GPIO7.degrade(),
        p.GPIO15.degrade(),
        p.GPIO16.degrade(),
        p.GPIO18.degrade(),
        p.GPIO8.degrade(),
    )
    .expect("Failed to setup fins");

    let spi = Spi::new(
        p.SPI2,
        Config::default()
            .with_frequency(Rate::from_mhz(1))
            .with_mode(Mode::_0),
    )
    .unwrap()
    .with_sck(p.GPIO38)
    .with_mosi(p.GPIO37)
    .with_miso(p.GPIO36);
    // .with_cs(p.GPIO39);

    let i2c = I2c::new(
        p.I2C0,
        i2c::master::Config::default().with_frequency(Rate::from_khz(100)),
    )
    .unwrap()
    .with_scl(p.GPIO40)
    .with_sda(p.GPIO41);

    let mut lsm = Lsm::new(spi, p.GPIO39);
    // let mut mpl = Mpl::new(i2c);

    // let delay = Delay::new();
    // let mut buf = [0u8; 1];

    // loop {
    //     delay.delay_millis(500);
    //     led.toggle();
    //     mpl.read_register(0x0c, &mut buf);
    //     info!("{:x}", buf[0]);
    // }
    let mut sd = SdHost::new(
        &p.SYSTEM,
        p.SDHOST,
        SdPinsBuilder::default()
            .with_clk(p.GPIO13)
            .with_cmd(p.GPIO14)
            .with_data(0, p.GPIO12)
            .with_data(1, p.GPIO11)
            .with_data(2, p.GPIO47)
            .with_data(3, p.GPIO21)
            .build(),
    );

    // let mut adc1_config = AdcConfig::new();
    // let mut adc1_pin1 = adc1_config.enable_pin(p.GPIO1, esp_hal::analog::adc::Attenuation::_0dB);
    // let mut adc1_pin2 = adc1_config.enable_pin(p.GPIO2, esp_hal::analog::adc::Attenuation::_0dB);
    // let mut adc1 = Adc::new(p.ADC1, adc1_config);
    // let mut remote_start1_en = Output::new(p.GPIO9, Level::High, OutputConfig::default());
    // let mut remote_start2_en = Output::new(p.GPIO10, Level::High, OutputConfig::default());

    let has_sd = match sd.init() {
        Ok(_) => true,
        Err(_e) => {
            warn!("No SD card found!");
            false
        }
    };

    let fs = FS.init(None);
    let log_file;
    let mut lsm_log_file = None;
    let mut baro_log_file = None;
    let mut pcnt_log_file = None;
    let mut logger = Logger::default();

    if has_sd {
        *fs = FileSystem::new(sd, FsOptions::new().update_accessed_date(false)).ok();
    }
    if let Some(fs) = fs {
        let root_dir = fs.root_dir();

        log_file = root_dir
            .create_file("log.txt")
            .inspect_err(|_e| logger.warn(format_args!("Unable to create or open log.txt")))
            .ok();

        if let Some(mut f) = log_file {
            // Don't really care if this errors
            #[allow(unused_must_use)]
            f.truncate();

            logger.with_file(f);
        }

        lsm_log_file = root_dir
            .create_file("lsm_data.csv")
            .inspect_err(|_e| logger.warn(format_args!("Unable to create or open lsm_data.csv")))
            .ok();
        baro_log_file = root_dir
            .create_file("baro_data.csv")
            .inspect_err(|_e| logger.warn(format_args!("Unable to create or open baro_data.csv")))
            .ok();
        pcnt_log_file = root_dir
            .create_file("pulses.csv")
            .inspect_err(|_e| logger.warn(format_args!("Unable to create or open pulses.csv")))
            .ok();
    }

    let timg0 = TimerGroup::new(p.TIMG0);
    esp_rtos::start(timg0.timer0);

    let wifi_controller = WifiController::new(
        p.WIFI,
        wifi::ControllerConfig::default().with_country_info(*b"US"),
    )
    .expect("init wifi");
    let mut esp_now = wifi_controller.esp_now();
    esp_now.set_channel(11).unwrap();
    // let mut wifi = Wifi::new(&wifi_controller);

    let mut lsm_last_read = Instant::now();
    // let mut last_fin_comms = Instant::now();
    // let mut wifi_last_send = Instant::now();

    led.set_high();
    let mut seq = 1;
    let mut wifi_buf = [0_u8; 4096];

    loop {
        if let Some(r) = esp_now.receive() {
            match from_bytes::<Message>(r.data()) {
                Ok(message) => {
                    if !esp_now.peer_exists(&r.info.src_address) {
                        esp_now
                            .add_peer(PeerInfo {
                                interface: esp_radio::esp_now::EspNowWifiInterface::Station,
                                peer_address: r.info.src_address,
                                lmk: None,
                                channel: None,
                                encrypt: false,
                            })
                            .unwrap();
                    }

                    if let Some((resp, addr)) = match message.ty {
                        esp_networking::MessageType::Rollcall => Some((
                            Message::new(seq, message.seq, MessageType::Join(*b"FIN")),
                            r.info.src_address,
                        )),
                        esp_networking::MessageType::Command(remote_command) => {
                            if let RemoteCommand::FinCommand(cmd, fins) = remote_command {
                                match cmd {
                                    esp_networking::FinCommand::EraseFinFlashes => {
                                        fin_controller.erase_fin_flashes(fins);
                                    }
                                    esp_networking::FinCommand::ArmFins => {
                                        fin_controller.start_fins();
                                    }
                                    esp_networking::FinCommand::DisarmFins => {
                                        fin_controller.stop_fins();
                                    }
                                    esp_networking::FinCommand::FinStatus => {
                                        info!("{:?}", fin_controller.get_fin_status());
                                    }
                                }
                                Some((
                                    Message::new(
                                        seq,
                                        message.seq,
                                        MessageType::Command(RemoteCommand::FinResponse(
                                            [Some(CommandResponse::Ok); 4],
                                        )),
                                    ),
                                    r.info.src_address,
                                ))
                            } else {
                                None
                            }
                        }
                        esp_networking::MessageType::Forward { inner, from, to } => {
                            unimplemented!()
                        }
                        _ => None,
                    } {
                        seq += 1;
                        let data = to_slice(&resp, &mut wifi_buf).unwrap();

                        esp_now.send(&addr, data).unwrap().wait().unwrap();
                    }
                }
                Err(e) => {
                    defmt::warn!("Failed to deserialize: {:?} ({:?})", r.data(), e);
                }
            }
        }
        // let n = wifi.receive_data(&mut wifi_buf);
        // if n > 0 {
        //     if n > REMOTE_HEADER.len() && &wifi_buf[0..REMOTE_HEADER.len()] == REMOTE_HEADER {
        //         use remote_commands::Command;
        //         if let Ok(cmd) = Command::try_from(wifi_buf[REMOTE_HEADER.len()]) {
        //             let resp = match cmd {
        //                 Command::EraseFinFlashes => {
        //                     if let Some(idle) = fins_idle.as_ref() {
        //                         &format!("{:?}", fin_controller.erase_fin_flashes(idle))
        //                     } else {
        //                         "Not erasing fins: must be idle (stopped) first"
        //                     }
        //                 }
        //                 Command::ArmFins => {
        //                     if let Some(idle) = fins_idle.take() {
        //                         let (started, errs) = fin_controller.start_fins(idle);
        //                         fins_started = Some(started);
        //                         &format!("{:?}", errs)
        //                     } else {
        //                         "Not starting fins: must be idle (stopped) first"
        //                     }
        //                 }
        //                 Command::DisarmFins => {
        //                     if let Some(started) = fins_started.take() {
        //                         fins_idle = Some(fin_controller.stop_fins(started));
        //                         "Ok"
        //                     } else {
        //                         "Not stopping fins: must be started first"
        //                     }
        //                 }
        //                 Command::FinStatus => {
        //                     if let Some(idle) = fins_idle.as_ref() {
        //                         &format!(
        //                             "{} {:?}",
        //                             fin_controller.get_blocks_written(0),
        //                             fin_controller.get_fin_status(idle)
        //                         )
        //                     } else {
        //                         "Not querying fins: must be idle (stopped) first"
        //                     }
        //                 }
        //                 _ => "Unimplemented",
        //             };

        //             wifi.send_response(resp.as_bytes());
        //         } else {
        //             // TODO: actually handle this with nested enums or smth
        //             warn!("Got remote command, but it is not intended for us");
        //         }
        //     } else {
        //         warn!("Got wifi data, but it is not a remote command");
        //     }
        // }

        // wifi.receive_data();
        // if wifi_last_send.elapsed() >= Duration::from_secs(1) {
        //     wifi_last_send = Instant::now();
        //     wifi.send_data();
        // }
        if lsm_last_read.elapsed() >= Duration::from_millis(250) {
            // logger.info(format_args!("log lsm"));
            lsm_last_read = Instant::now();
            // if let Some(f) = lsm_log_file.as_mut() {
            // #[allow(unused_must_use)]
            // info!("{} {:?}\n", now_ms!(), lsm.read_lsm().1);
            led.toggle();

            // #[allow(unused_must_use)]
            // f.flush();
            // }
        }

        // info!(
        //     "Remote Start 1: Pin Level: {}, Current: {}",
        //     remote_start1_en.output_level(),
        //     1100.0 / 4096.0 * (((adc1.read_blocking(&mut adc1_pin1) << 4) as i16) >> 4) as f32
        //         / 20.0
        // );
        // info!(
        //     "Remote Start 2: Pin Level: {}, Current: {}",
        //     remote_start2_en.output_level(),
        //     1100.0 / 4096.0 * (((adc1.read_blocking(&mut adc1_pin2) << 4) as i16) >> 4) as f32
        //         / 20.0
        // );
    }
}
