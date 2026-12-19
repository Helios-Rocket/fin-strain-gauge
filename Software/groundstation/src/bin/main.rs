#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use core::fmt::Write;
use core::intrinsics::copy;

use alloc::format;
use embedded_io::Read;
use esp_backtrace as _;
use esp_hal::clock::CpuClock;
use esp_hal::main;
use esp_hal::timer::timg::TimerGroup;
use esp_hal::usb_serial_jtag::UsbSerialJtag;
use esp_networking::{FrontendCommand, FrontendResponse, Message};
use esp_radio::esp_now::{BROADCAST_ADDRESS, PeerInfo};
use esp_radio::wifi::{ControllerConfig, CountryInfo};
use heapless::index_map::FnvIndexMap;
use log::info;
use postcard::heapless_v0_9::to_vec;
use postcard::{from_bytes, to_slice};

extern crate alloc;

#[derive(Debug)]
struct HeliosPeer {
    seq: u32,
    last_ack: u32,
    next_ack: u32,
}

// This creates a default app-descriptor required by the esp-idf bootloader.
// For more information see: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/app_image_format.html#application-description>
esp_bootloader_esp_idf::esp_app_desc!();

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[main]
fn main() -> ! {
    // generator version: 1.3.0
    // generator parameters: --chip esp32 -o esp32-wroom-32e -o unstable-hal -o alloc -o wifi -o log -o esp-backtrace

    esp_println::logger::init_logger_from_env();

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let p = esp_hal::init(config);

    // The following pins are used to bootstrap the chip. They are available
    // for use, but check the datasheet of the module for more information on them.
    // - GPIO0
    // - GPIO2
    // - GPIO5
    // - GPIO12
    // - GPIO15
    // These GPIO pins are in use by some feature of the module and should not be used.
    let _ = p.GPIO6;
    let _ = p.GPIO7;
    let _ = p.GPIO8;
    let _ = p.GPIO9;
    let _ = p.GPIO10;
    let _ = p.GPIO11;
    let _ = p.GPIO16;
    let _ = p.GPIO20;

    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 66320);

    let timg0 = TimerGroup::new(p.TIMG0);
    let sw_interrupt = esp_hal::interrupt::software::SoftwareInterruptControl::new(p.SW_INTERRUPT);
    esp_rtos::start(timg0.timer0, sw_interrupt.software_interrupt0);
    let (mut _wifi_controller, interfaces) = esp_radio::wifi::new(
        p.WIFI,
        ControllerConfig::default().with_country_info(CountryInfo::from(*b"US")),
    )
    .expect("Failed to initialize Wi-Fi controller");

    let mut usb = UsbSerialJtag::new(p.USB_DEVICE);

    let mut esp_now = interfaces.esp_now;
    esp_now.set_channel(11).unwrap();

    let mut uart_buf = [0_u8; 4096];
    let mut idx = 0;
    let mut length = None;
    let mut wifi_buf = [0_u8; 4096];

    let mut peers = FnvIndexMap::<[u8; 6], HeliosPeer, 2>::new();

    loop {
        let Ok(n) = usb.read(&mut uart_buf[idx..]);
        idx += n;
        if length.is_none() && idx >= 4 {
            length = Some(u32::from_le_bytes(uart_buf[0..4].try_into().unwrap()) as usize);
        }
        if let Some(len) = length
            && idx >= len + 4
        {
            let cmd: FrontendCommand = from_bytes(&uart_buf[4..len + 4]).unwrap();

            uart_buf.copy_within((len + 4)..idx, 0);
            idx = 0;
            length = None;

            let (message_type, addr) = match cmd {
                FrontendCommand::Send(message_type, addr) => (message_type, addr),
                FrontendCommand::Broadcast(message_type) => (message_type, BROADCAST_ADDRESS),
            };

            let (seq, ack) = if let Some(p_info) = peers.get_mut(&addr) {
                p_info.seq += 1;
                (p_info.seq, p_info.last_ack)
            } else {
                (0, 0)
            };

            let data = to_slice(&Message::new(seq, ack, message_type), &mut wifi_buf).unwrap();
            esp_now.send(&addr, data).unwrap().wait().unwrap();
        }
        if let Some(r) = esp_now.receive() {
            if let Ok(resp) = from_bytes::<Message>(r.data()) {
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

                    peers
                        .insert(
                            r.info.src_address,
                            HeliosPeer {
                                seq: 0,
                                last_ack: resp.ack,
                                next_ack: resp.seq,
                            },
                        )
                        .unwrap();
                }
                let data = to_slice(
                    &FrontendResponse::Resp(resp.ty, r.info.src_address),
                    &mut wifi_buf,
                )
                .unwrap();

                usb.write(
                    [(data.len() as u32).to_le_bytes().as_slice(), data]
                        .concat()
                        .as_slice(),
                )
                .unwrap();
            }
        }
    }
}
