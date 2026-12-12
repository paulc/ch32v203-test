#![no_std]
#![no_main]

use ch32_hal::bind_interrupts;
use ch32_hal::debug::SDIPrint;
use ch32_hal::gpio::{Level, Output};
use ch32_hal::peripherals::USBD;
use ch32_hal::rcc;
use ch32_hal::try_println;
use ch32_hal::usbd::Driver;

use embassy_executor::Spawner;
use portable_atomic::Ordering;

use v203::cli_types::{RxLine, RxReceiverType};
use v203::usb_console::{make_cli_handler, ECHO};
use v203::usb_print as cli_print;
use v203::usb_println as cli_println;
use v203::usb_serial::init as usb_init;

#[cfg(not(feature = "panic-uart"))]
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    loop {}
}

bind_interrupts!(struct Irqs {
    USB_LP_CAN1_RX0 => ch32_hal::usbd::InterruptHandler<USBD>;
});

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(spawner: Spawner) {
    SDIPrint::enable();

    let p = ch32_hal::init(ch32_hal::Config {
        rcc: rcc::Config::SYSCLK_FREQ_96MHZ_HSE,
        ..Default::default()
    });

    try_println!(">> INIT");

    // LED
    let mut _led = Output::new(p.PA15, Level::Low, Default::default());

    let driver: Driver<'static, USBD> = Driver::new(p.USBD, Irqs, p.PA12, p.PA11);
    let (usb_handler, rx_channel) = make_cli_handler();

    spawner.spawn(cli_handler(rx_channel).unwrap());
    usb_init(driver, spawner, usb_handler).await;
}

#[embassy_executor::task]
pub async fn cli_handler(chan: RxReceiverType) {
    loop {
        match chan.receive().await {
            RxLine::Line(line) => {
                if !line.is_empty() {
                    let mut it = line.split_ascii_whitespace();
                    match it.next() {
                        Some("hello") => {
                            cli_println!("-- Hello >>{}<<", it.next().unwrap_or("There"))
                        }
                        Some("echo") => {
                            if it.next().unwrap_or("on") == "on" {
                                cli_println!("-- ECHO ON");
                                ECHO.store(true, Ordering::Relaxed);
                            } else {
                                cli_println!("-- ECHO OFF");
                                ECHO.store(false, Ordering::Relaxed);
                            }
                        }
                        Some(rx) => cli_println!("-- RX: {}", rx),
                        None => {}
                    }
                    if ECHO.load(Ordering::Relaxed) {
                        cli_print!("## ");
                    }
                }
            }
            RxLine::Connected => try_println!(">> CONNECTED"),
            RxLine::Disconnected => try_println!(">> DISCONNECTED"),
            _ => {
                if ECHO.load(Ordering::Relaxed) {
                    cli_print!("\r\n## ");
                }
            }
        }
    }
}
