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
use embassy_futures::select::{select, Either};
use embassy_time::Timer;

use v203::usb_serial::{init as usb_init, Disconnected, UsbReceiver, UsbSender};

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

    // LED
    let mut _led = Output::new(p.PA15, Level::Low, Default::default());

    try_println!(">> INIT");

    let driver: Driver<'static, USBD> = Driver::new(p.USBD, Irqs, p.PA12, p.PA11);

    usb_init(driver, spawner, echo).await;
}

async fn echo(sender: &mut UsbSender, receiver: &mut UsbReceiver) -> Result<(), Disconnected> {
    let mut buf = [0u8; 64];
    let mut connected = false;
    loop {
        match select(receiver.read_packet(&mut buf), Timer::after_millis(500)).await {
            Either::First(Ok(n)) => {
                if let Ok(s) = core::str::from_utf8(&buf[..n]) {
                    try_println!(">> RX: {}", s);
                } else {
                    try_println!(">> RX: {:?}", &buf[..n]);
                }
                sender.write_packet(&buf[..n]).await?;
            }
            Either::First(Err(e)) => return Err(e.into()),
            Either::Second(_) => match (connected, sender.dtr()) {
                (true, false) => {
                    connected = false;
                    try_println!(">> DISCONNECTED");
                }
                (false, true) => {
                    connected = true;
                    try_println!(">> CONNECTED");
                }
                _ => {}
            },
        }
    }
}
