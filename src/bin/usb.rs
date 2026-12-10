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
use embassy_usb::class::cdc_acm::device::CdcAcmClass;

use v203::usb_serial;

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
        rcc: rcc::Config::SYSCLK_FREQ_144MHZ_HSI,
        ..Default::default()
    });

    // LED
    let mut _led = Output::new(p.PA15, Level::Low, Default::default());

    try_println!(">> INIT");

    let driver: Driver<'static, USBD> = Driver::new(p.USBD, Irqs, p.PA12, p.PA11);

    usb_serial::init(driver, spawner, echo).await;
}

async fn echo(
    class: &mut CdcAcmClass<'static, Driver<'static, USBD>>,
) -> Result<(), usb_serial::Disconnected> {
    let mut buf = [0u8; 64];
    loop {
        let n = class.read_packet(&mut buf).await?;
        if let Ok(s) = core::str::from_utf8(&buf[..n]) {
            try_println!(">> RX: {}", s);
        } else {
            try_println!(">> RX: {:?}", &buf[..n]);
        }
        class.write_packet(&buf[..n]).await?;
    }
}
