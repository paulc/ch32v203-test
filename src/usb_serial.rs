use embassy_executor::Spawner;
use embassy_usb::class::cdc_acm::device::{
    CdcAcmClass, Config as CdcAcmConfig, Receiver, Sender, State,
};
use embassy_usb::driver::EndpointError;
use embassy_usb::{Builder, Config, UsbDevice};
use static_cell::StaticCell;

use ch32_hal::peripherals::USBD;
use ch32_hal::usbd::Driver;

///
/// Initialise USB task with handler fn (returns future so needs await/join)
///
///    let driver: Driver<'static, USBD> =
///                         Driver::new(p.USBD, Irqs, p.PA12, p.PA11);
///
///    // Define handler as either closure or async fn
///    let handler = async |sender: &mut UsbSender, receiver: &mut UsbReceiver| -> Result<(), Disconnected> {
///         let mut buf = [0u8; 64];
///         let mut connected = false;
///         loop {
///             match select(receiver.read_packet(&mut buf), Timer::after_millis(500)).await {
///                 Either::First(Ok(n)) => {
///                     if let Ok(s) = core::str::from_utf8(&buf[..n]) {
///                         try_println!(">> RX: {}", s);
///                     } else {
///                         try_println!(">> RX: {:?}", &buf[..n]);
///                     }
///                     sender.write_packet(&buf[..n]).await?;
///                 }
///                 Either::First(Err(e)) => return Err(e.into()),
///                 Either::Second(_) => match (connected, sender.dtr()) {
///                     (true, false) => {
///                         connected = false;
///                     }
///                     (false, true) => {
///                         connected = true;
///                     }
///                     _ => {}
///                 },
///             }
///         }
///     }
///
///     init(driver, spawner, handler).await;
///
pub type UsbSender = Sender<'static, Driver<'static, USBD>>;
pub type UsbReceiver = Receiver<'static, Driver<'static, USBD>>;

pub fn init<F>(
    driver: Driver<'static, USBD>,
    spawner: Spawner,
    handler: F,
) -> impl Future<Output = ()>
where
    F: AsyncFnMut(&mut UsbSender, &mut UsbReceiver) -> Result<(), Disconnected>,
{
    // Create embassy-usb Config
    let mut config = Config::new(0xc0de, 0xcafe);
    let id = ch32_hal::signature::unique_id();

    static SERIAL: StaticCell<heapless::String<16>> = StaticCell::new();
    let serial = SERIAL.init(heapless::String::new());

    let _ = ufmt::uwrite!(
        serial,
        "CH32-{:02x}{:02x}{:02x}{:02x}",
        id[0],
        id[1],
        id[2],
        id[3]
    );

    config.manufacturer = Some("Embassy");
    config.product = Some("CH32");
    config.serial_number = Some(serial.as_str());
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    // Windows CDC-ACM compat
    config.device_class = 0x02;
    config.device_sub_class = 0x02;
    config.device_protocol = 0x00;
    config.composite_with_iads = false;

    static STATE: StaticCell<State> = StaticCell::new();
    let state = STATE.init(State::new());

    // Create embassy-usb DeviceBuilder using the driver and config.
    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static MSOS_DESC: StaticCell<[u8; 128]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 128]> = StaticCell::new();

    let mut builder = Builder::new(
        driver,
        config,
        &mut CONFIG_DESC.init([0; 256])[..],
        &mut BOS_DESC.init([0; 256])[..],
        &mut MSOS_DESC.init([0; 128])[..],
        &mut CONTROL_BUF.init([0; 128])[..],
    );

    // Create classes on the builder.
    let class = CdcAcmClass::new(&mut builder, state, CdcAcmConfig::new());
    let (sender, receiver) = class.split();

    // Build the builder.
    let usb = builder.build();

    spawner.spawn(usb_task(usb).unwrap());
    run_handler(sender, receiver, handler) // generic, returned to caller
}

async fn run_handler<F>(mut sender: UsbSender, mut receiver: UsbReceiver, mut handler: F)
where
    F: AsyncFnMut(&mut UsbSender, &mut UsbReceiver) -> Result<(), Disconnected>,
{
    loop {
        receiver.wait_connection().await;
        let _ = handler(&mut sender, &mut receiver).await;
    }
}

#[embassy_executor::task]
async fn usb_task(mut device: UsbDevice<'static, Driver<'static, USBD>>) {
    device.run().await;
}

pub struct Disconnected {}

impl From<EndpointError> for Disconnected {
    fn from(val: EndpointError) -> Self {
        match val {
            EndpointError::BufferOverflow => panic!("Buffer overflow"),
            EndpointError::Disabled => Disconnected {},
        }
    }
}
