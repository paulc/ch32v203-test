use ch32_hal::peripherals::USBD;
use ch32_hal::usbd::Driver;

use embassy_usb::class::cdc_acm::device::CdcAcmClass;

use embassy_futures::select::{select, Either};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::{Channel, Receiver, Sender};
use embassy_sync::pipe::Pipe;

use portable_atomic::{AtomicBool, Ordering};
use static_cell::StaticCell;

use crate::tx_pipe::TxPipe;
use crate::usb_serial::Disconnected;

const LINE_BUF_LEN: usize = 64;
const RX_CHANNEL_LEN: usize = 2;

pub type RxLineType = heapless::String<LINE_BUF_LEN>;
pub type RxChannelType = Channel<CriticalSectionRawMutex, RxLineType, RX_CHANNEL_LEN>;
pub type RxSenderType = Sender<'static, CriticalSectionRawMutex, RxLineType, RX_CHANNEL_LEN>;
pub type RxReceiverType = Receiver<'static, CriticalSectionRawMutex, RxLineType, RX_CHANNEL_LEN>;

pub static ECHO: AtomicBool = AtomicBool::new(true);
pub static TX_PIPE: TxPipe = Pipe::new();
pub static RX_CHANNEL: StaticCell<RxChannelType> = StaticCell::new();
pub static RX_SENDER: StaticCell<RxSenderType> = StaticCell::new();
pub static RX_RECEIVER: StaticCell<RxReceiverType> = StaticCell::new();

/// Write to usb device
#[macro_export]
macro_rules! usb_println {
        ($($arg:tt)*) => {{ let _ = ::ufmt::uwriteln!(&mut v203::tx_pipe::TxSink(&v203::usb_console::TX_PIPE), $($arg)*); }};
}

#[macro_export]
macro_rules! usb_print {
        ($($arg:tt)*) => {{ let _ = ::ufmt::uwrite!(&mut v203::tx_pipe::TxSink(&v203::usb_console::TX_PIPE), $($arg)*); }};
}

///
/// Create USB handler function and associated rx_channel which manages line oriented CLI input
/// Use the rx_channel for the CLI handler and pass the USB handler to usb_serial::init
///
/// rx_channel returns line input and can be used with a cli_handler with the signature as serial CLI
/// handler (alias usb_println!/serial_println! to reuse)
///
///     let driver: Driver<'static, USBD> = Driver::new(p.USBD, Irqs, p.PA12, p.PA11);
///     let (usb_handler, rx_channel) = make_cli_handler();
///     spawner.spawn(cli_handler(rx_channel).unwrap());
///     usb_serial::init(driver, spawner, usb_handler).await;
///
///     #[embassy_executor::task]
///     pub async fn cli_handler(chan: RxReceiverType) {
///         loop {
///             let line = chan.receive().await;
///             if !line.is_empty() { ... }
///         }
///     }
pub fn make_cli_handler() -> (
    impl AsyncFnMut(&mut CdcAcmClass<'static, Driver<'static, USBD>>) -> Result<(), Disconnected>,
    RxReceiverType,
) {
    let rx_chan = RX_CHANNEL.init(Channel::new());
    let rx_sender = RX_SENDER.init(rx_chan.sender());
    let handler_f = async |class: &mut CdcAcmClass<'static, Driver<'static, USBD>>| -> Result<(), Disconnected> {
            let mut usb_buf = [0u8; 64];
            let mut pipe_buf = [0u8; 64];
            let mut line_buf = RxLineType::new();
            loop {
                match select(class.read_packet(&mut usb_buf), TX_PIPE.read(&mut pipe_buf)).await {
                    Either::First(Ok(n)) => {
                        if n > 0 && usb_buf[..n].is_ascii() {
                            if ECHO.load(Ordering::Relaxed) {
                                let _ = TX_PIPE.try_write(&usb_buf[..n]);
                                if usb_buf[n - 1] == b'\r' {
                                    let _ = TX_PIPE.try_write(b"\n");
                                }
                            }
                            let s = unsafe { str::from_utf8_unchecked(&usb_buf[..n]) };
                            // Check if buffer full
                            if line_buf.push_str(s).is_err() {
                                rx_sender.send(line_buf.clone()).await; // Send line (possibly incomplete)
                                line_buf.clear();
                                let _ = line_buf.push_str(s); // Always safe
                            }
                            // Check for line
                            while let Some(i) = line_buf.find(['\n', '\r']) {
                                let line = line_buf[..i].trim_ascii();
                                if !line.is_empty() {
                                    rx_sender.send(RxLineType::try_from(line).unwrap()).await;
                                }
                                line_buf.drain(..=i);
                            }
                        }
                    }
                    Either::Second(n) => {
                        class.write_packet(&pipe_buf[..n]).await?;
                    }
                    _ => {}
                }
            }
        };
    // (handler_f, rx_receiver)
    (handler_f, rx_chan.receiver())
}
