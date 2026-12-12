use embassy_futures::select::{select3, Either3};
use embassy_sync::channel::Channel;
use embassy_sync::pipe::Pipe;
use embassy_time::Timer;

use portable_atomic::{AtomicBool, Ordering};
use static_cell::StaticCell;

use crate::cli_types::{RxChannelType, RxLine, RxReceiverType, RxSenderType, TxPipe, LINE_BUF_LEN};
use crate::usb_serial::{Disconnected, UsbReceiver, UsbSender};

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
    impl AsyncFnMut(&mut UsbSender, &mut UsbReceiver) -> Result<(), Disconnected>,
    RxReceiverType,
) {
    let rx_chan = RX_CHANNEL.init(Channel::new());
    let rx_sender = RX_SENDER.init(rx_chan.sender());
    let handler_f = async |sender: &mut UsbSender,
                           receiver: &mut UsbReceiver|
           -> Result<(), Disconnected> {
        let mut usb_buf = [0u8; 64];
        let mut pipe_buf = [0u8; 64];
        let mut line_buf = heapless::String::<LINE_BUF_LEN>::new();
        let mut connected = false;
        loop {
            match select3(
                receiver.read_packet(&mut usb_buf),
                TX_PIPE.read(&mut pipe_buf),
                Timer::after_millis(500),
            )
            .await
            {
                Either3::First(rx) => {
                    // USB RX
                    if let Ok(n) = rx {
                        if usb_buf[..n].contains(&0x1b) {
                            // ESC
                            line_buf.clear();
                            rx_sender.send(RxLine::Esc).await;
                        } else if line_buf.is_empty() && usb_buf[..n].trim_ascii().is_empty() {
                            // EMPTY
                            rx_sender.send(RxLine::Empty).await;
                        } else if usb_buf[..n].is_ascii() {
                            // ASCII
                            if ECHO.load(Ordering::Relaxed) {
                                let _ = TX_PIPE.try_write(&usb_buf[..n]);
                                if usb_buf[n - 1] == b'\r' {
                                    let _ = TX_PIPE.try_write(b"\n");
                                }
                            }
                            let s = unsafe { str::from_utf8_unchecked(&usb_buf[..n]) };
                            // Check if buffer full
                            if line_buf.push_str(s).is_err() {
                                rx_sender.send(RxLine::Line(line_buf.clone())).await; // Send line (possibly incomplete)
                                line_buf.clear();
                                let _ = line_buf.push_str(s); // Always safe
                            }
                            // Check for line
                            while let Some(i) = line_buf.find(['\n', '\r']) {
                                let line = line_buf[..i].trim_ascii();
                                if !line.is_empty() {
                                    rx_sender.send(RxLine::Line(line.try_into().unwrap())).await;
                                }
                                line_buf.drain(..=i);
                            }
                        } else {
                            // NOT ASCII
                            rx_sender.send(RxLine::NotAscii).await;
                            line_buf.clear();
                        }
                    }
                }
                Either3::Second(n) => {
                    // USB TX
                    sender.write_packet(&pipe_buf[..n]).await?;
                }
                Either3::Third(_) => match (connected, sender.dtr()) {
                    (true, false) => {
                        connected = false;
                        rx_sender.send(RxLine::Disconnected).await;
                    }
                    (false, true) => {
                        connected = true;
                        rx_sender.send(RxLine::Connected).await;
                    }
                    _ => {}
                },
            }
        }
    };
    (handler_f, rx_chan.receiver())
}
