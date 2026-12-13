use ch32_hal::mode::Async;
use ch32_hal::usart;

use embassy_sync::pipe::Pipe;

use portable_atomic::{AtomicBool, Ordering};

use crate::cli_types::{RxLine, RxSenderType, TxPipe, LINE_BUF_LEN};

pub struct Port {
    pub tx: TxPipe,
    pub echo: AtomicBool,
}

impl Port {
    pub const fn new() -> Self {
        Self {
            tx: Pipe::new(),
            echo: AtomicBool::new(false),
        }
    }
}

pub static PORT1: Port = Port::new();
#[cfg(feature = "usart2")]
pub static PORT2: Port = Port::new();

/// Print to default console
#[macro_export]
macro_rules! console_println {
    ($($arg:tt)*) => {{ let _ = ::ufmt::uwriteln!(&mut $crate::tx_pipe::TxSink(&$crate::serial_console::PORT1.tx), $($arg)*); }};
}

#[macro_export]
macro_rules! console_print {
    ($($arg:tt)*) => {{ let _ = ::ufmt::uwrite!(&mut $crate::tx_pipe::TxSink(&$crate::serial_console::PORT1.tx), $($arg)*); }};
}

/// Print to specific port
#[macro_export]
macro_rules! serial_print {
    ($pipe:expr, $($arg:tt)*) => {{ let _ = ::ufmt::uwrite!(&mut $crate::tx_pipe::TxSink($pipe), $($arg)*); }};
}

/// Print to specific port
#[macro_export]
macro_rules! serial_println {
    ($pipe:expr, $($arg:tt)*) => {{ let _ = ::ufmt::uwriteln!(&mut $crate::tx_pipe::TxSink($pipe), $($arg)*); }};
}

pub async fn read_loop<T: usart::Instance>(
    mut rx: usart::UartRx<'static, T, Async>,
    rx_sender: RxSenderType,
    port: &'static Port,
) {
    let mut buf = [0u8; 16];
    let mut line_buf = heapless::String::<LINE_BUF_LEN>::new();
    // We dont have DTR so send connected
    rx_sender.send(RxLine::Connected).await;
    loop {
        match rx.read_until_idle(&mut buf).await {
            Ok(n) => {
                if buf[..n].contains(&0x1b) {
                    // ESC
                    line_buf.clear();
                    rx_sender.send(RxLine::Esc).await;
                } else if line_buf.is_empty() && buf[..n].trim_ascii().is_empty() {
                    // EMPTY
                    rx_sender.send(RxLine::Empty).await;
                } else if buf[..n].is_ascii() {
                    // ASCII
                    if port.echo.load(Ordering::Relaxed) {
                        let _ = port.tx.try_write(&buf[..n]);
                        if buf[n - 1] == b'\r' {
                            let _ = port.tx.try_write(b"\n");
                        }
                    }
                    let s = unsafe { str::from_utf8_unchecked(&buf[..n]) };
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
            Err(e) => {
                let msg = match e {
                    usart::Error::Overrun => "overrun",
                    usart::Error::Framing => "framing",
                    usart::Error::Noise => "noise",
                    _ => "other",
                };
                serial_println!(&port.tx, "-- ERR {}", msg);
            }
        }
    }
}

pub async fn write_loop<T: usart::Instance>(
    mut tx: usart::UartTx<'static, T, Async>,
    port: &'static Port,
) {
    let mut b = [0u8; 64];
    loop {
        let n = port.tx.read(&mut b).await;
        let _ = tx.write(&b[..n]).await;
        let _ = tx.flush().await;
    }
}

#[embassy_executor::task]
pub async fn serial1_read(
    rx: usart::UartRx<'static, ch32_hal::peripherals::USART1, ch32_hal::mode::Async>,
    chan: RxSenderType,
) {
    read_loop(rx, chan, &PORT1).await
}

#[embassy_executor::task]
pub async fn serial1_write(
    tx: usart::UartTx<'static, ch32_hal::peripherals::USART1, ch32_hal::mode::Async>,
) {
    write_loop(tx, &PORT1).await
}

#[cfg(feature = "usart2")]
#[embassy_executor::task]
pub async fn serial2_read(
    rx: usart::UartRx<'static, ch32_hal::peripherals::USART2, ch32_hal::mode::Async>,
    chan: RxSenderType,
) {
    read_loop(rx, chan, &PORT2).await
}

#[cfg(feature = "usart2")]
#[embassy_executor::task]
pub async fn serial2_write(
    tx: usart::UartTx<'static, ch32_hal::peripherals::USART2, ch32_hal::mode::Async>,
) {
    write_loop(tx, &PORT2).await
}
