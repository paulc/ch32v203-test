use ch32_hal::exti::ExtiInput;
use ch32_hal::gpio::Output;
use ch32_hal::mode::Async;
use ch32_hal::signature::unique_id;
use ch32_hal::usart;

use embassy_futures::select::{select, Either};
use embassy_futures::select::{select3, Either3};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{with_timeout, Duration, Instant, Timer};

use portable_atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicU8, Ordering};

use crate::cli_types::{RxLine, RxReceiverType, TxSink};
use crate::rtc;
use crate::serial_console::PORT1;
use crate::{console_print, console_println};

pub static JDY23_ADVIN: AtomicU8 = AtomicU8::new(4); // Default Advertising Interval
pub static SERIAL_DEBUG: AtomicBool = AtomicBool::new(false);
pub static CLI_LOCK: AtomicBool = AtomicBool::new(false);
pub static CONFIG_DONE: AtomicBool = AtomicBool::new(false);

static CONNECTED_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static CONNECTED: AtomicBool = AtomicBool::new(false);
static SERIAL_BAUD: AtomicU32 = AtomicU32::new(115200);

static CLI_IDLE: AtomicU64 = AtomicU64::new(0);

const PWRC_DELAY_MS: u64 = 100;
const SERIAL_TIMEOUT_MS: u64 = 500;
const DEBOUNCE_MS: u64 = 500;
const RST_TIMEOUT_MS: u64 = 500;
const STANDBY_MS: u32 = 10000;

// There are two different JDY23 firmware versions - JDY-23-V1.2 (original) and JDY-23-V81-02 (newer
// - not documented) which behave differently:
//
// JDY-23-V1.2:
// ------------
//
// - AT+BAUD changes speed immediately
// - BLE settings changes need AT+RST
// - AT command interface doesnt require PWRC for AT+STARTEN0
// - BLE service (as documented in datasheet)
//
// [+] Device: c37fb688-fcf2-2b81-ec54-8cb6bc85f81e | JDY-23 | -43 dBm
//     └─ Service: 0xffe0 (2 characteristics)
//        └─ Characteristic: 0xffe1 [Write,Notify]
//           Descriptors: 0x2902 [org.bluetooth.descriptor.gatt.client_characteristic_configuration]
//        └─ Characteristic: 0xffe2 [Write]
//
// JDY-23-V81-02:
// --------------
//
// - AT+BAUD waits for AT+RST
// - After baud rate changes some commands are dropped once (ok if resend)
// - Command interface requires PWRC
// - BLE service (battery_service respinse can be set using AT+BATT)
//
// [+] Device: 3214365a-dd00-4c37-0963-a0fc573595d0 | JDY-23-CDAB451B | -41 dBm
//     └─ Service: 0x180f  [org.bluetooth.service.battery_service] (1 characteristics)
//        └─ Characteristic: 0x2a19 [Read,Notify]
//           Descriptors: 0x2902 [org.bluetooth.descriptor.gatt.client_characteristic_configuration]
//           Type: org.bluetooth.characteristic.battery_level
//     └─ Service: 0xffe0 (1 characteristics)
//        └─ Characteristic: 0xffe1 [Read,Write,WriteNoResp,Notify]
//           Descriptors: 0x2902 [org.bluetooth.descriptor.gatt.client_characteristic_configuration]

#[derive(ufmt::derive::uDebug)]
pub enum Jdy23Error {
    Timeout,
    UartError,
    ConfigError,
    InvalidResponse,
    InvalidData,
}

#[embassy_executor::task]
pub async fn status_handler(mut status: ExtiInput<'static>) {
    loop {
        status.wait_for_high().await;
        Timer::after_millis(DEBOUNCE_MS).await; // Debounce
        if status.is_high() {
            CONNECTED.store(true, Ordering::Relaxed);
            CONNECTED_SIGNAL.signal(());
            console_println!(">>> CONNECTED");
            status.wait_for_low().await;
            CONNECTED.store(false, Ordering::Relaxed);
            console_println!(">>> DISCONNECTED");
        }
    }
}

#[embassy_executor::task]
pub async fn serial_handler(
    chan: RxReceiverType,
    mut tx: usart::UartTx<'static, ch32_hal::peripherals::USART2, Async>,
    mut rx: usart::UartRx<'static, ch32_hal::peripherals::USART2, Async>,
    mut pwrc: Output<'static>,
) {
    loop {
        match select(chan.receive(), CONNECTED_SIGNAL.wait()).await {
            Either::First(line) => {
                CLI_IDLE.store(Instant::now().as_millis(), Ordering::Relaxed);
                match line {
                    RxLine::Line(line) => {
                        if !line.is_empty() {
                            let mut it = line.split_ascii_whitespace();
                            match it.next() {
                                Some("help") => {
                                    console_println!("send [AT Command]");
                                    console_println!("status");
                                    console_println!("reset");
                                    console_println!("standby");
                                    console_println!("baud <speed>");
                                    console_println!("debug [on|off]");
                                    console_println!("lock [on|off]");
                                    console_println!("echo [on|off]");
                                }
                                Some("send") => {
                                    match send_cmd(
                                        &mut tx,
                                        &mut rx,
                                        &mut pwrc,
                                        it.next().unwrap_or("AT+STAT").as_bytes(),
                                    )
                                    .await
                                    {
                                        Ok(r) => console_println!(">>> {}", r.trim_ascii()),
                                        Err(e) => console_println!("!!! ERROR: {:#?}", e),
                                    }
                                }
                                Some("status") => {
                                    console_println!(
                                        ">>> CONNECTED: {}",
                                        CONNECTED.load(Ordering::Relaxed)
                                    )
                                }
                                Some("reset-baud") => {
                                    match reset_baud(&mut tx, &mut rx, &mut pwrc).await {
                                        Ok(_) => console_println!(">>> OK"),
                                        Err(e) => console_println!(">>> ERROR: {:#?}", e),
                                    }
                                }
                                Some("reset") => {
                                    match jdy23_config(&mut tx, &mut rx, &mut pwrc).await {
                                        Ok(_) => console_println!(">>> CONFIG OK"),
                                        Err(e) => console_println!(">>> CONFIG ERROR: {:#?}", e),
                                    }
                                }
                                Some("standby") => standby(&mut tx, &mut rx, &mut pwrc).await,
                                Some("baud") => match it.next() {
                                    Some(speed) => {
                                        if let Ok(speed) = speed.parse::<u32>() {
                                            match set_baud(&mut tx, &mut rx, speed).await {
                                                Ok(_) => console_println!(">>> OK"),
                                                Err(e) => console_println!("!!! ERROR: {:#?}", e),
                                            }
                                        } else {
                                            console_println!("!!! ERROR: Invalid speed");
                                        }
                                    }
                                    None => console_println!(
                                        ">>> BAUD: {}",
                                        SERIAL_BAUD.load(Ordering::Relaxed)
                                    ),
                                },
                                Some("debug") => match it.next() {
                                    Some("on") => {
                                        console_println!(">>> DEBUG ON");
                                        SERIAL_DEBUG.store(true, Ordering::Relaxed);
                                    }
                                    Some("off") => {
                                        console_println!(">>> DEBUG OFF");
                                        SERIAL_DEBUG.store(false, Ordering::Relaxed);
                                    }
                                    Some(_) | None => match SERIAL_DEBUG.load(Ordering::Relaxed) {
                                        true => console_println!(">>> DEBUG ON"),
                                        false => console_println!(">>> DEBUG OFF"),
                                    },
                                },
                                Some("lock") => match it.next() {
                                    Some("on") => {
                                        console_println!(">>> LOCK ON");
                                        CLI_LOCK.store(true, Ordering::Relaxed);
                                    }
                                    Some("off") => {
                                        console_println!(">>> LOCK OFF");
                                        CLI_LOCK.store(false, Ordering::Relaxed);
                                    }
                                    Some(_) | None => match CLI_LOCK.load(Ordering::Relaxed) {
                                        true => console_println!(">>> LOCK ON"),
                                        false => console_println!(">>> LOCK OFF"),
                                    },
                                },
                                Some("echo") => match it.next() {
                                    Some("on") => {
                                        console_println!("-- ECHO ON");
                                        PORT1.echo.store(true, Ordering::Relaxed);
                                    }
                                    Some("off") => {
                                        console_println!("-- ECHO OFF");
                                        PORT1.echo.store(false, Ordering::Relaxed);
                                    }
                                    Some(_) | None => match PORT1.echo.load(Ordering::Relaxed) {
                                        true => console_println!(">>> DEBUG ON"),
                                        false => console_println!(">>> DEBUG OFF"),
                                    },
                                },
                                Some(rx) => console_println!("-- ERROR: {}", rx),
                                None => {}
                            }
                            if PORT1.echo.load(Ordering::Relaxed) {
                                console_print!("## ");
                            }
                        }
                    }
                    RxLine::Empty | RxLine::Esc | RxLine::NotAscii => {
                        if PORT1.echo.load(Ordering::Relaxed) {
                            console_print!("\r\n## ");
                        }
                    }
                    RxLine::Connected => {
                        PORT1.echo.store(true, Ordering::Relaxed);
                        console_println!(r"      _ ______   __   ____  _____ ");
                        console_println!(r"     | |  _ \ \ / /  |___ \|___ / ");
                        console_println!(r"  _  | | | | \ V /____ __) | |_ \ ");
                        console_println!(r" | |_| | |_| || |_____/ __/ ___) |");
                        console_println!(r"  \___/|____/ |_|    |_____|____/ ");
                        console_println!(r"                                  ");
                        // Pull PWRC low to wake up device
                        pwrc.set_low();
                        let _ = Timer::after_millis(PWRC_DELAY_MS).await;
                        pwrc.set_high();
                        for _ in 0..3 {
                            let _ = set_baud(&mut tx, &mut rx, 115200).await;
                            if let Err(e) = jdy23_config(&mut tx, &mut rx, &mut pwrc).await {
                                console_println!("!!! ERROR: {:#?}", e);
                                Timer::after_millis(500).await;
                            } else {
                                break;
                            }
                        }
                        // Reset idel timer
                        CLI_IDLE.store(Instant::now().as_millis(), Ordering::Relaxed);
                        console_println!("----- COMMAND MODE ------");
                    }
                    _ => {}
                }
            }
            Either::Second(_) => {
                // Transparent Mode
                console_println!("----- TRANSPARENT MODE ------");
                let mut buf = [0_u8; 64];
                while CONNECTED.load(Ordering::Relaxed) {
                    match select3(
                        rx.read_until_idle(&mut buf),
                        chan.receive(),
                        Timer::after_millis(500),
                    )
                    .await
                    {
                        Either3::First(Ok(n)) => {
                            if &buf[..n] == b"+DISCONNECT\r\n" {
                                break;
                            }
                            let _ = TxSink(&PORT1.tx).push(&buf[..n]);
                        }
                        Either3::First(Err(_)) => {}
                        Either3::Second(RxLine::Line(line)) => {
                            let _ = tx.write(line.as_bytes()).await;
                            let _ = tx.write(b"\r\n").await;
                        }
                        Either3::Second(_) => {}
                        Either3::Third(_) => {
                            // Timeout to force CONNECTED check
                        }
                    }
                }
                console_println!("----- COMMAND MODE ------");
            }
        }
    }
}

async fn standby(
    tx: &mut usart::UartTx<'static, ch32_hal::peripherals::USART2, Async>,
    rx: &mut usart::UartRx<'static, ch32_hal::peripherals::USART2, Async>,
    pwrc: &mut Output<'static>,
) {
    console_println!(">>> STANDBY");
    let _ = send_cmd(tx, rx, pwrc, b"AT+SLEEP").await;
    Timer::after_millis(200).await;
    rtc::standby_for_ms(STANDBY_MS, false, true);
}

pub fn idle_ms() -> u64 {
    // Wait until config done to count idle time
    if CONFIG_DONE.load(Ordering::Relaxed) {
        Instant::now()
            .as_millis()
            .saturating_sub(CLI_IDLE.load(Ordering::Relaxed))
    } else {
        0
    }
}

async fn jdy23_config(
    tx: &mut usart::UartTx<'static, ch32_hal::peripherals::USART2, Async>,
    rx: &mut usart::UartRx<'static, ch32_hal::peripherals::USART2, Async>,
    pwrc: &mut Output<'static>,
) -> Result<(), Jdy23Error> {
    CONFIG_DONE.store(false, Ordering::Relaxed);
    console_println!("----- JDY23 CONFIG ------");

    // Generate device name and mac from UID
    let mut device_name = heapless::String::<16>::new();
    let _ = ufmt::uwrite!(&mut device_name, "JDY23-");
    for b in unique_id().iter().take(4) {
        let _ = ufmt::uwrite!(&mut device_name, "{:02X}", *b);
    }

    let mut name = heapless::String::<24>::new();
    let mut set_name = heapless::String::<24>::new();
    let _ = ufmt::uwrite!(&mut name, "+NAME:{}", device_name);
    let _ = ufmt::uwrite!(&mut set_name, "AT+NAME{}", device_name);

    let mut advin = heapless::String::<16>::new();
    let mut set_advin = heapless::String::<16>::new();
    let _ = ufmt::uwrite!(&mut advin, "+ADVIN:{}", JDY23_ADVIN.load(Ordering::Relaxed));
    let _ = ufmt::uwrite!(
        &mut set_advin,
        "AT+ADVIN{}",
        JDY23_ADVIN.load(Ordering::Relaxed)
    );

    // Force JDY23 baudrate to 115200
    reset_baud(tx, rx, pwrc).await?;

    // Check config
    let mut update = false;
    for (cmd, check) in [
        ("AT+DISC", None),
        ("AT+VER", None),
        ("AT+NAME", Some((name.as_str(), set_name.as_str()))),
        ("AT+MAC", None),
        ("AT+ENLOG", Some(("+ENLOG:0", "AT+ENLOG0"))),
        ("AT+ADVIN", Some((advin.as_str(), set_advin.as_str()))),
        ("AT+STARTEN", Some(("+STARTEN:0", "AT+STARTEN0"))),
        ("AT+HOSTEN", Some(("+HOSTEN:0", "AT+HOSTEN0"))),
    ] {
        let r = send_cmd(tx, rx, pwrc, cmd.as_bytes()).await?;
        console_println!("... {} : {}", cmd, r.trim_ascii());
        if let Some((val, cmd)) = check {
            if r.trim_ascii() != val {
                // console_println!(">{}< !=  >{}<", r.trim_ascii(), val);
                let r = send_cmd(tx, rx, pwrc, cmd.as_bytes()).await?;
                update = true;
                console_println!("+++ {} : {}", cmd, r.trim_ascii());
            }
        }
    }
    // If we have updated any value reset device
    if update {
        let _ = send_cmd(tx, rx, pwrc, b"AT+RST").await?;
        // Wait for module to reconfigure
        Timer::after_millis(RST_TIMEOUT_MS).await; // Wait for module to reconfigure
                                                   // Reset baudrate after AT+RST
        reset_baud(tx, rx, pwrc).await?;
    }
    CONFIG_DONE.store(true, Ordering::Relaxed);
    Ok::<(), Jdy23Error>(())
}

/// Set local baud
async fn set_baud(
    tx: &mut usart::UartTx<'static, ch32_hal::peripherals::USART2, Async>,
    rx: &mut usart::UartRx<'static, ch32_hal::peripherals::USART2, Async>,
    speed: u32,
) -> Result<(), Jdy23Error> {
    let mut config = usart::Config::default();
    config.baudrate = speed;
    tx.set_config(&config)
        .map_err(|_| Jdy23Error::ConfigError)?;
    rx.set_config(&config)
        .map_err(|_| Jdy23Error::ConfigError)?;
    tx.flush().await.map_err(|_| Jdy23Error::UartError)?;
    SERIAL_BAUD.store(speed, Ordering::Relaxed);
    Ok(())
}

/// Reset JDY-23 baud to 115200
async fn reset_baud(
    tx: &mut usart::UartTx<'static, ch32_hal::peripherals::USART2, Async>,
    rx: &mut usart::UartRx<'static, ch32_hal::peripherals::USART2, Async>,
    pwrc: &mut Output<'static>,
) -> Result<(), Jdy23Error> {
    match retry_cmd(tx, rx, pwrc, b"AT+BAUD", b"+BAUD:0").await {
        Ok(()) => Ok(()),
        Err(Jdy23Error::Timeout | Jdy23Error::UartError) => {
            // Wrong baudrate - set port to 9600
            set_baud(tx, rx, 9600).await?;
            retry_cmd(tx, rx, pwrc, b"AT+BAUD0", b"+OK").await?;
            // Only required for JDY-23-V81-02 firmware
            let _ = check_cmd(tx, rx, pwrc, b"AT+RST", b"+OK").await;
            Timer::after_millis(RST_TIMEOUT_MS).await; // Wait for module to reconfigure
            set_baud(tx, rx, 115200).await?;
            // Check baud
            retry_cmd(tx, rx, pwrc, b"AT+BAUD", b"+BAUD:0").await
        }
        Err(Jdy23Error::InvalidResponse) => {
            // We received an invalid BAUD response - reset
            check_cmd(tx, rx, pwrc, b"AT+BAUD0", b"+OK").await
        }
        Err(e) => Err(e),
    }
}

/// Module can randomly drop commands after sleep or baud rate change
pub async fn retry_cmd(
    tx: &mut usart::UartTx<'static, ch32_hal::peripherals::USART2, Async>,
    rx: &mut usart::UartRx<'static, ch32_hal::peripherals::USART2, Async>,
    pwrc: &mut Output<'static>,
    cmd: &[u8],
    expected: &[u8],
) -> Result<(), Jdy23Error> {
    match check_cmd(tx, rx, pwrc, cmd, expected).await {
        Ok(()) => Ok(()),
        Err(Jdy23Error::Timeout | Jdy23Error::UartError) => {
            check_cmd(tx, rx, pwrc, cmd, expected).await
        }
        Err(e) => Err(e),
    }
}

async fn check_cmd(
    tx: &mut usart::UartTx<'static, ch32_hal::peripherals::USART2, Async>,
    rx: &mut usart::UartRx<'static, ch32_hal::peripherals::USART2, Async>,
    pwrc: &mut Output<'static>,
    cmd: &[u8],
    expected: &[u8],
) -> Result<(), Jdy23Error> {
    match send_cmd(tx, rx, pwrc, cmd).await {
        Ok(r) => {
            if r.trim_ascii().as_bytes() == expected {
                Ok(())
            } else {
                Err(Jdy23Error::InvalidResponse)
            }
        }
        Err(e) => Err(e),
    }
}

pub async fn send_cmd(
    tx: &mut usart::UartTx<'static, ch32_hal::peripherals::USART2, Async>,
    rx: &mut usart::UartRx<'static, ch32_hal::peripherals::USART2, Async>,
    pwrc: &mut Output<'static>,
    cmd: &[u8],
) -> Result<heapless::String<32>, Jdy23Error> {
    let mut buf = [0_u8; 32];

    pwrc.set_low();
    let _ = Timer::after_millis(PWRC_DELAY_MS).await;
    pwrc.set_high();

    // Send serial transaction
    let transaction = async {
        if SERIAL_DEBUG.load(Ordering::Relaxed) {
            console_println!(
                "--- TX: {}",
                core::str::from_utf8(cmd).unwrap_or("<Invalid UTF8 bytes>")
            );
        }
        tx.write(cmd).await.map_err(|_| Jdy23Error::UartError)?;
        tx.write(b"\r\n").await.map_err(|_| Jdy23Error::UartError)?;
        let n = rx
            .read_until_idle(&mut buf)
            .await
            .map_err(|_| Jdy23Error::UartError)?;
        Ok::<usize, Jdy23Error>(n)
    };
    let n = match with_timeout(Duration::from_millis(SERIAL_TIMEOUT_MS), transaction).await {
        Ok(Ok(n)) => Ok(n),
        Ok(Err(_)) => Err(Jdy23Error::UartError),
        Err(_) => Err(Jdy23Error::Timeout),
    }?;
    let v = heapless::Vec::<u8, 32>::from_slice(&buf[..n]).map_err(|_| Jdy23Error::InvalidData)?;
    let s = heapless::String::<32>::from_utf8(v).map_err(|_| Jdy23Error::InvalidData)?;
    if SERIAL_DEBUG.load(Ordering::Relaxed) {
        console_println!("--- RX: {}", s.trim_ascii());
    }
    Ok(s)
}
