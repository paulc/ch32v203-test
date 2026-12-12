use embassy_time::Timer;

use portable_atomic::Ordering;
use time::{Month, SignedDuration, UtcOffset};

use crate::bkp::{load_bkp_time, save_bkp_time};
use crate::PWM_ENABLE;

use v203::cli_types::{RxLine, RxReceiverType};
use v203::rtc;

#[cfg(not(feature = "usb-console"))]
use v203::{console_print as cli_print, console_println as cli_println};

#[cfg(feature = "usb-console")]
use v203::{usb_print as cli_print, usb_println as cli_println};

pub async fn print_time() {
    let now = {
        let now = crate::NOW.lock().await;
        *now
    };
    cli_println!(
        ">> TIME: {}-{}-{} {}:{}:{} {}",
        now.year(),
        now.month() as u8,
        now.day(),
        now.hour(),
        now.minute(),
        now.second(),
        if now.offset().is_utc() { "GMT" } else { "BST" }
    )
}

pub async fn print_banner() {
    for line in [
        r"",
        r" __  __ ____  _____   _______  __ ",
        r"|  \/  / ___||  ___| |_   _\ \/ / ",
        r"| |\/| \___ \| |_      | |  \  /  ",
        r"| |  | |___) |  _|     | |  /  \  ",
        r"|_|  |_|____/|_|       |_| /_/\_\ ",
        r"",
    ] {
        cli_println!("{}", line);
        Timer::after_millis(5).await;
    }
}
pub async fn print_help() {
    for line in [
        r"pwm [on|off]        :: PWM On/Off",
        r"time [hh:mm:ss]     :: Display/Set Time",
        r"date [yyyy-mm-dd]   :: Display/Set Date",
        r"bst [on|off]        :: Display/Set BST",
        r"echo [on|off]       :: Display/Set TTY echo",
        r"save                :: Save time to BKP",
        r"load                :: Load time from BKP",
        r"help                :: Display help",
    ] {
        cli_println!("{}", line);
        Timer::after_millis(5).await;
    }
}

#[cfg(feature = "usb-console")]
fn set_echo(a: bool) {
    v203::usb_console::ECHO.store(a, Ordering::Relaxed);
}

#[cfg(feature = "usb-console")]
fn get_echo() -> bool {
    v203::usb_console::ECHO.load(Ordering::Relaxed)
}

#[cfg(not(feature = "usb-console"))]
fn set_echo(a: bool) {
    v203::serial_console::PORT1.echo.store(a, Ordering::Relaxed);
}

#[cfg(not(feature = "usb-console"))]
fn get_echo() -> bool {
    v203::serial_console::PORT1.echo.load(Ordering::Relaxed)
}

#[embassy_executor::task]
pub async fn cli_handler(chan: RxReceiverType) {
    set_echo(true);
    print_banner().await;
    cli_println!(">> CLI commands: `help`");
    loop {
        match chan.receive().await {
            RxLine::Line(line) => {
                if !line.is_empty() {
                    let mut it = line.split_ascii_whitespace();
                    match it.next() {
                        Some("pwm") => {
                            match it.next() {
                                Some("on") => {
                                    PWM_ENABLE.store(true, Ordering::Relaxed);
                                }
                                Some("off") => {
                                    PWM_ENABLE.store(false, Ordering::Relaxed);
                                }
                                _ => {}
                            }
                            cli_println!(">> PWM_ENABLE: {}", PWM_ENABLE.load(Ordering::Relaxed));
                        }
                        Some("time") => {
                            if let Some(t) = it.next() {
                                let mut now = crate::NOW.lock().await;
                                let mut parts = t.splitn(3, ":");
                                if let (Some(hh), Some(mm), Some(ss)) =
                                    (parts.next(), parts.next(), parts.next())
                                {
                                    if let Ok(h) = hh.parse::<u8>() {
                                        *now = now.replace_hour(h).unwrap_or(*now);
                                    }
                                    if let Ok(m) = mm.parse::<u8>() {
                                        *now = now.replace_minute(m).unwrap_or(*now);
                                    }
                                    if let Ok(s) = ss.parse::<u8>() {
                                        *now = now.replace_second(s).unwrap_or(*now);
                                    }
                                }
                            }
                            save_bkp_time().await;
                            print_time().await;
                        }
                        Some("date") => {
                            if let Some(d) = it.next() {
                                let mut now = crate::NOW.lock().await;
                                let mut parts = d.splitn(3, "-");
                                if let (Some(yyyy), Some(mm), Some(dd)) =
                                    (parts.next(), parts.next(), parts.next())
                                {
                                    if let Ok(y) = yyyy.parse::<i32>() {
                                        *now = now.replace_year(y).unwrap_or(*now);
                                    }
                                    if let Ok(m) = mm.parse::<u8>() {
                                        if let Ok(m) = Month::try_from(m) {
                                            *now = now.replace_month(m).unwrap_or(*now);
                                        }
                                    }
                                    if let Ok(d) = dd.parse::<u8>() {
                                        *now = now.replace_day(d).unwrap_or(*now);
                                    }
                                }
                            }
                            save_bkp_time().await;
                            print_time().await;
                        }
                        Some("bst") => {
                            match it.next() {
                                Some("on") => {
                                    let mut now = crate::NOW.lock().await;
                                    *now = now.replace_offset(UtcOffset::from_hms(1, 0, 0).unwrap())
                                }
                                Some("off") => {
                                    let mut now = crate::NOW.lock().await;
                                    *now = now.replace_offset(UtcOffset::from_hms(0, 0, 0).unwrap())
                                }
                                _ => {}
                            }
                            save_bkp_time().await;
                            print_time().await;
                        }
                        Some("help") => {
                            print_help().await;
                        }
                        Some("save") => {
                            save_bkp_time().await;
                            print_time().await;
                        }
                        Some("load") => match load_bkp_time() {
                            Ok(ts) => {
                                let since_tick = rtc::uptime_ms()
                                    .saturating_sub(crate::TICK_UPTIME.load(Ordering::Relaxed));
                                *crate::NOW.lock().await =
                                    ts - SignedDuration::milliseconds(since_tick as i64);
                                print_time().await;
                            }
                            Err(_) => cli_println!("!! Error loading BKP time"),
                        },
                        Some("echo") => {
                            if it.next().unwrap_or("on") == "on" {
                                cli_println!(">> ECHO ON");
                                set_echo(true);
                            } else {
                                cli_println!(">> ECHO OFF");
                                set_echo(false);
                            }
                        }
                        Some(rx) => cli_println!("-- ERROR: {}", rx),
                        None => {}
                    }

                    if get_echo() {
                        cli_print!("## ");
                    }
                }
            }
            RxLine::Connected => {
                if get_echo() {
                    print_banner().await;
                    cli_println!(">> CLI commands: `help`");
                    print_time().await;
                    cli_print!("## ");
                }
            }
            _ => {
                // RxLine::Empty | RxLine::Esc | RxLine::NotAscii => {
                if get_echo() {
                    cli_print!("\r\n## ");
                }
            }
        }
    }
}
