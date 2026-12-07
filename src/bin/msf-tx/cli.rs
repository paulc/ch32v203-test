use v203::console_println;
use v203::serial::{RxReceiverType, PORT1};

use portable_atomic::Ordering;
use time::{Month, SignedDuration, UtcOffset};

use crate::bkp::{load_bkp_time, save_bkp_time};
use crate::print_time;

use v203::rtc;

#[embassy_executor::task]
pub async fn serial_handler(chan: RxReceiverType) {
    loop {
        let line = chan.receive().await;
        if !line.is_empty() {
            let mut it = line.split_ascii_whitespace();
            match it.next() {
                Some("help") => {
                    console_println!("time [hh:mm:ss]     :: Display/Set Time");
                    console_println!("date [yyyy-mm-dd]   :: Display/Set Date");
                    console_println!("bst [on|off]        :: Display/Set BST");
                    console_println!("echo [on|off]       :: Display/Set TTY echo");
                    console_println!("save                :: Save time to BKP");
                    console_println!("load                :: Load time from BKP");
                    console_println!("help                :: Display help");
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
                    Err(_) => console_println!("!! Error loading BKP time"),
                },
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
                Some("echo") => {
                    if it.next().unwrap_or("on") == "on" {
                        console_println!("-- ECHO ON");
                        PORT1.echo.store(true, Ordering::Relaxed);
                    } else {
                        console_println!("-- ECHO OFF");
                        PORT1.echo.store(false, Ordering::Relaxed);
                    }
                }
                Some(rx) => console_println!("-- ERROR: {}", rx),
                None => {}
            }
        }
    }
}
