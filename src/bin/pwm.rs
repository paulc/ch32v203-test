#![no_std]
#![no_main]

use ch32_hal::bind_interrupts;
use ch32_hal::time::Hertz;
use ch32_hal::timer::low_level::CountingMode;
use ch32_hal::timer::simple_pwm::{PwmPin, SimplePwm};
use ch32_hal::timer::Channel as TimerChannel;
use ch32_hal::usart;

use embassy_executor::Spawner;
use embassy_sync::channel::Channel;
use embassy_time::Timer;

use portable_atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};

use static_cell::StaticCell;

use v203::cli_types::{RxChannelType, RxLine, RxReceiverType};
use v203::console_print;
use v203::console_println;
use v203::serial_console::{serial1_read, serial1_write, PORT1};

static RX_CHANNEL: StaticCell<RxChannelType> = StaticCell::new();

static PWM_ENABLE: AtomicBool = AtomicBool::new(false);
static PWM_FREQ: AtomicU32 = AtomicU32::new(1000);
static PWM_DUTY: AtomicU8 = AtomicU8::new(128);

bind_interrupts!(struct Irqs {
    USART1 => ch32_hal::usart::InterruptHandler<ch32_hal::peripherals::USART1>;
});

#[cfg(not(feature = "panic-uart"))]
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    loop {}
}

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(spawner: Spawner) -> ! {
    let mut config = ch32_hal::Config::default();
    config.rcc = ch32_hal::rcc::Config::SYSCLK_FREQ_144MHZ_HSI;
    let p = ch32_hal::init(config);

    let uart_tx = p.PA9;
    let uart_rx = p.PA10;

    let uart_config = usart::Config::default(); // 115200,N,8,1
    let (uart_tx, uart_rx) = match usart::Uart::new(
        p.USART1,
        uart_rx,
        uart_tx,
        Irqs,
        p.DMA1_CH4,
        p.DMA1_CH5,
        uart_config,
    ) {
        Ok(uart) => uart.split(),
        Err(_) => {
            panic!("UART_TX");
        }
    };

    // Create channel for serial handler
    let rx_chan = RX_CHANNEL.init(Channel::new());
    let rx_sender = rx_chan.sender();
    let rx_receiver = rx_chan.receiver();

    // Spawn serial reader/writer/handler tasks
    spawner.spawn(serial1_read(uart_rx, rx_sender).unwrap());
    spawner.spawn(serial1_write(uart_tx).unwrap());
    spawner.spawn(serial_handler(rx_receiver).unwrap());

    console_println!(">> SERIAL INIT");

    // PWM LED
    let led = PwmPin::new_ch1::<1>(p.PA15); // TIM2_CH1
    let mut pwm = SimplePwm::new(
        p.TIM2,
        Some(led),
        None,
        None,
        None,
        Hertz::khz(1),
        CountingMode::EdgeAlignedUp,
    );

    let mut max_duty = pwm.get_max_duty();
    console_println!(">> PWM INIT: max_duty_cycle={}", max_duty);
    pwm.set_duty(TimerChannel::Ch1, max_duty / 2);

    loop {
        pwm.set_frequency(Hertz::hz(PWM_FREQ.load(Ordering::Relaxed)));
        if pwm.get_max_duty() != max_duty {
            max_duty = pwm.get_max_duty();
            console_println!(">> max_duty_cycle={}", max_duty);
        }
        pwm.set_duty(
            TimerChannel::Ch1,
            (max_duty / 256) * (PWM_DUTY.load(Ordering::Relaxed) as u32 % 256),
        );
        if PWM_ENABLE.load(Ordering::Relaxed) {
            pwm.enable(TimerChannel::Ch1);
        } else {
            pwm.disable(TimerChannel::Ch1);
        }
        Timer::after_millis(200).await;
    }
}

#[embassy_executor::task]
pub async fn serial_handler(chan: RxReceiverType) {
    loop {
        match chan.receive().await {
            RxLine::Line(line) => {
                if !line.is_empty() {
                    let mut it = line.split_ascii_whitespace();
                    match it.next() {
                        Some("enable") => {
                            PWM_ENABLE.store(true, Ordering::Relaxed);
                            console_println!("-- PWM Enable");
                        }
                        Some("disable") => {
                            PWM_ENABLE.store(false, Ordering::Relaxed);
                            console_println!("-- PWM Disable");
                        }
                        Some("freq") => {
                            if let Some(f) = it.next() {
                                if let Ok(f) = f.parse::<u32>() {
                                    PWM_FREQ.store(f, Ordering::Relaxed);
                                    console_println!("-- Set PWM Freq: {}", f);
                                } else {
                                    console_println!("-- ERROR");
                                }
                            } else {
                                console_println!(
                                    "-- PWM Freq: {}",
                                    PWM_FREQ.load(Ordering::Relaxed)
                                );
                            }
                        }
                        Some("duty") => {
                            if let Some(d) = it.next() {
                                if let Ok(d) = d.parse::<u8>() {
                                    PWM_DUTY.store(d, Ordering::Relaxed);
                                    console_println!("-- Set PWM Duty: {}", d);
                                } else {
                                    console_println!("-- ERROR");
                                }
                            } else {
                                console_println!(
                                    "-- PWM Duty: {}",
                                    PWM_DUTY.load(Ordering::Relaxed)
                                );
                            }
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
        }
    }
}
