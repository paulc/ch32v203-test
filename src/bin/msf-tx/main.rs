#![no_std]
#![no_main]

use ch32_hal::adc::{Adc, Pga, SampleTime, Temperature, VrefInt};
use ch32_hal::bind_interrupts;
use ch32_hal::exti::ExtiInput;
use ch32_hal::gpio::Pull;
use ch32_hal::time::Hertz;
use ch32_hal::timer::low_level::CountingMode;
use ch32_hal::timer::simple_pwm::{PwmPin, SimplePwm};
use ch32_hal::timer::Channel as TimerChannel;

use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Ticker, Timer};

use time::{OffsetDateTime, SignedDuration};

use portable_atomic::{AtomicBool, AtomicU64, Ordering};

use v203::rtc;

#[cfg(feature = "usb-console")]
use v203::{usb_print as cli_print, usb_println as cli_println};

#[cfg(not(feature = "usb-console"))]
use v203::{console_print as cli_print, console_println as cli_println};

mod bkp;
mod cli;
mod msf;

static TICK_UPTIME: AtomicU64 = AtomicU64::new(0);

pub static PWM_ENABLE: AtomicBool = AtomicBool::new(false);
pub static NOW: Mutex<CriticalSectionRawMutex, OffsetDateTime> =
    Mutex::new(OffsetDateTime::UNIX_EPOCH);

#[cfg(feature = "usb-console")]
bind_interrupts!(struct Irqs {
    USB_LP_CAN1_RX0 => ch32_hal::usbd::InterruptHandler<ch32_hal::peripherals::USBD>;
});

#[cfg(not(feature = "usb-console"))]
bind_interrupts!(struct Irqs {
    USART1 => ch32_hal::usart::InterruptHandler<ch32_hal::peripherals::USART1>;
});

const VREFINT: u32 = 1200;
const ADC_COUNT: u32 = 4095;

#[cfg(not(feature = "panic-uart"))]
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    loop {}
}

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(spawner: Spawner) -> ! {
    let reset = rtc::reset_cause(); // first thing, before init/await
    let rtc_init = rtc::rtc_init().is_ok();

    let mut config = ch32_hal::Config::default();
    config.rcc = ch32_hal::rcc::Config::SYSCLK_FREQ_96MHZ_HSE;
    let p = ch32_hal::init(config);

    // Pull down all GPIOs to reduce sleep current
    rtc::gpio_all_pulldown(false);

    // Create main task for USB console join
    let main_task = async {
        // PWM LED
        let led_pin = PwmPin::new_ch1::<1>(p.PA15); // TIM2_CH1
        let mut led_pwm = SimplePwm::new(
            p.TIM2,
            Some(led_pin),
            None,
            None,
            None,
            Hertz::khz(1),
            CountingMode::EdgeAlignedUp,
        );
        led_pwm.set_duty(TimerChannel::Ch1, led_pwm.get_max_duty() / 100);
        led_pwm.enable(TimerChannel::Ch1);

        // Read ADC
        let mut adc_pin = p.PA7;
        let mut adc = Adc::new(p.ADC1, Default::default());

        let vref = adc.convert(&mut VrefInt, SampleTime::CYCLES71_5, Pga::X1);
        let vdda_mv = (ADC_COUNT * VREFINT) / vref as u32;
        let vbat = adc.convert(&mut adc_pin, SampleTime::CYCLES71_5, Pga::X1);
        let vbat_mv = (vbat as u32 * vdda_mv) / ADC_COUNT;
        let temp = adc.convert(&mut Temperature, SampleTime::CYCLES71_5, Pga::X1);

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

        cli_println!(
            ">> INIT: cause={} rst={} csr={} rtc_init={} vbat={}mV temp={}",
            reset.cause.as_str(),
            reset.rst_flags,
            reset.pwr_csr,
            rtc_init,
            vbat_mv,
            temp
        );

        // On/Off
        let mut standby = ExtiInput::new(p.PA0, p.EXTI0, Pull::Down);
        standby.wait_for_low().await; // Make sure PA0 is low
        spawner.spawn(standby_handler(standby).unwrap());

        // MSF PWM
        let pwm_pin = PwmPin::new_ch1::<2>(p.PB4); // TIM3_CH1
        let mut pwm = SimplePwm::new(
            p.TIM3,
            Some(pwm_pin),
            None,
            None,
            None,
            Hertz::khz(60),
            CountingMode::EdgeAlignedUp,
        );

        // Set duty cycle and disable PWM (wait for PWM_ENABLE)
        pwm.set_duty(TimerChannel::Ch1, pwm.get_max_duty() / 2);
        pwm.disable(TimerChannel::Ch1);

        // Try to recover clock
        if let Ok(ts) = bkp::load_bkp_time() {
            let wait = 1000 - ts.millisecond() as u64;
            Timer::after_millis(wait).await;
            *NOW.lock().await = ts + SignedDuration::milliseconds(wait as i64); // whole second
            TICK_UPTIME.store(rtc::uptime_ms(), Ordering::Relaxed);
        }
        let mut ticker = Ticker::every(Duration::from_secs(1));

        print_time().await;

        cli_print!(">> CLI commands: `help`\r\n## ");

        let (mut a, mut b) = (0_u64, 0_u64);
        loop {
            ticker.next().await;
            {
                let now = {
                    // Make sure we dont hold lock
                    let mut now = NOW.lock().await;
                    *now = now
                        .checked_add(SignedDuration::SECOND)
                        .expect("Clock Overflow");
                    *now
                };
                // Store tick_uptime
                TICK_UPTIME.store(rtc::uptime_ms(), Ordering::Relaxed);
                let s = now.second();
                match s {
                    0 => {
                        msf::send_minute_marker(&mut pwm).await;

                        // MSF bitstream encodes the next minute
                        (a, b) = msf::MsfTime::from(
                            now.checked_add(SignedDuration::MINUTE)
                                .expect("Clock Overflow"),
                        )
                        .to_frame();
                    }
                    _ => msf::send_ab(&mut pwm, (a >> s) & 1, (b >> s) & 1).await,
                }
            }
        }
    };

    #[cfg(feature = "usb-console")]
    {
        use ch32_hal::peripherals::USBD;
        use ch32_hal::usbd::Driver;

        use embassy_futures::join::join;
        use v203::usb_console::make_cli_handler;
        use v203::usb_serial;

        let driver: Driver<'static, USBD> = Driver::new(p.USBD, Irqs, p.PA12, p.PA11);
        let (usb_handler, rx_channel) = make_cli_handler();

        spawner.spawn(cli::cli_handler(rx_channel).unwrap());
        join(usb_serial::init(driver, spawner, usb_handler), main_task).await;
    }

    #[cfg(not(feature = "usb-console"))]
    {
        use ch32_hal::usart;
        use embassy_sync::channel::Channel;
        use static_cell::StaticCell;

        use v203::cli_types::RxChannelType;
        use v203::serial_console::{serial1_read, serial1_write};

        static RX_CHANNEL: StaticCell<RxChannelType> = StaticCell::new();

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
        spawner.spawn(cli::cli_handler(rx_receiver).unwrap());
        main_task.await;
    }
    // Not reached
    loop {}
}

#[embassy_executor::task]
pub async fn standby_handler(mut standby: ExtiInput<'static>) {
    loop {
        standby.wait_for_high().await;
        Timer::after_millis(100).await; // Debounce
        if standby.is_high() {
            cli_println!(">>> STANDBY");
            bkp::save_bkp_time().await;
            Timer::after_millis(500).await;
            let _ = rtc::standby_for_ms(u32::MAX, false, true);
        }
    }
}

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
