#![no_std]
#![no_main]

use ch32_hal::adc::{Adc, Pga, SampleTime, Temperature, VrefInt};
use ch32_hal::bind_interrupts;
use ch32_hal::exti::ExtiInput;
use ch32_hal::gpio::{Level, Output, Pull, Speed};
use ch32_hal::i2c::I2c;
use ch32_hal::time::Hertz;
use ch32_hal::usart;

use embassy_executor::Spawner;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Ticker, Timer};

use portable_atomic::Ordering;
use static_cell::StaticCell;
use ufmt::uwrite;

use v203::cli_types::RxChannelType;
use v203::jdy23::{idle_ms, send_cmd, serial_handler, status_handler, JDY23_ADVIN};
use v203::rtc;
use v203::rtc::{reset_cause, ResetCause};
use v203::serial_console::{serial1_read, serial1_write};

const ADVIN: u8 = 7;

macro_rules! uart_write {
            ($tx:expr, $($arg:tt)*) => {{
                let mut buf = heapless::String::<64>::new();
                let _ = uwrite!(buf, $($arg)*);
                let _ = $tx.write(buf.as_bytes()).await;
                let _ = $tx.flush().await;
            }};
}

static RX_CHANNEL: StaticCell<RxChannelType> = StaticCell::new();
bind_interrupts!(struct Irqs {
    USART1 => ch32_hal::usart::InterruptHandler<ch32_hal::peripherals::USART1>;
    USART2 => ch32_hal::usart::InterruptHandler<ch32_hal::peripherals::USART2>;
});

#[cfg(not(feature = "panic-uart"))]
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    loop {}
}

const VREFINT: u32 = 1200;
const ADC_COUNT: u32 = 4095;
const RCC_CFG: ch32_hal::rcc::Config = ch32_hal::rcc::Config::SYSCLK_FREQ_96MHZ_HSI;
const STANDBY_TIME_MS: u32 = 60000;

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(spawner: Spawner) -> ! {
    let reset = reset_cause(); // first thing, before init/await
    let woke_from_standby = reset.cause == rtc::ResetCause::StandbyWake;

    let config = ch32_hal::Config {
        rcc: RCC_CFG,
        ..Default::default()
    };
    let p = ch32_hal::init(config);
    let rtc_init = rtc::rtc_init().is_ok();

    rtc::gpio_all_pulldown(false);
    let mut adc = Adc::new(p.ADC1, Default::default());

    // Control uart
    let uart_tx = p.PA9;
    let uart_rx = p.PA10;
    let (mut uart_tx, uart_rx) = match usart::Uart::new(
        p.USART1,
        uart_rx,
        uart_tx,
        Irqs,
        p.DMA1_CH4,
        p.DMA1_CH5,
        usart::Config::default(), // Default to 115200
    ) {
        Ok(uart) => uart.split(),
        Err(_) => {
            panic!("CONTROL TX");
        }
    };

    let mut adc_pin = p.PA7;
    let vref = adc.convert(&mut VrefInt, SampleTime::CYCLES71_5, Pga::X1);
    let vdda_mv = (ADC_COUNT * VREFINT) / vref as u32;
    let vbat = adc.convert(&mut adc_pin, SampleTime::CYCLES71_5, Pga::X1);
    let vbat_mv = (vbat as u32 * vdda_mv) / ADC_COUNT;
    let temp = adc.convert(&mut Temperature, SampleTime::CYCLES71_5, Pga::X1);

    uart_write!(
        uart_tx,
        ">>> WAKE: cause={} rst={} csr={} rtc_init={}\r\n",
        reset.cause.as_str(),
        reset.rst_flags,
        reset.pwr_csr,
        rtc_init,
    );

    uart_write!(
        uart_tx,
        " -> ADC: vref={} vdda={}mV vbat={}/{}mV temp={}\r\n",
        vref,
        vdda_mv,
        vbat,
        vbat_mv,
        temp
    );

    let scl = p.PB6;
    let sda = p.PB7;
    let mut i2c = I2c::new_blocking(p.I2C1, scl, sda, Hertz::hz(100_000), Default::default());

    // JDY23 uart
    let jdy23_tx = p.PA2;
    let jdy23_rx = p.PA3;

    let (mut jdy23_tx, mut jdy23_rx) = match usart::Uart::new(
        p.USART2,
        jdy23_rx,
        jdy23_tx,
        Irqs,
        p.DMA1_CH7,
        p.DMA1_CH6,
        usart::Config::default(), // Default to 115200
    ) {
        Ok(uart) => uart.split(),
        Err(_) => {
            panic!("JDY23 UART");
        }
    };

    let mut pwrc = Output::new(p.PA1, Level::High, Speed::Low);
    let mut led = Output::new(p.PA15, Level::Low, Default::default());
    let status = ExtiInput::new(p.PA0, p.EXTI0, Pull::Down);

    if woke_from_standby {
        // led.set_high();
        let mut buf = [0_u8; 64];
        if status.is_high() {
            uart_write!(uart_tx, ">>> CONNECTED\r\n");
            match jdy23_rx.read_until_idle(&mut buf).await {
                Ok(n) => uart_write!(
                    uart_tx,
                    ">> RX: {}",
                    core::str::from_utf8(&buf[..n]).unwrap_or("<UTF8 Error>")
                ),
                Err(_) => uart_write!(uart_tx, ">> READ ERROR"),
            }
            let mut counter = 0_u32;
            while status.is_high() {
                if counter > 5 {
                    let _ = send_cmd(&mut jdy23_tx, &mut jdy23_rx, &mut pwrc, b"AT+DISC").await;
                } else {
                    uart_write!(jdy23_tx, ">> COUNT: {}\r\n", counter);
                }
                counter += 1;
                let _ = Timer::after_millis(1000).await;
            }
        } else {
            uart_write!(uart_tx, ">>> TIMER WAKE\r\n");
            match send_cmd(&mut jdy23_tx, &mut jdy23_rx, &mut pwrc, b"AT+STAT").await {
                Ok(r) => uart_write!(uart_tx, ">>> STATUS: {}\r\n", r.trim_ascii()),
                Err(e) => uart_write!(uart_tx, "!!! ERROR: {:?}\r\n", e),
            }
        }
        uart_write!(uart_tx, ">>> STANDBY\r\n");
        let _ = send_cmd(&mut jdy23_tx, &mut jdy23_rx, &mut pwrc, b"AT+SLEEP").await;
        // led.set_low();
        rtc::gpio_all_pulldown(false);
        rtc::standby_for_ms(STANDBY_TIME_MS, false, true);
    } else {
        // Scan I2C Bus
        uart_write!(uart_tx, "Scan I2C bus: START\r\n");
        for addr in 1..=127 {
            let mut buf = [0u8; 1];
            if i2c.blocking_read(addr, &mut buf).is_ok() {
                uart_write!(
                    uart_tx,
                    ">> Found I2C device at address: 0x{:02x}\r\n",
                    addr
                );
            }
        }
        uart_write!(uart_tx, "Scan I2C bus: DONE\r\n");

        // Set ADVIN
        JDY23_ADVIN.store(ADVIN, Ordering::Relaxed);

        // Create channel for serial handler
        let rx_chan = RX_CHANNEL.init(Channel::new());
        let rx_sender = rx_chan.sender();
        let rx_receiver = rx_chan.receiver();

        // Spawn serial reader/writer/handler tasks
        spawner.spawn(serial1_read(uart_rx, rx_sender).unwrap());
        spawner.spawn(serial1_write(uart_tx).unwrap());

        if reset.cause == ResetCause::PowerOn {
            // Allow JDY-23 module to initialise
            Timer::after_millis(1000).await;
        }

        spawner.spawn(serial_handler(rx_receiver, jdy23_tx, jdy23_rx, pwrc).unwrap());
        spawner.spawn(status_handler(status).unwrap());

        let mut ticker = Ticker::every(Duration::from_millis(1000));
        loop {
            if idle_ms() > 5000 {
                v203::console_println!(">>> STANDBY");
                rtc::standby_for_ms(STANDBY_TIME_MS, false, true);
            } else {
                led.set_high();
                Timer::after_millis(50).await;
                led.set_low();
                ticker.next().await;
            }
        }
    }
}
