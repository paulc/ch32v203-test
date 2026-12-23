#![no_std]
#![no_main]

use ch32_hal::adc::Adc;
use ch32_hal::bind_interrupts;
use ch32_hal::exti::ExtiInput;
use ch32_hal::gpio::{Level, Output, Pull, Speed};
use ch32_hal::i2c::I2c;
use ch32_hal::time::Hertz;
use ch32_hal::usart;

use embassy_embedded_hal::adapter::BlockingAsync;
use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_executor::Spawner;
use embassy_futures::join::join3;
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::mutex::Mutex;
use embassy_time::{with_timeout, Duration, Ticker, TimeoutError, Timer};

use portable_atomic::Ordering;
use static_cell::StaticCell;

use v203::aht20::{Aht20Async, Aht20Reading};
use v203::bmp280::{Bmp280Async, Bmp280Reading};
use v203::cli_types::RxChannelType;
use v203::jdy23::{
    idle_ms, retry_cmd, send_cmd, serial_handler, status_handler, CLI_LOCK, JDY23_ADVIN,
    STANDBY_SIGNAL,
};
use v203::rtc;
use v203::rtc::{reset_cause, ResetCause};
use v203::serial_console::{serial1_read, serial1_write};
use v203::status::{board_status, BoardStatus};
use v203::uart_write;

static RX_CHANNEL: StaticCell<RxChannelType> = StaticCell::new();
bind_interrupts!(struct Irqs {
    USART1 => ch32_hal::usart::InterruptHandler<ch32_hal::peripherals::USART1>;
    USART2 => ch32_hal::usart::InterruptHandler<ch32_hal::peripherals::USART2>;
});

const PANIC_BKP: usize = 1;
const PANIC_FLAG: u16 = 0xabcd;
const CLI_IDLE_MS: u64 = 5000;
const ADVIN: u8 = 7;
const STANDBY_TIME_MS: u32 = 30000;
const JDY23_TIMEOUT_MS: u64 = 500;
const JDY23_COMMAND_TIMEOUT_MS: u64 = 2000;

// gpio_all_pulldown: PA1 = PWRC, PA2 = JDY-23 RXD: both idle high
const GPIO_PULL_UP: [u16; 4] = [(1 << 1) | (1 << 2), 0, 0, 0];

#[derive(Clone, serde::Serialize)]
struct Response {
    status: BoardStatus,
    aht20: Option<Aht20Reading>,
    bmp280: Option<Bmp280Reading>,
}

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    // Write panic flag to BKP#1
    rtc::bkp_write(PANIC_BKP, PANIC_FLAG);
    rtc::standby_for_ms(1000, false, true)
}

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(spawner: Spawner) -> ! {
    let reset = reset_cause(); // first thing, before init/await
    let woke_from_standby = reset.cause == rtc::ResetCause::StandbyWake;

    let config = ch32_hal::Config::default();
    let p = ch32_hal::init(config);
    let rtc_init = rtc::rtc_init().is_ok();
    let panic = rtc::bkp_read(PANIC_BKP) == PANIC_FLAG;

    rtc::gpio_all_pulldown(false, GPIO_PULL_UP);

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

    let mut adc = Adc::new(p.ADC1, Default::default());
    let mut adc_pin = p.PA7;

    uart_write!(
        uart_tx,
        "--- WAKE: cause={} rst={} csr={} rtc_init={} panic={}\r\n",
        reset.cause.as_str(),
        reset.rst_flags,
        reset.pwr_csr,
        rtc_init,
        panic,
    );

    let board_status = board_status(&mut adc, &mut adc_pin);
    uart_write!(uart_tx, ">>> BOARD STATUS: {:?}\r\n", board_status);

    if reset.cause == rtc::ResetCause::Nrst {
        // NRST - wait for SDI
        uart_write!(uart_tx, " -> NRST\r\n");
        Timer::after_millis(1000).await;
    }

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
    let mut _led = Output::new(p.PA15, Level::Low, Default::default());
    let mut status = ExtiInput::new(p.PA0, p.EXTI0, Pull::Down);

    // I2C
    let scl = p.PB6;
    let sda = p.PB7;
    let i2c = I2c::new_blocking::<0>(p.I2C1, scl, sda, Hertz::khz(400), Default::default());
    let i2c_bus = Mutex::<NoopRawMutex, _>::new(BlockingAsync::new(i2c));

    let aht20_device = I2cDevice::new(&i2c_bus);
    let bmp280_device = I2cDevice::new(&i2c_bus);

    let mut aht20 = Aht20Async::new(aht20_device, embassy_time::Delay, 0x38);
    let mut bmp280 = Bmp280Async::new(bmp280_device, embassy_time::Delay, 0x77);

    if woke_from_standby && !panic {
        let mut buf_c = [0_u8; 16];

        if status.is_high() {
            uart_write!(uart_tx, ">>> CONNECTED\r\n");
            // Read sensors and wait for command
            match join3(
                aht20.read(),
                async {
                    match bmp280.init_low_power().await {
                        Ok(()) => bmp280.force_measurement().await,
                        Err(e) => Err(e),
                    }
                },
                with_timeout(
                    Duration::from_millis(JDY23_COMMAND_TIMEOUT_MS),
                    jdy23_rx.read_until_idle(&mut buf_c),
                ),
            )
            .await
            {
                (aht20, bmp280, Ok(Ok(n))) => {
                    let response = Response {
                        status: board_status,
                        aht20: aht20.ok(),
                        bmp280: bmp280.ok(),
                    };
                    let mut buf_r = [0_u8; 256];
                    let ser = serde_json_core::to_slice(&response, &mut buf_r);

                    match core::str::from_utf8(&buf_c[..n]).and_then(|r| Ok(r.trim_ascii())) {
                        Ok("DATA") => {
                            if let Ok(len) = ser {
                                match match jdy23_tx.write(&buf_r[..len]).await {
                                    Ok(_) => jdy23_tx.write(b"\r\n").await,
                                    Err(e) => Err(e),
                                } {
                                    Ok(_) => {
                                        let _ = uart_tx.write(b">>> SENT: ").await;
                                        let _ = uart_tx.write(&buf_r[..len]).await;
                                        let _ = uart_tx.write(b"\r\n").await;
                                        let _ = uart_tx.flush().await;
                                    }
                                    Err(_) => uart_write!(uart_tx, "!!! WriteError"),
                                }
                            } else {
                                let _ = jdy23_tx
                                    .write(b"{ \"error\": \"SerialisationError\" }\r\n")
                                    .await;
                            }
                        }
                        Ok(cmd) => {
                            let _ = jdy23_tx.write(b"{ \"error\": \"InvalidCmd\" }\r\n").await;
                            uart_write!(uart_tx, "!!! Invalid Cmd: {}", cmd);
                        }
                        _ => {
                            let _ = jdy23_tx.write(b"{ \"error\": \"InvalidUtf8\" }\r\n").await;
                            uart_write!(uart_tx, "!!! Invalid UTF8");
                        }
                    }
                }
                (_, _, Ok(Err(_e))) => uart_write!(uart_tx, "!!! RX ERROR\r\n"),
                (_, _, Err(TimeoutError)) => uart_write!(uart_tx, "!!! TIMEOUT\r\n"),
            }

            if let Some(response) = match with_timeout(
                Duration::from_millis(JDY23_TIMEOUT_MS),
                jdy23_rx.read_until_idle(&mut buf_c),
            )
            .await
            {
                Ok(Ok(n)) => core::str::from_utf8(&buf_c[..n])
                    .and_then(|r| Ok(r.trim_ascii()))
                    .ok(),
                _ => None,
            } {
                uart_write!(uart_tx, ">>> RESPONSE: {}\r\n", response);
            }

            // Disconnect
            let _ = send_cmd(&mut jdy23_tx, &mut jdy23_rx, &mut pwrc, b"AT+DISC").await;
        } else {
            uart_write!(uart_tx, ">>> TIMER WAKE\r\n");

            match retry_cmd(
                &mut jdy23_tx,
                &mut jdy23_rx,
                &mut pwrc,
                b"AT+STAT",
                b"+STAT:00",
            )
            .await
            {
                Ok(_) => uart_write!(uart_tx, ">>> JDY23 OK\r\n"),
                Err(e) => {
                    // JDY23 isnt responding - panic should force reset
                    uart_write!(uart_tx, "!!! JDY23 ERROR: {:?}\r\n", e);
                    panic!("JDY23");
                }
            }
        }
        uart_write!(uart_tx, ">>> STANDBY\r\n");
        let _ = retry_cmd(&mut jdy23_tx, &mut jdy23_rx, &mut pwrc, b"AT+SLEEP", b"+OK").await;
        // Wait for status to drop
        let _disconnected = with_timeout(Duration::from_millis(500), status.wait_for_low())
            .await
            .is_ok();
    } else {
        // Cold start

        // Initialise I2C devices
        match aht20.init().await {
            Ok(()) => uart_write!(uart_tx, ">>> AHT20 INIT OK\r\n"),
            Err(e) => uart_write!(uart_tx, "!!! AHT20 INIT ERROR: {:?}\r\n", e),
        }

        match bmp280.init_low_power().await {
            Ok(()) => uart_write!(uart_tx, ">>> BMP280 INIT OK\r\n"),
            Err(e) => uart_write!(uart_tx, "!!! BMP280 INIT ERROR: {:?}\r\n", e),
        }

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

        // Wait for timeout from CLI input
        let mut ticker = Ticker::every(Duration::from_millis(1000));
        loop {
            if !CLI_LOCK.load(Ordering::Relaxed) && idle_ms() > CLI_IDLE_MS {
                break;
            } else {
                ticker.next().await;
            }
        }
    }

    // Clear panic flag
    rtc::bkp_write(PANIC_BKP, 0);
    // Sends AT+SLEEP before standby
    STANDBY_SIGNAL.signal(STANDBY_TIME_MS);
    // Force standby in case signal doesnt work
    Timer::after_millis(500).await;
    rtc::standby_for_ms(STANDBY_TIME_MS, false, true);
}
