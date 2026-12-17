#![no_std]
#![no_main]

//
// This example connects to a JDY23 BLE/Serial module over USART2
// with a simple CLI on the serial console (USART1). When the JDY23
// is connected the CLI implements a transparent TX/RX mode.
//
// The JDT23 always starts at 9600 baud when powered on and after reset
// (AT+RST) but will retain the set baud rate while powered on so we
// dont know what starting state it is in - `check_baud` forces to 115200
//
// Chainging the BLE params (AT+NAME/AT+ADVIN/AT+MAC etc) only takes
// effect after reset (AT+RST)
//
// (Note MacOS caches the device name so you need to change MAC as well)
//
use ch32_hal::bind_interrupts;
use ch32_hal::exti::ExtiInput;
use ch32_hal::gpio::{Level, Output, Pull, Speed};
use ch32_hal::usart;
use ch32_hal::wdg::IndependentWatchdog;

use embassy_executor::Spawner;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Ticker, Timer};

use static_cell::StaticCell;

use v203::cli_types::RxChannelType;
use v203::console_println;
use v203::jdy23::{serial_handler, status_handler};
use v203::rtc::{reset_cause, ResetCause};
use v203::serial_console::{serial1_read, serial1_write};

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

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(spawner: Spawner) -> ! {
    let reset = reset_cause(); // first thing, before init

    let mut config = ch32_hal::Config::default();
    config.rcc = ch32_hal::rcc::Config::SYSCLK_FREQ_144MHZ_HSI;
    let p = ch32_hal::init(config);

    let mut wdg = IndependentWatchdog::new(p.IWDG, 5_000_000); // 5s
    wdg.unleash();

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
            panic!("UART");
        }
    };

    // Create channel for serial handler
    let rx_chan = RX_CHANNEL.init(Channel::new());
    let rx_sender = rx_chan.sender();
    let rx_receiver = rx_chan.receiver();

    // Spawn serial reader/writer/handler tasks
    spawner.spawn(serial1_read(uart_rx, rx_sender).unwrap());
    spawner.spawn(serial1_write(uart_tx).unwrap());

    console_println!(">>> INIT: {}", reset.cause.as_str());

    if reset.cause == ResetCause::PowerOn {
        // Allow JDY-23 module to initialise
        Timer::after_millis(1000).await;
    }
    // Create JDY23 uart
    let jdy23_tx = p.PA2;
    let jdy23_rx = p.PA3;

    let (jdy23_tx, jdy23_rx) = match usart::Uart::new(
        p.USART2,
        jdy23_rx,
        jdy23_tx,
        Irqs,
        p.DMA1_CH7,
        p.DMA1_CH6,
        usart::Config::default(), // Default to 115200 - use check_baud to force module
    ) {
        Ok(uart) => uart.split(),
        Err(_) => {
            panic!("JDY23");
        }
    };

    // PWRC
    let pwrc = Output::new(p.PA1, Level::High, Speed::Low);

    // ALlow serial port to flush
    let _ = Timer::after_millis(100).await;

    spawner.spawn(serial_handler(rx_receiver, jdy23_tx, jdy23_rx, pwrc).unwrap());

    let status = ExtiInput::new(p.PA0, p.EXTI0, Pull::Down);
    spawner.spawn(status_handler(status).unwrap());

    // LED
    let mut led = Output::new(p.PA15, Level::Low, Default::default());
    let mut ticker = Ticker::every(Duration::from_millis(2000));
    loop {
        wdg.pet();
        led.set_high();
        Timer::after_millis(200).await;
        led.set_low();
        ticker.next().await;
    }
}
