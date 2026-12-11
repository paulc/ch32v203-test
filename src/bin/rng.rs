#![no_std]
#![no_main]

use ch32_hal::bind_interrupts;
use ch32_hal::gpio::{Level, Output};
use ch32_hal::usart;

use embassy_executor::Spawner;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Ticker, Timer};

use portable_atomic::Ordering;
use static_cell::StaticCell;

use v203::cli_types::{RxChannelType, RxLine, RxReceiverType};
use v203::serial_console::{serial1_read, serial1_write, PORT1};
use v203::{console_print, console_println};

use rand::rngs::SmallRng;
use rand::{Rng, RngExt, SeedableRng};

static RX_CHANNEL: StaticCell<RxChannelType> = StaticCell::new();

bind_interrupts!(struct Irqs {
    USART1 => ch32_hal::usart::InterruptHandler<ch32_hal::peripherals::USART1>;
});

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(spawner: Spawner) -> ! {
    let mut config = ch32_hal::Config::default();
    config.rcc = ch32_hal::rcc::Config::SYSCLK_FREQ_144MHZ_HSE;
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

    // RNG
    let mut adc = ch32_hal::adc::Adc::new(p.ADC1, Default::default());
    let seed = rng_seed(&mut adc, &mut ch32_hal::adc::Temperature).unwrap_or(uid() ^ now_ticks());
    let mut rng = SmallRng::seed_from_u64(seed);
    let mut buf = [0_u8; 8];
    rng.fill_bytes(&mut buf);
    console_println!(">> {:?}", buf);

    // LED
    let mut led = Output::new(p.PA15, Level::Low, Default::default());

    let mut _count = 0_u32;
    let mut ticker = Ticker::every(Duration::from_millis(500));
    loop {
        led.set_high();
        Timer::after_millis(100).await;
        led.set_low();
        let rand: u32 = rng.random();

        console_println!("{:08x}", rand);
        ticker.next().await;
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
                        Some("hello") => {
                            console_println!("-- Hello >>{}<<", it.next().unwrap_or("There"))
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
                        Some(rx) => console_println!("-- RX: {}", rx),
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

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    loop {}
}

use ch32_hal::adc::{Adc, AdcChannel, Pga, SampleTime};
use ch32_hal::peripherals::ADC1;

pub fn rng_seed(adc: &mut Adc<'static, ADC1>, chan: &mut impl AdcChannel<ADC1>) -> Option<u64> {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325; // FNV-1a 64-bit offset basis
    let mut prev = u16::MAX;
    let mut changes = 0u32;
    // 1024 samples requires 0.06 bits of entropy per sample for 64-bits
    for _ in 0..1024 {
        let s = adc.convert(chan, SampleTime::CYCLES7_5, Pga::X1);
        changes += (s != prev) as u32;
        prev = s;
        h = (h ^ s as u64).wrapping_mul(0x0000_0100_0000_01b3); // FNV-1a 64-bit prime
    }
    // Check we have at-least 128 changes
    (changes >= 128).then_some(h)
}

fn uid() -> u64 {
    u64::from_le_bytes(ch32_hal::signature::unique_id()[..8].try_into().unwrap())
}

#[cfg(feature = "time-driver-systick")]
const STK: u32 = 0xE000_F000;

#[cfg(feature = "time-driver-systick")]
fn now_ticks() -> u64 {
    loop {
        let hi = unsafe { core::ptr::read_volatile((STK + 0x0C) as *const u32) };
        let lo = unsafe { core::ptr::read_volatile((STK + 0x08) as *const u32) };
        if unsafe { core::ptr::read_volatile((STK + 0x0C) as *const u32) } == hi {
            return ((hi as u64) << 32) | lo as u64;
        }
    }
}

#[cfg(feature = "time-driver-tim2")]
const TIM2: u32 = 0x4000_0000;

#[cfg(feature = "time-driver-tim2")]
fn now_ticks() -> u64 {
    (unsafe { core::ptr::read_volatile((TIM2 + 0x24) as *const u16) }) as u64
}
