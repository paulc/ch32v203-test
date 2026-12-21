#![no_std]
#![no_main]

use ch32_hal::adc::{Adc, AdcChannel, Pga, SampleTime, Temperature, VrefInt};
use ch32_hal::bind_interrupts;
use ch32_hal::gpio::{Level, Output};
use ch32_hal::i2c::I2c;
use ch32_hal::rcc;
use ch32_hal::time::Hertz;
use ch32_hal::usart::{Config as UartConfig, Uart};

use core::cell::RefCell;
use critical_section::Mutex;

use embedded_hal::delay::DelayNs;
use embedded_hal_bus::i2c::CriticalSectionDevice;

use v203::aht20::Aht20Blocking;
use v203::bmp280::Bmp280Blocking;
use v203::rtc;
use v203::uart_write_blocking as uart_write;
use v203::FP3;

#[cfg(not(feature = "panic-uart"))]
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    loop {}
}

bind_interrupts!(struct Irqs {
    USART1 => ch32_hal::usart::InterruptHandler<ch32_hal::peripherals::USART1>;
});

const VREFINT: u32 = 1200;
const ADC_COUNT: u32 = 4095;
const RCC_CFG: rcc::Config = rcc::Config::SYSCLK_FREQ_96MHZ_HSI;

static DELAY: Mutex<RefCell<Option<ch32_hal::delay::Delay>>> = Mutex::new(RefCell::new(None));

pub struct Delay;

impl DelayNs for Delay {
    fn delay_ns(&mut self, ns: u32) {
        critical_section::with(|cs| {
            DELAY
                .borrow(cs)
                .borrow_mut()
                .as_mut()
                .and_then(|d| Some(d.delay_ns(ns)));
        });
    }
}

#[qingke_rt::entry]
fn main() -> ! {
    let reset = rtc::reset_cause(); // first thing, before init/await

    let config = ch32_hal::Config {
        rcc: RCC_CFG,
        ..Default::default()
    };

    let p = ch32_hal::init(config);
    let rtc_init = rtc::rtc_init().is_ok();

    rtc::gpio_all_pulldown(false);

    // UART
    let uart_tx = p.PA9;
    let uart_rx = p.PA10;
    let (mut uart_tx, _uart_rx) = match Uart::new(
        p.USART1,
        uart_rx,
        uart_tx,
        Irqs,
        p.DMA1_CH4,
        p.DMA1_CH5,
        UartConfig::default(), // 115200,N,8,1
    ) {
        Ok(uart) => uart.split(),
        Err(_) => {
            panic!("UART");
        }
    };

    // Create shared delay
    critical_section::with(|cs| {
        DELAY.borrow(cs).replace(Some(ch32_hal::delay::Delay));
    });

    // LED
    let mut _led = Output::new(p.PA15, Level::Low, Default::default());

    // ADC
    let mut adc_pin = p.PA7;
    let mut adc = Adc::new(p.ADC1, Default::default());

    uart_write!(
        uart_tx,
        "--- WAKE: cause={} rst={} csr={} rtc_init={}\r\n",
        reset.cause.as_str(),
        reset.rst_flags,
        reset.pwr_csr,
        rtc_init,
    );
    uart_write!(
        uart_tx,
        " -> BOARD STATUS: {:?}\r\n",
        get_status(&mut adc, &mut adc_pin)
    );

    if reset.cause == rtc::ResetCause::Nrst || reset.cause == rtc::ResetCause::PowerOn {
        uart_write!(uart_tx, " -> WAIT\r\n");
        Delay.delay_ms(500);
    }

    // I2C
    let scl = p.PB6;
    let sda = p.PB7;
    let mut i2c = I2c::new_blocking(p.I2C1, scl, sda, Hertz::hz(100_000), Default::default());

    // Scan I2C Bus
    scan_i2c(&mut i2c, &mut uart_tx);

    let i2c_bus = Mutex::new(RefCell::new(i2c));

    let aht20_device = CriticalSectionDevice::new(&i2c_bus);
    let mut aht20 = Aht20Blocking::new(aht20_device, Delay, 0x38);
    match aht20.init() {
        Ok(()) => uart_write!(uart_tx, ">>> AHT20 INIT OK\r\n"),
        Err(e) => uart_write!(uart_tx, "!!! AHT20 INIT ERROR: {:?}\r\n", e),
    }

    let bmp280_device = CriticalSectionDevice::new(&i2c_bus);
    let mut bmp280 = Bmp280Blocking::new(bmp280_device, Delay, 0x77);
    match bmp280.init_low_power() {
        Ok(()) => uart_write!(uart_tx, ">>> BMP280 INIT OK\r\n"),
        Err(e) => uart_write!(uart_tx, "!!! BMP280 INIT ERROR: {:?}\r\n", e),
    }

    loop {
        uart_write!(
            uart_tx,
            " -> BOARD STATUS: {:?}\r\n",
            get_status(&mut adc, &mut adc_pin)
        );
        match aht20.read() {
            Ok(r) => uart_write!(
                uart_tx,
                ">>> AHT20: Temp: {} RH: {}\r\n",
                FP3(r.temp),
                FP3(r.rh)
            ),
            Err(e) => uart_write!(uart_tx, "!!! AHT20 ERROR: {:?}\r\n", e),
        }
        match bmp280.force_measurement() {
            Ok(r) => uart_write!(
                uart_tx,
                ">>> BMP280: Temp: {} Pressure: {}\r\n",
                FP3(r.temp),
                FP3(r.pressure)
            ),
            Err(e) => uart_write!(uart_tx, "!!! BMP280 ERROR: {:?}\r\n", e),
        }
        Delay.delay_ms(10000);
    }
}

fn scan_i2c<'a>(
    mut i2c: impl embedded_hal::i2c::I2c,
    uart_tx: &mut ch32_hal::usart::UartTx<'a, ch32_hal::peripherals::USART1, ch32_hal::mode::Async>,
) {
    uart_write!(uart_tx, "Scan I2C bus: START\r\n");
    for addr in 1..=127 {
        let mut buf = [0u8; 1];
        if i2c.read(addr, &mut buf).is_ok() {
            uart_write!(
                uart_tx,
                ">> Found I2C device at address: 0x{:02x}\r\n",
                addr
            );
        }
    }
    uart_write!(uart_tx, "Scan I2C bus: DONE\r\n");
}

#[derive(ufmt::derive::uDebug)]
struct BoardStatus {
    vdda_mv: u32,
    vbat_mv: u32,
    temp: u16,
}

fn get_status<P>(
    adc: &mut Adc<'static, ch32_hal::peripherals::ADC1>,
    vbat_pin: &mut P,
) -> BoardStatus
where
    P: AdcChannel<ch32_hal::peripherals::ADC1>,
{
    let vref = adc.convert(&mut VrefInt, SampleTime::CYCLES71_5, Pga::X1);
    let vdda_mv = (ADC_COUNT * VREFINT) / vref as u32;
    let vbat = adc.convert(vbat_pin, SampleTime::CYCLES71_5, Pga::X1);
    let vbat_mv = (vbat as u32 * vdda_mv) / ADC_COUNT;
    let temp = adc.convert(&mut Temperature, SampleTime::CYCLES71_5, Pga::X1);
    BoardStatus {
        vdda_mv,
        vbat_mv,
        temp,
    }
}
