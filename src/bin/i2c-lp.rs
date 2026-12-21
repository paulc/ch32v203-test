#![no_std]
#![no_main]

use ch32_hal::adc::Adc;
use ch32_hal::gpio::{Level, Output};
use ch32_hal::i2c::I2c;
use ch32_hal::time::Hertz;
use ch32_hal::usart::{Config as UartConfig, Uart};

use core::cell::RefCell;
use critical_section::Mutex;
use embedded_hal::delay::DelayNs;
use embedded_hal_bus::i2c::CriticalSectionDevice;

use v203::aht20::Aht20Blocking;
use v203::bmp280::Bmp280Blocking;
use v203::delay::Delay;
use v203::rtc;
use v203::status::board_status;
use v203::uart_write_blocking as uart_write;
use v203::FP3;

const PANIC_BKP: usize = 1;
const PANIC_FLAG: u16 = 0xabcd;

#[cfg(not(feature = "panic-uart"))]
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    // Write panic flag to BKP#1
    rtc::bkp_write(PANIC_BKP, PANIC_FLAG);
    rtc::standby_for_ms(1000, false, true)
}

#[qingke_rt::entry]
fn main() -> ! {
    let reset = rtc::reset_cause(); // first thing, before init/await

    let config = ch32_hal::Config {
        ..Default::default()
    };

    let p = ch32_hal::init(config);
    let rtc_init = rtc::rtc_init().is_ok();
    let panic = rtc::bkp_read(PANIC_BKP) == PANIC_FLAG;

    rtc::gpio_all_pulldown(false, [0, 0, 0, 0]);

    // UART
    let uart_tx = p.PA9;
    let uart_rx = p.PA10;
    let (mut uart_tx, _uart_rx) = match Uart::new_blocking(
        p.USART1,
        uart_rx,
        uart_tx,
        UartConfig::default(), // 115200,N,8,1
    ) {
        Ok(uart) => uart.split(),
        Err(_) => {
            panic!("UART");
        }
    };

    Delay::init(ch32_hal::delay::Delay);

    // LED
    let mut _led = Output::new(p.PA15, Level::Low, Default::default());

    // ADC
    let mut adc_pin = p.PA7;
    let mut adc = Adc::new(p.ADC1, Default::default());

    uart_write!(
        uart_tx,
        "--- WAKE: cause={} rst={} csr={} rtc_init={} panic={}\r\n",
        reset.cause.as_str(),
        reset.rst_flags,
        reset.pwr_csr,
        rtc_init,
        panic,
    );
    uart_write!(
        uart_tx,
        ">>> BOARD STATUS: {:?}\r\n",
        board_status(&mut adc, &mut adc_pin)
    );

    if reset.cause == rtc::ResetCause::Nrst {
        // NRST - wait for SDI
        uart_write!(uart_tx, " -> NRST\r\n");
        Delay.delay_ms(1000);
    }

    // I2C
    let scl = p.PB6;
    let sda = p.PB7;
    let i2c = I2c::new_blocking(p.I2C1, scl, sda, Hertz::hz(400_000), Default::default());

    let i2c_bus = Mutex::new(RefCell::new(i2c));
    let aht20_device = CriticalSectionDevice::new(&i2c_bus);
    let mut aht20 = Aht20Blocking::new(aht20_device, Delay, 0x38);

    let bmp280_device = CriticalSectionDevice::new(&i2c_bus);
    let mut bmp280 = Bmp280Blocking::new(bmp280_device, Delay, 0x77);

    if reset.cause == rtc::ResetCause::StandbyWake && !panic {
        match aht20.read() {
            Ok(r) => uart_write!(
                uart_tx,
                ">>> AHT20: Temp: {} RH: {}\r\n",
                FP3(r.temp),
                FP3(r.rh)
            ),
            Err(e) => uart_write!(uart_tx, "!!! AHT20 ERROR: {:?}\r\n", e),
        }
        match bmp280
            .init_low_power()
            .and_then(|_| bmp280.force_measurement())
        {
            Ok(r) => uart_write!(
                uart_tx,
                ">>> BMP280: Temp: {} Pressure: {}\r\n",
                FP3(r.temp),
                FP3(r.pressure)
            ),
            Err(e) => uart_write!(uart_tx, "!!! BMP280 ERROR: {:?}\r\n", e),
        }
    } else {
        // Initialise I2C devices
        match aht20.init() {
            Ok(()) => uart_write!(uart_tx, ">>> AHT20 INIT OK\r\n"),
            Err(e) => uart_write!(uart_tx, "!!! AHT20 INIT ERROR: {:?}\r\n", e),
        }

        match bmp280.init_low_power() {
            Ok(()) => uart_write!(uart_tx, ">>> BMP280 INIT OK\r\n"),
            Err(e) => uart_write!(uart_tx, "!!! BMP280 INIT ERROR: {:?}\r\n", e),
        }
    }

    // Clear panic flag
    rtc::bkp_write(PANIC_BKP, 0);
    rtc::standby_for_ms(10000, false, true)
}
