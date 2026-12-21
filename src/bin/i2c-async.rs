#![no_std]
#![no_main]

use ch32_hal::adc::{Adc, AdcChannel, Pga, SampleTime, Temperature, VrefInt};
use ch32_hal::bind_interrupts;
use ch32_hal::gpio::{Level, Output};
use ch32_hal::i2c::I2c;
use ch32_hal::rcc;
use ch32_hal::time::Hertz;
use ch32_hal::usart::{Config as UartConfig, Uart};

use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::Timer;

use v203::aht20::Aht20Async;
use v203::bmp280::Bmp280Async;
use v203::rtc;
use v203::uart_write;
use v203::FP3;

type I2cBus = Mutex<NoopRawMutex, I2c<'static, ch32_hal::peripherals::I2C1, ch32_hal::mode::Async>>;

#[cfg(not(feature = "panic-uart"))]
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    loop {}
}

bind_interrupts!(struct Irqs {
    I2C1_EV => ch32_hal::i2c::EventInterruptHandler<ch32_hal::peripherals::I2C1>;
    I2C1_ER => ch32_hal::i2c::ErrorInterruptHandler<ch32_hal::peripherals::I2C1>;
    USART1 => ch32_hal::usart::InterruptHandler<ch32_hal::peripherals::USART1>;
});

const VREFINT: u32 = 1200;
const ADC_COUNT: u32 = 4095;
const RCC_CFG: rcc::Config = rcc::Config::SYSCLK_FREQ_96MHZ_HSI;

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(_spawner: Spawner) -> ! {
    let reset = rtc::reset_cause(); // first thing, before init/await

    let config = ch32_hal::Config {
        rcc: RCC_CFG,
        ..Default::default()
    };

    let p = ch32_hal::init(config);
    let rtc_init = rtc::rtc_init().is_ok();

    rtc::gpio_all_pulldown(false, [0, 0, 0, 0]);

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
        Timer::after_millis(500).await;
    }

    // I2C
    let scl = p.PB6;
    let sda = p.PB7;
    let i2c = I2c::new(
        p.I2C1,
        scl,
        sda,
        Irqs,
        p.DMA1_CH6,
        p.DMA1_CH7,
        Hertz::hz(100_000),
        Default::default(),
    );

    let i2c_bus: I2cBus = Mutex::new(i2c);
    let aht20_device = I2cDevice::new(&i2c_bus);
    let bmp280_device = I2cDevice::new(&i2c_bus);

    let mut aht20 = Aht20Async::new(aht20_device, embassy_time::Delay, 0x38);
    match aht20.init().await {
        Ok(()) => uart_write!(uart_tx, ">>> AHT20 INIT OK\r\n"),
        Err(e) => uart_write!(uart_tx, "!!! AHT20 INIT ERROR: {:?}\r\n", e),
    }

    let mut bmp280 = Bmp280Async::new(bmp280_device, embassy_time::Delay, 0x77);

    match bmp280.init_low_power().await {
        Ok(()) => uart_write!(uart_tx, ">>> BMP280 INIT OK\r\n"),
        Err(e) => uart_write!(uart_tx, "!!! BMP280 INIT ERROR: {:?}\r\n", e),
    }

    loop {
        uart_write!(
            uart_tx,
            " -> BOARD STATUS: {:?}\r\n",
            get_status(&mut adc, &mut adc_pin)
        );
        match aht20.read().await {
            Ok(r) => uart_write!(
                uart_tx,
                ">>> AHT20: Temp: {} RH: {}\r\n",
                FP3(r.temp),
                FP3(r.rh)
            ),
            Err(e) => uart_write!(uart_tx, "!!! AHT20 ERROR: {:?}\r\n", e),
        }
        match bmp280.force_measurement().await {
            Ok(r) => uart_write!(
                uart_tx,
                ">>> BMP280: Temp: {} Pressure: {}\r\n",
                FP3(r.temp),
                FP3(r.pressure)
            ),
            Err(e) => uart_write!(uart_tx, "!!! BMP280 ERROR: {:?}\r\n", e),
        }
        let _ = rtc::stop_for_ms(5000, RCC_CFG);
    }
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
