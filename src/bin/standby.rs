#![no_std]
#![no_main]

use ch32_hal::adc::{Adc, Pga, SampleTime, Temperature, VrefInt};
use ch32_hal::bind_interrupts;
use ch32_hal::gpio::{Level, Output};
use ch32_hal::usart;

use embassy_executor::Spawner;
use embassy_time::Timer;

use v203::rtc;

use ufmt::uwrite;

macro_rules! uart_write {
    ($tx:expr, $($arg:tt)*) => {{
        let mut buf = heapless::String::<128>::new();
        let _ = uwrite!(buf, $($arg)*);
        let _ = $tx.write(buf.as_bytes()).await;
        let _ = $tx.flush().await;
    }};
}

bind_interrupts!(struct Irqs {
    USART1 => ch32_hal::usart::InterruptHandler<ch32_hal::peripherals::USART1>;
});

const RCC_CFG: ch32_hal::rcc::Config = ch32_hal::rcc::Config::SYSCLK_FREQ_96MHZ_HSI;

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(_spawner: Spawner) -> ! {
    let reset = rtc::reset_cause(); // first thing, before init/await
    let woke_from_standby = reset.cause == rtc::ResetCause::StandbyWake;

    let config = ch32_hal::Config {
        rcc: RCC_CFG,
        ..Default::default()
    };
    let p = ch32_hal::init(config);
    let rtc_init = rtc::rtc_init().is_ok();

    let uart_tx = p.PA9;
    let uart_rx = p.PA10;
    let led_pin = p.PA15;
    let mut adc_pin = p.PA7;

    rtc::gpio_all_pulldown(false);
    // let _ = Input::new(uart_tx.reborrow(), Pull::Up);

    let mut led = Output::new(led_pin, Level::Low, Default::default());

    if !woke_from_standby {
        Timer::after_millis(500).await;
        for _ in 0..10 {
            led.toggle();
            Timer::after_millis(50).await;
        }
    }

    let uart_config = usart::Config::default(); // 115200,N,8,1
    let (mut uart_tx, _uart_rx) = match usart::Uart::new(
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

    if !woke_from_standby {
        // Clear BKP regs
        rtc::bkp_write_buf([0_u8; 20]);
    }

    let mut adc = Adc::new(p.ADC1, Default::default());

    const VREFINT: u32 = 1200;
    const ADC_COUNT: u32 = 4095;

    let vref = adc.convert(&mut VrefInt, SampleTime::CYCLES71_5, Pga::X1);
    let vdda_mv = (ADC_COUNT * VREFINT) / vref as u32;
    let vbat = adc.convert(&mut adc_pin, SampleTime::CYCLES71_5, Pga::X1);
    let vbat_mv = (vbat as u32 * vdda_mv) / ADC_COUNT;
    let temp = adc.convert(&mut Temperature, SampleTime::CYCLES71_5, Pga::X1);

    let uptime = rtc::uptime_ms();
    let counter = rtc::bkp_read(1);

    uart_write!(
        uart_tx,
        "--- WAKE: cause={} rst={} csr={} rtc_init={} uptime={} counter={}\r\n",
        reset.cause.as_str(),
        reset.rst_flags,
        reset.pwr_csr,
        rtc_init,
        uptime,
        counter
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

    let mut bkp = rtc::bkp_read_buf();
    uart_write!(uart_tx, " -> BKP: {:?}\r\n", bkp);

    let c2 = counter.wrapping_add(1).wrapping_pow(2) as u32;
    bkp[2..6].copy_from_slice(&c2.to_le_bytes());
    rtc::bkp_write_buf(bkp);

    rtc::bkp_write(1, counter.wrapping_add(1));

    loop {
        led.set_high();
        rtc::stop_for_ms(100, RCC_CFG).unwrap();
        led.set_low();

        // Standby
        rtc::standby_for_ms(10000, false, false);
    }
}

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    loop {}
}
