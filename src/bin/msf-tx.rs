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
use ch32_hal::usart;

use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Ticker, Timer};

use time::{OffsetDateTime, SignedDuration, UtcOffset};

use static_cell::StaticCell;

use portable_atomic::{AtomicU64, Ordering};

use v203::console_println;
use v203::rtc;
use v203::serial::{serial1_read, serial1_write, RxChannelType};

static RX_CHANNEL: StaticCell<RxChannelType> = StaticCell::new();
static TICK_UPTIME: AtomicU64 = AtomicU64::new(0);

pub static NOW: Mutex<CriticalSectionRawMutex, OffsetDateTime> =
    Mutex::new(OffsetDateTime::UNIX_EPOCH);

bind_interrupts!(struct Irqs {
    USART1 => ch32_hal::usart::InterruptHandler<ch32_hal::peripherals::USART1>;
});

const VREFINT: u32 = 1200;
const ADC_COUNT: u32 = 4095;

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(spawner: Spawner) -> ! {
    let reset = rtc::reset_cause(); // first thing, before init/await
    let rtc_init = rtc::rtc_init().is_ok();

    let mut config = ch32_hal::Config::default();
    config.rcc = ch32_hal::rcc::Config::SYSCLK_FREQ_96MHZ_HSE;
    let p = ch32_hal::init(config);

    // Pull down all GPIOs to reduce sleep current
    rtc::gpio_all_pulldown(false);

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
    spawner.spawn(cli::serial_handler(rx_receiver).unwrap());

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

    console_println!(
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

    // Set duty cycle and enable PWM
    pwm.set_duty(TimerChannel::Ch1, pwm.get_max_duty() / 2);
    pwm.enable(TimerChannel::Ch1);

    // Try to recover clock
    if let Ok(ts) = load_bkp_time() {
        let wait = 1000 - ts.millisecond() as u64;
        Timer::after_millis(wait).await;
        *NOW.lock().await = ts + SignedDuration::milliseconds(wait as i64); // whole second
        TICK_UPTIME.store(rtc::uptime_ms(), Ordering::Relaxed);
    }

    print_time().await;

    let mut ticker = Ticker::every(Duration::from_secs(1));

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
}

#[embassy_executor::task]
pub async fn standby_handler(mut standby: ExtiInput<'static>) {
    loop {
        standby.wait_for_high().await;
        Timer::after_millis(100).await; // Debounce
        if standby.is_high() {
            console_println!(">>> STANDBY");
            save_bkp_time().await;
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
    console_println!(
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

const BKP_MAGIC: u16 = 0x4B42; // "BK" LE

pub async fn save_bkp_time() {
    // Save current time & RTC uptime to BKP
    //
    // We only have 8 usable u16 BKP registers (9/10 used by rollover counter) = 16 bytes
    // 0..4    unix_ts : u32
    // 4..12    tick_uptime : u64
    // 12       bst: u8
    // 13       spare
    // 14..16   magic: u16

    if TICK_UPTIME.load(Ordering::Relaxed) == 0 {
        return; // clock not running yet
    }

    let mut bkp = rtc::bkp_read_buf();
    let (unix_ts, bst) = {
        let now = NOW.lock().await;
        (
            now.unix_timestamp() as u32,
            if now.offset().is_utc() { 0_u8 } else { 1_u8 },
        )
    };
    let tick_uptime = TICK_UPTIME.load(Ordering::Relaxed);
    bkp[0..4].copy_from_slice(&unix_ts.to_le_bytes());
    bkp[4..12].copy_from_slice(&tick_uptime.to_le_bytes());
    bkp[12] = bst;
    bkp[14..16].copy_from_slice(&BKP_MAGIC.to_le_bytes());
    rtc::bkp_write_buf(bkp);
}

pub fn load_bkp_time() -> Result<OffsetDateTime, ()> {
    // Try to recover current date/time
    //
    // Note this is dependent on LSI accuracy and also misses
    // time before rtc_init so will typically lose time
    let bkp = rtc::bkp_read_buf();

    // Check magic first
    if !{
        let mut buf = [0_u8; 2];
        buf.copy_from_slice(&bkp[14..16]);
        let magic = u16::from_le_bytes(buf);
        magic == BKP_MAGIC
    } {
        return Err(());
    }

    let ts = {
        let mut buf = [0_u8; 4];
        buf.copy_from_slice(&bkp[0..4]);
        u32::from_le_bytes(buf) as i64
    };
    let sleep_time_ms = rtc::uptime_ms()
        .checked_sub({
            let mut buf = [0_u8; 8];
            buf.copy_from_slice(&bkp[4..12]);
            u64::from_le_bytes(buf)
        })
        .ok_or(())?;
    let bst = bkp[12] == 1;
    let mut ts = OffsetDateTime::from_unix_timestamp(ts)
        .map_err(|_| ())?
        .checked_add(SignedDuration::milliseconds(sleep_time_ms as i64))
        .ok_or(())?;

    if bst {
        // unix_ts will have adjusted for offset so adjust
        ts = ts.to_offset(UtcOffset::from_hms(1, 0, 0).map_err(|_| ())?)
    }
    Ok(ts)
}

mod msf {

    use ch32_hal::timer::simple_pwm::SimplePwm;
    use ch32_hal::timer::Channel as TimerChannel;
    use time::OffsetDateTime;

    use embassy_time::Timer;

    /*
     *   ON -----+     +-----+-----+----- 0
     *           |     |  A  |  B  |
     *   OFF     +-----+-----+-----+      1
     *           ^     ^     ^     ^
     *           0ms   100ms 200ms 300ms
     */

    pub async fn send_ab<'a>(pwm: &mut SimplePwm<'a, ch32_hal::peripherals::TIM3>, a: u64, b: u64) {
        pwm.disable(TimerChannel::Ch1);
        match (a, b) {
            (1, 1) => {
                Timer::after_millis(300).await;
            }
            (1, 0) => {
                Timer::after_millis(200).await;
            }
            (0, 1) => {
                Timer::after_millis(100).await;
                pwm.enable(TimerChannel::Ch1);
                Timer::after_millis(100).await;
                pwm.disable(TimerChannel::Ch1);
                Timer::after_millis(100).await;
            }
            (0, 0) => {
                Timer::after_millis(100).await;
            }
            _ => {}
        }
        pwm.enable(TimerChannel::Ch1);
    }

    pub async fn send_minute_marker<'a>(pwm: &mut SimplePwm<'a, ch32_hal::peripherals::TIM3>) {
        // Minute marker - 500ms low
        pwm.disable(TimerChannel::Ch1);
        Timer::after_millis(500).await;
        pwm.enable(TimerChannel::Ch1);
    }

    #[derive(Debug)]
    pub struct MsfTime {
        yy: u8,
        mm: u8,
        dd: u8,
        wday: u8,
        h: u8,
        m: u8,
        dst: bool,
    }

    impl MsfTime {
        pub fn to_frame(&self) -> (u64, u64) {
            let (mut a_bits, mut b_bits) = (0_u64, 0_u64);
            let (yy, mm, dd, wday, h, m) = (
                to_bcd(self.yy),
                to_bcd(self.mm),
                to_bcd(self.dd),
                to_bcd(self.wday),
                to_bcd(self.h),
                to_bcd(self.m),
            );
            for s in 0..60 {
                let (a, b) = match s {
                    0 => {
                        // Minute marker - handle separately
                        (0_u8, 0_u8)
                    }
                    1..=16 => {
                        // DUT bits - we ignore these
                        (0, 0)
                    }
                    17..=24 => {
                        // YY (BCD - 8 bits)
                        (yy >> -(s as i8 - 24) & 1, 0)
                    }
                    25..=29 => {
                        // MM (BCD - 5 bits)
                        (mm >> -(s as i8 - 29) & 1, 0)
                    }
                    30..=35 => {
                        // DD (BCD - 6 bits)
                        (dd >> -(s as i8 - 35) & 1, 0)
                    }
                    36..=38 => {
                        // WDAY (BCD - 3 bits)
                        (wday >> -(s as i8 - 38) & 1, 0)
                    }
                    39..=44 => {
                        // Hour (BCD - 6 bits)
                        (h >> -(s as i8 - 44) & 1, 0)
                    }
                    45..=51 => {
                        // Min (BCD - 7 bits)
                        (m >> -(s as i8 - 51) & 1, 0)
                    }
                    53 => (1, 0),
                    54 => {
                        // 54b = 17a-24a parity
                        (1, get_parity(a_bits, 17, 8))
                    }
                    55 => {
                        // 55b = 25a-35a parity
                        (1, get_parity(a_bits, 25, 11))
                    }
                    56 => {
                        // 56b = 36a-38a parity
                        (1, get_parity(a_bits, 36, 3))
                    }
                    57 => {
                        // 57b = 39a-51a parity
                        (1, get_parity(a_bits, 39, 13))
                    }
                    58 => (1, if self.dst { 1 } else { 0 }),
                    _ => (0, 0),
                };
                a_bits = a_bits | ((a & 1) as u64) << s;
                b_bits = b_bits | ((b & 1) as u64) << s;
            }
            (a_bits, b_bits)
        }
    }

    impl From<OffsetDateTime> for MsfTime {
        fn from(t: OffsetDateTime) -> Self {
            let (h, m, _) = t.to_hms();
            Self {
                yy: (t.year() % 100) as u8,
                mm: t.month() as u8,
                dd: t.day(),
                wday: (t.weekday() as u8 + 1) % 7,
                h,
                m,
                dst: !t.offset().is_utc(),
            }
        }
    }

    // Pack into u64
    impl From<MsfTime> for u64 {
        fn from(t: MsfTime) -> Self {
            u64::from_le_bytes([t.yy, t.mm, t.dd, t.wday, t.h, t.m, t.dst as u8, 0])
        }
    }

    // Unpack from u64
    impl From<u64> for MsfTime {
        fn from(t: u64) -> Self {
            let [yy, mm, dd, wday, h, m, dst, _] = t.to_le_bytes();
            Self {
                yy,
                mm,
                dd,
                wday: wday,
                h,
                m,
                dst: dst == 1,
            }
        }
    }

    fn get_parity(n: u64, offset: usize, length: u64) -> u8 {
        // If we have even number of bits we need to add a 1
        if ((n >> offset) & ((1 << length) - 1)).count_ones() as u8 & 1 == 0 {
            1
        } else {
            0
        }
    }

    pub fn to_bcd(n: u8) -> u8 {
        ((n / 10) << 4) | (n % 10)
    }
}

mod cli {
    use v203::console_println;
    use v203::serial::{RxReceiverType, PORT1};

    use embassy_time::Timer;
    use portable_atomic::Ordering;
    use time::{Month, SignedDuration, UtcOffset};

    use crate::{load_bkp_time, print_time, save_bkp_time};

    use v203::rtc;

    #[embassy_executor::task]
    pub async fn serial_handler(chan: RxReceiverType) {
        loop {
            let line = chan.receive().await;
            if !line.is_empty() {
                let mut it = line.split_ascii_whitespace();
                match it.next() {
                    Some("help") => {
                        console_println!("time [hh:mm:ss]     :: Display/Set Time");
                        console_println!("date [yyyy-mm-dd]   :: Display/Set Date");
                        console_println!("bst [on|off]        :: Display/Set BST");
                        console_println!("echo [on|off]       :: Display/Set TTY echo");
                        console_println!("save                :: Save time to BKP");
                        console_println!("load                :: Load time from BKP");
                        console_println!("help                :: Display help");
                    }
                    Some("save") => {
                        save_bkp_time().await;
                        print_time().await;
                    }
                    Some("load") => match load_bkp_time() {
                        Ok(ts) => {
                            let wait = 1000 - ts.millisecond() as u64;
                            Timer::after_millis(wait).await;
                            {
                                let mut now = crate::NOW.lock().await;
                                // whole second
                                *now = ts + SignedDuration::milliseconds(wait as i64);
                            }
                            crate::TICK_UPTIME.store(rtc::uptime_ms(), Ordering::Relaxed);
                            print_time().await;
                        }
                        Err(_) => console_println!("!! Error loading BKP time"),
                    },
                    Some("time") => {
                        if let Some(t) = it.next() {
                            let mut now = crate::NOW.lock().await;
                            let mut parts = t.splitn(3, ":");
                            if let (Some(hh), Some(mm), Some(ss)) =
                                (parts.next(), parts.next(), parts.next())
                            {
                                if let Ok(h) = hh.parse::<u8>() {
                                    *now = now.replace_hour(h).unwrap_or(*now);
                                }
                                if let Ok(m) = mm.parse::<u8>() {
                                    *now = now.replace_minute(m).unwrap_or(*now);
                                }
                                if let Ok(s) = ss.parse::<u8>() {
                                    *now = now.replace_second(s).unwrap_or(*now);
                                }
                            }
                        }
                        save_bkp_time().await;
                        print_time().await;
                    }
                    Some("date") => {
                        if let Some(d) = it.next() {
                            let mut now = crate::NOW.lock().await;
                            let mut parts = d.splitn(3, "-");
                            if let (Some(yyyy), Some(mm), Some(dd)) =
                                (parts.next(), parts.next(), parts.next())
                            {
                                if let Ok(y) = yyyy.parse::<i32>() {
                                    *now = now.replace_year(y).unwrap_or(*now);
                                }
                                if let Ok(m) = mm.parse::<u8>() {
                                    if let Ok(m) = Month::try_from(m) {
                                        *now = now.replace_month(m).unwrap_or(*now);
                                    }
                                }
                                if let Ok(d) = dd.parse::<u8>() {
                                    *now = now.replace_day(d).unwrap_or(*now);
                                }
                            }
                        }
                        save_bkp_time().await;
                        print_time().await;
                    }
                    Some("bst") => {
                        match it.next() {
                            Some("on") => {
                                let mut now = crate::NOW.lock().await;
                                *now = now.replace_offset(UtcOffset::from_hms(1, 0, 0).unwrap())
                            }
                            Some("off") => {
                                let mut now = crate::NOW.lock().await;
                                *now = now.replace_offset(UtcOffset::from_hms(0, 0, 0).unwrap())
                            }
                            _ => {}
                        }
                        save_bkp_time().await;
                        print_time().await;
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
            }
        }
    }
}

mod panic_uart {

    use ch32_hal::pac;
    use ufmt::{uWrite, uwrite};

    struct PanicUart;

    impl uWrite for PanicUart {
        type Error = core::convert::Infallible;

        fn write_str(&mut self, s: &str) -> Result<(), Self::Error> {
            let r = pac::USART1;
            for &b in s.as_bytes() {
                while !r.statr().read().txe() {}
                r.datar().write(|w| w.set_dr(b as u16));
            }
            Ok(())
        }
    }

    #[panic_handler]
    pub fn panic(info: &core::panic::PanicInfo) -> ! {
        unsafe { core::arch::asm!("csrci mstatus, 0x8") }; // disable interrupts (MIE)

        let r = pac::USART1;
        if r.ctlr1().read().ue() {
            r.ctlr3().modify(|w| w.set_dmat(false)); // stop TX DMA
            let mut w = PanicUart;
            let _ = uwrite!(w, "\r\n!! PANIC");
            if let Some(loc) = info.location() {
                let _ = uwrite!(w, " at {}:{}:{}", loc.file(), loc.line(), loc.column());
            }
            let _ = uwrite!(w, "\r\n");
            while !r.statr().read().tc() {}
        }
        loop {}
    }
}
