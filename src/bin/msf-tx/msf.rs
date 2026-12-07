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
