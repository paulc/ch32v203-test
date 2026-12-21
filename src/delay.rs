use core::cell::RefCell;
use critical_section::Mutex;
use embedded_hal::delay::DelayNs;

static DELAY: Mutex<RefCell<Option<ch32_hal::delay::Delay>>> = Mutex::new(RefCell::new(None));

pub struct Delay;

impl Delay {
    pub fn init(delay: ch32_hal::delay::Delay) {
        // Create shared delay
        critical_section::with(|cs| {
            DELAY.borrow(cs).replace(Some(delay));
        });
    }
}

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
