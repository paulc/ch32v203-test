use ch32_hal::pac;
use ufmt::{uWrite, uwrite};

/// Write panic location over UART
/// (Note that this adds about 5KB to .text)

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
