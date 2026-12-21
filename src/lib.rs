#![no_std]

pub mod aht20;
pub mod bmp280;
pub mod cli_types;
pub mod delay;
pub mod jdy23;
#[cfg(feature = "panic-uart")]
pub mod panic_uart;
pub mod rtc;
pub mod serial_console;
pub mod status;
pub mod tx_pipe;
pub mod usb_console;
pub mod usb_serial;

#[macro_export]
macro_rules! uart_write {
            ($tx:expr, $($arg:tt)*) => {{
                let mut buf = heapless::String::<128>::new();
                let _ = ufmt::uwrite!(buf, $($arg)*);
                let _ = $tx.write(buf.as_bytes()).await;
                let _ = $tx.flush().await;
            }};
}

#[macro_export]
macro_rules! uart_write_blocking {
            ($tx:expr, $($arg:tt)*) => {{
                let mut buf = heapless::String::<128>::new();
                let _ = ufmt::uwrite!(buf, $($arg)*);
                let _ = $tx.blocking_write(buf.as_bytes());
                let _ = $tx.blocking_flush();
            }};
}

pub struct FP3(pub f32);

impl ufmt::uDisplay for FP3 {
    fn fmt<W>(&self, f: &mut ufmt::Formatter<'_, W>) -> Result<(), W::Error>
    where
        W: ufmt::uWrite + ?Sized,
    {
        let val = self.0;

        // Handle negative numbers
        if val < 0.0 {
            f.write_str("-")?;
            // Work with absolute value for the rest of the logic
            return FP3(val.abs()).fmt(f);
        }

        // Split into integer and fractional parts
        let integer_part = val as i32;

        // Calculate 3-digit fraction: (val - integer) * 1000
        // Add 0.0005 for basic rounding to the nearest digit
        let fraction_part = ((val - integer_part as f32) * 1000.0 + 0.0005) as i32;

        // Write the integer part using ufmt's built-in integer support
        ufmt::uwrite!(f, "{}", integer_part)?;

        // Write the decimal point
        f.write_str(".")?;

        // Write the fractional part with leading zeros (e.g., .005 instead of .5)
        if fraction_part < 100 {
            f.write_str("0")?;
        }
        if fraction_part < 10 {
            f.write_str("0")?;
        }
        ufmt::uwrite!(f, "{}", fraction_part)?;

        Ok(())
    }
}
