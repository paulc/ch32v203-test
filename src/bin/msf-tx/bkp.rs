use portable_atomic::Ordering;
use time::{OffsetDateTime, SignedDuration, UtcOffset};

use crate::{NOW, TICK_UPTIME};

use v203::rtc;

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
