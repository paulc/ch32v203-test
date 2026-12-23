use ch32_hal::adc::{Adc, AdcChannel, Pga, SampleTime, Temperature, VrefInt};

const VREFINT: u32 = 1200;
const ADC_COUNT: u32 = 4095;

#[derive(Clone, ufmt::derive::uDebug)]
#[cfg_attr(feature = "json", derive(serde::Serialize))]
pub struct BoardStatus {
    vdda_mv: u32,
    vbat_mv: u32,
    temp_raw: u16,
    temp_c10: i32,
}

pub fn board_status<P>(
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
    let temp_raw = adc.convert(&mut Temperature, SampleTime::CYCLES71_5, Pga::X1);
    let temp_c10 = temp_c10(temp_raw, vdda_mv);
    BoardStatus {
        vdda_mv,
        vbat_mv,
        temp_raw,
        temp_c10,
    }
}

fn temp_c10(raw: u16, vdda_mv: u32) -> i32 {
    // Factory reference: [15:0] = mV, [31:16] = °C
    let cal = unsafe { core::ptr::read_volatile(0x1FFF_F720 as *const u32) };
    let (cal_mv, cal_c) = ((cal & 0xFFFF) as i32, (cal >> 16) as i32);

    let (ref_mv, ref_c) = if (1200..=1600).contains(&cal_mv) && (0..=60).contains(&cal_c) {
        (cal_mv, cal_c)
    } else {
        (1400, 25)
    };

    let mv = (raw as u32 * vdda_mv / 4095) as i32;
    ref_c * 10 - (mv - ref_mv) * 100 / 43
}
