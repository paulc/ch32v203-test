use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c as I2cBlocking;
use embedded_hal_async::delay::DelayNs as DelayNsAsync;
use embedded_hal_async::i2c::I2c as I2cAsync;

// Registers
const ID: u8 = 0xD0;
const RESET: u8 = 0xE0;
const STATUS: u8 = 0xF3;
const CTRL_MEAS: u8 = 0xF4;
const CONFIG: u8 = 0xF5;
const PRESSURE: u8 = 0xF7;
const CALIB: u8 = 0x88;

const BMP280_ID: u8 = 0x58;

// Data register value after reset, and for a skipped channel
const NO_DATA: u32 = 0x80000;

#[derive(Debug, ufmt::derive::uDebug)]
#[cfg_attr(feature = "json", derive(serde::Serialize))]
pub enum Bmp280Error {
    I2cError,
    NoCalibrationData,
    InvalidId,
    Timeout,
    NoData,
}

#[derive(Debug, Clone, Copy)]
pub enum Mode {
    Sleep = 0b00,
    Forced = 0b01,
    Normal = 0b11,
}

#[derive(Debug, Clone, Copy)]
pub enum Oversample {
    Skip = 0b000,
    X1 = 0b001,
    X2 = 0b010,
    X4 = 0b011,
    X8 = 0b100,
    X16 = 0b101,
}

#[derive(Debug, Clone, Copy)]
pub enum Filter {
    Off = 0b000,
    X2 = 0b001,
    X4 = 0b010,
    X8 = 0b011,
    X16 = 0b100,
}

#[derive(Debug, Clone, Copy)]
pub enum Standby {
    T0_5 = 0b000,
    T62_5 = 0b001,
    T125 = 0b010,
    T250 = 0b011,
    T500 = 0b100,
    T1000 = 0b101,
    T2000 = 0b110,
    T4000 = 0b111,
}

#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "json", derive(serde::Serialize))]
pub struct Bmp280Reading {
    pub temp: f32,
    pub pressure: f32,
}

pub struct Bmp280Blocking<BUS, DELAY>
where
    BUS: I2cBlocking,
    DELAY: DelayNs,
{
    i2c: BUS,
    delay: DELAY,
    address: u8,
    t_calib: Option<[f32; 3]>,
    p_calib: Option<[f32; 9]>,
    os_t: Oversample,
    os_p: Oversample,
}

impl<BUS, DELAY> Bmp280Blocking<BUS, DELAY>
where
    BUS: I2cBlocking,
    DELAY: DelayNs,
{
    pub fn new(i2c: BUS, delay: DELAY, address: u8) -> Self {
        Self {
            i2c,
            delay,
            address,
            t_calib: None,
            p_calib: None,
            os_t: Oversample::X2,
            os_p: Oversample::X16,
        }
    }
    pub fn init(
        &mut self,
        mode: Mode,
        os_t: Oversample,
        os_p: Oversample,
        t_sb: Standby,
        filter: Filter,
    ) -> Result<(), Bmp280Error> {
        if self.id()? != BMP280_ID {
            Err(Bmp280Error::InvalidId)
        } else {
            // config writes may be ignored in normal mode, so always start from reset
            self.reset()?;
            self.calibrate()?;
            self.set_config(t_sb, filter)?;
            self.set_ctrl_meas(os_t, os_p, mode)?;
            if !matches!(mode, Mode::Sleep) {
                // Let the first conversion finish so that data is available
                self.delay.delay_ms(conversion_ms(os_t, os_p));
            }
            Ok(())
        }
    }
    /// Normal mode, X1 temperature / X16 pressure oversampling, X16 IIR filter, 500ms standby
    pub fn init_default(&mut self) -> Result<(), Bmp280Error> {
        self.init(
            Mode::Normal,
            Oversample::X1,
            Oversample::X16,
            Standby::T500,
            Filter::X16,
        )
    }
    /// Sleep mode, X1 oversampling, no filter. Take readings with `force_measurement`
    pub fn init_low_power(&mut self) -> Result<(), Bmp280Error> {
        self.init(
            Mode::Sleep,
            Oversample::X1,
            Oversample::X1,
            Standby::T0_5,
            Filter::Off,
        )
    }
    /// Wait for a forced conversion to finish (up to 100ms).
    ///
    /// Not needed in normal mode, where it can time out if the standby time is short.
    pub fn wait(&mut self) -> Result<(), Bmp280Error> {
        for _ in 0..10 {
            let (measuring, _) = self.status()?;
            if !measuring {
                return Ok(());
            }
            self.delay.delay_ms(10);
        }
        Err(Bmp280Error::Timeout)
    }
    /// Read the latest temperature (C) and pressure (hPa) from the same conversion
    pub fn measure(&mut self) -> Result<Bmp280Reading, Bmp280Error> {
        let (raw_t, raw_p) = self.read_raw()?;
        if matches!(self.os_t, Oversample::Skip) || matches!(self.os_p, Oversample::Skip) {
            return Err(Bmp280Error::NoData);
        }
        let mut t_fine = 0.0;
        let temp = compensate_t(self.t_calib, &mut t_fine, raw_t as f32)?;
        let pressure = compensate_p(self.p_calib, t_fine, raw_p as f32)?;
        Ok(Bmp280Reading { temp, pressure })
    }
    /// Run one conversion with the configured oversampling and return the result.
    ///
    /// Intended for use from sleep mode. The sensor returns to sleep afterwards, so this
    /// ends normal mode.
    pub fn force_measurement(&mut self) -> Result<Bmp280Reading, Bmp280Error> {
        let (os_t, os_p) = (self.os_t, self.os_p);
        self.set_ctrl_meas(os_t, os_p, Mode::Forced)?;
        self.delay.delay_ms(conversion_ms(os_t, os_p));
        self.wait()?;
        self.measure()
    }
    pub fn id(&mut self) -> Result<u8, Bmp280Error> {
        let mut buf = [0_u8; 1];
        self.read_register(ID, &mut buf)?;
        Ok(buf[0])
    }
    pub fn reset(&mut self) -> Result<(), Bmp280Error> {
        let buf: [u8; 2] = [RESET, 0xB6];
        self.i2c
            .write(self.address, &buf)
            .map_err(|_| Bmp280Error::I2cError)?;
        self.t_calib = None;
        self.p_calib = None;
        // 2 ms start-up, then wait for the NVM calibration copy (im_update) to finish
        let mut result = Err(Bmp280Error::Timeout);
        for _ in 0..5 {
            self.delay.delay_ms(2);
            match self.status() {
                Ok((_, false)) => return Ok(()),
                Ok(_) => result = Err(Bmp280Error::Timeout),
                Err(e) => result = Err(e),
            }
        }
        result
    }
    pub fn status(&mut self) -> Result<(bool, bool), Bmp280Error> {
        let mut buf = [0_u8; 1];
        self.read_register(STATUS, &mut buf)?;
        // (measuring,im_update)
        Ok((buf[0] & 0b0000_1000 != 0, buf[0] & 0b0000_0001 != 0))
    }
    pub fn set_ctrl_meas(
        &mut self,
        os_t: Oversample,
        os_p: Oversample,
        mode: Mode,
    ) -> Result<(), Bmp280Error> {
        let buf: [u8; 2] = [
            CTRL_MEAS,
            ((os_t as u8) << 5) | ((os_p as u8) << 2) | mode as u8,
        ];
        self.i2c
            .write(self.address, &buf)
            .map_err(|_| Bmp280Error::I2cError)?;
        self.os_t = os_t;
        self.os_p = os_p;
        Ok(())
    }
    pub fn ctrl_meas(&mut self) -> Result<u8, Bmp280Error> {
        let mut buf = [0_u8; 1];
        self.read_register(CTRL_MEAS, &mut buf)?;
        Ok(buf[0])
    }
    /// Writes may be ignored in normal mode: switch to `Mode::Sleep` first
    pub fn set_config(&mut self, t_sb: Standby, filter: Filter) -> Result<(), Bmp280Error> {
        let buf: [u8; 2] = [CONFIG, ((t_sb as u8) << 5) | ((filter as u8) << 2)];
        self.i2c
            .write(self.address, &buf)
            .map_err(|_| Bmp280Error::I2cError)
    }
    pub fn config(&mut self) -> Result<u8, Bmp280Error> {
        let mut buf = [0_u8; 1];
        self.read_register(CONFIG, &mut buf)?;
        Ok(buf[0])
    }
    pub fn temp(&mut self) -> Result<f32, Bmp280Error> {
        let (raw_t, _) = self.read_raw()?;
        if matches!(self.os_t, Oversample::Skip) {
            return Err(Bmp280Error::NoData);
        }
        compensate_t(self.t_calib, &mut 0.0, raw_t as f32)
    }
    /// Pressure in hPa. Also needs temperature, so prefer `measure` if you want both
    pub fn pressure(&mut self) -> Result<f32, Bmp280Error> {
        Ok(self.measure()?.pressure)
    }
    /// Read raw (temperature, pressure) in one burst so both are from the same conversion
    fn read_raw(&mut self) -> Result<(u32, u32), Bmp280Error> {
        if self.t_calib.is_none() || self.p_calib.is_none() {
            return Err(Bmp280Error::NoCalibrationData);
        }
        let mut buf = [0_u8; 6];
        self.read_register(PRESSURE, &mut buf)?;
        let raw_p = raw20([buf[0], buf[1], buf[2]]);
        let raw_t = raw20([buf[3], buf[4], buf[5]]);
        if raw_t == NO_DATA && raw_p == NO_DATA {
            return Err(Bmp280Error::NoData);
        }
        Ok((raw_t, raw_p))
    }
    pub fn calibrate(&mut self) -> Result<(), Bmp280Error> {
        let mut buf = [0u8; 24];
        self.read_register(CALIB, &mut buf)?;
        (self.t_calib, self.p_calib) = parse_calib(buf);
        Ok(())
    }
    pub fn read_register(&mut self, register: u8, buf: &mut [u8]) -> Result<(), Bmp280Error> {
        self.i2c
            .write_read(self.address, &[register], buf)
            .map_err(|_| Bmp280Error::I2cError)
    }
}

pub struct Bmp280Async<BUS, DELAY>
where
    BUS: I2cAsync,
    DELAY: DelayNsAsync,
{
    i2c: BUS,
    delay: DELAY,
    address: u8,
    t_calib: Option<[f32; 3]>,
    p_calib: Option<[f32; 9]>,
    os_t: Oversample,
    os_p: Oversample,
}

impl<BUS, DELAY> Bmp280Async<BUS, DELAY>
where
    BUS: I2cAsync,
    DELAY: DelayNsAsync,
{
    pub fn new(i2c: BUS, delay: DELAY, address: u8) -> Self {
        Self {
            i2c,
            delay,
            address,
            t_calib: None,
            p_calib: None,
            os_t: Oversample::X2,
            os_p: Oversample::X16,
        }
    }
    pub async fn init(
        &mut self,
        mode: Mode,
        os_t: Oversample,
        os_p: Oversample,
        t_sb: Standby,
        filter: Filter,
    ) -> Result<(), Bmp280Error> {
        if self.id().await? != BMP280_ID {
            Err(Bmp280Error::InvalidId)
        } else {
            // config writes may be ignored in normal mode, so always start from reset
            self.reset().await?;
            self.calibrate().await?;
            self.set_config(t_sb, filter).await?;
            self.set_ctrl_meas(os_t, os_p, mode).await?;
            if !matches!(mode, Mode::Sleep) {
                // Let the first conversion finish so that data is available
                self.delay.delay_ms(conversion_ms(os_t, os_p)).await;
            }
            Ok(())
        }
    }
    /// Normal mode, X1 temperature / X16 pressure oversampling, X16 IIR filter, 500ms standby
    pub async fn init_default(&mut self) -> Result<(), Bmp280Error> {
        self.init(
            Mode::Normal,
            Oversample::X1,
            Oversample::X16,
            Standby::T500,
            Filter::X16,
        )
        .await
    }
    /// Sleep mode, X1 oversampling, no filter. Take readings with `force_measurement`
    pub async fn init_low_power(&mut self) -> Result<(), Bmp280Error> {
        self.init(
            Mode::Sleep,
            Oversample::X1,
            Oversample::X1,
            Standby::T0_5,
            Filter::Off,
        )
        .await
    }
    /// Wait for a forced conversion to finish (up to 100ms).
    ///
    /// Not needed in normal mode, where it can time out if the standby time is short.
    pub async fn wait(&mut self) -> Result<(), Bmp280Error> {
        for _ in 0..10 {
            let (measuring, _) = self.status().await?;
            if !measuring {
                return Ok(());
            }
            self.delay.delay_ms(10).await;
        }
        Err(Bmp280Error::Timeout)
    }
    /// Read the latest temperature (C) and pressure (hPa) from the same conversion
    pub async fn measure(&mut self) -> Result<Bmp280Reading, Bmp280Error> {
        let (raw_t, raw_p) = self.read_raw().await?;
        if matches!(self.os_t, Oversample::Skip) || matches!(self.os_p, Oversample::Skip) {
            return Err(Bmp280Error::NoData);
        }
        let mut t_fine = 0.0;
        let temp = compensate_t(self.t_calib, &mut t_fine, raw_t as f32)?;
        let pressure = compensate_p(self.p_calib, t_fine, raw_p as f32)?;
        Ok(Bmp280Reading { temp, pressure })
    }
    /// Run one conversion with the configured oversampling and return the result.
    ///
    /// Intended for use from sleep mode. The sensor returns to sleep afterwards, so this
    /// ends normal mode.
    pub async fn force_measurement(&mut self) -> Result<Bmp280Reading, Bmp280Error> {
        let (os_t, os_p) = (self.os_t, self.os_p);
        self.set_ctrl_meas(os_t, os_p, Mode::Forced).await?;
        self.delay.delay_ms(conversion_ms(os_t, os_p)).await;
        self.wait().await?;
        self.measure().await
    }
    pub async fn id(&mut self) -> Result<u8, Bmp280Error> {
        let mut buf = [0_u8; 1];
        self.read_register(ID, &mut buf).await?;
        Ok(buf[0])
    }
    pub async fn reset(&mut self) -> Result<(), Bmp280Error> {
        let buf: [u8; 2] = [RESET, 0xB6];
        self.i2c
            .write(self.address, &buf)
            .await
            .map_err(|_| Bmp280Error::I2cError)?;
        self.t_calib = None;
        self.p_calib = None;
        // 2 ms start-up, then wait for the NVM calibration copy (im_update) to finish
        let mut result = Err(Bmp280Error::Timeout);
        for _ in 0..5 {
            self.delay.delay_ms(2).await;
            match self.status().await {
                Ok((_, false)) => return Ok(()),
                Ok(_) => result = Err(Bmp280Error::Timeout),
                Err(e) => result = Err(e),
            }
        }
        result
    }
    pub async fn status(&mut self) -> Result<(bool, bool), Bmp280Error> {
        let mut buf = [0_u8; 1];
        self.read_register(STATUS, &mut buf).await?;
        // (measuring,im_update)
        Ok((buf[0] & 0b0000_1000 != 0, buf[0] & 0b0000_0001 != 0))
    }
    pub async fn set_ctrl_meas(
        &mut self,
        os_t: Oversample,
        os_p: Oversample,
        mode: Mode,
    ) -> Result<(), Bmp280Error> {
        let buf: [u8; 2] = [
            CTRL_MEAS,
            ((os_t as u8) << 5) | ((os_p as u8) << 2) | mode as u8,
        ];
        self.i2c
            .write(self.address, &buf)
            .await
            .map_err(|_| Bmp280Error::I2cError)?;
        self.os_t = os_t;
        self.os_p = os_p;
        Ok(())
    }
    pub async fn ctrl_meas(&mut self) -> Result<u8, Bmp280Error> {
        let mut buf = [0_u8; 1];
        self.read_register(CTRL_MEAS, &mut buf).await?;
        Ok(buf[0])
    }
    /// Writes may be ignored in normal mode: switch to `Mode::Sleep` first
    pub async fn set_config(&mut self, t_sb: Standby, filter: Filter) -> Result<(), Bmp280Error> {
        let buf: [u8; 2] = [CONFIG, ((t_sb as u8) << 5) | ((filter as u8) << 2)];
        self.i2c
            .write(self.address, &buf)
            .await
            .map_err(|_| Bmp280Error::I2cError)
    }
    pub async fn config(&mut self) -> Result<u8, Bmp280Error> {
        let mut buf = [0_u8; 1];
        self.read_register(CONFIG, &mut buf).await?;
        Ok(buf[0])
    }
    pub async fn temp(&mut self) -> Result<f32, Bmp280Error> {
        let (raw_t, _) = self.read_raw().await?;
        if matches!(self.os_t, Oversample::Skip) {
            return Err(Bmp280Error::NoData);
        }
        compensate_t(self.t_calib, &mut 0.0, raw_t as f32)
    }
    /// Pressure in hPa. Also needs temperature, so prefer `measure` if you want both
    pub async fn pressure(&mut self) -> Result<f32, Bmp280Error> {
        Ok(self.measure().await?.pressure)
    }
    /// Read raw (temperature, pressure) in one burst so both are from the same conversion
    async fn read_raw(&mut self) -> Result<(u32, u32), Bmp280Error> {
        if self.t_calib.is_none() || self.p_calib.is_none() {
            return Err(Bmp280Error::NoCalibrationData);
        }
        let mut buf = [0_u8; 6];
        self.read_register(PRESSURE, &mut buf).await?;
        let raw_p = raw20([buf[0], buf[1], buf[2]]);
        let raw_t = raw20([buf[3], buf[4], buf[5]]);
        if raw_t == NO_DATA && raw_p == NO_DATA {
            return Err(Bmp280Error::NoData);
        }
        Ok((raw_t, raw_p))
    }
    pub async fn calibrate(&mut self) -> Result<(), Bmp280Error> {
        let mut buf = [0u8; 24];
        self.read_register(CALIB, &mut buf).await?;
        (self.t_calib, self.p_calib) = parse_calib(buf);
        Ok(())
    }
    pub async fn read_register(&mut self, register: u8, buf: &mut [u8]) -> Result<(), Bmp280Error> {
        self.i2c
            .write_read(self.address, &[register], buf)
            .await
            .map_err(|_| Bmp280Error::I2cError)
    }
}

/// 20-bit sample: MSB, LSB, then the low 4 bits in XLSB[7:4]
fn raw20(b: [u8; 3]) -> u32 {
    ((b[0] as u32) << 12) | ((b[1] as u32) << 4) | ((b[2] as u32) >> 4)
}

/// Worst-case conversion time, rounded up to ms
fn conversion_ms(os_t: Oversample, os_p: Oversample) -> u32 {
    // Number of samples: 0, 1, 2, 4, 8, 16
    let samples = |os: Oversample| (1_u32 << os as u32) >> 1;
    (1250 + 2300 * samples(os_t) + 2300 * samples(os_p) + 575).div_ceil(1000)
}

fn parse_calib(buf: [u8; 24]) -> (Option<[f32; 3]>, Option<[f32; 9]>) {
    (
        Some([
            u16::from_le_bytes([buf[0], buf[1]]) as f32,
            i16::from_le_bytes([buf[2], buf[3]]) as f32,
            i16::from_le_bytes([buf[4], buf[5]]) as f32,
        ]),
        Some([
            u16::from_le_bytes([buf[6], buf[7]]) as f32,
            i16::from_le_bytes([buf[8], buf[9]]) as f32,
            i16::from_le_bytes([buf[10], buf[11]]) as f32,
            i16::from_le_bytes([buf[12], buf[13]]) as f32,
            i16::from_le_bytes([buf[14], buf[15]]) as f32,
            i16::from_le_bytes([buf[16], buf[17]]) as f32,
            i16::from_le_bytes([buf[18], buf[19]]) as f32,
            i16::from_le_bytes([buf[20], buf[21]]) as f32,
            i16::from_le_bytes([buf[22], buf[23]]) as f32,
        ]),
    )
}

pub fn compensate_t(
    t_calib: Option<[f32; 3]>,
    t_fine: &mut f32,
    adc_t: f32,
) -> Result<f32, Bmp280Error> {
    match t_calib {
        Some([t1, t2, t3]) => {
            let var1 = (adc_t / 16384.0 - t1 / 1024.0) * t2;
            let var2 = ((adc_t / 131072.0 - t1 / 8192.0) * (adc_t / 131072.0 - t1 / 8192.0)) * t3;
            *t_fine = var1 + var2;
            Ok((var1 + var2) / 5120.0)
        }
        None => Err(Bmp280Error::NoCalibrationData),
    }
}

pub fn compensate_p(
    p_calib: Option<[f32; 9]>,
    t_fine: f32,
    adc_p: f32,
) -> Result<f32, Bmp280Error> {
    match p_calib {
        Some([p1, p2, p3, p4, p5, p6, p7, p8, p9]) => {
            let mut var1: f32;
            let mut var2: f32;
            let mut p: f32;
            var1 = (t_fine / 2.0) - 64000.0;
            var2 = (var1 * var1 * p6) / 32768.0;
            var2 = var2 + var1 * p5 * 2.0;
            var2 = (var2 / 4.0) + (p4 * 65536.0);
            var1 = (p3 * var1 * var1 / 524288.0 + p2 * var1) / 524288.0;
            var1 = (1.0 + var1 / 32768.0) * p1;
            if var1 == 0.0 {
                // Only possible if P1 is zero, ie. calibration data is invalid
                Err(Bmp280Error::NoCalibrationData)
            } else {
                p = 1048576.0 - adc_p;
                p = (p - (var2 / 4096.0)) * 6250.0 / var1;
                var1 = p9 * p * p / 2147483648.0;
                var2 = p * p8 / 32768.0;
                p = p + (var1 + var2 + p7) / 16.0;
                // Convert from Pa -> HPa
                Ok(p / 100.0)
            }
        }
        None => Err(Bmp280Error::NoCalibrationData),
    }
}
