use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c as I2cBlocking;
use embedded_hal_async::delay::DelayNs as DelayNsAsync;
use embedded_hal_async::i2c::I2c as I2cAsync;

#[cfg_attr(feature = "json", derive(serde::Serialize))]
#[derive(Debug, ufmt::derive::uDebug)]
pub enum Aht20Error {
    I2cError,
    CrcError,
    /// Calibration bit still clear after sending the init command
    NotCalibrated,
    /// Sensor still busy 150ms after triggering (normally 80ms)
    Timeout,
}

// Status byte
const BUSY: u8 = 1 << 7;
const CALIBRATED: u8 = 1 << 3;

#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "json", derive(serde::Serialize))]
pub struct Aht20Reading {
    pub temp: f32,
    pub rh: f32,
}

impl TryFrom<[u8; 7]> for Aht20Reading {
    type Error = Aht20Error;
    fn try_from(buf: [u8; 7]) -> Result<Self, Self::Error> {
        // Check CRC
        if crc8(&buf[..6]) != buf[6] {
            return Err(Aht20Error::CrcError);
        }

        let rh = (((buf[1] as u32) << 12) | ((buf[2] as u32) << 4) | ((buf[3] as u32) >> 4)) as f32;
        let temp =
            ((((buf[3] as u32) & 0x0F) << 16) | ((buf[4] as u32) << 8) | (buf[5] as u32)) as f32;

        Ok(Aht20Reading {
            temp: temp * 200.0 / 1_048_576.0 - 50.0,
            rh: rh * 100.0 / 1_048_576.0,
        })
    }
}

impl Aht20Reading {
    pub fn pack(&self) -> u64 {
        let mut r = [0_u8; 8];
        r[0..4].copy_from_slice(&self.temp.to_le_bytes());
        r[4..8].copy_from_slice(&self.rh.to_le_bytes());
        u64::from_le_bytes(r)
    }
    pub fn unpack(n: u64) -> Self {
        let buf = n.to_le_bytes();
        Self {
            temp: f32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]),
            rh: f32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]),
        }
    }
}

pub struct Aht20Blocking<BUS, DELAY>
where
    BUS: I2cBlocking,
    DELAY: DelayNs,
{
    i2c: BUS,
    delay: DELAY,
    address: u8,
}

impl<BUS, DELAY> Aht20Blocking<BUS, DELAY>
where
    BUS: I2cBlocking,
    DELAY: DelayNs,
{
    pub fn new(i2c: BUS, delay: DELAY, address: u8) -> Self {
        Self {
            i2c,
            delay,
            address,
        }
    }
    /// Soft reset, then calibrate if needed. Allow 40ms after power-on before calling.
    ///
    /// Only needed after the sensor powers up, not before every `read`.
    pub fn init(&mut self) -> Result<(), Aht20Error> {
        self.i2c
            .write(self.address, &[0xBA])
            .map_err(|_| Aht20Error::I2cError)?;
        // Wait 40ms (reset time)
        self.delay.delay_ms(40);

        if self.status()? & CALIBRATED == 0 {
            // Load calibration
            self.i2c
                .write(self.address, &[0xBE, 0x08, 0x00])
                .map_err(|_| Aht20Error::I2cError)?;
            self.delay.delay_ms(10);
            if self.status()? & CALIBRATED == 0 {
                return Err(Aht20Error::NotCalibrated);
            }
        }
        Ok(())
    }
    pub fn read(&mut self) -> Result<Aht20Reading, Aht20Error> {
        self.i2c
            .write(self.address, &[0xAC, 0x33, 0x00])
            .map_err(|_| Aht20Error::I2cError)?;

        // Conversion takes 80ms: poll every 10ms, allowing up to 150ms
        for _ in 0..15 {
            self.delay.delay_ms(10);
            if self.status()? & BUSY == 0 {
                let mut buf = [0u8; 7];
                self.i2c
                    .read(self.address, &mut buf)
                    .map_err(|_| Aht20Error::I2cError)?;
                return Aht20Reading::try_from(buf);
            }
        }
        Err(Aht20Error::Timeout)
    }
    /// Raw status byte: bit 7 = busy, bit 3 = calibrated
    pub fn status(&mut self) -> Result<u8, Aht20Error> {
        let mut buf = [0u8; 1];
        self.i2c
            .read(self.address, &mut buf)
            .map_err(|_| Aht20Error::I2cError)?;
        Ok(buf[0])
    }
}

pub struct Aht20Async<BUS, DELAY>
where
    BUS: I2cAsync,
    DELAY: DelayNsAsync,
{
    i2c: BUS,
    delay: DELAY,
    address: u8,
}

impl<BUS, DELAY> Aht20Async<BUS, DELAY>
where
    BUS: I2cAsync,
    DELAY: DelayNsAsync,
{
    pub fn new(i2c: BUS, delay: DELAY, address: u8) -> Self {
        Self {
            i2c,
            delay,
            address,
        }
    }
    /// Soft reset, then calibrate if needed. Allow 40ms after power-on before calling.
    ///
    /// Only needed after the sensor powers up, not before every `read`.
    pub async fn init(&mut self) -> Result<(), Aht20Error> {
        self.i2c
            .write(self.address, &[0xBA])
            .await
            .map_err(|_| Aht20Error::I2cError)?;
        // Wait 40ms (reset time)
        self.delay.delay_ms(40).await;

        if self.status().await? & CALIBRATED == 0 {
            // Load calibration
            self.i2c
                .write(self.address, &[0xBE, 0x08, 0x00])
                .await
                .map_err(|_| Aht20Error::I2cError)?;
            self.delay.delay_ms(10).await;
            if self.status().await? & CALIBRATED == 0 {
                return Err(Aht20Error::NotCalibrated);
            }
        }
        Ok(())
    }
    pub async fn read(&mut self) -> Result<Aht20Reading, Aht20Error> {
        self.i2c
            .write(self.address, &[0xAC, 0x33, 0x00])
            .await
            .map_err(|_| Aht20Error::I2cError)?;

        // Conversion takes 80ms: poll every 10ms, allowing up to 150ms
        for _ in 0..15 {
            self.delay.delay_ms(10).await;
            if self.status().await? & BUSY == 0 {
                let mut buf = [0u8; 7];
                self.i2c
                    .read(self.address, &mut buf)
                    .await
                    .map_err(|_| Aht20Error::I2cError)?;
                return Aht20Reading::try_from(buf);
            }
        }
        Err(Aht20Error::Timeout)
    }
    /// Raw status byte: bit 7 = busy, bit 3 = calibrated
    pub async fn status(&mut self) -> Result<u8, Aht20Error> {
        let mut buf = [0u8; 1];
        self.i2c
            .read(self.address, &mut buf)
            .await
            .map_err(|_| Aht20Error::I2cError)?;
        Ok(buf[0])
    }
}

fn crc8(data: &[u8]) -> u8 {
    let mut crc = 0xFFu8;
    for &b in data {
        crc ^= b;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0x31
            } else {
                crc << 1
            };
        }
    }
    crc
}
