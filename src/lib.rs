//! `#![no_std]` async driver for the TI ADS124S08 24-bit delta-sigma ADC,
//! generic over `embedded-hal` / `embedded-hal-async` traits. Datasheet:
//! <https://www.ti.com/lit/ds/symlink/ads124s08.pdf> (SBAS660).
//!
//! Two deliberate differences from the `ads1220` driver:
//!
//! - **Nothing panics.** Every bus or pin operation returns a `Result`. A panic
//!   on a board driving loads halts the CPU with every GPIO latched where it
//!   was.
//! - **Single-shot only.** Each conversion is started after the mux is set, so
//!   there is never a question of whether the digital filter has settled from
//!   the previous channel.

#![no_std]

use core::future::Future;

use embassy_futures::select::{Either, select};
use embedded_hal::{
    digital::{InputPin, OutputPin},
    spi::SpiBus,
};
use embedded_hal_async::{delay::DelayNs, digital::Wait};

pub mod registers;

use registers::{Ain, Register, Status, command};

/// Driver errors. Pin failures carry no payload: each pin can be a different
/// type with a different error type, and on most HALs they are infallible.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<S> {
    Spi(S),
    Pin,
    /// A configuration register read back different from what was written:
    /// the SPI path or the device is not working.
    Verify {
        register: Register,
        wrote: u8,
        read: u8,
    },
    /// `!DRDY` never fell: no conversion completed within the timeout.
    Timeout,
}

/// The fixed configuration written once at [`Ads124s08::init`]. Build each
/// field with the encoders in [`registers`].
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    pub pga: u8,
    pub data_rate: u8,
    pub reference: u8,
    pub idac_magnitude: u8,
}

/// What to convert: the measured pair, and where excitation current goes
/// while measuring it.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Channel {
    pub positive: Ain,
    pub negative: Ain,
    /// IDAC1 output; `None` leaves it disconnected. IDAC2 is not used.
    pub excitation: Option<Ain>,
}

/// One finished conversion.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Conversion {
    /// Sign-extended 24-bit two's complement code.
    pub code: i32,
    /// `STATUS`, read straight after the conversion.
    pub status: Status,
    /// A previous conversion was left uncollected and was discarded first
    /// (see [`Ads124s08::single_shot`]). Its code, for logging.
    pub drained: Option<i32>,
}

pub struct Ads124s08<SPI, CS, DRDY, START, RESET> {
    spi: SPI,
    cs: CS,
    drdy: DRDY,
    start: START,
    reset: RESET,
}

impl<SPI, CS, DRDY, START, RESET> Ads124s08<SPI, CS, DRDY, START, RESET>
where
    SPI: SpiBus,
    CS: OutputPin,
    DRDY: InputPin + Wait,
    START: OutputPin,
    RESET: OutputPin,
{
    /// `spi` must be configured for SPI mode 1, MSB first.
    pub fn new(spi: SPI, cs: CS, drdy: DRDY, start: START, reset: RESET) -> Self {
        Self {
            spi,
            cs,
            drdy,
            start,
            reset,
        }
    }

    /// One CS-framed full-duplex transaction.
    ///
    /// `flush` before raising CS matters with a generic `SpiBus`: `transfer`
    /// may return while the last bits are still shifting out, and raising CS
    /// early truncates the command.
    fn transaction(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), Error<SPI::Error>> {
        self.cs.set_low().map_err(|_| Error::Pin)?;
        let result = self
            .spi
            .transfer(read, write)
            .and_then(|()| self.spi.flush())
            .map_err(Error::Spi);
        // Raise CS even if the transfer failed, so the bus is left idle.
        self.cs.set_high().map_err(|_| Error::Pin)?;
        result
    }

    pub fn read_register(&mut self, register: Register) -> Result<u8, Error<SPI::Error>> {
        let mut rx = [0u8; 3];
        self.transaction(&mut rx, &[command::RREG | register as u8, 0x00, 0x00])?;
        Ok(rx[2])
    }

    pub fn write_register(
        &mut self,
        register: Register,
        value: u8,
    ) -> Result<(), Error<SPI::Error>> {
        let mut rx = [0u8; 3];
        self.transaction(&mut rx, &[command::WREG | register as u8, 0x00, value])
    }

    /// Write a register and prove it took. A readback also proves the SPI
    /// path in both directions, which is how presence is established — no
    /// reliance on the exact device-ID encoding.
    pub fn write_verified(
        &mut self,
        register: Register,
        value: u8,
    ) -> Result<(), Error<SPI::Error>> {
        self.write_register(register, value)?;
        let read = self.read_register(register)?;
        if read != value {
            return Err(Error::Verify {
                register,
                wrote: value,
                read,
            });
        }
        Ok(())
    }

    pub fn status(&mut self) -> Result<Status, Error<SPI::Error>> {
        self.read_register(Register::Status).map(Status)
    }

    /// Reset the device and apply `config`, following the datasheet's
    /// initialization sequence. Returns `STATUS` as it was straight after the
    /// reset (before `FL_POR` is cleared), for the caller to log.
    ///
    /// Every configuration register is written *and read back*; any mismatch
    /// fails with [`Error::Verify`] rather than leaving the device running a
    /// configuration nobody asked for.
    pub async fn init(
        &mut self,
        config: &Config,
        delay: &mut impl DelayNs,
    ) -> Result<Status, Error<SPI::Error>> {
        self.start.set_low().map_err(|_| Error::Pin)?;

        // At least 2.2 ms after the supplies come up before the device may be
        // addressed. Boot usually takes longer anyway; stating it means the
        // guarantee does not depend on that.
        delay.delay_ms(3).await;

        // Hardware reset: !RESET low well past the required 4 tCLK, then let
        // the internal power-on sequence finish.
        self.reset.set_low().map_err(|_| Error::Pin)?;
        delay.delay_ms(1).await;
        self.reset.set_high().map_err(|_| Error::Pin)?;
        delay.delay_ms(5).await;

        // Software reset as well; the wait covers the 4096 tCLK before the
        // interface may be used again.
        self.transaction(&mut [0u8; 1], &[command::RESET])?;
        delay.delay_ms(5).await;

        let after_reset = self.status()?;

        // Clear the sticky power-on flag. That is what makes it meaningful
        // later: from here on, FL_POR set means the device reset underneath
        // us and everything written below is gone.
        self.write_register(Register::Status, 0x00)?;

        self.write_verified(Register::Pga, config.pga)?;
        self.write_verified(Register::DataRate, config.data_rate)?;
        self.write_verified(Register::Ref, config.reference)?;
        self.write_verified(Register::IdacMag, config.idac_magnitude)?;

        Ok(after_reset)
    }

    /// Registers 0x00..=0x09, for logging. Separates a firmware problem from a
    /// hardware one: if these match what `init` wrote, a bad reading is in the
    /// analog path, not the configuration.
    pub fn dump(&mut self) -> Result<[u8; 10], Error<SPI::Error>> {
        let mut registers = [0u8; 10];
        for (address, value) in registers.iter_mut().enumerate() {
            let mut rx = [0u8; 3];
            self.transaction(&mut rx, &[command::RREG | address as u8, 0x00, 0x00])?;
            *value = rx[2];
        }
        Ok(registers)
    }

    /// Run one single-shot conversion on `channel`.
    ///
    /// 1. **Drain.** `!DRDY` stays low until the data register is read, so a
    ///    conversion that finished but was never collected (a previous
    ///    timeout) leaves it asserted. Waiting for a falling edge would then
    ///    wait forever — and a level check would hand back that *previous*
    ///    result as this one. It is read and discarded first.
    /// 2. Set the input and excitation mux, then wait `settle_us` for the
    ///    excitation current to settle.
    /// 3. START high begins the conversion; it must stay high until it
    ///    completes, or the conversion aborts.
    /// 4. Wait for the `!DRDY` falling edge, or `timeout` — whichever first.
    /// 5. START low on *every* path, then read the code and `STATUS`.
    ///
    /// The timeout is a future the caller supplies (e.g.
    /// `Timer::after_millis(500)`), so the driver needs no timer of its own.
    /// It is handled inside, which is what guarantees step 5. Cancelling the
    /// whole `single_shot` future from outside would skip it and leave START
    /// high — don't.
    pub async fn single_shot(
        &mut self,
        channel: &Channel,
        settle_us: u32,
        delay: &mut impl DelayNs,
        timeout: impl Future,
    ) -> Result<Conversion, Error<SPI::Error>> {
        let drained = if self.drdy.is_low().map_err(|_| Error::Pin)? {
            Some(self.read_data()?)
        } else {
            None
        };

        self.write_register(
            Register::InpMux,
            registers::inpmux(channel.positive, channel.negative),
        )?;
        self.write_register(
            Register::IdacMux,
            registers::idacmux(channel.excitation, None),
        )?;
        delay.delay_us(settle_us).await;

        // The edge wait is armed microseconds after START rises. Nothing is
        // missed in that window: a conversion takes milliseconds at any data
        // rate below several kSPS.
        self.start.set_high().map_err(|_| Error::Pin)?;
        let finished = select(self.drdy.wait_for_falling_edge(), timeout).await;
        self.start.set_low().map_err(|_| Error::Pin)?;

        match finished {
            Either::First(Ok(())) => {}
            Either::First(Err(_)) => return Err(Error::Pin),
            Either::Second(_) => return Err(Error::Timeout),
        }

        let code = self.read_data()?;
        let status = self.status()?;

        Ok(Conversion {
            code,
            status,
            drained,
        })
    }

    /// Clock out the 24-bit result with `RDATA`. `SENDSTAT` and CRC stay
    /// disabled in `SYS`, so the three data bytes follow the command directly.
    fn read_data(&mut self) -> Result<i32, Error<SPI::Error>> {
        let mut rx = [0u8; 4];
        self.transaction(&mut rx, &[command::RDATA, 0x00, 0x00, 0x00])?;

        // Two's complement. Shifting into the top of an i32 and back down makes
        // the arithmetic shift sign-extend bit 23, so a negative code stays
        // negative instead of reading as a huge positive one.
        let raw = (rx[1] as u32) << 16 | (rx[2] as u32) << 8 | rx[3] as u32;
        Ok(((raw << 8) as i32) >> 8)
    }
}
