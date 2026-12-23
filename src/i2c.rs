//! Blocking `I2C` controller driver (`I2C1`, `I2C2`, and `I2C3` on `stm32g0b1`) implementing
//! `embedded-hal` v1 7-bit transactions with automatic `RELOAD` multi-chunking.

use embedded_hal::i2c;
use thiserror::Error;

use crate::gpio::gpioa::*;
use crate::gpio::gpiob::*;
use crate::gpio::{AltFunction, Speed};
use crate::pac::i2c1::{RegisterBlock, isr};
use crate::pac::{I2C1, I2C2};
use crate::rcc::Rcc;

#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpioc::*;
#[cfg(feature = "stm32g0b1")]
use crate::pac::I2C3;

/// Maximum byte count programmable in `I2C_CR2.NBYTES` per chunk.
const MAX_CHUNK_BYTES: usize = u8::MAX as usize;

mod sealed {
    use super::RegisterBlock;
    use crate::rcc::ResetEnable;

    pub trait Instance: Deref<Target = RegisterBlock> + ResetEnable {}

    pub trait SdaPin<I2C> {
        fn setup(&mut self, internal_pull_up: bool);
    }

    pub trait SclPin<I2C> {
        fn setup(&mut self, internal_pull_up: bool);
    }

    use core::ops::Deref;
}

/// Marker trait for `I2C` peripheral instances.
pub trait Instance: sealed::Instance {}

/// Marker trait for GPIO pins usable as an `I2C` data (`SDA`) line.
pub trait SdaPin<I2C>: sealed::SdaPin<I2C> {}

/// Marker trait for GPIO pins usable as an `I2C` clock (`SCL`) line.
pub trait SclPin<I2C>: sealed::SclPin<I2C> {}

/// `I2C` controller timing, filter, and pad pull-up configuration.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Config {
    analog_filter: bool,
    digital_filter: u8,
    internal_pull_up: bool,
    prescaler: u8,
    scldel: u8,
    sdadel: u8,
    scl_h: u8,
    scl_l: u8,
}

impl Config {
    /// Builds an `I2C` configuration from an STM32CubeMX `I2C_TIMINGR` value.
    ///
    /// `cubemx_bits` must match the active [`crate::rcc::Rcc::pclk`] frequency because
    /// `RCC_CCIPR.I2CxSEL` remains at its `PCLK` reset selection.
    ///
    /// Internal GPIO pull-ups default to disabled because `I2C` buses normally provide
    /// external pull-up resistors; call [`Self::enable_internal_pull_up`] when relying on
    /// on-chip pull-ups for low-capacitance on-board links.
    ///
    /// # Panics
    ///
    /// Panics if `digital_filter > 15` (`I2C_CR1.DNF` is a 4-bit field).
    #[must_use]
    pub const fn from_cubemx(
        enable_analog_filter: bool,
        digital_filter: u8,
        cubemx_bits: u32,
    ) -> Self {
        assert!(
            digital_filter <= 15,
            "I2C digital noise filter must be in 0..=15"
        );
        Self {
            analog_filter: enable_analog_filter,
            digital_filter,
            internal_pull_up: false,
            prescaler: ((cubemx_bits & 0xF000_0000) >> 28) as u8,
            scldel: ((cubemx_bits & 0x00F0_0000) >> 20) as u8,
            sdadel: ((cubemx_bits & 0x000F_0000) >> 16) as u8,
            scl_h: ((cubemx_bits & 0x0000_FF00) >> 8) as u8,
            scl_l: (cubemx_bits & 0x0000_00FF) as u8,
        }
    }

    /// Enables internal GPIO pull-up resistors on `SDA` and `SCL`.
    #[must_use]
    pub const fn enable_internal_pull_up(self) -> Self {
        Self {
            internal_pull_up: true,
            ..self
        }
    }

    fn write_timings<'a>(
        &self,
        w: &'a mut crate::pac::i2c1::timingr::W,
    ) -> &'a mut crate::pac::i2c1::timingr::W {
        w.presc()
            .set(self.prescaler)
            .sdadel()
            .set(self.sdadel)
            .scldel()
            .set(self.scldel)
            .sclh()
            .set(self.scl_h)
            .scll()
            .set(self.scl_l)
    }
}

/// Extension trait that initializes an `I2C` peripheral in controller mode.
pub trait I2cExt: Instance + Sized {
    /// Enables and resets the `I2C` peripheral, configures `sda` and `scl` in glitch-free
    /// open-drain alternate-function mode, and applies `config`.
    fn constrain<SDA, SCL>(self, sda: SDA, scl: SCL, config: &Config, rcc: &mut Rcc) -> I2c<Self>
    where
        SDA: SdaPin<Self>,
        SCL: SclPin<Self>;
}

/// `I2C` bus transfer error.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Error)]
#[non_exhaustive]
pub enum Error {
    #[error("arbitration lost")]
    ArbitrationLost,
    #[error("I2C bus error")]
    Bus,
    #[error("incorrect frame size")]
    IncorrectFrameSize,
    #[error("{0}")]
    Nack(i2c::NoAcknowledgeSource),
    #[error("buffer overrun")]
    Overrun,
}

impl i2c::Error for Error {
    fn kind(&self) -> i2c::ErrorKind {
        match self {
            Error::ArbitrationLost => i2c::ErrorKind::ArbitrationLoss,
            Error::Bus => i2c::ErrorKind::Bus,
            Error::IncorrectFrameSize => i2c::ErrorKind::Other,
            Error::Nack(source) => i2c::ErrorKind::NoAcknowledge(*source),
            Error::Overrun => i2c::ErrorKind::Overrun,
        }
    }
}

/// Blocking `I2C` controller driver supporting 7-bit addressing (`embedded-hal` v1 `I2c`).
///
/// Automatically chains `RELOAD` chunks when a contiguous read or write run exceeds `255` bytes.
#[derive(Debug)]
pub struct I2c<I2C> {
    i2c: I2C,
}

impl<I2C> i2c::ErrorType for I2c<I2C> {
    type Error = Error;
}

impl<I2C: Instance> I2cExt for I2C {
    fn constrain<SDA, SCL>(
        self,
        mut sda: SDA,
        mut scl: SCL,
        config: &Config,
        rcc: &mut Rcc,
    ) -> I2c<Self>
    where
        SDA: SdaPin<Self>,
        SCL: SclPin<Self>,
    {
        // Enable and reset the peripheral while PE = 0 releases internal SDA/SCL outputs,
        // preventing any pad glitch when switching GPIO multiplexers to open-drain AF.
        Self::enable(rcc);
        Self::reset(rcc);

        sda.setup(config.internal_pull_up);
        scl.setup(config.internal_pull_up);

        self.cr1().modify(|_, w| {
            let w = if config.analog_filter {
                w.anfoff().enabled()
            } else {
                w.anfoff().disabled()
            };
            w.dnf().set(config.digital_filter)
        });

        self.timingr().write(|w| config.write_timings(w));
        self.cr1().modify(|_, w| w.pe().enabled());

        I2c { i2c: self }
    }
}

impl<I2C: Instance> I2c<I2C> {
    /// Resets the `I2C` internal state machines and releases `SDA`/`SCL` by toggling `CR1.PE`
    /// while preserving timing and filter configuration (RM0444 §32.4.6).
    pub fn reset(&mut self) {
        reset_peripheral(&self.i2c);
    }
}

impl<I2C: Instance> i2c::I2c<i2c::SevenBitAddress> for I2c<I2C> {
    fn transaction(
        &mut self,
        address: i2c::SevenBitAddress,
        operations: &mut [i2c::Operation<'_>],
    ) -> Result<(), Self::Error> {
        if operations.is_empty() {
            return Ok(());
        }

        let rb = &*self.i2c;
        while rb.isr().read().busy().is_busy() {}

        let result = execute_transaction(rb, address, operations);
        finish_transaction(rb, &result);
        result
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Direction {
    Read,
    Write,
}

impl Direction {
    fn of(op: &i2c::Operation<'_>) -> Self {
        match op {
            i2c::Operation::Read(_) => Self::Read,
            i2c::Operation::Write(_) => Self::Write,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EndMode {
    /// Set `RELOAD = 1`; hardware stretches `SCL` with `TCR = 1` until `NBYTES` is written non-zero.
    Reload,
    /// Set `RELOAD = 0, AUTOEND = 0`; hardware stretches `SCL` with `TC = 1` for a repeated `START`.
    Software,
    /// Set `RELOAD = 0, AUTOEND = 1`; hardware automatically issues `STOP` after `NBYTES`.
    Automatic,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct ChunkPlan {
    nbytes: u8,
    start: bool,
    end_mode: EndMode,
}

fn op_len(op: &i2c::Operation<'_>) -> usize {
    match op {
        i2c::Operation::Read(buf) => buf.len(),
        i2c::Operation::Write(buf) => buf.len(),
    }
}

/// Identifies the longest prefix of `operations` sharing one transfer direction and returns
/// `(direction, op_count, total_bytes)`.
///
/// Grouping adjacent same-direction operations satisfies the `embedded-hal` transaction
/// contract (no `STOP` or repeated `START` between them) and ensures `RELOAD` never encounters
/// a trailing `0`-byte reload that would leave `TCR` latched in hardware (RM0444 §32.4.7).
fn next_run(operations: &[i2c::Operation<'_>]) -> (Direction, usize, usize) {
    let dir = Direction::of(&operations[0]);
    let mut count = 0;
    let mut total_bytes = 0usize;

    for op in operations {
        if Direction::of(op) != dir {
            break;
        }
        count += 1;
        total_bytes = total_bytes
            .checked_add(op_len(op))
            .expect("I2C run byte length overflow");
    }

    (dir, count, total_bytes)
}

/// Plans the next `I2C_CR2` chunk for a contiguous same-direction run with `remaining` bytes left.
fn next_chunk(remaining: usize, is_first_chunk: bool, is_last_run: bool) -> (ChunkPlan, usize) {
    if remaining > MAX_CHUNK_BYTES {
        (
            ChunkPlan {
                nbytes: MAX_CHUNK_BYTES as u8,
                start: is_first_chunk,
                end_mode: EndMode::Reload,
            },
            remaining - MAX_CHUNK_BYTES,
        )
    } else {
        (
            ChunkPlan {
                nbytes: remaining as u8,
                start: is_first_chunk,
                end_mode: if is_last_run {
                    EndMode::Automatic
                } else {
                    EndMode::Software
                },
            },
            0,
        )
    }
}

fn reset_peripheral(rb: &RegisterBlock) {
    // RM0444 §32.4.6: PE must remain low for at least 3 APB clock cycles; reading CR1 back
    // until PE reads 0 synchronizes across the APB bridge before re-enabling PE.
    rb.cr1().modify(|_, w| w.pe().disabled());
    while rb.cr1().read().pe().is_enabled() {}
    rb.cr1().modify(|_, w| w.pe().enabled());
}

fn write_cr2(rb: &RegisterBlock, address: i2c::SevenBitAddress, dir: Direction, chunk: ChunkPlan) {
    rb.cr2().write(|w| {
        w.add10().bit7().sadd().set(u16::from(address) << 1);
        match dir {
            Direction::Read => w.rd_wrn().read(),
            Direction::Write => w.rd_wrn().write(),
        };
        match chunk.end_mode {
            EndMode::Reload => w.reload().not_completed().autoend().software(),
            EndMode::Software => w.reload().completed().autoend().software(),
            EndMode::Automatic => w.reload().completed().autoend().automatic(),
        };
        w.nbytes().set(chunk.nbytes);
        if chunk.start {
            w.start().start();
        }
        w
    });
}

fn check_errors(
    rb: &RegisterBlock,
    status: &isr::R,
    nack_source: i2c::NoAcknowledgeSource,
) -> Result<(), Error> {
    if status.ovr().is_overrun() {
        rb.icr().write(|w| w.ovrcf().clear());
        return Err(Error::Overrun);
    }
    if status.arlo().is_lost() {
        rb.icr().write(|w| w.arlocf().clear());
        return Err(Error::ArbitrationLost);
    }
    if status.berr().is_error() {
        rb.icr().write(|w| w.berrcf().clear());
        return Err(Error::Bus);
    }
    if status.nackf().is_nack() {
        rb.icr().write(|w| w.nackcf().clear());
        return Err(Error::Nack(nack_source));
    }

    Ok(())
}

fn wait_for_txis(rb: &RegisterBlock, nack_source: i2c::NoAcknowledgeSource) -> Result<(), Error> {
    loop {
        let status = rb.isr().read();
        check_errors(rb, &status, nack_source)?;
        if status.txis().is_empty() {
            return Ok(());
        }
    }
}

fn wait_for_rxne(rb: &RegisterBlock, nack_source: i2c::NoAcknowledgeSource) -> Result<(), Error> {
    loop {
        let status = rb.isr().read();
        if status.rxne().is_not_empty() {
            return Ok(());
        }
        check_errors(rb, &status, nack_source)?;
        if status.stopf().is_stop() {
            // Re-check RXNE in case the final byte arrived concurrently with automatic STOP.
            if rb.isr().read().rxne().is_not_empty() {
                return Ok(());
            }
            rb.icr().write(|w| w.stopcf().clear());
            return Err(Error::IncorrectFrameSize);
        }
    }
}

fn wait_for_tcr(rb: &RegisterBlock, nack_source: i2c::NoAcknowledgeSource) -> Result<(), Error> {
    loop {
        let status = rb.isr().read();
        check_errors(rb, &status, nack_source)?;
        if status.tcr().is_complete() {
            return Ok(());
        }
    }
}

fn wait_for_run_end(
    rb: &RegisterBlock,
    is_last_run: bool,
    nack_source: i2c::NoAcknowledgeSource,
) -> Result<(), Error> {
    loop {
        let status = rb.isr().read();
        // Check error flags before STOPF: on a NACK, hardware asserts both NACKF and STOPF.
        check_errors(rb, &status, nack_source)?;
        if is_last_run {
            if status.stopf().is_stop() {
                return Ok(());
            }
        } else if status.tc().is_complete() {
            return Ok(());
        }
    }
}

fn execute_run(
    rb: &RegisterBlock,
    address: i2c::SevenBitAddress,
    dir: Direction,
    run_ops: &mut [i2c::Operation<'_>],
    mut remaining: usize,
    is_last_run: bool,
) -> Result<(), Error> {
    let (mut chunk, next_rem) = next_chunk(remaining, true, is_last_run);
    remaining = next_rem;
    write_cr2(rb, address, dir, chunk);

    let mut chunk_left = usize::from(chunk.nbytes);
    let mut nack_source = i2c::NoAcknowledgeSource::Address;

    if chunk_left > 0 {
        for op in run_ops {
            match op {
                i2c::Operation::Write(buf) => {
                    for &byte in *buf {
                        if chunk_left == 0 {
                            wait_for_tcr(rb, nack_source)?;
                            (chunk, remaining) = next_chunk(remaining, false, is_last_run);
                            write_cr2(rb, address, dir, chunk);
                            chunk_left = usize::from(chunk.nbytes);
                        }
                        wait_for_txis(rb, nack_source)?;
                        rb.txdr().write(|w| w.txdata().set(byte));
                        nack_source = i2c::NoAcknowledgeSource::Data;
                        chunk_left -= 1;
                    }
                }
                i2c::Operation::Read(buf) => {
                    for slot in buf.iter_mut() {
                        if chunk_left == 0 {
                            wait_for_tcr(rb, nack_source)?;
                            (chunk, remaining) = next_chunk(remaining, false, is_last_run);
                            write_cr2(rb, address, dir, chunk);
                            chunk_left = usize::from(chunk.nbytes);
                        }
                        wait_for_rxne(rb, nack_source)?;
                        *slot = rb.rxdr().read().rxdata().bits();
                        nack_source = i2c::NoAcknowledgeSource::Unknown;
                        chunk_left -= 1;
                    }
                }
            }
        }
    }

    debug_assert_eq!(chunk_left, 0);
    debug_assert_eq!(remaining, 0);
    wait_for_run_end(rb, is_last_run, nack_source)
}

fn execute_transaction(
    rb: &RegisterBlock,
    address: i2c::SevenBitAddress,
    operations: &mut [i2c::Operation<'_>],
) -> Result<(), Error> {
    let mut op_idx = 0;
    while op_idx < operations.len() {
        let (dir, count, total_bytes) = next_run(&operations[op_idx..]);
        let run_end = op_idx + count;
        let is_last_run = run_end == operations.len();
        execute_run(
            rb,
            address,
            dir,
            &mut operations[op_idx..run_end],
            total_bytes,
            is_last_run,
        )?;
        op_idx = run_end;
    }
    Ok(())
}

fn finish_transaction(rb: &RegisterBlock, result: &Result<(), Error>) {
    match result {
        Ok(()) => {
            rb.icr().write(|w| w.stopcf().clear());
            rb.cr2().reset();
        }
        Err(Error::Nack(_)) => {
            // Hardware automatically generates STOP on NACK; wait for that STOP to finish on
            // the wire unless a concurrent bus error or arbitration loss aborted controller mode.
            loop {
                let status = rb.isr().read();
                if status.stopf().is_stop()
                    || !status.busy().is_busy()
                    || status.arlo().is_lost()
                    || status.berr().is_error()
                {
                    break;
                }
            }
            if rb.isr().read().txe().is_not_empty() {
                rb.isr().write(|w| w.txe().flush());
            }
            rb.icr().write(|w| w.stopcf().clear());
            rb.cr2().reset();
        }
        Err(_) => {
            let status = rb.isr().read();
            if status.tc().is_complete() || status.tcr().is_complete() {
                // Release any software/reload SCL stretch without waiting on an external bus hang.
                reset_peripheral(rb);
            } else {
                if status.txe().is_not_empty() {
                    rb.isr().write(|w| w.txe().flush());
                }
                rb.icr().write(|w| w.stopcf().clear());
            }
            rb.cr2().reset();
        }
    }
}

macro_rules! i2c_pins {
    ($I2C:ident, sda: [$(($PSDA:ident, $FSDA:ident),)+], scl: [$(($PSCL:ident, $FSCL:ident),)+]) => {
        impl sealed::Instance for $I2C {}
        impl Instance for $I2C {}

        $(
            impl<MODE> sealed::SdaPin<$I2C> for $PSDA<MODE> {
                fn setup(&mut self, internal_pull_up: bool) {
                    self.setup_open_drain_af(AltFunction::$FSDA, Speed::LowSpeed, internal_pull_up);
                }
            }

            impl<MODE> SdaPin<$I2C> for $PSDA<MODE> {}
        )+

        $(
            impl<MODE> sealed::SclPin<$I2C> for $PSCL<MODE> {
                fn setup(&mut self, internal_pull_up: bool) {
                    self.setup_open_drain_af(AltFunction::$FSCL, Speed::LowSpeed, internal_pull_up);
                }
            }

            impl<MODE> SclPin<$I2C> for $PSCL<MODE> {}
        )+
    };
}

i2c_pins!(I2C1,
    sda: [
        (PA10, AF6),
        (PB7, AF6),
        (PB9, AF6),
    ],
    scl: [
        (PA9, AF6),
        (PB6, AF6),
        (PB8, AF6),
    ]
);

#[cfg(feature = "stm32g071")]
i2c_pins!(I2C2,
    sda: [
        (PA12, AF6),
        (PB11, AF6),
        (PB14, AF6),
    ],
    scl: [
        (PA11, AF6),
        (PB10, AF6),
        (PB13, AF6),
    ]
);

#[cfg(feature = "stm32g0b1")]
i2c_pins!(I2C2,
    sda: [
        (PA6, AF8),
        (PA10, AF8),
        (PA12, AF6),
        (PB4, AF8),
        (PB11, AF6),
        (PB14, AF6),
    ],
    scl: [
        (PA7, AF8),
        (PA9, AF8),
        (PA11, AF6),
        (PB3, AF8),
        (PB10, AF6),
        (PB13, AF6),
    ]
);

#[cfg(feature = "stm32g0b1")]
i2c_pins!(I2C3,
    sda: [
        (PA6, AF9),
        (PB4, AF6),
        (PC1, AF6),
    ],
    scl: [
        (PA7, AF9),
        (PB3, AF6),
        (PC0, AF6),
    ]
);

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn test_config_from_cubemx_and_pull_up() {
        let cfg = Config::from_cubemx(true, 3, 0x3042_0F13);
        assert!(cfg.analog_filter);
        assert_eq!(cfg.digital_filter, 3);
        assert!(!cfg.internal_pull_up);
        assert_eq!(cfg.prescaler, 0x3);
        assert_eq!(cfg.scldel, 0x4);
        assert_eq!(cfg.sdadel, 0x2);
        assert_eq!(cfg.scl_h, 0x0F);
        assert_eq!(cfg.scl_l, 0x13);

        let cfg_pull = cfg.enable_internal_pull_up();
        assert!(cfg_pull.internal_pull_up);
    }

    #[test]
    #[should_panic(expected = "I2C digital noise filter must be in 0..=15")]
    fn test_config_invalid_digital_filter_panics() {
        let _ = Config::from_cubemx(true, 16, 0);
    }

    #[test]
    fn test_next_run_groups_same_direction_operations() {
        let mut r1 = [0u8; 3];
        let mut r2 = [0u8; 4];
        let ops = [
            i2c::Operation::Write(&[1]),
            i2c::Operation::Write(&[]),
            i2c::Operation::Write(&[2, 3, 4]),
            i2c::Operation::Read(&mut r1),
            i2c::Operation::Read(&mut r2),
            i2c::Operation::Write(&[]),
        ];

        assert_eq!(next_run(&ops[0..]), (Direction::Write, 3, 4));
        assert_eq!(next_run(&ops[3..]), (Direction::Read, 2, 7));
        assert_eq!(next_run(&ops[5..]), (Direction::Write, 1, 0));
    }

    #[test]
    fn test_next_chunk_zero_and_single_chunk_runs() {
        // 0-byte address probe: RELOAD must be cleared.
        assert_eq!(
            next_chunk(0, true, true),
            (
                ChunkPlan {
                    nbytes: 0,
                    start: true,
                    end_mode: EndMode::Automatic,
                },
                0,
            )
        );

        // Exact 255-byte non-final run: fits in one chunk with software end (TC) for RESTART.
        assert_eq!(
            next_chunk(255, true, false),
            (
                ChunkPlan {
                    nbytes: 255,
                    start: true,
                    end_mode: EndMode::Software,
                },
                0,
            )
        );
    }

    #[test]
    fn test_next_chunk_multi_chunk_reload_boundaries() {
        // 256-byte transfer splits into 255 (RELOAD, START) + 1 (AUTOEND, no START).
        let (c1, rem) = next_chunk(256, true, true);
        assert_eq!(
            c1,
            ChunkPlan {
                nbytes: 255,
                start: true,
                end_mode: EndMode::Reload,
            }
        );
        assert_eq!(rem, 1);

        let (c2, rem) = next_chunk(rem, false, true);
        assert_eq!(
            c2,
            ChunkPlan {
                nbytes: 1,
                start: false,
                end_mode: EndMode::Automatic,
            }
        );
        assert_eq!(rem, 0);

        // Exact multiple of 255 (510 bytes) clears RELOAD on the second 255-byte chunk
        // rather than emitting an illegal 0-byte reload.
        let (c1, rem) = next_chunk(510, true, false);
        assert_eq!(
            c1,
            ChunkPlan {
                nbytes: 255,
                start: true,
                end_mode: EndMode::Reload,
            }
        );
        assert_eq!(rem, 255);

        let (c2, rem) = next_chunk(rem, false, false);
        assert_eq!(
            c2,
            ChunkPlan {
                nbytes: 255,
                start: false,
                end_mode: EndMode::Software,
            }
        );
        assert_eq!(rem, 0);
    }
}
