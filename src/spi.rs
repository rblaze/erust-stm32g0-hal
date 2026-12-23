//! Serial Peripheral Interface (`SPI1`, `SPI2`, and `SPI3` on `stm32g0b1`) Master driver.
//!
//! Supports blocking `embedded_hal::spi::SpiBus<u8>` and `SpiBus<u16>` operations, 1-channel
//! `TX` `DMA` ([`dma::TxTarget`]), and 2-channel non-blocking `RX` / full-duplex `DMA`
//! ([`SpiRxDma`] and [`SpiFullDuplexDma`]) with strict `RX > TX` channel priority and
//! hardware `OVR` / stall detection.

use core::marker::PhantomData;
use core::ops::Range;

pub use crate::pac::spi1::cr1::BR as Prescaler;
pub use embedded_hal::spi::{MODE_0, MODE_1, MODE_2, MODE_3, Mode, Phase, Polarity};
use fugit::HertzU32;
use thiserror::Error;

use crate::dma::buffer::{ReadBuffer, WriteBuffer};
use crate::dma::channel::{Direction, DmaChannel, RawTransfer, dma_addr};
use crate::dma::transfer::{
    TransferError, TxTransfer, sealed as transfer_sealed, validate_transfer_range,
};
use crate::dma::{self, Priority, Request, Transfer};
use crate::gpio::gpioa::{PA0, PA1, PA2, PA3, PA4, PA5, PA6, PA7, PA9, PA10, PA11, PA12};
use crate::gpio::gpiob::{PB2, PB3, PB4, PB5, PB6, PB7, PB8, PB10, PB11, PB13, PB14, PB15};
use crate::gpio::gpioc::{PC2, PC3};
#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpioc::{PC10, PC11, PC12};
use crate::gpio::gpiod::{PD1, PD3, PD4, PD5, PD6, PD8};
#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpioe::{PE13, PE14, PE15};
use crate::gpio::{AltFunction, Pull, Speed};
#[cfg(feature = "stm32g0b1")]
use crate::pac::SPI3;
use crate::pac::spi1::cr2::DS;
use crate::pac::{SPI1, SPI2};
use crate::rcc::Rcc;

static DUMMY_U8_ONES: u8 = 0xFF;
static DUMMY_U8_ZERO: u8 = 0x00;
static DUMMY_U16_ONES: u16 = 0xFFFF;
static DUMMY_U16_ZERO: u16 = 0x0000;

/// Bit transmission order within each `SPI` frame (`SPI_CR1.LSBFIRST`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum BitOrder {
    #[default]
    MsbFirst,
    LsbFirst,
}

/// Filler word clocked out on `MOSI` during read-only operations (`read` / `read_dma`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum DummyValue {
    /// Clocks out `0xFF` (`u8`) or `0xFFFF` (`u16`), standard for `SPI` NOR Flash and SD cards.
    #[default]
    AllOnes,
    /// Clocks out `0x00` (`u8`) or `0x0000` (`u16`).
    Zero,
}

/// Frame bit width for byte-packed `Spi<SPI, u8>` operation (`4..=8` bits, `FRXTH = 1/4`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum DataSize8 {
    Bits4,
    Bits5,
    Bits6,
    Bits7,
    #[default]
    Bits8,
}

impl DataSize8 {
    const fn to_ds(self) -> DS {
        match self {
            Self::Bits4 => DS::FourBit,
            Self::Bits5 => DS::FiveBit,
            Self::Bits6 => DS::SixBit,
            Self::Bits7 => DS::SevenBit,
            Self::Bits8 => DS::EightBit,
        }
    }
}

/// Frame bit width for half-word `Spi<SPI, u16>` operation (`9..=16` bits, `FRXTH = 1/2`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum DataSize16 {
    Bits9,
    Bits10,
    Bits11,
    Bits12,
    Bits13,
    Bits14,
    Bits15,
    #[default]
    Bits16,
}

impl DataSize16 {
    const fn to_ds(self) -> DS {
        match self {
            Self::Bits9 => DS::NineBit,
            Self::Bits10 => DS::TenBit,
            Self::Bits11 => DS::ElevenBit,
            Self::Bits12 => DS::TwelveBit,
            Self::Bits13 => DS::ThirteenBit,
            Self::Bits14 => DS::FourteenBit,
            Self::Bits15 => DS::FifteenBit,
            Self::Bits16 => DS::SixteenBit,
        }
    }
}

/// `SPI` bus error flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Error)]
#[non_exhaustive]
pub enum Error {
    #[error("SPI receive FIFO overrun")]
    Overrun,
    #[error("SPI master mode fault")]
    ModeFault,
    #[error("SPI TI frame format error")]
    FrameFormat,
}

impl embedded_hal::spi::Error for Error {
    fn kind(&self) -> embedded_hal::spi::ErrorKind {
        match self {
            Self::Overrun => embedded_hal::spi::ErrorKind::Overrun,
            Self::ModeFault => embedded_hal::spi::ErrorKind::ModeFault,
            Self::FrameFormat => embedded_hal::spi::ErrorKind::FrameFormat,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ClockSpec {
    Prescaler(Prescaler),
    MaxFreq(HertzU32),
}

/// `SPI` Master configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    mode: Mode,
    clock: ClockSpec,
    bit_order: BitOrder,
    miso_pull: Pull,
    dummy_value: DummyValue,
}

impl Config {
    /// Creates an `SPI` Master configuration with an explicit `PCLK` baud-rate `prescaler`.
    #[must_use]
    pub const fn new(mode: Mode, prescaler: Prescaler) -> Self {
        Self {
            mode,
            clock: ClockSpec::Prescaler(prescaler),
            bit_order: BitOrder::MsbFirst,
            miso_pull: Pull::Floating,
            dummy_value: DummyValue::AllOnes,
        }
    }

    /// Creates an `SPI` Master configuration selecting the fastest prescaler (`PCLK / 2..=256`)
    /// that does not exceed `max_freq` (saturating at `Div256` if `max_freq < PCLK / 256`).
    #[must_use]
    pub const fn from_frequency(mode: Mode, max_freq: HertzU32) -> Self {
        Self {
            mode,
            clock: ClockSpec::MaxFreq(max_freq),
            bit_order: BitOrder::MsbFirst,
            miso_pull: Pull::Floating,
            dummy_value: DummyValue::AllOnes,
        }
    }

    /// Sets bit transmission order (`MsbFirst` by default).
    #[must_use]
    pub const fn bit_order(mut self, bit_order: BitOrder) -> Self {
        self.bit_order = bit_order;
        self
    }

    /// Configures the internal pull resistor on `MISO` (`Pull::Floating` by default).
    #[must_use]
    pub const fn miso_pull(mut self, pull: Pull) -> Self {
        self.miso_pull = pull;
        self
    }

    /// Sets the filler word transmitted on `MOSI` during read-only operations (`AllOnes` by default).
    #[must_use]
    pub const fn dummy_value(mut self, dummy_value: DummyValue) -> Self {
        self.dummy_value = dummy_value;
        self
    }
}

const fn prescaler_divider(prescaler: Prescaler) -> u32 {
    match prescaler {
        Prescaler::Div2 => 2,
        Prescaler::Div4 => 4,
        Prescaler::Div8 => 8,
        Prescaler::Div16 => 16,
        Prescaler::Div32 => 32,
        Prescaler::Div64 => 64,
        Prescaler::Div128 => 128,
        Prescaler::Div256 => 256,
    }
}

/// Selects the fastest `SPI_CR1.BR` divider (`2..=256`) such that `pclk / div <= max_freq`,
/// saturating to [`Prescaler::Div256`] when `max_freq` is below `pclk / 256`.
#[must_use]
const fn select_prescaler(pclk: HertzU32, max_freq: HertzU32) -> Prescaler {
    let pclk_hz = pclk.to_Hz() as u64;
    let max_hz = max_freq.to_Hz() as u64;
    if pclk_hz <= max_hz * 2 {
        Prescaler::Div2
    } else if pclk_hz <= max_hz * 4 {
        Prescaler::Div4
    } else if pclk_hz <= max_hz * 8 {
        Prescaler::Div8
    } else if pclk_hz <= max_hz * 16 {
        Prescaler::Div16
    } else if pclk_hz <= max_hz * 32 {
        Prescaler::Div32
    } else if pclk_hz <= max_hz * 64 {
        Prescaler::Div64
    } else if pclk_hz <= max_hz * 128 {
        Prescaler::Div128
    } else {
        Prescaler::Div256
    }
}

pub(crate) mod sealed {
    use super::{DataSize8, DataSize16, DummyValue, Request};
    use crate::dma::buffer::Word;
    use crate::gpio::Pull;
    use crate::pac::spi1::{CR1, CR2, DR, DR8};
    use crate::rcc::ResetEnable;

    /// Snapshot of `SPI`-mode status fields shared across all `SPI` instances (including post-#1323
    /// `SPI2` on `stm32g071` and `SPI3` on `stm32g0b1`, whose distinct `SR` omits `UDR`/`CHSIDE`).
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct StatusFlags {
        pub rxne: bool,
        pub txe: bool,
        pub modf: bool,
        pub ovr: bool,
        pub bsy: bool,
        pub fre: bool,
        pub frlvl_empty: bool,
        pub ftlvl_empty: bool,
    }

    pub trait Instance: ResetEnable {
        const TX_REQUEST: Request;
        const RX_REQUEST: Request;

        fn cr1(&self) -> &CR1;
        fn cr2(&self) -> &CR2;
        fn dr(&self) -> &DR;
        fn dr8(&self) -> &DR8;
        fn status(&self) -> StatusFlags;
        fn disable_i2s_mode(&self);
    }

    pub trait SckPin<SPI> {
        fn setup(&mut self, pull: Pull);
    }

    pub trait MisoPin<SPI> {
        fn setup(&mut self, pull: Pull);
    }

    pub trait MosiPin<SPI> {
        fn setup(&mut self);
    }

    pub trait FrameWord: Word {
        /// Maximum simultaneous frames allowed in flight (`<= RXFIFO_CAPACITY`) during blocking
        /// full-duplex loops so preemption can never cause an `RXFIFO` overrun.
        const MAX_IN_FLIGHT: usize;

        fn dummy_word(dummy: DummyValue) -> Self;
        fn dummy_static_ptr(dummy: DummyValue) -> *const Self;
        fn configure_default_cr2<SPI: Instance>(spi: &SPI);
        fn dr_address<SPI: Instance>(spi: &SPI) -> u32;
        fn write_dr<SPI: Instance>(spi: &SPI, word: Self);
        fn read_dr<SPI: Instance>(spi: &SPI) -> Self;
    }

    impl FrameWord for u8 {
        const MAX_IN_FLIGHT: usize = 3;

        fn dummy_word(dummy: DummyValue) -> Self {
            match dummy {
                DummyValue::AllOnes => 0xFF,
                DummyValue::Zero => 0x00,
            }
        }

        fn dummy_static_ptr(dummy: DummyValue) -> *const Self {
            match dummy {
                DummyValue::AllOnes => &raw const super::DUMMY_U8_ONES,
                DummyValue::Zero => &raw const super::DUMMY_U8_ZERO,
            }
        }

        fn configure_default_cr2<SPI: Instance>(spi: &SPI) {
            super::write_cr2_8bit(spi, DataSize8::Bits8);
        }

        fn dr_address<SPI: Instance>(spi: &SPI) -> u32 {
            spi.dr8().as_ptr() as u32
        }

        fn write_dr<SPI: Instance>(spi: &SPI, word: Self) {
            spi.dr8().write(|w| w.dr().set(word));
        }

        fn read_dr<SPI: Instance>(spi: &SPI) -> Self {
            spi.dr8().read().dr().bits()
        }
    }

    impl FrameWord for u16 {
        const MAX_IN_FLIGHT: usize = 2;

        fn dummy_word(dummy: DummyValue) -> Self {
            match dummy {
                DummyValue::AllOnes => 0xFFFF,
                DummyValue::Zero => 0x0000,
            }
        }

        fn dummy_static_ptr(dummy: DummyValue) -> *const Self {
            match dummy {
                DummyValue::AllOnes => &raw const super::DUMMY_U16_ONES,
                DummyValue::Zero => &raw const super::DUMMY_U16_ZERO,
            }
        }

        fn configure_default_cr2<SPI: Instance>(spi: &SPI) {
            super::write_cr2_16bit(spi, DataSize16::Bits16);
        }

        fn dr_address<SPI: Instance>(spi: &SPI) -> u32 {
            spi.dr().as_ptr() as u32
        }

        fn write_dr<SPI: Instance>(spi: &SPI, word: Self) {
            spi.dr().write(|w| w.dr().set(word));
        }

        fn read_dr<SPI: Instance>(spi: &SPI) -> Self {
            spi.dr().read().dr().bits()
        }
    }
}

pub(crate) use sealed::StatusFlags;

/// Marker trait for `SPI` peripheral instances (`SPI1`, `SPI2`, and `SPI3` on `stm32g0b1`).
pub trait Instance: sealed::Instance {}

/// Marker trait for `SPIx_SCK` pins.
pub trait SckPin<SPI>: sealed::SckPin<SPI> {}

/// Marker trait for `SPIx_MISO` pins (and [`NoMiso`]).
pub trait MisoPin<SPI>: sealed::MisoPin<SPI> {}

/// Marker trait for `SPIx_MOSI` pins (and [`NoMosi`]).
pub trait MosiPin<SPI>: sealed::MosiPin<SPI> {}

/// Marker trait for valid `SPI` frame types (`u8` and `u16`).
pub trait FrameWord: sealed::FrameWord {}
impl FrameWord for u8 {}
impl FrameWord for u16 {}

/// Placeholder type omitting `MISO` for transmit-only `SPI` buses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct NoMiso;

/// Placeholder type omitting `MOSI` for receive-only `SPI` buses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct NoMosi;

impl<SPI> sealed::MisoPin<SPI> for NoMiso {
    fn setup(&mut self, _pull: Pull) {}
}
impl<SPI> MisoPin<SPI> for NoMiso {}

impl<SPI> sealed::MosiPin<SPI> for NoMosi {
    fn setup(&mut self) {}
}
impl<SPI> MosiPin<SPI> for NoMosi {}

macro_rules! impl_spi_instance {
    ($SPI:ident, $tx_req:ident, $rx_req:ident, $clear_i2s:tt) => {
        impl sealed::Instance for $SPI {
            const TX_REQUEST: Request = Request::$tx_req;
            const RX_REQUEST: Request = Request::$rx_req;

            #[inline(always)]
            fn cr1(&self) -> &crate::pac::spi1::CR1 {
                (**self).cr1()
            }

            #[inline(always)]
            fn cr2(&self) -> &crate::pac::spi1::CR2 {
                (**self).cr2()
            }

            #[inline(always)]
            fn dr(&self) -> &crate::pac::spi1::DR {
                (**self).dr()
            }

            #[inline(always)]
            fn dr8(&self) -> &crate::pac::spi1::DR8 {
                (**self).dr8()
            }

            #[inline(always)]
            fn status(&self) -> StatusFlags {
                let sr = (**self).sr().read();
                StatusFlags {
                    rxne: sr.rxne().is_not_empty(),
                    txe: sr.txe().is_empty(),
                    modf: sr.modf().is_fault(),
                    ovr: sr.ovr().is_overrun(),
                    bsy: sr.bsy().is_busy(),
                    fre: sr.fre().is_error(),
                    frlvl_empty: sr.frlvl().is_empty(),
                    ftlvl_empty: sr.ftlvl().is_empty(),
                }
            }

            #[inline(always)]
            fn disable_i2s_mode(&self) {
                impl_spi_instance!(@i2s self, $clear_i2s);
            }
        }

        impl Instance for $SPI {}
    };
    (@i2s $self:ident, has_i2s) => {
        $self.i2scfgr().modify(|_, w| w.i2smod().spimode().i2se().disabled());
    };
    (@i2s $self:ident, spi_only_pre_1323) => {
        // TODO(https://github.com/stm32-rs/stm32-rs/pull/1323): Replace with a no-op `{}` once
        // PR #1323 merges and removes non-existent `I2SCFGR` from `SPI2` (G071) and `SPI3` (G0B1).
        $self.i2scfgr().modify(|_, w| w.i2smod().spimode().i2se().disabled());
    };
}

impl_spi_instance!(SPI1, Spi1Tx, Spi1Rx, has_i2s);
#[cfg(feature = "stm32g071")]
impl_spi_instance!(SPI2, Spi2Tx, Spi2Rx, spi_only_pre_1323);
#[cfg(feature = "stm32g0b1")]
impl_spi_instance!(SPI2, Spi2Tx, Spi2Rx, has_i2s);
#[cfg(feature = "stm32g0b1")]
impl_spi_instance!(SPI3, Spi3Tx, Spi3Rx, spi_only_pre_1323);

macro_rules! spi_pins {
    ($SPI:ident, sck: [$(($sck_pin:ident, $sck_af:ident)),+ $(,)?], miso: [$(($miso_pin:ident, $miso_af:ident)),+ $(,)?], mosi: [$(($mosi_pin:ident, $mosi_af:ident)),+ $(,)?]) => {
        $(
            impl<MODE> sealed::SckPin<$SPI> for $sck_pin<MODE> {
                fn setup(&mut self, pull: Pull) {
                    self.setup_push_pull_af(AltFunction::$sck_af, Speed::VeryHighSpeed, pull);
                }
            }
            impl<MODE> SckPin<$SPI> for $sck_pin<MODE> {}
        )+
        $(
            impl<MODE> sealed::MisoPin<$SPI> for $miso_pin<MODE> {
                fn setup(&mut self, pull: Pull) {
                    self.setup_push_pull_af(AltFunction::$miso_af, Speed::VeryHighSpeed, pull);
                }
            }
            impl<MODE> MisoPin<$SPI> for $miso_pin<MODE> {}
        )+
        $(
            impl<MODE> sealed::MosiPin<$SPI> for $mosi_pin<MODE> {
                fn setup(&mut self) {
                    self.setup_push_pull_af(
                        AltFunction::$mosi_af,
                        Speed::VeryHighSpeed,
                        Pull::Floating,
                    );
                }
            }
            impl<MODE> MosiPin<$SPI> for $mosi_pin<MODE> {}
        )+
    };
}

// DS12232 Tables 13–16 (STM32G071) & DS13560 Tables 14–19 (STM32G0B1).
spi_pins!(
    SPI1,
    sck: [(PA1, AF0), (PA5, AF0), (PB3, AF0), (PD8, AF1)],
    miso: [(PA6, AF0), (PA11, AF0), (PB4, AF0), (PD5, AF1)],
    mosi: [(PA2, AF0), (PA7, AF0), (PA12, AF0), (PB5, AF0), (PD6, AF1)]
);

#[cfg(feature = "stm32g0b1")]
spi_pins!(
    SPI1,
    sck: [(PE13, AF0)],
    miso: [(PE14, AF0)],
    mosi: [(PE15, AF0)]
);

spi_pins!(
    SPI2,
    sck: [(PA0, AF0), (PB8, AF1), (PB10, AF5), (PB13, AF0), (PD1, AF1)],
    miso: [(PA3, AF0), (PA9, AF4), (PB2, AF1), (PB6, AF4), (PB14, AF0), (PC2, AF1), (PD3, AF1)],
    mosi: [(PA4, AF1), (PA10, AF0), (PB7, AF1), (PB11, AF0), (PB15, AF0), (PC3, AF1), (PD4, AF1)]
);

#[cfg(feature = "stm32g0b1")]
spi_pins!(
    SPI3,
    sck: [(PB3, AF9), (PC10, AF4)],
    miso: [(PB4, AF9), (PC11, AF4)],
    mosi: [(PB5, AF9), (PC12, AF4)]
);

fn write_cr2_8bit<SPI: sealed::Instance>(spi: &SPI, size: DataSize8) {
    // Write all CR2 fields explicitly instead of calling `.cr2().reset()`, because `stm32g071`
    // currently emits `RESET_VALUE = 0` rather than `0x0700` (RM0444 §35.9.2).
    // TODO(https://github.com/stm32-rs/stm32-rs/pull/1323): `CR2::RESET_VALUE` becomes `0x0700`
    // on both chips once PR #1323 merges, though explicit `.write()` still sets `FRXTH = Quarter`.
    spi.cr2().write(|w| {
        w.ds()
            .variant(size.to_ds())
            .frxth()
            .quarter()
            .frf()
            .motorola()
            .nssp()
            .no_pulse()
            .ssoe()
            .disabled()
            .txdmaen()
            .disabled()
            .rxdmaen()
            .disabled()
            .txeie()
            .masked()
            .rxneie()
            .masked()
            .errie()
            .masked()
            .ldma_tx()
            .even()
            .ldma_rx()
            .even()
    });
}

fn write_cr2_16bit<SPI: sealed::Instance>(spi: &SPI, size: DataSize16) {
    // TODO(https://github.com/stm32-rs/stm32-rs/pull/1323): See `write_cr2_8bit` note on `CR2` reset value.
    spi.cr2().write(|w| {
        w.ds()
            .variant(size.to_ds())
            .frxth()
            .half()
            .frf()
            .motorola()
            .nssp()
            .no_pulse()
            .ssoe()
            .disabled()
            .txdmaen()
            .disabled()
            .rxdmaen()
            .disabled()
            .txeie()
            .masked()
            .rxneie()
            .masked()
            .errie()
            .masked()
            .ldma_tx()
            .even()
            .ldma_rx()
            .even()
    });
}

/// Extension trait for initializing an `SPI` peripheral in Master mode.
pub trait SpiExt: Instance + Sized {
    /// Enables and resets the `SPI` peripheral, configures pins at `Speed::VeryHighSpeed`
    /// (with `SCK` pull matching `CPOL`, RM0444 §35.5.6), and returns an 8-bit [`Spi<Self, u8>`].
    fn constrain<SCK, MISO, MOSI>(
        self,
        sck: SCK,
        miso: MISO,
        mosi: MOSI,
        config: &Config,
        rcc: &mut Rcc,
    ) -> Spi<Self, u8>
    where
        SCK: SckPin<Self>,
        MISO: MisoPin<Self>,
        MOSI: MosiPin<Self>;

    /// Enables and resets the `SPI` peripheral, configures pins at `Speed::VeryHighSpeed`,
    /// and returns a 16-bit [`Spi<Self, u16>`].
    fn constrain_16bit<SCK, MISO, MOSI>(
        self,
        sck: SCK,
        miso: MISO,
        mosi: MOSI,
        config: &Config,
        rcc: &mut Rcc,
    ) -> Spi<Self, u16>
    where
        SCK: SckPin<Self>,
        MISO: MisoPin<Self>,
        MOSI: MosiPin<Self>;
}

impl<SPI: Instance> SpiExt for SPI {
    fn constrain<SCK, MISO, MOSI>(
        self,
        sck: SCK,
        miso: MISO,
        mosi: MOSI,
        config: &Config,
        rcc: &mut Rcc,
    ) -> Spi<Self, u8>
    where
        SCK: SckPin<Self>,
        MISO: MisoPin<Self>,
        MOSI: MosiPin<Self>,
    {
        Spi::init(self, sck, miso, mosi, config, rcc)
    }

    fn constrain_16bit<SCK, MISO, MOSI>(
        self,
        sck: SCK,
        miso: MISO,
        mosi: MOSI,
        config: &Config,
        rcc: &mut Rcc,
    ) -> Spi<Self, u16>
    where
        SCK: SckPin<Self>,
        MISO: MisoPin<Self>,
        MOSI: MosiPin<Self>,
    {
        Spi::init(self, sck, miso, mosi, config, rcc)
    }
}

/// Constrained `SPI` Master peripheral parameterized by frame word type `W` (`u8` or `u16`).
///
/// Software chip-select (`SSM = 1, SSI = 1`) is enabled and `SPE` remains asserted between
/// transfers so `SCK` stays actively driven at its configured `CPOL` idle state.
#[derive(Debug)]
pub struct Spi<SPI, W = u8> {
    spi: SPI,
    pclk: HertzU32,
    dummy: DummyValue,
    _word: PhantomData<W>,
}

impl<SPI: Instance, W: FrameWord> Spi<SPI, W> {
    fn init<SCK, MISO, MOSI>(
        spi: SPI,
        mut sck: SCK,
        mut miso: MISO,
        mut mosi: MOSI,
        config: &Config,
        rcc: &mut Rcc,
    ) -> Self
    where
        SCK: SckPin<SPI>,
        MISO: MisoPin<SPI>,
        MOSI: MosiPin<SPI>,
    {
        let pclk = rcc.pclk();
        let prescaler = match config.clock {
            ClockSpec::Prescaler(br) => br,
            ClockSpec::MaxFreq(max_freq) => select_prescaler(pclk, max_freq),
        };

        // RM0444 §35.5.6: pull SCK toward its configured CPOL idle level.
        let sck_pull = match config.mode.polarity {
            Polarity::IdleLow => Pull::PullDown,
            Polarity::IdleHigh => Pull::PullUp,
        };
        sck.setup(sck_pull);
        miso.setup(config.miso_pull);
        mosi.setup();

        SPI::enable(rcc);
        SPI::reset(rcc);

        spi.disable_i2s_mode();
        W::configure_default_cr2(&spi);

        spi.cr1().write(|w| {
            let w = match config.mode.polarity {
                Polarity::IdleLow => w.cpol().idle_low(),
                Polarity::IdleHigh => w.cpol().idle_high(),
            };
            let w = match config.mode.phase {
                Phase::CaptureOnFirstTransition => w.cpha().first_edge(),
                Phase::CaptureOnSecondTransition => w.cpha().second_edge(),
            };
            let w = match config.bit_order {
                BitOrder::MsbFirst => w.lsbfirst().msbfirst(),
                BitOrder::LsbFirst => w.lsbfirst().lsbfirst(),
            };
            w.bidimode()
                .unidirectional()
                .rxonly()
                .full_duplex()
                .crcen()
                .disabled()
                .ssm()
                .enabled()
                .ssi()
                .slave_not_selected()
                .br()
                .variant(prescaler)
                .mstr()
                .master()
                .spe()
                .enabled()
        });

        Self {
            spi,
            pclk,
            dummy: config.dummy_value,
            _word: PhantomData,
        }
    }

    /// Waits for `TXFIFO` and shift register idle (`FTLVL == 0 && BSY == 0`), drains any
    /// residual frames from `RXFIFO` using `FRXTH`-aligned accesses, and clears any latched
    /// `OVR` condition (RM0444 §35.5.6, §35.5.8).
    fn settle_and_drain(&self) {
        loop {
            let sr = self.spi.status();
            if sr.ftlvl_empty && !sr.bsy {
                break;
            }
        }
        while !self.spi.status().frlvl_empty {
            let _ = W::read_dr(&self.spi);
        }
        // Reading SR after draining DR clears any prior OVR flag (RM0444 §35.5.10).
        let _ = self.spi.status();
    }

    fn check_faults(&self, sr: StatusFlags) -> Result<(), Error> {
        if sr.fre {
            return Err(Error::FrameFormat);
        }
        if sr.modf {
            return Err(Error::ModeFault);
        }
        if sr.ovr {
            while !self.spi.status().frlvl_empty {
                let _ = W::read_dr(&self.spi);
            }
            let _ = self.spi.status();
            return Err(Error::Overrun);
        }
        Ok(())
    }

    /// Updates the `SCK` baud-rate prescaler after draining any in-flight frames.
    pub fn set_prescaler(&mut self, prescaler: Prescaler) {
        self.settle_and_drain();
        self.spi.cr1().modify(|_, w| w.spe().disabled());
        self.spi
            .cr1()
            .modify(|_, w| w.br().variant(prescaler).spe().enabled());
    }

    /// Updates the `SCK` frequency to the fastest prescaler not exceeding `max_freq`.
    pub fn set_frequency(&mut self, max_freq: HertzU32) {
        self.set_prescaler(select_prescaler(self.pclk, max_freq));
    }

    /// Returns the actual `SCK` clock frequency generated from `PCLK` and the active prescaler.
    #[must_use]
    pub fn clock_frequency(&self) -> HertzU32 {
        let div = prescaler_divider(self.spi.cr1().read().br().variant());
        HertzU32::from_raw(self.pclk.to_Hz() / div)
    }

    /// Drains any in-flight activity, disables `SPE`, and releases the raw `SPI` peripheral.
    #[must_use]
    pub fn free(self) -> SPI {
        self.settle_and_drain();
        self.spi.cr1().modify(|_, w| w.spe().disabled());
        self.spi
    }

    /// Starts a 1-channel non-blocking `TX` `DMA` transfer over the entire `buf`.
    ///
    /// When the returned [`TxTransfer`] finishes (`wait` or `try_wait`), `TXFIFO` and `BSY`
    /// settle and `RXFIFO` is drained automatically via [`dma::TxTarget`].
    pub fn write_dma<CH, BUF>(
        self,
        tx_ch: CH,
        buf: BUF,
        config: dma::Config,
    ) -> SpiTxDmaStartResult<SPI, CH, BUF, W>
    where
        CH: DmaChannel,
        BUF: ReadBuffer<W>,
    {
        self.settle_and_drain();
        Transfer::start_tx(tx_ch, self, buf, config)
    }

    /// Starts a 1-channel non-blocking `TX` `DMA` transfer over `range` within `buf`.
    pub fn write_dma_range<CH, BUF>(
        self,
        tx_ch: CH,
        buf: BUF,
        range: Range<usize>,
        config: dma::Config,
    ) -> SpiTxDmaStartResult<SPI, CH, BUF, W>
    where
        CH: DmaChannel,
        BUF: ReadBuffer<W>,
    {
        self.settle_and_drain();
        Transfer::start_tx_range(tx_ch, self, buf, range, config)
    }

    /// Starts a 2-channel non-blocking Master `RX` `DMA` transfer over the entire `buf`.
    ///
    /// Clocks `buf` by transmitting dummy words (`MINC = 0` from `.rodata`, zero SRAM cost) on
    /// `tx_ch` while receiving into `buf` on `rx_ch` with `rx_priority > tx_priority` so `TX`
    /// never outruns `RX`. `TCIE`/`HTIE` are routed exclusively to `rx_ch`.
    ///
    /// Pair `tx_ch` and `rx_ch` on the same `DMA` controller (`DMA1`, or `DMA2` on `stm32g0b1`)
    /// so `DMA_CCRx.PL` priority arbitration enforces `RX > TX` (RM0444 §10.4.4).
    ///
    /// Returns [`dma::Error::InvalidLength`] without modifying hardware if `buf`'s length is `0`
    /// or exceeds `65535`.
    pub fn read_dma<TXCH, RXCH, BUF>(
        self,
        tx_ch: TXCH,
        rx_ch: RXCH,
        buf: BUF,
        config: dma::Config,
    ) -> SpiRxDmaStartResult<SPI, TXCH, RXCH, BUF, W>
    where
        TXCH: DmaChannel,
        RXCH: DmaChannel,
        BUF: WriteBuffer<W>,
    {
        SpiRxDma::start(self, tx_ch, rx_ch, buf, None, false, config)
    }

    /// Starts a 2-channel non-blocking Master `RX` `DMA` transfer into `range` within `buf`.
    ///
    /// Pair `tx_ch` and `rx_ch` on the same `DMA` controller (`DMA1`, or `DMA2` on `stm32g0b1`)
    /// so `DMA_CCRx.PL` priority arbitration enforces `RX > TX` (RM0444 §10.4.4).
    ///
    /// Returns [`dma::Error::OutOfBounds`] if `range` exceeds `buf`'s length or
    /// `range.start > range.end`, or [`dma::Error::InvalidLength`] if `range.len()` is `0` or
    /// exceeds `65535`, without modifying hardware.
    pub fn read_dma_range<TXCH, RXCH, BUF>(
        self,
        tx_ch: TXCH,
        rx_ch: RXCH,
        buf: BUF,
        range: Range<usize>,
        config: dma::Config,
    ) -> SpiRxDmaStartResult<SPI, TXCH, RXCH, BUF, W>
    where
        TXCH: DmaChannel,
        RXCH: DmaChannel,
        BUF: WriteBuffer<W>,
    {
        SpiRxDma::start(self, tx_ch, rx_ch, buf, Some(range), false, config)
    }

    /// Starts a 2-channel non-blocking in-place full-duplex `DMA` transfer over `buf`.
    ///
    /// Hardware reads `buf[i]` on `tx_ch` before shifting frame `i` onto `SCK`, so `rx_ch`
    /// overwrites `buf[i]` strictly after `tx_ch` has fetched it.
    ///
    /// Pair `tx_ch` and `rx_ch` on the same `DMA` controller (`DMA1`, or `DMA2` on `stm32g0b1`)
    /// so `DMA_CCRx.PL` priority arbitration enforces `RX > TX` (RM0444 §10.4.4).
    ///
    /// Returns [`dma::Error::InvalidLength`] without modifying hardware if `buf`'s length is `0`
    /// or exceeds `65535`.
    pub fn transfer_in_place_dma<TXCH, RXCH, BUF>(
        self,
        tx_ch: TXCH,
        rx_ch: RXCH,
        buf: BUF,
        config: dma::Config,
    ) -> SpiRxDmaStartResult<SPI, TXCH, RXCH, BUF, W>
    where
        TXCH: DmaChannel,
        RXCH: DmaChannel,
        BUF: WriteBuffer<W>,
    {
        SpiRxDma::start(self, tx_ch, rx_ch, buf, None, true, config)
    }

    /// Starts a 2-channel non-blocking full-duplex `DMA` transfer from `tx_buf` into `rx_buf`.
    ///
    /// Returns [`dma::Error::LengthMismatch`] if `tx_buf` and `rx_buf` have different element
    /// counts, or [`dma::Error::InvalidLength`] if the length is `0` or exceeds `65535`, without
    /// modifying hardware.
    ///
    /// Pair `tx_ch` and `rx_ch` on the same `DMA` controller (`DMA1`, or `DMA2` on `stm32g0b1`)
    /// so `DMA_CCRx.PL` priority arbitration enforces `RX > TX` (RM0444 §10.4.4).
    pub fn transfer_dma<TXCH, RXCH, TXBUF, RXBUF>(
        self,
        tx_ch: TXCH,
        rx_ch: RXCH,
        tx_buf: TXBUF,
        rx_buf: RXBUF,
        config: dma::Config,
    ) -> SpiFullDuplexDmaStartResult<SPI, TXCH, RXCH, TXBUF, RXBUF, W>
    where
        TXCH: DmaChannel,
        RXCH: DmaChannel,
        TXBUF: ReadBuffer<W>,
        RXBUF: WriteBuffer<W>,
    {
        SpiFullDuplexDma::start(self, tx_ch, rx_ch, tx_buf, rx_buf, None, config)
    }

    /// Starts a 2-channel non-blocking full-duplex `DMA` transfer over `range` of `tx_buf` and `rx_buf`.
    ///
    /// `range` indexes both `tx_buf` and `rx_buf`, allowing distinct total buffer lengths as long
    /// as `range` fits inside both.
    ///
    /// Pair `tx_ch` and `rx_ch` on the same `DMA` controller (`DMA1`, or `DMA2` on `stm32g0b1`)
    /// so `DMA_CCRx.PL` priority arbitration enforces `RX > TX` (RM0444 §10.4.4).
    ///
    /// Returns [`dma::Error::OutOfBounds`] if `range` exceeds either buffer or
    /// `range.start > range.end`, or [`dma::Error::InvalidLength`] if `range.len()` is `0` or
    /// exceeds `65535`, without modifying hardware.
    pub fn transfer_dma_range<TXCH, RXCH, TXBUF, RXBUF>(
        self,
        tx_ch: TXCH,
        rx_ch: RXCH,
        tx_buf: TXBUF,
        rx_buf: RXBUF,
        range: Range<usize>,
        config: dma::Config,
    ) -> SpiFullDuplexDmaStartResult<SPI, TXCH, RXCH, TXBUF, RXBUF, W>
    where
        TXCH: DmaChannel,
        RXCH: DmaChannel,
        TXBUF: ReadBuffer<W>,
        RXBUF: WriteBuffer<W>,
    {
        SpiFullDuplexDma::start(self, tx_ch, rx_ch, tx_buf, rx_buf, Some(range), config)
    }
}

impl<SPI: Instance> Spi<SPI, u8> {
    /// Builder configuring a sub-byte (`4..=8`-bit) frame width (`FRXTH = Quarter`).
    #[must_use]
    pub fn with_data_size_8(mut self, size: DataSize8) -> Self {
        self.set_data_size_8(size);
        self
    }

    /// Reconfigures the `4..=8`-bit frame width (`SPI_CR2.DS`, keeping `FRXTH = Quarter`).
    pub fn set_data_size_8(&mut self, size: DataSize8) {
        self.settle_and_drain();
        self.spi.cr1().modify(|_, w| w.spe().disabled());
        write_cr2_8bit(&self.spi, size);
        self.spi.cr1().modify(|_, w| w.spe().enabled());
    }

    /// Switches this driver to 16-bit half-word frames ([`DataSize16::Bits16`], `FRXTH = Half`).
    #[must_use]
    pub fn into_16bit(self) -> Spi<SPI, u16> {
        self.settle_and_drain();
        self.spi.cr1().modify(|_, w| w.spe().disabled());
        write_cr2_16bit(&self.spi, DataSize16::Bits16);
        self.spi.cr1().modify(|_, w| w.spe().enabled());
        Spi {
            spi: self.spi,
            pclk: self.pclk,
            dummy: self.dummy,
            _word: PhantomData,
        }
    }
}

impl<SPI: Instance> Spi<SPI, u16> {
    /// Builder configuring a `9..=16`-bit frame width (`FRXTH = Half`).
    #[must_use]
    pub fn with_data_size_16(mut self, size: DataSize16) -> Self {
        self.set_data_size_16(size);
        self
    }

    /// Reconfigures the `9..=16`-bit frame width (`SPI_CR2.DS`, keeping `FRXTH = Half`).
    pub fn set_data_size_16(&mut self, size: DataSize16) {
        self.settle_and_drain();
        self.spi.cr1().modify(|_, w| w.spe().disabled());
        write_cr2_16bit(&self.spi, size);
        self.spi.cr1().modify(|_, w| w.spe().enabled());
    }

    /// Switches this driver back to 8-bit byte frames ([`DataSize8::Bits8`], `FRXTH = Quarter`).
    #[must_use]
    pub fn into_8bit(self) -> Spi<SPI, u8> {
        self.settle_and_drain();
        self.spi.cr1().modify(|_, w| w.spe().disabled());
        write_cr2_8bit(&self.spi, DataSize8::Bits8);
        self.spi.cr1().modify(|_, w| w.spe().enabled());
        Spi {
            spi: self.spi,
            pclk: self.pclk,
            dummy: self.dummy,
            _word: PhantomData,
        }
    }
}

impl<SPI: Instance, W: FrameWord> embedded_hal::spi::ErrorType for Spi<SPI, W> {
    type Error = Error;
}

impl<SPI: Instance, W: FrameWord> embedded_hal::spi::SpiBus<W> for Spi<SPI, W> {
    fn read(&mut self, words: &mut [W]) -> Result<(), Self::Error> {
        if words.is_empty() {
            return Ok(());
        }
        self.settle_and_drain();
        let dummy = W::dummy_word(self.dummy);
        let total = words.len();
        let mut tx_idx = 0usize;
        let mut rx_idx = 0usize;

        while rx_idx < total {
            let sr = self.spi.status();
            self.check_faults(sr)?;
            if tx_idx < total && (tx_idx - rx_idx) < W::MAX_IN_FLIGHT && sr.txe {
                W::write_dr(&self.spi, dummy);
                tx_idx += 1;
            }
            if rx_idx < tx_idx && sr.rxne {
                words[rx_idx] = W::read_dr(&self.spi);
                rx_idx += 1;
            }
        }
        self.settle_and_drain();
        Ok(())
    }

    fn write(&mut self, words: &[W]) -> Result<(), Self::Error> {
        if words.is_empty() {
            return Ok(());
        }
        self.settle_and_drain();
        let total = words.len();
        let mut tx_idx = 0usize;
        let mut rx_idx = 0usize;

        while rx_idx < total {
            let sr = self.spi.status();
            self.check_faults(sr)?;
            if tx_idx < total && (tx_idx - rx_idx) < W::MAX_IN_FLIGHT && sr.txe {
                W::write_dr(&self.spi, words[tx_idx]);
                tx_idx += 1;
            }
            if rx_idx < tx_idx && sr.rxne {
                let _ = W::read_dr(&self.spi);
                rx_idx += 1;
            }
        }
        self.settle_and_drain();
        Ok(())
    }

    fn transfer(&mut self, read: &mut [W], write: &[W]) -> Result<(), Self::Error> {
        let total = read.len().max(write.len());
        if total == 0 {
            return Ok(());
        }
        self.settle_and_drain();
        let dummy = W::dummy_word(self.dummy);
        let mut tx_idx = 0usize;
        let mut rx_idx = 0usize;

        while rx_idx < total {
            let sr = self.spi.status();
            self.check_faults(sr)?;
            if tx_idx < total && (tx_idx - rx_idx) < W::MAX_IN_FLIGHT && sr.txe {
                let word = write.get(tx_idx).copied().unwrap_or(dummy);
                W::write_dr(&self.spi, word);
                tx_idx += 1;
            }
            if rx_idx < tx_idx && sr.rxne {
                let incoming = W::read_dr(&self.spi);
                if let Some(slot) = read.get_mut(rx_idx) {
                    *slot = incoming;
                }
                rx_idx += 1;
            }
        }
        self.settle_and_drain();
        Ok(())
    }

    fn transfer_in_place(&mut self, words: &mut [W]) -> Result<(), Self::Error> {
        if words.is_empty() {
            return Ok(());
        }
        self.settle_and_drain();
        let total = words.len();
        let mut tx_idx = 0usize;
        let mut rx_idx = 0usize;

        while rx_idx < total {
            let sr = self.spi.status();
            self.check_faults(sr)?;
            if tx_idx < total && (tx_idx - rx_idx) < W::MAX_IN_FLIGHT && sr.txe {
                W::write_dr(&self.spi, words[tx_idx]);
                tx_idx += 1;
            }
            if rx_idx < tx_idx && sr.rxne {
                words[rx_idx] = W::read_dr(&self.spi);
                rx_idx += 1;
            }
        }
        self.settle_and_drain();
        Ok(())
    }

    fn flush(&mut self) -> Result<(), Self::Error> {
        self.settle_and_drain();
        Ok(())
    }
}

impl<SPI: Instance, W: FrameWord> transfer_sealed::TxTarget<W> for Spi<SPI, W> {
    const REQUEST: Request = SPI::TX_REQUEST;

    fn peripheral_address(&self) -> u32 {
        W::dr_address(&self.spi)
    }

    fn enable_tx_dma(&mut self) {
        self.spi.cr2().modify(|_, w| w.txdmaen().enabled());
    }

    fn disable_tx_dma(&mut self) {
        self.spi.cr2().modify(|_, w| w.txdmaen().disabled());
        // Read back CR2 so the APB write lands before any subsequent DMA channel inspection.
        let _ = self.spi.cr2().read();
        data_sync_barrier();
    }

    fn quiesce_tx_dma(&self) {
        // Additional APB reads scale with PPRE and yield Round-Robin APB bridge turns so any
        // already-granted AHB->APB beat finishes writing SPI_DR before CNDTR is inspected.
        for _ in 0..3 {
            let _ = self.spi.cr2().read();
        }
        data_sync_barrier();
    }

    fn wait_tx_idle(&self) {
        self.settle_and_drain();
    }
}

#[inline(always)]
fn data_sync_barrier() {
    #[cfg(target_arch = "arm")]
    cortex_m::asm::dsb();
    #[cfg(not(target_arch = "arm"))]
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

impl<SPI: Instance, W: FrameWord> dma::TxTarget<W> for Spi<SPI, W> {}

/// Derives `(rx_priority, tx_priority)` with strict `rx_priority > tx_priority` so STM32G0's
/// lower-channel-index tie-breaker can never let dummy/outbound `TX` starve `RX` and trigger `OVR`.
#[must_use]
const fn split_rx_tx_priorities(requested: Priority) -> (Priority, Priority) {
    match requested {
        Priority::VeryHigh => (Priority::VeryHigh, Priority::High),
        Priority::High => (Priority::High, Priority::Medium),
        Priority::Medium | Priority::Low => (Priority::Medium, Priority::Low),
    }
}

fn split_rx_tx_configs(config: dma::Config) -> (dma::Config, dma::Config) {
    let (rx_prio, tx_prio) = split_rx_tx_priorities(config.get_priority());
    let rx_cfg = config.priority(rx_prio);
    // Route TCIE/HTIE only to RX so shared DMA ISRs wake when the last received item lands in RAM.
    let tx_cfg = dma::Config::new()
        .priority(tx_prio)
        .transfer_complete_interrupt(false)
        .half_transfer_interrupt(false)
        .transfer_error_interrupt(config.is_transfer_error_interrupt_enabled());
    (rx_cfg, tx_cfg)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DuplexPoll {
    Running,
    Completed,
    Fault(dma::Error),
}

/// Evaluates 2-channel `SPI` `DMA` status without racing an in-flight final `RX` beat.
fn poll_duplex_state<SPI: sealed::Instance, TXCH: DmaChannel, RXCH: DmaChannel>(
    spi: &SPI,
    tx_ch: &TXCH,
    rx_ch: &RXCH,
) -> DuplexPoll {
    // Read remaining counts before flags/enabled so a late bus error on the final beat is never
    // misreported as a clean completion.
    let rx_rem = rx_ch.remaining();
    let tx_rem = tx_ch.remaining();
    let rx_flags = rx_ch.flags();
    let tx_flags = tx_ch.flags();
    let rx_en = rx_ch.is_enabled();
    let tx_en = tx_ch.is_enabled();

    if rx_flags.teif || tx_flags.teif || !rx_en || !tx_en {
        return DuplexPoll::Fault(dma::Error::Transfer);
    }

    let rx_done = rx_flags.tcif || rx_rem == 0;
    let tx_done = tx_flags.tcif || tx_rem == 0;
    if rx_done && tx_done {
        return DuplexPoll::Completed;
    }

    let sr = spi.status();
    if sr.ovr {
        return DuplexPoll::Fault(dma::Error::Overrun);
    }

    // Detect stalled RX after TX finished and the peripheral shift register + RXFIFO are both
    // completely idle. Snapshot SPI_SR *before* re-reading RX CNDTR (and confirm twice) so an
    // RX beat draining the final byte from RXFIFO into SRAM never false-triggers Overrun.
    if tx_done && sr.ftlvl_empty && !sr.bsy && sr.frlvl_empty {
        let rx_after1 = rx_ch.remaining();
        let rx_tcif1 = rx_ch.flags().tcif;
        if !rx_tcif1 && rx_after1 > 0 {
            let sr2 = spi.status();
            let rx_after2 = rx_ch.remaining();
            let rx_tcif2 = rx_ch.flags().tcif;
            if sr2.ftlvl_empty && !sr2.bsy && sr2.frlvl_empty && !rx_tcif2 && rx_after2 > 0 {
                return DuplexPoll::Fault(dma::Error::Overrun);
            }
        }
    }

    DuplexPoll::Running
}

fn teardown_duplex_hw<SPI: Instance, TXCH: DmaChannel, RXCH: DmaChannel, W: FrameWord>(
    spi: &Spi<SPI, W>,
    tx_ch: &mut TXCH,
    rx_ch: &mut RXCH,
) {
    // RM0444 §10.4.5 / §35.5.9: disable peripheral DMA request generation before halting channels.
    spi.spi
        .cr2()
        .modify(|_, w| w.txdmaen().disabled().rxdmaen().disabled());
    let _ = spi.spi.cr2().read();
    tx_ch.disable_and_clear();
    rx_ch.disable_and_clear();
    spi.settle_and_drain();
}

/// Active 1-channel `SPI` `TX` `DMA` transfer handle.
pub type SpiTxDma<SPI, CH, BUF, W = u8> = TxTransfer<CH, Spi<SPI, W>, BUF, W>;

/// Result returned when starting a 1-channel [`Spi::write_dma`] or [`Spi::write_dma_range`] transfer.
pub type SpiTxDmaStartResult<SPI, CH, BUF, W = u8> =
    Result<SpiTxDma<SPI, CH, BUF, W>, TransferError<CH, Spi<SPI, W>, BUF>>;

/// Owned resources returned when a [`SpiRxDma`] transfer completes.
pub type SpiRxDmaParts<SPI, TXCH, RXCH, BUF, W> = (Spi<SPI, W>, TXCH, RXCH, BUF);

/// Result returned when starting a [`SpiRxDma`] transfer.
pub type SpiRxDmaStartResult<SPI, TXCH, RXCH, BUF, W = u8> =
    Result<SpiRxDma<SPI, TXCH, RXCH, BUF, W>, SpiRxDmaError<SPI, TXCH, RXCH, BUF, W>>;

/// Result returned when completing a [`SpiRxDma`] transfer.
pub type SpiRxDmaResult<SPI, TXCH, RXCH, BUF, W = u8> =
    Result<SpiRxDmaParts<SPI, TXCH, RXCH, BUF, W>, SpiRxDmaError<SPI, TXCH, RXCH, BUF, W>>;

/// Error returned when starting or completing a [`SpiRxDma`] transfer, returning all owned resources.
pub struct SpiRxDmaError<SPI, TXCH, RXCH, BUF, W = u8> {
    pub error: dma::Error,
    pub spi: Spi<SPI, W>,
    pub tx_ch: TXCH,
    pub rx_ch: RXCH,
    pub buf: BUF,
}

impl<SPI, TXCH, RXCH, BUF, W> SpiRxDmaError<SPI, TXCH, RXCH, BUF, W> {
    /// Consumes this error and returns `(error, spi, tx_ch, rx_ch, buf)`.
    #[must_use]
    pub fn into_parts(self) -> (dma::Error, Spi<SPI, W>, TXCH, RXCH, BUF) {
        (self.error, self.spi, self.tx_ch, self.rx_ch, self.buf)
    }
}

impl<SPI, TXCH, RXCH, BUF, W> core::fmt::Debug for SpiRxDmaError<SPI, TXCH, RXCH, BUF, W> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SpiRxDmaError")
            .field("error", &self.error)
            .finish_non_exhaustive()
    }
}

impl<SPI, TXCH, RXCH, BUF, W> core::fmt::Display for SpiRxDmaError<SPI, TXCH, RXCH, BUF, W> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Display::fmt(&self.error, f)
    }
}

impl<SPI, TXCH, RXCH, BUF, W> core::error::Error for SpiRxDmaError<SPI, TXCH, RXCH, BUF, W> {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        Some(&self.error)
    }
}

struct SpiRxDmaInner<SPI, TXCH, RXCH, BUF, W> {
    spi: Spi<SPI, W>,
    tx_ch: TXCH,
    rx_ch: RXCH,
    buf: BUF,
}

/// Active 2-channel non-blocking `SPI` Master `RX` (or in-place full-duplex) `DMA` transfer.
///
/// Dropping this handle disables `TXDMAEN`/`RXDMAEN`, halts both `DMA` channels, and drains
/// the `SPI` FIFOs so hardware never accesses `buf` after teardown.
#[must_use = "dropping a SpiRxDma aborts the active SPI DMA transfer"]
pub struct SpiRxDma<SPI: Instance, TXCH: DmaChannel, RXCH: DmaChannel, BUF, W: FrameWord = u8> {
    inner: Option<SpiRxDmaInner<SPI, TXCH, RXCH, BUF, W>>,
}

impl<SPI: Instance, TXCH: DmaChannel, RXCH: DmaChannel, BUF, W: FrameWord> core::fmt::Debug
    for SpiRxDma<SPI, TXCH, RXCH, BUF, W>
{
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SpiRxDma")
            .field("active", &self.inner.is_some())
            .finish_non_exhaustive()
    }
}

impl<SPI: Instance, TXCH: DmaChannel, RXCH: DmaChannel, BUF, W: FrameWord> Drop
    for SpiRxDma<SPI, TXCH, RXCH, BUF, W>
{
    fn drop(&mut self) {
        if let Some(mut inner) = self.inner.take() {
            teardown_duplex_hw(&inner.spi, &mut inner.tx_ch, &mut inner.rx_ch);
        }
    }
}

impl<SPI: Instance, TXCH: DmaChannel, RXCH: DmaChannel, BUF: WriteBuffer<W>, W: FrameWord>
    SpiRxDma<SPI, TXCH, RXCH, BUF, W>
{
    #[allow(unsafe_code)]
    fn start(
        spi: Spi<SPI, W>,
        mut tx_ch: TXCH,
        mut rx_ch: RXCH,
        mut buf: BUF,
        range: Option<Range<usize>>,
        in_place_tx: bool,
        config: dma::Config,
    ) -> Result<Self, SpiRxDmaError<SPI, TXCH, RXCH, BUF, W>> {
        // SAFETY: `buf` is owned by `SpiRxDma` until both channels halt.
        let (ptr, len) = unsafe { buf.write_buffer() };
        let range = range.unwrap_or(0..len);
        let (offset, count) = match validate_transfer_range(len, range) {
            Ok(ok) => ok,
            Err(error) => {
                return Err(SpiRxDmaError {
                    error,
                    spi,
                    tx_ch,
                    rx_ch,
                    buf,
                });
            }
        };
        // SAFETY: `offset + count <= len`, staying within `buf` with `W` alignment preserved.
        let rx_ptr = unsafe { ptr.add(offset) };
        let (tx_addr, tx_minc) = if in_place_tx {
            (dma_addr(rx_ptr.cast_const()), true)
        } else {
            (dma_addr(W::dummy_static_ptr(spi.dummy)), false)
        };

        let (rx_cfg, tx_cfg) = split_rx_tx_configs(config);
        let dr_addr = W::dr_address(&spi.spi);

        spi.settle_and_drain();

        let rx_raw = RawTransfer {
            request: SPI::RX_REQUEST,
            direction: Direction::PeripheralToMemory,
            peripheral_addr: dr_addr,
            memory_addr: dma_addr(rx_ptr),
            count,
            word_size: W::SIZE,
            peripheral_inc: false,
            memory_inc: true,
            circular: false,
            config: rx_cfg,
        };
        let tx_raw = RawTransfer {
            request: SPI::TX_REQUEST,
            direction: Direction::MemoryToPeripheral,
            peripheral_addr: dr_addr,
            memory_addr: tx_addr,
            count,
            word_size: W::SIZE,
            peripheral_inc: false,
            memory_inc: tx_minc,
            circular: false,
            config: tx_cfg,
        };

        // Arm RX channel and RXDMAEN before TX so the first received frame is never missed.
        // SAFETY: `rx_ptr` and `tx_addr` remain valid for `count` elements of `W` until teardown.
        unsafe { rx_ch.configure_and_enable(&rx_raw) };
        spi.spi.cr2().modify(|_, w| w.rxdmaen().enabled());
        unsafe { tx_ch.configure_and_enable(&tx_raw) };
        spi.spi.cr2().modify(|_, w| w.txdmaen().enabled());

        Ok(Self {
            inner: Some(SpiRxDmaInner {
                spi,
                tx_ch,
                rx_ch,
                buf,
            }),
        })
    }

    #[cfg(test)]
    #[allow(unsafe_code)]
    pub(crate) unsafe fn buf_mut_for_test(&mut self) -> (*mut W, usize) {
        unsafe { self.inner_mut().buf.write_buffer() }
    }
}

impl<SPI: Instance, TXCH: DmaChannel, RXCH: DmaChannel, BUF, W: FrameWord>
    SpiRxDma<SPI, TXCH, RXCH, BUF, W>
{
    fn inner(&self) -> &SpiRxDmaInner<SPI, TXCH, RXCH, BUF, W> {
        self.inner.as_ref().expect("transfer already consumed")
    }

    fn inner_mut(&mut self) -> &mut SpiRxDmaInner<SPI, TXCH, RXCH, BUF, W> {
        self.inner.as_mut().expect("transfer already consumed")
    }

    /// Reports whether both `TX` and `RX` channels completed without error.
    #[must_use]
    pub fn is_complete(&self) -> bool {
        let inner = self.inner();
        matches!(
            poll_duplex_state(&inner.spi.spi, &inner.tx_ch, &inner.rx_ch),
            DuplexPoll::Completed
        )
    }

    /// Reports whether a `DMA` bus error or `SPI` `RX` overrun / stall occurred.
    #[must_use]
    pub fn has_error(&self) -> bool {
        let inner = self.inner();
        matches!(
            poll_duplex_state(&inner.spi.spi, &inner.tx_ch, &inner.rx_ch),
            DuplexPoll::Fault(_)
        )
    }

    /// Returns the remaining item count on the `RX` channel (`DMA_CNDTRx`).
    #[must_use]
    pub fn remaining(&self) -> u16 {
        self.inner().rx_ch.remaining()
    }

    /// Reports whether `event` is pending on `rx_ch` (or `TransferError` on either channel).
    #[must_use]
    pub fn is_pending(&self, event: dma::Event) -> bool {
        let inner = self.inner();
        match event {
            dma::Event::TransferError => {
                inner.rx_ch.is_pending(event) || inner.tx_ch.is_pending(event)
            }
            dma::Event::HalfTransfer | dma::Event::TransferComplete => {
                inner.rx_ch.is_pending(event)
            }
        }
    }

    /// Clears `event` on `rx_ch` (and on `tx_ch` for `TransferError`).
    pub fn unpend(&mut self, event: dma::Event) {
        let inner = self.inner_mut();
        inner.rx_ch.unpend(event);
        if event == dma::Event::TransferError {
            inner.tx_ch.unpend(event);
        }
    }

    /// Polls transfer completion without blocking.
    ///
    /// Returns `Err(self)` while still in flight, or tears down `SPI` `DMA` and returns
    /// `Ok(Ok(parts))` on completion or `Ok(Err(err))` on bus error / `OVR` overrun.
    pub fn try_wait(mut self) -> Result<SpiRxDmaResult<SPI, TXCH, RXCH, BUF, W>, Self> {
        let state = {
            let inner = self.inner();
            poll_duplex_state(&inner.spi.spi, &inner.tx_ch, &inner.rx_ch)
        };
        match state {
            DuplexPoll::Running => Err(self),
            DuplexPoll::Completed => {
                let mut inner = self.inner.take().expect("transfer already consumed");
                teardown_duplex_hw(&inner.spi, &mut inner.tx_ch, &mut inner.rx_ch);
                Ok(Ok((inner.spi, inner.tx_ch, inner.rx_ch, inner.buf)))
            }
            DuplexPoll::Fault(error) => {
                let mut inner = self.inner.take().expect("transfer already consumed");
                teardown_duplex_hw(&inner.spi, &mut inner.tx_ch, &mut inner.rx_ch);
                Ok(Err(SpiRxDmaError {
                    error,
                    spi: inner.spi,
                    tx_ch: inner.tx_ch,
                    rx_ch: inner.rx_ch,
                    buf: inner.buf,
                }))
            }
        }
    }

    /// Blocks until the transfer completes or faults, tearing down `DMA` and returning all resources.
    ///
    /// Do not move an in-flight transfer with `TCIE`/`TEIE` and its NVIC IRQ enabled out of
    /// reach of its ISR before completion: STM32G0 forbids clearing `DMA_CCRx` interrupt-enable
    /// bits while `EN = 1` (RM0444 §10.6.3), so an unserviced IRQ preempts thread mode
    /// continuously.
    pub fn wait(mut self) -> SpiRxDmaResult<SPI, TXCH, RXCH, BUF, W> {
        loop {
            match self.try_wait() {
                Ok(res) => return res,
                Err(still_running) => self = still_running,
            }
        }
    }

    /// Aborts the transfer immediately, returning all owned resources and the approximate
    /// unread `RX` item count (`DMA_CNDTRx`) captured after both channels stop.
    ///
    /// Per RM0444 §10.4.5, `DMA_CNDTRx` after an abort may not exactly reflect the remaining
    /// transfers against `buf` if an `RX` beat was mid-flight when `CCR.EN` cleared.
    pub fn stop(mut self) -> (Spi<SPI, W>, TXCH, RXCH, BUF, u16) {
        let mut inner = self.inner.take().expect("transfer already consumed");
        teardown_duplex_hw(&inner.spi, &mut inner.tx_ch, &mut inner.rx_ch);
        let rem = inner.rx_ch.remaining();
        (inner.spi, inner.tx_ch, inner.rx_ch, inner.buf, rem)
    }

    #[cfg(test)]
    pub(crate) fn complete_for_test(&mut self) {
        let inner = self.inner_mut();
        inner.tx_ch.sim_set_state(0, false, true);
        inner.rx_ch.sim_set_state(0, false, true);
    }
}

/// Owned resources returned when a [`SpiFullDuplexDma`] transfer completes.
pub type SpiFullDuplexDmaParts<SPI, TXCH, RXCH, TXBUF, RXBUF, W> =
    (Spi<SPI, W>, TXCH, RXCH, TXBUF, RXBUF);

/// Result returned when starting a [`SpiFullDuplexDma`] transfer.
pub type SpiFullDuplexDmaStartResult<SPI, TXCH, RXCH, TXBUF, RXBUF, W = u8> = Result<
    SpiFullDuplexDma<SPI, TXCH, RXCH, TXBUF, RXBUF, W>,
    SpiFullDuplexDmaError<SPI, TXCH, RXCH, TXBUF, RXBUF, W>,
>;

/// Result returned when completing a [`SpiFullDuplexDma`] transfer.
pub type SpiFullDuplexDmaResult<SPI, TXCH, RXCH, TXBUF, RXBUF, W = u8> = Result<
    SpiFullDuplexDmaParts<SPI, TXCH, RXCH, TXBUF, RXBUF, W>,
    SpiFullDuplexDmaError<SPI, TXCH, RXCH, TXBUF, RXBUF, W>,
>;

/// Error returned when starting or completing a [`SpiFullDuplexDma`] transfer.
pub struct SpiFullDuplexDmaError<SPI, TXCH, RXCH, TXBUF, RXBUF, W = u8> {
    pub error: dma::Error,
    pub spi: Spi<SPI, W>,
    pub tx_ch: TXCH,
    pub rx_ch: RXCH,
    pub tx_buf: TXBUF,
    pub rx_buf: RXBUF,
}

impl<SPI, TXCH, RXCH, TXBUF, RXBUF, W> SpiFullDuplexDmaError<SPI, TXCH, RXCH, TXBUF, RXBUF, W> {
    /// Consumes this error and returns `(error, spi, tx_ch, rx_ch, tx_buf, rx_buf)`.
    #[must_use]
    pub fn into_parts(self) -> (dma::Error, Spi<SPI, W>, TXCH, RXCH, TXBUF, RXBUF) {
        (
            self.error,
            self.spi,
            self.tx_ch,
            self.rx_ch,
            self.tx_buf,
            self.rx_buf,
        )
    }
}

impl<SPI, TXCH, RXCH, TXBUF, RXBUF, W> core::fmt::Debug
    for SpiFullDuplexDmaError<SPI, TXCH, RXCH, TXBUF, RXBUF, W>
{
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SpiFullDuplexDmaError")
            .field("error", &self.error)
            .finish_non_exhaustive()
    }
}

impl<SPI, TXCH, RXCH, TXBUF, RXBUF, W> core::fmt::Display
    for SpiFullDuplexDmaError<SPI, TXCH, RXCH, TXBUF, RXBUF, W>
{
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Display::fmt(&self.error, f)
    }
}

impl<SPI, TXCH, RXCH, TXBUF, RXBUF, W> core::error::Error
    for SpiFullDuplexDmaError<SPI, TXCH, RXCH, TXBUF, RXBUF, W>
{
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        Some(&self.error)
    }
}

struct SpiFullDuplexDmaInner<SPI, TXCH, RXCH, TXBUF, RXBUF, W> {
    spi: Spi<SPI, W>,
    tx_ch: TXCH,
    rx_ch: RXCH,
    tx_buf: TXBUF,
    rx_buf: RXBUF,
}

/// Active 2-channel non-blocking `SPI` Master full-duplex `DMA` transfer with distinct `TX` and `RX` buffers.
#[must_use = "dropping a SpiFullDuplexDma aborts the active SPI DMA transfer"]
pub struct SpiFullDuplexDma<
    SPI: Instance,
    TXCH: DmaChannel,
    RXCH: DmaChannel,
    TXBUF,
    RXBUF,
    W: FrameWord = u8,
> {
    inner: Option<SpiFullDuplexDmaInner<SPI, TXCH, RXCH, TXBUF, RXBUF, W>>,
}

impl<SPI: Instance, TXCH: DmaChannel, RXCH: DmaChannel, TXBUF, RXBUF, W: FrameWord> core::fmt::Debug
    for SpiFullDuplexDma<SPI, TXCH, RXCH, TXBUF, RXBUF, W>
{
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SpiFullDuplexDma")
            .field("active", &self.inner.is_some())
            .finish_non_exhaustive()
    }
}

impl<SPI: Instance, TXCH: DmaChannel, RXCH: DmaChannel, TXBUF, RXBUF, W: FrameWord> Drop
    for SpiFullDuplexDma<SPI, TXCH, RXCH, TXBUF, RXBUF, W>
{
    fn drop(&mut self) {
        if let Some(mut inner) = self.inner.take() {
            teardown_duplex_hw(&inner.spi, &mut inner.tx_ch, &mut inner.rx_ch);
        }
    }
}

impl<
    SPI: Instance,
    TXCH: DmaChannel,
    RXCH: DmaChannel,
    TXBUF: ReadBuffer<W>,
    RXBUF: WriteBuffer<W>,
    W: FrameWord,
> SpiFullDuplexDma<SPI, TXCH, RXCH, TXBUF, RXBUF, W>
{
    #[allow(unsafe_code)]
    fn start(
        spi: Spi<SPI, W>,
        mut tx_ch: TXCH,
        mut rx_ch: RXCH,
        tx_buf: TXBUF,
        mut rx_buf: RXBUF,
        range: Option<Range<usize>>,
        config: dma::Config,
    ) -> Result<Self, SpiFullDuplexDmaError<SPI, TXCH, RXCH, TXBUF, RXBUF, W>> {
        // SAFETY: `tx_buf` and `rx_buf` are owned by `SpiFullDuplexDma` until both channels halt.
        let (tx_base, tx_len) = unsafe { tx_buf.read_buffer() };
        let (rx_base, rx_len) = unsafe { rx_buf.write_buffer() };

        let (offset, count) = match range {
            Some(r) => {
                if r.start > r.end || r.end > tx_len || r.end > rx_len {
                    return Err(SpiFullDuplexDmaError {
                        error: dma::Error::OutOfBounds,
                        spi,
                        tx_ch,
                        rx_ch,
                        tx_buf,
                        rx_buf,
                    });
                }
                match validate_transfer_range(tx_len, r) {
                    Ok(ok) => ok,
                    Err(error) => {
                        return Err(SpiFullDuplexDmaError {
                            error,
                            spi,
                            tx_ch,
                            rx_ch,
                            tx_buf,
                            rx_buf,
                        });
                    }
                }
            }
            None => {
                if tx_len != rx_len {
                    return Err(SpiFullDuplexDmaError {
                        error: dma::Error::LengthMismatch,
                        spi,
                        tx_ch,
                        rx_ch,
                        tx_buf,
                        rx_buf,
                    });
                }
                match validate_transfer_range(tx_len, 0..tx_len) {
                    Ok(ok) => ok,
                    Err(error) => {
                        return Err(SpiFullDuplexDmaError {
                            error,
                            spi,
                            tx_ch,
                            rx_ch,
                            tx_buf,
                            rx_buf,
                        });
                    }
                }
            }
        };

        // SAFETY: `offset + count` is verified within both `tx_len` and `rx_len`.
        let tx_ptr = unsafe { tx_base.add(offset) };
        let rx_ptr = unsafe { rx_base.add(offset) };
        let (rx_cfg, tx_cfg) = split_rx_tx_configs(config);
        let dr_addr = W::dr_address(&spi.spi);

        spi.settle_and_drain();

        let rx_raw = RawTransfer {
            request: SPI::RX_REQUEST,
            direction: Direction::PeripheralToMemory,
            peripheral_addr: dr_addr,
            memory_addr: dma_addr(rx_ptr),
            count,
            word_size: W::SIZE,
            peripheral_inc: false,
            memory_inc: true,
            circular: false,
            config: rx_cfg,
        };
        let tx_raw = RawTransfer {
            request: SPI::TX_REQUEST,
            direction: Direction::MemoryToPeripheral,
            peripheral_addr: dr_addr,
            memory_addr: dma_addr(tx_ptr),
            count,
            word_size: W::SIZE,
            peripheral_inc: false,
            memory_inc: true,
            circular: false,
            config: tx_cfg,
        };

        unsafe { rx_ch.configure_and_enable(&rx_raw) };
        spi.spi.cr2().modify(|_, w| w.rxdmaen().enabled());
        unsafe { tx_ch.configure_and_enable(&tx_raw) };
        spi.spi.cr2().modify(|_, w| w.txdmaen().enabled());

        Ok(Self {
            inner: Some(SpiFullDuplexDmaInner {
                spi,
                tx_ch,
                rx_ch,
                tx_buf,
                rx_buf,
            }),
        })
    }
}

impl<SPI: Instance, TXCH: DmaChannel, RXCH: DmaChannel, TXBUF, RXBUF, W: FrameWord>
    SpiFullDuplexDma<SPI, TXCH, RXCH, TXBUF, RXBUF, W>
{
    fn inner(&self) -> &SpiFullDuplexDmaInner<SPI, TXCH, RXCH, TXBUF, RXBUF, W> {
        self.inner.as_ref().expect("transfer already consumed")
    }

    fn inner_mut(&mut self) -> &mut SpiFullDuplexDmaInner<SPI, TXCH, RXCH, TXBUF, RXBUF, W> {
        self.inner.as_mut().expect("transfer already consumed")
    }

    /// Reports whether both `TX` and `RX` channels completed without error.
    #[must_use]
    pub fn is_complete(&self) -> bool {
        let inner = self.inner();
        matches!(
            poll_duplex_state(&inner.spi.spi, &inner.tx_ch, &inner.rx_ch),
            DuplexPoll::Completed
        )
    }

    /// Reports whether a `DMA` bus error or `SPI` `RX` overrun / stall occurred.
    #[must_use]
    pub fn has_error(&self) -> bool {
        let inner = self.inner();
        matches!(
            poll_duplex_state(&inner.spi.spi, &inner.tx_ch, &inner.rx_ch),
            DuplexPoll::Fault(_)
        )
    }

    /// Returns the remaining item count on the `RX` channel (`DMA_CNDTRx`).
    #[must_use]
    pub fn remaining(&self) -> u16 {
        self.inner().rx_ch.remaining()
    }

    /// Reports whether `event` is pending on `rx_ch` (or `TransferError` on either channel).
    #[must_use]
    pub fn is_pending(&self, event: dma::Event) -> bool {
        let inner = self.inner();
        match event {
            dma::Event::TransferError => {
                inner.rx_ch.is_pending(event) || inner.tx_ch.is_pending(event)
            }
            dma::Event::HalfTransfer | dma::Event::TransferComplete => {
                inner.rx_ch.is_pending(event)
            }
        }
    }

    /// Clears `event` on `rx_ch` (and on `tx_ch` for `TransferError`).
    pub fn unpend(&mut self, event: dma::Event) {
        let inner = self.inner_mut();
        inner.rx_ch.unpend(event);
        if event == dma::Event::TransferError {
            inner.tx_ch.unpend(event);
        }
    }

    /// Polls transfer completion without blocking.
    ///
    /// Returns `Err(self)` while still in flight, or tears down `SPI` `DMA` and returns
    /// `Ok(Ok(parts))` on completion or `Ok(Err(err))` on bus error / `OVR` overrun.
    pub fn try_wait(
        mut self,
    ) -> Result<SpiFullDuplexDmaResult<SPI, TXCH, RXCH, TXBUF, RXBUF, W>, Self> {
        let state = {
            let inner = self.inner();
            poll_duplex_state(&inner.spi.spi, &inner.tx_ch, &inner.rx_ch)
        };
        match state {
            DuplexPoll::Running => Err(self),
            DuplexPoll::Completed => {
                let mut inner = self.inner.take().expect("transfer already consumed");
                teardown_duplex_hw(&inner.spi, &mut inner.tx_ch, &mut inner.rx_ch);
                Ok(Ok((
                    inner.spi,
                    inner.tx_ch,
                    inner.rx_ch,
                    inner.tx_buf,
                    inner.rx_buf,
                )))
            }
            DuplexPoll::Fault(error) => {
                let mut inner = self.inner.take().expect("transfer already consumed");
                teardown_duplex_hw(&inner.spi, &mut inner.tx_ch, &mut inner.rx_ch);
                Ok(Err(SpiFullDuplexDmaError {
                    error,
                    spi: inner.spi,
                    tx_ch: inner.tx_ch,
                    rx_ch: inner.rx_ch,
                    tx_buf: inner.tx_buf,
                    rx_buf: inner.rx_buf,
                }))
            }
        }
    }

    /// Blocks until the transfer completes or faults, tearing down `DMA` and returning all resources.
    ///
    /// Do not move an in-flight transfer with `TCIE`/`TEIE` and its NVIC IRQ enabled out of
    /// reach of its ISR before completion: STM32G0 forbids clearing `DMA_CCRx` interrupt-enable
    /// bits while `EN = 1` (RM0444 §10.6.3), so an unserviced IRQ preempts thread mode
    /// continuously.
    pub fn wait(mut self) -> SpiFullDuplexDmaResult<SPI, TXCH, RXCH, TXBUF, RXBUF, W> {
        loop {
            match self.try_wait() {
                Ok(res) => return res,
                Err(still_running) => self = still_running,
            }
        }
    }

    /// Aborts the transfer immediately, returning all owned resources and the approximate
    /// unread `RX` item count (`DMA_CNDTRx`) captured after both channels stop.
    ///
    /// Per RM0444 §10.4.5, `DMA_CNDTRx` after an abort may not exactly reflect the remaining
    /// transfers against `rx_buf` if an `RX` beat was mid-flight when `CCR.EN` cleared.
    pub fn stop(mut self) -> (Spi<SPI, W>, TXCH, RXCH, TXBUF, RXBUF, u16) {
        let mut inner = self.inner.take().expect("transfer already consumed");
        teardown_duplex_hw(&inner.spi, &mut inner.tx_ch, &mut inner.rx_ch);
        let rem = inner.rx_ch.remaining();
        (
            inner.spi,
            inner.tx_ch,
            inner.rx_ch,
            inner.tx_buf,
            inner.rx_buf,
            rem,
        )
    }
}

#[cfg(test)]
#[allow(unsafe_code)]
mod test {
    use core::cell::Cell;
    use core::mem::MaybeUninit;

    use super::sealed::Instance as _;
    use super::*;
    use crate::dma::buffer::WordSize;
    use crate::dma::channel::{ChannelFlags, sealed as channel_sealed};
    use crate::rcc::ResetEnable;

    struct MockSpi {
        rb: MaybeUninit<crate::pac::spi1::RegisterBlock>,
        status: Cell<StatusFlags>,
        status_reads: Cell<usize>,
    }

    impl core::fmt::Debug for MockSpi {
        fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
            f.debug_struct("MockSpi").finish_non_exhaustive()
        }
    }

    impl Default for MockSpi {
        fn default() -> Self {
            Self {
                rb: MaybeUninit::zeroed(),
                status: Cell::new(StatusFlags {
                    rxne: false,
                    txe: true,
                    modf: false,
                    ovr: false,
                    bsy: false,
                    fre: false,
                    frlvl_empty: true,
                    ftlvl_empty: true,
                }),
                status_reads: Cell::new(0),
            }
        }
    }

    impl MockSpi {
        fn rb(&self) -> &crate::pac::spi1::RegisterBlock {
            // SAFETY: `RegisterBlock` consists solely of `Reg` (`UnsafeCell`) and padding bytes.
            unsafe { self.rb.assume_init_ref() }
        }
    }

    impl ResetEnable for MockSpi {
        fn enable(_rcc: &mut Rcc) {}
        fn disable(_rcc: &mut Rcc) {}
        fn reset(_rcc: &mut Rcc) {}
    }

    impl sealed::Instance for MockSpi {
        const TX_REQUEST: Request = Request::Spi2Tx;
        const RX_REQUEST: Request = Request::Spi2Rx;

        fn cr1(&self) -> &crate::pac::spi1::CR1 {
            self.rb().cr1()
        }
        fn cr2(&self) -> &crate::pac::spi1::CR2 {
            self.rb().cr2()
        }
        fn dr(&self) -> &crate::pac::spi1::DR {
            self.rb().dr()
        }
        fn dr8(&self) -> &crate::pac::spi1::DR8 {
            self.rb().dr8()
        }
        fn status(&self) -> StatusFlags {
            self.status_reads.set(self.status_reads.get() + 1);
            self.status.get()
        }
        fn disable_i2s_mode(&self) {}
    }

    impl Instance for MockSpi {}

    #[derive(Debug, Default)]
    struct MockDmaCh<'a> {
        log: Option<&'a Cell<u32>>,
        tag: u32,
        enabled: bool,
        last_transfer: Option<RawTransfer>,
        remaining: Cell<u16>,
        drain_on_second_read: Cell<bool>,
        reads: Cell<u8>,
        htif: bool,
        tcif: Cell<bool>,
        teif: bool,
    }

    impl<'a> MockDmaCh<'a> {
        fn with_log(log: &'a Cell<u32>, tag: u32) -> Self {
            Self {
                log: Some(log),
                tag,
                ..Self::default()
            }
        }

        fn push_event(&self, code: u32) {
            if let Some(log) = self.log {
                log.set((log.get() << 4) | code);
            }
        }
    }

    impl channel_sealed::DmaChannel for MockDmaCh<'_> {
        unsafe fn configure_and_enable(&mut self, transfer: &RawTransfer) {
            self.last_transfer = Some(*transfer);
            self.remaining.set(transfer.count);
            self.enabled = true;
            self.htif = false;
            self.tcif.set(false);
            self.teif = false;
            self.push_event(self.tag);
        }

        unsafe fn reconfigure_oneshot(
            &mut self,
            memory_addr: u32,
            count: u16,
            config: dma::Config,
        ) {
            let prev = self.last_transfer.unwrap();
            self.last_transfer = Some(RawTransfer {
                memory_addr,
                count,
                circular: false,
                config,
                ..prev
            });
            self.remaining.set(count);
            self.enabled = true;
        }

        fn disable_and_clear(&mut self) {
            self.enabled = false;
            self.htif = false;
            self.tcif.set(false);
            self.teif = false;
            self.push_event(self.tag | 0x8);
        }

        fn is_enabled(&self) -> bool {
            self.enabled
        }

        fn remaining(&self) -> u16 {
            let n = self.reads.get().saturating_add(1);
            self.reads.set(n);
            if self.drain_on_second_read.get() && n >= 2 {
                self.remaining.set(0);
                self.tcif.set(true);
            }
            self.remaining.get()
        }

        fn flags(&self) -> ChannelFlags {
            ChannelFlags {
                htif: self.htif,
                tcif: self.tcif.get(),
                teif: self.teif,
            }
        }

        fn clear_transfer_complete(&mut self) {
            self.tcif.set(false);
        }
        fn clear_half_transfer(&mut self) {
            self.htif = false;
        }
        fn clear_transfer_error(&mut self) {
            self.teif = false;
        }
        fn sim_set_state(&mut self, remaining: u16, htif: bool, tcif: bool) {
            self.remaining.set(remaining);
            self.htif = htif;
            self.tcif.set(tcif);
        }
    }

    impl DmaChannel for MockDmaCh<'_> {}

    fn mock_spi_u8(dummy: DummyValue) -> Spi<MockSpi, u8> {
        Spi {
            spi: MockSpi::default(),
            pclk: HertzU32::from_raw(57_333_333),
            dummy,
            _word: PhantomData,
        }
    }

    #[test]
    fn test_select_prescaler_boundaries() {
        let pclk = HertzU32::MHz(64);
        assert_eq!(select_prescaler(pclk, HertzU32::MHz(50)), Prescaler::Div2);
        assert_eq!(select_prescaler(pclk, HertzU32::MHz(32)), Prescaler::Div2);
        assert_eq!(
            select_prescaler(pclk, HertzU32::from_raw(31_999_999)),
            Prescaler::Div4
        );
        assert_eq!(select_prescaler(pclk, HertzU32::MHz(16)), Prescaler::Div4);
        assert_eq!(select_prescaler(pclk, HertzU32::MHz(1)), Prescaler::Div64);
        assert_eq!(
            select_prescaler(pclk, HertzU32::kHz(400)),
            Prescaler::Div256
        );
        assert_eq!(select_prescaler(pclk, HertzU32::kHz(10)), Prescaler::Div256);

        let pll_pclk = HertzU32::from_raw(57_333_333);
        assert_eq!(
            select_prescaler(pll_pclk, HertzU32::MHz(30)),
            Prescaler::Div2
        );
        assert_eq!(
            select_prescaler(pll_pclk, HertzU32::MHz(25)),
            Prescaler::Div4
        );
    }

    #[test]
    fn test_strict_rx_above_tx_dma_priority_across_all_levels() {
        fn rank(p: Priority) -> u8 {
            match p {
                Priority::Low => 0,
                Priority::Medium => 1,
                Priority::High => 2,
                Priority::VeryHigh => 3,
            }
        }

        for req in [
            Priority::Low,
            Priority::Medium,
            Priority::High,
            Priority::VeryHigh,
        ] {
            let (rx, tx) = split_rx_tx_priorities(req);
            assert!(
                rank(rx) > rank(tx),
                "RX priority ({rx:?}) must strictly exceed TX priority ({tx:?}) for {req:?}"
            );
        }
    }

    #[test]
    fn test_read_dma_startup_teardown_order_and_interrupt_routing() {
        static mut RX_BUF: [u8; 8] = [0; 8];
        let buf_ptr = &raw mut RX_BUF;
        let buf: &'static mut [u8; 8] = unsafe { &mut *buf_ptr };

        let order_log = Cell::new(0u32);
        let tx_ch = MockDmaCh::with_log(&order_log, 0x2);
        let rx_ch = MockDmaCh::with_log(&order_log, 0x1);
        let spi = mock_spi_u8(DummyValue::AllOnes);

        let cfg = dma::Config::new()
            .priority(Priority::Low)
            .transfer_complete_interrupt(true)
            .half_transfer_interrupt(true)
            .transfer_error_interrupt(true);

        let mut xfer = spi
            .read_dma_range(tx_ch, rx_ch, buf, 2..6, cfg)
            .expect("read_dma_range starts");

        // Startup must arm RX (0x1) before TX (0x2) -> 0x12.
        assert_eq!(order_log.get(), 0x12);
        assert!(xfer.inner().spi.spi.cr2().read().rxdmaen().is_enabled());
        assert!(xfer.inner().spi.spi.cr2().read().txdmaen().is_enabled());

        let rx_raw = xfer.inner().rx_ch.last_transfer.unwrap();
        let tx_raw = xfer.inner().tx_ch.last_transfer.unwrap();
        assert_eq!(rx_raw.count, 4);
        assert_eq!(tx_raw.count, 4);
        assert_eq!(rx_raw.word_size, WordSize::Bits8);
        assert!(rx_raw.memory_inc);
        assert!(!tx_raw.memory_inc);
        assert_eq!(tx_raw.memory_addr, dma_addr(&raw const DUMMY_U8_ONES));
        assert_eq!(
            rx_raw.memory_addr,
            dma_addr(unsafe { &raw const RX_BUF[2] })
        );

        // Low priority promotes RX to Medium and keeps TX at Low; TCIE/HTIE only on RX.
        assert_eq!(rx_raw.config.get_priority(), Priority::Medium);
        assert_eq!(tx_raw.config.get_priority(), Priority::Low);
        assert!(rx_raw.config.is_transfer_complete_interrupt_enabled());
        assert!(rx_raw.config.is_half_transfer_interrupt_enabled());
        assert!(rx_raw.config.is_transfer_error_interrupt_enabled());
        assert!(!tx_raw.config.is_transfer_complete_interrupt_enabled());
        assert!(!tx_raw.config.is_half_transfer_interrupt_enabled());
        assert!(tx_raw.config.is_transfer_error_interrupt_enabled());

        // Complete both channels and verify teardown disables CR2 DMA bits and channels (TX=0xA, RX=0x9).
        xfer.inner_mut().tx_ch.remaining.set(0);
        xfer.inner_mut().rx_ch.remaining.set(0);
        let (spi, _tx_ch, _rx_ch, _buf) = xfer.wait().expect("read_dma completes");
        assert!(!spi.spi.cr2().read().rxdmaen().is_enabled());
        assert!(!spi.spi.cr2().read().txdmaen().is_enabled());
        assert_eq!(order_log.get(), 0x12A9);
    }

    #[test]
    fn test_rx_dma_ovr_stall_and_in_flight_last_beat_no_false_overrun() {
        static mut BUF1: [u8; 4] = [0; 4];
        static mut BUF2: [u8; 4] = [0; 4];
        static mut BUF3: [u8; 4] = [0; 4];
        let buf1_ptr = &raw mut BUF1;
        let buf2_ptr = &raw mut BUF2;
        let buf3_ptr = &raw mut BUF3;

        // 1. Hardware SR.OVR flag -> returns Error::Overrun instead of hanging.
        let xfer = mock_spi_u8(DummyValue::Zero)
            .read_dma(
                MockDmaCh::default(),
                MockDmaCh::default(),
                unsafe { &mut *buf1_ptr },
                dma::Config::default(),
            )
            .unwrap();
        let mut ovr_status = xfer.inner().spi.spi.status.get();
        ovr_status.ovr = true;
        xfer.inner().spi.spi.status.set(ovr_status);
        assert!(xfer.has_error());
        let err = xfer.wait().expect_err("SR.OVR must fail with Overrun");
        assert_eq!(err.error, dma::Error::Overrun);
        assert!(!err.spi.spi.cr2().read().txdmaen().is_enabled());
        assert!(!err.spi.spi.cr2().read().rxdmaen().is_enabled());

        // 2. Stalled RX (`tx_done`, `FTLVL == 0`, `!BSY`, `FRLVL == 0`, `rx_rem == 1`) -> Overrun.
        let mut xfer = mock_spi_u8(DummyValue::Zero)
            .read_dma(
                MockDmaCh::default(),
                MockDmaCh::default(),
                unsafe { &mut *buf2_ptr },
                dma::Config::default(),
            )
            .unwrap();
        xfer.inner_mut().tx_ch.remaining.set(0);
        xfer.inner_mut().rx_ch.remaining.set(1);
        let err = xfer.wait().expect_err("stalled RX must fail with Overrun");
        assert_eq!(err.error, dma::Error::Overrun);

        // 3. Race check: RX CNDTR reads 1 initially, then finishes its final beat to 0 right as
        //    RXFIFO empties -> must NOT false-trigger Overrun!
        let mut xfer = mock_spi_u8(DummyValue::Zero)
            .read_dma(
                MockDmaCh::default(),
                MockDmaCh::default(),
                unsafe { &mut *buf3_ptr },
                dma::Config::default(),
            )
            .unwrap();
        xfer.inner_mut().tx_ch.remaining.set(0);
        xfer.inner_mut().rx_ch.remaining.set(1);
        xfer.inner_mut().rx_ch.drain_on_second_read.set(true);
        assert!(!xfer.has_error());
        let (_spi, _tx_ch, _rx_ch, _buf) = xfer.wait().expect("in-flight final beat must succeed");
    }

    #[test]
    fn test_full_duplex_dma_length_mismatch_rejected() {
        static TX: [u8; 4] = [1, 2, 3, 4];
        static mut RX: [u8; 6] = [0; 6];
        let rx_ptr = &raw mut RX;

        let err = mock_spi_u8(DummyValue::AllOnes)
            .transfer_dma(
                MockDmaCh::default(),
                MockDmaCh::default(),
                &TX,
                unsafe { &mut *rx_ptr },
                dma::Config::default(),
            )
            .expect_err("mismatched TX/RX buffers must fail");
        assert_eq!(err.error, dma::Error::LengthMismatch);
    }

    #[test]
    fn test_spi_dma_types_auto_send() {
        fn assert_send<T: Send>() {}

        assert_send::<Spi<SPI1, u8>>();
        assert_send::<Spi<SPI1, u16>>();
        assert_send::<
            SpiRxDma<
                SPI1,
                crate::dma::Channel<crate::pac::DMA1, 1>,
                crate::dma::Channel<crate::pac::DMA1, 2>,
                &'static mut [u8; 8],
                u8,
            >,
        >();
        assert_send::<
            SpiFullDuplexDma<
                SPI1,
                crate::dma::Channel<crate::pac::DMA1, 1>,
                crate::dma::Channel<crate::pac::DMA1, 2>,
                &'static [u16; 8],
                &'static mut [u16; 8],
                u16,
            >,
        >();
    }

    #[test]
    fn test_spi_bus_u8_u16_blocking_drain_in_flight_and_faults() {
        use embedded_hal::spi::SpiBus;

        // Track TX/RX FIFO state and verify 16-bit mode drains via DR (never DR8).
        let mut spi8 = mock_spi_u8(DummyValue::AllOnes);
        spi8.spi.status.set(StatusFlags {
            rxne: true,
            txe: true,
            modf: false,
            ovr: false,
            bsy: false,
            fre: false,
            frlvl_empty: true,
            ftlvl_empty: true,
        });
        // RAM-backed DR acts as loopback: `read` writes dummy `0xFF` then reads it back.
        let mut rx = [0u8; 4];
        let reads_before = spi8.spi.status_reads.get();
        spi8.read(&mut rx).unwrap();
        assert_eq!(rx, [0xFF; 4]);
        // Must have polled status during loop and called trailing settle_and_drain().
        assert!(spi8.spi.status_reads.get() > reads_before + 4);

        // Unequal-length transfer: byte 0 sends 0x11, remaining bytes clock dummy 0xFF.
        let mut rx_long = [0u8; 3];
        spi8.transfer(&mut rx_long, &[0x11]).unwrap();
        assert_eq!(rx_long, [0x11, 0xFF, 0xFF]);

        // Write and transfer_in_place succeed cleanly.
        spi8.write(&[0x12, 0x34]).unwrap();
        assert_eq!(spi8.spi.dr8().read().dr().bits(), 0x34);
        let mut in_place = [0x55u8, 0x66u8];
        spi8.transfer_in_place(&mut in_place).unwrap();
        assert_eq!(in_place, [0x55, 0x66]);
        spi8.flush().unwrap();

        // Switch to 16-bit mode and verify CR2.DS = 16-bit and CR2.FRXTH = Half.
        let mut spi16 = spi8.into_16bit();
        assert_eq!(spi16.spi.cr2().read().ds().variant(), Some(DS::SixteenBit));
        assert!(spi16.spi.cr2().read().frxth().is_half());
        assert_eq!(<u8 as sealed::FrameWord>::MAX_IN_FLIGHT, 3);
        assert_eq!(<u16 as sealed::FrameWord>::MAX_IN_FLIGHT, 2);

        // Blocking u16 read clocks dummy 0xFFFF through 16-bit DR.
        let mut rx16 = [0u16; 2];
        spi16.read(&mut rx16).unwrap();
        assert_eq!(rx16, [0xFFFF; 2]);

        // Verify check_faults reports FrameFormat, ModeFault, and Overrun.
        let mut st = spi16.spi.status.get();
        st.fre = true;
        spi16.spi.status.set(st);
        assert_eq!(spi16.write(&[1]), Err(Error::FrameFormat));

        st.fre = false;
        st.modf = true;
        spi16.spi.status.set(st);
        assert_eq!(spi16.write(&[1]), Err(Error::ModeFault));

        st.modf = false;
        st.ovr = true;
        spi16.spi.status.set(st);
        assert_eq!(spi16.write(&[1]), Err(Error::Overrun));

        // Switch back to 8-bit mode and verify CR2.DS = 8-bit and CR2.FRXTH = Quarter.
        st.ovr = false;
        spi16.spi.status.set(st);
        let spi8_again = spi16.into_8bit();
        assert_eq!(
            spi8_again.spi.cr2().read().ds().variant(),
            Some(DS::EightBit)
        );
        assert!(spi8_again.spi.cr2().read().frxth().is_quarter());
    }

    #[test]
    fn test_spi_u16_settle_and_drain_uses_16bit_dr_not_dr8() {
        struct DrainCountSpi {
            rb: MaybeUninit<crate::pac::spi1::RegisterBlock>,
            frlvl_count: Cell<u8>,
            dr16_calls: Cell<u8>,
            dr8_calls: Cell<u8>,
        }
        impl ResetEnable for DrainCountSpi {
            fn enable(_rcc: &mut Rcc) {}
            fn disable(_rcc: &mut Rcc) {}
            fn reset(_rcc: &mut Rcc) {}
        }
        impl sealed::Instance for DrainCountSpi {
            const TX_REQUEST: Request = Request::Spi1Tx;
            const RX_REQUEST: Request = Request::Spi1Rx;
            fn cr1(&self) -> &crate::pac::spi1::CR1 {
                unsafe { self.rb.assume_init_ref() }.cr1()
            }
            fn cr2(&self) -> &crate::pac::spi1::CR2 {
                unsafe { self.rb.assume_init_ref() }.cr2()
            }
            fn dr(&self) -> &crate::pac::spi1::DR {
                self.dr16_calls.set(self.dr16_calls.get() + 1);
                let rem = self.frlvl_count.get();
                if rem > 0 {
                    self.frlvl_count.set(rem - 1);
                }
                unsafe { self.rb.assume_init_ref() }.dr()
            }
            fn dr8(&self) -> &crate::pac::spi1::DR8 {
                self.dr8_calls.set(self.dr8_calls.get() + 1);
                unsafe { self.rb.assume_init_ref() }.dr8()
            }
            fn status(&self) -> StatusFlags {
                StatusFlags {
                    rxne: self.frlvl_count.get() > 0,
                    txe: true,
                    modf: false,
                    ovr: false,
                    bsy: false,
                    fre: false,
                    frlvl_empty: self.frlvl_count.get() == 0,
                    ftlvl_empty: true,
                }
            }
            fn disable_i2s_mode(&self) {}
        }
        impl Instance for DrainCountSpi {}

        let spi16: Spi<DrainCountSpi, u16> = Spi {
            spi: DrainCountSpi {
                rb: MaybeUninit::zeroed(),
                frlvl_count: Cell::new(2),
                dr16_calls: Cell::new(0),
                dr8_calls: Cell::new(0),
            },
            pclk: HertzU32::MHz(16),
            dummy: DummyValue::AllOnes,
            _word: PhantomData,
        };
        spi16.settle_and_drain();
        assert_eq!(spi16.spi.dr16_calls.get(), 2);
        assert_eq!(spi16.spi.dr8_calls.get(), 0);
    }

    #[test]
    fn test_spi_write_dma_u16_read_dma_in_place_and_stop_reads_post_teardown() {
        static TX8: [u8; 4] = [1, 2, 3, 4];
        static mut INPLACE8: [u8; 4] = [0xAA, 0xBB, 0xCC, 0xDD];
        static mut RX16: [u16; 4] = [0; 4];
        static TX16: [u16; 4] = [10, 20, 30, 40];
        static mut FD_RX16: [u16; 4] = [0; 4];

        // 1. 1-channel write_dma
        let tx_ch = MockDmaCh::default();
        let mut xfer = mock_spi_u8(DummyValue::AllOnes)
            .write_dma(tx_ch, &TX8, dma::Config::default())
            .expect("write_dma starts");
        assert!(xfer.is_pending(dma::Event::TransferComplete) || !xfer.is_complete());
        xfer.complete_sim_tx_for_test();
        let (_tx_ch, spi, _buf) = xfer.wait().expect("write_dma completes");
        assert!(!spi.spi.cr2().read().txdmaen().is_enabled());

        // 2. In-place full-duplex DMA (`tx_minc == true`, same buffer address)
        let inplace_ptr = &raw mut INPLACE8;
        let xfer = spi
            .transfer_in_place_dma(
                MockDmaCh::default(),
                MockDmaCh::default(),
                unsafe { &mut *inplace_ptr },
                dma::Config::default(),
            )
            .expect("transfer_in_place_dma starts");
        let tx_raw = xfer.inner().tx_ch.last_transfer.unwrap();
        let rx_raw = xfer.inner().rx_ch.last_transfer.unwrap();
        assert!(tx_raw.memory_inc);
        assert_eq!(tx_raw.memory_addr, rx_raw.memory_addr);

        // 3. `stop()` must sample `rx_ch.remaining()` AFTER `teardown_duplex_hw` halts DMA.
        struct StopDecrementCh {
            inner: MockDmaCh<'static>,
        }
        impl channel_sealed::DmaChannel for StopDecrementCh {
            unsafe fn configure_and_enable(&mut self, transfer: &RawTransfer) {
                unsafe { self.inner.configure_and_enable(transfer) };
            }
            unsafe fn reconfigure_oneshot(
                &mut self,
                memory_addr: u32,
                count: u16,
                config: dma::Config,
            ) {
                unsafe { self.inner.reconfigure_oneshot(memory_addr, count, config) };
            }
            fn disable_and_clear(&mut self) {
                // Simulate 1 final beat completing while channel disables.
                let r = self.inner.remaining.get();
                self.inner.remaining.set(r.saturating_sub(1));
                self.inner.disable_and_clear();
            }
            fn is_enabled(&self) -> bool {
                self.inner.is_enabled()
            }
            fn remaining(&self) -> u16 {
                self.inner.remaining()
            }
            fn flags(&self) -> ChannelFlags {
                self.inner.flags()
            }
            fn clear_transfer_complete(&mut self) {
                self.inner.clear_transfer_complete();
            }
            fn clear_half_transfer(&mut self) {
                self.inner.clear_half_transfer();
            }
            fn clear_transfer_error(&mut self) {
                self.inner.clear_transfer_error();
            }
        }
        impl DmaChannel for StopDecrementCh {}

        let (spi, _, _, _) = {
            let (s, t, r, b, _rem) = xfer.stop();
            (s, t, r, b)
        };
        let rx16_ptr = &raw mut RX16;
        let spi16 = spi.into_16bit();
        let xfer16 = spi16
            .read_dma(
                StopDecrementCh {
                    inner: MockDmaCh::default(),
                },
                StopDecrementCh {
                    inner: MockDmaCh::default(),
                },
                unsafe { &mut *rx16_ptr },
                dma::Config::default(),
            )
            .expect("u16 read_dma starts");
        let rx16_raw = xfer16.inner().rx_ch.inner.last_transfer.unwrap();
        let tx16_raw = xfer16.inner().tx_ch.inner.last_transfer.unwrap();
        assert_eq!(rx16_raw.word_size, WordSize::Bits16);
        assert_eq!(tx16_raw.memory_addr, dma_addr(&raw const DUMMY_U16_ONES));
        // Initial remaining is 4; disable_and_clear decrements to 3 -> stop() must return 3!
        let (spi16, tx_ch, rx_ch, _, rem) = xfer16.stop();
        assert_eq!(rem, 3);

        // 4. SpiFullDuplexDma::stop() also samples remaining() AFTER teardown.
        let fd_rx_ptr = &raw mut FD_RX16;
        let fd_xfer = spi16
            .transfer_dma(
                tx_ch,
                rx_ch,
                &TX16,
                unsafe { &mut *fd_rx_ptr },
                dma::Config::default(),
            )
            .expect("u16 transfer_dma starts");
        let (_spi16, _tx, _rx, _tb, _rb, fd_rem) = fd_xfer.stop();
        assert_eq!(fd_rem, 3);
    }

    #[test]
    fn test_spi_u16_max_in_flight_preload_and_self_clearing_fre() {
        use embedded_hal::spi::SpiBus;

        struct ScriptedSpi {
            rb: MaybeUninit<crate::pac::spi1::RegisterBlock>,
            status_calls: Cell<usize>,
            fre_on_call: usize,
            observed_dr: [Cell<u16>; 12],
        }
        impl ScriptedSpi {
            fn new(fre_on_call: usize) -> Self {
                Self {
                    rb: MaybeUninit::zeroed(),
                    status_calls: Cell::new(0),
                    fre_on_call,
                    observed_dr: [const { Cell::new(0) }; 12],
                }
            }
        }
        impl ResetEnable for ScriptedSpi {
            fn enable(_rcc: &mut Rcc) {}
            fn disable(_rcc: &mut Rcc) {}
            fn reset(_rcc: &mut Rcc) {}
        }
        impl sealed::Instance for ScriptedSpi {
            const TX_REQUEST: Request = Request::Spi1Tx;
            const RX_REQUEST: Request = Request::Spi1Rx;
            fn cr1(&self) -> &crate::pac::spi1::CR1 {
                unsafe { self.rb.assume_init_ref() }.cr1()
            }
            fn cr2(&self) -> &crate::pac::spi1::CR2 {
                unsafe { self.rb.assume_init_ref() }.cr2()
            }
            fn dr(&self) -> &crate::pac::spi1::DR {
                unsafe { self.rb.assume_init_ref() }.dr()
            }
            fn dr8(&self) -> &crate::pac::spi1::DR8 {
                unsafe { self.rb.assume_init_ref() }.dr8()
            }
            fn status(&self) -> StatusFlags {
                let call = self.status_calls.get();
                self.status_calls.set(call + 1);
                if call < self.observed_dr.len() {
                    self.observed_dr[call].set(self.dr().read().dr().bits());
                }
                // Calls 0..3 are leading `settle_and_drain()` (`ftlvl_empty`, `frlvl_empty`, OVR clear).
                // Call 3: loop iter 0 -> TXE only (writes 0x1111).
                // Call 4: loop iter 1 -> TXE only (writes 0x2222).
                // Call 5: loop iter 2 -> TXE only (must NOT write 0x3333; 2 already in flight).
                // Calls 6..=8: TXE + RXNE (drains 3 words and writes 0x3333 on call 7).
                let fre = call == self.fre_on_call;
                let rxne = (6..=8).contains(&call);
                StatusFlags {
                    rxne,
                    txe: true,
                    modf: false,
                    ovr: false,
                    bsy: false,
                    fre,
                    frlvl_empty: true,
                    ftlvl_empty: true,
                }
            }
            fn disable_i2s_mode(&self) {}
        }
        impl Instance for ScriptedSpi {}

        // 1. u16 preloads 2 frames while RXNE is low, caps in-flight at 2, and polls SR once per iter.
        let mut spi16: Spi<ScriptedSpi, u16> = Spi {
            spi: ScriptedSpi::new(usize::MAX),
            pclk: HertzU32::MHz(16),
            dummy: DummyValue::AllOnes,
            _word: PhantomData,
        };
        spi16.write(&[0x1111, 0x2222, 0x3333]).unwrap();
        assert_eq!(spi16.spi.observed_dr[4].get(), 0x1111);
        assert_eq!(spi16.spi.observed_dr[5].get(), 0x2222);
        // Word 3 must not have been written yet while 2 frames were still in flight.
        assert_eq!(spi16.spi.observed_dr[6].get(), 0x2222);
        assert_eq!(spi16.spi.observed_dr[7].get(), 0x2222);
        assert_eq!(spi16.spi.observed_dr[8].get(), 0x3333);
        // 3 leading settle_and_drain + 6 loop iterations (1 SR read each) + 3 trailing settle_and_drain.
        assert_eq!(spi16.spi.status_calls.get(), 12);

        // 2. Self-clearing FRE on the first transfer-loop status() read must return FrameFormat.
        let mut spi_fre: Spi<ScriptedSpi, u16> = Spi {
            spi: ScriptedSpi::new(3),
            pclk: HertzU32::MHz(16),
            dummy: DummyValue::AllOnes,
            _word: PhantomData,
        };
        assert_eq!(spi_fre.write(&[0x1234]), Err(Error::FrameFormat));
    }
}
