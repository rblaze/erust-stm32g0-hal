use core::marker::PhantomData;

use fugit::HertzU32;

use crate::gpio::gpioa::{PA7, PA8, PA9, PA10, PA11};
use crate::gpio::gpiob::{PB0, PB1, PB3, PB6, PB13, PB14, PB15};
use crate::gpio::gpioc::{PC8, PC9, PC10, PC11};
use crate::gpio::gpiod::{PD2, PD3, PD4};
use crate::gpio::{AltFunction, Pull, Speed};
use crate::pac::TIM1;
use crate::pac::tim1::RegisterBlock;
use crate::rcc::tim1::select_tim1_clock;
use crate::rcc::{Rcc, ResetEnable};

#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpioe::{PE8, PE9, PE10, PE11, PE12, PE13, PE14};

pub use crate::pac::tim1::cr1::CKD as ClockDivision;
pub use crate::rcc::tim1::Tim1Clock;

use super::timers::{
    Channel1, Channel2, Channel3, Channel4, Counter, PwmChannel, PwmChannels, PwmPin, Timer,
    TimerExt, TimerPin, clamp_duty, pwm_arr_from_max_duty,
};

/// Interrupt and status events exposed by `TIM1` (`TIM1_DIER`, RM0444 §21.4.4).
///
/// Variants match `TIM1_DIER` interrupt enable bits 1:1. `Break` maps to `DIER.BIE` and
/// `SR.BIF`; in hardware, `BIE` also gates `SR.B2IF` and `SR.SBIF`. Use
/// `is_system_break_pending`/`clear_system_break` and `is_break2_pending`/`clear_break2` on
/// [`Counter<TIM1>`] or [`Tim1Control`] to inspect and clear those flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Tim1Event {
    Update,
    CaptureCompare1,
    CaptureCompare2,
    CaptureCompare3,
    CaptureCompare4,
    Commutation,
    Trigger,
    Break,
}

/// Counting and PWM alignment mode (`CR1.CMS`, RM0444 §21.4.1).
///
/// Downcounting edge-aligned mode is omitted because PWM Mode 1 cannot reach `0%` duty cycle
/// while downcounting (RM0444 §21.3.11).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Alignment {
    /// Edge-aligned upcounting (`CMS = 00`, `DIR = 0`).
    ///
    /// PWM frequency is `f_CK_INT / (prescaler + 1) / max_duty`.
    EdgeAligned,
    /// Center-aligned up/down counting; `CCxIF` sets while counting down (`CMS = 01`).
    ///
    /// PWM frequency is `f_CK_INT / (prescaler + 1) / (2 * max_duty)`.
    Center1,
    /// Center-aligned up/down counting; `CCxIF` sets while counting up (`CMS = 10`).
    ///
    /// PWM frequency is `f_CK_INT / (prescaler + 1) / (2 * max_duty)`.
    Center2,
    /// Center-aligned up/down counting; `CCxIF` sets while counting up and down (`CMS = 11`).
    ///
    /// PWM frequency is `f_CK_INT / (prescaler + 1) / (2 * max_duty)`.
    Center3,
}

/// Output behavior when a channel is inactive (`BDTR.OSSR` / `BDTR.OSSI`, RM0444 §21.4.20).
///
/// In Run mode (`OSSR`, `MOE = 1`), `Driven` holds disabled outputs at their polarity-defined
/// inactive level. In Idle mode (`OSSI`, `MOE = 0`), `Driven` drives outputs to their
/// configured `CR2.OISx` / `OISxN` idle level after dead-time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OffState {
    /// Releases the pin to high impedance.
    HiZ,
    /// Actively drives the pin (inactive level for `OSSR`, `OISx`/`OISxN` idle level for `OSSI`).
    Driven,
}

/// Active output polarity (`CCER.CCxP` / `CCER.CCxNP`, RM0444 §21.4.11).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OutputPolarity {
    ActiveHigh,
    ActiveLow,
}

/// Physical logic level driven when `BDTR.MOE == 0` and `off_state_idle == OffState::Driven`
/// (`CR2.OISx` / `OISxN`).
///
/// Has no effect when `off_state_idle` is [`OffState::HiZ`] (RM0444 Table 120).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IdleLevel {
    Low,
    High,
}

/// Per-output polarity and idle state for a `TIM1` PWM pin.
///
/// `idle_level` only takes effect when `off_state_idle` is [`OffState::Driven`] (`OSSI = 1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OutputConfig {
    pub polarity: OutputPolarity,
    pub idle_level: IdleLevel,
}

impl Default for OutputConfig {
    fn default() -> Self {
        Self::new(OutputPolarity::ActiveHigh, IdleLevel::Low)
    }
}

impl OutputConfig {
    /// Creates an output configuration with `polarity` and `idle_level`.
    #[must_use]
    pub const fn new(polarity: OutputPolarity, idle_level: IdleLevel) -> Self {
        Self {
            polarity,
            idle_level,
        }
    }

    /// Reports whether `idle_level` matches the active output state defined by `polarity`.
    #[must_use]
    pub const fn is_idle_active(&self) -> bool {
        matches!(
            (self.polarity, self.idle_level),
            (OutputPolarity::ActiveHigh, IdleLevel::High)
                | (OutputPolarity::ActiveLow, IdleLevel::Low)
        )
    }
}

/// Output configuration for a complementary `CHx` / `CHxN` pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ComplementaryConfig {
    pub primary: OutputConfig,
    pub complementary: OutputConfig,
}

impl ComplementaryConfig {
    /// Creates a complementary pair configuration from `primary` and `complementary` settings.
    ///
    /// Rejects dual-active idle configurations unconditionally, even when `off_state_idle` is
    /// [`OffState::HiZ`].
    ///
    /// # Panics
    ///
    /// Panics if both outputs are configured to their active level in idle state
    /// (RM0444 §21.3.16 & Table 120).
    #[must_use]
    pub const fn new(primary: OutputConfig, complementary: OutputConfig) -> Self {
        assert!(
            !(primary.is_idle_active() && complementary.is_idle_active()),
            "TIM1 complementary outputs cannot both be active in idle state (RM0444 §21.3.16)"
        );
        Self {
            primary,
            complementary,
        }
    }
}

/// Encoded `TIM1` dead-time generator setting (`CR1.CKD` and `BDTR.DTG`, RM0444 §21.4.20).
///
/// Durations are expressed in unprescaled `TIM1` kernel clock ticks (`f_CK_INT`), before
/// `TIM1_PSC`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeadTime {
    ckd: ClockDivision,
    dtg: u8,
    actual_ticks: u16,
}

impl Default for DeadTime {
    fn default() -> Self {
        Self::ZERO
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DeadTimeWriteOrder {
    DtgOnly,
    CkdThenDtg,
    DtgThenCkd,
}

#[must_use]
const fn ckd_multiplier(ckd: ClockDivision) -> u16 {
    match ckd {
        ClockDivision::Div1 => 1,
        ClockDivision::Div2 => 2,
        ClockDivision::Div4 => 4,
    }
}

/// Chooses a write order for `(CKD, DTG)` so the intermediate hardware state never drops below
/// `min(old_dead_time, new_dead_time)`.
#[must_use]
const fn dead_time_write_order(
    old_ckd: ClockDivision,
    new_ckd: ClockDivision,
) -> DeadTimeWriteOrder {
    let old_mult = ckd_multiplier(old_ckd);
    let new_mult = ckd_multiplier(new_ckd);
    if new_mult > old_mult {
        DeadTimeWriteOrder::CkdThenDtg
    } else if new_mult < old_mult {
        DeadTimeWriteOrder::DtgThenCkd
    } else {
        DeadTimeWriteOrder::DtgOnly
    }
}

#[must_use]
const fn decode_dtg_dts_ticks(dtg: u8) -> u16 {
    if dtg < 0x80 {
        dtg as u16
    } else if dtg < 0xC0 {
        (64 + ((dtg & 0x3F) as u16)) * 2
    } else if dtg < 0xE0 {
        (32 + ((dtg & 0x1F) as u16)) * 8
    } else {
        (32 + ((dtg & 0x1F) as u16)) * 16
    }
}

#[must_use]
const fn encode_dtg_for_ckd(ticks: u16, ckd: ClockDivision) -> Option<(u8, u16)> {
    let mult = ckd_multiplier(ckd);
    let dts = ticks.div_ceil(mult);
    // Each branch bounds the shifted value to 0..=127, 0..=63, or 0..=31.
    #[allow(clippy::cast_possible_truncation)]
    let dtg = if dts <= 127 {
        dts as u8
    } else if dts <= 254 {
        0x80 | ((dts.div_ceil(2) - 64) as u8)
    } else if dts <= 504 {
        0xC0 | ((dts.div_ceil(8) - 32) as u8)
    } else if dts <= 1008 {
        0xE0 | ((dts.div_ceil(16) - 32) as u8)
    } else {
        return None;
    };

    let actual = decode_dtg_dts_ticks(dtg) * mult;
    Some((dtg, actual))
}

impl DeadTime {
    /// Zero dead-time (`CKD = Div1`, `DTG = 0`).
    pub const ZERO: Self = Self {
        ckd: ClockDivision::Div1,
        dtg: 0,
        actual_ticks: 0,
    };

    /// Maximum representable dead-time (`1008 * 4 = 4032` kernel clock ticks).
    pub const MAX_TICKS: u16 = 4032;

    /// Encodes `ticks` of `f_CK_INT` into the smallest-overshoot `(CKD, DTG)` pair.
    ///
    /// Rounds up so dead-time is never shorter than requested. Evaluates `Div1`, `Div2`, and
    /// `Div4` and breaks ties in favor of the smaller `CKD` divider.
    ///
    /// Returns `None` if `ticks > Self::MAX_TICKS`.
    #[must_use]
    pub const fn try_from_ticks(ticks: u16) -> Option<Self> {
        let mut best: Option<Self> = None;
        let candidates = [
            ClockDivision::Div1,
            ClockDivision::Div2,
            ClockDivision::Div4,
        ];
        let mut idx = 0;

        while idx < candidates.len() {
            let ckd = candidates[idx];
            if let Some((dtg, actual_ticks)) = encode_dtg_for_ckd(ticks, ckd) {
                let replace = match best {
                    None => true,
                    Some(prev) => actual_ticks < prev.actual_ticks,
                };
                if replace {
                    best = Some(Self {
                        ckd,
                        dtg,
                        actual_ticks,
                    });
                }
            }
            idx += 1;
        }

        best
    }

    /// Encodes `ticks` of `f_CK_INT` into `(CKD, DTG)`, rounding up to prevent shoot-through.
    ///
    /// # Panics
    ///
    /// Panics if `ticks > Self::MAX_TICKS` (`4032`).
    #[must_use]
    pub const fn from_ticks(ticks: u16) -> Self {
        match Self::try_from_ticks(ticks) {
            Some(dt) => dt,
            None => panic!("TIM1 dead time must be <= 4032 kernel clock ticks"),
        }
    }

    /// Constructs a dead-time setting directly from hardware `CKD` and `DTG[7:0]` values.
    #[must_use]
    pub const fn from_raw(ckd: ClockDivision, dtg: u8) -> Self {
        Self {
            ckd,
            dtg,
            actual_ticks: decode_dtg_dts_ticks(dtg) * ckd_multiplier(ckd),
        }
    }

    /// Returns the actual encoded dead-time in unprescaled `TIM1` kernel clock ticks.
    #[must_use]
    pub const fn actual_ticks(&self) -> u16 {
        self.actual_ticks
    }

    /// Returns the raw `BDTR.DTG[7:0]` register value.
    #[must_use]
    pub const fn dtg(&self) -> u8 {
        self.dtg
    }

    /// Returns the `CR1.CKD` clock division factor.
    #[must_use]
    pub const fn clock_division(&self) -> ClockDivision {
        self.ckd
    }
}

/// Computes the `SYSCLK` cycle delay needed after setting `BDTR.MOE = 1` so synchronous reads of
/// `BDTR.MOE` observe the updated value (RM0444 §21.3.16).
///
/// The resynchronizer spans ~2 `TIM1` kernel clock cycles; waiting 3 kernel clock cycles covers
/// bus synchronization margin.
#[must_use]
const fn moe_sync_delay_cycles(sysclk: HertzU32, kernel_clock: HertzU32) -> u32 {
    3 * sysclk.to_Hz().div_ceil(kernel_clock.to_Hz())
}

/// Configuration for [`Timer<TIM1>::advanced_pwm`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AdvancedPwmConfig {
    pub clock: Tim1Clock,
    pub prescaler: u16,
    pub max_duty: u16,
    pub alignment: Alignment,
    /// Repetition counter preload (`TIM1_RCR`).
    ///
    /// In edge-aligned mode, an update event (`UEV`) occurs every `repetition + 1` overflows.
    /// In center-aligned modes, `RCR` decrements on both overflow and underflow, so `N` full PWM
    /// periods require `repetition = 2 * N - 1` (RM0444 §21.3.3). Preloaded `CCR` duty updates
    /// also wait for this `UEV`.
    pub repetition: u16,
    pub dead_time: DeadTime,
    pub off_state_run: OffState,
    pub off_state_idle: OffState,
}

impl AdvancedPwmConfig {
    /// Creates an edge-aligned configuration clocked from `TIMPCLK` with zero dead-time and
    /// high-impedance off states.
    ///
    /// For [`Alignment::EdgeAligned`], `max_duty` must be `>= 2` (`ARR = max_duty - 1`,
    /// `f_PWM = f_CK_INT / (prescaler + 1) / max_duty`). For center-aligned modes, `max_duty` must
    /// be `>= 1` (`ARR = max_duty`, `f_PWM = f_CK_INT / (prescaler + 1) / (2 * max_duty)`).
    #[must_use]
    pub const fn new(prescaler: u16, max_duty: u16) -> Self {
        Self {
            clock: Tim1Clock::Timp,
            prescaler,
            max_duty,
            alignment: Alignment::EdgeAligned,
            repetition: 0,
            dead_time: DeadTime::ZERO,
            off_state_run: OffState::HiZ,
            off_state_idle: OffState::HiZ,
        }
    }

    #[must_use]
    pub const fn clock(mut self, clock: Tim1Clock) -> Self {
        self.clock = clock;
        self
    }

    #[must_use]
    pub const fn alignment(mut self, alignment: Alignment) -> Self {
        self.alignment = alignment;
        self
    }

    #[must_use]
    pub const fn repetition(mut self, repetition: u16) -> Self {
        self.repetition = repetition;
        self
    }

    #[must_use]
    pub const fn dead_time(mut self, dead_time: DeadTime) -> Self {
        self.dead_time = dead_time;
        self
    }

    #[must_use]
    pub const fn off_state_run(mut self, state: OffState) -> Self {
        self.off_state_run = state;
        self
    }

    #[must_use]
    pub const fn off_state_idle(mut self, state: OffState) -> Self {
        self.off_state_idle = state;
        self
    }
}

/// Computes `TIM1_ARR` from `alignment` and `max_duty`.
///
/// Edge-aligned upcounting uses `ARR = max_duty - 1` so `CCR = max_duty` achieves 100% duty cycle.
/// Center-aligned modes reach 100% duty cycle at `CCR = ARR` (RM0444 §21.3.11 Fig. 137).
///
/// # Panics
///
/// Panics if `max_duty < 2` in edge-aligned mode or `max_duty < 1` in center-aligned modes.
#[must_use]
const fn tim1_arr_from_max_duty(alignment: Alignment, max_duty: u16) -> u16 {
    match alignment {
        Alignment::EdgeAligned => pwm_arr_from_max_duty(max_duty),
        Alignment::Center1 | Alignment::Center2 | Alignment::Center3 => {
            assert!(max_duty >= 1, "center-aligned PWM max_duty must be >= 1");
            max_duty
        }
    }
}

mod sealed_n {
    pub trait ComplementaryPin<TIM, CH> {
        fn setup(&mut self);
    }
}

/// Sealed marker trait for `GPIO` pins capable of outputting complementary `OCxN` on `(TIM, CH)`.
///
/// Only `CH1..CH3` expose complementary outputs on `TIM1`.
///
/// ```compile_fail
/// use stm32g0_hal::gpio::{Analog, gpioa::PA8};
/// use stm32g0_hal::pac::TIM1;
/// use stm32g0_hal::timer::{Channel1, ComplementaryPin};
/// fn assert_comp<PIN: ComplementaryPin<TIM1, Channel1>>() {}
/// assert_comp::<PA8<Analog>>();
/// ```
///
/// ```compile_fail
/// use stm32g0_hal::gpio::{Analog, gpioa::PA11};
/// use stm32g0_hal::pac::TIM1;
/// use stm32g0_hal::timer::{Channel4, ComplementaryPin};
/// fn assert_comp<PIN: ComplementaryPin<TIM1, Channel4>>() {}
/// assert_comp::<PA11<Analog>>();
/// ```
///
/// ```compile_fail
/// use stm32g0_hal::gpio::{Analog, gpiob::PB3};
/// use stm32g0_hal::pac::TIM1;
/// use stm32g0_hal::timer::{Channel1, TimerPin};
/// fn assert_primary<PIN: TimerPin<TIM1, Channel1>>() {}
/// assert_primary::<PB3<Analog>>();
/// ```
pub trait ComplementaryPin<TIM, CH>: sealed_n::ComplementaryPin<TIM, CH> {}

macro_rules! tim1_primary_pins {
    ($($CH:ident => [$(($PIN:ident, $AF:ident)),+ $(,)?]),+ $(,)?) => {
        $(
            $(
                impl<MODE> super::timers::sealed::TimerPin<TIM1, $CH> for $PIN<MODE> {
                    fn setup(&mut self) {
                        self.setup_push_pull_af(
                            AltFunction::$AF,
                            Speed::VeryHighSpeed,
                            Pull::Floating,
                        );
                    }
                }

                impl<MODE> TimerPin<TIM1, $CH> for $PIN<MODE> {}
            )+
        )+
    };
}

macro_rules! tim1_complementary_pins {
    ($($CH:ident => [$(($PIN:ident, $AF:ident)),+ $(,)?]),+ $(,)?) => {
        $(
            $(
                impl<MODE> sealed_n::ComplementaryPin<TIM1, $CH> for $PIN<MODE> {
                    fn setup(&mut self) {
                        self.setup_push_pull_af(
                            AltFunction::$AF,
                            Speed::VeryHighSpeed,
                            Pull::Floating,
                        );
                    }
                }

                impl<MODE> ComplementaryPin<TIM1, $CH> for $PIN<MODE> {}
            )+
        )+
    };
}

// DS12232 Tables 13–16 (STM32G071) & DS13560 Tables 13–19 (STM32G0B1).
tim1_primary_pins!(
    Channel1 => [(PA8, AF2), (PC8, AF2)],
    Channel2 => [(PA9, AF2), (PB3, AF1), (PC9, AF2)],
    Channel3 => [(PA10, AF2), (PB6, AF1), (PC10, AF2)],
    Channel4 => [(PA11, AF2), (PC11, AF2)],
);

#[cfg(feature = "stm32g0b1")]
tim1_primary_pins!(
    Channel1 => [(PE9, AF1)],
    Channel2 => [(PE11, AF1)],
    Channel3 => [(PE13, AF1)],
    Channel4 => [(PE14, AF1)],
);

tim1_complementary_pins!(
    Channel1 => [(PA7, AF2), (PB13, AF2), (PD2, AF2)],
    Channel2 => [(PB0, AF2), (PB14, AF2), (PD3, AF2)],
    Channel3 => [(PB1, AF2), (PB15, AF2), (PD4, AF2)],
);

#[cfg(feature = "stm32g0b1")]
tim1_complementary_pins!(
    Channel1 => [(PE8, AF1)],
    Channel2 => [(PE10, AF1)],
    Channel3 => [(PE12, AF1)],
);

fn tim1_listen(tim: &RegisterBlock, event: Tim1Event) {
    tim.dier().modify(|_, w| match event {
        Tim1Event::Update => w.uie().enabled(),
        Tim1Event::CaptureCompare1 => w.cc1ie().enabled(),
        Tim1Event::CaptureCompare2 => w.cc2ie().enabled(),
        Tim1Event::CaptureCompare3 => w.cc3ie().enabled(),
        Tim1Event::CaptureCompare4 => w.cc4ie().enabled(),
        Tim1Event::Commutation => w.comie().enabled(),
        Tim1Event::Trigger => w.tie().enabled(),
        Tim1Event::Break => w.bie().enabled(),
    });
}

fn tim1_unlisten(tim: &RegisterBlock, event: Tim1Event) {
    tim.dier().modify(|_, w| match event {
        Tim1Event::Update => w.uie().disabled(),
        Tim1Event::CaptureCompare1 => w.cc1ie().disabled(),
        Tim1Event::CaptureCompare2 => w.cc2ie().disabled(),
        Tim1Event::CaptureCompare3 => w.cc3ie().disabled(),
        Tim1Event::CaptureCompare4 => w.cc4ie().disabled(),
        Tim1Event::Commutation => w.comie().disabled(),
        Tim1Event::Trigger => w.tie().disabled(),
        Tim1Event::Break => w.bie().disabled(),
    });
}

#[must_use]
fn tim1_is_pending(tim: &RegisterBlock, event: Tim1Event) -> bool {
    let sr = tim.sr().read();
    match event {
        Tim1Event::Update => sr.uif().is_update_pending(),
        Tim1Event::CaptureCompare1 => sr.cc1if().is_match(),
        Tim1Event::CaptureCompare2 => sr.cc2if().is_match(),
        Tim1Event::CaptureCompare3 => sr.cc3if().is_match(),
        Tim1Event::CaptureCompare4 => sr.cc4if().is_match(),
        Tim1Event::Commutation => sr.comif().is_com(),
        Tim1Event::Trigger => sr.tif().is_trigger(),
        Tim1Event::Break => sr.bif().is_trigger(),
    }
}

fn tim1_unpend(tim: &RegisterBlock, event: Tim1Event) {
    tim.sr().write(|w| match event {
        Tim1Event::Update => w.uif().clear(),
        Tim1Event::CaptureCompare1 => w.cc1if().clear(),
        Tim1Event::CaptureCompare2 => w.cc2if().clear(),
        Tim1Event::CaptureCompare3 => w.cc3if().clear(),
        Tim1Event::CaptureCompare4 => w.cc4if().clear(),
        Tim1Event::Commutation => w.comif().clear(),
        Tim1Event::Trigger => w.tif().clear(),
        Tim1Event::Break => w.bif().clear(),
    });
}

#[must_use]
fn tim1_is_system_break_pending(tim: &RegisterBlock) -> bool {
    tim.sr().read().sbif().is_trigger()
}

fn tim1_clear_system_break(tim: &RegisterBlock) {
    tim.sr().write(|w| w.sbif().clear());
}

#[must_use]
fn tim1_is_break2_pending(tim: &RegisterBlock) -> bool {
    tim.sr().read().b2if().is_trigger()
}

fn tim1_clear_break2(tim: &RegisterBlock) {
    tim.sr().write(|w| w.b2if().clear());
}

fn tim1_generate_update(tim: &RegisterBlock) {
    // RM0444 §21.4.1 & §21.4.5: URS = 1 suppresses UIF, update IRQs, and DMA requests during
    // EGR.UG while still transferring shadow registers and preserving any pending hardware UIF.
    tim.cr1().modify(|_, w| w.urs().counter_only());
    tim.egr().write(|w| w.ug().update());
    tim.cr1().modify(|_, w| w.urs().any_event());
}

impl TimerExt for TIM1 {
    fn constrain(self) -> Timer<Self> {
        Timer { timer: self }
    }
}

impl Timer<TIM1> {
    /// Configures `TIM1` as an upcounter clocked from `TIMPCLK` with `prescaler` and auto-reload
    /// `limit`.
    ///
    /// # Panics
    ///
    /// Panics if `limit == 0` because a null `ARR` blocks the counter (RM0444 §21.4.13).
    pub fn upcounter(self, prescaler: u16, limit: u16, rcc: &mut Rcc) -> Counter<TIM1> {
        self.upcounter_with_clock(Tim1Clock::Timp, prescaler, limit, rcc)
    }

    /// Configures `TIM1` as an upcounter using `clock` (`TIMPCLK` or `PLLQCLK`).
    ///
    /// # Panics
    ///
    /// Panics if `limit == 0`, or if [`Tim1Clock::Pllq`] is selected while `PLLQCLK` is disabled
    /// or violates RM0444 §5.2.13.
    pub fn upcounter_with_clock(
        self,
        clock: Tim1Clock,
        prescaler: u16,
        limit: u16,
        rcc: &mut Rcc,
    ) -> Counter<TIM1> {
        assert!(limit >= 1, "timer auto-reload limit must be >= 1");

        let _ = select_tim1_clock(clock, rcc);
        TIM1::enable(rcc);
        TIM1::reset(rcc);

        self.timer.psc().write(|w| w.psc().set(prescaler));
        self.timer.arr().write(|w| w.arr().set(limit));

        // Load PSC and ARR into shadow registers before starting the counter.
        tim1_generate_update(&self.timer);

        Counter { timer: self.timer }
    }

    /// Configures `TIM1` for standard 4-channel edge-aligned PWM clocked from `TIMPCLK`.
    ///
    /// Enables `BDTR.MOE` and `CR1.CEN` permanently to match `TIM2`/`TIM3`/`TIM4` behavior.
    /// Use [`Self::advanced_pwm`] when atomic output kill (`MOE = 0`), dead-time, or
    /// complementary outputs are required.
    ///
    /// # Panics
    ///
    /// Panics if `max_duty < 2`.
    pub fn pwm(self, prescaler: u16, max_duty: u16, rcc: &mut Rcc) -> PwmChannels<TIM1> {
        let arr = pwm_arr_from_max_duty(max_duty);

        let _ = select_tim1_clock(Tim1Clock::Timp, rcc);
        TIM1::enable(rcc);
        TIM1::reset(rcc);

        self.timer.psc().write(|w| w.psc().set(prescaler));
        self.timer.cr1().modify(|_, w| w.arpe().enabled());
        self.timer.arr().write(|w| w.arr().set(arr));

        // Load PSC and ARR into shadow registers before starting the counter.
        tim1_generate_update(&self.timer);

        self.timer.bdtr().modify(|_, w| w.moe().enabled());
        self.timer.cr1().modify(|_, w| w.cen().enabled());

        PwmChannels {
            ch1: PwmChannel::new(max_duty),
            ch2: PwmChannel::new(max_duty),
            ch3: PwmChannel::new(max_duty),
            ch4: PwmChannel::new(max_duty),
        }
    }

    /// Configures `TIM1` for advanced PWM with selectable clock, alignment, repetition counter,
    /// dead-time, off-states, and optional complementary outputs.
    ///
    /// Starts the time-base counter (`CR1.CEN = 1`) while leaving main outputs disabled
    /// (`BDTR.MOE = 0`). Because `OCxPE = 1`, duty cycles written after return stay in the preload
    /// register until the next `UEV`. When `config.repetition > 0` or synchronous multi-phase
    /// startup is required, call `control.stop()`, write initial duties, call
    /// `control.generate_update()`, call `control.start()`, and then call
    /// `control.enable_outputs()`.
    ///
    /// `TIM1` continues switching when a debugger halts the core unless
    /// `DBG_APB_FZ2.DBG_TIM1_STOP` is enabled.
    ///
    /// # Panics
    ///
    /// Panics if `max_duty` is invalid for `config.alignment`, or if [`Tim1Clock::Pllq`] is
    /// selected while `PLLQCLK` is disabled or violates RM0444 §5.2.13.
    pub fn advanced_pwm(self, config: AdvancedPwmConfig, rcc: &mut Rcc) -> Tim1Pwm {
        let arr = tim1_arr_from_max_duty(config.alignment, config.max_duty);
        let kernel_clock = select_tim1_clock(config.clock, rcc);
        let moe_sync_delay_cycles = moe_sync_delay_cycles(rcc.sysclk(), kernel_clock);
        let current_ckd = config.dead_time.clock_division();

        TIM1::enable(rcc);
        TIM1::reset(rcc);

        self.timer.psc().write(|w| w.psc().set(config.prescaler));
        self.timer.arr().write(|w| w.arr().set(arr));
        self.timer.rcr().write(|w| w.rep().set(config.repetition));

        // Reset leaves DIR = 0 (upcounting) and CMS = 00; center-aligned modes only update CMS.
        self.timer.cr1().write(|w| {
            let w = w.arpe().enabled().ckd().variant(current_ckd);
            match config.alignment {
                Alignment::EdgeAligned => w.cms().edge_aligned(),
                Alignment::Center1 => w.cms().center_aligned1(),
                Alignment::Center2 => w.cms().center_aligned2(),
                Alignment::Center3 => w.cms().center_aligned3(),
            }
        });

        self.timer.bdtr().write(|w| {
            let w = w.dtg().set(config.dead_time.dtg()).moe().disabled_idle();
            let w = match config.off_state_run {
                OffState::HiZ => w.ossr().hi_z(),
                OffState::Driven => w.ossr().idle_level(),
            };
            match config.off_state_idle {
                OffState::HiZ => w.ossi().hi_z(),
                OffState::Driven => w.ossi().idle_level(),
            }
        });

        // Load PSC, ARR, and RCR into shadow registers before starting the counter.
        tim1_generate_update(&self.timer);
        self.timer.cr1().modify(|_, w| w.cen().enabled());

        Tim1Pwm {
            control: Tim1Control {
                kernel_clock,
                current_ckd,
                moe_sync_delay_cycles,
                _tim: PhantomData,
            },
            ch1: Tim1Channel::new(config.max_duty),
            ch2: Tim1Channel::new(config.max_duty),
            ch3: Tim1Channel::new(config.max_duty),
            ch4: Tim1Channel::new(config.max_duty),
        }
    }
}

impl Counter<TIM1> {
    /// Enables the counter (`TIM1_CR1.CEN = 1`).
    pub fn start(&mut self) {
        self.timer.cr1().modify(|_, w| w.cen().enabled());
    }

    /// Disables the counter (`TIM1_CR1.CEN = 0`).
    pub fn stop(&mut self) {
        self.timer.cr1().modify(|_, w| w.cen().disabled());
    }

    /// Returns the current 16-bit counter value.
    #[must_use]
    pub fn counter(&self) -> u16 {
        self.timer.cnt16().read().cnt().bits()
    }

    /// Sets the 16-bit repetition counter preload register (`TIM1_RCR`).
    ///
    /// `TIM1_RCR` is always preloaded (RM0444 §21.4.15). Call [`Self::generate_update`] before
    /// [`Self::start`] if the new count must apply to the very first cycle.
    pub fn set_repetition(&mut self, rep: u16) {
        self.timer.rcr().write(|w| w.rep().set(rep));
    }

    /// Triggers a software update event (`EGR.UG = 1`) to load `PSC`, `ARR`, and `RCR` preload
    /// registers immediately without setting `SR.UIF` or triggering an update interrupt.
    ///
    /// Temporarily sets `CR1.URS = CounterOnly` around `EGR.UG` so any concurrently pending
    /// hardware `UIF` is preserved.
    pub fn generate_update(&mut self) {
        tim1_generate_update(&self.timer);
    }

    /// Unmasks `event` in `TIM1_DIER`.
    pub fn listen(&mut self, event: Tim1Event) {
        tim1_listen(&self.timer, event);
    }

    /// Masks `event` in `TIM1_DIER`.
    pub fn unlisten(&mut self, event: Tim1Event) {
        tim1_unlisten(&self.timer, event);
    }

    /// Reports whether `event` is pending in `TIM1_SR`.
    #[must_use]
    pub fn is_pending(&self, event: Tim1Event) -> bool {
        tim1_is_pending(&self.timer, event)
    }

    /// Clears a pending `event` flag in `TIM1_SR`.
    pub fn unpend(&mut self, event: Tim1Event) {
        tim1_unpend(&self.timer, event);
    }

    /// Reports whether the system break flag (`SR.SBIF`) is pending.
    #[must_use]
    pub fn is_system_break_pending(&self) -> bool {
        tim1_is_system_break_pending(&self.timer)
    }

    /// Clears the system break flag (`SR.SBIF`), which must be cleared to restart PWM operation
    /// after a system break (RM0444 §21.4.5).
    pub fn clear_system_break(&mut self) {
        tim1_clear_system_break(&self.timer);
    }

    /// Reports whether the break 2 flag (`SR.B2IF`) is pending.
    ///
    /// `B2IF` only asserts when Break 2 is enabled (`BDTR.BK2E` or software `EGR.B2G`).
    #[must_use]
    pub fn is_break2_pending(&self) -> bool {
        tim1_is_break2_pending(&self.timer)
    }

    /// Clears the break 2 flag (`SR.B2IF`).
    ///
    /// `B2IF` only asserts when Break 2 is enabled (`BDTR.BK2E` or software `EGR.B2G`).
    pub fn clear_break2(&mut self) {
        tim1_clear_break2(&self.timer);
    }
}

/// Pre-split advanced `TIM1` PWM bundle returned by [`Timer<TIM1>::advanced_pwm`].
#[derive(Debug)]
pub struct Tim1Pwm {
    pub control: Tim1Control,
    pub ch1: Tim1Channel<Channel1>,
    pub ch2: Tim1Channel<Channel2>,
    pub ch3: Tim1Channel<Channel3>,
    pub ch4: Tim1Channel<Channel4>,
}

/// Timer-global control handle for an active [`Tim1Pwm`] instance.
#[derive(Debug)]
pub struct Tim1Control {
    kernel_clock: HertzU32,
    current_ckd: ClockDivision,
    moe_sync_delay_cycles: u32,
    _tim: PhantomData<TIM1>,
}

impl Tim1Control {
    #[inline]
    fn regs() -> &'static RegisterBlock {
        // SAFETY: `Timer::advanced_pwm` consumed `TIM1`. `Tim1Control` exclusively owns `CR1`,
        // `BDTR`, `DIER`, `RCR`, `EGR`, and `SR`; `CCER`, `CR2`, and `CCMRx` are shared only with
        // channel handles and are always modified inside `critical_section::with`.
        #[allow(unsafe_code)]
        unsafe {
            &(*TIM1::ptr())
        }
    }

    /// Enables all configured output channels (`BDTR.MOE = 1`).
    ///
    /// Waits for `BDTR.MOE` resynchronization (RM0444 §21.3.16) so subsequent reads via
    /// [`Self::outputs_enabled`] or `BDTR` modifications observe the updated bit.
    pub fn enable_outputs(&mut self) {
        Self::regs().bdtr().modify(|_, w| w.moe().enabled());
        crate::rcc::delay_sysclk_cycles(self.moe_sync_delay_cycles);
    }

    /// Disables all output channels or forces them to idle level depending on `OSSI`
    /// (`BDTR.MOE = 0`).
    ///
    /// Waits for `BDTR.MOE` resynchronization (RM0444 §21.3.16) so subsequent reads via
    /// [`Self::outputs_enabled`] or `BDTR` modifications never observe a stale `MOE = 1`.
    pub fn disable_outputs(&mut self) {
        Self::regs().bdtr().modify(|_, w| w.moe().disabled_idle());
        crate::rcc::delay_sysclk_cycles(self.moe_sync_delay_cycles);
    }

    /// Reports whether `BDTR.MOE` is currently set.
    #[must_use]
    pub fn outputs_enabled(&self) -> bool {
        Self::regs().bdtr().read().moe().is_enabled()
    }

    /// Enables the counter (`CR1.CEN = 1`).
    pub fn start(&mut self) {
        Self::regs().cr1().modify(|_, w| w.cen().enabled());
    }

    /// Disables the counter (`CR1.CEN = 0`).
    ///
    /// Halting `CEN` freezes active PWM outputs at their current DC level while `BDTR.MOE == 1`.
    /// Call [`Self::disable_outputs`] first to de-energize outputs safely.
    pub fn stop(&mut self) {
        Self::regs().cr1().modify(|_, w| w.cen().disabled());
    }

    /// Triggers a software update event (`EGR.UG = 1`) to transfer preloaded `PSC`, `ARR`, `RCR`,
    /// and `CCRx` registers into shadow registers immediately without setting `SR.UIF` or
    /// triggering an update interrupt.
    ///
    /// Temporarily sets `CR1.URS = CounterOnly` around `EGR.UG` so any concurrently pending
    /// hardware `UIF` is preserved.
    pub fn generate_update(&mut self) {
        tim1_generate_update(Self::regs());
    }

    /// Sets the 16-bit repetition counter preload register (`TIM1_RCR`).
    ///
    /// In center-aligned modes, `RCR` decrements on both overflow and underflow (`2 * N - 1` for
    /// `N` full PWM periods) and gates `CCR` preload transfers (RM0444 §21.3.3).
    pub fn set_repetition(&mut self, rep: u16) {
        Self::regs().rcr().write(|w| w.rep().set(rep));
    }

    /// Updates `CR1.CKD` and `BDTR.DTG` to apply a new [`DeadTime`].
    ///
    /// Orders the two writes so the intermediate hardware dead-time never drops below
    /// `min(old, new)`. Preemption between the two writes is safe because that intermediate bound
    /// still holds. Changing `CKD` also updates `f_DTS` used by digital input filters.
    ///
    /// Because `BKE` and `BK2E` remain disabled in this driver version, `BDTR.modify` cannot race
    /// against an application break clearing `MOE`.
    pub fn set_dead_time(&mut self, dead_time: DeadTime) {
        let tim = Self::regs();
        let new_ckd = dead_time.clock_division();
        let new_dtg = dead_time.dtg();

        match dead_time_write_order(self.current_ckd, new_ckd) {
            DeadTimeWriteOrder::DtgOnly => {
                tim.bdtr().modify(|_, w| w.dtg().set(new_dtg));
            }
            DeadTimeWriteOrder::CkdThenDtg => {
                tim.cr1().modify(|_, w| w.ckd().variant(new_ckd));
                tim.bdtr().modify(|_, w| w.dtg().set(new_dtg));
            }
            DeadTimeWriteOrder::DtgThenCkd => {
                tim.bdtr().modify(|_, w| w.dtg().set(new_dtg));
                tim.cr1().modify(|_, w| w.ckd().variant(new_ckd));
            }
        }
        self.current_ckd = new_ckd;
    }

    /// Returns the resolved `TIM1` kernel clock frequency (`TIMPCLK` or `PLLQCLK`).
    #[must_use]
    pub fn kernel_clock(&self) -> HertzU32 {
        self.kernel_clock
    }

    /// Unmasks `event` in `TIM1_DIER`.
    pub fn listen(&mut self, event: Tim1Event) {
        tim1_listen(Self::regs(), event);
    }

    /// Masks `event` in `TIM1_DIER`.
    pub fn unlisten(&mut self, event: Tim1Event) {
        tim1_unlisten(Self::regs(), event);
    }

    /// Reports whether `event` is pending in `TIM1_SR`.
    #[must_use]
    pub fn is_pending(&self, event: Tim1Event) -> bool {
        tim1_is_pending(Self::regs(), event)
    }

    /// Clears a pending `event` flag in `TIM1_SR`.
    pub fn unpend(&mut self, event: Tim1Event) {
        tim1_unpend(Self::regs(), event);
    }

    /// Reports whether the system break flag (`SR.SBIF`) is pending.
    #[must_use]
    pub fn is_system_break_pending(&self) -> bool {
        tim1_is_system_break_pending(Self::regs())
    }

    /// Clears the system break flag (`SR.SBIF`), which must be cleared to restart PWM operation
    /// after a system break (RM0444 §21.4.5).
    pub fn clear_system_break(&mut self) {
        tim1_clear_system_break(Self::regs());
    }

    /// Reports whether the break 2 flag (`SR.B2IF`) is pending.
    ///
    /// `B2IF` only asserts when Break 2 is enabled (`BDTR.BK2E` or software `EGR.B2G`).
    #[must_use]
    pub fn is_break2_pending(&self) -> bool {
        tim1_is_break2_pending(Self::regs())
    }

    /// Clears the break 2 flag (`SR.B2IF`).
    ///
    /// `B2IF` only asserts when Break 2 is enabled (`BDTR.BK2E` or software `EGR.B2G`).
    pub fn clear_break2(&mut self) {
        tim1_clear_break2(Self::regs());
    }
}

/// Unbound advanced PWM channel handle owning `TIM1` channel `CH`.
#[derive(Debug)]
pub struct Tim1Channel<CH> {
    max_duty: u16,
    _tim: PhantomData<TIM1>,
    _ch: PhantomData<CH>,
}

impl<CH> Tim1Channel<CH> {
    const fn new(max_duty: u16) -> Self {
        Self {
            max_duty,
            _tim: PhantomData,
            _ch: PhantomData,
        }
    }
}

/// Owned primary `TIM1` PWM output returned by [`Tim1Channel::bind_pin`].
///
/// `SetDutyCycle` updates remain strictly preloaded (`OCxPE = 1`) until the next `UEV`, unlike
/// standard [`PwmPin`], which bypasses preload for `0` and `max_duty`.
#[derive(Debug)]
pub struct Tim1PwmPin<CH, PIN> {
    max_duty: u16,
    _pin: PIN,
    _tim: PhantomData<TIM1>,
    _ch: PhantomData<CH>,
}

impl<CH, PIN> embedded_hal::pwm::ErrorType for Tim1PwmPin<CH, PIN> {
    type Error = !;
}

/// Owned complementary `TIM1` PWM output pair returned by [`Tim1Channel::bind_complementary`].
///
/// `SetDutyCycle` updates remain strictly preloaded (`OCxPE = 1`) until the next `UEV`, unlike
/// standard [`PwmPin`], which bypasses preload for `0` and `max_duty`.
#[derive(Debug)]
pub struct Tim1ComplementaryPin<CH, PIN, PinN> {
    max_duty: u16,
    _pin: PIN,
    _pin_n: PinN,
    _tim: PhantomData<TIM1>,
    _ch: PhantomData<CH>,
}

impl<CH, PIN, PinN> embedded_hal::pwm::ErrorType for Tim1ComplementaryPin<CH, PIN, PinN> {
    type Error = !;
}

macro_rules! tim1_standard_pwm_channels {
    ($($CH:ident => $CCR:ident, $ENBIT:ident, $CCMR:ident, $CCS:ident, $MODE:ident, $PE:ident),+ $(,)?) => {
        $(
            impl PwmChannel<TIM1, $CH> {
                /// Configures channel `CH` in PWM Mode 1 with `CCR = 0`, enables `CCxE`, and
                /// switches `pin` to its timer alternate function without a Hi-Z window.
                pub fn bind_pin<PIN>(self, mut pin: PIN) -> PwmPin<TIM1, $CH, PIN>
                where
                    PIN: TimerPin<TIM1, $CH>,
                {
                    // SAFETY: `Timer::pwm` consumed `TIM1`, this handle uniquely owns `$CH`,
                    // and shared `CCER`/`CCMRx` updates execute inside a critical section.
                    #[allow(unsafe_code)]
                    let tim = unsafe { &(*TIM1::ptr()) };

                    critical_section::with(|_| {
                        tim.ccer().modify(|_, w| w.$ENBIT().disabled());
                        tim.$CCMR().modify(|_, w| {
                            w.$CCS().output().$MODE().pwm_mode1().$PE().enabled()
                        });
                    });

                    // Preload CCR = 0 and enable CCxE before switching the pin AF to avoid
                    // both an initial output pulse and a floating Hi-Z window.
                    tim.$CCR().write(|w| w.ccr().set(0u16));
                    critical_section::with(|_| {
                        tim.ccer().modify(|_, w| w.$ENBIT().enabled());
                    });
                    pin.setup();

                    PwmPin::new(self.max_duty, pin)
                }

                /// Writes `duty` (clamped to `0..=max_duty`) to `CCRx`, bypassing preload when
                /// `duty` is `0` or `max_duty`.
                ///
                /// Returns `true` if the bypass ran so the caller can issue a `dsb()` barrier.
                fn write_duty_reg(tim: &RegisterBlock, duty: u16, max_duty: u16) -> bool {
                    let clamped = clamp_duty(duty, max_duty);
                    // Always write CCR while OCxPE = 1 first so a stale pending preload value
                    // cannot leak into the active shadow register when OCxPE clears
                    // (RM0444 §21.4.16).
                    tim.$CCR().write(|w| w.ccr().set(clamped));
                    if clamped == 0 || clamped == max_duty {
                        // Bypass preload for full-off and full-on so the output latches before
                        // WFI can stop the timer clock in Stop mode.
                        critical_section::with(|_| {
                            tim.$CCMR().modify(|_, w| w.$PE().disabled());
                            tim.$CCR().write(|w| w.ccr().set(clamped));
                            tim.$CCMR().modify(|_, w| w.$PE().enabled());
                        });
                        let _ = tim.$CCR().read();
                        return true;
                    }
                    false
                }
            }

            impl<PIN> PwmPin<TIM1, $CH, PIN> {
                /// Enables the channel output (`CCxE = 1`).
                pub fn enable(&mut self) {
                    // SAFETY: This handle uniquely owns `$CH`, and `CCER` updates are serialized.
                    #[allow(unsafe_code)]
                    let tim = unsafe { &(*TIM1::ptr()) };
                    critical_section::with(|_| {
                        tim.ccer().modify(|_, w| w.$ENBIT().enabled());
                    });
                }

                /// Disables the channel output (`CCxE = 0`).
                pub fn disable(&mut self) {
                    // SAFETY: This handle uniquely owns `$CH`, and `CCER` updates are serialized.
                    #[allow(unsafe_code)]
                    let tim = unsafe { &(*TIM1::ptr()) };
                    critical_section::with(|_| {
                        tim.ccer().modify(|_, w| w.$ENBIT().disabled());
                    });
                }
            }

            impl<PIN> embedded_hal::pwm::SetDutyCycle for PwmPin<TIM1, $CH, PIN> {
                fn max_duty_cycle(&self) -> u16 {
                    self.max_duty
                }

                fn set_duty_cycle(&mut self, duty: u16) -> Result<(), Self::Error> {
                    // SAFETY: `CCRx` belongs exclusively to this channel handle, and shared
                    // `CCMRx` preload toggles are serialized inside a critical section.
                    #[allow(unsafe_code)]
                    let tim = unsafe { &(*TIM1::ptr()) };
                    if PwmChannel::<TIM1, $CH>::write_duty_reg(tim, duty, self.max_duty) {
                        cortex_m::asm::dsb();
                    }
                    Ok(())
                }
            }
        )+
    };
}

macro_rules! tim1_advanced_channels {
    ($($CH:ident => $CCR:ident, $ENBIT:ident, $POLBIT:ident, $OIS:ident, $CCMR:ident, $CCS:ident, $MODE:ident, $PE:ident),+ $(,)?) => {
        $(
            impl Tim1Channel<$CH> {
                /// Configures the primary output in PWM Mode 1 with `CCR = 0`, applies polarity
                /// and idle state from `config`, enables `CCxE`, and switches `pin` to its
                /// alternate function (without a Hi-Z window when `off_state_idle ==
                /// OffState::Driven` or `MOE == 1`).
                pub fn bind_pin<PIN>(
                    self,
                    mut pin: PIN,
                    config: OutputConfig,
                ) -> Tim1PwmPin<$CH, PIN>
                where
                    PIN: TimerPin<TIM1, $CH>,
                {
                    // SAFETY: `Timer::advanced_pwm` consumed `TIM1`, this handle uniquely owns
                    // `$CH`, and shared `CCER`/`CR2`/`CCMRx` RMWs run in a critical section.
                    #[allow(unsafe_code)]
                    let tim = unsafe { &(*TIM1::ptr()) };

                    critical_section::with(|_| {
                        tim.ccer().modify(|_, w| {
                            let w = w.$ENBIT().disabled();
                            match config.polarity {
                                OutputPolarity::ActiveHigh => w.$POLBIT().rising_edge(),
                                OutputPolarity::ActiveLow => w.$POLBIT().falling_edge(),
                            }
                        });
                        tim.cr2().modify(|_, w| match config.idle_level {
                            IdleLevel::Low => w.$OIS().reset(),
                            IdleLevel::High => w.$OIS().set_(),
                        });
                        tim.$CCMR().modify(|_, w| {
                            w.$CCS().output().$MODE().pwm_mode1().$PE().enabled()
                        });
                    });

                    // Preload CCR = 0 and enable CCxE before switching the pin AF so pre-driven
                    // pins hand off cleanly without floating Hi-Z (RM0444 Table 120).
                    tim.$CCR().write(|w| w.ccr().set(0u16));
                    critical_section::with(|_| {
                        tim.ccer().modify(|_, w| w.$ENBIT().enabled());
                    });
                    pin.setup();

                    Tim1PwmPin {
                        max_duty: self.max_duty,
                        _pin: pin,
                        _tim: PhantomData,
                        _ch: PhantomData,
                    }
                }
            }

            impl<PIN> Tim1PwmPin<$CH, PIN> {
                /// Enables the channel output (`CCxE = 1`).
                pub fn enable(&mut self) {
                    // SAFETY: This handle uniquely owns `$CH`, and `CCER` updates are serialized.
                    #[allow(unsafe_code)]
                    let tim = unsafe { &(*TIM1::ptr()) };
                    critical_section::with(|_| {
                        tim.ccer().modify(|_, w| w.$ENBIT().enabled());
                    });
                }

                /// Disables the channel output (`CCxE = 0`).
                pub fn disable(&mut self) {
                    // SAFETY: This handle uniquely owns `$CH`, and `CCER` updates are serialized.
                    #[allow(unsafe_code)]
                    let tim = unsafe { &(*TIM1::ptr()) };
                    critical_section::with(|_| {
                        tim.ccer().modify(|_, w| w.$ENBIT().disabled());
                    });
                }
            }

            impl<PIN> embedded_hal::pwm::SetDutyCycle for Tim1PwmPin<$CH, PIN> {
                fn max_duty_cycle(&self) -> u16 {
                    self.max_duty
                }

                fn set_duty_cycle(&mut self, duty: u16) -> Result<(), Self::Error> {
                    let clamped = clamp_duty(duty, self.max_duty);
                    // SAFETY: `CCRx` belongs exclusively to this channel handle.
                    #[allow(unsafe_code)]
                    let tim = unsafe { &(*TIM1::ptr()) };
                    tim.$CCR().write(|w| w.ccr().set(clamped));
                    Ok(())
                }
            }
        )+
    };
}

macro_rules! tim1_complementary_channels {
    ($($CH:ident => $CCR:ident, $ENBIT:ident, $POLBIT:ident, $NENBIT:ident, $NPOLBIT:ident, $OIS:ident, $OISN:ident, $CCMR:ident, $CCS:ident, $MODE:ident, $PE:ident),+ $(,)?) => {
        $(
            impl Tim1Channel<$CH> {
                /// Configures a complementary `CHx`/`CHxN` pair in PWM Mode 1 with `CCR = 0`,
                /// applies polarity and idle levels from `config`, enables `CCxE` and `CCxNE`
                /// atomically, and switches both pins to their alternate functions (without a Hi-Z
                /// window when `off_state_idle == OffState::Driven` or `MOE == 1`).
                ///
                /// Rejects dual-active idle configurations unconditionally, even when
                /// `off_state_idle` is [`OffState::HiZ`].
                ///
                /// # Panics
                ///
                /// Panics if both outputs in `config` are active in idle state (RM0444 §21.3.16).
                pub fn bind_complementary<PIN, PinN>(
                    self,
                    mut pin: PIN,
                    mut pin_n: PinN,
                    config: ComplementaryConfig,
                ) -> Tim1ComplementaryPin<$CH, PIN, PinN>
                where
                    PIN: TimerPin<TIM1, $CH>,
                    PinN: ComplementaryPin<TIM1, $CH>,
                {
                    assert!(
                        !(config.primary.is_idle_active() && config.complementary.is_idle_active()),
                        "TIM1 complementary outputs cannot both be active in idle state (RM0444 §21.3.16)"
                    );

                    // SAFETY: `Timer::advanced_pwm` consumed `TIM1`, this handle uniquely owns
                    // `$CH` and its complementary output, and shared RMWs run in a critical section.
                    #[allow(unsafe_code)]
                    let tim = unsafe { &(*TIM1::ptr()) };

                    critical_section::with(|_| {
                        tim.ccer().modify(|_, w| {
                            let w = w.$ENBIT().disabled().$NENBIT().disabled();
                            let w = match config.primary.polarity {
                                OutputPolarity::ActiveHigh => w.$POLBIT().rising_edge(),
                                OutputPolarity::ActiveLow => w.$POLBIT().falling_edge(),
                            };
                            match config.complementary.polarity {
                                OutputPolarity::ActiveHigh => w.$NPOLBIT().active_high(),
                                OutputPolarity::ActiveLow => w.$NPOLBIT().active_low(),
                            }
                        });
                        tim.cr2().modify(|_, w| {
                            let w = match config.primary.idle_level {
                                IdleLevel::Low => w.$OIS().reset(),
                                IdleLevel::High => w.$OIS().set_(),
                            };
                            match config.complementary.idle_level {
                                IdleLevel::Low => w.$OISN().reset(),
                                IdleLevel::High => w.$OISN().set_(),
                            }
                        });
                        tim.$CCMR().modify(|_, w| {
                            w.$CCS().output().$MODE().pwm_mode1().$PE().enabled()
                        });
                    });

                    // Preload CCR = 0 and enable CCxE + CCxNE atomically before switching pin AFs
                    // so pre-driven pins hand off cleanly without floating Hi-Z (RM0444 Table 120).
                    tim.$CCR().write(|w| w.ccr().set(0u16));
                    critical_section::with(|_| {
                        tim.ccer()
                            .modify(|_, w| w.$ENBIT().enabled().$NENBIT().enabled());
                    });
                    pin.setup();
                    pin_n.setup();

                    Tim1ComplementaryPin {
                        max_duty: self.max_duty,
                        _pin: pin,
                        _pin_n: pin_n,
                        _tim: PhantomData,
                        _ch: PhantomData,
                    }
                }
            }

            impl<PIN, PinN> Tim1ComplementaryPin<$CH, PIN, PinN> {
                /// Enables both primary and complementary outputs atomically (`CCxE = 1`,
                /// `CCxNE = 1`).
                pub fn enable(&mut self) {
                    // SAFETY: This handle uniquely owns `$CH`, and `CCER` updates are serialized.
                    #[allow(unsafe_code)]
                    let tim = unsafe { &(*TIM1::ptr()) };
                    critical_section::with(|_| {
                        tim.ccer()
                            .modify(|_, w| w.$ENBIT().enabled().$NENBIT().enabled());
                    });
                }

                /// Disables both primary and complementary outputs atomically (`CCxE = 0`,
                /// `CCxNE = 0`).
                pub fn disable(&mut self) {
                    // SAFETY: This handle uniquely owns `$CH`, and `CCER` updates are serialized.
                    #[allow(unsafe_code)]
                    let tim = unsafe { &(*TIM1::ptr()) };
                    critical_section::with(|_| {
                        tim.ccer()
                            .modify(|_, w| w.$ENBIT().disabled().$NENBIT().disabled());
                    });
                }
            }

            impl<PIN, PinN> embedded_hal::pwm::SetDutyCycle for Tim1ComplementaryPin<$CH, PIN, PinN> {
                fn max_duty_cycle(&self) -> u16 {
                    self.max_duty
                }

                fn set_duty_cycle(&mut self, duty: u16) -> Result<(), Self::Error> {
                    let clamped = clamp_duty(duty, self.max_duty);
                    // SAFETY: `CCRx` belongs exclusively to this channel handle.
                    #[allow(unsafe_code)]
                    let tim = unsafe { &(*TIM1::ptr()) };
                    tim.$CCR().write(|w| w.ccr().set(clamped));
                    Ok(())
                }
            }
        )+
    };
}

tim1_standard_pwm_channels!(
    Channel1 => ccr1, cc1e, ccmr1_output, cc1s, oc1m, oc1pe,
    Channel2 => ccr2, cc2e, ccmr1_output, cc2s, oc2m, oc2pe,
    Channel3 => ccr3, cc3e, ccmr2_output, cc3s, oc3m, oc3pe,
    Channel4 => ccr4, cc4e, ccmr2_output, cc4s, oc4m, oc4pe,
);

tim1_advanced_channels!(
    Channel1 => ccr1, cc1e, cc1p, ois1, ccmr1_output, cc1s, oc1m, oc1pe,
    Channel2 => ccr2, cc2e, cc2p, ois2, ccmr1_output, cc2s, oc2m, oc2pe,
    Channel3 => ccr3, cc3e, cc3p, ois3, ccmr2_output, cc3s, oc3m, oc3pe,
    Channel4 => ccr4, cc4e, cc4p, ois4, ccmr2_output, cc4s, oc4m, oc4pe,
);

tim1_complementary_channels!(
    Channel1 => ccr1, cc1e, cc1p, cc1ne, cc1np, ois1, ois1n, ccmr1_output, cc1s, oc1m, oc1pe,
    Channel2 => ccr2, cc2e, cc2p, cc2ne, cc2np, ois2, ois2n, ccmr1_output, cc2s, oc2m, oc2pe,
    Channel3 => ccr3, cc3e, cc3p, cc3ne, cc3np, ois3, ois3n, ccmr2_output, cc3s, oc3m, oc3pe,
);

#[cfg(test)]
mod tests {
    use core::mem::MaybeUninit;

    use super::*;
    use crate::gpio::{Alternate, Analog, Floating, Input, Output, PushPull};
    use embedded_hal::pwm::SetDutyCycle;

    /// Independent RM0444 §21.4.20 DTG formula so tests do not share `decode_dtg_dts_ticks`.
    fn rm0444_dead_time_ticks(ckd: ClockDivision, dtg: u8) -> u16 {
        let t_dts = match ckd {
            ClockDivision::Div1 => 1u16,
            ClockDivision::Div2 => 2u16,
            ClockDivision::Div4 => 4u16,
        };
        let dts_count = match dtg >> 5 {
            0b000..=0b011 => u16::from(dtg),
            0b100..=0b101 => (64 + u16::from(dtg & 0b0011_1111)) * 2,
            0b110 => (32 + u16::from(dtg & 0b0001_1111)) * 8,
            _ => (32 + u16::from(dtg & 0b0001_1111)) * 16,
        };
        dts_count * t_dts
    }

    #[test]
    fn test_dead_time_key_boundaries() {
        assert_eq!(DeadTime::from_ticks(0), DeadTime::ZERO);

        let dt127 = DeadTime::from_ticks(127);
        assert_eq!(dt127.clock_division(), ClockDivision::Div1);
        assert_eq!(dt127.dtg(), 127);
        assert_eq!(dt127.actual_ticks(), 127);

        let dt128 = DeadTime::from_ticks(128);
        assert_eq!(dt128.clock_division(), ClockDivision::Div1);
        assert_eq!(dt128.dtg(), 0x80);
        assert_eq!(dt128.actual_ticks(), 128);

        let dt254 = DeadTime::from_ticks(254);
        assert_eq!(dt254.clock_division(), ClockDivision::Div1);
        assert_eq!(dt254.dtg(), 0xBF);
        assert_eq!(dt254.actual_ticks(), 254);

        let dt255 = DeadTime::from_ticks(255);
        assert_eq!(dt255.clock_division(), ClockDivision::Div1);
        assert_eq!(dt255.dtg(), 0xC0);
        assert_eq!(dt255.actual_ticks(), 256);

        // Div2 hits 260 exactly (DTG = 0x81 => (64 + 1) * 2 * 2 = 260), beating Div1's 264.
        let dt260 = DeadTime::from_ticks(260);
        assert_eq!(dt260.clock_division(), ClockDivision::Div2);
        assert_eq!(dt260.dtg(), 0x81);
        assert_eq!(dt260.actual_ticks(), 260);

        // Range 3 -> Range 4 boundary on Div1: 504 (0xDF), 505 -> 508 via Div2 (0xBF, beating
        // Div1's 512), raw Div1 0xE0 = 512, and 1008 (Div1, 0xFF).
        let dt504 = DeadTime::from_ticks(504);
        assert_eq!(dt504.clock_division(), ClockDivision::Div1);
        assert_eq!(dt504.dtg(), 0xDF);
        assert_eq!(dt504.actual_ticks(), 504);

        let dt505 = DeadTime::from_ticks(505);
        assert_eq!(dt505.clock_division(), ClockDivision::Div2);
        assert_eq!(dt505.dtg(), 0xBF);
        assert_eq!(dt505.actual_ticks(), 508);

        let dt512_raw = DeadTime::from_raw(ClockDivision::Div1, 0xE0);
        assert_eq!(dt512_raw.actual_ticks(), 512);

        // Div4 hits 520 exactly (DTG = 0x81 => (64 + 1) * 2 * 4 = 520), beating Div1's 528.
        let dt520 = DeadTime::from_ticks(520);
        assert_eq!(dt520.clock_division(), ClockDivision::Div4);
        assert_eq!(dt520.dtg(), 0x81);
        assert_eq!(dt520.actual_ticks(), 520);

        let dt1008 = DeadTime::from_ticks(1008);
        assert_eq!(dt1008.clock_division(), ClockDivision::Div1);
        assert_eq!(dt1008.dtg(), 0xFF);
        assert_eq!(dt1008.actual_ticks(), 1008);

        let dt_max = DeadTime::from_ticks(DeadTime::MAX_TICKS);
        assert_eq!(dt_max.clock_division(), ClockDivision::Div4);
        assert_eq!(dt_max.dtg(), 0xFF);
        assert_eq!(dt_max.actual_ticks(), 4032);

        assert_eq!(DeadTime::try_from_ticks(DeadTime::MAX_TICKS + 1), None);
    }

    #[test]
    fn test_dead_time_exhaustive_optimality() {
        let all_ckds = [
            ClockDivision::Div1,
            ClockDivision::Div2,
            ClockDivision::Div4,
        ];

        for ticks in 0..=DeadTime::MAX_TICKS {
            let encoded = DeadTime::try_from_ticks(ticks).expect("within MAX_TICKS");
            let roundtrip = DeadTime::from_raw(encoded.clock_division(), encoded.dtg());
            assert_eq!(encoded, roundtrip);
            assert!(encoded.actual_ticks() >= ticks);

            let mut best_actual = u16::MAX;
            let mut best_ckd = ClockDivision::Div1;
            for ckd in all_ckds {
                for dtg in 0u8..=u8::MAX {
                    let actual = rm0444_dead_time_ticks(ckd, dtg);
                    if actual >= ticks && actual < best_actual {
                        best_actual = actual;
                        best_ckd = ckd;
                    }
                }
            }

            assert_eq!(encoded.actual_ticks(), best_actual, "ticks={ticks}");
            assert_eq!(encoded.clock_division(), best_ckd, "ticks={ticks}");
        }
    }

    #[test]
    fn test_dead_time_write_order_exhaustive() {
        let all_ckds = [
            ClockDivision::Div1,
            ClockDivision::Div2,
            ClockDivision::Div4,
        ];

        for old_ckd in all_ckds {
            for old_dtg in 0u8..=u8::MAX {
                let old_ticks = rm0444_dead_time_ticks(old_ckd, old_dtg);
                for new_ckd in all_ckds {
                    let order = dead_time_write_order(old_ckd, new_ckd);
                    for new_dtg in 0u8..=u8::MAX {
                        let new_ticks = rm0444_dead_time_ticks(new_ckd, new_dtg);
                        let min_bound = old_ticks.min(new_ticks);
                        let intermediate = match order {
                            DeadTimeWriteOrder::DtgOnly => {
                                assert_eq!(old_ckd, new_ckd);
                                new_ticks
                            }
                            DeadTimeWriteOrder::CkdThenDtg => {
                                rm0444_dead_time_ticks(new_ckd, old_dtg)
                            }
                            DeadTimeWriteOrder::DtgThenCkd => {
                                rm0444_dead_time_ticks(old_ckd, new_dtg)
                            }
                        };
                        assert!(
                            intermediate >= min_bound,
                            "({old_ckd:?}, {old_dtg}) -> ({new_ckd:?}, {new_dtg}): \
                             intermediate {intermediate} < min({old_ticks}, {new_ticks})"
                        );
                    }
                }
            }
        }
    }

    #[test]
    #[should_panic(expected = "TIM1 dead time must be <= 4032")]
    fn test_dead_time_overflow_panics() {
        let _ = DeadTime::from_ticks(DeadTime::MAX_TICKS + 1);
    }

    #[test]
    fn test_moe_sync_delay_cycles() {
        assert_eq!(
            moe_sync_delay_cycles(HertzU32::MHz(64), HertzU32::MHz(128)),
            3
        );
        assert_eq!(
            moe_sync_delay_cycles(HertzU32::MHz(64), HertzU32::MHz(64)),
            3
        );
        assert_eq!(
            moe_sync_delay_cycles(HertzU32::MHz(64), HertzU32::MHz(32)),
            6
        );
        // PPRE = Div16 -> TIMPCLK = 2 * PCLK = SYSCLK / 8 -> 24 SYSCLK cycles.
        assert_eq!(
            moe_sync_delay_cycles(HertzU32::MHz(64), HertzU32::MHz(8)),
            24
        );
    }

    #[test]
    fn test_complementary_config_valid_and_dual_active_panics() {
        let _ = ComplementaryConfig::new(
            OutputConfig::new(OutputPolarity::ActiveHigh, IdleLevel::Low),
            OutputConfig::new(OutputPolarity::ActiveHigh, IdleLevel::Low),
        );
        let _ = ComplementaryConfig::new(
            OutputConfig::new(OutputPolarity::ActiveLow, IdleLevel::High),
            OutputConfig::new(OutputPolarity::ActiveLow, IdleLevel::High),
        );
        let _ = ComplementaryConfig::new(
            OutputConfig::new(OutputPolarity::ActiveHigh, IdleLevel::High),
            OutputConfig::new(OutputPolarity::ActiveHigh, IdleLevel::Low),
        );
    }

    #[test]
    #[should_panic(expected = "TIM1 complementary outputs cannot both be active in idle state")]
    fn test_complementary_config_dual_active_high_panics() {
        let _ = ComplementaryConfig::new(
            OutputConfig::new(OutputPolarity::ActiveHigh, IdleLevel::High),
            OutputConfig::new(OutputPolarity::ActiveHigh, IdleLevel::High),
        );
    }

    #[test]
    #[should_panic(expected = "TIM1 complementary outputs cannot both be active in idle state")]
    fn test_complementary_config_dual_active_low_panics() {
        let _ = ComplementaryConfig::new(
            OutputConfig::new(OutputPolarity::ActiveLow, IdleLevel::Low),
            OutputConfig::new(OutputPolarity::ActiveLow, IdleLevel::Low),
        );
    }

    #[test]
    fn test_tim1_arr_from_max_duty_valid() {
        assert_eq!(tim1_arr_from_max_duty(Alignment::EdgeAligned, 2), 1);
        assert_eq!(tim1_arr_from_max_duty(Alignment::EdgeAligned, 100), 99);
        assert_eq!(tim1_arr_from_max_duty(Alignment::Center1, 1), 1);
        assert_eq!(tim1_arr_from_max_duty(Alignment::Center2, 1000), 1000);
        assert_eq!(
            tim1_arr_from_max_duty(Alignment::Center3, u16::MAX),
            u16::MAX
        );
    }

    #[test]
    #[should_panic(expected = "PWM max_duty must be >= 2")]
    fn test_tim1_arr_edge_one_panics() {
        let _ = tim1_arr_from_max_duty(Alignment::EdgeAligned, 1);
    }

    #[test]
    #[should_panic(expected = "center-aligned PWM max_duty must be >= 1")]
    fn test_tim1_arr_center_zero_panics() {
        let _ = tim1_arr_from_max_duty(Alignment::Center1, 0);
    }

    #[test]
    fn test_advanced_pwm_config_defaults_and_builders() {
        let default = AdvancedPwmConfig::new(3, 1000);
        assert_eq!(default.clock, Tim1Clock::Timp);
        assert_eq!(default.prescaler, 3);
        assert_eq!(default.max_duty, 1000);
        assert_eq!(default.alignment, Alignment::EdgeAligned);
        assert_eq!(default.repetition, 0);
        assert_eq!(default.dead_time, DeadTime::ZERO);
        assert_eq!(default.off_state_run, OffState::HiZ);
        assert_eq!(default.off_state_idle, OffState::HiZ);

        let dt = DeadTime::from_ticks(120);
        let cfg = default
            .clock(Tim1Clock::Pllq)
            .alignment(Alignment::Center2)
            .repetition(5)
            .dead_time(dt)
            .off_state_run(OffState::Driven)
            .off_state_idle(OffState::Driven);
        assert_eq!(cfg.clock, Tim1Clock::Pllq);
        assert_eq!(cfg.alignment, Alignment::Center2);
        assert_eq!(cfg.repetition, 5);
        assert_eq!(cfg.dead_time, dt);
        assert_eq!(cfg.off_state_run, OffState::Driven);
        assert_eq!(cfg.off_state_idle, OffState::Driven);
    }

    #[test]
    #[allow(unsafe_code)]
    fn test_tim1_event_and_break_register_helpers() {
        const SR_W0C_MASK: u32 = 0x0003_3fff;

        let regs = unsafe { MaybeUninit::<RegisterBlock>::zeroed().assume_init() };
        let events = [
            Tim1Event::Update,
            Tim1Event::CaptureCompare1,
            Tim1Event::CaptureCompare2,
            Tim1Event::CaptureCompare3,
            Tim1Event::CaptureCompare4,
            Tim1Event::Commutation,
            Tim1Event::Trigger,
            Tim1Event::Break,
        ];

        for event in events {
            assert!(!tim1_is_pending(&regs, event));
            tim1_listen(&regs, event);
            tim1_unlisten(&regs, event);
            assert_eq!(regs.dier().read().bits(), 0);
        }

        // Verify each rc_w0 clear writes 0 only to the target bit and 1s to all other bitmap bits.
        tim1_unpend(&regs, Tim1Event::Update);
        assert_eq!(regs.sr().read().bits(), SR_W0C_MASK & !(1 << 0));
        tim1_unpend(&regs, Tim1Event::CaptureCompare1);
        assert_eq!(regs.sr().read().bits(), SR_W0C_MASK & !(1 << 1));
        tim1_unpend(&regs, Tim1Event::CaptureCompare4);
        assert_eq!(regs.sr().read().bits(), SR_W0C_MASK & !(1 << 4));
        tim1_unpend(&regs, Tim1Event::Commutation);
        assert_eq!(regs.sr().read().bits(), SR_W0C_MASK & !(1 << 5));
        tim1_unpend(&regs, Tim1Event::Trigger);
        assert_eq!(regs.sr().read().bits(), SR_W0C_MASK & !(1 << 6));
        tim1_unpend(&regs, Tim1Event::Break);
        assert_eq!(regs.sr().read().bits(), SR_W0C_MASK & !(1 << 7));

        // Explicitly seed only B2IF / SBIF before checking pending detection.
        regs.sr().write(|w| unsafe { w.bits(0) });
        assert!(!tim1_is_break2_pending(&regs));
        assert!(!tim1_is_system_break_pending(&regs));

        regs.sr().write(|w| unsafe { w.bits(1 << 8) });
        assert!(tim1_is_break2_pending(&regs));
        assert!(!tim1_is_system_break_pending(&regs));
        tim1_clear_break2(&regs);
        assert_eq!(regs.sr().read().bits(), SR_W0C_MASK & !(1 << 8));

        regs.sr().write(|w| unsafe { w.bits(1 << 13) });
        assert!(!tim1_is_break2_pending(&regs));
        assert!(tim1_is_system_break_pending(&regs));
        tim1_clear_system_break(&regs);
        assert_eq!(regs.sr().read().bits(), SR_W0C_MASK & !(1 << 13));

        // Verify generate_update pulses EGR.UG, restores CR1.URS, and preserves pending UIF.
        regs.sr().write(|w| unsafe { w.bits(1 << 0) });
        tim1_generate_update(&regs);
        assert!(regs.cr1().read().urs().is_any_event());
        assert_eq!(unsafe { regs.egr().as_ptr().read_volatile() }, 1);
        assert!(tim1_is_pending(&regs, Tim1Event::Update));
    }

    #[test]
    #[allow(unsafe_code)]
    fn test_tim1_standard_pwm_write_duty_reg() {
        let regs = unsafe { MaybeUninit::<RegisterBlock>::zeroed().assume_init() };
        // Seed PWM Mode 1 + OC1PE on CH1 and OC2PE + OC2M on CH2 to verify sibling bits survive.
        let ccmr1_seed: u32 = (0b110 << 12) | (1 << 11) | (0b110 << 4) | (1 << 3);
        regs.ccmr1_output().write(|w| unsafe { w.bits(ccmr1_seed) });

        assert!(!PwmChannel::<TIM1, Channel1>::write_duty_reg(
            &regs, 30, 100
        ));
        assert_eq!(regs.ccr1().read().bits(), 30);
        assert_eq!(regs.ccmr1_output().read().bits(), ccmr1_seed);

        assert!(PwmChannel::<TIM1, Channel1>::write_duty_reg(&regs, 0, 100));
        assert_eq!(regs.ccr1().read().bits(), 0);
        assert_eq!(regs.ccmr1_output().read().bits(), ccmr1_seed);

        assert!(PwmChannel::<TIM1, Channel1>::write_duty_reg(
            &regs, 200, 100
        ));
        assert_eq!(regs.ccr1().read().bits(), 100);
        assert_eq!(regs.ccmr1_output().read().bits(), ccmr1_seed);
    }

    #[test]
    fn test_tim1_pin_traits_and_static_pwm() {
        fn assert_primary<CH, PIN: TimerPin<TIM1, CH>>() {}
        fn assert_comp<CH, PIN: ComplementaryPin<TIM1, CH>>() {}
        fn assert_static_pwm<T: SetDutyCycle + 'static>() {}

        assert_primary::<Channel1, PA8<Analog>>();
        assert_primary::<Channel1, PC8<Output<PushPull>>>();
        assert_primary::<Channel2, PA9<Input<Floating>>>();
        assert_primary::<Channel2, PB3<Alternate<1>>>();
        assert_primary::<Channel2, PC9<Analog>>();
        assert_primary::<Channel3, PA10<Analog>>();
        assert_primary::<Channel3, PB6<Analog>>();
        assert_primary::<Channel3, PC10<Analog>>();
        assert_primary::<Channel4, PA11<Analog>>();
        assert_primary::<Channel4, PC11<Analog>>();

        assert_comp::<Channel1, PA7<Analog>>();
        assert_comp::<Channel1, PB13<Output<PushPull>>>();
        assert_comp::<Channel1, PD2<Analog>>();
        assert_comp::<Channel2, PB0<Analog>>();
        assert_comp::<Channel2, PB14<Analog>>();
        assert_comp::<Channel2, PD3<Analog>>();
        assert_comp::<Channel3, PB1<Analog>>();
        assert_comp::<Channel3, PB15<Analog>>();
        assert_comp::<Channel3, PD4<Analog>>();

        assert_static_pwm::<PwmPin<TIM1, Channel1, PA8<Analog>>>();
        assert_static_pwm::<Tim1PwmPin<Channel4, PA11<Analog>>>();
        assert_static_pwm::<Tim1ComplementaryPin<Channel1, PA8<Analog>, PA7<Analog>>>();

        #[cfg(feature = "stm32g0b1")]
        {
            assert_primary::<Channel1, PE9<Analog>>();
            assert_primary::<Channel2, PE11<Analog>>();
            assert_primary::<Channel3, PE13<Analog>>();
            assert_primary::<Channel4, PE14<Analog>>();
            assert_comp::<Channel1, PE8<Analog>>();
            assert_comp::<Channel2, PE10<Analog>>();
            assert_comp::<Channel3, PE12<Analog>>();
            assert_static_pwm::<Tim1ComplementaryPin<Channel1, PE9<Analog>, PE8<Analog>>>();
        }
    }

    #[test]
    fn test_tim1_types_are_send() {
        fn assert_send<T: Send>() {}

        assert_send::<Counter<TIM1>>();
        assert_send::<Tim1Pwm>();
        assert_send::<Tim1Control>();
        assert_send::<Tim1Channel<Channel1>>();
        assert_send::<Tim1PwmPin<Channel1, PA8<Analog>>>();
        assert_send::<Tim1ComplementaryPin<Channel1, PA8<Analog>, PA7<Analog>>>();
        assert_send::<PwmChannels<TIM1>>();
        assert_send::<PwmPin<TIM1, Channel1, PA8<Analog>>>();
    }
}
