use core::marker::PhantomData;

use fugit::HertzU32;

use crate::pac::{LPTIM1, LPTIM2};
use crate::rcc::lptim::{LptimClock, LptimClockExt};
use crate::rcc::{Rcc, ResetEnable};

/// Low-power timer clock prescaler (`LPTIM_CFGR.PRESC`).
pub use crate::pac::lptim1::cfgr::PRESC as LptimPrescaler;

/// Minimum `LSI` frequency over voltage and temperature
/// (DS12760 Table 42 / DS13560 Table 46: `29.5 kHz`).
const LSI_MIN_HZ: u64 = 29_500;

/// Conservative minimum `HSI16` frequency over voltage and temperature
/// (DS12760 Table 41 / DS13560 Table 44: `15.88 MHz` minus `2.1%` drift).
const HSI16_MIN_HZ: u64 = 15_500_000;

/// Nominal `LSE` crystal frequency (`32.768 kHz`).
const LSE_HZ: u64 = 32_768;

/// Computes the minimum number of `SYSCLK` cycles spanning two prescaled `LPTIM` counter clocks.
///
/// RM0444 §26.4.13 requires waiting two counter clocks after setting `LPTIM_CR.ENABLE`.
/// Uses worst-case minimum frequencies for internal oscillators and saturates at `u32::MAX`.
#[must_use]
const fn enable_delay_sysclk_cycles(
    clock: LptimClock,
    prescaler: LptimPrescaler,
    pclk: HertzU32,
    sysclk: HertzU32,
) -> u32 {
    let ker_min_hz = match clock {
        LptimClock::Pclk => pclk.to_Hz() as u64,
        LptimClock::Lsi => LSI_MIN_HZ,
        LptimClock::Hsi16 => HSI16_MIN_HZ,
        LptimClock::Lse => LSE_HZ,
    };
    if ker_min_hz == 0 {
        return 0;
    }
    let presc_div = 1u64 << (prescaler as u8);
    let cycles = (2u64 * presc_div * (sysclk.to_Hz() as u64)).div_ceil(ker_min_hz);
    if cycles > (u32::MAX as u64) {
        u32::MAX
    } else {
        cycles as u32
    }
}

/// Reads an asynchronous counter until two consecutive samples match (RM0444 §26.7.8).
fn read_stable_cnt(mut read_once: impl FnMut() -> u16) -> u16 {
    let mut prev = read_once();
    loop {
        let next = read_once();
        if next == prev {
            return next;
        }
        prev = next;
    }
}

/// Extension trait for constraining an `LPTIM` peripheral.
pub trait LptimExt {
    /// Wraps the `LPTIM` peripheral without enabling its clock or modifying registers.
    fn constrain(self) -> LowPowerTimer<Self>
    where
        Self: Sized;
}

/// Interrupt and status events exposed by `LPTIM1` and `LPTIM2`.
///
/// `DirectionDown` and `DirectionUp` apply only to `LPTIM1`. `LPTIM2` lacks encoder mode, so
/// those variants no-op in `listen`, `unlisten`, and `unpend`, and return `false` in
/// `is_pending`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum LptimEvent {
    DirectionDown,
    DirectionUp,
    ArrOk,
    CmpOk,
    ExtTrig,
    ArrMatch,
    CmpMatch,
}

/// Constrained low-power timer awaiting mode configuration.
#[derive(Debug)]
pub struct LowPowerTimer<TIM> {
    timer: TIM,
}

/// Type tag for an enabled `LPTIM` counter (`LPTIM_CR.ENABLE = 1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Enabled;

/// Type tag for a disabled `LPTIM` counter (`LPTIM_CR.ENABLE = 0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Disabled;

/// Low-power timer configured in upcounting mode.
#[derive(Debug)]
pub struct LptimCounter<TIM, STATE> {
    timer: TIM,
    arr: u16,
    enable_delay_cycles: u32,
    state: PhantomData<STATE>,
}

macro_rules! lptim_encoder_arm {
    (is_pending, has_encoder, $v:ident, DirectionDown) => {
        $v.down().bit_is_set()
    };
    (is_pending, has_encoder, $v:ident, DirectionUp) => {
        $v.up().bit_is_set()
    };
    (is_pending, no_encoder, $v:ident, $dir:ident) => {
        false
    };
    (unpend, has_encoder, $w:ident, DirectionDown) => {
        $w.downcf().clear()
    };
    (unpend, has_encoder, $w:ident, DirectionUp) => {
        $w.upcf().clear()
    };
    (unpend, no_encoder, $w:ident, $dir:ident) => {
        $w
    };
    (listen, has_encoder, $w:ident, DirectionDown) => {
        $w.downie().enabled()
    };
    (listen, has_encoder, $w:ident, DirectionUp) => {
        $w.upie().enabled()
    };
    (listen, no_encoder, $w:ident, $dir:ident) => {
        $w
    };
    (unlisten, has_encoder, $w:ident, DirectionDown) => {
        $w.downie().disabled()
    };
    (unlisten, has_encoder, $w:ident, DirectionUp) => {
        $w.upie().disabled()
    };
    (unlisten, no_encoder, $w:ident, $dir:ident) => {
        $w
    };
}

macro_rules! low_power_timer {
    ($TIM:ident, $enc:ident) => {
        impl LptimExt for $TIM {
            fn constrain(self) -> LowPowerTimer<Self> {
                LowPowerTimer { timer: self }
            }
        }

        impl LowPowerTimer<$TIM> {
            /// Configures the timer clock, prescaler, and auto-reload target while disabled.
            ///
            /// The selected [`LptimClock`] (such as `Lsi` via
            /// [`crate::rcc::config::Config::enable_lsi`]) must already be running; otherwise
            /// [`LptimCounter::enable`] and [`LptimCounter::set_cmp`] block indefinitely waiting
            /// for `ARROK`/`CMPOK`.
            ///
            /// Returns [`LptimCounter<_, Disabled>`] so callers can configure interrupts via
            /// [`LptimCounter::listen`] (`LPTIM_IER` is writable only while `ENABLE = 0`)
            /// before calling [`LptimCounter::enable`] once.
            ///
            /// # Panics
            ///
            /// Panics if `limit == 0` (RM0444 §26.7.7 requires `ARR > CMP >= 0`).
            pub fn upcounter(
                self,
                clock: LptimClock,
                prescaler: LptimPrescaler,
                limit: u16,
                rcc: &mut Rcc,
            ) -> LptimCounter<$TIM, Disabled> {
                assert!(limit >= 1, "LPTIM auto-reload limit must be >= 1");

                $TIM::set_clock(clock, rcc);
                $TIM::enable(rcc);
                $TIM::reset(rcc);

                // `LPTIM1` and `LPTIM2` define distinct PAC `PRESC` enums with identical variants.
                self.timer.cfgr().modify(|_, w| match prescaler {
                    LptimPrescaler::Div1 => w.presc().div1(),
                    LptimPrescaler::Div2 => w.presc().div2(),
                    LptimPrescaler::Div4 => w.presc().div4(),
                    LptimPrescaler::Div8 => w.presc().div8(),
                    LptimPrescaler::Div16 => w.presc().div16(),
                    LptimPrescaler::Div32 => w.presc().div32(),
                    LptimPrescaler::Div64 => w.presc().div64(),
                    LptimPrescaler::Div128 => w.presc().div128(),
                });

                let enable_delay_cycles =
                    enable_delay_sysclk_cycles(clock, prescaler, rcc.pclk(), rcc.sysclk());

                LptimCounter {
                    timer: self.timer,
                    arr: limit,
                    enable_delay_cycles,
                    state: PhantomData,
                }
            }
        }

        impl LptimCounter<$TIM, Enabled> {
            /// Disables the timer kernel logic (`LPTIM_CR.ENABLE = 0`).
            ///
            /// Clearing `ENABLE` resets `LPTIM_CNT` to `0` in hardware (RM0444 §26.4.13).
            pub fn disable(self) -> LptimCounter<$TIM, Disabled> {
                self.timer.cr().modify(|_, w| w.enable().disabled());

                LptimCounter {
                    timer: self.timer,
                    arr: self.arr,
                    enable_delay_cycles: self.enable_delay_cycles,
                    state: PhantomData,
                }
            }

            /// Starts continuous counting (`LPTIM_CR.CNTSTRT = 1`).
            ///
            /// `CNTSTRT` is self-clearing and cannot stop counting by writing `0`
            /// (RM0444 §26.7.5). Use [`Self::start_oneshot`] to stop at the next `ARR` match,
            /// or [`Self::disable`] to shut down the counter immediately.
            pub fn start(&mut self) {
                self.timer.cr().modify(|_, w| w.cntstrt().start());
            }

            /// Starts one-shot counting (`LPTIM_CR.SNGSTRT = 1`).
            ///
            /// When called during continuous counting, switches the timer to stop on the
            /// next match between `LPTIM_CNT` and `LPTIM_ARR` (RM0444 §26.7.5).
            pub fn start_oneshot(&mut self) {
                self.timer.cr().modify(|_, w| w.sngstrt().start());
            }

            /// Returns a synchronized counter value by reading `LPTIM_CNT` until two
            /// consecutive reads match (RM0444 §26.7.8).
            #[must_use]
            pub fn counter(&self) -> u16 {
                read_stable_cnt(|| self.timer.cnt().read().cnt().bits())
            }

            /// Returns the configured auto-reload limit (`LPTIM_ARR`).
            #[must_use]
            pub fn arr(&self) -> u16 {
                self.arr
            }

            /// Returns the current compare register value (`LPTIM_CMP`).
            #[must_use]
            pub fn cmp(&self) -> u16 {
                self.timer.cmp().read().cmp().bits()
            }

            /// Writes `value` to `LPTIM_CMP` and waits for the `CMPOK` synchronization handshake.
            ///
            /// # Panics
            ///
            /// Panics if `value >= self.arr()` (RM0444 §26.7.7 requires `ARR > CMP`).
            pub fn set_cmp(&mut self, value: u16) {
                assert!(
                    value < self.arr,
                    "LPTIM compare value must be strictly less than ARR"
                );
                debug_assert!(self.timer.isr().read().cmpok().bit_is_clear());

                self.timer.cmp().write(|w| w.cmp().set(value));
                while self.timer.isr().read().cmpok().bit_is_clear() {}
                self.timer.icr().write(|w| w.cmpokcf().clear());
                while self.timer.isr().read().cmpok().bit_is_set() {}
            }
        }

        impl LptimCounter<$TIM, Disabled> {
            /// Enables the timer, waits two counter clocks, and synchronizes `LPTIM_ARR`.
            ///
            /// Requires the configured [`LptimClock`] to be active, or this call blocks
            /// indefinitely waiting for `ARROK`.
            pub fn enable(self) -> LptimCounter<$TIM, Enabled> {
                self.timer.cr().modify(|_, w| w.enable().enabled());
                crate::rcc::delay_sysclk_cycles(self.enable_delay_cycles);

                // ARR can only be modified while ENABLE = 1 (RM0444 §26.7.7).
                if self.timer.arr().read().arr().bits() != self.arr {
                    self.timer.arr().write(|w| w.arr().set(self.arr));
                    while self.timer.isr().read().arrok().bit_is_clear() {}
                    self.timer.icr().write(|w| w.arrokcf().clear());
                    while self.timer.isr().read().arrok().bit_is_set() {}
                }

                LptimCounter {
                    timer: self.timer,
                    arr: self.arr,
                    enable_delay_cycles: self.enable_delay_cycles,
                    state: PhantomData,
                }
            }

            /// Unmasks `event` in `LPTIM_IER` (valid only while `ENABLE = 0`).
            pub fn listen(&mut self, event: LptimEvent) {
                self.timer.ier().modify(|_, w| match event {
                    LptimEvent::DirectionDown => {
                        lptim_encoder_arm!(listen, $enc, w, DirectionDown)
                    }
                    LptimEvent::DirectionUp => lptim_encoder_arm!(listen, $enc, w, DirectionUp),
                    LptimEvent::ArrOk => w.arrokie().enabled(),
                    LptimEvent::CmpOk => w.cmpokie().enabled(),
                    LptimEvent::ExtTrig => w.exttrigie().enabled(),
                    LptimEvent::ArrMatch => w.arrmie().enabled(),
                    LptimEvent::CmpMatch => w.cmpmie().enabled(),
                });
            }

            /// Masks `event` in `LPTIM_IER` (valid only while `ENABLE = 0`).
            pub fn unlisten(&mut self, event: LptimEvent) {
                self.timer.ier().modify(|_, w| match event {
                    LptimEvent::DirectionDown => {
                        lptim_encoder_arm!(unlisten, $enc, w, DirectionDown)
                    }
                    LptimEvent::DirectionUp => {
                        lptim_encoder_arm!(unlisten, $enc, w, DirectionUp)
                    }
                    LptimEvent::ArrOk => w.arrokie().disabled(),
                    LptimEvent::CmpOk => w.cmpokie().disabled(),
                    LptimEvent::ExtTrig => w.exttrigie().disabled(),
                    LptimEvent::ArrMatch => w.arrmie().disabled(),
                    LptimEvent::CmpMatch => w.cmpmie().disabled(),
                });
            }
        }

        impl<STATE> LptimCounter<$TIM, STATE> {
            /// Reports whether `event` is pending in `LPTIM_ISR`.
            #[must_use]
            pub fn is_pending(&self, event: LptimEvent) -> bool {
                let v = self.timer.isr().read();
                match event {
                    LptimEvent::DirectionDown => {
                        lptim_encoder_arm!(is_pending, $enc, v, DirectionDown)
                    }
                    LptimEvent::DirectionUp => {
                        lptim_encoder_arm!(is_pending, $enc, v, DirectionUp)
                    }
                    LptimEvent::ArrOk => v.arrok().bit_is_set(),
                    LptimEvent::CmpOk => v.cmpok().bit_is_set(),
                    LptimEvent::ExtTrig => v.exttrig().bit_is_set(),
                    LptimEvent::ArrMatch => v.arrm().bit_is_set(),
                    LptimEvent::CmpMatch => v.cmpm().bit_is_set(),
                }
            }

            /// Clears a pending `event` flag in `LPTIM_ICR`.
            pub fn unpend(&mut self, event: LptimEvent) {
                self.timer.icr().write(|w| match event {
                    LptimEvent::DirectionDown => {
                        lptim_encoder_arm!(unpend, $enc, w, DirectionDown)
                    }
                    LptimEvent::DirectionUp => lptim_encoder_arm!(unpend, $enc, w, DirectionUp),
                    LptimEvent::ArrOk => w.arrokcf().clear(),
                    LptimEvent::CmpOk => w.cmpokcf().clear(),
                    LptimEvent::ExtTrig => w.exttrigcf().clear(),
                    LptimEvent::ArrMatch => w.arrmcf().clear(),
                    LptimEvent::CmpMatch => w.cmpmcf().clear(),
                });
            }
        }
    };
}

low_power_timer!(LPTIM1, has_encoder);
low_power_timer!(LPTIM2, no_encoder);

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn test_enable_delay_sysclk_cycles() {
        assert_eq!(
            enable_delay_sysclk_cycles(
                LptimClock::Pclk,
                LptimPrescaler::Div1,
                HertzU32::MHz(64),
                HertzU32::MHz(64),
            ),
            2
        );
        // Slowest APB clock (125 kHz / 16 = 7_812 Hz) with Div128 prescaler.
        assert_eq!(
            enable_delay_sysclk_cycles(
                LptimClock::Pclk,
                LptimPrescaler::Div128,
                HertzU32::from_raw(7_812),
                HertzU32::kHz(125),
            ),
            4_097
        );
        assert_eq!(
            enable_delay_sysclk_cycles(
                LptimClock::Lsi,
                LptimPrescaler::Div1,
                HertzU32::MHz(16),
                HertzU32::MHz(64),
            ),
            4_339
        );
        assert_eq!(
            enable_delay_sysclk_cycles(
                LptimClock::Lsi,
                LptimPrescaler::Div128,
                HertzU32::MHz(16),
                HertzU32::MHz(64),
            ),
            555_390
        );
        assert_eq!(
            enable_delay_sysclk_cycles(
                LptimClock::Hsi16,
                LptimPrescaler::Div1,
                HertzU32::MHz(16),
                HertzU32::MHz(64),
            ),
            9
        );
        assert_eq!(
            enable_delay_sysclk_cycles(
                LptimClock::Lse,
                LptimPrescaler::Div4,
                HertzU32::MHz(16),
                HertzU32::MHz(16),
            ),
            3_907
        );
    }

    #[test]
    fn test_read_stable_cnt() {
        let mut seq_same = [42u16, 42].into_iter();
        let mut calls = 0usize;
        let stable = read_stable_cnt(|| {
            calls += 1;
            seq_same.next().unwrap()
        });
        assert_eq!(stable, 42);
        assert_eq!(calls, 2);

        let mut seq_glitch = [0x00FFu16, 0x01FF, 0x0100, 0x0100].into_iter();
        let mut glitch_calls = 0usize;
        let stable = read_stable_cnt(|| {
            glitch_calls += 1;
            seq_glitch.next().unwrap()
        });
        assert_eq!(stable, 0x0100);
        assert_eq!(glitch_calls, 4);
    }
}
