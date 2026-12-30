use core::marker::PhantomData;

use crate::gpio::gpioa::*;
use crate::gpio::gpiob::*;
use crate::gpio::gpioc::*;
use crate::gpio::{AltFunction, Pull, Speed};
use crate::pac::{TIM2, TIM3, TIM6, TIM7};
use crate::rcc::{Rcc, ResetEnable};

#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpiod::*;
#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpioe::{PE3, PE4, PE5, PE6};
#[cfg(feature = "stm32g0b1")]
use crate::pac::TIM4;

/// Extension trait for constraining a timer peripheral.
pub trait TimerExt {
    /// Wraps the timer without enabling its clock or modifying registers until configured.
    fn constrain(self) -> Timer<Self>
    where
        Self: Sized;
}

/// Constrained timer peripheral awaiting counter or PWM configuration.
#[derive(Debug)]
pub struct Timer<TIM> {
    pub(super) timer: TIM,
}

/// Configured timer counter with start, stop, count, and interrupt controls.
#[derive(Debug)]
pub struct Counter<TIM> {
    pub(super) timer: TIM,
}

/// Interrupt and status events exposed by basic timers (`TIM6`, `TIM7`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum BasicTimEvent {
    Update,
}

/// Interrupt and status events exposed by general-purpose timers (`TIM2`, `TIM3`, `TIM4`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum GpTimEvent {
    Update,
    CaptureCompare1,
    CaptureCompare2,
    CaptureCompare3,
    CaptureCompare4,
    Trigger,
}

/// Pre-split owned PWM channels returned by [`Timer::pwm`].
#[derive(Debug)]
pub struct PwmChannels<TIM> {
    pub ch1: PwmChannel<TIM, Channel1>,
    pub ch2: PwmChannel<TIM, Channel2>,
    pub ch3: PwmChannel<TIM, Channel3>,
    pub ch4: PwmChannel<TIM, Channel4>,
}

/// Unbound PWM channel handle owning channel `CH` of timer `TIM`.
#[derive(Debug)]
pub struct PwmChannel<TIM, CH> {
    pub(super) max_duty: u16,
    _tim: PhantomData<TIM>,
    _ch: PhantomData<CH>,
}

impl<TIM, CH> PwmChannel<TIM, CH> {
    pub(super) const fn new(max_duty: u16) -> Self {
        Self {
            max_duty,
            _tim: PhantomData,
            _ch: PhantomData,
        }
    }
}

/// Computes `ARR` from `max_duty` so `CCR = max_duty = ARR + 1` reaches 100% duty cycle
/// in PWM Mode 1 without setting `ARR = 0` (which blocks the counter per RM0444 §22.4.15).
///
/// # Panics
///
/// Panics if `max_duty < 2`.
#[must_use]
pub(super) const fn pwm_arr_from_max_duty(max_duty: u16) -> u16 {
    assert!(
        max_duty >= 2,
        "PWM max_duty must be >= 2 so ARR = max_duty - 1 >= 1"
    );
    max_duty - 1
}

/// Clamps `duty` to `0..=max_duty`.
#[must_use]
pub(super) const fn clamp_duty(duty: u16, max_duty: u16) -> u16 {
    if duty > max_duty { max_duty } else { duty }
}

macro_rules! common_timer {
    ($TIM:ident, $REG:tt, $CNT_REG:ident) => {
        impl TimerExt for $TIM {
            fn constrain(self) -> Timer<Self> {
                Timer { timer: self }
            }
        }

        impl Timer<$TIM> {
            /// Configures the timer as an upcounter with `prescaler` and auto-reload `limit`.
            ///
            /// Generates an update event (`EGR.UG = 1`) so `PSC` and `ARR` take effect on the
            /// very first period, then clears `SR.UIF` (RM0444 §22.3.2 & §23.3.2). Leaves the
            /// counter stopped (`CEN = 0`); call [`Counter::start`] to begin counting.
            ///
            /// # Panics
            ///
            /// Panics if `limit == 0` because a null `ARR` blocks the counter
            /// (RM0444 §22.4.15 & §23.4.8).
            pub fn upcounter(self, prescaler: u16, limit: $REG, rcc: &mut Rcc) -> Counter<$TIM> {
                assert!(limit >= 1, "timer auto-reload limit must be >= 1");

                $TIM::enable(rcc);
                $TIM::reset(rcc);

                self.timer.psc().write(|w| w.psc().set(prescaler));
                self.timer.arr().write(|w| w.arr().set(limit));

                // Load PSC and ARR into shadow registers before starting the counter.
                self.timer.egr().write(|w| w.ug().update());
                self.timer.sr().write(|w| w.uif().clear());

                Counter { timer: self.timer }
            }
        }

        impl Counter<$TIM> {
            /// Enables the counter (`TIMx_CR1.CEN = 1`).
            pub fn start(&mut self) {
                self.timer.cr1().modify(|_, w| w.cen().enabled());
            }

            /// Disables the counter (`TIMx_CR1.CEN = 0`).
            pub fn stop(&mut self) {
                self.timer.cr1().modify(|_, w| w.cen().disabled());
            }

            /// Returns the current counter value.
            #[must_use]
            pub fn counter(&self) -> $REG {
                self.timer.$CNT_REG().read().cnt().bits()
            }
        }
    };
}

macro_rules! basic_timer {
    ($TIM:ident, $REG:tt) => {
        common_timer!($TIM, $REG, cnt16);

        impl Counter<$TIM> {
            /// Unmasks `event` in `TIMx_DIER`.
            pub fn listen(&mut self, event: BasicTimEvent) {
                match event {
                    BasicTimEvent::Update => self.timer.dier().modify(|_, w| w.uie().enabled()),
                };
            }

            /// Masks `event` in `TIMx_DIER`.
            pub fn unlisten(&mut self, event: BasicTimEvent) {
                match event {
                    BasicTimEvent::Update => self.timer.dier().modify(|_, w| w.uie().disabled()),
                };
            }

            /// Reports whether `event` is pending in `TIMx_SR`.
            #[must_use]
            pub fn is_pending(&self, event: BasicTimEvent) -> bool {
                match event {
                    BasicTimEvent::Update => self.timer.sr().read().uif().is_update_pending(),
                }
            }

            /// Clears a pending `event` flag in `TIMx_SR`.
            pub fn unpend(&mut self, event: BasicTimEvent) {
                self.timer.sr().write(|w| match event {
                    BasicTimEvent::Update => w.uif().clear(),
                });
            }
        }
    };
}

basic_timer!(TIM6, u16);
basic_timer!(TIM7, u16);

macro_rules! general_purpose_timer {
    ($TIM:ident, $REG:tt, $CNT_REG:ident) => {
        common_timer!($TIM, $REG, $CNT_REG);

        impl Counter<$TIM> {
            /// Unmasks `event` in `TIMx_DIER`.
            pub fn listen(&mut self, event: GpTimEvent) {
                self.timer.dier().modify(|_, w| match event {
                    GpTimEvent::Update => w.uie().enabled(),
                    GpTimEvent::CaptureCompare1 => w.cc1ie().enabled(),
                    GpTimEvent::CaptureCompare2 => w.cc2ie().enabled(),
                    GpTimEvent::CaptureCompare3 => w.cc3ie().enabled(),
                    GpTimEvent::CaptureCompare4 => w.cc4ie().enabled(),
                    GpTimEvent::Trigger => w.tie().enabled(),
                });
            }

            /// Masks `event` in `TIMx_DIER`.
            pub fn unlisten(&mut self, event: GpTimEvent) {
                self.timer.dier().modify(|_, w| match event {
                    GpTimEvent::Update => w.uie().disabled(),
                    GpTimEvent::CaptureCompare1 => w.cc1ie().disabled(),
                    GpTimEvent::CaptureCompare2 => w.cc2ie().disabled(),
                    GpTimEvent::CaptureCompare3 => w.cc3ie().disabled(),
                    GpTimEvent::CaptureCompare4 => w.cc4ie().disabled(),
                    GpTimEvent::Trigger => w.tie().disabled(),
                });
            }

            /// Reports whether `event` is pending in `TIMx_SR`.
            #[must_use]
            pub fn is_pending(&self, event: GpTimEvent) -> bool {
                let sr = self.timer.sr().read();
                match event {
                    GpTimEvent::Update => sr.uif().is_update_pending(),
                    GpTimEvent::CaptureCompare1 => sr.cc1if().is_match(),
                    GpTimEvent::CaptureCompare2 => sr.cc2if().is_match(),
                    GpTimEvent::CaptureCompare3 => sr.cc3if().is_match(),
                    GpTimEvent::CaptureCompare4 => sr.cc4if().is_match(),
                    GpTimEvent::Trigger => sr.tif().is_trigger(),
                }
            }

            /// Clears a pending `event` flag in `TIMx_SR`.
            pub fn unpend(&mut self, event: GpTimEvent) {
                self.timer.sr().write(|w| match event {
                    GpTimEvent::Update => w.uif().clear(),
                    GpTimEvent::CaptureCompare1 => w.cc1if().clear(),
                    GpTimEvent::CaptureCompare2 => w.cc2if().clear(),
                    GpTimEvent::CaptureCompare3 => w.cc3if().clear(),
                    GpTimEvent::CaptureCompare4 => w.cc4if().clear(),
                    GpTimEvent::Trigger => w.tif().clear(),
                });
            }
        }

        impl Timer<$TIM> {
            /// Configures the timer for 4-channel edge-aligned PWM and returns pre-split owned channels.
            ///
            /// Consumes the timer, fixes `prescaler` and `ARR` across all four channels, and
            /// starts the counter immediately (`CR1.CEN = 1`). Programs `ARR = max_duty - 1` with
            /// `ARPE = 1` so `CCR = max_duty = ARR + 1` reaches 100% duty cycle in PWM Mode 1
            /// while keeping `ARR >= 1` (RM0444 §22.4.15).
            ///
            /// # Panics
            ///
            /// Panics if `max_duty < 2`.
            pub fn pwm(self, prescaler: u16, max_duty: u16, rcc: &mut Rcc) -> PwmChannels<$TIM> {
                let arr = pwm_arr_from_max_duty(max_duty);

                $TIM::enable(rcc);
                $TIM::reset(rcc);

                self.timer.psc().write(|w| w.psc().set(prescaler));
                self.timer.cr1().modify(|_, w| w.arpe().enabled());
                self.timer.arr().write(|w| w.arr().set(arr.into()));

                // Load PSC and ARR into shadow registers before starting the counter.
                self.timer.egr().write(|w| w.ug().update());
                self.timer.sr().write(|w| w.uif().clear());

                self.timer.cr1().modify(|_, w| w.cen().enabled());

                PwmChannels {
                    ch1: PwmChannel::new(max_duty),
                    ch2: PwmChannel::new(max_duty),
                    ch3: PwmChannel::new(max_duty),
                    ch4: PwmChannel::new(max_duty),
                }
            }
        }
    };
}

general_purpose_timer!(TIM2, u32, cnt32);
general_purpose_timer!(TIM3, u16, cnt16);
#[cfg(feature = "stm32g0b1")]
general_purpose_timer!(TIM4, u16, cnt16);

/// Type tag for timer channel 1.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel1;
/// Type tag for timer channel 2.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel2;
/// Type tag for timer channel 3.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel3;
/// Type tag for timer channel 4.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel4;

pub(super) mod sealed {
    pub trait TimerPin<TIM, CH> {
        fn setup(&mut self);
    }
}

/// Sealed marker trait for `GPIO` pins capable of outputting PWM on `(TIM, CH)`.
pub trait TimerPin<TIM, CH>: sealed::TimerPin<TIM, CH> {}

/// Owned PWM output bound to timer `TIM`, channel `CH`, and pin `PIN`.
///
/// Updates for `0` and `max_duty` bypass output-compare preload so the pin latches immediately
/// before deep sleep stops the timer clock. Intermediate duties (`1..max_duty`) remain preloaded
/// until the next update event.
#[derive(Debug)]
pub struct PwmPin<TIM, CH, PIN> {
    pub(super) max_duty: u16,
    _pin: PIN,
    _tim: PhantomData<TIM>,
    _ch: PhantomData<CH>,
}

impl<TIM, CH, PIN> PwmPin<TIM, CH, PIN> {
    pub(super) const fn new(max_duty: u16, pin: PIN) -> Self {
        Self {
            max_duty,
            _pin: pin,
            _tim: PhantomData,
            _ch: PhantomData,
        }
    }
}

impl<TIM, CH, PIN> embedded_hal::pwm::ErrorType for PwmPin<TIM, CH, PIN> {
    type Error = !;
}

macro_rules! pwm {
    ($TIM:ident, [$($CH:ident => $CCR:ident, $ENBIT:ident, $CCMR:ident, $CCS:ident, $MODE:ident, $PE:ident,
        [$(($PIN:ident, $AF:ident),)+],)+]) => {
        $(
            impl PwmChannel<$TIM, $CH> {
                /// Configures channel `CH` in PWM Mode 1 with `CCR = 0`, switches `pin` to its
                /// timer alternate function, and enables the channel output.
                pub fn bind_pin<PIN>(self, mut pin: PIN) -> PwmPin<$TIM, $CH, PIN>
                where
                    PIN: TimerPin<$TIM, $CH>,
                {
                    // SAFETY: `Timer::pwm` consumed `$TIM`, this handle uniquely owns `$CH`,
                    // and shared `CCER`/`CCMRx` updates execute inside a critical section.
                    #[allow(unsafe_code)]
                    let tim = unsafe { &(*$TIM::ptr()) };

                    critical_section::with(|_| {
                        tim.ccer().modify(|_, w| w.$ENBIT().disabled());
                        tim.$CCMR().modify(|_, w| {
                            w.$CCS().output().$MODE().pwm_mode1().$PE().enabled()
                        });
                    });

                    // Preload CCR = 0 and enable CCxE before switching the pin AF to avoid
                    // both an initial output pulse and a floating Hi-Z window.
                    tim.$CCR().write(|w| w.ccr().set(0u16.into()));
                    critical_section::with(|_| {
                        tim.ccer().modify(|_, w| w.$ENBIT().enabled());
                    });
                    pin.setup();

                    PwmPin {
                        max_duty: self.max_duty,
                        _pin: pin,
                        _tim: PhantomData,
                        _ch: PhantomData,
                    }
                }

                /// Writes `duty` (clamped to `0..=max_duty`) to `CCRx`, bypassing preload when
                /// `duty` is `0` or `max_duty`.
                ///
                /// Returns `true` if the bypass ran so the caller can issue a `dsb()` barrier.
                fn write_duty_reg(
                    tim: &paste::paste! { crate::pac::[<$TIM:lower>]::RegisterBlock },
                    duty: u16,
                    max_duty: u16,
                ) -> bool {
                    let clamped = clamp_duty(duty, max_duty);
                    // Always write CCR while OCxPE = 1 first so a stale pending preload value
                    // cannot leak into the active shadow register when OCxPE clears
                    // (RM0444 §22.4.16).
                    tim.$CCR().write(|w| w.ccr().set(clamped.into()));
                    if clamped == 0 || clamped == max_duty {
                        // Bypass preload for full-off and full-on so the output latches before
                        // WFI can stop the timer clock in Stop mode.
                        critical_section::with(|_| {
                            tim.$CCMR().modify(|_, w| w.$PE().disabled());
                            tim.$CCR().write(|w| w.ccr().set(clamped.into()));
                            tim.$CCMR().modify(|_, w| w.$PE().enabled());
                        });
                        let _ = tim.$CCR().read();
                        return true;
                    }
                    false
                }
            }

            impl<PIN> PwmPin<$TIM, $CH, PIN> {
                /// Enables the channel output (`CCxE = 1`).
                pub fn enable(&mut self) {
                    // SAFETY: This handle uniquely owns `$CH`, and `CCER` updates are serialized.
                    #[allow(unsafe_code)]
                    let tim = unsafe { &(*$TIM::ptr()) };
                    critical_section::with(|_| {
                        tim.ccer().modify(|_, w| w.$ENBIT().enabled());
                    });
                }

                /// Disables the channel output (`CCxE = 0`).
                pub fn disable(&mut self) {
                    // SAFETY: This handle uniquely owns `$CH`, and `CCER` updates are serialized.
                    #[allow(unsafe_code)]
                    let tim = unsafe { &(*$TIM::ptr()) };
                    critical_section::with(|_| {
                        tim.ccer().modify(|_, w| w.$ENBIT().disabled());
                    });
                }
            }

            impl<PIN> embedded_hal::pwm::SetDutyCycle for PwmPin<$TIM, $CH, PIN> {
                fn max_duty_cycle(&self) -> u16 {
                    self.max_duty
                }

                fn set_duty_cycle(&mut self, duty: u16) -> Result<(), Self::Error> {
                    // SAFETY: `CCRx` belongs exclusively to this channel handle, and shared
                    // `CCMRx` preload toggles are serialized inside a critical section.
                    #[allow(unsafe_code)]
                    let tim = unsafe { &(*$TIM::ptr()) };
                    if PwmChannel::<$TIM, $CH>::write_duty_reg(tim, duty, self.max_duty) {
                        cortex_m::asm::dsb();
                    }

                    Ok(())
                }
            }

            $(
                impl<MODE> sealed::TimerPin<$TIM, $CH> for $PIN<MODE> {
                    fn setup(&mut self) {
                        self.setup_push_pull_af(
                            AltFunction::$AF,
                            Speed::VeryHighSpeed,
                            Pull::Floating,
                        );
                    }
                }

                impl<MODE> TimerPin<$TIM, $CH> for $PIN<MODE> {}
            )+
        )+
    };
}

pwm!(TIM2, [
        Channel1 => ccr1, cc1e, ccmr1_output, cc1s, oc1m, oc1pe, [(PA0, AF2), (PA5, AF2), (PA15, AF2), (PC4, AF2),],
        Channel2 => ccr2, cc2e, ccmr1_output, cc2s, oc2m, oc2pe, [(PA1, AF2), (PB3, AF2), (PC5, AF2),],
        Channel3 => ccr3, cc3e, ccmr2_output, cc3s, oc3m, oc3pe, [(PA2, AF2), (PB10, AF2), (PC6, AF2),],
        Channel4 => ccr4, cc4e, ccmr2_output, cc4s, oc4m, oc4pe, [(PA3, AF2), (PB11, AF2), (PC7, AF2),],
    ]
);

#[cfg(feature = "stm32g071")]
pwm!(TIM3, [
        Channel1 => ccr1, cc1e, ccmr1_output, cc1s, oc1m, oc1pe, [(PA6, AF1), (PB4, AF1), (PC6, AF1),],
        Channel2 => ccr2, cc2e, ccmr1_output, cc2s, oc2m, oc2pe, [(PA7, AF1), (PB5, AF1), (PC7, AF1),],
        Channel3 => ccr3, cc3e, ccmr2_output, cc3s, oc3m, oc3pe, [(PB0, AF1), (PC8, AF1),],
        Channel4 => ccr4, cc4e, ccmr2_output, cc4s, oc4m, oc4pe, [(PB1, AF1), (PC9, AF1),],
    ]
);

#[cfg(feature = "stm32g0b1")]
pwm!(TIM3, [
        Channel1 => ccr1, cc1e, ccmr1_output, cc1s, oc1m, oc1pe, [(PA6, AF1), (PB4, AF1), (PC6, AF1), (PE3, AF1),],
        Channel2 => ccr2, cc2e, ccmr1_output, cc2s, oc2m, oc2pe, [(PA7, AF1), (PB5, AF1), (PC7, AF1), (PE4, AF1),],
        Channel3 => ccr3, cc3e, ccmr2_output, cc3s, oc3m, oc3pe, [(PB0, AF1), (PC8, AF1), (PE5, AF1),],
        Channel4 => ccr4, cc4e, ccmr2_output, cc4s, oc4m, oc4pe, [(PB1, AF1), (PC9, AF1), (PE6, AF1),],
    ]
);

#[cfg(feature = "stm32g0b1")]
pwm!(TIM4, [
        Channel1 => ccr1, cc1e, ccmr1_output, cc1s, oc1m, oc1pe, [(PB6, AF9), (PD12, AF2),],
        Channel2 => ccr2, cc2e, ccmr1_output, cc2s, oc2m, oc2pe, [(PB7, AF9), (PD13, AF2),],
        Channel3 => ccr3, cc3e, ccmr2_output, cc3s, oc3m, oc3pe, [(PB8, AF9), (PD14, AF2),],
        Channel4 => ccr4, cc4e, ccmr2_output, cc4s, oc4m, oc4pe, [(PB9, AF9), (PD15, AF2),],
    ]
);

#[cfg(test)]
mod tests {
    use core::mem::MaybeUninit;

    use super::*;
    use crate::gpio::{Alternate, Analog, Floating, Input, Output, PushPull};
    use embedded_hal::pwm::SetDutyCycle;

    #[test]
    #[allow(unsafe_code)]
    fn test_gp_pwm_write_duty_reg() {
        // Seed PWM Mode 1 + OC1PE on CH1 and OC2PE + OC2M on CH2 to verify sibling bits survive.
        let tim2 =
            unsafe { MaybeUninit::<crate::pac::tim2::RegisterBlock>::zeroed().assume_init() };
        let tim2_ccmr1_seed: u32 = (0b110 << 12) | (1 << 11) | (0b110 << 4) | (1 << 3);
        tim2.ccmr1_output()
            .write(|w| unsafe { w.bits(tim2_ccmr1_seed) });

        assert!(!PwmChannel::<TIM2, Channel1>::write_duty_reg(
            &tim2, 25, 100
        ));
        assert_eq!(tim2.ccr1().read().bits(), 25);
        assert_eq!(tim2.ccmr1_output().read().bits(), tim2_ccmr1_seed);

        assert!(PwmChannel::<TIM2, Channel1>::write_duty_reg(&tim2, 0, 100));
        assert_eq!(tim2.ccr1().read().bits(), 0);
        assert_eq!(tim2.ccmr1_output().read().bits(), tim2_ccmr1_seed);

        assert!(PwmChannel::<TIM2, Channel1>::write_duty_reg(
            &tim2, 150, 100
        ));
        assert_eq!(tim2.ccr1().read().bits(), 100);
        assert_eq!(tim2.ccmr1_output().read().bits(), tim2_ccmr1_seed);

        let tim3 =
            unsafe { MaybeUninit::<crate::pac::tim3::RegisterBlock>::zeroed().assume_init() };
        let tim3_ccmr1_seed: u32 = (0b110 << 12) | (1 << 11) | (0b110 << 4) | (1 << 3);
        tim3.ccmr1_output()
            .write(|w| unsafe { w.bits(tim3_ccmr1_seed) });

        assert!(!PwmChannel::<TIM3, Channel2>::write_duty_reg(
            &tim3, 40, 100
        ));
        assert_eq!(tim3.ccr2().read().bits(), 40);
        assert_eq!(tim3.ccmr1_output().read().bits(), tim3_ccmr1_seed);

        assert!(PwmChannel::<TIM3, Channel2>::write_duty_reg(
            &tim3, 100, 100
        ));
        assert_eq!(tim3.ccr2().read().bits(), 100);
        assert_eq!(tim3.ccmr1_output().read().bits(), tim3_ccmr1_seed);
    }

    #[test]
    fn test_pwm_arr_from_max_duty_valid() {
        assert_eq!(pwm_arr_from_max_duty(2), 1);
        assert_eq!(pwm_arr_from_max_duty(100), 99);
        assert_eq!(pwm_arr_from_max_duty(u16::MAX), u16::MAX - 1);
    }

    #[test]
    #[should_panic(expected = "PWM max_duty must be >= 2")]
    fn test_pwm_arr_from_max_duty_zero_panics() {
        let _ = pwm_arr_from_max_duty(0);
    }

    #[test]
    #[should_panic(expected = "PWM max_duty must be >= 2")]
    fn test_pwm_arr_from_max_duty_one_panics() {
        let _ = pwm_arr_from_max_duty(1);
    }

    #[test]
    fn test_clamp_duty() {
        assert_eq!(clamp_duty(0, 100), 0);
        assert_eq!(clamp_duty(42, 100), 42);
        assert_eq!(clamp_duty(100, 100), 100);
        assert_eq!(clamp_duty(101, 100), 100);
        assert_eq!(clamp_duty(u16::MAX, 100), 100);
    }

    #[test]
    fn test_pwm_pin_types_are_static_and_mode_agnostic() {
        fn assert_timer_pin<TIM, CH, PIN: TimerPin<TIM, CH>>() {}
        fn assert_static_pwm<T: SetDutyCycle + 'static>() {}

        assert_timer_pin::<TIM2, Channel1, PA0<Analog>>();
        assert_timer_pin::<TIM2, Channel2, PA1<Output<PushPull>>>();
        assert_timer_pin::<TIM2, Channel3, PA2<Input<Floating>>>();
        assert_timer_pin::<TIM2, Channel4, PA3<Alternate<2>>>();
        assert_timer_pin::<TIM3, Channel1, PA6<Analog>>();
        assert_timer_pin::<TIM3, Channel4, PC9<Output<PushPull>>>();
        assert_static_pwm::<PwmPin<TIM2, Channel1, PA0<Analog>>>();
        assert_static_pwm::<PwmPin<TIM3, Channel1, PA6<Analog>>>();

        #[cfg(feature = "stm32g0b1")]
        {
            assert_timer_pin::<TIM3, Channel1, PE3<Analog>>();
            assert_timer_pin::<TIM4, Channel1, PB6<Analog>>();
            assert_timer_pin::<TIM4, Channel4, PD15<Output<PushPull>>>();
            assert_static_pwm::<PwmPin<TIM4, Channel1, PB6<Analog>>>();
        }
    }
}
