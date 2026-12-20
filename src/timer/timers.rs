use core::marker::PhantomData;

use crate::gpio::Alternate;
use crate::gpio::gpioa::*;
use crate::gpio::gpiob::*;
use crate::gpio::gpioc::*;
use crate::pac::{TIM2, TIM3, TIM6, TIM7};
use crate::rcc::{Rcc, ResetEnable};

#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpiod::*;
#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpioe::{PE3, PE4, PE5, PE6};
#[cfg(feature = "stm32g0b1")]
use crate::pac::TIM4;

pub trait TimerExt {
    fn constrain(self) -> Timer<Self>
    where
        Self: Sized;
}

/// Wrapper for timer peripheral.
#[derive(Debug)]
pub struct Timer<TIM> {
    timer: TIM,
}

/// Counting timer
#[derive(Debug)]
pub struct Counter<TIM> {
    timer: TIM,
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

/// PWM timer
#[derive(Debug)]
pub struct Pwm<TIM> {
    timer: TIM,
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
            /// very first period, then clears `SR.UIF` (RM0444 §22.3.2 & §23.3.2).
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
        common_timer!($TIM, $REG, cnt);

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
            pub fn pwm(self, prescaler: u16, limit: $REG, rcc: &mut Rcc) -> Pwm<$TIM> {
                $TIM::enable(rcc);
                $TIM::reset(rcc);

                self.timer.psc().write(|w| w.psc().set(prescaler));
                self.timer.cr1().modify(|_, w| w.arpe().enabled());
                self.timer.arr().write(|w| w.arr().set(limit));

                // Generate update event to copy ARR to shadow register
                self.timer.egr().write(|w| w.ug().update());
                while self.timer.sr().read().uif().bit_is_clear() {}
                self.timer.sr().write(|w| w.uif().clear());

                // Enable timer
                self.timer.cr1().modify(|_, w| w.cen().set_bit());

                Pwm { timer: self.timer }
            }
        }

        impl Pwm<$TIM> {
            pub fn bind_pin<PIN>(&self, pin: PIN) -> PwmPin<'_, $TIM, PIN::Channel>
            where
                PIN: TimerPin<$TIM>,
            {
                // Set channel mode to PWM1
                pin.set_pwm_mode(&self.timer);

                PwmPin {
                    timer: &self.timer,
                    channel: PhantomData,
                }
            }
        }
    };
}

general_purpose_timer!(TIM2, u32, cnt32);
general_purpose_timer!(TIM3, u16, cnt);
#[cfg(feature = "stm32g0b1")]
general_purpose_timer!(TIM4, u16, cnt);

// Type tags for the timer channel 1.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel1;
// Type tags for the timer channel 2.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel2;
// Type tags for the timer channel 3.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel3;
// Type tags for the timer channel 4.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel4;

pub trait TimerPin<TIM> {
    type Channel;
    fn set_pwm_mode(&self, tim: &TIM);
}

pub struct PwmPin<'a, TIM, CH> {
    timer: &'a TIM,
    channel: PhantomData<CH>,
}

impl<TIM, CH> embedded_hal::pwm::ErrorType for PwmPin<'_, TIM, CH> {
    type Error = !;
}

macro_rules! pwm {
    ($TIM:ident, [$($CH:ident => $CCR:ident, $ENBIT:ident, $CCMR:ident, $MODE:ident, $POLBIT:ident,
        [$(($PIN:ident,$AF:literal),)+],)+]) => {
        $(
            // Implement SetDutyCycle for each channel of this timer.
            impl embedded_hal::pwm::SetDutyCycle for PwmPin<'_, $TIM, $CH> {
                fn max_duty_cycle(&self) -> u16 {
                    self.timer.arr().read().arr().bits() as u16
                }

                fn set_duty_cycle(&mut self, duty: u16) -> Result<(), Self::Error> {
                    self.timer.$CCR().write(|w| w.ccr().set(duty.into()));

                    Ok(())
                }
            }

            // Implement TimerPin for each pin of each channel.
            $(
                impl TimerPin<$TIM> for $PIN<Alternate<$AF>> {
                    type Channel = $CH;

                    fn set_pwm_mode(&self, tim: &$TIM) {
                        // Disable channel
                        tim.ccer().modify(|_, w| w.$ENBIT().clear_bit());
                        // Set PWM mode and enable preload
                        tim.$CCMR().modify(|_, w| w.$MODE().pwm_mode1().$POLBIT().set_bit());
                        // Enable channel
                        tim.ccer().modify(|_, w| w.$ENBIT().set_bit());
                    }
                }
            )+
        )+
    };
}

pwm!(TIM2, [
        Channel1 => ccr1, cc1e, ccmr1_output, oc1m, oc1pe, [(PA0, 2), (PA5, 2), (PA15, 2), (PC4, 2),],
        Channel2 => ccr2, cc2e, ccmr1_output, oc2m, oc2pe, [(PA1, 2), (PB3, 2), (PC5, 2),],
        Channel3 => ccr3, cc3e, ccmr2_output, oc3m, oc3pe, [(PA2, 2), (PB10, 2), (PC6, 2),],
        Channel4 => ccr4, cc4e, ccmr2_output, oc4m, oc4pe, [(PA3, 2), (PB11, 2), (PC7, 2),],
    ]
);

#[cfg(feature = "stm32g071")]
pwm!(TIM3, [
        Channel1 => ccr1, cc1e, ccmr1_output, oc1m, oc1pe, [(PA6, 1), (PB4, 1), (PC6, 1),],
        Channel2 => ccr2, cc2e, ccmr1_output, oc2m, oc2pe, [(PA7, 1), (PB5, 1), (PC7, 1),],
        Channel3 => ccr3, cc3e, ccmr2_output, oc3m, oc3pe, [(PB0, 1), (PC8, 1),],
        Channel4 => ccr4, cc4e, ccmr2_output, oc4m, oc4pe, [(PB1, 1), (PC9, 1),],
    ]
);

#[cfg(feature = "stm32g0b1")]
pwm!(TIM3, [
        Channel1 => ccr1, cc1e, ccmr1_output, oc1m, oc1pe, [(PA6, 1), (PB4, 1), (PC6, 1), (PE3, 1),],
        Channel2 => ccr2, cc2e, ccmr1_output, oc2m, oc2pe, [(PA7, 1), (PB5, 1), (PC7, 1), (PE4, 1),],
        Channel3 => ccr3, cc3e, ccmr2_output, oc3m, oc3pe, [(PB0, 1), (PC8, 1), (PE5, 1),],
        Channel4 => ccr4, cc4e, ccmr2_output, oc4m, oc4pe, [(PB1, 1), (PC9, 1), (PE6, 1),],
    ]
);

#[cfg(feature = "stm32g0b1")]
pwm!(TIM4, [
        Channel1 => ccr1, cc1e, ccmr1_output, oc1m, oc1pe, [(PB6, 9), (PD12, 2),],
        Channel2 => ccr2, cc2e, ccmr1_output, oc2m, oc2pe, [(PB7, 9), (PD13, 2),],
        Channel3 => ccr3, cc3e, ccmr2_output, oc3m, oc3pe, [(PB8, 9), (PD14, 2),],
        Channel4 => ccr4, cc4e, ccmr2_output, oc4m, oc4pe, [(PB9, 9), (PD15, 2),],
    ]
);
