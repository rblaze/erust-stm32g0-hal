//! Typestate General-Purpose Input/Output (`GPIO`) ports, pins, and atomic [`OutputGroup`]s.

use core::marker::PhantomData;

pub use crate::pac::gpioa::ospeedr::OUTPUT_SPEED as Speed;
pub use crate::pac::gpioa::pupdr::PULL as Pull;
pub use embedded_hal::digital::PinState;
use paste::paste;

mod output_group;
pub use output_group::{OutputGroup, OutputPinArray, OutputPinSet, Port, PortOutputPin};

use crate::pac::gpioa::afrl::ALTERNATE_FUNCTION;
use crate::pac::{EXTI, GPIOA, GPIOB, GPIOC, GPIOD, GPIOF};
use crate::rcc::{Rcc, ResetEnable};

#[cfg(feature = "stm32g0b1")]
use crate::pac::GPIOE;

/// Extension trait that splits a `GPIO` port into independent pin handles.
pub trait GpioExt {
    /// Collection of pin handles belonging to the port.
    type Parts;

    /// Enables and resets the `GPIO` port clock, returning ownership of its pins in their
    /// hardware reset modes.
    fn split(self, rcc: &mut Rcc) -> Self::Parts;
}

/// External interrupt edge sensitivity.
#[derive(Debug, PartialEq, Eq, Clone, Copy, Hash)]
pub enum SignalEdge {
    Rising,
    Falling,
    Both,
}

/// Type tag for digital input mode, parameterized by pull-resistor tag `MODE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Input<MODE> {
    _mode: PhantomData<MODE>,
}

/// Type tag for floating input (no internal pull resistor).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Floating;

/// Type tag for internal pull-down resistor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PullDown;

/// Type tag for internal pull-up resistor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PullUp;

/// Type tag for digital output mode, parameterized by driver tag `MODE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Output<MODE> {
    _mode: PhantomData<MODE>,
}

/// Type tag for open-drain output driver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OpenDrain;

/// Type tag for push-pull output driver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PushPull;

/// Type tag for high-impedance analog mode (hardware reset default for non-SWD pins).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Analog;

/// Type tag for alternate-function mode on multiplexer slot `N` with driver tag `OTYPE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Alternate<const N: u8, OTYPE = PushPull> {
    _mode: PhantomData<OTYPE>,
}

/// Crate-internal alternate function selector for peripheral drivers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[allow(dead_code)]
pub(crate) enum AltFunction {
    AF0,
    AF1,
    AF2,
    AF3,
    AF4,
    AF5,
    AF6,
    AF7,
    #[cfg(feature = "stm32g0b1")]
    AF8,
    #[cfg(feature = "stm32g0b1")]
    AF9,
    #[cfg(feature = "stm32g0b1")]
    AF10,
}

impl From<AltFunction> for ALTERNATE_FUNCTION {
    fn from(af: AltFunction) -> Self {
        match af {
            AltFunction::AF0 => Self::Af0,
            AltFunction::AF1 => Self::Af1,
            AltFunction::AF2 => Self::Af2,
            AltFunction::AF3 => Self::Af3,
            AltFunction::AF4 => Self::Af4,
            AltFunction::AF5 => Self::Af5,
            AltFunction::AF6 => Self::Af6,
            AltFunction::AF7 => Self::Af7,
            #[cfg(feature = "stm32g0b1")]
            AltFunction::AF8 => Self::Af8,
            #[cfg(feature = "stm32g0b1")]
            AltFunction::AF9 => Self::Af9,
            #[cfg(feature = "stm32g0b1")]
            AltFunction::AF10 => Self::Af10,
        }
    }
}

mod marker {
    use super::{ALTERNATE_FUNCTION, Alternate};

    /// Seal mapping valid alternate-function numbers to PAC `ALTERNATE_FUNCTION` variants.
    pub trait AF {
        const VARIANT: ALTERNATE_FUNCTION;
    }

    macro_rules! impl_af {
        ($($n:literal => $variant:ident),+ $(,)?) => {
            $(
                impl<OTYPE> AF for Alternate<$n, OTYPE> {
                    const VARIANT: ALTERNATE_FUNCTION = ALTERNATE_FUNCTION::$variant;
                }
            )+
        };
    }

    impl_af!(
        0 => Af0,
        1 => Af1,
        2 => Af2,
        3 => Af3,
        4 => Af4,
        5 => Af5,
        6 => Af6,
        7 => Af7,
    );

    // DS13560 Tables 14 & 16: STM32G0B1 wires AF8..AF10 on GPIOA and GPIOB.
    #[cfg(feature = "stm32g0b1")]
    impl_af!(
        8 => Af8,
        9 => Af9,
        10 => Af10,
    );

    /// Marker trait for digital pin modes that keep the input Schmitt trigger active for `EXTI`.
    pub trait Interruptable {}

    impl<MODE> Interruptable for super::Input<MODE> {}
    impl<MODE> Interruptable for super::Output<MODE> {}

    /// Marker trait for output-capable pin modes (`Output` and `Alternate`) that configure
    /// `GPIOx_OSPEEDR` drive speed and runtime `GPIOx_PUPDR` pull resistors.
    pub trait OutputMode {}

    impl<MODE> OutputMode for super::Output<MODE> {}
    impl<const N: u8, OTYPE> OutputMode for super::Alternate<N, OTYPE> {}
}

macro_rules! gpio {
    ($GPIO:ident, $port:ident, [$($PXi:ident: (
        $i:literal, $default_mode:ty, $afreg:ident,
        $muxreg:ident, $muxbits:ident),)+]) => {
    paste! {
        #[doc = concat!("Pin handles for `", stringify!($GPIO), "`.")]
        pub mod [<$GPIO:lower>] {
            //! Typestate General-Purpose Input/Output (`GPIO`) ports and pins.

            use core::marker::PhantomData;

            use super::{
                AltFunction, Alternate, Analog, EXTI, Floating, GpioExt, Input, OpenDrain, Output,
                PinState, Pull, PullDown, PullUp, PushPull, Rcc, ResetEnable, SignalEdge, Speed,
                $GPIO,
            };
            use super::marker::{AF, Interruptable, OutputMode};

            impl super::output_group::sealed::Port for $GPIO {
                #[allow(unsafe_code)]
                unsafe fn bsrr() -> &'static crate::pac::gpioa::BSRR {
                    // SAFETY: `$GPIO::ptr()` points to the static MMIO register block for this
                    // port. Callers only set `BSn`/`BRn` bits for pins they exclusively own, and
                    // `GPIOx_BSRR` writes update `ODR` atomically without disturbing unreferenced
                    // pins (RM0444 §7.3.6).
                    unsafe { (*$GPIO::ptr()).bsrr() }
                }
            }

            impl super::output_group::Port for $GPIO {}

            impl GpioExt for $GPIO {
                type Parts = Parts;

                fn split(self, rcc: &mut Rcc) -> Self::Parts {
                    $GPIO::enable(rcc);
                    $GPIO::reset(rcc);

                    Self::Parts {
                        $(
                            [<$PXi:lower>]: $PXi { _mode: PhantomData },
                        )+
                    }
                }
            }

            #[doc = concat!("Owned pin handles returned by `", stringify!($GPIO), "::split`.")]
            #[derive(Debug)]
            pub struct Parts {
                $(
                    pub [<$PXi:lower>]: $PXi<$default_mode>,
                )+
            }

            $(
                #[doc = concat!("Typestate handle for pin `", stringify!($PXi), "` in mode `MODE`.")]
                #[derive(Debug)]
                pub struct $PXi<MODE> {
                    _mode: PhantomData<MODE>,
                }

                #[allow(unsafe_code)]
                impl<MODE> $PXi<MODE> {
                    #[cfg(test)]
                    #[allow(dead_code)]
                    pub(crate) const fn mock() -> Self {
                        Self { _mode: PhantomData }
                    }

                    #[inline(always)]
                    fn write_output_state(initial_state: PinState) {
                        let rb = unsafe { &(*$GPIO::ptr()) };
                        match initial_state {
                            PinState::High => rb.bsrr().write(|w| w.[<bs $i>]().set_()),
                            PinState::Low => rb.bsrr().write(|w| w.[<br $i>]().reset()),
                        };
                    }

                    /// Configures the pin as a push-pull output initially driven low.
                    ///
                    /// Use [`Self::into_push_pull_output_in_state`] when driving active-low signals
                    /// to avoid a low pulse during mode transition.
                    pub fn into_push_pull_output(self) -> $PXi<Output<PushPull>> {
                        self.into_push_pull_output_in_state(PinState::Low)
                    }

                    /// Configures the pin as a push-pull output preloaded to `initial_state`
                    /// before enabling the output driver.
                    pub fn into_push_pull_output_in_state(
                        self,
                        initial_state: PinState,
                    ) -> $PXi<Output<PushPull>> {
                        // Write BSRR before MODER so ODR holds `initial_state` the instant the driver enables.
                        Self::write_output_state(initial_state);
                        critical_section::with(|_| {
                            let rb = unsafe { &(*$GPIO::ptr()) };
                            rb.pupdr().modify(|_, w| w.[<pupd $i>]().floating());
                            rb.otyper().modify(|_, w| w.[<ot $i>]().push_pull());
                            rb.moder().modify(|_, w| w.[<mode $i>]().output());
                        });
                        $PXi { _mode: PhantomData }
                    }

                    /// Configures the pin as an open-drain output initially pulling low.
                    ///
                    /// Use [`Self::into_open_drain_output_in_state`] with [`PinState::High`] to
                    /// enter open-drain mode in the released (high-Z) state without glitching the bus.
                    pub fn into_open_drain_output(self) -> $PXi<Output<OpenDrain>> {
                        self.into_open_drain_output_in_state(PinState::Low)
                    }

                    /// Configures the pin as an open-drain output preloaded to `initial_state`
                    /// before enabling the output driver.
                    pub fn into_open_drain_output_in_state(
                        self,
                        initial_state: PinState,
                    ) -> $PXi<Output<OpenDrain>> {
                        Self::write_output_state(initial_state);
                        critical_section::with(|_| {
                            let rb = unsafe { &(*$GPIO::ptr()) };
                            rb.pupdr().modify(|_, w| w.[<pupd $i>]().floating());
                            rb.otyper().modify(|_, w| w.[<ot $i>]().open_drain());
                            rb.moder().modify(|_, w| w.[<mode $i>]().output());
                        });
                        $PXi { _mode: PhantomData }
                    }

                    /// Configures the pin as a floating digital input.
                    pub fn into_floating_input(self) -> $PXi<Input<Floating>> {
                        critical_section::with(|_| {
                            let rb = unsafe { &(*$GPIO::ptr()) };
                            rb.moder().modify(|_, w| w.[<mode $i>]().input());
                            rb.pupdr().modify(|_, w| w.[<pupd $i>]().floating());
                        });
                        $PXi { _mode: PhantomData }
                    }

                    /// Configures the pin as a digital input with its internal pull-down enabled.
                    pub fn into_pulldown_input(self) -> $PXi<Input<PullDown>> {
                        critical_section::with(|_| {
                            let rb = unsafe { &(*$GPIO::ptr()) };
                            rb.moder().modify(|_, w| w.[<mode $i>]().input());
                            rb.pupdr().modify(|_, w| w.[<pupd $i>]().pull_down());
                        });
                        $PXi { _mode: PhantomData }
                    }

                    /// Configures the pin as a digital input with its internal pull-up enabled.
                    pub fn into_pullup_input(self) -> $PXi<Input<PullUp>> {
                        critical_section::with(|_| {
                            let rb = unsafe { &(*$GPIO::ptr()) };
                            rb.moder().modify(|_, w| w.[<mode $i>]().input());
                            rb.pupdr().modify(|_, w| w.[<pupd $i>]().pull_up());
                        });
                        $PXi { _mode: PhantomData }
                    }

                    /// Configures the pin for high-impedance analog operation with pull resistors disabled.
                    pub fn into_analog(self) -> $PXi<Analog> {
                        critical_section::with(|_| {
                            let rb = unsafe { &(*$GPIO::ptr()) };
                            rb.moder().modify(|_, w| w.[<mode $i>]().analog());
                            rb.pupdr().modify(|_, w| w.[<pupd $i>]().floating());
                        });
                        $PXi { _mode: PhantomData }
                    }

                    /// Configures the pin for push-pull alternate function `N` with pull resistors disabled.
                    ///
                    /// Valid values of `N` are `0..=7` on `stm32g071` and `0..=10` on `stm32g0b1`.
                    /// Leaves `GPIOx_OSPEEDR` unchanged until [`Self::set_speed`] or
                    /// [`Self::speed`] is called.
                    pub fn into_alternate<const N: u8>(self) -> $PXi<Alternate<N, PushPull>>
                    where
                        Alternate<N, PushPull>: AF,
                    {
                        critical_section::with(|_| {
                            let rb = unsafe { &(*$GPIO::ptr()) };
                            // RM0444 §7.3.2: select AF mux, output type, and pull resistors before MODER.
                            rb.$afreg().modify(|_, w| {
                                w.[<afsel $i>]()
                                    .variant(Alternate::<N, PushPull>::VARIANT)
                            });
                            rb.otyper().modify(|_, w| w.[<ot $i>]().push_pull());
                            rb.pupdr().modify(|_, w| w.[<pupd $i>]().floating());
                            rb.moder().modify(|_, w| w.[<mode $i>]().alternate());
                        });
                        $PXi { _mode: PhantomData }
                    }

                    /// Configures the pin for open-drain alternate function `N` with pull resistors disabled.
                    ///
                    /// Valid values of `N` are `0..=7` on `stm32g071` and `0..=10` on `stm32g0b1`.
                    /// Leaves `GPIOx_OSPEEDR` unchanged until [`Self::set_speed`] or
                    /// [`Self::speed`] is called.
                    pub fn into_alternate_open_drain<const N: u8>(
                        self,
                    ) -> $PXi<Alternate<N, OpenDrain>>
                    where
                        Alternate<N, OpenDrain>: AF,
                    {
                        critical_section::with(|_| {
                            let rb = unsafe { &(*$GPIO::ptr()) };
                            rb.$afreg().modify(|_, w| {
                                w.[<afsel $i>]()
                                    .variant(Alternate::<N, OpenDrain>::VARIANT)
                            });
                            rb.otyper().modify(|_, w| w.[<ot $i>]().open_drain());
                            rb.pupdr().modify(|_, w| w.[<pupd $i>]().floating());
                            rb.moder().modify(|_, w| w.[<mode $i>]().alternate());
                        });
                        $PXi { _mode: PhantomData }
                    }

                    #[allow(dead_code)]
                    pub(crate) fn set_alternate_function_mode(&self, mode: AltFunction) {
                        critical_section::with(|_| {
                            let rb = unsafe { &(*$GPIO::ptr()) };
                            rb.$afreg()
                                .modify(|_, w| w.[<afsel $i>]().variant(mode.into()));
                            rb.moder().modify(|_, w| w.[<mode $i>]().alternate());
                        });
                    }

                    /// Configures push-pull alternate-function mode with the given `speed` and
                    /// `pull` without passing through GPIO output mode.
                    #[allow(dead_code)]
                    pub(crate) fn setup_push_pull_af(
                        &mut self,
                        af: AltFunction,
                        speed: Speed,
                        pull: Pull,
                    ) {
                        critical_section::with(|_| {
                            let rb = unsafe { &(*$GPIO::ptr()) };
                            rb.$afreg()
                                .modify(|_, w| w.[<afsel $i>]().variant(af.into()));
                            rb.otyper().modify(|_, w| w.[<ot $i>]().push_pull());
                            rb.ospeedr().modify(|_, w| w.[<ospeed $i>]().variant(speed));
                            rb.pupdr().modify(|_, w| w.[<pupd $i>]().variant(pull));
                            rb.moder().modify(|_, w| w.[<mode $i>]().alternate());
                        });
                    }

                    /// Configures open-drain alternate-function mode with the given `speed` and
                    /// optional internal pull-up without driving the pad low through GPIO output mode.
                    #[allow(dead_code)]
                    pub(crate) fn setup_open_drain_af(
                        &mut self,
                        af: AltFunction,
                        speed: Speed,
                        pull_up: bool,
                    ) {
                        critical_section::with(|_| {
                            let rb = unsafe { &(*$GPIO::ptr()) };
                            rb.$afreg()
                                .modify(|_, w| w.[<afsel $i>]().variant(af.into()));
                            rb.otyper().modify(|_, w| w.[<ot $i>]().open_drain());
                            rb.ospeedr().modify(|_, w| w.[<ospeed $i>]().variant(speed));
                            rb.pupdr().modify(|_, w| {
                                if pull_up {
                                    w.[<pupd $i>]().pull_up()
                                } else {
                                    w.[<pupd $i>]().floating()
                                }
                            });
                            rb.moder().modify(|_, w| w.[<mode $i>]().alternate());
                        });
                    }
                }

                #[allow(unsafe_code)]
                impl<MODE> $PXi<MODE>
                where
                    MODE: OutputMode,
                {
                    /// Sets the pad output drive speed in `GPIOx_OSPEEDR`.
                    pub fn set_speed(&mut self, speed: Speed) {
                        critical_section::with(|_| {
                            let rb = unsafe { &(*$GPIO::ptr()) };
                            rb.ospeedr().modify(|_, w| w.[<ospeed $i>]().variant(speed));
                        });
                    }

                    /// Builder-style equivalent of [`Self::set_speed`].
                    #[must_use]
                    pub fn speed(mut self, speed: Speed) -> Self {
                        self.set_speed(speed);
                        self
                    }

                    /// Sets the pad internal pull resistor in `GPIOx_PUPDR`.
                    pub fn set_pull(&mut self, pull: Pull) {
                        critical_section::with(|_| {
                            let rb = unsafe { &(*$GPIO::ptr()) };
                            rb.pupdr().modify(|_, w| w.[<pupd $i>]().variant(pull));
                        });
                    }

                    /// Builder-style equivalent of [`Self::set_pull`].
                    #[must_use]
                    pub fn pull(mut self, pull: Pull) -> Self {
                        self.set_pull(pull);
                        self
                    }
                }

                impl<MODE> $PXi<MODE>
                where
                    MODE: Interruptable,
                {
                    #[doc = concat!("Routes this pin's port to `EXTI` line `", stringify!($i), "` in `EXTI_EXTICRx`.")]
                    pub fn make_interrupt_source(&mut self, exti: &mut EXTI) {
                        exti.$muxreg().modify(|_, w| w.$muxbits().$port());
                    }

                    #[doc = concat!("Sets the active `EXTI` trigger edge(s) for line `", stringify!($i), "`, clearing unselected edges.")]
                    pub fn trigger_on_edge(&mut self, edge: SignalEdge, exti: &mut EXTI) {
                        match edge {
                            SignalEdge::Rising => {
                                exti.rtsr1().modify(|_, w| w.[<rt $i>]().enabled());
                                exti.ftsr1().modify(|_, w| w.[<ft $i>]().disabled());
                            }
                            SignalEdge::Falling => {
                                exti.ftsr1().modify(|_, w| w.[<ft $i>]().enabled());
                                exti.rtsr1().modify(|_, w| w.[<rt $i>]().disabled());
                            }
                            SignalEdge::Both => {
                                exti.rtsr1().modify(|_, w| w.[<rt $i>]().enabled());
                                exti.ftsr1().modify(|_, w| w.[<ft $i>]().enabled());
                            }
                        }
                    }
                }

                impl<MODE> embedded_hal::digital::ErrorType for $PXi<MODE> {
                    type Error = !;
                }

                impl<MODE> embedded_hal::digital::InputPin for $PXi<Input<MODE>> {
                    #[allow(unsafe_code)]
                    fn is_high(&mut self) -> Result<bool, Self::Error> {
                        let rb = unsafe { &(*$GPIO::ptr()) };
                        Ok(rb.idr().read().[<id $i>]().is_high())
                    }

                    fn is_low(&mut self) -> Result<bool, Self::Error> {
                        self.is_high().map(|v| !v)
                    }
                }

                #[allow(unsafe_code)]
                impl<MODE> embedded_hal::digital::OutputPin for $PXi<Output<MODE>> {
                    fn set_high(&mut self) -> Result<(), Self::Error> {
                        let rb = unsafe { &(*$GPIO::ptr()) };
                        rb.bsrr().write(|w| w.[<bs $i>]().set_());
                        Ok(())
                    }

                    fn set_low(&mut self) -> Result<(), Self::Error> {
                        let rb = unsafe { &(*$GPIO::ptr()) };
                        rb.bsrr().write(|w| w.[<br $i>]().reset());
                        Ok(())
                    }
                }

                impl<MODE> embedded_hal::digital::StatefulOutputPin for $PXi<Output<MODE>> {
                    #[allow(unsafe_code)]
                    fn is_set_high(&mut self) -> Result<bool, Self::Error> {
                        let rb = unsafe { &(*$GPIO::ptr()) };
                        Ok(rb.odr().read().[<od $i>]().is_high())
                    }

                    fn is_set_low(&mut self) -> Result<bool, Self::Error> {
                        self.is_set_high().map(|v| !v)
                    }
                }

                impl<MODE> super::output_group::sealed::PortOutputPin for $PXi<Output<MODE>> {
                    type Port = $GPIO;
                    const PIN: u8 = $i;
                }

                impl<MODE> super::output_group::PortOutputPin for $PXi<Output<MODE>> {}
            )+
        }
    }
    };
}

gpio!(GPIOA, pa, [
    PA0:  (0,  Analog, afrl, exticr1, exti0),
    PA1:  (1,  Analog, afrl, exticr1, exti1),
    PA2:  (2,  Analog, afrl, exticr1, exti2),
    PA3:  (3,  Analog, afrl, exticr1, exti3),
    PA4:  (4,  Analog, afrl, exticr2, exti4),
    PA5:  (5,  Analog, afrl, exticr2, exti5),
    PA6:  (6,  Analog, afrl, exticr2, exti6),
    PA7:  (7,  Analog, afrl, exticr2, exti7),
    PA8:  (8,  Analog, afrh, exticr3, exti8),
    PA9:  (9,  Analog, afrh, exticr3, exti9),
    PA10: (10, Analog, afrh, exticr3, exti10),
    PA11: (11, Analog, afrh, exticr3, exti11),
    PA12: (12, Analog, afrh, exticr4, exti12),
    PA13: (13, Alternate<0>, afrh, exticr4, exti13),
    PA14: (14, Alternate<0>, afrh, exticr4, exti14),
    PA15: (15, Analog, afrh, exticr4, exti15),
]);

gpio!(GPIOB, pb, [
    PB0:  (0,  Analog, afrl, exticr1, exti0),
    PB1:  (1,  Analog, afrl, exticr1, exti1),
    PB2:  (2,  Analog, afrl, exticr1, exti2),
    PB3:  (3,  Analog, afrl, exticr1, exti3),
    PB4:  (4,  Analog, afrl, exticr2, exti4),
    PB5:  (5,  Analog, afrl, exticr2, exti5),
    PB6:  (6,  Analog, afrl, exticr2, exti6),
    PB7:  (7,  Analog, afrl, exticr2, exti7),
    PB8:  (8,  Analog, afrh, exticr3, exti8),
    PB9:  (9,  Analog, afrh, exticr3, exti9),
    PB10: (10, Analog, afrh, exticr3, exti10),
    PB11: (11, Analog, afrh, exticr3, exti11),
    PB12: (12, Analog, afrh, exticr4, exti12),
    PB13: (13, Analog, afrh, exticr4, exti13),
    PB14: (14, Analog, afrh, exticr4, exti14),
    PB15: (15, Analog, afrh, exticr4, exti15),
]);

gpio!(GPIOC, pc, [
    PC0:  (0,  Analog, afrl, exticr1, exti0),
    PC1:  (1,  Analog, afrl, exticr1, exti1),
    PC2:  (2,  Analog, afrl, exticr1, exti2),
    PC3:  (3,  Analog, afrl, exticr1, exti3),
    PC4:  (4,  Analog, afrl, exticr2, exti4),
    PC5:  (5,  Analog, afrl, exticr2, exti5),
    PC6:  (6,  Analog, afrl, exticr2, exti6),
    PC7:  (7,  Analog, afrl, exticr2, exti7),
    PC8:  (8,  Analog, afrh, exticr3, exti8),
    PC9:  (9,  Analog, afrh, exticr3, exti9),
    PC10: (10, Analog, afrh, exticr3, exti10),
    PC11: (11, Analog, afrh, exticr3, exti11),
    PC12: (12, Analog, afrh, exticr4, exti12),
    PC13: (13, Analog, afrh, exticr4, exti13),
    PC14: (14, Analog, afrh, exticr4, exti14),
    PC15: (15, Analog, afrh, exticr4, exti15),
]);

gpio!(GPIOD, pd, [
    PD0:  (0,  Analog, afrl, exticr1, exti0),
    PD1:  (1,  Analog, afrl, exticr1, exti1),
    PD2:  (2,  Analog, afrl, exticr1, exti2),
    PD3:  (3,  Analog, afrl, exticr1, exti3),
    PD4:  (4,  Analog, afrl, exticr2, exti4),
    PD5:  (5,  Analog, afrl, exticr2, exti5),
    PD6:  (6,  Analog, afrl, exticr2, exti6),
    PD7:  (7,  Analog, afrl, exticr2, exti7),
    PD8:  (8,  Analog, afrh, exticr3, exti8),
    PD9:  (9,  Analog, afrh, exticr3, exti9),
    PD10: (10, Analog, afrh, exticr3, exti10),
    PD11: (11, Analog, afrh, exticr3, exti11),
    PD12: (12, Analog, afrh, exticr4, exti12),
    PD13: (13, Analog, afrh, exticr4, exti13),
    PD14: (14, Analog, afrh, exticr4, exti14),
    PD15: (15, Analog, afrh, exticr4, exti15),
]);

#[cfg(feature = "stm32g0b1")]
gpio!(GPIOE, pe, [
    PE0:  (0,  Analog, afrl, exticr1, exti0),
    PE1:  (1,  Analog, afrl, exticr1, exti1),
    PE2:  (2,  Analog, afrl, exticr1, exti2),
    PE3:  (3,  Analog, afrl, exticr1, exti3),
    PE4:  (4,  Analog, afrl, exticr2, exti4),
    PE5:  (5,  Analog, afrl, exticr2, exti5),
    PE6:  (6,  Analog, afrl, exticr2, exti6),
    PE7:  (7,  Analog, afrl, exticr2, exti7),
    PE8:  (8,  Analog, afrh, exticr3, exti8),
    PE9:  (9,  Analog, afrh, exticr3, exti9),
    PE10: (10, Analog, afrh, exticr3, exti10),
    PE11: (11, Analog, afrh, exticr3, exti11),
    PE12: (12, Analog, afrh, exticr4, exti12),
    PE13: (13, Analog, afrh, exticr4, exti13),
    PE14: (14, Analog, afrh, exticr4, exti14),
    PE15: (15, Analog, afrh, exticr4, exti15),
]);

gpio!(GPIOF, pf, [
    PF0:  (0,  Analog, afrl, exticr1, exti0),
    PF1:  (1,  Analog, afrl, exticr1, exti1),
    PF2:  (2,  Analog, afrl, exticr1, exti2),
    PF3:  (3,  Analog, afrl, exticr1, exti3),
    PF4:  (4,  Analog, afrl, exticr2, exti4),
    PF5:  (5,  Analog, afrl, exticr2, exti5),
    PF6:  (6,  Analog, afrl, exticr2, exti6),
    PF7:  (7,  Analog, afrl, exticr2, exti7),
    PF8:  (8,  Analog, afrh, exticr3, exti8),
    PF9:  (9,  Analog, afrh, exticr3, exti9),
    PF10: (10, Analog, afrh, exticr3, exti10),
    PF11: (11, Analog, afrh, exticr3, exti11),
    PF12: (12, Analog, afrh, exticr4, exti12),
    PF13: (13, Analog, afrh, exticr4, exti13),
    PF14: (14, Analog, afrh, exticr4, exti14),
    PF15: (15, Analog, afrh, exticr4, exti15),
]);

#[cfg(test)]
mod test {
    use super::marker::AF;
    use super::*;

    #[test]
    fn test_alternate_function_mapping() {
        assert_eq!(
            ALTERNATE_FUNCTION::from(AltFunction::AF0),
            <Alternate<0> as AF>::VARIANT
        );
        assert_eq!(
            ALTERNATE_FUNCTION::from(AltFunction::AF4),
            <Alternate<4, OpenDrain> as AF>::VARIANT
        );
        assert_eq!(
            ALTERNATE_FUNCTION::from(AltFunction::AF7),
            <Alternate<7> as AF>::VARIANT
        );

        #[cfg(feature = "stm32g0b1")]
        {
            assert_eq!(
                ALTERNATE_FUNCTION::from(AltFunction::AF8),
                <Alternate<8, OpenDrain> as AF>::VARIANT
            );
            assert_eq!(
                ALTERNATE_FUNCTION::from(AltFunction::AF9),
                <Alternate<9> as AF>::VARIANT
            );
            assert_eq!(
                ALTERNATE_FUNCTION::from(AltFunction::AF10),
                <Alternate<10> as AF>::VARIANT
            );
        }
    }
}
