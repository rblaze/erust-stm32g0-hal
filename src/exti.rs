//! Extended interrupt and event controller (`EXTI`) mask and pending-flag helpers.

use paste::paste;

use crate::gpio::SignalEdge;
use crate::pac::EXTI;

/// `EXTI` configurable and direct wakeup event lines (RM0444 Table 65).
#[derive(Debug, Eq, PartialEq, PartialOrd, Ord, Clone, Copy, Hash)]
pub enum Event {
    Gpio0 = 0,
    Gpio1 = 1,
    Gpio2 = 2,
    Gpio3 = 3,
    Gpio4 = 4,
    Gpio5 = 5,
    Gpio6 = 6,
    Gpio7 = 7,
    Gpio8 = 8,
    Gpio9 = 9,
    Gpio10 = 10,
    Gpio11 = 11,
    Gpio12 = 12,
    Gpio13 = 13,
    Gpio14 = 14,
    Gpio15 = 15,
    Pvd = 16,
    Comp1 = 17,
    Comp2 = 18,
    Rtc = 19,
    #[cfg(feature = "stm32g0b1")]
    Comp3 = 20,
    Tamp = 21,
    #[cfg(feature = "stm32g0b1")]
    I2c2 = 22,
    I2c1 = 23,
    #[cfg(feature = "stm32g0b1")]
    Usart3 = 24,
    Usart1 = 25,
    Usart2 = 26,
    Cec = 27,
    LpUart1 = 28,
    LpTim1 = 29,
    LpTim2 = 30,
    LseCss = 31,
    Ucpd1 = 32,
    Ucpd2 = 33,
    #[cfg(feature = "stm32g0b1")]
    Vddio2 = 34,
    #[cfg(feature = "stm32g0b1")]
    LpUart2 = 35,
    #[cfg(feature = "stm32g0b1")]
    Usb = 36,
}

/// Extension trait for managing `EXTI` interrupt masks and edge pending flags.
pub trait ExtiExt {
    /// Unmasks CPU interrupt generation for `ev` in `EXTI_IMR1` / `EXTI_IMR2`.
    ///
    /// For `GPIO` lines (`Event::Gpio0`..`Event::Gpio15`), also configure the pin's port
    /// multiplexer and edge trigger using `make_interrupt_source` and `trigger_on_edge`.
    fn listen(&mut self, ev: Event);

    /// Masks CPU interrupt generation for `ev` and clears any latched `EXTI` pending flags.
    fn unlisten(&mut self, ev: Event);

    /// Reports whether `ev` has a latched edge pending flag matching `edge`.
    ///
    /// Direct peripheral wakeup lines have no pending flag in `EXTI` (RM0444 §13.4) and
    /// always return `false`; check the originating peripheral's status register instead.
    #[must_use]
    fn is_pending(&self, ev: Event, edge: SignalEdge) -> bool;

    /// Clears both rising and falling `EXTI` pending flags for configurable lines.
    ///
    /// No-ops for direct peripheral wakeup lines, whose pending flags reside in the
    /// originating peripheral rather than `EXTI` (RM0444 §13.4).
    fn unpend(&mut self, ev: Event);
}

macro_rules! impl_exti {
    (
        configurable: [
            $( $(#[$c_meta:meta])* $c_variant:ident => ($imr:ident, $rpr:ident, $fpr:ident, $n:literal) ),+ $(,)?
        ],
        direct: [
            $( $(#[$d_meta:meta])* $d_variant:ident => ($d_imr:ident, $d_n:literal) ),+ $(,)?
        ] $(,)?
    ) => {
        paste! {
            impl ExtiExt for EXTI {
                fn listen(&mut self, ev: Event) {
                    match ev {
                        $(
                            $(#[$c_meta])*
                            Event::$c_variant => {
                                self.$imr().modify(|_, w| w.[<im $n>]().unmasked());
                            }
                        )+
                        $(
                            $(#[$d_meta])*
                            Event::$d_variant => {
                                self.$d_imr().modify(|_, w| w.[<im $d_n>]().unmasked());
                            }
                        )+
                    }
                }

                fn unlisten(&mut self, ev: Event) {
                    // Mask before unpending so an edge arriving during teardown cannot relatch.
                    match ev {
                        $(
                            $(#[$c_meta])*
                            Event::$c_variant => {
                                self.$imr().modify(|_, w| w.[<im $n>]().masked());
                            }
                        )+
                        $(
                            $(#[$d_meta])*
                            Event::$d_variant => {
                                self.$d_imr().modify(|_, w| w.[<im $d_n>]().masked());
                            }
                        )+
                    }
                    self.unpend(ev);
                }

                fn is_pending(&self, ev: Event, edge: SignalEdge) -> bool {
                    match ev {
                        $(
                            $(#[$c_meta])*
                            Event::$c_variant => match edge {
                                SignalEdge::Rising => self.$rpr().read().[<rpif $n>]().is_pending(),
                                SignalEdge::Falling => self.$fpr().read().[<fpif $n>]().is_pending(),
                                SignalEdge::Both => {
                                    self.$rpr().read().[<rpif $n>]().is_pending()
                                        || self.$fpr().read().[<fpif $n>]().is_pending()
                                }
                            },
                        )+
                        // Direct lines bypass the EXTI edge detector and have no bits in RPRx/FPRx
                        // (RM0444 §13.3–13.4); the originating peripheral latches pending status.
                        $(
                            $(#[$d_meta])*
                            Event::$d_variant => false,
                        )+
                    }
                }

                fn unpend(&mut self, ev: Event) {
                    match ev {
                        $(
                            $(#[$c_meta])*
                            Event::$c_variant => {
                                self.$rpr().write(|w| w.[<rpif $n>]().clear());
                                self.$fpr().write(|w| w.[<fpif $n>]().clear());
                            }
                        )+
                        $(
                            $(#[$d_meta])*
                            Event::$d_variant => {}
                        )+
                    }
                }
            }
        }
    };
}

impl_exti!(
    configurable: [
        Gpio0 => (imr1, rpr1, fpr1, 0),
        Gpio1 => (imr1, rpr1, fpr1, 1),
        Gpio2 => (imr1, rpr1, fpr1, 2),
        Gpio3 => (imr1, rpr1, fpr1, 3),
        Gpio4 => (imr1, rpr1, fpr1, 4),
        Gpio5 => (imr1, rpr1, fpr1, 5),
        Gpio6 => (imr1, rpr1, fpr1, 6),
        Gpio7 => (imr1, rpr1, fpr1, 7),
        Gpio8 => (imr1, rpr1, fpr1, 8),
        Gpio9 => (imr1, rpr1, fpr1, 9),
        Gpio10 => (imr1, rpr1, fpr1, 10),
        Gpio11 => (imr1, rpr1, fpr1, 11),
        Gpio12 => (imr1, rpr1, fpr1, 12),
        Gpio13 => (imr1, rpr1, fpr1, 13),
        Gpio14 => (imr1, rpr1, fpr1, 14),
        Gpio15 => (imr1, rpr1, fpr1, 15),
        Pvd => (imr1, rpr1, fpr1, 16),
        Comp1 => (imr1, rpr1, fpr1, 17),
        Comp2 => (imr1, rpr1, fpr1, 18),
        #[cfg(feature = "stm32g0b1")]
        Comp3 => (imr1, rpr1, fpr1, 20),
        #[cfg(feature = "stm32g0b1")]
        Vddio2 => (imr2, rpr2, fpr2, 34),
    ],
    direct: [
        Rtc => (imr1, 19),
        Tamp => (imr1, 21),
        #[cfg(feature = "stm32g0b1")]
        I2c2 => (imr1, 22),
        I2c1 => (imr1, 23),
        #[cfg(feature = "stm32g0b1")]
        Usart3 => (imr1, 24),
        Usart1 => (imr1, 25),
        Usart2 => (imr1, 26),
        Cec => (imr1, 27),
        LpUart1 => (imr1, 28),
        LpTim1 => (imr1, 29),
        LpTim2 => (imr1, 30),
        LseCss => (imr1, 31),
        Ucpd1 => (imr2, 32),
        Ucpd2 => (imr2, 33),
        #[cfg(feature = "stm32g0b1")]
        LpUart2 => (imr2, 35),
        #[cfg(feature = "stm32g0b1")]
        Usb => (imr2, 36),
    ],
);
