//! Atomic multi-pin output updates on a single `GPIO` port via `GPIOx_BSRR`.

use crate::gpio::PinState;
use crate::pac::gpioa::BSRR;

pub(crate) mod sealed {
    use crate::gpio::PinState;
    use crate::pac::gpioa::BSRR;

    pub trait Port {
        /// Returns a reference to this port's `GPIOx_BSRR` register.
        ///
        /// # Safety
        ///
        /// The caller must only set `BSn`/`BRn` bits for pins it exclusively owns on this port.
        #[allow(unsafe_code)]
        unsafe fn bsrr() -> &'static BSRR;
    }

    pub trait PortOutputPin {
        type Port: Port;
        const PIN: u8;
    }

    pub trait OutputPinSet {
        type Port: Port;
        const LEN: usize;

        fn write_all_to_bsrr(state: PinState, bsrr: &BSRR);
        fn write_bits_to_bsrr(bits: u16, bsrr: &BSRR);
    }

    pub trait OutputPinArray<const N: usize>: OutputPinSet {
        fn write_states_to_bsrr(states: [PinState; N], bsrr: &BSRR);
        fn write_optional_to_bsrr(states: [Option<PinState>; N], bsrr: &BSRR);
    }
}

/// Sealed marker trait for `GPIO` port peripherals.
pub trait Port: sealed::Port {}

/// Sealed marker trait for a `GPIO` pin configured in output mode on a specific [`Port`].
pub trait PortOutputPin: sealed::PortOutputPin {}

/// Sealed marker trait for a tuple of 1 to 16 [`PortOutputPin`] handles on the same [`Port`].
pub trait OutputPinSet: sealed::OutputPinSet {}

/// Sealed marker trait linking an [`OutputPinSet`] tuple to its fixed pin count `N`.
pub trait OutputPinArray<const N: usize>: OutputPinSet + sealed::OutputPinArray<N> {}

/// Owned zero-sized group of 1 to 16 output pins on the same `GPIO` port.
///
/// Every update writes once to `GPIOx_BSRR` (RM0444 §7.3.6 and §7.5.7), changing all selected
/// pins simultaneously without a critical section or disturbances to ungrouped pins on the port.
///
/// Pin modes may mix push-pull and open-drain outputs on the same port. Tuples crossing ports or
/// containing non-output pins fail to compile.
///
/// # Examples
///
/// ```no_run
/// use stm32g0_hal::gpio::{GpioExt, OutputGroup, PinState};
/// use stm32g0_hal::pac::GPIOB;
/// use stm32g0_hal::rcc::Rcc;
///
/// fn drive_bus(gpiob: GPIOB, rcc: &mut Rcc) {
///     let gpiob = gpiob.split(rcc);
///     let mut bus = OutputGroup::new((
///         gpiob.pb3.into_push_pull_output(),
///         gpiob.pb5.into_push_pull_output(),
///         gpiob.pb6.into_open_drain_output(),
///         gpiob.pb7.into_push_pull_output(),
///     ));
///
///     // Bit 0 maps to pb3 and bit 3 maps to pb7.
///     bus.set_bits(0b1010);
///     bus.set_states([PinState::High, PinState::Low, PinState::High, PinState::Low]);
///     bus.set_optional([Some(PinState::High), None, Some(PinState::Low), None]);
///     bus.set_all_low();
///
///     let (_pb3, _pb5, _pb6, _pb7) = bus.release();
/// }
/// ```
///
/// Mixing pins from different ports fails to compile:
///
/// ```compile_fail
/// use stm32g0_hal::gpio::{Output, OutputGroup, PushPull, gpioa::PA0, gpiob::PB0};
/// fn check(pa0: PA0<Output<PushPull>>, pb0: PB0<Output<PushPull>>) {
///     let _group = OutputGroup::new((pa0, pb0));
/// }
/// ```
///
/// Including a non-output pin fails to compile:
///
/// ```compile_fail
/// use stm32g0_hal::gpio::{Analog, Output, OutputGroup, PushPull, gpioa::{PA0, PA1}};
/// fn check(pa0: PA0<Output<PushPull>>, pa1: PA1<Analog>) {
///     let _group = OutputGroup::new((pa0, pa1));
/// }
/// ```
///
/// Passing an array whose length does not match the tuple arity fails to compile:
///
/// ```compile_fail
/// use stm32g0_hal::gpio::{Output, OutputGroup, PinState, PushPull, gpioa::{PA0, PA1}};
/// fn check(pa0: PA0<Output<PushPull>>, pa1: PA1<Output<PushPull>>) {
///     let mut group = OutputGroup::new((pa0, pa1));
///     group.set_states([PinState::High, PinState::Low, PinState::High]);
/// }
/// ```
///
/// Passing a mismatched optional array length fails to compile:
///
/// ```compile_fail
/// use stm32g0_hal::gpio::{Output, OutputGroup, PinState, PushPull, gpioa::{PA0, PA1}};
/// fn check(pa0: PA0<Output<PushPull>>, pa1: PA1<Output<PushPull>>) {
///     let mut group = OutputGroup::new((pa0, pa1));
///     group.set_optional([Some(PinState::High)]);
/// }
/// ```
#[derive(Debug)]
pub struct OutputGroup<PINS> {
    pins: PINS,
}

impl<PINS: OutputPinSet> OutputGroup<PINS> {
    /// Number of pins owned by this group (1 to 16).
    pub const LEN: usize = <PINS as sealed::OutputPinSet>::LEN;

    /// Wraps a tuple of 1 to 16 output pins on the same port.
    pub const fn new(pins: PINS) -> Self {
        Self { pins }
    }

    pub const fn pin_count(&self) -> usize {
        Self::LEN
    }

    /// Drives every pin in the group to `state` in one atomic `GPIOx_BSRR` write.
    pub fn set_all(&mut self, state: PinState) {
        #[allow(unsafe_code)]
        // SAFETY: `self` owns every pin in `PINS` on `PINS::Port`. `PINS::write_all_to_bsrr`
        // only sets `BSn`/`BRn` bits for those pins, and `GPIOx_BSRR` writes are atomic and leave
        // unreferenced pins unchanged (RM0444 §7.3.6).
        let bsrr = unsafe { <PINS::Port as sealed::Port>::bsrr() };
        PINS::write_all_to_bsrr(state, bsrr);
    }

    /// Drives every pin in the group high in one atomic `GPIOx_BSRR` write.
    pub fn set_all_high(&mut self) {
        self.set_all(PinState::High);
    }

    /// Drives every pin in the group low in one atomic `GPIOx_BSRR` write.
    pub fn set_all_low(&mut self) {
        self.set_all(PinState::Low);
    }

    /// Drives the grouped pins from a packed bitmask in one atomic `GPIOx_BSRR` write.
    ///
    /// Bit `0` maps to the first pin in the tuple, not the hardware pin number. Bits at or above
    /// [`Self::LEN`] are ignored.
    pub fn set_bits(&mut self, bits: u16) {
        #[allow(unsafe_code)]
        // SAFETY: `self` owns every pin in `PINS` on `PINS::Port`. `PINS::write_bits_to_bsrr`
        // only sets `BSn`/`BRn` bits for those pins, and `GPIOx_BSRR` writes are atomic and leave
        // unreferenced pins unchanged (RM0444 §7.3.6).
        let bsrr = unsafe { <PINS::Port as sealed::Port>::bsrr() };
        PINS::write_bits_to_bsrr(bits, bsrr);
    }

    /// Drives each pin to the matching entry in `states` in one atomic `GPIOx_BSRR` write.
    ///
    /// Index `0` maps to the first pin in the tuple.
    pub fn set_states<const N: usize>(&mut self, states: [PinState; N])
    where
        PINS: OutputPinArray<N>,
    {
        #[allow(unsafe_code)]
        // SAFETY: `self` owns every pin in `PINS` on `PINS::Port`. `PINS::write_states_to_bsrr`
        // only sets `BSn`/`BRn` bits for those pins, and `GPIOx_BSRR` writes are atomic and leave
        // unreferenced pins unchanged (RM0444 §7.3.6).
        let bsrr = unsafe { <PINS::Port as sealed::Port>::bsrr() };
        PINS::write_states_to_bsrr(states, bsrr);
    }

    /// Updates pins with `Some(state)` in one atomic `GPIOx_BSRR` write.
    ///
    /// Entries set to `None` leave the matching pin unchanged. When all entries are `None`, the
    /// write sends `0` to `GPIOx_BSRR`, which hardware ignores (RM0444 §7.5.7).
    pub fn set_optional<const N: usize>(&mut self, states: [Option<PinState>; N])
    where
        PINS: OutputPinArray<N>,
    {
        #[allow(unsafe_code)]
        // SAFETY: `self` owns every pin in `PINS` on `PINS::Port`. `PINS::write_optional_to_bsrr`
        // only sets `BSn`/`BRn` bits for those pins, and `GPIOx_BSRR` writes are atomic and leave
        // unreferenced pins unchanged (RM0444 §7.3.6).
        let bsrr = unsafe { <PINS::Port as sealed::Port>::bsrr() };
        PINS::write_optional_to_bsrr(states, bsrr);
    }

    #[cfg(test)]
    fn set_all_reg(&mut self, state: PinState, bsrr: &BSRR) {
        PINS::write_all_to_bsrr(state, bsrr);
    }

    #[cfg(test)]
    fn set_bits_reg(&mut self, bits: u16, bsrr: &BSRR) {
        PINS::write_bits_to_bsrr(bits, bsrr);
    }

    #[cfg(test)]
    fn set_states_reg<const N: usize>(&mut self, states: [PinState; N], bsrr: &BSRR)
    where
        PINS: OutputPinArray<N>,
    {
        PINS::write_states_to_bsrr(states, bsrr);
    }

    #[cfg(test)]
    fn set_optional_reg<const N: usize>(&mut self, states: [Option<PinState>; N], bsrr: &BSRR)
    where
        PINS: OutputPinArray<N>,
    {
        PINS::write_optional_to_bsrr(states, bsrr);
    }
}

impl<PINS> OutputGroup<PINS> {
    pub const fn pins(&self) -> &PINS {
        &self.pins
    }

    /// Returns a mutable reference to the grouped pin tuple.
    ///
    /// Callers can read state or adjust speed and pull settings, but cannot move a pin out or
    /// change its typestate mode.
    pub const fn pins_mut(&mut self) -> &mut PINS {
        &mut self.pins
    }

    pub fn release(self) -> PINS {
        self.pins
    }
}

macro_rules! impl_output_pin_set {
    ($len:literal => $(($idx:tt, $P:ident)),+ $(,)?) => {
        impl<PORT, $($P,)+> sealed::OutputPinSet for ($($P,)+)
        where
            PORT: sealed::Port,
            $($P: sealed::PortOutputPin<Port = PORT>,)+
        {
            type Port = PORT;
            const LEN: usize = $len;

            #[inline(always)]
            fn write_all_to_bsrr(state: PinState, bsrr: &BSRR) {
                bsrr.write(|w| {
                    match state {
                        PinState::High => {
                            $(w.bs($P::PIN).set_();)+
                        }
                        PinState::Low => {
                            $(w.br($P::PIN).reset();)+
                        }
                    }
                    w
                });
            }

            #[inline(always)]
            fn write_bits_to_bsrr(bits: u16, bsrr: &BSRR) {
                bsrr.write(|w| {
                    $(
                        if (bits & (1u16 << $idx)) != 0 {
                            w.bs($P::PIN).set_();
                        } else {
                            w.br($P::PIN).reset();
                        }
                    )+
                    w
                });
            }
        }

        impl<PORT, $($P,)+> OutputPinSet for ($($P,)+)
        where
            PORT: sealed::Port,
            $($P: sealed::PortOutputPin<Port = PORT>,)+
        {}

        impl<PORT, $($P,)+> sealed::OutputPinArray<$len> for ($($P,)+)
        where
            PORT: sealed::Port,
            $($P: sealed::PortOutputPin<Port = PORT>,)+
        {
            #[inline(always)]
            fn write_states_to_bsrr(states: [PinState; $len], bsrr: &BSRR) {
                bsrr.write(|w| {
                    $(
                        match states[$idx] {
                            PinState::High => {
                                w.bs($P::PIN).set_();
                            }
                            PinState::Low => {
                                w.br($P::PIN).reset();
                            }
                        }
                    )+
                    w
                });
            }

            #[inline(always)]
            fn write_optional_to_bsrr(states: [Option<PinState>; $len], bsrr: &BSRR) {
                bsrr.write(|w| {
                    $(
                        match states[$idx] {
                            Some(PinState::High) => {
                                w.bs($P::PIN).set_();
                            }
                            Some(PinState::Low) => {
                                w.br($P::PIN).reset();
                            }
                            None => {}
                        }
                    )+
                    w
                });
            }
        }

        impl<PORT, $($P,)+> OutputPinArray<$len> for ($($P,)+)
        where
            PORT: sealed::Port,
            $($P: sealed::PortOutputPin<Port = PORT>,)+
        {}
    };
}

impl_output_pin_set!(1 => (0, P0));
impl_output_pin_set!(2 => (0, P0), (1, P1));
impl_output_pin_set!(3 => (0, P0), (1, P1), (2, P2));
impl_output_pin_set!(4 => (0, P0), (1, P1), (2, P2), (3, P3));
impl_output_pin_set!(5 => (0, P0), (1, P1), (2, P2), (3, P3), (4, P4));
impl_output_pin_set!(6 => (0, P0), (1, P1), (2, P2), (3, P3), (4, P4), (5, P5));
impl_output_pin_set!(7 => (0, P0), (1, P1), (2, P2), (3, P3), (4, P4), (5, P5), (6, P6));
impl_output_pin_set!(8 => (0, P0), (1, P1), (2, P2), (3, P3), (4, P4), (5, P5), (6, P6), (7, P7));
impl_output_pin_set!(9 => (0, P0), (1, P1), (2, P2), (3, P3), (4, P4), (5, P5), (6, P6), (7, P7), (8, P8));
impl_output_pin_set!(10 => (0, P0), (1, P1), (2, P2), (3, P3), (4, P4), (5, P5), (6, P6), (7, P7), (8, P8), (9, P9));
impl_output_pin_set!(11 => (0, P0), (1, P1), (2, P2), (3, P3), (4, P4), (5, P5), (6, P6), (7, P7), (8, P8), (9, P9), (10, P10));
impl_output_pin_set!(12 => (0, P0), (1, P1), (2, P2), (3, P3), (4, P4), (5, P5), (6, P6), (7, P7), (8, P8), (9, P9), (10, P10), (11, P11));
impl_output_pin_set!(13 => (0, P0), (1, P1), (2, P2), (3, P3), (4, P4), (5, P5), (6, P6), (7, P7), (8, P8), (9, P9), (10, P10), (11, P11), (12, P12));
impl_output_pin_set!(14 => (0, P0), (1, P1), (2, P2), (3, P3), (4, P4), (5, P5), (6, P6), (7, P7), (8, P8), (9, P9), (10, P10), (11, P11), (12, P12), (13, P13));
impl_output_pin_set!(15 => (0, P0), (1, P1), (2, P2), (3, P3), (4, P4), (5, P5), (6, P6), (7, P7), (8, P8), (9, P9), (10, P10), (11, P11), (12, P12), (13, P13), (14, P14));
impl_output_pin_set!(16 => (0, P0), (1, P1), (2, P2), (3, P3), (4, P4), (5, P5), (6, P6), (7, P7), (8, P8), (9, P9), (10, P10), (11, P11), (12, P12), (13, P13), (14, P14), (15, P15));

#[cfg(test)]
mod tests {
    use core::mem::{MaybeUninit, size_of};

    use super::*;
    use crate::gpio::gpioa::{
        PA0, PA1, PA2, PA3, PA4, PA5, PA6, PA7, PA8, PA9, PA10, PA11, PA12, PA13, PA14, PA15,
    };
    use crate::gpio::gpiob::{PB3, PB5, PB6, PB7};
    use crate::gpio::{OpenDrain, Output, PushPull};

    #[allow(unsafe_code)]
    fn read_bsrr(bsrr: &BSRR) -> u32 {
        unsafe { bsrr.as_ptr().read_volatile() }
    }

    #[test]
    fn test_zero_size_and_counts() {
        let single = OutputGroup::new((PA3::<Output<PushPull>>::mock(),));
        assert_eq!(size_of_val(&single), 0);
        assert_eq!(single.pin_count(), 1);
        assert_eq!(
            OutputGroup::<(PA3<Output<PushPull>>,)>::LEN,
            single.pin_count()
        );

        let mixed = OutputGroup::new((
            PB3::<Output<PushPull>>::mock(),
            PB5::<Output<OpenDrain>>::mock(),
            PB6::<Output<PushPull>>::mock(),
            PB7::<Output<OpenDrain>>::mock(),
        ));
        assert_eq!(size_of_val(&mixed), 0);
        assert_eq!(mixed.pin_count(), 4);

        type FullPortA = (
            PA0<Output<PushPull>>,
            PA1<Output<PushPull>>,
            PA2<Output<PushPull>>,
            PA3<Output<PushPull>>,
            PA4<Output<PushPull>>,
            PA5<Output<PushPull>>,
            PA6<Output<PushPull>>,
            PA7<Output<PushPull>>,
            PA8<Output<PushPull>>,
            PA9<Output<PushPull>>,
            PA10<Output<PushPull>>,
            PA11<Output<PushPull>>,
            PA12<Output<PushPull>>,
            PA13<Output<PushPull>>,
            PA14<Output<PushPull>>,
            PA15<Output<PushPull>>,
        );
        assert_eq!(size_of::<OutputGroup<FullPortA>>(), 0);
        assert_eq!(OutputGroup::<FullPortA>::LEN, 16);
    }

    #[test]
    #[allow(unsafe_code)]
    fn test_set_all_single_sparse_and_full_port() {
        let regs =
            unsafe { MaybeUninit::<crate::pac::gpioa::RegisterBlock>::zeroed().assume_init() };

        let mut single = OutputGroup::new((PA3::<Output<PushPull>>::mock(),));
        single.set_all_reg(PinState::High, regs.bsrr());
        assert_eq!(read_bsrr(regs.bsrr()), 1 << 3);
        single.set_all_reg(PinState::Low, regs.bsrr());
        assert_eq!(read_bsrr(regs.bsrr()), 1 << (3 + 16));

        let mut sparse = OutputGroup::new((
            PA0::<Output<PushPull>>::mock(),
            PA5::<Output<OpenDrain>>::mock(),
            PA15::<Output<PushPull>>::mock(),
        ));
        sparse.set_all_reg(PinState::High, regs.bsrr());
        assert_eq!(read_bsrr(regs.bsrr()), (1 << 0) | (1 << 5) | (1 << 15));
        sparse.set_all_reg(PinState::Low, regs.bsrr());
        assert_eq!(
            read_bsrr(regs.bsrr()),
            (1 << 16) | (1 << (5 + 16)) | (1 << (15 + 16))
        );

        let mut full = OutputGroup::new((
            PA0::<Output<PushPull>>::mock(),
            PA1::<Output<PushPull>>::mock(),
            PA2::<Output<PushPull>>::mock(),
            PA3::<Output<PushPull>>::mock(),
            PA4::<Output<PushPull>>::mock(),
            PA5::<Output<PushPull>>::mock(),
            PA6::<Output<PushPull>>::mock(),
            PA7::<Output<PushPull>>::mock(),
            PA8::<Output<PushPull>>::mock(),
            PA9::<Output<PushPull>>::mock(),
            PA10::<Output<PushPull>>::mock(),
            PA11::<Output<PushPull>>::mock(),
            PA12::<Output<PushPull>>::mock(),
            PA13::<Output<PushPull>>::mock(),
            PA14::<Output<PushPull>>::mock(),
            PA15::<Output<PushPull>>::mock(),
        ));
        assert_eq!(full.pin_count(), 16);
        full.set_all_reg(PinState::High, regs.bsrr());
        assert_eq!(read_bsrr(regs.bsrr()), 0x0000_FFFF);
        full.set_all_reg(PinState::Low, regs.bsrr());
        assert_eq!(read_bsrr(regs.bsrr()), 0xFFFF_0000);
    }

    #[test]
    #[allow(unsafe_code)]
    fn test_set_bits_states_and_optional_on_gpiob() {
        let regs =
            unsafe { MaybeUninit::<crate::pac::gpiob::RegisterBlock>::zeroed().assume_init() };

        let mut bus = OutputGroup::new((
            PB3::<Output<PushPull>>::mock(),
            PB5::<Output<PushPull>>::mock(),
            PB6::<Output<OpenDrain>>::mock(),
            PB7::<Output<PushPull>>::mock(),
        ));

        // 0b1010: pb3=Low, pb5=High, pb6=Low, pb7=High. Upper bits (0xFFF0) must be ignored.
        let expected_bsrr = (1 << 5) | (1 << 7) | (1 << (3 + 16)) | (1 << (6 + 16));
        bus.set_bits_reg(0b1010, regs.bsrr());
        assert_eq!(read_bsrr(regs.bsrr()), expected_bsrr);
        bus.set_bits_reg(0xFFFA, regs.bsrr());
        assert_eq!(read_bsrr(regs.bsrr()), expected_bsrr);

        bus.set_states_reg(
            [PinState::High, PinState::Low, PinState::High, PinState::Low],
            regs.bsrr(),
        );
        assert_eq!(
            read_bsrr(regs.bsrr()),
            (1 << 3) | (1 << 6) | (1 << (5 + 16)) | (1 << (7 + 16))
        );

        bus.set_optional_reg(
            [Some(PinState::High), None, Some(PinState::Low), None],
            regs.bsrr(),
        );
        assert_eq!(read_bsrr(regs.bsrr()), (1 << 3) | (1 << (6 + 16)));

        bus.set_optional_reg([None, None, None, None], regs.bsrr());
        assert_eq!(read_bsrr(regs.bsrr()), 0);
    }

    #[test]
    fn test_pins_accessors_and_release() {
        let mut group = OutputGroup::new((
            PB3::<Output<PushPull>>::mock(),
            PB5::<Output<OpenDrain>>::mock(),
        ));

        let (_pb3_ref, _pb5_ref): &(PB3<Output<PushPull>>, PB5<Output<OpenDrain>>) = group.pins();
        let (_pb3_mut, _pb5_mut): &mut (PB3<Output<PushPull>>, PB5<Output<OpenDrain>>) =
            group.pins_mut();
        let (_pb3, _pb5): (PB3<Output<PushPull>>, PB5<Output<OpenDrain>>) = group.release();
    }

    #[cfg(feature = "stm32g0b1")]
    #[test]
    #[allow(unsafe_code)]
    fn test_gpioe_output_group() {
        use crate::gpio::gpioe::{PE0, PE8, PE15};

        let regs =
            unsafe { MaybeUninit::<crate::pac::gpiob::RegisterBlock>::zeroed().assume_init() };
        let mut group = OutputGroup::new((
            PE0::<Output<PushPull>>::mock(),
            PE8::<Output<OpenDrain>>::mock(),
            PE15::<Output<PushPull>>::mock(),
        ));

        assert_eq!(group.pin_count(), 3);
        group.set_bits_reg(0b101, regs.bsrr());
        assert_eq!(
            read_bsrr(regs.bsrr()),
            (1 << 0) | (1 << 15) | (1 << (8 + 16))
        );
    }
}
