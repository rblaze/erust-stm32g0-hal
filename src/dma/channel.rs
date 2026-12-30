use core::hint::black_box;
use core::marker::PhantomData;
use core::sync::atomic::{Ordering, compiler_fence};

use crate::pac::{DMA1, DMAMUX};
use crate::rcc::{Rcc, ResetEnable};

#[cfg(feature = "stm32g0b1")]
use crate::pac::DMA2;

use super::buffer::{Word, WordSize};
use super::{Config, Error, Event, Priority, Request};

/// Maximum number of `DMAMUX` request multiplexer channels on the selected MCU.
#[cfg(feature = "stm32g071")]
const MAX_DMAMUX_CHANNELS: usize = 7;

/// Maximum number of `DMAMUX` request multiplexer channels on the selected MCU
/// (`0..=6` routed to `DMA1` Ch1..Ch7, `7..=11` routed to `DMA2` Ch1..Ch5).
#[cfg(feature = "stm32g0b1")]
const MAX_DMAMUX_CHANNELS: usize = 12;

/// Data direction for peripheral `DMA` channel configuration (`DMA_CCRx.DIR`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    PeripheralToMemory,
    MemoryToPeripheral,
}

/// Low-level `DMA` channel transfer parameters shared by `Transfer`, `CircularTransfer`,
/// and multi-channel peripheral drivers (such as full-duplex `SPI`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RawTransfer {
    pub request: Request,
    pub direction: Direction,
    pub peripheral_addr: u32,
    pub memory_addr: u32,
    pub count: u16,
    pub word_size: WordSize,
    pub peripheral_inc: bool,
    pub memory_inc: bool,
    pub circular: bool,
    pub config: Config,
}

/// Extension trait that splits `DMAMUX` into controller-scoped routing tokens.
pub trait DmaMuxExt {
    /// Splits `DMAMUX` into independent tokens for `DMA1` (and `DMA2` on `stm32g0b1`).
    fn split(self) -> DmaMuxParts;
}

/// Token granting exclusive ownership of `DMAMUX` channels `0..=6` (`DMA1` Ch1..Ch7).
#[derive(Debug)]
pub struct DmaMux1 {
    _priv: (),
}

/// Token granting exclusive ownership of `DMAMUX` channels `7..=11` (`DMA2` Ch1..Ch5).
#[cfg(feature = "stm32g0b1")]
#[derive(Debug)]
pub struct DmaMux2 {
    _priv: (),
}

/// Controller-scoped routing tokens returned by [`DmaMuxExt::split`].
#[derive(Debug)]
pub struct DmaMuxParts {
    pub dma1: DmaMux1,
    #[cfg(feature = "stm32g0b1")]
    pub dma2: DmaMux2,
}

impl DmaMuxExt for DMAMUX {
    fn split(self) -> DmaMuxParts {
        DmaMuxParts {
            dma1: DmaMux1 { _priv: () },
            #[cfg(feature = "stm32g0b1")]
            dma2: DmaMux2 { _priv: () },
        }
    }
}

/// Extension trait that enables a `DMA` controller and splits it into independent channels.
pub trait DmaExt {
    /// Corresponding `DMAMUX` token proving exclusive ownership of this controller's mux slots.
    type Mux;
    /// Struct containing the controller's individual [`Channel`] handles.
    type Channels;

    /// Enables the `DMA` controller clock, halts and resets each of its channels and `DMAMUX`
    /// slots in software, and returns independent channel handles.
    ///
    /// Performs per-channel software reset instead of pulsing `RCC_AHBRSTR.DMAxRST` because
    /// hardware resets the shared `DMAMUX` block on either reset bit (RM0444 §5.4.10).
    fn split(self, mux: Self::Mux, rcc: &mut Rcc) -> Self::Channels;
}

/// Independent handle to channel `N` (1-indexed) of `DMA` controller `DMA`.
#[derive(Debug)]
pub struct Channel<DMA, const N: u8> {
    _dma: PhantomData<DMA>,
}

/// Channels owned by `DMA1` (`Ch1..=Ch7`, routed through `DMAMUX` `0..=6`).
#[derive(Debug)]
pub struct Dma1Channels {
    pub ch1: Channel<DMA1, 1>,
    pub ch2: Channel<DMA1, 2>,
    pub ch3: Channel<DMA1, 3>,
    pub ch4: Channel<DMA1, 4>,
    pub ch5: Channel<DMA1, 5>,
    pub ch6: Channel<DMA1, 6>,
    pub ch7: Channel<DMA1, 7>,
}

/// Channels owned by `DMA2` (`Ch1..=Ch5`, routed through `DMAMUX` `7..=11`).
#[cfg(feature = "stm32g0b1")]
#[derive(Debug)]
pub struct Dma2Channels {
    pub ch1: Channel<DMA2, 1>,
    pub ch2: Channel<DMA2, 2>,
    pub ch3: Channel<DMA2, 3>,
    pub ch4: Channel<DMA2, 4>,
    pub ch5: Channel<DMA2, 5>,
}

fn set_dmamux_request_reg(
    dmamux: &crate::pac::dmamux::RegisterBlock,
    mux_channel: u8,
    request: Request,
) {
    debug_assert!(usize::from(mux_channel) < MAX_DMAMUX_CHANNELS);
    dmamux
        .ccr(usize::from(mux_channel))
        .write(|w| w.dmareq_id().variant(request.into()));
}

/// Writes `DMAMUX_CxCR` for channel `mux_channel` (`0..=6` on G071, `0..=11` on G0B1).
#[allow(unsafe_code)]
fn set_dmamux_request(mux_channel: u8, request: Request) {
    // SAFETY: The caller owns the unique `Channel` bound to `mux_channel` (`DMAMUX_CxCR`),
    // so no concurrent write to this channel's `CCR` register can occur.
    let dmamux = unsafe { &*DMAMUX::ptr() };
    set_dmamux_request_reg(dmamux, mux_channel, request);
}

/// Coherent single-read snapshot of a channel's `DMA_ISR` status flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ChannelFlags {
    pub htif: bool,
    pub tcif: bool,
    pub teif: bool,
}

pub(crate) mod sealed {
    use super::{ChannelFlags, Config, Event, RawTransfer};

    pub trait DmaChannel {
        /// Configures `DMAMUX` and channel registers, then enables the channel.
        ///
        /// # Safety
        ///
        /// `transfer.peripheral_addr` and `transfer.memory_addr` must remain valid, properly
        /// aligned for `transfer.word_size`, and free of aliasing violations until the channel
        /// finishes or [`Self::disable_and_clear`] returns.
        #[allow(unsafe_code)]
        unsafe fn configure_and_enable(&mut self, transfer: &RawTransfer);

        /// Switches an already-routed channel (`DMAMUX` and `DMA_CPARx` preserved) to a
        /// non-circular transfer of `count` items (`count >= 1`) starting at `memory_addr`.
        ///
        /// Disables `EN` (waiting for `EN == 0`), clears `DMA_ISR` flags, updates `DMA_CMARx`,
        /// `DMA_CNDTRx`, and `DMA_CCRx` (`CIRC = 0`, preserving `DIR`, `PSIZE`/`MSIZE`,
        /// `PINC`/`MINC`), issues a `SeqCst` compiler fence, and re-enables `EN = 1` in
        /// separate `DMA_CCRx` writes (RM0444 §10.4.5).
        ///
        /// # Safety
        ///
        /// Peripheral `DMA` request generation must already be disabled so no master-port beat
        /// is active while `EN` clears, and `memory_addr` must remain valid, aligned, and
        /// alias-free for `count` items until completion or [`Self::disable_and_clear`].
        #[allow(unsafe_code)]
        unsafe fn reconfigure_oneshot(&mut self, memory_addr: u32, count: u16, config: Config);

        /// Disables the channel, waits for `EN == 0`, clears interrupts and flags, unroutes
        /// `DMAMUX`, and issues a `SeqCst` compiler fence.
        fn disable_and_clear(&mut self);

        /// Reports whether the channel is currently enabled (`DMA_CCRx.EN == 1`).
        fn is_enabled(&self) -> bool;

        /// Returns the remaining transfer item count (`DMA_CNDTRx`).
        fn remaining(&self) -> u16;

        /// Captures `HTIF`, `TCIF`, and `TEIF` for this channel in a single `DMA_ISR` read.
        fn flags(&self) -> ChannelFlags;

        fn clear_transfer_complete(&mut self);
        fn clear_half_transfer(&mut self);
        fn clear_transfer_error(&mut self);

        fn is_pending(&self, event: Event) -> bool {
            let flags = self.flags();
            match event {
                Event::HalfTransfer => flags.htif,
                Event::TransferComplete => flags.tcif,
                Event::TransferError => flags.teif,
            }
        }

        fn unpend(&mut self, event: Event) {
            match event {
                Event::HalfTransfer => self.clear_half_transfer(),
                Event::TransferComplete => self.clear_transfer_complete(),
                Event::TransferError => self.clear_transfer_error(),
            }
        }

        #[cfg(test)]
        fn sim_set_state(&mut self, _remaining: u16, _htif: bool, _tcif: bool) {}
    }
}

/// Marker trait for valid, independently owned `DMA` channels.
pub trait DmaChannel: sealed::DmaChannel {}

/// Validates `memcpy` slice lengths and returns the 16-bit `CNDTR` count (`0` means no-op).
pub(crate) fn validate_memcpy_len(src_len: usize, dst_len: usize) -> Result<u16, Error> {
    if src_len != dst_len {
        return Err(Error::LengthMismatch);
    }
    u16::try_from(src_len).map_err(|_| Error::InvalidLength)
}

/// Validates `memset` slice length and returns the 16-bit `CNDTR` count (`0` means no-op).
pub(crate) fn validate_memset_len(dst_len: usize) -> Result<u16, Error> {
    u16::try_from(dst_len).map_err(|_| Error::InvalidLength)
}

/// Converts a pointer to a 32-bit `DMA` bus address.
///
/// Lossless on 32-bit Cortex-M0+ targets; truncates on 64-bit host test runners where
/// mock channels inspect metadata without executing hardware bus transactions.
pub(crate) fn dma_addr<T>(ptr: *const T) -> u32 {
    ptr as usize as u32
}

macro_rules! impl_dma_controller {
    (
        $DMA:ident,
        $MUX:ty,
        $CHANNELS:ident,
        mux_offset: $mux_offset:expr,
        channels: [$(($field:ident, $num:literal)),+ $(,)?]
    ) => {
        const _: () = {
            /// RAII guard that halts and clears a channel if a blocking transfer exits early.
            struct BlockingGuard {
                ch_idx: u8,
                mux_ch: u8,
            }

            impl Drop for BlockingGuard {
                fn drop(&mut self) {
                    disable_and_clear_ch(self.ch_idx, self.mux_ch);
                }
            }

            #[allow(unsafe_code)]
            unsafe fn configure_and_enable_ch(ch_idx: u8, mux_ch: u8, transfer: &RawTransfer) {
                // SAFETY: Caller owns channel `ch_idx` exclusively; `IFCR` is write-1-to-clear
                // so clearing this channel's flags cannot race with other channels.
                let rb = unsafe { &*$DMA::ptr() };
                let ch = rb.ch(usize::from(ch_idx));

                debug_assert!(ch.cr().read().en().is_disabled());
                rb.ifcr().write(|w| w.cgif(ch_idx).clear());
                set_dmamux_request(mux_ch, transfer.request);

                // SAFETY: `peripheral_addr`, `memory_addr`, and `count` are validated by
                // the caller's safety contract before enabling the channel.
                ch.par()
                    .write(|w| unsafe { w.pa().bits(transfer.peripheral_addr) });
                ch.mar()
                    .write(|w| unsafe { w.ma().bits(transfer.memory_addr) });
                ch.ndtr().write(|w| w.ndt().set(transfer.count));

                ch.cr().write(|w| {
                    let w = match transfer.direction {
                        Direction::PeripheralToMemory => w.dir().from_peripheral(),
                        Direction::MemoryToPeripheral => w.dir().from_memory(),
                    };
                    let w = match transfer.word_size {
                        WordSize::Bits8 => w.psize().bits8().msize().bits8(),
                        WordSize::Bits16 => w.psize().bits16().msize().bits16(),
                        WordSize::Bits32 => w.psize().bits32().msize().bits32(),
                    };
                    let w = match transfer.config.priority {
                        Priority::Low => w.pl().low(),
                        Priority::Medium => w.pl().medium(),
                        Priority::High => w.pl().high(),
                        Priority::VeryHigh => w.pl().very_high(),
                    };
                    let w = if transfer.peripheral_inc {
                        w.pinc().enabled()
                    } else {
                        w.pinc().disabled()
                    };
                    let w = if transfer.memory_inc {
                        w.minc().enabled()
                    } else {
                        w.minc().disabled()
                    };
                    let w = if transfer.circular {
                        w.circ().enabled()
                    } else {
                        w.circ().disabled()
                    };
                    let w = if transfer.config.transfer_complete_interrupt {
                        w.tcie().enabled()
                    } else {
                        w.tcie().disabled()
                    };
                    let w = if transfer.config.half_transfer_interrupt {
                        w.htie().enabled()
                    } else {
                        w.htie().disabled()
                    };
                    let w = if transfer.config.transfer_error_interrupt {
                        w.teie().enabled()
                    } else {
                        w.teie().disabled()
                    };
                    w.mem2mem().disabled().en().disabled()
                });

                // Publish prior CPU writes to RAM before hardware starts reading.
                compiler_fence(Ordering::SeqCst);
                ch.cr().modify(|_, w| w.en().enabled());
            }

            #[allow(unsafe_code)]
            unsafe fn reconfigure_oneshot_ch(
                ch_idx: u8,
                memory_addr: u32,
                count: u16,
                config: Config,
            ) {
                debug_assert!(count >= 1);
                // SAFETY: Caller owns channel `ch_idx` exclusively and stopped peripheral DMA requests.
                let rb = unsafe { &*$DMA::ptr() };
                let ch = rb.ch(usize::from(ch_idx));

                // RM0444 §10.4.5: disable, reconfigure, and re-enable via separate CCR writes.
                loop {
                    ch.cr().modify(|_, w| w.en().disabled());
                    if ch.cr().read().en().is_disabled() {
                        break;
                    }
                }
                rb.ifcr().write(|w| w.cgif(ch_idx).clear());

                ch.mar().write(|w| unsafe { w.ma().bits(memory_addr) });
                ch.ndtr().write(|w| w.ndt().set(count));
                ch.cr().modify(|_, w| {
                    let w = match config.priority {
                        Priority::Low => w.pl().low(),
                        Priority::Medium => w.pl().medium(),
                        Priority::High => w.pl().high(),
                        Priority::VeryHigh => w.pl().very_high(),
                    };
                    let w = if config.transfer_complete_interrupt {
                        w.tcie().enabled()
                    } else {
                        w.tcie().disabled()
                    };
                    let w = if config.half_transfer_interrupt {
                        w.htie().enabled()
                    } else {
                        w.htie().disabled()
                    };
                    let w = if config.transfer_error_interrupt {
                        w.teie().enabled()
                    } else {
                        w.teie().disabled()
                    };
                    w.circ().disabled().mem2mem().disabled().en().disabled()
                });

                compiler_fence(Ordering::SeqCst);
                ch.cr().modify(|_, w| w.en().enabled());
            }

            #[allow(unsafe_code)]
            fn disable_and_clear_ch(ch_idx: u8, mux_ch: u8) {
                // SAFETY: Caller owns channel `ch_idx` exclusively.
                let rb = unsafe { &*$DMA::ptr() };
                let ch = rb.ch(usize::from(ch_idx));

                loop {
                    ch.cr().modify(|_, w| w.en().disabled());
                    if ch.cr().read().en().is_disabled() {
                        break;
                    }
                }
                ch.cr().reset();
                rb.ifcr().write(|w| w.cgif(ch_idx).clear());
                set_dmamux_request(mux_ch, Request::MemToMem);
                // Ensure all completed DMA writes to RAM are visible to subsequent CPU reads.
                compiler_fence(Ordering::SeqCst);
            }

            #[allow(unsafe_code)]
            fn blocking_m2m_ch(
                ch_idx: u8,
                mux_ch: u8,
                word_size: WordSize,
                src_addr: u32,
                dst_addr: u32,
                count: u16,
                src_inc: bool,
            ) -> Result<(), Error> {
                // Ensure the channel is halted and cleared on any exit path.
                let guard = BlockingGuard { ch_idx, mux_ch };

                // SAFETY: Caller owns channel `ch_idx` exclusively; `src_addr` and `dst_addr`
                // point to live borrowed buffers that remain valid until `guard` drops.
                let rb = unsafe { &*$DMA::ptr() };
                let ch = rb.ch(usize::from(ch_idx));

                rb.ifcr().write(|w| w.cgif(ch_idx).clear());
                set_dmamux_request(mux_ch, Request::MemToMem);

                // RM0444 §10.6.3: with DIR = 0 in MEM2MEM mode, CPAR is source and CMAR is destination.
                ch.par().write(|w| unsafe { w.pa().bits(src_addr) });
                ch.mar().write(|w| unsafe { w.ma().bits(dst_addr) });
                ch.ndtr().write(|w| w.ndt().set(count));

                ch.cr().write(|w| {
                    let w = match word_size {
                        WordSize::Bits8 => w.psize().bits8().msize().bits8(),
                        WordSize::Bits16 => w.psize().bits16().msize().bits16(),
                        WordSize::Bits32 => w.psize().bits32().msize().bits32(),
                    };
                    let w = if src_inc {
                        w.pinc().enabled()
                    } else {
                        w.pinc().disabled()
                    };
                    w.mem2mem()
                        .enabled()
                        .dir()
                        .from_peripheral()
                        .circ()
                        .disabled()
                        .minc()
                        .enabled()
                        .pl()
                        .low()
                        .tcie()
                        .disabled()
                        .htie()
                        .disabled()
                        .teie()
                        .disabled()
                        .en()
                        .disabled()
                });

                compiler_fence(Ordering::SeqCst);
                ch.cr().modify(|_, w| w.en().enabled());

                let result = loop {
                    let isr = rb.isr().read();
                    if isr.teif(ch_idx).is_error() {
                        break Err(Error::Transfer);
                    }
                    if isr.tcif(ch_idx).is_complete() {
                        break Ok(());
                    }
                };

                drop(guard);
                result
            }

            impl DmaExt for $DMA {
                type Mux = $MUX;
                type Channels = $CHANNELS;

                fn split(self, _mux: Self::Mux, rcc: &mut Rcc) -> Self::Channels {
                    // Enabling DMA1 or DMA2 clocks DMAMUX automatically (RM0444 §5.4.14).
                    Self::enable(rcc);

                    $(
                        let mut $field = Channel::<$DMA, $num> { _dma: PhantomData };
                        sealed::DmaChannel::disable_and_clear(&mut $field);
                        // Zero data registers left behind by a prior bootloader or reset state.
                        #[allow(unsafe_code)]
                        {
                            // SAFETY: `$field` owns channel `$num` exclusively inside `split`.
                            let rb = unsafe { &*$DMA::ptr() };
                            let ch = rb.ch(($num - 1) as usize);
                            ch.ndtr().reset();
                            ch.par().reset();
                            ch.mar().reset();
                        }
                    )+

                    $CHANNELS { $($field),+ }
                }
            }

            $(
                impl sealed::DmaChannel for Channel<$DMA, $num> {
                    #[inline]
                    #[allow(unsafe_code)]
                    unsafe fn configure_and_enable(&mut self, transfer: &RawTransfer) {
                        const CH_IDX: u8 = $num - 1;
                        const MUX_CH: u8 = $mux_offset + CH_IDX;
                        // SAFETY: Delegated to caller's safety contract; `self` uniquely owns `CH_IDX`.
                        unsafe { configure_and_enable_ch(CH_IDX, MUX_CH, transfer) };
                    }

                    #[inline]
                    #[allow(unsafe_code)]
                    unsafe fn reconfigure_oneshot(
                        &mut self,
                        memory_addr: u32,
                        count: u16,
                        config: Config,
                    ) {
                        const CH_IDX: u8 = $num - 1;
                        // SAFETY: Delegated to caller's safety contract; `self` uniquely owns `CH_IDX`.
                        unsafe { reconfigure_oneshot_ch(CH_IDX, memory_addr, count, config) };
                    }

                    #[inline]
                    fn disable_and_clear(&mut self) {
                        const CH_IDX: u8 = $num - 1;
                        const MUX_CH: u8 = $mux_offset + CH_IDX;
                        disable_and_clear_ch(CH_IDX, MUX_CH);
                    }

                    #[inline]
                    #[allow(unsafe_code)]
                    fn is_enabled(&self) -> bool {
                        const CH_IDX: u8 = $num - 1;
                        // SAFETY: This `Channel` owns channel `$num` exclusively.
                        let rb = unsafe { &*$DMA::ptr() };
                        rb.ch(usize::from(CH_IDX)).cr().read().en().is_enabled()
                    }

                    #[inline]
                    #[allow(unsafe_code)]
                    fn remaining(&self) -> u16 {
                        const CH_IDX: u8 = $num - 1;
                        // SAFETY: This `Channel` owns channel `$num` exclusively.
                        let rb = unsafe { &*$DMA::ptr() };
                        rb.ch(usize::from(CH_IDX)).ndtr().read().ndt().bits()
                    }

                    #[inline]
                    #[allow(unsafe_code)]
                    fn flags(&self) -> ChannelFlags {
                        const CH_IDX: u8 = $num - 1;
                        // SAFETY: `ISR` is read-only; reading all channel `$num` flags once is atomic.
                        let rb = unsafe { &*$DMA::ptr() };
                        let isr = rb.isr().read();
                        ChannelFlags {
                            htif: isr.htif(CH_IDX).is_half(),
                            tcif: isr.tcif(CH_IDX).is_complete(),
                            teif: isr.teif(CH_IDX).is_error(),
                        }
                    }

                    #[inline]
                    #[allow(unsafe_code)]
                    fn clear_transfer_complete(&mut self) {
                        // SAFETY: `IFCR` is write-1-to-clear; writing channel `$num`'s bit is atomic.
                        let rb = unsafe { &*$DMA::ptr() };
                        rb.ifcr().write(|w| w.ctcif($num - 1).clear());
                    }

                    #[inline]
                    #[allow(unsafe_code)]
                    fn clear_half_transfer(&mut self) {
                        // SAFETY: `IFCR` is write-1-to-clear; writing channel `$num`'s bit is atomic.
                        let rb = unsafe { &*$DMA::ptr() };
                        rb.ifcr().write(|w| w.chtif($num - 1).clear());
                    }

                    #[inline]
                    #[allow(unsafe_code)]
                    fn clear_transfer_error(&mut self) {
                        // SAFETY: `IFCR` is write-1-to-clear; writing channel `$num`'s bit is atomic.
                        let rb = unsafe { &*$DMA::ptr() };
                        rb.ifcr().write(|w| w.cteif($num - 1).clear());
                    }
                }

                impl DmaChannel for Channel<$DMA, $num> {}

                impl Channel<$DMA, $num> {
                    /// Copies `src` into `dst` using blocking memory-to-memory `DMA`.
                    ///
                    /// Empty slices succeed as a no-op. Returns [`Error::LengthMismatch`] if slice
                    /// lengths differ, [`Error::InvalidLength`] if the length exceeds `65535`, or
                    /// [`Error::Transfer`] on a bus error.
                    #[inline]
                    pub fn memcpy<W: Word>(&mut self, src: &[W], dst: &mut [W]) -> Result<(), Error> {
                        const CH_IDX: u8 = $num - 1;
                        const MUX_CH: u8 = $mux_offset + CH_IDX;
                        let count = validate_memcpy_len(src.len(), dst.len())?;
                        if count == 0 {
                            return Ok(());
                        }
                        blocking_m2m_ch(
                            CH_IDX,
                            MUX_CH,
                            W::SIZE,
                            dma_addr(src.as_ptr()),
                            dma_addr(dst.as_mut_ptr()),
                            count,
                            true,
                        )
                    }

                    /// Fills `dst` with `value` using blocking fixed-source memory-to-memory `DMA`.
                    ///
                    /// An empty slice succeeds as a no-op. Returns [`Error::InvalidLength`] if
                    /// `dst.len() > 65535` or [`Error::Transfer`] on a bus error.
                    #[inline]
                    pub fn memset<W: Word>(&mut self, value: W, dst: &mut [W]) -> Result<(), Error> {
                        const CH_IDX: u8 = $num - 1;
                        const MUX_CH: u8 = $mux_offset + CH_IDX;
                        let count = validate_memset_len(dst.len())?;
                        if count == 0 {
                            return Ok(());
                        }
                        let fill = value;
                        let result = blocking_m2m_ch(
                            CH_IDX,
                            MUX_CH,
                            W::SIZE,
                            dma_addr(&raw const fill),
                            dma_addr(dst.as_mut_ptr()),
                            count,
                            false,
                        );
                        // Keep `fill` alive on the stack until after DMA stops.
                        let _ = black_box(&fill);
                        result
                    }

                    /// Reports whether `event` is currently pending for this channel in `DMA_ISR`.
                    #[inline]
                    #[must_use]
                    pub fn is_pending(&self, event: Event) -> bool {
                        sealed::DmaChannel::is_pending(self, event)
                    }

                    /// Clears a pending `event` flag for this channel in `DMA_IFCR`.
                    #[inline]
                    pub fn unpend(&mut self, event: Event) {
                        sealed::DmaChannel::unpend(self, event);
                    }
                }
            )+
        };
    };
}

impl_dma_controller!(
    DMA1,
    DmaMux1,
    Dma1Channels,
    mux_offset: 0,
    channels: [
        (ch1, 1),
        (ch2, 2),
        (ch3, 3),
        (ch4, 4),
        (ch5, 5),
        (ch6, 6),
        (ch7, 7),
    ]
);

#[cfg(feature = "stm32g0b1")]
impl_dma_controller!(
    DMA2,
    DmaMux2,
    Dma2Channels,
    mux_offset: 7,
    channels: [
        (ch1, 1),
        (ch2, 2),
        (ch3, 3),
        (ch4, 4),
        (ch5, 5),
    ]
);

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn test_validate_memcpy_len() {
        assert_eq!(validate_memcpy_len(0, 0), Ok(0));
        assert_eq!(validate_memcpy_len(1, 1), Ok(1));
        assert_eq!(validate_memcpy_len(65_535, 65_535), Ok(65_535));
        assert_eq!(validate_memcpy_len(4, 5), Err(Error::LengthMismatch));
        assert_eq!(
            validate_memcpy_len(65_536, 65_536),
            Err(Error::InvalidLength)
        );
    }

    #[test]
    fn test_validate_memset_len() {
        assert_eq!(validate_memset_len(0), Ok(0));
        assert_eq!(validate_memset_len(65_535), Ok(65_535));
        assert_eq!(validate_memset_len(65_536), Err(Error::InvalidLength));
    }

    #[test]
    fn test_dmamux_ccr_stride_and_request_writes() {
        assert_eq!(DMAMUX::ptr() as usize, 0x4002_0800);

        // Verify PAC `ccr(i)` stride and typed `DMAREQ_ID` writes on a stack-allocated block
        // rather than dereferencing unmapped MMIO memory on the host.
        let storage = core::mem::MaybeUninit::<crate::pac::dmamux::RegisterBlock>::zeroed();
        #[allow(unsafe_code)]
        // SAFETY: `RegisterBlock` consists solely of `Reg<...>` (`UnsafeCell<u32>`) fields
        // and padding bytes, for which an all-zero bit pattern is valid.
        let rb = unsafe { storage.assume_init_ref() };
        let base = core::ptr::from_ref(rb) as usize;
        for i in 0..MAX_DMAMUX_CHANNELS {
            let reg_addr = rb.ccr(i).as_ptr() as usize;
            assert_eq!(reg_addr, base + i * 4);

            set_dmamux_request_reg(rb, i as u8, Request::Spi1Tx);
            assert_eq!(rb.ccr(i).read().bits(), Request::Spi1Tx as u32);

            set_dmamux_request_reg(rb, i as u8, Request::MemToMem);
            assert_eq!(rb.ccr(i).read().bits(), Request::MemToMem as u32);
        }

        #[cfg(feature = "stm32g0b1")]
        {
            set_dmamux_request_reg(rb, 11, Request::Usart6Tx);
            assert_eq!(rb.ccr(11).read().bits(), 77);
        }
    }
}
