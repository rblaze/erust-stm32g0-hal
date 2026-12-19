use core::marker::PhantomData;
use core::ops::Range;
use core::ptr::NonNull;
use core::sync::atomic::{Ordering, compiler_fence};

use super::buffer::{Half, HalfBuf, ReadBuffer, Word, WriteBuffer};
use super::channel::{ChannelFlags, Direction, DmaChannel, RawTransfer, dma_addr};
use super::{Config, Error, Event};

/// Type tag for `Memory -> Peripheral` (`TX`) transfers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tx;

/// Type tag for `Peripheral -> Memory` (`RX`) transfers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rx;

pub(crate) mod sealed {
    use super::super::Request;
    use super::super::buffer::Word;

    pub trait TxTarget<W: Word> {
        const REQUEST: Request;

        fn peripheral_address(&self) -> u32;
        fn enable_tx_dma(&mut self);
        fn disable_tx_dma(&mut self);

        /// Flushes any already-granted single `AHB -> APB` `DMA` write across the peripheral's
        /// bus bridge after [`Self::disable_tx_dma`] before reading `DMA_CNDTRx` or clearing
        /// `DMA_CCRx.EN` (RM0444 §2.1, §10.4.3, §10.4.5).
        fn quiesce_tx_dma(&self) {}

        /// Waits until any data already queued in the peripheral FIFO or shift register
        /// finishes transmitting on the wire (for example, `SPI_SR.BSY == 0`).
        fn wait_tx_idle(&self) {}
    }

    pub trait RxTarget<W: Word> {
        const REQUEST: Request;

        fn peripheral_address(&self) -> u32;
        fn enable_rx_dma(&mut self);
        fn disable_rx_dma(&mut self);
    }

    pub trait TransferTarget<DIR, W: Word> {
        fn disable_dma(&mut self);
        fn wait_idle(&self);
    }
}

/// Marker trait for peripherals that accept `Memory -> Peripheral` `DMA` transfers of `W`.
pub trait TxTarget<W: Word>: sealed::TxTarget<W> {}

/// Marker trait for peripherals that produce `Peripheral -> Memory` `DMA` transfers of `W`.
pub trait RxTarget<W: Word>: sealed::RxTarget<W> {}

/// Sealed direction-aware peripheral target bound used by [`Transfer`] and [`CircularTransfer`].
pub trait TransferTarget<DIR, W: Word>: sealed::TransferTarget<DIR, W> {}

impl<W: Word, T: TxTarget<W>> sealed::TransferTarget<Tx, W> for T {
    fn disable_dma(&mut self) {
        self.disable_tx_dma();
    }

    fn wait_idle(&self) {
        self.wait_tx_idle();
    }
}

impl<W: Word, T: TxTarget<W>> TransferTarget<Tx, W> for T {}

impl<W: Word, T: RxTarget<W>> sealed::TransferTarget<Rx, W> for T {
    fn disable_dma(&mut self) {
        self.disable_rx_dma();
    }

    fn wait_idle(&self) {}
}

impl<W: Word, T: RxTarget<W>> TransferTarget<Rx, W> for T {}

/// Validates a non-empty one-shot transfer length for `DMA_CNDTRx` (`1..=65535`).
pub(crate) fn validate_transfer_len(len: usize) -> Result<u16, Error> {
    if len == 0 {
        return Err(Error::InvalidLength);
    }
    u16::try_from(len).map_err(|_| Error::InvalidLength)
}

/// Validates `range` against `buf_len` and returns `(offset, count)` for `DMA_CNDTRx`.
pub(crate) fn validate_transfer_range(
    buf_len: usize,
    range: Range<usize>,
) -> Result<(usize, u16), Error> {
    if range.start > range.end || range.end > buf_len {
        return Err(Error::OutOfBounds);
    }
    let count = validate_transfer_len(range.end - range.start)?;
    Ok((range.start, count))
}

/// Compile-time validation for a circular half-buffer length (`1..=32767`, so `2 * N <= 65534`).
const fn assert_valid_circular_half_len(half_len: usize) {
    assert!(
        half_len >= 1 && half_len <= (u16::MAX as usize) / 2,
        "circular DMA half-buffer length must be in 1..=32767"
    );
}

struct TransferInner<CH, TARGET, BUF> {
    ch: CH,
    target: TARGET,
    buf: BUF,
}

/// Non-blocking one-shot `DMA` transfer between a peripheral and a `'static` memory buffer.
///
/// Dropping this handle stops the peripheral's `DMA` request and disables the `DMA` channel
/// so hardware never accesses memory after teardown.
#[must_use = "dropping a Transfer aborts the active DMA transfer"]
pub struct Transfer<CH: DmaChannel, TARGET: TransferTarget<DIR, W>, BUF, W: Word, DIR> {
    inner: Option<TransferInner<CH, TARGET, BUF>>,
    _marker: PhantomData<(W, DIR)>,
}

/// Resources returned when a one-shot [`Transfer`] completes cleanly.
pub type TransferParts<CH, TARGET, BUF> = (CH, TARGET, BUF);

/// Result of completing a one-shot [`Transfer`], returning owned resources in either case.
pub type TransferResult<CH, TARGET, BUF> =
    Result<TransferParts<CH, TARGET, BUF>, TransferError<CH, TARGET, BUF>>;

/// Error returned when starting or completing a one-shot [`Transfer`], returning
/// the failure reason alongside all owned transfer resources.
///
/// Implements [`core::fmt::Debug`] without requiring `CH`, `TARGET`, or `BUF` to be `Debug`,
/// printing only `error` so `.unwrap()` never formats large buffers.
pub struct TransferError<CH, TARGET, BUF> {
    pub error: Error,
    pub channel: CH,
    pub target: TARGET,
    pub buf: BUF,
}

impl<CH, TARGET, BUF> TransferError<CH, TARGET, BUF> {
    /// Consumes this error and returns its `(error, channel, target, buf)` parts.
    #[must_use]
    pub fn into_parts(self) -> (Error, CH, TARGET, BUF) {
        (self.error, self.channel, self.target, self.buf)
    }
}

impl<CH, TARGET, BUF> core::fmt::Debug for TransferError<CH, TARGET, BUF> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("TransferError")
            .field("error", &self.error)
            .finish_non_exhaustive()
    }
}

impl<CH, TARGET, BUF> core::fmt::Display for TransferError<CH, TARGET, BUF> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Display::fmt(&self.error, f)
    }
}

impl<CH, TARGET, BUF> core::error::Error for TransferError<CH, TARGET, BUF> {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        Some(&self.error)
    }
}

/// Resources returned when a [`CircularTransfer`] stops cleanly.
pub type CircularParts<CH, TARGET, W, const N: usize> = (CH, TARGET, &'static mut [[W; N]; 2]);

/// Outcome of transitioning a circular `TX` transfer into a bounded one-shot tail transfer via
/// [`CircularTransfer::into_oneshot_tx`].
#[must_use = "dropping an active OneshotTail::Started aborts the remaining tail DMA transfer"]
pub enum OneshotTail<CH: DmaChannel, TARGET: TxTarget<W>, W: Word, const N: usize> {
    /// One-shot `DMA` is actively transmitting the remaining items of the tail half-buffer.
    Started(TxTransfer<CH, TARGET, &'static mut [[W; N]; 2], W>),
    /// All `tail_len` items were already prefetched by circular `DMA` before the handoff (or
    /// `tail_len == 0`); `DMA` is halted while peripheral-level enable state (such as `I2S`
    /// `I2SE = 1`) remains intact for caller teardown.
    AlreadyCompleted(CircularParts<CH, TARGET, W, N>),
}

impl<CH: DmaChannel, TARGET: TxTarget<W>, W: Word, const N: usize> core::fmt::Debug
    for OneshotTail<CH, TARGET, W, N>
{
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Started(xfer) => f.debug_tuple("Started").field(xfer).finish(),
            Self::AlreadyCompleted(_) => f.debug_struct("AlreadyCompleted").finish_non_exhaustive(),
        }
    }
}

/// Result returned by [`CircularTransfer::into_oneshot_tx`].
pub type OneshotTailResult<CH, TARGET, W, const N: usize> =
    Result<OneshotTail<CH, TARGET, W, N>, (CircularParts<CH, TARGET, W, N>, Error)>;

/// Alias for a `Memory -> Peripheral` one-shot [`Transfer`].
pub type TxTransfer<CH, TARGET, BUF, W> = Transfer<CH, TARGET, BUF, W, Tx>;

/// Alias for a `Peripheral -> Memory` one-shot [`Transfer`].
pub type RxTransfer<CH, TARGET, BUF, W> = Transfer<CH, TARGET, BUF, W, Rx>;

impl<CH: DmaChannel, TARGET: TransferTarget<DIR, W>, BUF, W: Word, DIR> core::fmt::Debug
    for Transfer<CH, TARGET, BUF, W, DIR>
{
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Transfer")
            .field("active", &self.inner.is_some())
            .finish_non_exhaustive()
    }
}

impl<CH: DmaChannel, TARGET: TransferTarget<DIR, W>, BUF, W: Word, DIR> Drop
    for Transfer<CH, TARGET, BUF, W, DIR>
{
    fn drop(&mut self) {
        if let Some(mut inner) = self.inner.take() {
            inner.target.disable_dma();
            inner.ch.disable_and_clear();
        }
    }
}

impl<CH: DmaChannel, TARGET: TxTarget<W>, BUF: ReadBuffer<W>, W: Word>
    Transfer<CH, TARGET, BUF, W, Tx>
{
    /// Starts a non-blocking `Memory -> Peripheral` transfer over the entire `buf`.
    ///
    /// Returns [`TransferError`] with [`Error::InvalidLength`] without modifying hardware if
    /// `buf`'s length is `0` or exceeds `65535`.
    pub fn start_tx(
        ch: CH,
        target: TARGET,
        buf: BUF,
        config: Config,
    ) -> Result<Self, TransferError<CH, TARGET, BUF>> {
        Self::start_tx_with(ch, target, buf, None, config)
    }

    /// Starts a non-blocking `Memory -> Peripheral` transfer over `range` within `buf`.
    ///
    /// Returns [`TransferError`] with [`Error::OutOfBounds`] if `range` exceeds `buf`'s length
    /// (or `range.start > range.end`), or [`Error::InvalidLength`] if `range.len()` is `0` or
    /// exceeds `65535`, without modifying hardware.
    pub fn start_tx_range(
        ch: CH,
        target: TARGET,
        buf: BUF,
        range: Range<usize>,
        config: Config,
    ) -> Result<Self, TransferError<CH, TARGET, BUF>> {
        Self::start_tx_with(ch, target, buf, Some(range), config)
    }

    #[allow(unsafe_code)]
    fn start_tx_with(
        mut ch: CH,
        mut target: TARGET,
        buf: BUF,
        range: Option<Range<usize>>,
        config: Config,
    ) -> Result<Self, TransferError<CH, TARGET, BUF>> {
        // SAFETY: `buf` is owned by the returned `Transfer` until DMA completes or stops.
        let (ptr, len) = unsafe { buf.read_buffer() };
        let range = range.unwrap_or(0..len);
        let (offset, count) = match validate_transfer_range(len, range) {
            Ok(ok) => ok,
            Err(error) => {
                return Err(TransferError {
                    error,
                    channel: ch,
                    target,
                    buf,
                });
            }
        };
        // SAFETY: `offset < offset + usize::from(count) <= len`, so advancing `ptr` by `offset`
        // elements stays within `buf`'s allocation and preserves alignment for `W`.
        let start_ptr = unsafe { ptr.add(offset) };

        let raw = RawTransfer {
            request: TARGET::REQUEST,
            direction: Direction::MemoryToPeripheral,
            peripheral_addr: target.peripheral_address(),
            memory_addr: dma_addr(start_ptr),
            count,
            word_size: W::SIZE,
            peripheral_inc: false,
            memory_inc: true,
            circular: false,
            config,
        };

        // Enable DMA before peripheral TXDMAEN so an immediate TXE request is not missed.
        // SAFETY: `start_ptr` is valid for `count` reads of `W` at a `'static` address and
        // `target` owns the peripheral register for the duration of the transfer.
        unsafe { ch.configure_and_enable(&raw) };
        target.enable_tx_dma();

        Ok(Self {
            inner: Some(TransferInner { ch, target, buf }),
            _marker: PhantomData,
        })
    }
}

impl<CH: DmaChannel, TARGET: RxTarget<W>, BUF: WriteBuffer<W>, W: Word>
    Transfer<CH, TARGET, BUF, W, Rx>
{
    /// Starts a non-blocking `Peripheral -> Memory` transfer over the entire `buf`.
    ///
    /// Returns [`TransferError`] with [`Error::InvalidLength`] without modifying hardware if
    /// `buf`'s length is `0` or exceeds `65535`.
    pub fn start_rx(
        ch: CH,
        target: TARGET,
        buf: BUF,
        config: Config,
    ) -> Result<Self, TransferError<CH, TARGET, BUF>> {
        Self::start_rx_with(ch, target, buf, None, config)
    }

    /// Starts a non-blocking `Peripheral -> Memory` transfer over `range` within `buf`.
    ///
    /// Returns [`TransferError`] with [`Error::OutOfBounds`] if `range` exceeds `buf`'s length
    /// (or `range.start > range.end`), or [`Error::InvalidLength`] if `range.len()` is `0` or
    /// exceeds `65535`, without modifying hardware.
    pub fn start_rx_range(
        ch: CH,
        target: TARGET,
        buf: BUF,
        range: Range<usize>,
        config: Config,
    ) -> Result<Self, TransferError<CH, TARGET, BUF>> {
        Self::start_rx_with(ch, target, buf, Some(range), config)
    }

    #[allow(unsafe_code)]
    fn start_rx_with(
        mut ch: CH,
        mut target: TARGET,
        mut buf: BUF,
        range: Option<Range<usize>>,
        config: Config,
    ) -> Result<Self, TransferError<CH, TARGET, BUF>> {
        // SAFETY: `buf` is owned by the returned `Transfer` until DMA completes or stops.
        let (ptr, len) = unsafe { buf.write_buffer() };
        let range = range.unwrap_or(0..len);
        let (offset, count) = match validate_transfer_range(len, range) {
            Ok(ok) => ok,
            Err(error) => {
                return Err(TransferError {
                    error,
                    channel: ch,
                    target,
                    buf,
                });
            }
        };
        // SAFETY: `offset < offset + usize::from(count) <= len`, so advancing `ptr` by `offset`
        // elements stays within `buf`'s allocation and preserves alignment for `W`.
        let start_ptr = unsafe { ptr.add(offset) };

        let raw = RawTransfer {
            request: TARGET::REQUEST,
            direction: Direction::PeripheralToMemory,
            peripheral_addr: target.peripheral_address(),
            memory_addr: dma_addr(start_ptr),
            count,
            word_size: W::SIZE,
            peripheral_inc: false,
            memory_inc: true,
            circular: false,
            config,
        };

        // SAFETY: `start_ptr` is uniquely owned and valid for `count` writes of `W` at a
        // `'static` address while `Transfer` owns `buf`.
        unsafe { ch.configure_and_enable(&raw) };
        target.enable_rx_dma();

        Ok(Self {
            inner: Some(TransferInner { ch, target, buf }),
            _marker: PhantomData,
        })
    }
}

impl<CH: DmaChannel, TARGET: TransferTarget<DIR, W>, BUF, W: Word, DIR>
    Transfer<CH, TARGET, BUF, W, DIR>
{
    fn inner(&self) -> &TransferInner<CH, TARGET, BUF> {
        self.inner.as_ref().expect("transfer already consumed")
    }

    fn inner_mut(&mut self) -> &mut TransferInner<CH, TARGET, BUF> {
        self.inner.as_mut().expect("transfer already consumed")
    }

    /// Reports whether the transfer completed cleanly (`TCIF` set or `DMA_CNDTRx == 0`,
    /// without a bus error), even if an ISR already cleared `TCIF`.
    #[must_use]
    pub fn is_complete(&self) -> bool {
        let ch = &self.inner().ch;
        // Read `remaining` before `flags`/`is_enabled` so a late transfer error on the final
        // item is always observed as an error rather than a clean completion.
        let remaining = ch.remaining();
        let flags = ch.flags();
        let enabled = ch.is_enabled();
        if flags.teif || !enabled {
            return false;
        }
        flags.tcif || remaining == 0
    }

    /// Reports whether the transfer terminated with a bus error (`TEIF` set or hardware
    /// cleared `DMA_CCRx.EN`), even if an ISR already cleared `TEIF`.
    #[must_use]
    pub fn has_error(&self) -> bool {
        let ch = &self.inner().ch;
        ch.flags().teif || !ch.is_enabled()
    }

    /// Returns the remaining number of `W` items left to transfer (`DMA_CNDTRx`).
    #[must_use]
    pub fn remaining(&self) -> u16 {
        self.inner().ch.remaining()
    }

    /// Reports whether `event` is currently pending for this channel in `DMA_ISR`.
    #[must_use]
    pub fn is_pending(&self, event: Event) -> bool {
        self.inner().ch.is_pending(event)
    }

    /// Clears a pending `event` flag for this channel in `DMA_IFCR`.
    pub fn unpend(&mut self, event: Event) {
        self.inner_mut().ch.unpend(event);
    }

    /// Attempts to finish the transfer without blocking.
    ///
    /// Returns `Err(self)` while the transfer is still running. Once hardware finishes or
    /// faults (even if an ISR already cleared `TCIF`/`TEIF` via [`Self::unpend`]), disables
    /// `DMA`, waits for peripheral `TX` idle on clean completion, and returns the owned
    /// resources.
    pub fn try_wait(mut self) -> Result<TransferResult<CH, TARGET, BUF>, Self> {
        let ch = &self.inner().ch;
        // Read `remaining` before `flags`/`is_enabled` so a late transfer error on the final
        // item is always observed as an error rather than a clean completion.
        let remaining = ch.remaining();
        let flags = ch.flags();
        let enabled = ch.is_enabled();
        if flags.teif || !enabled {
            let mut inner = self.inner.take().expect("transfer already consumed");
            inner.target.disable_dma();
            inner.ch.disable_and_clear();
            return Ok(Err(TransferError {
                error: Error::Transfer,
                channel: inner.ch,
                target: inner.target,
                buf: inner.buf,
            }));
        }
        if flags.tcif || remaining == 0 {
            let mut inner = self.inner.take().expect("transfer already consumed");
            inner.target.disable_dma();
            inner.ch.disable_and_clear();
            inner.target.wait_idle();
            return Ok(Ok((inner.ch, inner.target, inner.buf)));
        }
        Err(self)
    }

    /// Waits for transfer completion (or bus error), disables `DMA`, waits for peripheral
    /// `TX` idle when applicable, and returns all owned resources.
    ///
    /// Safe to call after an ISR cleared `TCIF`/`TEIF` via [`Self::unpend`], because
    /// completion also observes `DMA_CNDTRx == 0` and error status also observes
    /// `DMA_CCRx.EN == 0` (RM0444 §10.4.7, §10.6.4).
    ///
    /// Do not move an in-flight transfer with `TCIE`/`TEIE` and its NVIC IRQ enabled out of
    /// reach of its ISR before completion: STM32G0 forbids clearing `DMA_CCRx` interrupt
    /// enable bits while `EN = 1` (RM0444 §10.6.3), so an unserviced level-triggered IRQ will
    /// preempt thread mode continuously.
    pub fn wait(mut self) -> TransferResult<CH, TARGET, BUF> {
        loop {
            match self.try_wait() {
                Ok(result) => return result,
                Err(pending) => self = pending,
            }
        }
    }

    /// Aborts the transfer immediately and returns the owned resources plus the approximate
    /// remaining item count (`DMA_CNDTRx`) captured after the channel stopped.
    ///
    /// Per RM0444 §10.4.5, `DMA_CNDTRx` after an abort may not exactly reflect the remaining
    /// data transfers against the aborted buffer (for example, off by an in-flight item).
    pub fn stop(mut self) -> (CH, TARGET, BUF, u16) {
        let mut inner = self.inner.take().expect("transfer already consumed");
        inner.target.disable_dma();
        inner.ch.disable_and_clear();
        let remaining = inner.ch.remaining();
        (inner.ch, inner.target, inner.buf, remaining)
    }

    #[cfg(test)]
    pub(crate) fn complete_sim_tx_for_test(&mut self) {
        self.inner_mut().ch.sim_set_state(0, false, true);
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum TakeOutcome {
    Pending,
    Ready(Half),
    Overrun {
        clear_htif: bool,
        clear_tcif: bool,
    },
    TransferError {
        clear_htif: bool,
        clear_tcif: bool,
        clear_teif: bool,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ReturnOutcome {
    Ok,
    Overrun,
    TransferError {
        clear_htif: bool,
        clear_tcif: bool,
        clear_teif: bool,
    },
}

/// Pure lease, overrun, and fault state machine for [`CircularTransfer`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct CircularState {
    leased: Option<Half>,
    lapped_while_leased: bool,
    faulted: bool,
}

impl CircularState {
    pub(crate) const fn new() -> Self {
        Self {
            leased: None,
            lapped_while_leased: false,
            faulted: false,
        }
    }

    pub(crate) const fn leased(&self) -> Option<Half> {
        self.leased
    }

    pub(crate) const fn is_faulted(&self) -> bool {
        self.faulted
    }

    pub(crate) const fn was_lapped_while_leased(&self) -> bool {
        self.lapped_while_leased
    }

    /// Evaluates `DMA_ISR` flags and `DMA_CCRx.EN` on [`CircularTransfer::take_half`].
    ///
    /// Returns [`TakeOutcome::Pending`] when neither `HTIF` nor `TCIF` is set, even if a
    /// half is currently leased, so shared NVIC handlers can poll safely without false overruns.
    /// Once a transfer error occurs (`TEIF` or hardware-cleared `EN == 0`), the fault is sticky
    /// and clears any latched flags so NVIC does not spin and no half is leased from a stopped
    /// channel.
    pub(crate) fn on_take(&mut self, flags: ChannelFlags, enabled: bool) -> TakeOutcome {
        if self.faulted || flags.teif || !enabled {
            self.faulted = true;
            return TakeOutcome::TransferError {
                clear_htif: flags.htif,
                clear_tcif: flags.tcif,
                clear_teif: flags.teif,
            };
        }
        if !flags.htif && !flags.tcif {
            return TakeOutcome::Pending;
        }

        if self.leased.is_some() {
            // Another half finished before the caller returned the leased half. Clear the
            // latched flag(s) to prevent an NVIC interrupt storm and remember the lap for
            // `return_half`.
            self.lapped_while_leased = true;
            return TakeOutcome::Overrun {
                clear_htif: flags.htif,
                clear_tcif: flags.tcif,
            };
        }

        if flags.htif && flags.tcif {
            return TakeOutcome::Overrun {
                clear_htif: true,
                clear_tcif: true,
            };
        }

        let half = if flags.htif {
            Half::First
        } else {
            Half::Second
        };
        self.leased = Some(half);
        self.lapped_while_leased = false;
        TakeOutcome::Ready(half)
    }

    /// Evaluates `DMA_ISR` flags and `DMA_CCRx.EN` when the caller returns `half` via
    /// [`CircularTransfer::return_half`].
    ///
    /// Leaves a newly set opposite-half flag intact on overrun so the next `take_half()`
    /// immediately resynchronizes with hardware.
    pub(crate) fn on_return(
        &mut self,
        half: Half,
        flags: ChannelFlags,
        enabled: bool,
    ) -> ReturnOutcome {
        debug_assert_eq!(self.leased, Some(half));
        self.leased = None;
        let was_lapped = core::mem::replace(&mut self.lapped_while_leased, false);

        if self.faulted || flags.teif || !enabled {
            self.faulted = true;
            return ReturnOutcome::TransferError {
                clear_htif: flags.htif,
                clear_tcif: flags.tcif,
                clear_teif: flags.teif,
            };
        }

        if was_lapped || flags.htif || flags.tcif {
            return ReturnOutcome::Overrun;
        }

        ReturnOutcome::Ok
    }
}

struct CircularInner<CH, TARGET, W: Word, const N: usize> {
    ch: CH,
    target: TARGET,
    // Store as `NonNull` rather than `&'static mut [[W; N]; 2]` so calling `&mut self`
    // methods on `CircularTransfer` while a `HalfBuf` is leased never asserts unique
    // `&mut` aliasing over the checked-out half.
    buf: NonNull<[[W; N]; 2]>,
    state: CircularState,
}

/// Continuous circular ping-pong `DMA` transfer over a `'static` double-buffer `[[W; N]; 2]`.
///
/// Use [`Self::take_half`] and [`Self::return_half`] to hand the inactive half to either
/// the CPU or a second `DMA` channel asynchronously, or [`Self::poll_half`] for simple
/// CPU-side servicing. Dropping this handle stops the peripheral and `DMA` channel without
/// creating references to the backing buffer.
#[must_use = "dropping a CircularTransfer aborts the active DMA transfer"]
pub struct CircularTransfer<
    CH: DmaChannel,
    TARGET: TransferTarget<DIR, W>,
    W: Word,
    const N: usize,
    DIR,
> {
    inner: Option<CircularInner<CH, TARGET, W, N>>,
    _marker: PhantomData<DIR>,
}

/// Alias for a `Memory -> Peripheral` [`CircularTransfer`] (for example, `I2S` TX).
pub type CircularTx<CH, TARGET, W, const N: usize> = CircularTransfer<CH, TARGET, W, N, Tx>;

/// Alias for a `Peripheral -> Memory` [`CircularTransfer`] (for example, `I2S` RX or `ADC`).
pub type CircularRx<CH, TARGET, W, const N: usize> = CircularTransfer<CH, TARGET, W, N, Rx>;

#[allow(unsafe_code)]
// SAFETY: `CircularTransfer` owns `CH`, `TARGET`, and the `'static` `[[W; N]; 2]` backing
// buffer exclusively (modulo any separately owned `HalfBuf` lease); `W: Word` is `Copy + 'static`.
unsafe impl<
    CH: DmaChannel + Send,
    TARGET: TransferTarget<DIR, W> + Send,
    W: Word,
    const N: usize,
    DIR,
> Send for CircularTransfer<CH, TARGET, W, N, DIR>
{
}

impl<CH: DmaChannel, TARGET: TransferTarget<DIR, W>, W: Word, const N: usize, DIR> core::fmt::Debug
    for CircularTransfer<CH, TARGET, W, N, DIR>
{
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("CircularTransfer")
            .field("active", &self.inner.is_some())
            .field(
                "leased",
                &self.inner.as_ref().and_then(|i| i.state.leased()),
            )
            .finish_non_exhaustive()
    }
}

impl<CH: DmaChannel, TARGET: TransferTarget<DIR, W>, W: Word, const N: usize, DIR> Drop
    for CircularTransfer<CH, TARGET, W, N, DIR>
{
    fn drop(&mut self) {
        if let Some(mut inner) = self.inner.take() {
            inner.target.disable_dma();
            inner.ch.disable_and_clear();
        }
    }
}

fn half_ptr<W: Word, const N: usize>(buf: NonNull<[[W; N]; 2]>, half: Half) -> NonNull<[W; N]> {
    let base = buf.cast::<[W; N]>();
    match half {
        Half::First => base,
        #[allow(unsafe_code)]
        // SAFETY: `buf` points to `[[W; N]; 2]`, so advancing by 1 `[W; N]` stays within
        // the same allocation and yields `&mut buf[1]`.
        Half::Second => unsafe { base.add(1) },
    }
}

impl<CH: DmaChannel, TARGET: TxTarget<W>, W: Word, const N: usize>
    CircularTransfer<CH, TARGET, W, N, Tx>
{
    /// Starts a continuous `Memory -> Peripheral` circular transfer over `buf`.
    ///
    /// Pre-fill both halves (`buf[0]` and `buf[1]`) before calling this method so valid
    /// samples play immediately. Fails at compile time if `N == 0` or `N > 32767`.
    #[allow(unsafe_code)]
    pub fn start_tx(
        mut ch: CH,
        mut target: TARGET,
        buf: &'static mut [[W; N]; 2],
        config: Config,
    ) -> Self {
        const { assert_valid_circular_half_len(N) };
        let total_count = const { (2 * N) as u16 };
        let buf_ptr = NonNull::from(buf);

        let raw = RawTransfer {
            request: TARGET::REQUEST,
            direction: Direction::MemoryToPeripheral,
            peripheral_addr: target.peripheral_address(),
            memory_addr: dma_addr(buf_ptr.as_ptr().cast::<W>()),
            count: total_count,
            word_size: W::SIZE,
            peripheral_inc: false,
            memory_inc: true,
            circular: true,
            config,
        };

        // SAFETY: `buf_ptr` points to `'static` storage of `2 * N` contiguous `W` elements
        // exclusively owned by `CircularTransfer` until stopped.
        unsafe { ch.configure_and_enable(&raw) };
        target.enable_tx_dma();

        Self {
            inner: Some(CircularInner {
                ch,
                target,
                buf: buf_ptr,
                state: CircularState::new(),
            }),
            _marker: PhantomData,
        }
    }

    /// Transitions this active circular `TX` transfer into a bounded one-shot `TX` transfer
    /// over the first `tail_len` (`0..=N`) items of the opposite half-buffer (`tail_half`).
    ///
    /// Executes the peripheral-to-`DMA` handoff inside [`critical_section::with`], accounting
    /// for any items of `tail_half` already prefetched by circular `DMA` since `finished_half`
    /// completed so playback continues without sample duplication or skipping:
    /// - If `already < tail_len`, reconfigures the channel in one-shot mode for the remaining
    ///   `tail_len - already` items without touching `DMAMUX` or `DMA_CPARx` and returns
    ///   [`OneshotTail::Started`].
    /// - If `already >= tail_len` (including `tail_len == 0`), halts `DMA` and returns
    ///   [`OneshotTail::AlreadyCompleted`].
    ///
    /// In both `Ok` cases, peripheral-level enable state (such as `I2S` `I2SE = 1`) is left
    /// intact by [`TxTarget::disable_tx_dma`], so the caller must disable the peripheral once
    /// the tail completes (or immediately on [`OneshotTail::AlreadyCompleted`]).
    ///
    /// # Timing Budget
    ///
    /// The critical-section handoff must complete within one item period of the peripheral
    /// (`1 / (2 * f_S * halfwords_per_slot)` for stereo `I2S`, e.g. `10.4 µs` at `48 kHz`
    /// 16-bit down to `2.6 µs` at `96 kHz` 32-bit) to prevent shift-register underrun.
    /// Quiescing the APB bridge scales with `PCLK`, so high sample rates (`96 kHz` 32-bit)
    /// should keep `ApbPrescaler::Div1`.
    ///
    /// # Errors
    ///
    /// Halts `DMA` and returns `Err(((ch, target, buf), err))` with:
    /// - [`Error::OutOfBounds`] if `tail_len > N`,
    /// - [`Error::Transfer`] if a bus transfer error occurred (`TEIF` or `EN == 0`),
    /// - [`Error::Overrun`] if circular `DMA` already finished `tail_half` and wrapped back
    ///   into `finished_half`.
    ///
    /// # Panics
    ///
    /// Panics if `finished_half` does not match the active lease of this [`CircularTransfer`].
    #[allow(unsafe_code)]
    pub fn into_oneshot_tx(
        mut self,
        finished_half: HalfBuf<W, N>,
        tail_len: usize,
        config: Config,
    ) -> OneshotTailResult<CH, TARGET, W, N> {
        let expected_half = finished_half.half();
        {
            let inner = self.inner();
            assert!(
                inner.state.leased() == Some(expected_half)
                    && finished_half.ptr() == half_ptr(inner.buf, expected_half),
                "HalfBuf passed to into_oneshot_tx does not belong to this CircularTransfer"
            );
        }
        drop(finished_half);

        let mut inner = self.inner.take().expect("transfer already consumed");
        if tail_len > N {
            inner.target.disable_tx_dma();
            inner.ch.disable_and_clear();
            // SAFETY: `DMA` is disabled and the sole `HalfBuf` lease was dropped above.
            let buf = unsafe { &mut *inner.buf.as_ptr() };
            return Err(((inner.ch, inner.target, buf), Error::OutOfBounds));
        }

        let (tail_half, half_offset) = match expected_half {
            Half::First => (Half::Second, N),
            Half::Second => (Half::First, 0),
        };

        critical_section::with(|_| {
            // 1. Stop peripheral DMA request generation and flush any already-granted AHB->APB
            //    beat across the APB bridge (RM0444 §2.1, §10.4.3, §10.4.5) so DMA_CNDTRx
            //    post-decrements before we inspect it or clear CCR.EN.
            inner.target.disable_tx_dma();
            inner.target.quiesce_tx_dma();

            // 2. Stabilize CNDTR while EN == 1 so the post-decrement retires visibly before
            //    sampling flags and computing `already`.
            let mut ndtr = usize::from(inner.ch.remaining());
            loop {
                let next = usize::from(inner.ch.remaining());
                if next == ndtr {
                    break;
                }
                ndtr = next;
            }
            let flags = inner.ch.flags();
            let enabled = inner.ch.is_enabled();

            // 3. Check sticky or newly latched bus error before overrun/position checks.
            if inner.state.is_faulted() || flags.teif || !enabled {
                inner.ch.disable_and_clear();
                // SAFETY: `DMA` is disabled and no `HalfBuf` lease remains.
                let buf = unsafe { &mut *inner.buf.as_ptr() };
                return Err(((inner.ch, inner.target, buf), Error::Transfer));
            }

            // 4. Compute how many elements (`0..=N`) of `tail_half` were already prefetched,
            //    rejecting circular wrap-around past `tail_half` back into `finished_half`.
            let already = if inner.state.was_lapped_while_leased() {
                None
            } else {
                match (tail_half, flags.htif, flags.tcif) {
                    (Half::First, false, false) if ndtr > N && ndtr <= 2 * N => Some(2 * N - ndtr),
                    (Half::First, true, false) if ndtr == N => Some(N),
                    (Half::Second, false, false) if ndtr >= 1 && ndtr <= N => Some(N - ndtr),
                    (Half::Second, false, true) if ndtr == 2 * N => Some(N),
                    _ => None,
                }
            };
            let Some(already) = already else {
                inner.ch.disable_and_clear();
                // SAFETY: `DMA` is disabled and no `HalfBuf` lease remains.
                let buf = unsafe { &mut *inner.buf.as_ptr() };
                return Err(((inner.ch, inner.target, buf), Error::Overrun));
            };

            if already >= tail_len {
                inner.ch.disable_and_clear();
                // SAFETY: `DMA` is disabled and no `HalfBuf` lease remains.
                let buf = unsafe { &mut *inner.buf.as_ptr() };
                return Ok(OneshotTail::AlreadyCompleted((inner.ch, inner.target, buf)));
            }

            let rem_count = (tail_len - already) as u16;
            // SAFETY: Peripheral DMA requests are stopped (`TXDMAEN = 0`) and `CNDTR` settled,
            // so hardware is quiescent while reconstructing `buf` and deriving `next_addr` from
            // `buf.read_buffer()`, preserving pointer provenance into `TransferInner`.
            let buf: &'static mut [[W; N]; 2] = unsafe { &mut *inner.buf.as_ptr() };
            let (base_ptr, _total_len) = unsafe { buf.read_buffer() };
            let next_addr = dma_addr(unsafe { base_ptr.add(half_offset + already) });
            unsafe { inner.ch.reconfigure_oneshot(next_addr, rem_count, config) };
            inner.target.enable_tx_dma();

            Ok(OneshotTail::Started(Transfer {
                inner: Some(TransferInner {
                    ch: inner.ch,
                    target: inner.target,
                    buf,
                }),
                _marker: PhantomData,
            }))
        })
    }

    #[cfg(test)]
    #[allow(unsafe_code)]
    pub(crate) fn simulate_i2s_half_played(
        &mut self,
        half: Half,
        played: &mut [W],
        played_len: &mut usize,
    ) {
        let inner = self.inner_mut();
        // SAFETY: `half` is the half-buffer that hardware just finished reading before raising
        // `HTIF`/`TCIF`; no active `HalfBuf` lease exists over `half`.
        let src: &[W; N] = unsafe { half_ptr(inner.buf, half).as_ref() };
        played[*played_len..*played_len + N].copy_from_slice(src);
        *played_len += N;
        match half {
            Half::First => inner.ch.sim_set_state(N as u16, true, false),
            Half::Second => inner.ch.sim_set_state((2 * N) as u16, false, true),
        }
    }

    #[cfg(test)]
    pub(crate) fn set_sim_remaining(&mut self, remaining: u16) {
        let flags = self.inner().ch.flags();
        self.inner_mut()
            .ch
            .sim_set_state(remaining, flags.htif, flags.tcif);
    }
}

impl<CH: DmaChannel, TARGET: RxTarget<W>, W: Word, const N: usize>
    CircularTransfer<CH, TARGET, W, N, Rx>
{
    /// Starts a continuous `Peripheral -> Memory` circular transfer over `buf`.
    ///
    /// Fails at compile time if `N == 0` or `N > 32767`.
    #[allow(unsafe_code)]
    pub fn start_rx(
        mut ch: CH,
        mut target: TARGET,
        buf: &'static mut [[W; N]; 2],
        config: Config,
    ) -> Self {
        const { assert_valid_circular_half_len(N) };
        let total_count = const { (2 * N) as u16 };
        let buf_ptr = NonNull::from(buf);

        let raw = RawTransfer {
            request: TARGET::REQUEST,
            direction: Direction::PeripheralToMemory,
            peripheral_addr: target.peripheral_address(),
            memory_addr: dma_addr(buf_ptr.as_ptr().cast::<W>()),
            count: total_count,
            word_size: W::SIZE,
            peripheral_inc: false,
            memory_inc: true,
            circular: true,
            config,
        };

        // SAFETY: `buf_ptr` points to `'static` storage of `2 * N` contiguous `W` elements
        // exclusively owned by `CircularTransfer` until stopped.
        unsafe { ch.configure_and_enable(&raw) };
        target.enable_rx_dma();

        Self {
            inner: Some(CircularInner {
                ch,
                target,
                buf: buf_ptr,
                state: CircularState::new(),
            }),
            _marker: PhantomData,
        }
    }
}

impl<CH: DmaChannel, TARGET: TransferTarget<DIR, W>, W: Word, const N: usize, DIR>
    CircularTransfer<CH, TARGET, W, N, DIR>
{
    fn inner(&self) -> &CircularInner<CH, TARGET, W, N> {
        self.inner.as_ref().expect("transfer already consumed")
    }

    fn inner_mut(&mut self) -> &mut CircularInner<CH, TARGET, W, N> {
        self.inner.as_mut().expect("transfer already consumed")
    }

    /// Checks out the completed (inactive) half-buffer as an owned [`HalfBuf`].
    ///
    /// Returns `Ok(None)` when neither `HTIF` nor `TCIF` is set (safe in shared NVIC ISRs
    /// even while a half is currently checked out). Returns [`Error::Overrun`] if both flags
    /// latched or if a new half completed before the previous lease was returned, clearing
    /// the latched flag(s) so interrupt handlers do not spin. Returns [`Error::Transfer`]
    /// persistently once hardware halts on a bus error (`TEIF` or `EN == 0`).
    ///
    /// Every leased [`HalfBuf`] must be returned via [`Self::return_half`] or
    /// [`Self::stop_with`]; dropping it without returning permanently wedges this transfer.
    pub fn take_half(&mut self) -> Result<Option<HalfBuf<W, N>>, Error> {
        let inner = self.inner_mut();
        let flags = inner.ch.flags();
        let enabled = inner.ch.is_enabled();
        match inner.state.on_take(flags, enabled) {
            TakeOutcome::Pending => Ok(None),
            TakeOutcome::Ready(half) => {
                match half {
                    Half::First => inner.ch.clear_half_transfer(),
                    Half::Second => inner.ch.clear_transfer_complete(),
                }
                compiler_fence(Ordering::Acquire);
                Ok(Some(HalfBuf::new(half_ptr(inner.buf, half), half)))
            }
            TakeOutcome::Overrun {
                clear_htif,
                clear_tcif,
            } => {
                if clear_htif {
                    inner.ch.clear_half_transfer();
                }
                if clear_tcif {
                    inner.ch.clear_transfer_complete();
                }
                Err(Error::Overrun)
            }
            TakeOutcome::TransferError {
                clear_htif,
                clear_tcif,
                clear_teif,
            } => {
                if clear_htif {
                    inner.ch.clear_half_transfer();
                }
                if clear_tcif {
                    inner.ch.clear_transfer_complete();
                }
                if clear_teif {
                    inner.ch.clear_transfer_error();
                }
                Err(Error::Transfer)
            }
        }
    }

    /// Returns a checked-out [`HalfBuf`] after CPU processing or another `DMA` transfer finishes.
    ///
    /// Verifies that `half` belongs to this transfer and checks whether `DMA` already
    /// finished the opposite half while `half` was checked out ([`Error::Overrun`]) or
    /// faulted on a bus error ([`Error::Transfer`]).
    ///
    /// # Panics
    ///
    /// Panics if `half` does not match the active lease of this [`CircularTransfer`].
    pub fn return_half(&mut self, half: HalfBuf<W, N>) -> Result<(), Error> {
        let inner = self.inner_mut();
        let expected_half = half.half();
        assert!(
            inner.state.leased() == Some(expected_half)
                && half.ptr() == half_ptr(inner.buf, expected_half),
            "returned HalfBuf does not belong to this CircularTransfer"
        );

        // Publish all CPU writes to the half-buffer before releasing the lease.
        compiler_fence(Ordering::Release);
        drop(half);

        let flags = inner.ch.flags();
        let enabled = inner.ch.is_enabled();
        match inner.state.on_return(expected_half, flags, enabled) {
            ReturnOutcome::Ok => Ok(()),
            ReturnOutcome::Overrun => Err(Error::Overrun),
            ReturnOutcome::TransferError {
                clear_htif,
                clear_tcif,
                clear_teif,
            } => {
                if clear_htif {
                    inner.ch.clear_half_transfer();
                }
                if clear_tcif {
                    inner.ch.clear_transfer_complete();
                }
                if clear_teif {
                    inner.ch.clear_transfer_error();
                }
                Err(Error::Transfer)
            }
        }
    }

    /// Services a completed half-buffer synchronously on the CPU inside `f`.
    ///
    /// Built directly on [`Self::take_half`] and [`Self::return_half`], providing
    /// Acquire/Release compiler fences and overrun detection before and after `f`.
    /// If [`Self::return_half`] reports [`Error::Overrun`] or [`Error::Transfer`], the
    /// return value `R` of `f` is discarded; use [`Self::take_half`] and
    /// [`Self::return_half`] directly when you need to preserve `R` across an overrun.
    pub fn poll_half<R>(&mut self, f: impl FnOnce(&mut [W; N]) -> R) -> Result<Option<R>, Error> {
        let Some(mut half) = self.take_half()? else {
            return Ok(None);
        };
        let result = f(&mut half);
        self.return_half(half)?;
        Ok(Some(result))
    }

    /// Reports whether the circular `DMA` channel is still actively running.
    ///
    /// Returns `false` once a bus transfer error disables hardware (`DMA_CCRx.EN == 0`).
    #[must_use]
    pub fn is_running(&self) -> bool {
        let inner = self.inner();
        !inner.state.is_faulted() && inner.ch.is_enabled()
    }

    /// Reports whether a half-buffer is currently checked out via [`Self::take_half`].
    #[must_use]
    pub fn has_leased_half(&self) -> bool {
        self.inner().state.leased().is_some()
    }

    /// Returns the remaining item count (`DMA_CNDTRx`) in the current circular cycle (`1..=2*N`).
    #[must_use]
    pub fn remaining(&self) -> u16 {
        self.inner().ch.remaining()
    }

    /// Reports whether `event` is currently pending for this channel in `DMA_ISR`.
    #[must_use]
    pub fn is_pending(&self, event: Event) -> bool {
        self.inner().ch.is_pending(event)
    }

    /// Stops circular `DMA` and returns the owned resources if no [`HalfBuf`] is checked out.
    ///
    /// Returns `Err((self, Error::HalfStillLeased))` without stopping hardware if a lease is
    /// still outstanding; reclaim it with [`Self::return_half`] or use [`Self::stop_with`].
    #[allow(unsafe_code)]
    pub fn try_stop(mut self) -> Result<CircularParts<CH, TARGET, W, N>, (Self, Error)> {
        if self.inner().state.leased().is_some() {
            return Err((self, Error::HalfStillLeased));
        }

        let mut inner = self.inner.take().expect("transfer already consumed");
        inner.target.disable_dma();
        inner.ch.disable_and_clear();
        // SAFETY: `DMA` is disabled, `SeqCst` fence ran in `disable_and_clear`, and no
        // `HalfBuf` lease exists, so reconstructing `&'static mut [[W; N]; 2]` is unique.
        let buf = unsafe { &mut *inner.buf.as_ptr() };
        Ok((inner.ch, inner.target, buf))
    }

    /// Reclaims an in-hand [`HalfBuf`], stops circular `DMA`, and returns all owned resources.
    ///
    /// # Panics
    ///
    /// Panics if `half` does not match the active lease of this [`CircularTransfer`].
    #[allow(unsafe_code)]
    pub fn stop_with(mut self, half: HalfBuf<W, N>) -> CircularParts<CH, TARGET, W, N> {
        let inner = self.inner();
        let expected_half = half.half();
        assert!(
            inner.state.leased() == Some(expected_half)
                && half.ptr() == half_ptr(inner.buf, expected_half),
            "HalfBuf passed to stop_with does not belong to this CircularTransfer"
        );
        drop(half);

        let mut inner = self.inner.take().expect("transfer already consumed");
        inner.target.disable_dma();
        inner.ch.disable_and_clear();
        // SAFETY: `DMA` is disabled and the sole `HalfBuf` lease was just consumed and dropped.
        let buf = unsafe { &mut *inner.buf.as_ptr() };
        (inner.ch, inner.target, buf)
    }

    /// Stops circular `DMA` unconditionally without returning the backing buffer.
    ///
    /// Useful as an escape hatch when stopping hardware after a [`HalfBuf`] was leaked,
    /// preserving memory safety by never re-exposing the backing buffer.
    pub fn abort(mut self) -> (CH, TARGET) {
        let mut inner = self.inner.take().expect("transfer already consumed");
        inner.target.disable_dma();
        inner.ch.disable_and_clear();
        (inner.ch, inner.target)
    }
}

#[cfg(test)]
mod test {
    use core::cell::Cell;

    use super::*;
    use crate::dma::buffer::WordSize;
    use crate::dma::channel::sealed as channel_sealed;
    use crate::dma::{BytesBuf, Channel, Priority, Request};
    use crate::pac::DMA1;

    struct DummyTx;
    impl sealed::TxTarget<i16> for DummyTx {
        const REQUEST: Request = Request::Spi1Tx;
        fn peripheral_address(&self) -> u32 {
            0x4001_300C
        }
        fn enable_tx_dma(&mut self) {}
        fn disable_tx_dma(&mut self) {}
    }
    impl TxTarget<i16> for DummyTx {}

    struct DummyRx;
    impl sealed::RxTarget<u8> for DummyRx {
        const REQUEST: Request = Request::Spi1Rx;
        fn peripheral_address(&self) -> u32 {
            0x4001_300C
        }
        fn enable_rx_dma(&mut self) {}
        fn disable_rx_dma(&mut self) {}
    }
    impl RxTarget<u8> for DummyRx {}

    /// Host-side mock DMA channel recording hardware calls and simulating ISR flags.
    #[derive(Debug, Default)]
    struct MockChannel {
        enabled: bool,
        last_transfer: Option<RawTransfer>,
        reconfigure_count: usize,
        disable_count: usize,
        remaining: u16,
        in_flight_jitter: Cell<u16>,
        htif: bool,
        tcif: bool,
        teif: bool,
    }

    impl channel_sealed::DmaChannel for MockChannel {
        #[allow(unsafe_code)]
        unsafe fn configure_and_enable(&mut self, transfer: &RawTransfer) {
            assert!(!self.enabled, "channel must be disabled before re-enabling");
            self.last_transfer = Some(*transfer);
            self.remaining = transfer.count;
            self.enabled = true;
            self.htif = false;
            self.tcif = false;
            self.teif = false;
        }

        #[allow(unsafe_code)]
        unsafe fn reconfigure_oneshot(&mut self, memory_addr: u32, count: u16, config: Config) {
            assert!(count >= 1, "one-shot count must be non-zero");
            let prev = self
                .last_transfer
                .expect("reconfigure_oneshot requires prior configure_and_enable");
            self.last_transfer = Some(RawTransfer {
                memory_addr,
                count,
                circular: false,
                config,
                ..prev
            });
            self.remaining = count;
            self.enabled = true;
            self.htif = false;
            self.tcif = false;
            self.teif = false;
            self.reconfigure_count += 1;
        }

        fn disable_and_clear(&mut self) {
            self.enabled = false;
            self.htif = false;
            self.tcif = false;
            self.teif = false;
            self.disable_count += 1;
        }

        fn is_enabled(&self) -> bool {
            self.enabled
        }

        fn remaining(&self) -> u16 {
            self.remaining + self.in_flight_jitter.replace(0)
        }

        fn flags(&self) -> ChannelFlags {
            ChannelFlags {
                htif: self.htif,
                tcif: self.tcif,
                teif: self.teif,
            }
        }

        fn clear_transfer_complete(&mut self) {
            self.tcif = false;
        }

        fn clear_half_transfer(&mut self) {
            self.htif = false;
        }

        fn clear_transfer_error(&mut self) {
            self.teif = false;
        }
    }

    impl DmaChannel for MockChannel {}

    /// Host-side mock peripheral target recording DMA enable/disable/idle ordering.
    #[derive(Debug)]
    struct MockTarget<'a> {
        dma_enabled: &'a Cell<bool>,
        idle_waits: &'a Cell<usize>,
    }

    impl sealed::TxTarget<i16> for MockTarget<'_> {
        const REQUEST: Request = Request::Spi1Tx;
        fn peripheral_address(&self) -> u32 {
            0x4001_300C
        }
        fn enable_tx_dma(&mut self) {
            self.dma_enabled.set(true);
        }
        fn disable_tx_dma(&mut self) {
            self.dma_enabled.set(false);
        }
        fn wait_tx_idle(&self) {
            self.idle_waits.set(self.idle_waits.get() + 1);
        }
    }
    impl TxTarget<i16> for MockTarget<'_> {}

    impl sealed::RxTarget<u8> for MockTarget<'_> {
        const REQUEST: Request = Request::Spi2Rx;
        fn peripheral_address(&self) -> u32 {
            0x4000_380C
        }
        fn enable_rx_dma(&mut self) {
            self.dma_enabled.set(true);
        }
        fn disable_rx_dma(&mut self) {
            self.dma_enabled.set(false);
        }
    }
    impl RxTarget<u8> for MockTarget<'_> {}

    /// Non-`Debug` target to verify `TransferError` implements `Debug` unconditionally.
    struct NonDebugTx;
    impl sealed::TxTarget<i16> for NonDebugTx {
        const REQUEST: Request = Request::Spi1Tx;
        fn peripheral_address(&self) -> u32 {
            0x4001_300C
        }
        fn enable_tx_dma(&mut self) {}
        fn disable_tx_dma(&mut self) {}
    }
    impl TxTarget<i16> for NonDebugTx {}

    fn flags(htif: bool, tcif: bool, teif: bool) -> ChannelFlags {
        ChannelFlags { htif, tcif, teif }
    }

    #[test]
    fn test_validate_transfer_len_and_range() {
        assert_eq!(validate_transfer_len(0), Err(Error::InvalidLength));
        assert_eq!(validate_transfer_len(1), Ok(1));
        assert_eq!(validate_transfer_len(65_535), Ok(65_535));
        assert_eq!(validate_transfer_len(65_536), Err(Error::InvalidLength));

        assert_eq!(validate_transfer_range(8, 0..8), Ok((0, 8)));
        assert_eq!(validate_transfer_range(8, 4..7), Ok((4, 3)));
        assert_eq!(validate_transfer_range(8, 4..4), Err(Error::InvalidLength));
        assert_eq!(
            validate_transfer_range(8, Range { start: 5, end: 3 }),
            Err(Error::OutOfBounds)
        );
        assert_eq!(validate_transfer_range(8, 4..9), Err(Error::OutOfBounds));
        assert_eq!(
            validate_transfer_range(70_000, 0..65_536),
            Err(Error::InvalidLength)
        );
    }

    #[test]
    fn test_circular_state_ping_pong_cycle() {
        let mut state = CircularState::new();
        assert_eq!(state.leased(), None);

        // Idle poll before HTIF.
        assert_eq!(
            state.on_take(flags(false, false, false), true),
            TakeOutcome::Pending
        );
        assert_eq!(state.leased(), None);

        // Half 0 completes (HTIF) -> lease First.
        assert_eq!(
            state.on_take(flags(true, false, false), true),
            TakeOutcome::Ready(Half::First)
        );
        assert_eq!(state.leased(), Some(Half::First));

        // Shared NVIC ISR fires for another channel while First is leased and I2S flags are 0:
        // must return Pending, not Overrun.
        assert_eq!(
            state.on_take(flags(false, false, false), true),
            TakeOutcome::Pending
        );
        assert_eq!(state.leased(), Some(Half::First));

        // SPI RX finishes before TCIF -> clean return.
        assert_eq!(
            state.on_return(Half::First, flags(false, false, false), true),
            ReturnOutcome::Ok
        );
        assert_eq!(state.leased(), None);

        // Half 1 completes (TCIF) -> lease Second.
        assert_eq!(
            state.on_take(flags(false, true, false), true),
            TakeOutcome::Ready(Half::Second)
        );
        assert_eq!(state.leased(), Some(Half::Second));

        assert_eq!(
            state.on_return(Half::Second, flags(false, false, false), true),
            ReturnOutcome::Ok
        );
        assert_eq!(state.leased(), None);
    }

    #[test]
    fn test_circular_state_overrun_both_flags_latched() {
        let mut state = CircularState::new();
        assert_eq!(
            state.on_take(flags(true, true, false), true),
            TakeOutcome::Overrun {
                clear_htif: true,
                clear_tcif: true,
            }
        );
        assert_eq!(state.leased(), None);
    }

    #[test]
    fn test_circular_state_overrun_while_leased_reported_on_take_and_return() {
        let mut state = CircularState::new();
        assert_eq!(
            state.on_take(flags(true, false, false), true),
            TakeOutcome::Ready(Half::First)
        );

        // Opposite half finishes before First is returned: clears TCIF to stop ISR storm,
        // keeps First leased, and remembers the lap for return_half.
        assert_eq!(
            state.on_take(flags(false, true, false), true),
            TakeOutcome::Overrun {
                clear_htif: false,
                clear_tcif: true,
            }
        );
        assert_eq!(state.leased(), Some(Half::First));

        // Returning First after the ISR already cleared TCIF still surfaces Overrun and
        // releases the lease cleanly so the next half recovers.
        assert_eq!(
            state.on_return(Half::First, flags(false, false, false), true),
            ReturnOutcome::Overrun
        );
        assert_eq!(state.leased(), None);

        // Next half resumes cleanly.
        assert_eq!(
            state.on_take(flags(true, false, false), true),
            TakeOutcome::Ready(Half::First)
        );
    }

    #[test]
    fn test_circular_state_overrun_detected_on_late_return() {
        let mut state = CircularState::new();
        assert_eq!(
            state.on_take(flags(true, false, false), true),
            TakeOutcome::Ready(Half::First)
        );

        // TCIF fired during the work without an intervening take_half call.
        assert_eq!(
            state.on_return(Half::First, flags(false, true, false), true),
            ReturnOutcome::Overrun
        );
        assert_eq!(state.leased(), None);

        // Leaving TCIF set allows the immediate next take_half to resynchronize on Second.
        assert_eq!(
            state.on_take(flags(false, true, false), true),
            TakeOutcome::Ready(Half::Second)
        );
    }

    #[test]
    fn test_circular_state_transfer_error_is_sticky_and_clears_all_flags() {
        // Simultaneous HTIF + TEIF clears both flags and latches sticky faulted state.
        let mut state = CircularState::new();
        assert_eq!(
            state.on_take(flags(true, false, true), false),
            TakeOutcome::TransferError {
                clear_htif: true,
                clear_tcif: false,
                clear_teif: true,
            }
        );
        assert!(state.is_faulted());
        assert_eq!(state.leased(), None);

        // Subsequent polls remain sticky TransferError instead of returning Pending or leasing.
        assert_eq!(
            state.on_take(flags(false, false, false), false),
            TakeOutcome::TransferError {
                clear_htif: false,
                clear_tcif: false,
                clear_teif: false,
            }
        );

        // Fault occurring while a half is leased reports TransferError on take and on return.
        let mut state = CircularState::new();
        assert_eq!(
            state.on_take(flags(true, false, false), true),
            TakeOutcome::Ready(Half::First)
        );
        assert_eq!(
            state.on_take(flags(false, true, true), false),
            TakeOutcome::TransferError {
                clear_htif: false,
                clear_tcif: true,
                clear_teif: true,
            }
        );
        assert_eq!(state.leased(), Some(Half::First));
        assert_eq!(
            state.on_return(Half::First, flags(false, false, false), false),
            ReturnOutcome::TransferError {
                clear_htif: false,
                clear_tcif: false,
                clear_teif: false,
            }
        );
        assert_eq!(state.leased(), None);
    }

    #[test]
    fn test_one_shot_transfer_rejects_empty_and_debug_without_target_debug() {
        static EMPTY: [i16; 0] = [];
        let err = Transfer::start_tx(MockChannel::default(), NonDebugTx, &EMPTY, Config::new())
            .expect_err("empty slice must fail");
        assert_eq!(err.error, Error::InvalidLength);
        // `TransferError::Debug` must work even though `NonDebugTx` is not `Debug`.
        let _ = format_args!("{err:?}");
        let (error, ch, _target, _buf) = err.into_parts();
        assert_eq!(error, Error::InvalidLength);
        assert!(!ch.enabled);
    }

    #[test]
    fn test_one_shot_transfer_wait_try_wait_isr_cleared_flags_stop_and_drop() {
        static TX_BUF: [i16; 4] = [1, 2, 3, 4];
        let dma_enabled = Cell::new(false);
        let idle_waits = Cell::new(0);
        let target = MockTarget {
            dma_enabled: &dma_enabled,
            idle_waits: &idle_waits,
        };
        let cfg = Config::new()
            .priority(Priority::High)
            .transfer_complete_interrupt(true);

        let xfer =
            Transfer::start_tx(MockChannel::default(), target, &TX_BUF, cfg).expect("valid start");
        assert!(dma_enabled.get());
        let raw = xfer.inner().ch.last_transfer.unwrap();
        assert_eq!(raw.request, Request::Spi1Tx);
        assert_eq!(raw.direction, Direction::MemoryToPeripheral);
        assert_eq!(raw.count, 4);
        assert_eq!(raw.word_size, WordSize::Bits16);
        assert!(!raw.circular);
        assert_eq!(raw.config, cfg);

        // Still running: try_wait returns Err(self).
        assert!(!xfer.is_complete());
        assert!(!xfer.has_error());
        let mut xfer = xfer
            .try_wait()
            .expect_err("in-flight transfer must stay pending");

        // Simulate hardware completion followed by ISR clearing TCIF before wait() runs.
        xfer.inner_mut().ch.remaining = 0;
        xfer.inner_mut().ch.tcif = true;
        xfer.unpend(Event::TransferComplete);
        assert!(!xfer.is_pending(Event::TransferComplete));
        assert!(xfer.is_complete());
        assert!(!xfer.has_error());
        let (ch, target, _buf) = xfer.wait().expect("ISR-cleared completion must succeed");
        assert!(!ch.enabled);
        assert!(!dma_enabled.get());
        assert_eq!(idle_waits.get(), 1);

        // Simulate hardware transfer error (EN cleared by HW) + ISR clearing TEIF before try_wait().
        let mut xfer = Transfer::start_tx(ch, target, &TX_BUF, cfg).expect("valid restart");
        xfer.inner_mut().ch.enabled = false;
        xfer.inner_mut().ch.teif = true;
        xfer.unpend(Event::TransferError);
        assert!(!xfer.is_pending(Event::TransferError));
        assert!(xfer.has_error());
        assert!(!xfer.is_complete());
        let err = xfer
            .try_wait()
            .expect("faulted transfer must finish")
            .expect_err("faulted transfer must return Error::Transfer");
        let (error, ch, target, _buf) = err.into_parts();
        assert_eq!(error, Error::Transfer);
        assert!(!dma_enabled.get());
        // Bus error does not wait for peripheral TX idle.
        assert_eq!(idle_waits.get(), 1);

        // Simulate mid-flight stop().
        let mut xfer = Transfer::start_tx(ch, target, &TX_BUF, Config::new()).expect("valid start");
        xfer.inner_mut().ch.remaining = 2;
        let (ch, target, _buf, rem) = xfer.stop();
        assert_eq!(rem, 2);
        assert!(!ch.enabled);
        assert!(!dma_enabled.get());

        // Simulate Drop aborting an active transfer.
        {
            let _xfer =
                Transfer::start_tx(ch, target, &TX_BUF, Config::new()).expect("valid start");
            assert!(dma_enabled.get());
        }
        assert!(!dma_enabled.get());
    }

    #[test]
    fn test_one_shot_transfer_range_validation_and_offset() {
        static TX_BUF: [i16; 8] = [10, 20, 30, 40, 50, 60, 70, 80];
        let dma_enabled = Cell::new(false);
        let idle_waits = Cell::new(0);
        let target = MockTarget {
            dma_enabled: &dma_enabled,
            idle_waits: &idle_waits,
        };

        let err =
            Transfer::start_tx_range(MockChannel::default(), target, &TX_BUF, 5..9, Config::new())
                .expect_err("out-of-bounds range must fail");
        let (error, ch, target, _buf) = err.into_parts();
        assert_eq!(error, Error::OutOfBounds);

        let mut xfer = Transfer::start_tx_range(ch, target, &TX_BUF, 4..7, Config::new())
            .expect("valid range");
        let raw = xfer.inner().ch.last_transfer.unwrap();
        assert_eq!(raw.count, 3);
        assert_eq!(raw.memory_addr, dma_addr(&raw const TX_BUF[4]));

        xfer.inner_mut().ch.remaining = 0;
        let (_ch, _target, _buf) = xfer.wait().expect("range transfer done");
    }

    #[test]
    #[allow(unsafe_code)]
    fn test_circular_flash_to_i2s_full_audio_clip_and_eof_tail_pipeline() {
        static mut AUDIO_BUF: [[i16; 4]; 2] = [[0; 4]; 2];
        let buf_ptr = &raw mut AUDIO_BUF;
        // SAFETY: Exclusive to this single test function.
        let buf: &'static mut [[i16; 4]; 2] = unsafe { &mut *buf_ptr };

        let spi_enabled = Cell::new(false);
        let spi_idle = Cell::new(0);
        let spi_target = MockTarget {
            dma_enabled: &spi_enabled,
            idle_waits: &spi_idle,
        };
        let i2s_enabled = Cell::new(false);
        let i2s_idle = Cell::new(0);
        let i2s_target = MockTarget {
            dma_enabled: &i2s_enabled,
            idle_waits: &i2s_idle,
        };

        // Step 2: Initial full double-buffer read from SPI Flash into &'static mut [[i16; 4]; 2].
        let mut spi_rx = Transfer::start_rx(
            MockChannel::default(),
            spi_target,
            BytesBuf::new(buf),
            Config::new().transfer_complete_interrupt(true),
        )
        .expect("initial full-buffer SPI RX");
        assert_eq!(spi_rx.inner().ch.last_transfer.unwrap().count, 16);
        assert_eq!(
            spi_rx.inner().ch.last_transfer.unwrap().word_size,
            WordSize::Bits8
        );
        {
            let (ptr, len) = unsafe { spi_rx.inner_mut().buf.write_buffer() };
            assert_eq!(len, 16);
            let initial_bytes: [u8; 16] = [
                1, 0, 2, 0, 3, 0, 4, 0, // buf[0]
                5, 0, 6, 0, 7, 0, 8, 0, // buf[1]
            ];
            unsafe { core::ptr::copy_nonoverlapping(initial_bytes.as_ptr(), ptr, len) };
        }
        spi_rx.inner_mut().ch.remaining = 0;
        let (spi_ch, spi_target, bytes_buf) = spi_rx.wait().expect("initial fill done");
        let buf: &'static mut [[i16; 4]; 2] = bytes_buf.into_inner();
        assert_eq!(buf[0], [1, 2, 3, 4]);
        assert_eq!(buf[1], [5, 6, 7, 8]);

        // Step 3: Start circular I2S TX over the pre-filled double buffer.
        let i2s_cfg = Config::new()
            .priority(Priority::High)
            .half_transfer_interrupt(true)
            .transfer_complete_interrupt(true)
            .transfer_error_interrupt(true);
        let mut i2s_tx =
            CircularTransfer::start_tx(MockChannel::default(), i2s_target, buf, i2s_cfg);
        assert!(i2s_enabled.get());
        assert!(i2s_tx.is_running());

        // Step 4a: First half finishes (HTIF) -> refill Half::First with a full 8-byte SPI RX.
        i2s_tx.inner_mut().ch.htif = true;
        let half0 = i2s_tx.take_half().unwrap().expect("First half ready");
        assert_eq!(half0.half(), Half::First);
        assert!(i2s_tx.has_leased_half());

        // try_stop() must reject while a lease is outstanding and leave DMA running.
        let (mut i2s_tx, err) = i2s_tx.try_stop().expect_err("lease must block try_stop");
        assert_eq!(err, Error::HalfStillLeased);
        assert!(i2s_enabled.get());

        let mut spi_rx = Transfer::start_rx(
            spi_ch,
            spi_target,
            half0.into_bytes(),
            Config::new().transfer_complete_interrupt(true),
        )
        .expect("full-half SPI RX");
        {
            let (ptr, len) = unsafe { spi_rx.inner_mut().buf.write_buffer() };
            assert_eq!(len, 8);
            let pcm_bytes: [u8; 8] = [0x34, 0x12, 0x00, 0x80, 0xFF, 0x7F, 0xFE, 0xFF];
            unsafe { core::ptr::copy_nonoverlapping(pcm_bytes.as_ptr(), ptr, len) };
        }
        spi_rx.inner_mut().ch.tcif = true;
        let (spi_ch, spi_target, byte_buf) = spi_rx.wait().expect("full-half SPI RX done");
        i2s_tx.return_half(byte_buf.into_inner()).unwrap();
        assert!(!i2s_tx.has_leased_half());

        // Step 4b: Second half finishes (TCIF) -> EOF with only 2 samples (4 bytes) left!
        i2s_tx.inner_mut().ch.tcif = true;
        let half1 = i2s_tx.take_half().unwrap().expect("Second half ready");
        assert_eq!(half1.half(), Half::Second);

        let mut spi_rx = Transfer::start_rx_range(
            spi_ch,
            spi_target,
            half1.into_bytes(),
            0..4,
            Config::new().transfer_complete_interrupt(true),
        )
        .expect("partial EOF SPI RX");
        assert_eq!(spi_rx.inner().ch.last_transfer.unwrap().count, 4);
        {
            let (ptr, _len) = unsafe { spi_rx.inner_mut().buf.write_buffer() };
            let tail_bytes: [u8; 4] = [0x11, 0x00, 0x22, 0x00];
            unsafe { core::ptr::copy_nonoverlapping(tail_bytes.as_ptr(), ptr, 4) };
        }
        spi_rx.inner_mut().ch.remaining = 0;
        let (_spi_ch, _spi_target, byte_buf) = spi_rx.wait().expect("partial EOF SPI RX done");
        let half1 = byte_buf.into_inner();

        // Last full half (First) finishes (HTIF): stop circular transfer cleanly with half1 in hand.
        i2s_tx.inner_mut().ch.htif = true;
        assert!(i2s_tx.is_pending(Event::HalfTransfer));
        let (i2s_ch, i2s_target, buf) = i2s_tx.stop_with(half1);
        assert!(!i2s_ch.enabled);
        assert!(!i2s_enabled.get());
        assert_eq!(buf[0], [0x1234, i16::MIN, i16::MAX, -2]);
        assert_eq!(&buf[1][..2], &[0x0011, 0x0022]);

        // Send remaining 2 samples from Second half (offset 4..6) via one-shot TX and recover buf!
        let mut i2s_tail = Transfer::start_tx_range(
            i2s_ch,
            i2s_target,
            buf,
            4..6,
            Config::new().transfer_complete_interrupt(true),
        )
        .expect("one-shot tail TX");
        let raw = i2s_tail.inner().ch.last_transfer.unwrap();
        assert_eq!(raw.count, 2);
        assert_eq!(
            raw.memory_addr,
            dma_addr(unsafe { &raw const AUDIO_BUF[1][0] })
        );
        i2s_tail.inner_mut().ch.remaining = 0;
        let (i2s_ch, i2s_target, buf) = i2s_tail.wait().expect("tail TX complete");
        assert_eq!(i2s_idle.get(), 1);
        assert!(!i2s_ch.enabled);

        // Verify circular transfer also supports poll_half and sticky fault detection.
        let mut i2s_tx = CircularTransfer::start_tx(i2s_ch, i2s_target, buf, i2s_cfg);
        i2s_tx.inner_mut().ch.tcif = true;
        let wrote = i2s_tx
            .poll_half(|second| {
                *second = [10, 20, 30, 40];
                second.len()
            })
            .unwrap();
        assert_eq!(wrote, Some(4));

        // Simulate hardware bus error with simultaneous HTIF + TEIF.
        i2s_tx.inner_mut().ch.enabled = false;
        i2s_tx.inner_mut().ch.htif = true;
        i2s_tx.inner_mut().ch.teif = true;
        assert!(!i2s_tx.is_running());
        assert_eq!(i2s_tx.take_half().unwrap_err(), Error::Transfer);
        // Both HTIF and TEIF were cleared so NVIC will not storm, and fault remains sticky.
        assert!(!i2s_tx.is_pending(Event::HalfTransfer));
        assert!(!i2s_tx.is_pending(Event::TransferError));
        assert_eq!(i2s_tx.take_half().unwrap_err(), Error::Transfer);

        let (_ch, _target, buf) = i2s_tx.try_stop().expect("no lease outstanding");
        assert_eq!(buf[1], [10, 20, 30, 40]);
    }

    #[test]
    fn test_dma_types_are_send_for_isr_mutexes() {
        fn assert_send<T: Send>() {}

        assert_send::<Channel<DMA1, 1>>();
        assert_send::<HalfBuf<i16, 64>>();
        assert_send::<BytesBuf<HalfBuf<i16, 64>, i16>>();
        assert_send::<TxTransfer<Channel<DMA1, 1>, DummyTx, &'static [i16; 16], i16>>();
        assert_send::<RxTransfer<Channel<DMA1, 2>, DummyRx, BytesBuf<HalfBuf<i16, 64>, i16>, u8>>();
        assert_send::<CircularTx<Channel<DMA1, 1>, DummyTx, i16, 64>>();
        assert_send::<OneshotTail<Channel<DMA1, 1>, DummyTx, i16, 64>>();
    }

    #[test]
    #[allow(unsafe_code)]
    fn test_into_oneshot_tx_mid_frame_and_in_flight_cndtr_settling() {
        static mut BUF: [[i16; 8]; 2] = [[0; 8]; 2];
        let buf_ptr = &raw mut BUF;
        let buf: &'static mut [[i16; 8]; 2] = unsafe { &mut *buf_ptr };

        let dma_en = Cell::new(false);
        let idle = Cell::new(0);
        let target = MockTarget {
            dma_enabled: &dma_en,
            idle_waits: &idle,
        };

        let mut circ = CircularTransfer::start_tx(
            MockChannel::default(),
            target,
            buf,
            Config::new().half_transfer_interrupt(true),
        );

        // First half completes (HTIF); DMA enters Second half (`ndtr` counts down 8 -> 1).
        // Simulate an in-flight beat: first `remaining()` read returns 6, then settles to 5
        // (`already = 8 - 5 = 3`, odd mid-frame index!).
        circ.inner_mut().ch.htif = true;
        circ.inner_mut().ch.remaining = 5;
        circ.inner_mut().ch.in_flight_jitter.set(1);

        let finished = circ.take_half().unwrap().expect("First half ready");
        assert_eq!(finished.half(), Half::First);

        let tail_cfg = Config::new()
            .priority(Priority::VeryHigh)
            .transfer_complete_interrupt(true);
        let OneshotTail::Started(mut xfer) = circ
            .into_oneshot_tx(finished, 6, tail_cfg)
            .expect("into_oneshot_tx succeeds")
        else {
            panic!("expected Started");
        };

        // Must have reconfigured without calling `disable_and_clear` (DMAMUX/PAR preserved),
        // re-enabled TXDMAEN, and advanced MAR by `already = 3` items with `NDTR = 6 - 3 = 3`.
        assert!(dma_en.get());
        assert_eq!(xfer.inner().ch.reconfigure_count, 1);
        assert_eq!(xfer.inner().ch.disable_count, 0);
        let raw = xfer.inner().ch.last_transfer.unwrap();
        assert!(!raw.circular);
        assert_eq!(raw.count, 3);
        assert_eq!(raw.memory_addr, dma_addr(unsafe { &raw const BUF[1][3] }));
        assert_eq!(raw.config, tail_cfg);

        xfer.inner_mut().ch.tcif = true;
        let (_ch, _target, _buf) = xfer.wait().expect("tail finishes");
        assert!(!dma_en.get());
    }

    #[test]
    #[allow(unsafe_code)]
    fn test_into_oneshot_tx_zero_prefetched_already_completed_and_errors() {
        static mut BUF: [[i16; 4]; 2] = [[0; 4]; 2];
        let buf_ptr = &raw mut BUF;
        let mut buf: &'static mut [[i16; 4]; 2] = unsafe { &mut *buf_ptr };

        // 1. `already == 0` when `tail_half == Half::First` (`finished_half == Second`, `ndtr == 8`).
        let mut circ =
            CircularTransfer::start_tx(MockChannel::default(), NonDebugTx, buf, Config::default());
        circ.inner_mut().ch.tcif = true;
        circ.inner_mut().ch.remaining = 8;
        let second = circ.take_half().unwrap().expect("Second half");
        let tail = circ
            .into_oneshot_tx(second, 2, Config::default())
            .map_err(|(_, e)| e)
            .expect("already == 0");
        // Verify Debug works even when target (`NonDebugTx`) does not implement Debug.
        let _ = core::format_args!("{tail:?}");
        let OneshotTail::Started(mut xfer) = tail else {
            panic!("expected Started");
        };
        assert_eq!(xfer.inner().ch.last_transfer.unwrap().count, 2);
        assert_eq!(
            xfer.inner().ch.last_transfer.unwrap().memory_addr,
            dma_addr(unsafe { &raw const BUF[0][0] })
        );
        xfer.inner_mut().ch.tcif = true;
        let (ch, target, recovered) = xfer.wait().unwrap();
        buf = recovered;

        // 2. `already >= tail_len` (`already = 3 >= tail_len = 2`) -> `AlreadyCompleted`.
        let mut circ = CircularTransfer::start_tx(ch, target, buf, Config::default());
        circ.inner_mut().ch.htif = true;
        circ.inner_mut().ch.remaining = 1; // Second half: already = 4 - 1 = 3
        let first = circ.take_half().unwrap().expect("First half");
        let OneshotTail::AlreadyCompleted((ch, target, recovered)) = circ
            .into_oneshot_tx(first, 2, Config::default())
            .map_err(|(_, e)| e)
            .expect("already >= M")
        else {
            panic!("expected AlreadyCompleted");
        };
        assert!(!ch.enabled);
        buf = recovered;

        // 3. `tail_len == 0` with `already == 0` -> `AlreadyCompleted`.
        let mut circ = CircularTransfer::start_tx(ch, target, buf, Config::default());
        circ.inner_mut().ch.htif = true;
        circ.inner_mut().ch.remaining = 4; // Second half: already = 0
        let first = circ.take_half().unwrap().expect("First half");
        let OneshotTail::AlreadyCompleted((ch, target, recovered)) = circ
            .into_oneshot_tx(first, 0, Config::default())
            .map_err(|(_, e)| e)
            .expect("M == 0")
        else {
            panic!("expected AlreadyCompleted");
        };
        buf = recovered;

        // 4. `tail_len > N` -> `Err((_, Error::OutOfBounds))`.
        let mut circ = CircularTransfer::start_tx(ch, target, buf, Config::default());
        circ.inner_mut().ch.htif = true;
        circ.inner_mut().ch.remaining = 4;
        let first = circ.take_half().unwrap().expect("First half");
        let ((ch, target, recovered), err) = circ
            .into_oneshot_tx(first, 5, Config::default())
            .expect_err("tail_len > N must fail");
        assert_eq!(err, Error::OutOfBounds);
        assert!(!ch.enabled);
        buf = recovered;

        // 5. Lapped overrun (`tcif` set while `First` was leased) -> `Err((_, Error::Overrun))`.
        let mut circ = CircularTransfer::start_tx(ch, target, buf, Config::default());
        circ.inner_mut().ch.htif = true;
        circ.inner_mut().ch.remaining = 4;
        let first = circ.take_half().unwrap().expect("First half");
        // Hardware finishes Second half and wraps back into First half before handoff.
        circ.inner_mut().ch.tcif = true;
        circ.inner_mut().ch.remaining = 7;
        let ((ch, target, recovered), err) = circ
            .into_oneshot_tx(first, 2, Config::default())
            .expect_err("lapped tail must report Overrun");
        assert_eq!(err, Error::Overrun);
        assert!(!ch.enabled);
        buf = recovered;

        // 6. Bus error (`teif` + `enabled = false`) -> `Err((_, Error::Transfer))`.
        let mut circ = CircularTransfer::start_tx(ch, target, buf, Config::default());
        circ.inner_mut().ch.htif = true;
        circ.inner_mut().ch.remaining = 3;
        let first = circ.take_half().unwrap().expect("First half");
        circ.inner_mut().ch.teif = true;
        circ.inner_mut().ch.enabled = false;
        let ((ch, _target, _recovered), err) = circ
            .into_oneshot_tx(first, 2, Config::default())
            .expect_err("bus fault must report Transfer");
        assert_eq!(err, Error::Transfer);
        assert!(!ch.enabled);
    }

    #[test]
    #[allow(unsafe_code)]
    #[should_panic(expected = "HalfBuf passed to into_oneshot_tx does not belong")]
    fn test_into_oneshot_tx_foreign_halfbuf_panics() {
        static mut BUF_A: [[i16; 4]; 2] = [[0; 4]; 2];
        static mut BUF_B: [[i16; 4]; 2] = [[0; 4]; 2];
        let buf_a_ptr = &raw mut BUF_A;
        let buf_b_ptr = &raw mut BUF_B;
        let buf_a: &'static mut [[i16; 4]; 2] = unsafe { &mut *buf_a_ptr };
        let buf_b: &'static mut [[i16; 4]; 2] = unsafe { &mut *buf_b_ptr };

        let mut circ_a =
            CircularTransfer::start_tx(MockChannel::default(), DummyTx, buf_a, Config::default());
        let mut circ_b =
            CircularTransfer::start_tx(MockChannel::default(), DummyTx, buf_b, Config::default());

        circ_a.inner_mut().ch.htif = true;
        circ_b.inner_mut().ch.htif = true;
        let _half_a = circ_a.take_half().unwrap().unwrap();
        let half_b = circ_b.take_half().unwrap().unwrap();

        let _ = circ_a.into_oneshot_tx(half_b, 2, Config::default());
    }

    #[test]
    #[allow(unsafe_code)]
    fn test_into_oneshot_tx_quiesces_before_reading_cndtr() {
        static mut BUF: [[i16; 4]; 2] = [[0; 4]; 2];
        let buf_ptr = &raw mut BUF;
        let buf: &'static mut [[i16; 4]; 2] = unsafe { &mut *buf_ptr };

        struct OrderTarget<'a> {
            log: &'a Cell<u32>,
        }
        impl OrderTarget<'_> {
            fn push(&self, code: u32) {
                self.log.set((self.log.get() << 4) | code);
            }
        }
        impl sealed::TxTarget<i16> for OrderTarget<'_> {
            const REQUEST: Request = Request::Spi1Tx;
            fn peripheral_address(&self) -> u32 {
                0x4001_300C
            }
            fn enable_tx_dma(&mut self) {
                self.push(0x5);
            }
            fn disable_tx_dma(&mut self) {
                self.push(0x1);
            }
            fn quiesce_tx_dma(&self) {
                self.push(0x2);
            }
        }
        impl TxTarget<i16> for OrderTarget<'_> {}

        struct OrderChannel<'a> {
            log: &'a Cell<u32>,
            logged_rem: Cell<bool>,
            inner: MockChannel,
        }
        impl channel_sealed::DmaChannel for OrderChannel<'_> {
            unsafe fn configure_and_enable(&mut self, transfer: &RawTransfer) {
                unsafe { self.inner.configure_and_enable(transfer) };
            }
            unsafe fn reconfigure_oneshot(&mut self, memory_addr: u32, count: u16, config: Config) {
                self.log.set((self.log.get() << 4) | 0x4);
                unsafe { self.inner.reconfigure_oneshot(memory_addr, count, config) };
            }
            fn disable_and_clear(&mut self) {
                self.inner.disable_and_clear();
            }
            fn is_enabled(&self) -> bool {
                self.inner.is_enabled()
            }
            fn remaining(&self) -> u16 {
                if !self.logged_rem.replace(true) {
                    self.log.set((self.log.get() << 4) | 0x3);
                }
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
        impl DmaChannel for OrderChannel<'_> {}

        let log = Cell::new(0u32);
        let ch = OrderChannel {
            log: &log,
            logged_rem: Cell::new(false),
            inner: MockChannel::default(),
        };
        let mut circ =
            CircularTransfer::start_tx(ch, OrderTarget { log: &log }, buf, Config::default());
        // Reset log after start_tx so we only observe into_oneshot_tx's handoff sequence.
        log.set(0);
        circ.inner_mut().ch.inner.htif = true;
        circ.inner_mut().ch.inner.remaining = 3;
        let first = circ.take_half().unwrap().unwrap();
        let OneshotTail::Started(mut xfer) = circ
            .into_oneshot_tx(first, 3, Config::default())
            .map_err(|(_, e)| e)
            .expect("handoff succeeds")
        else {
            panic!("expected Started");
        };
        // Exact required sequence: disable_tx_dma (1) -> quiesce_tx_dma (2) -> remaining (3)
        // -> reconfigure_oneshot (4) -> enable_tx_dma (5).
        assert_eq!(log.get(), 0x12345);
        xfer.inner_mut().ch.inner.tcif = true;
        let _ = xfer.wait().expect("tail completes");
    }

    #[test]
    #[allow(unsafe_code)]
    fn test_into_oneshot_tx_exact_full_tail_boundary_and_wrap_overruns() {
        const N: usize = 4;
        static mut BUF: [[i16; N]; 2] = [[0; N]; 2];
        let buf_ptr = &raw mut BUF;
        let mut buf: &'static mut [[i16; N]; 2] = unsafe { &mut *buf_ptr };
        let mut ch = MockChannel::default();

        // 1. Exact `already == N` on `Half::Second` (`ndtr == 2 * N`, `tcif && !htif`) for `tail_len == N` and `< N`.
        for tail_len in [N, N - 1] {
            let mut circ = CircularTransfer::start_tx(ch, DummyTx, buf, Config::default());
            circ.inner_mut().ch.htif = true;
            circ.inner_mut().ch.remaining = N as u16;
            let first = circ.take_half().unwrap().expect("First half");
            circ.inner_mut().ch.tcif = true;
            circ.inner_mut().ch.htif = false;
            circ.inner_mut().ch.remaining = (2 * N) as u16;
            let OneshotTail::AlreadyCompleted((recovered_ch, _target, recovered_buf)) = circ
                .into_oneshot_tx(first, tail_len, Config::default())
                .map_err(|(_, e)| e)
                .expect("exact already == N on Second tail must complete cleanly")
            else {
                panic!("expected AlreadyCompleted");
            };
            assert!(!recovered_ch.enabled);
            assert!(!recovered_ch.tcif);
            assert!(!recovered_ch.htif);
            ch = recovered_ch;
            buf = recovered_buf;
        }

        // 2. Exact `already == N` on `Half::First` (`ndtr == N`, `htif && !tcif`) for `tail_len == N` and `< N`.
        for tail_len in [N, N - 1] {
            let mut circ = CircularTransfer::start_tx(ch, DummyTx, buf, Config::default());
            circ.inner_mut().ch.tcif = true;
            circ.inner_mut().ch.remaining = (2 * N) as u16;
            let second = circ.take_half().unwrap().expect("Second half");
            circ.inner_mut().ch.htif = true;
            circ.inner_mut().ch.tcif = false;
            circ.inner_mut().ch.remaining = N as u16;
            let OneshotTail::AlreadyCompleted((recovered_ch, _target, recovered_buf)) = circ
                .into_oneshot_tx(second, tail_len, Config::default())
                .map_err(|(_, e)| e)
                .expect("exact already == N on First tail must complete cleanly")
            else {
                panic!("expected AlreadyCompleted");
            };
            assert!(!recovered_ch.enabled);
            assert!(!recovered_ch.htif);
            assert!(!recovered_ch.tcif);
            ch = recovered_ch;
            buf = recovered_buf;
        }

        // 3. `already == N + 1` on `Half::Second` -> Overrun.
        let mut circ = CircularTransfer::start_tx(ch, DummyTx, buf, Config::default());
        circ.inner_mut().ch.htif = true;
        let first = circ.take_half().unwrap().expect("First half");
        circ.inner_mut().ch.tcif = true;
        circ.inner_mut().ch.htif = false;
        circ.inner_mut().ch.remaining = (2 * N - 1) as u16;
        let ((recovered_ch, _target, recovered_buf), err) = circ
            .into_oneshot_tx(first, N, Config::default())
            .expect_err("already == N + 1 on Second tail must overrun");
        assert_eq!(err, Error::Overrun);
        ch = recovered_ch;
        buf = recovered_buf;

        // 4. `already == N + 1` on `Half::First` -> Overrun.
        let mut circ = CircularTransfer::start_tx(ch, DummyTx, buf, Config::default());
        circ.inner_mut().ch.tcif = true;
        let second = circ.take_half().unwrap().expect("Second half");
        circ.inner_mut().ch.htif = true;
        circ.inner_mut().ch.tcif = false;
        circ.inner_mut().ch.remaining = (N - 1) as u16;
        let ((recovered_ch, _target, recovered_buf), err) = circ
            .into_oneshot_tx(second, N, Config::default())
            .expect_err("already == N + 1 on First tail must overrun");
        assert_eq!(err, Error::Overrun);
        ch = recovered_ch;
        buf = recovered_buf;

        // 5. Full `2 * N` lap (`htif && tcif`) on `Half::Second` and `Half::First` -> Overrun.
        let mut circ = CircularTransfer::start_tx(ch, DummyTx, buf, Config::default());
        circ.inner_mut().ch.htif = true;
        let first = circ.take_half().unwrap().expect("First half");
        circ.inner_mut().ch.htif = true;
        circ.inner_mut().ch.tcif = true;
        circ.inner_mut().ch.remaining = (2 * N) as u16;
        let ((recovered_ch, _target, recovered_buf), err) = circ
            .into_oneshot_tx(first, N, Config::default())
            .expect_err("both flags set on Second tail must overrun");
        assert_eq!(err, Error::Overrun);
        ch = recovered_ch;
        buf = recovered_buf;

        let mut circ = CircularTransfer::start_tx(ch, DummyTx, buf, Config::default());
        circ.inner_mut().ch.tcif = true;
        let second = circ.take_half().unwrap().expect("Second half");
        circ.inner_mut().ch.htif = true;
        circ.inner_mut().ch.tcif = true;
        circ.inner_mut().ch.remaining = N as u16;
        let ((recovered_ch, _target, recovered_buf), err) = circ
            .into_oneshot_tx(second, N, Config::default())
            .expect_err("both flags set on First tail must overrun");
        assert_eq!(err, Error::Overrun);
        ch = recovered_ch;
        buf = recovered_buf;

        // 6. Sticky `was_lapped_while_leased()` after an extra `take_half()` clears `TCIF` -> Overrun.
        let mut circ = CircularTransfer::start_tx(ch, DummyTx, buf, Config::default());
        circ.inner_mut().ch.htif = true;
        let first = circ.take_half().unwrap().expect("First half");
        circ.inner_mut().ch.tcif = true;
        circ.inner_mut().ch.remaining = (2 * N) as u16;
        assert_eq!(circ.take_half().unwrap_err(), Error::Overrun);
        assert!(!circ.inner().ch.tcif);
        assert!(!circ.inner().ch.htif);
        let ((recovered_ch, _target, _recovered_buf), err) = circ
            .into_oneshot_tx(first, N, Config::default())
            .expect_err("sticky lap while leased must overrun");
        assert_eq!(err, Error::Overrun);
        assert!(!recovered_ch.enabled);
    }
}
