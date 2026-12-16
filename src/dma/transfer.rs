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
        disable_count: usize,
        remaining: u16,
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
            self.remaining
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
    }
}
