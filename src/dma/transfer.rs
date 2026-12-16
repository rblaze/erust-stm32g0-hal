use core::marker::PhantomData;
use core::ptr::NonNull;
use core::sync::atomic::{Ordering, compiler_fence};

use super::buffer::{Half, HalfBuf, ReadBuffer, Word, WriteBuffer};
use super::channel::{Direction, DmaChannel, RawTransfer, dma_addr};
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
pub struct Transfer<CH: DmaChannel, TARGET: TransferTarget<DIR, W>, BUF, W: Word, DIR> {
    inner: Option<TransferInner<CH, TARGET, BUF>>,
    _marker: PhantomData<(W, DIR)>,
}

/// Resources returned when a one-shot [`Transfer`] completes cleanly.
pub type TransferParts<CH, TARGET, BUF> = (CH, TARGET, BUF);

/// Error tuple returning the failure reason alongside all owned transfer resources.
pub type TransferError<CH, TARGET, BUF> = (Error, CH, TARGET, BUF);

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
    /// Starts a non-blocking `Memory -> Peripheral` transfer.
    ///
    /// Returns `(Error::InvalidLength, ch, target, buf)` without modifying hardware if
    /// `buf`'s length is `0` or exceeds `65535`.
    #[allow(unsafe_code)]
    pub fn start_tx(
        mut ch: CH,
        mut target: TARGET,
        buf: BUF,
        config: &Config,
    ) -> Result<Self, TransferError<CH, TARGET, BUF>> {
        // SAFETY: `buf` is owned by the returned `Transfer` until DMA completes or stops.
        let (ptr, len) = unsafe { buf.read_buffer() };
        let count = match validate_transfer_len(len) {
            Ok(count) => count,
            Err(err) => return Err((err, ch, target, buf)),
        };

        let raw = RawTransfer {
            request: TARGET::REQUEST,
            direction: Direction::MemoryToPeripheral,
            peripheral_addr: target.peripheral_address(),
            memory_addr: dma_addr(ptr),
            count,
            word_size: W::SIZE,
            peripheral_inc: false,
            memory_inc: true,
            circular: false,
            config: *config,
        };

        // Enable DMA before peripheral TXDMAEN so an immediate TXE request is not missed.
        // SAFETY: `ptr` is valid for `count` reads of `W` at a `'static` address and `target`
        // owns the peripheral register for the duration of the transfer.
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
    /// Starts a non-blocking `Peripheral -> Memory` transfer.
    ///
    /// Returns `(Error::InvalidLength, ch, target, buf)` without modifying hardware if
    /// `buf`'s length is `0` or exceeds `65535`.
    #[allow(unsafe_code)]
    pub fn start_rx(
        mut ch: CH,
        mut target: TARGET,
        mut buf: BUF,
        config: &Config,
    ) -> Result<Self, TransferError<CH, TARGET, BUF>> {
        // SAFETY: `buf` is owned by the returned `Transfer` until DMA completes or stops.
        let (ptr, len) = unsafe { buf.write_buffer() };
        let count = match validate_transfer_len(len) {
            Ok(count) => count,
            Err(err) => return Err((err, ch, target, buf)),
        };

        let raw = RawTransfer {
            request: TARGET::REQUEST,
            direction: Direction::PeripheralToMemory,
            peripheral_addr: target.peripheral_address(),
            memory_addr: dma_addr(ptr),
            count,
            word_size: W::SIZE,
            peripheral_inc: false,
            memory_inc: true,
            circular: false,
            config: *config,
        };

        // SAFETY: `ptr` is uniquely owned and valid for `count` writes of `W` at a `'static`
        // address while `Transfer` owns `buf`.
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

    /// Reports whether the transfer-complete flag (`TCIF`) is set.
    #[must_use]
    pub fn is_complete(&self) -> bool {
        self.inner().ch.is_transfer_complete()
    }

    /// Reports whether the transfer-error flag (`TEIF`) is set.
    #[must_use]
    pub fn has_error(&self) -> bool {
        self.inner().ch.is_transfer_error()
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

    /// Waits for transfer completion (or bus error), disables `DMA`, waits for peripheral
    /// `TX` idle when applicable, and returns all owned resources.
    pub fn wait(
        mut self,
    ) -> Result<TransferParts<CH, TARGET, BUF>, TransferError<CH, TARGET, BUF>> {
        let mut inner = self.inner.take().expect("transfer already consumed");
        loop {
            if inner.ch.is_transfer_error() {
                inner.target.disable_dma();
                inner.ch.disable_and_clear();
                return Err((Error::Transfer, inner.ch, inner.target, inner.buf));
            }
            if inner.ch.is_transfer_complete() {
                inner.target.disable_dma();
                inner.ch.disable_and_clear();
                inner.target.wait_idle();
                return Ok((inner.ch, inner.target, inner.buf));
            }
        }
    }

    /// Aborts the transfer immediately and returns the owned resources plus the remaining
    /// item count (`DMA_CNDTRx`) captured after the channel stopped.
    pub fn stop(mut self) -> (CH, TARGET, BUF, u16) {
        let mut inner = self.inner.take().expect("transfer already consumed");
        inner.target.disable_dma();
        inner.ch.disable_and_clear();
        let remaining = inner.ch.remaining();
        (inner.ch, inner.target, inner.buf, remaining)
    }
}

/// Snapshot of channel interrupt flags used by the pure circular state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct CircularFlags {
    pub htif: bool,
    pub tcif: bool,
    pub teif: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum TakeOutcome {
    Pending,
    Ready(Half),
    Overrun { clear_htif: bool, clear_tcif: bool },
    TransferError,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ReturnOutcome {
    Ok,
    Overrun,
    TransferError,
}

/// Pure lease and overrun state machine for [`CircularTransfer`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct CircularState {
    leased: Option<Half>,
    lapped_while_leased: bool,
}

impl CircularState {
    pub(crate) const fn new() -> Self {
        Self {
            leased: None,
            lapped_while_leased: false,
        }
    }

    pub(crate) const fn leased(&self) -> Option<Half> {
        self.leased
    }

    /// Evaluates `DMA_ISR` flags on [`CircularTransfer::take_half`].
    ///
    /// Returns [`TakeOutcome::Pending`] when neither `HTIF` nor `TCIF` is set, even if a
    /// half is currently leased, so shared NVIC handlers can poll safely without false overruns.
    pub(crate) fn on_take(&mut self, flags: CircularFlags) -> TakeOutcome {
        if flags.teif {
            return TakeOutcome::TransferError;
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

    /// Evaluates `DMA_ISR` flags when the caller returns `half` via [`CircularTransfer::return_half`].
    ///
    /// Leaves a newly set opposite-half flag intact on overrun so the next `take_half()`
    /// immediately resynchronizes with hardware.
    pub(crate) fn on_return(&mut self, half: Half, flags: CircularFlags) -> ReturnOutcome {
        debug_assert_eq!(self.leased, Some(half));
        self.leased = None;
        let was_lapped = core::mem::replace(&mut self.lapped_while_leased, false);

        if flags.teif {
            return ReturnOutcome::TransferError;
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
        config: &Config,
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
            config: *config,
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
        config: &Config,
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
            config: *config,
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

    fn read_flags(ch: &CH) -> CircularFlags {
        CircularFlags {
            htif: ch.is_half_transfer(),
            tcif: ch.is_transfer_complete(),
            teif: ch.is_transfer_error(),
        }
    }

    /// Checks out the completed (inactive) half-buffer as an owned [`HalfBuf`].
    ///
    /// Returns `Ok(None)` when neither `HTIF` nor `TCIF` is set (safe in shared NVIC ISRs
    /// even while a half is currently checked out). Returns [`Error::Overrun`] if both flags
    /// latched or if a new half completed before the previous lease was returned, clearing
    /// the latched flag(s) so interrupt handlers do not spin.
    pub fn take_half(&mut self) -> Result<Option<HalfBuf<W, N>>, Error> {
        let inner = self.inner_mut();
        let flags = Self::read_flags(&inner.ch);
        match inner.state.on_take(flags) {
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
            TakeOutcome::TransferError => {
                inner.ch.clear_transfer_error();
                Err(Error::Transfer)
            }
        }
    }

    /// Returns a checked-out [`HalfBuf`] after CPU processing or another `DMA` transfer finishes.
    ///
    /// Verifies that `half` belongs to this transfer and checks whether `DMA` already
    /// finished the opposite half while `half` was checked out ([`Error::Overrun`]).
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
        let _ = half;

        let flags = Self::read_flags(&inner.ch);
        match inner.state.on_return(expected_half, flags) {
            ReturnOutcome::Ok => Ok(()),
            ReturnOutcome::Overrun => Err(Error::Overrun),
            ReturnOutcome::TransferError => {
                inner.ch.clear_transfer_error();
                Err(Error::Transfer)
            }
        }
    }

    /// Services a completed half-buffer synchronously on the CPU inside `f`.
    ///
    /// Built directly on [`Self::take_half`] and [`Self::return_half`], providing
    /// Acquire/Release compiler fences and overrun detection before and after `f`.
    pub fn poll_half<R>(&mut self, f: impl FnOnce(&mut [W; N]) -> R) -> Result<Option<R>, Error> {
        let Some(mut half) = self.take_half()? else {
            return Ok(None);
        };
        let result = f(&mut half);
        self.return_half(half)?;
        Ok(Some(result))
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

    /// Clears a pending `event` flag for this channel in `DMA_IFCR`.
    pub fn unpend(&mut self, event: Event) {
        self.inner_mut().ch.unpend(event);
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
        let _ = half;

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

        fn remaining(&self) -> u16 {
            self.remaining
        }

        fn is_transfer_complete(&self) -> bool {
            self.tcif
        }

        fn is_half_transfer(&self) -> bool {
            self.htif
        }

        fn is_transfer_error(&self) -> bool {
            self.teif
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

    fn flags(htif: bool, tcif: bool, teif: bool) -> CircularFlags {
        CircularFlags { htif, tcif, teif }
    }

    #[test]
    fn test_validate_transfer_len() {
        assert_eq!(validate_transfer_len(0), Err(Error::InvalidLength));
        assert_eq!(validate_transfer_len(1), Ok(1));
        assert_eq!(validate_transfer_len(65_535), Ok(65_535));
        assert_eq!(validate_transfer_len(65_536), Err(Error::InvalidLength));
    }

    #[test]
    fn test_circular_state_ping_pong_cycle() {
        let mut state = CircularState::new();
        assert_eq!(state.leased(), None);

        // Idle poll before HTIF.
        assert_eq!(
            state.on_take(flags(false, false, false)),
            TakeOutcome::Pending
        );
        assert_eq!(state.leased(), None);

        // Half 0 completes (HTIF) -> lease First.
        assert_eq!(
            state.on_take(flags(true, false, false)),
            TakeOutcome::Ready(Half::First)
        );
        assert_eq!(state.leased(), Some(Half::First));

        // Shared NVIC ISR fires for another channel while First is leased and I2S flags are 0:
        // must return Pending, not Overrun.
        assert_eq!(
            state.on_take(flags(false, false, false)),
            TakeOutcome::Pending
        );
        assert_eq!(state.leased(), Some(Half::First));

        // SPI RX finishes before TCIF -> clean return.
        assert_eq!(
            state.on_return(Half::First, flags(false, false, false)),
            ReturnOutcome::Ok
        );
        assert_eq!(state.leased(), None);

        // Half 1 completes (TCIF) -> lease Second.
        assert_eq!(
            state.on_take(flags(false, true, false)),
            TakeOutcome::Ready(Half::Second)
        );
        assert_eq!(state.leased(), Some(Half::Second));

        assert_eq!(
            state.on_return(Half::Second, flags(false, false, false)),
            ReturnOutcome::Ok
        );
        assert_eq!(state.leased(), None);
    }

    #[test]
    fn test_circular_state_overrun_both_flags_latched() {
        let mut state = CircularState::new();
        assert_eq!(
            state.on_take(flags(true, true, false)),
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
            state.on_take(flags(true, false, false)),
            TakeOutcome::Ready(Half::First)
        );

        // Opposite half finishes before First is returned: clears TCIF to stop ISR storm,
        // keeps First leased, and remembers the lap for return_half.
        assert_eq!(
            state.on_take(flags(false, true, false)),
            TakeOutcome::Overrun {
                clear_htif: false,
                clear_tcif: true,
            }
        );
        assert_eq!(state.leased(), Some(Half::First));

        // Returning First after the ISR already cleared TCIF still surfaces Overrun and
        // releases the lease cleanly so the next half recovers.
        assert_eq!(
            state.on_return(Half::First, flags(false, false, false)),
            ReturnOutcome::Overrun
        );
        assert_eq!(state.leased(), None);

        // Next half resumes cleanly.
        assert_eq!(
            state.on_take(flags(true, false, false)),
            TakeOutcome::Ready(Half::First)
        );
    }

    #[test]
    fn test_circular_state_overrun_detected_on_late_return() {
        let mut state = CircularState::new();
        assert_eq!(
            state.on_take(flags(true, false, false)),
            TakeOutcome::Ready(Half::First)
        );

        // TCIF fired during the work without an intervening take_half call.
        assert_eq!(
            state.on_return(Half::First, flags(false, true, false)),
            ReturnOutcome::Overrun
        );
        assert_eq!(state.leased(), None);

        // Leaving TCIF set allows the immediate next take_half to resynchronize on Second.
        assert_eq!(
            state.on_take(flags(false, true, false)),
            TakeOutcome::Ready(Half::Second)
        );
    }

    #[test]
    fn test_circular_state_transfer_error_precedence() {
        let mut state = CircularState::new();
        assert_eq!(
            state.on_take(flags(true, false, true)),
            TakeOutcome::TransferError
        );
        assert_eq!(state.leased(), None);

        assert_eq!(
            state.on_take(flags(true, false, false)),
            TakeOutcome::Ready(Half::First)
        );
        assert_eq!(
            state.on_return(Half::First, flags(false, false, true)),
            ReturnOutcome::TransferError
        );
        assert_eq!(state.leased(), None);
    }

    #[test]
    fn test_one_shot_transfer_rejects_empty_and_returns_resources() {
        static EMPTY: [i16; 0] = [];
        let dma_enabled = Cell::new(false);
        let idle_waits = Cell::new(0);
        let target = MockTarget {
            dma_enabled: &dma_enabled,
            idle_waits: &idle_waits,
        };
        let ch = MockChannel::default();

        let err = Transfer::start_tx(ch, target, &EMPTY, &Config::new());
        let (error, ch, _target, _buf) = err.expect_err("empty slice must fail");
        assert_eq!(error, Error::InvalidLength);
        assert!(!ch.enabled);
        assert!(!dma_enabled.get());
    }

    #[test]
    fn test_one_shot_transfer_wait_stop_and_drop() {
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

        let mut xfer =
            Transfer::start_tx(MockChannel::default(), target, &TX_BUF, &cfg).expect("valid start");
        assert!(dma_enabled.get());
        let raw = xfer.inner().ch.last_transfer.unwrap();
        assert_eq!(raw.request, Request::Spi1Tx);
        assert_eq!(raw.direction, Direction::MemoryToPeripheral);
        assert_eq!(raw.count, 4);
        assert_eq!(raw.word_size, WordSize::Bits16);
        assert!(!raw.circular);
        assert_eq!(raw.config, cfg);

        // Simulate TCIF completion and wait().
        xfer.inner_mut().ch.tcif = true;
        assert!(xfer.is_complete());
        let (ch, target, _buf) = xfer.wait().expect("clean completion");
        assert!(!ch.enabled);
        assert!(!dma_enabled.get());
        assert_eq!(idle_waits.get(), 1);

        // Simulate mid-flight stop().
        let mut xfer =
            Transfer::start_tx(ch, target, &TX_BUF, &Config::new()).expect("valid start");
        xfer.inner_mut().ch.remaining = 2;
        let (ch, target, _buf, rem) = xfer.stop();
        assert_eq!(rem, 2);
        assert!(!ch.enabled);
        assert!(!dma_enabled.get());

        // Simulate Drop aborting an active transfer.
        {
            let _xfer =
                Transfer::start_tx(ch, target, &TX_BUF, &Config::new()).expect("valid start");
            assert!(dma_enabled.get());
        }
        assert!(!dma_enabled.get());
    }

    #[test]
    #[allow(unsafe_code)]
    fn test_circular_flash_to_i2s_bytes_pipeline_and_stop_guards() {
        static mut AUDIO_BUF: [[i16; 4]; 2] = [[0; 4]; 2];
        let buf_ptr = &raw mut AUDIO_BUF;
        // SAFETY: Exclusive to this single test function.
        let buf = unsafe { &mut *buf_ptr };

        let i2s_enabled = Cell::new(false);
        let i2s_idle = Cell::new(0);
        let i2s_target = MockTarget {
            dma_enabled: &i2s_enabled,
            idle_waits: &i2s_idle,
        };
        let cfg = Config::new()
            .priority(Priority::High)
            .half_transfer_interrupt(true)
            .transfer_complete_interrupt(true)
            .transfer_error_interrupt(true);

        let mut i2s_tx = CircularTransfer::start_tx(MockChannel::default(), i2s_target, buf, &cfg);
        assert!(i2s_enabled.get());
        let raw = i2s_tx.inner().ch.last_transfer.unwrap();
        assert_eq!(raw.count, 8);
        assert!(raw.circular);
        assert_eq!(raw.word_size, WordSize::Bits16);

        // Simulate I2S HTIF firing -> check out Half::First.
        i2s_tx.inner_mut().ch.htif = true;
        let half = i2s_tx.take_half().unwrap().expect("First half ready");
        assert_eq!(half.half(), Half::First);
        assert!(i2s_tx.has_leased_half());
        assert!(!i2s_tx.inner().ch.htif);

        // try_stop() must reject while a lease is outstanding and leave DMA running.
        let (mut i2s_tx, err) = i2s_tx.try_stop().expect_err("lease must block try_stop");
        assert_eq!(err, Error::HalfStillLeased);
        assert!(i2s_enabled.get());

        // Hand Half::First as a zero-copy 8-bit BytesBuf to simulated SPI Flash RX DMA.
        let spi_enabled = Cell::new(false);
        let spi_idle = Cell::new(0);
        let spi_target = MockTarget {
            dma_enabled: &spi_enabled,
            idle_waits: &spi_idle,
        };
        let mut spi_rx = Transfer::start_rx(
            MockChannel::default(),
            spi_target,
            half.into_bytes(),
            &Config::new().transfer_complete_interrupt(true),
        )
        .expect("SPI RX start");
        assert_eq!(spi_rx.inner().ch.last_transfer.unwrap().count, 8);
        assert_eq!(
            spi_rx.inner().ch.last_transfer.unwrap().word_size,
            WordSize::Bits8
        );

        // Simulate SPI RX DMA writing little-endian PCM bytes into Half::First.
        {
            let (ptr, len) = unsafe { spi_rx.inner_mut().buf.write_buffer() };
            assert_eq!(len, 8);
            let pcm_bytes: [u8; 8] = [0x34, 0x12, 0x00, 0x80, 0xFF, 0x7F, 0xFE, 0xFF];
            unsafe { core::ptr::copy_nonoverlapping(pcm_bytes.as_ptr(), ptr, len) };
        }
        spi_rx.inner_mut().ch.tcif = true;
        let (_spi_ch, _spi_target, byte_buf) = spi_rx.wait().expect("SPI RX done");

        // Return Half::First to I2S CircularTransfer before TCIF fires.
        i2s_tx.return_half(byte_buf.into_inner()).unwrap();
        assert!(!i2s_tx.has_leased_half());

        // Simulate TCIF firing -> service Half::Second via poll_half, then stop cleanly.
        i2s_tx.inner_mut().ch.tcif = true;
        let wrote = i2s_tx
            .poll_half(|second| {
                *second = [10, 20, 30, 40];
                second.len()
            })
            .unwrap();
        assert_eq!(wrote, Some(4));

        // Simulate taking First again and stopping via stop_with.
        i2s_tx.inner_mut().ch.htif = true;
        let half = i2s_tx.take_half().unwrap().expect("First half ready");
        let (ch, _target, buf) = i2s_tx.stop_with(half);
        assert!(!ch.enabled);
        assert!(!i2s_enabled.get());
        assert_eq!(buf[0], [0x1234, i16::MIN, i16::MAX, -2]);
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
