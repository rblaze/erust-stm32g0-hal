use core::marker::PhantomData;
use core::mem::size_of;
use core::ops::{Deref, DerefMut};
use core::ptr::NonNull;

/// Hardware data width (`DMA_CCRx.PSIZE` / `MSIZE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WordSize {
    Bits8,
    Bits16,
    Bits32,
}

pub(crate) mod sealed {
    use super::WordSize;

    pub trait Word {
        const SIZE: WordSize;
    }
}

/// Sealed trait for primitive integer types transferable by `DMA` (`u8`, `i8`, `u16`, `i16`, `u32`, `i32`).
pub trait Word: sealed::Word + Copy + Send + Sync + 'static {}

macro_rules! impl_word {
    ($($ty:ty => $size:ident),+ $(,)?) => {
        $(
            impl sealed::Word for $ty {
                const SIZE: WordSize = WordSize::$size;
            }

            impl Word for $ty {}
        )+
    };
}

impl_word!(
    u8 => Bits8,
    i8 => Bits8,
    u16 => Bits16,
    i16 => Bits16,
    u32 => Bits32,
    i32 => Bits32,
);

/// Memory buffer that `DMA` can read from (`Memory -> Peripheral` or `M2M` source).
///
/// # Safety
///
/// Implementors must guarantee that:
/// - The returned pointer is aligned for `W` and valid for reads of `len` contiguous `W`
///   elements whenever `len > 0`.
/// - The backing storage remains at the same memory address for `'static` even when `self`
///   is moved by value (for example, references to static storage or leased static buffers).
#[allow(unsafe_code)]
pub unsafe trait ReadBuffer<W: Word>: 'static {
    /// Returns `(ptr, len)` describing `len` contiguous `W` elements readable by `DMA`.
    ///
    /// # Safety
    ///
    /// The caller must only read through the returned pointer and must stop `DMA` before
    /// allowing conflicting mutable access.
    unsafe fn read_buffer(&self) -> (*const W, usize);
}

/// Memory buffer that `DMA` can write to (`Peripheral -> Memory` or `M2M` destination).
///
/// # Safety
///
/// Implementors must guarantee that:
/// - The returned pointer is aligned for `W`, uniquely owned (no active CPU or other `DMA`
///   aliases), and valid for writes of `len` contiguous `W` elements whenever `len > 0`.
/// - The backing storage remains at the same memory address for `'static` even when `self`
///   is moved by value.
#[allow(unsafe_code)]
pub unsafe trait WriteBuffer<W: Word>: 'static {
    /// Returns `(ptr, len)` describing `len` contiguous `W` elements writable by `DMA`.
    ///
    /// # Safety
    ///
    /// The caller must ensure no references alias the returned range while `DMA` is active.
    unsafe fn write_buffer(&mut self) -> (*mut W, usize);
}

#[allow(unsafe_code)]
// SAFETY: `&'static [W]` points to immutable `'static` storage at a stable address.
unsafe impl<W: Word> ReadBuffer<W> for &'static [W] {
    unsafe fn read_buffer(&self) -> (*const W, usize) {
        (self.as_ptr(), self.len())
    }
}

#[allow(unsafe_code)]
// SAFETY: `&'static mut [W]` points to uniquely owned `'static` storage at a stable address.
unsafe impl<W: Word> ReadBuffer<W> for &'static mut [W] {
    unsafe fn read_buffer(&self) -> (*const W, usize) {
        (self.as_ptr(), self.len())
    }
}

#[allow(unsafe_code)]
// SAFETY: `&'static mut [W]` points to uniquely owned `'static` storage at a stable address.
unsafe impl<W: Word> WriteBuffer<W> for &'static mut [W] {
    unsafe fn write_buffer(&mut self) -> (*mut W, usize) {
        (self.as_mut_ptr(), self.len())
    }
}

#[allow(unsafe_code)]
// SAFETY: `&'static [W; N]` points to immutable `'static` storage at a stable address.
unsafe impl<W: Word, const N: usize> ReadBuffer<W> for &'static [W; N] {
    unsafe fn read_buffer(&self) -> (*const W, usize) {
        (self.as_ptr(), N)
    }
}

#[allow(unsafe_code)]
// SAFETY: `&'static mut [W; N]` points to uniquely owned `'static` storage at a stable address.
unsafe impl<W: Word, const N: usize> ReadBuffer<W> for &'static mut [W; N] {
    unsafe fn read_buffer(&self) -> (*const W, usize) {
        (self.as_ptr(), N)
    }
}

#[allow(unsafe_code)]
// SAFETY: `&'static mut [W; N]` points to uniquely owned `'static` storage at a stable address.
unsafe impl<W: Word, const N: usize> WriteBuffer<W> for &'static mut [W; N] {
    unsafe fn write_buffer(&mut self) -> (*mut W, usize) {
        (self.as_mut_ptr(), N)
    }
}

#[allow(unsafe_code)]
// SAFETY: `&'static [[W; N]; 2]` stores `2 * N` contiguous `W` elements with no padding
// at a stable `'static` address.
unsafe impl<W: Word, const N: usize> ReadBuffer<W> for &'static [[W; N]; 2] {
    unsafe fn read_buffer(&self) -> (*const W, usize) {
        let len = N.checked_mul(2).expect("DMA double-buffer length overflow");
        (self.as_ptr().cast::<W>(), len)
    }
}

#[allow(unsafe_code)]
// SAFETY: `&'static mut [[W; N]; 2]` stores `2 * N` uniquely owned contiguous `W` elements
// with no padding at a stable `'static` address.
unsafe impl<W: Word, const N: usize> ReadBuffer<W> for &'static mut [[W; N]; 2] {
    unsafe fn read_buffer(&self) -> (*const W, usize) {
        let len = N.checked_mul(2).expect("DMA double-buffer length overflow");
        (self.as_ptr().cast::<W>(), len)
    }
}

#[allow(unsafe_code)]
// SAFETY: `&'static mut [[W; N]; 2]` stores `2 * N` uniquely owned contiguous `W` elements
// with no padding at a stable `'static` address.
unsafe impl<W: Word, const N: usize> WriteBuffer<W> for &'static mut [[W; N]; 2] {
    unsafe fn write_buffer(&mut self) -> (*mut W, usize) {
        let len = N.checked_mul(2).expect("DMA double-buffer length overflow");
        (self.as_mut_ptr().cast::<W>(), len)
    }
}

/// Zero-copy `u8` `DMA` view over a [`ReadBuffer<W>`] or [`WriteBuffer<W>`].
///
/// Allows byte-oriented peripherals (such as 8-bit `SPI` Flash) to transfer directly into
/// or out of wider-word buffers (such as a 16-bit `I2S` [`HalfBuf<i16, N>`]) without copying.
#[derive(Debug, PartialEq, Eq)]
pub struct BytesBuf<B, W> {
    buf: B,
    _word: PhantomData<W>,
}

impl<B, W: Word> BytesBuf<B, W> {
    /// Wraps `buf` to expose its storage as contiguous `u8` bytes.
    #[must_use]
    pub const fn new(buf: B) -> Self {
        Self {
            buf,
            _word: PhantomData,
        }
    }

    /// Unwraps the original typed buffer infallibly with alignment and length preserved.
    #[must_use]
    pub fn into_inner(self) -> B {
        self.buf
    }
}

#[allow(unsafe_code)]
// SAFETY: `W` is sealed to primitive integers with no padding or invalid bit patterns, and
// `u8` has alignment 1, so reinterpreting `len` elements of `W` as `len * size_of::<W>()`
// bytes preserves address stability and read validity.
unsafe impl<B: ReadBuffer<W>, W: Word> ReadBuffer<u8> for BytesBuf<B, W> {
    unsafe fn read_buffer(&self) -> (*const u8, usize) {
        // SAFETY: Delegated to `B::read_buffer` under the caller's contract.
        let (ptr, len) = unsafe { self.buf.read_buffer() };
        let byte_len = len
            .checked_mul(size_of::<W>())
            .expect("DMA byte buffer length overflow");
        (ptr.cast::<u8>(), byte_len)
    }
}

#[allow(unsafe_code)]
// SAFETY: `W` is sealed to primitive integers where every byte pattern is valid, and `u8`
// has alignment 1, so writing `len * size_of::<W>()` bytes through a uniquely owned `W`
// buffer preserves exclusivity, alignment, and valid `W` values after completion.
unsafe impl<B: WriteBuffer<W>, W: Word> WriteBuffer<u8> for BytesBuf<B, W> {
    unsafe fn write_buffer(&mut self) -> (*mut u8, usize) {
        // SAFETY: Delegated to `B::write_buffer` under the caller's contract.
        let (ptr, len) = unsafe { self.buf.write_buffer() };
        let byte_len = len
            .checked_mul(size_of::<W>())
            .expect("DMA byte buffer length overflow");
        (ptr.cast::<u8>(), byte_len)
    }
}

/// Identifies which half of a circular double-buffer completed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Half {
    /// First half (`buf[0]`), released when `HTIF` asserts.
    First,
    /// Second half (`buf[1]`), released when `TCIF` asserts.
    Second,
}

/// Owned lease to the inactive half of a running [`CircularTransfer`](super::CircularTransfer).
///
/// Implements [`Deref`]/[`DerefMut`] for direct CPU access as well as [`ReadBuffer`] and
/// [`WriteBuffer`] so a second `DMA` channel can fill or drain the half asynchronously.
///
/// Return this handle via [`CircularTransfer::return_half`](super::CircularTransfer::return_half)
/// or [`CircularTransfer::stop_with`](super::CircularTransfer::stop_with) before the active
/// `DMA` wraps back into this half. Circular `DMA` hardware does not pause at the boundary,
/// so accessing the slice through [`Deref`]/[`DerefMut`] after the channel laps into this
/// half races with hardware (the overrun is reported when the lease is returned or polled).
///
/// Dropping a `HalfBuf` without returning it permanently wedges the owning
/// [`CircularTransfer`](super::CircularTransfer): subsequent half/complete interrupts report
/// [`Error::Overrun`](super::Error::Overrun), [`CircularTransfer::try_stop`](super::CircularTransfer::try_stop)
/// fails with [`Error::HalfStillLeased`](super::Error::HalfStillLeased), and only
/// [`CircularTransfer::abort`](super::CircularTransfer::abort) can stop hardware (leaking the
/// backing buffer to preserve memory safety).
#[derive(Debug)]
#[must_use = "return the half via CircularTransfer::return_half or stop_with; dropping it permanently wedges the circular transfer"]
pub struct HalfBuf<W: Word, const N: usize> {
    ptr: NonNull<[W; N]>,
    half: Half,
}

#[allow(unsafe_code)]
// SAFETY: `HalfBuf` holds exclusive ownership of its `[W; N]` half inside `'static` RAM,
// and `W: Word` is `Copy + 'static` (primitive integers).
unsafe impl<W: Word, const N: usize> Send for HalfBuf<W, N> {}

#[allow(unsafe_code)]
// SAFETY: Shared references `&HalfBuf` only expose immutable `&[W; N]` reads of `Copy` integers.
unsafe impl<W: Word, const N: usize> Sync for HalfBuf<W, N> {}

impl<W: Word, const N: usize> HalfBuf<W, N> {
    pub(crate) const fn new(ptr: NonNull<[W; N]>, half: Half) -> Self {
        Self { ptr, half }
    }

    /// Returns which half of the circular buffer this lease covers.
    #[must_use]
    pub const fn half(&self) -> Half {
        self.half
    }

    pub(crate) const fn ptr(&self) -> NonNull<[W; N]> {
        self.ptr
    }

    /// Wraps this half-buffer as a zero-copy `u8` buffer for byte-oriented `DMA` transfers.
    #[must_use]
    pub const fn into_bytes(self) -> BytesBuf<Self, W> {
        BytesBuf::new(self)
    }
}

impl<W: Word, const N: usize> Deref for HalfBuf<W, N> {
    type Target = [W; N];

    #[allow(unsafe_code)]
    fn deref(&self) -> &Self::Target {
        // SAFETY: `CircularTransfer` never creates CPU references to the backing buffer while
        // a lease is active, so no other Rust reference aliases this `[W; N]` half. Absence of
        // concurrent hardware DMA access relies on meeting the real-time deadline before the
        // circular channel laps into this half (overruns are reported after the fact).
        unsafe { self.ptr.as_ref() }
    }
}

impl<W: Word, const N: usize> DerefMut for HalfBuf<W, N> {
    #[allow(unsafe_code)]
    fn deref_mut(&mut self) -> &mut Self::Target {
        // SAFETY: `CircularTransfer` never creates CPU references to the backing buffer while
        // a lease is active, so no other Rust reference aliases this `[W; N]` half. Absence of
        // concurrent hardware DMA access relies on meeting the real-time deadline before the
        // circular channel laps into this half (overruns are reported after the fact).
        unsafe { self.ptr.as_mut() }
    }
}

#[allow(unsafe_code)]
// SAFETY: `HalfBuf` points to `'static` storage at a stable address even if moved, and
// `CircularTransfer` refuses to re-expose the backing buffer until `HalfBuf` is returned.
// Freedom from concurrent circular-DMA access relies on meeting the real-time deadline.
unsafe impl<W: Word, const N: usize> ReadBuffer<W> for HalfBuf<W, N> {
    unsafe fn read_buffer(&self) -> (*const W, usize) {
        (self.ptr.as_ptr().cast::<W>(), N)
    }
}

#[allow(unsafe_code)]
// SAFETY: `HalfBuf` points to `'static` storage at a stable address even if moved, and
// `CircularTransfer` refuses to re-expose the backing buffer until `HalfBuf` is returned.
// Freedom from concurrent circular-DMA access relies on meeting the real-time deadline.
unsafe impl<W: Word, const N: usize> WriteBuffer<W> for HalfBuf<W, N> {
    unsafe fn write_buffer(&mut self) -> (*mut W, usize) {
        (self.ptr.as_ptr().cast::<W>(), N)
    }
}

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn test_word_sizes() {
        assert_eq!(<u8 as sealed::Word>::SIZE, WordSize::Bits8);
        assert_eq!(<i8 as sealed::Word>::SIZE, WordSize::Bits8);
        assert_eq!(<u16 as sealed::Word>::SIZE, WordSize::Bits16);
        assert_eq!(<i16 as sealed::Word>::SIZE, WordSize::Bits16);
        assert_eq!(<u32 as sealed::Word>::SIZE, WordSize::Bits32);
        assert_eq!(<i32 as sealed::Word>::SIZE, WordSize::Bits32);
    }

    #[test]
    #[allow(unsafe_code)]
    fn test_bytes_buf_preserves_pointer_and_scales_len() {
        static mut SAMPLES: [i16; 4] = [0x0102, 0x0304, 0x0506, 0x0708];
        let ptr = (&raw mut SAMPLES).cast::<[i16; 4]>();
        let half = HalfBuf::new(NonNull::new(ptr).unwrap(), Half::First);
        assert_eq!(half.half(), Half::First);

        let mut bytes = half.into_bytes();
        let (rptr, rlen) = unsafe { bytes.read_buffer() };
        let (wptr, wlen) = unsafe { bytes.write_buffer() };
        assert_eq!(rptr, ptr.cast::<u8>());
        assert_eq!(wptr, ptr.cast::<u8>());
        assert_eq!(rlen, 8);
        assert_eq!(wlen, 8);

        let half = bytes.into_inner();
        assert_eq!(half.ptr().as_ptr(), ptr);
        assert_eq!(half.half(), Half::First);
    }

    #[test]
    #[allow(unsafe_code)]
    fn test_double_buffer_read_write_and_bytes_view() {
        static mut DOUBLE: [[i16; 4]; 2] = [[1, 2, 3, 4], [5, 6, 7, 8]];
        let ptr = &raw mut DOUBLE;
        // SAFETY: Exclusive to this test function.
        let mut buf: &'static mut [[i16; 4]; 2] = unsafe { &mut *ptr };

        let (rptr, rlen) = unsafe { buf.read_buffer() };
        let (wptr, wlen) = unsafe { buf.write_buffer() };
        assert_eq!(rptr, ptr.cast::<i16>());
        assert_eq!(wptr, ptr.cast::<i16>());
        assert_eq!(rlen, 8);
        assert_eq!(wlen, 8);

        let mut bytes = BytesBuf::new(buf);
        let (brptr, brlen) = unsafe { bytes.read_buffer() };
        let (bwptr, bwlen) = unsafe { bytes.write_buffer() };
        assert_eq!(brptr, ptr.cast::<u8>());
        assert_eq!(bwptr, ptr.cast::<u8>());
        assert_eq!(brlen, 16);
        assert_eq!(bwlen, 16);

        let recovered: &'static mut [[i16; 4]; 2] = bytes.into_inner();
        assert_eq!(recovered[1], [5, 6, 7, 8]);
    }
}
