use super::btable::{RxBlockSize, RxEntry, TxEntry};
use super::device::MAX_ENDPOINTS;

use core::fmt::Debug;
use core::marker::PhantomData;

use usb_device::{Result, UsbError};

/// Packet memory word size in bytes (`USBSRAM` requires 32-bit word accesses, RM0444 §37.7.1).
const WORD_SIZE: usize = core::mem::size_of::<u32>();

/// Buffer descriptor table stride per endpoint (`CHEP_TXRXBD_n` + `CHEP_RXTXBD_n`).
const BTABLE_ENTRY_SIZE: usize = core::mem::size_of::<TxEntry>() + core::mem::size_of::<RxEntry>();

/// Maximum USB Full-Speed packet payload representable in 10-bit `COUNT_TX` / `COUNT_RX`
/// and `BLSIZE = 1, NUM_BLOCK = 31` (RM0444 Table 239).
const MAX_PACKET_BYTES: usize = 1023;

/// Linear bump allocator for `USBSRAM` packet buffer memory.
#[derive(Debug)]
pub(super) struct Allocator<USB> {
    total_bytes: usize,
    next_free_byte: usize,
    marker: PhantomData<USB>,
}

impl<USB> Allocator<USB> {
    pub fn new(packet_memory_bytes: usize) -> Self {
        // Reserve the leading `MAX_ENDPOINTS * 8` bytes for the buffer descriptor table.
        Self {
            total_bytes: packet_memory_bytes,
            next_free_byte: MAX_ENDPOINTS * BTABLE_ENTRY_SIZE,
            marker: PhantomData,
        }
    }

    /// Allocates a 4-byte-aligned region large enough for `num_bytes` rounded up to 32-bit words,
    /// returning its byte offset from the start of packet memory.
    pub fn alloc(&mut self, num_bytes: usize) -> Result<usize> {
        debug_assert!(self.next_free_byte.is_multiple_of(WORD_SIZE));

        let padded = num_bytes
            .checked_next_multiple_of(WORD_SIZE)
            .ok_or(UsbError::EndpointMemoryOverflow)?;
        let next_free = self
            .next_free_byte
            .checked_add(padded)
            .ok_or(UsbError::EndpointMemoryOverflow)?;
        if next_free > self.total_bytes {
            return Err(UsbError::EndpointMemoryOverflow);
        }

        let offset = self.next_free_byte;
        self.next_free_byte = next_free;

        Ok(offset)
    }
}

/// Endpoint transmit buffer backed by volatile 32-bit `USBSRAM` words.
pub(super) struct TxBuffer<USB> {
    mem: *mut u32,
    len_words: usize,
    tx_entry: *mut TxEntry,
    marker: PhantomData<USB>,
}

#[allow(unsafe_code)]
unsafe impl<USB> Send for TxBuffer<USB> {}

#[allow(unsafe_code)]
impl<USB> Debug for TxBuffer<USB> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("TxBuffer")
            .field("ptr", &self.mem)
            .field("len_words", &self.len_words)
            .field("tx_entry", &unsafe { self.tx_entry.read_volatile() })
            .finish()
    }
}

impl<USB> PartialEq for TxBuffer<USB> {
    fn eq(&self, other: &Self) -> bool {
        core::ptr::eq(self.mem, other.mem) && self.len_words == other.len_words
    }
}

#[allow(unsafe_code)]
impl<USB> TxBuffer<USB> {
    /// Allocates an `IN` packet buffer for endpoint slot `index` inside `packet_memory` and
    /// initializes its `CHEP_TXRXBD_n` descriptor entry.
    ///
    /// # Safety
    ///
    /// - `packet_memory` must point to a 4-byte-aligned writable buffer of at least
    ///   `allocator.total_bytes` bytes that outlives the returned `TxBuffer`.
    /// - `index` must be `< MAX_ENDPOINTS` and no live Rust references may alias the descriptor
    ///   entry or allocated buffer words while `TxBuffer` methods execute.
    pub unsafe fn new(
        allocator: &mut Allocator<USB>,
        index: usize,
        num_bytes: usize,
        packet_memory: *mut (),
    ) -> Result<Self> {
        if num_bytes > MAX_PACKET_BYTES {
            return Err(UsbError::Unsupported);
        }

        debug_assert!(index < MAX_ENDPOINTS);
        debug_assert!((packet_memory as usize).is_multiple_of(WORD_SIZE));

        let buffer_words = num_bytes.div_ceil(WORD_SIZE);
        let buffer_offset = allocator.alloc(num_bytes)?;
        debug_assert!(buffer_offset.is_multiple_of(WORD_SIZE));

        let tx_entry = packet_memory.cast::<TxEntry>().wrapping_add(index * 2);
        unsafe {
            tx_entry.write_volatile(TxEntry::new(buffer_offset));
        }

        let mem = packet_memory
            .cast::<u32>()
            .wrapping_add(buffer_offset / WORD_SIZE);

        Ok(Self {
            mem,
            len_words: buffer_words,
            tx_entry,
            marker: PhantomData,
        })
    }

    pub fn write(&self, data: &[u8]) -> Result<usize> {
        if data.len() > self.len_words * WORD_SIZE || data.len() > MAX_PACKET_BYTES {
            return Err(UsbError::BufferOverflow);
        }

        let (chunks, remainder) = data.as_chunks::<WORD_SIZE>();

        for (index, chunk) in chunks.iter().enumerate() {
            let word = u32::from_ne_bytes(*chunk);
            unsafe {
                self.mem.add(index).write_volatile(word);
            }
        }

        if !remainder.is_empty() {
            let mut word_bytes = [0u8; WORD_SIZE];
            word_bytes[..remainder.len()].copy_from_slice(remainder);
            let word = u32::from_ne_bytes(word_bytes);
            unsafe {
                self.mem.add(chunks.len()).write_volatile(word);
            }
        }

        unsafe {
            let mut tx = self.tx_entry.read_volatile();
            tx.set_tx_count(data.len() as u16);
            self.tx_entry.write_volatile(tx);
        }

        Ok(data.len())
    }

    #[cfg(test)]
    fn as_ptr(&self) -> *const () {
        self.mem.cast::<()>()
    }

    #[cfg(test)]
    fn len_in_bytes(&self) -> usize {
        self.len_words * WORD_SIZE
    }
}

/// Endpoint receive buffer backed by volatile 32-bit `USBSRAM` words.
pub(super) struct RxBuffer<USB> {
    mem: *mut u32,
    len_words: usize,
    rx_entry: *mut RxEntry,
    marker: PhantomData<USB>,
}

#[allow(unsafe_code)]
unsafe impl<USB> Send for RxBuffer<USB> {}

#[allow(unsafe_code)]
impl<USB> Debug for RxBuffer<USB> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("RxBuffer")
            .field("ptr", &self.mem)
            .field("len_words", &self.len_words)
            .field("rx_entry", &unsafe { self.rx_entry.read_volatile() })
            .finish()
    }
}

impl<USB> PartialEq for RxBuffer<USB> {
    fn eq(&self, other: &Self) -> bool {
        core::ptr::eq(self.mem, other.mem) && self.len_words == other.len_words
    }
}

#[allow(unsafe_code)]
impl<USB> RxBuffer<USB> {
    /// Allocates an `OUT` packet buffer for endpoint slot `index` inside `packet_memory` and
    /// initializes its `CHEP_RXTXBD_n` descriptor entry.
    ///
    /// # Safety
    ///
    /// - `packet_memory` must point to a 4-byte-aligned writable buffer of at least
    ///   `allocator.total_bytes` bytes that outlives the returned `RxBuffer`.
    /// - `index` must be `< MAX_ENDPOINTS` and no live Rust references may alias the descriptor
    ///   entry or allocated buffer words while `RxBuffer` methods execute.
    pub unsafe fn new(
        allocator: &mut Allocator<USB>,
        index: usize,
        num_bytes: usize,
        packet_memory: *mut (),
    ) -> Result<Self> {
        // RM0444 Table 239: `BLSIZE = 0, NUM_BLOCK = 0` is forbidden ("Not allowed") and
        // `COUNT_RX[9:0]` / `BLSIZE = 1, NUM_BLOCK = 31` cap USB Full-Speed payloads at 1023 bytes.
        if num_bytes == 0 || num_bytes > MAX_PACKET_BYTES {
            return Err(UsbError::Unsupported);
        }

        debug_assert!(index < MAX_ENDPOINTS);
        debug_assert!((packet_memory as usize).is_multiple_of(WORD_SIZE));

        let (block_size, alloc_blocks, alloc_bytes) = if num_bytes > 62 {
            // RM0444 Table 239: 0 blocks = 32 B, 1 block = 64 B, ..., 31 blocks = 1023 B (1024 B reserved).
            let blocks = (num_bytes - 1) / 32;
            (RxBlockSize::Size32, blocks, (blocks + 1) * 32)
        } else {
            let blocks = num_bytes.div_ceil(2);
            (RxBlockSize::Size2, blocks, blocks * 2)
        };

        let buffer_words = alloc_bytes.div_ceil(WORD_SIZE);
        let buffer_offset = allocator.alloc(alloc_bytes)?;
        debug_assert!(buffer_offset.is_multiple_of(WORD_SIZE));

        let rx_entry = packet_memory.cast::<RxEntry>().wrapping_add(index * 2 + 1);
        unsafe {
            rx_entry.write_volatile(RxEntry::new(buffer_offset, block_size, alloc_blocks));
        }

        let mem = packet_memory
            .cast::<u32>()
            .wrapping_add(buffer_offset / WORD_SIZE);

        Ok(Self {
            mem,
            len_words: buffer_words,
            rx_entry,
            marker: PhantomData,
        })
    }

    pub fn read(&self, data: &mut [u8]) -> Result<usize> {
        let rx = unsafe { self.rx_entry.read_volatile() };
        let bytes_read = rx.rx_count() as usize;
        if bytes_read > data.len() || bytes_read > self.len_words * WORD_SIZE {
            return Err(UsbError::BufferOverflow);
        }

        let full_words = bytes_read / WORD_SIZE;
        for index in 0..full_words {
            let word = unsafe { self.mem.add(index).read_volatile() };
            data[index * WORD_SIZE..(index + 1) * WORD_SIZE].copy_from_slice(&word.to_ne_bytes());
        }

        let remainder = bytes_read % WORD_SIZE;
        if remainder != 0 {
            let word = unsafe { self.mem.add(full_words).read_volatile() };
            let word_bytes = word.to_ne_bytes();
            data[full_words * WORD_SIZE..bytes_read].copy_from_slice(&word_bytes[..remainder]);
        }

        Ok(bytes_read)
    }

    #[cfg(test)]
    fn as_ptr(&self) -> *const () {
        self.mem.cast::<()>()
    }

    #[cfg(test)]
    fn len_in_bytes(&self) -> usize {
        self.len_words * WORD_SIZE
    }
}

#[cfg(test)]
#[allow(unsafe_code)]
mod test {
    use super::*;

    const MEMORY_SIZE: usize = 2048;
    const BTABLE_SIZE: usize = MAX_ENDPOINTS * BTABLE_ENTRY_SIZE;

    #[repr(C, align(4))]
    struct AlignedMemory([u8; MEMORY_SIZE]);

    impl AlignedMemory {
        const fn new() -> Self {
            Self([0u8; MEMORY_SIZE])
        }

        fn as_mut_ptr(&mut self) -> *mut () {
            self.0.as_mut_ptr().cast::<()>()
        }
    }

    #[test]
    fn test_allocations() {
        let mut allocator = Allocator::<()>::new(MEMORY_SIZE);

        let buffer1 = allocator.alloc(5);
        assert_eq!(buffer1, Ok(BTABLE_SIZE));

        let buffer2 = allocator.alloc(470);
        assert_eq!(buffer2, Ok(BTABLE_SIZE + 8));

        let buffer3 = allocator.alloc(30);
        assert_eq!(buffer3, Ok(BTABLE_SIZE + 480));
    }

    #[test]
    fn test_allocations_overflow() {
        let mut allocator = Allocator::<()>::new(MEMORY_SIZE);

        // Buffer descriptor table takes 64 bytes, allocations another 1504 bytes.
        // 2048 - 64 - 1000 - 504 = 480, third allocation of 481 (padded to 484) must overflow.
        allocator
            .alloc(1000)
            .expect("allocation unexpectedly failed");
        allocator
            .alloc(501)
            .expect("allocation unexpectedly failed");

        assert_eq!(
            allocator.alloc(481),
            Err(UsbError::EndpointMemoryOverflow),
            "allocation didn't overflow"
        );
        assert_eq!(
            allocator.alloc(usize::MAX),
            Err(UsbError::EndpointMemoryOverflow)
        );

        let buffer = allocator.alloc(480);
        assert_eq!(buffer, Ok(BTABLE_SIZE + 1000 + 504));

        // Zero free bytes left; even a 1-byte allocation must fail rather than spill past 2048.
        assert_eq!(allocator.alloc(1), Err(UsbError::EndpointMemoryOverflow));
    }

    #[test]
    fn test_buffer_size_bounds() {
        let mut memory = AlignedMemory::new();
        let packet_memory = memory.as_mut_ptr();
        let mut allocator = Allocator::<()>::new(MEMORY_SIZE);

        // Zero-length RxBuffer is forbidden by RM0444 Table 239 (`BLSIZE = 0, NUM_BLOCK = 0`).
        assert_eq!(
            unsafe { RxBuffer::new(&mut allocator, 0, 0, packet_memory) },
            Err(UsbError::Unsupported)
        );
        // Payloads > 1023 exceed 10-bit `COUNT_RX` / `COUNT_TX` and `NUM_BLOCK[4:0]`.
        assert_eq!(
            unsafe { RxBuffer::new(&mut allocator, 0, 1024, packet_memory) },
            Err(UsbError::Unsupported)
        );
        assert_eq!(
            unsafe { RxBuffer::new(&mut allocator, 0, usize::MAX, packet_memory) },
            Err(UsbError::Unsupported)
        );
        assert_eq!(
            unsafe { TxBuffer::new(&mut allocator, 0, 1024, packet_memory) },
            Err(UsbError::Unsupported)
        );
    }

    #[test]
    fn test_tx_buffer_allocations() {
        let mut memory = AlignedMemory::new();
        let packet_memory = memory.as_mut_ptr();
        let btable_start = packet_memory.cast::<TxEntry>();
        let alloc_start = btable_start.wrapping_add(MAX_ENDPOINTS * 2).cast::<()>() as *const ();
        let mut allocator = Allocator::<()>::new(MEMORY_SIZE);

        let buffer1 = unsafe { TxBuffer::new(&mut allocator, 0, 5, packet_memory).unwrap() };
        assert_eq!(buffer1.as_ptr(), alloc_start);
        assert_eq!(buffer1.len_in_bytes(), 8);
        assert_eq!(buffer1.tx_entry, btable_start);

        let buffer2 = unsafe { TxBuffer::new(&mut allocator, 2, 470, packet_memory).unwrap() };
        assert_eq!(buffer2.as_ptr(), alloc_start.wrapping_byte_add(8));
        assert_eq!(buffer2.len_in_bytes(), 472);
        assert_eq!(buffer2.tx_entry, btable_start.wrapping_add(4));

        let buffer3 = unsafe { TxBuffer::new(&mut allocator, 1, 59, packet_memory).unwrap() };
        assert_eq!(buffer3.as_ptr(), alloc_start.wrapping_byte_add(8 + 472));
        assert_eq!(buffer3.len_in_bytes(), 60);
        assert_eq!(buffer3.tx_entry, btable_start.wrapping_add(2));

        let buffer4 = unsafe { TxBuffer::new(&mut allocator, 3, 600, packet_memory).unwrap() };
        assert_eq!(
            buffer4.as_ptr(),
            alloc_start.wrapping_byte_add(8 + 472 + 60)
        );
        assert_eq!(buffer4.len_in_bytes(), 600);
        assert_eq!(buffer4.tx_entry, btable_start.wrapping_add(6));
    }

    #[test]
    fn test_tx_buffer_allocations_overflow() {
        let mut memory = AlignedMemory::new();
        let packet_memory = memory.as_mut_ptr();
        let btable_start = packet_memory.cast::<TxEntry>();
        let alloc_start = btable_start.wrapping_add(MAX_ENDPOINTS * 2).cast::<()>() as *const ();
        let mut allocator = Allocator::<()>::new(MEMORY_SIZE);

        unsafe {
            TxBuffer::new(&mut allocator, 0, 1023, packet_memory)
                .expect("allocation unexpectedly failed");
            TxBuffer::new(&mut allocator, 1, 512, packet_memory)
                .expect("allocation unexpectedly failed");
        }

        let alloc_result = unsafe { TxBuffer::new(&mut allocator, 3, 449, packet_memory) };
        assert_eq!(
            alloc_result,
            Err(UsbError::EndpointMemoryOverflow),
            "allocation didn't overflow"
        );

        let buffer = unsafe { TxBuffer::new(&mut allocator, 3, 448, packet_memory).unwrap() };
        assert_eq!(buffer.as_ptr(), alloc_start.wrapping_byte_add(1024 + 512));
        assert_eq!(buffer.len_in_bytes(), 448);
        assert_eq!(buffer.tx_entry, btable_start.wrapping_add(6));
    }

    #[test]
    fn test_rx_buffer_allocations() {
        let mut memory = AlignedMemory::new();
        let packet_memory = memory.as_mut_ptr();
        let btable_start = packet_memory.cast::<RxEntry>();
        let alloc_start = btable_start.wrapping_add(MAX_ENDPOINTS * 2).cast::<()>() as *const ();
        let mut allocator = Allocator::<()>::new(MEMORY_SIZE);

        let buffer1 = unsafe { RxBuffer::new(&mut allocator, 0, 5, packet_memory).unwrap() };
        assert_eq!(buffer1.as_ptr(), alloc_start);
        assert_eq!(buffer1.len_in_bytes(), 8);
        assert_eq!(buffer1.rx_entry, btable_start.wrapping_add(1));

        let buffer2 = unsafe { RxBuffer::new(&mut allocator, 2, 470, packet_memory).unwrap() };
        assert_eq!(buffer2.as_ptr(), alloc_start.wrapping_byte_add(8));
        assert_eq!(buffer2.len_in_bytes(), 480);
        assert_eq!(buffer2.rx_entry, btable_start.wrapping_add(5));

        let buffer3 = unsafe { RxBuffer::new(&mut allocator, 1, 62, packet_memory).unwrap() };
        assert_eq!(buffer3.as_ptr(), alloc_start.wrapping_byte_add(8 + 480));
        assert_eq!(buffer3.len_in_bytes(), 64);
        assert_eq!(buffer3.rx_entry, btable_start.wrapping_add(3));

        let buffer4 = unsafe { RxBuffer::new(&mut allocator, 1, 63, packet_memory).unwrap() };
        assert_eq!(
            buffer4.as_ptr(),
            alloc_start.wrapping_byte_add(8 + 480 + 64)
        );
        assert_eq!(buffer4.len_in_bytes(), 64);
        assert_eq!(buffer4.rx_entry, btable_start.wrapping_add(3));

        let buffer5 = unsafe { RxBuffer::new(&mut allocator, 3, 576, packet_memory).unwrap() };
        assert_eq!(
            buffer5.as_ptr(),
            alloc_start.wrapping_byte_add(8 + 480 + 64 + 64)
        );
        assert_eq!(buffer5.len_in_bytes(), 576);
        assert_eq!(buffer5.rx_entry, btable_start.wrapping_add(7));
    }

    #[test]
    fn test_rx_buffer_allocations_overflow() {
        let mut memory = AlignedMemory::new();
        let packet_memory = memory.as_mut_ptr();
        let btable_start = packet_memory.cast::<RxEntry>();
        let alloc_start = btable_start.wrapping_add(MAX_ENDPOINTS * 2).cast::<()>() as *const ();
        let mut allocator = Allocator::<()>::new(MEMORY_SIZE);

        unsafe {
            RxBuffer::new(&mut allocator, 0, 1000, packet_memory)
                .expect("allocation unexpectedly failed");
            RxBuffer::new(&mut allocator, 1, 501, packet_memory)
                .expect("allocation unexpectedly failed");
        }

        let alloc_result = unsafe { RxBuffer::new(&mut allocator, 3, 449, packet_memory) };
        assert_eq!(
            alloc_result,
            Err(UsbError::EndpointMemoryOverflow),
            "allocation didn't overflow"
        );

        let buffer = unsafe { RxBuffer::new(&mut allocator, 3, 448, packet_memory).unwrap() };
        assert_eq!(buffer.as_ptr(), alloc_start.wrapping_byte_add(1024 + 512));
        assert_eq!(buffer.len_in_bytes(), 448);
        assert_eq!(buffer.rx_entry, btable_start.wrapping_add(7));
    }

    #[test]
    fn test_tx_buffer_writes() {
        let mut memory = AlignedMemory::new();
        let device_memory = memory.as_mut_ptr();
        let tx_entry = device_memory.cast::<TxEntry>();
        let alloc_ptr = device_memory.cast::<u8>().wrapping_add(BTABLE_SIZE);
        let alloc_len = MEMORY_SIZE - BTABLE_SIZE;

        let mut allocator = Allocator::<()>::new(MEMORY_SIZE);
        let buffer = unsafe { TxBuffer::new(&mut allocator, 0, 1023, device_memory).unwrap() };

        let mut pattern = [0u8; MEMORY_SIZE];
        for (i, byte) in pattern.iter_mut().enumerate() {
            *byte = ((i % 255) + 1) as u8;
        }

        for length in 0..=1023 {
            unsafe {
                core::ptr::write_bytes(alloc_ptr, 0, alloc_len);
            }
            let data = &pattern[..length];
            let bytes_written = buffer.write(data);

            assert_eq!(bytes_written, Ok(length));
            assert_eq!(
                unsafe { tx_entry.read_volatile() }.tx_count(),
                length as u16
            );

            let written = unsafe { core::slice::from_raw_parts(alloc_ptr, length) };
            assert_eq!(written, data);
        }

        assert_eq!(
            buffer.write(&pattern[..1025]),
            Err(UsbError::BufferOverflow)
        );
    }

    #[test]
    fn test_rx_buffer_reads() {
        let mut memory = AlignedMemory::new();
        let device_memory = memory.as_mut_ptr();
        let rx_entry = device_memory.cast::<RxEntry>().wrapping_add(1);
        let alloc_ptr = device_memory.cast::<u8>().wrapping_add(BTABLE_SIZE);
        let alloc_len = MEMORY_SIZE - BTABLE_SIZE;

        let mut allocator = Allocator::<()>::new(MEMORY_SIZE);
        let buffer = unsafe { RxBuffer::new(&mut allocator, 0, 1023, device_memory).unwrap() };
        let mut rx_entry_value = unsafe { rx_entry.read_volatile() };

        for i in 0..alloc_len {
            unsafe {
                alloc_ptr.add(i).write_volatile(((i % 255) + 1) as u8);
            }
        }

        for length in 0..=1023 {
            rx_entry_value.set_rx_count(length as u32);
            unsafe {
                rx_entry.write_volatile(rx_entry_value);
            }

            let mut data = [0u8; 1024];
            let bytes_read = buffer.read(&mut data);

            assert_eq!(bytes_read, Ok(length));
            let expected = unsafe { core::slice::from_raw_parts(alloc_ptr, length) };
            assert_eq!(&data[..length], expected);
        }

        rx_entry_value.set_rx_count(117);
        unsafe {
            rx_entry.write_volatile(rx_entry_value);
        }
        let mut data = [0u8; 116];
        assert_eq!(buffer.read(&mut data), Err(UsbError::BufferOverflow));
    }
}
