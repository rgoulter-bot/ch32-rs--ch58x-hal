// Cells for state shared with the USB interrupt handler.
// DmaBuf backs the endpoint buffers used for DMA transfers, while IsrOwned holds
// the values that the interrupt mutates.

use core::cell::UnsafeCell;

// A DMA buffer holds N bytes with four-byte alignment,
// as required by the USB DMA engine.
#[repr(align(4))]
pub struct DmaBuf<const N: usize> {
    inner: UnsafeCell<[u8; N]>,
}

impl<const N: usize> DmaBuf<N> {
    // A buffer is created from the given initial bytes.
    pub const fn new(bytes: [u8; N]) -> Self {
        Self {
            inner: UnsafeCell::new(bytes),
        }
    }

    // The buffer address is returned as a byte pointer for DMA register programming.
    pub fn as_ptr(&self) -> *const u8 {
        self.inner.get().cast::<u8>() as *const u8
    }

    // Shared access to the buffer contents is returned as a slice.
    // SAFETY: The caller must guarantee that no mutable borrow exists
    // and that no DMA write overlaps the borrow.
    pub unsafe fn as_slice(&self) -> &[u8] {
        // SAFETY: Caller guarantees shared access is exclusive against writes.
        unsafe {
            core::slice::from_raw_parts(self.inner.get().cast::<u8>() as *const u8, N)
        }
    }

    // Exclusive access to the buffer contents is returned as a mutable slice.
    // SAFETY: The caller must guarantee that no other borrow exists
    // and that no DMA access overlaps the borrow.
    pub unsafe fn as_mut_slice(&self) -> &mut [u8] {
        // SAFETY: Caller guarantees exclusive access against all other uses.
        unsafe { core::slice::from_raw_parts_mut(self.inner.get().cast::<u8>(), N) }
    }

    // The leading bytes of the buffer are overwritten with the source bytes,
    // and the call panics when the source is longer than the buffer.
    // SAFETY: The caller must guarantee exclusive access for the copy duration
    // and that no DMA access overlaps the copy.
    pub unsafe fn copy_from_slice(&self, src: &[u8]) {
        assert!(src.len() <= N);
        // SAFETY: Caller guarantees exclusive access against all other uses.
        let dst = unsafe { &mut *self.inner.get() };
        dst[..src.len()].copy_from_slice(src);
    }
}

// Shared references are safe to share across threads because they expose
// only raw pointers or guarded borrows, while the caller upholds exclusive access
// for every unsafe method.
unsafe impl<const N: usize> Sync for DmaBuf<N> {}

// Moving the buffer across threads transfers ownership of its bytes,
// and no shared reference outlives the move.
unsafe impl<const N: usize> Send for DmaBuf<N> {}

// A cell holds one value that the interrupt handler mutates,
// with access guarded by the caller's interrupt discipline.
pub struct IsrOwned<T> {
    inner: UnsafeCell<T>,
}

impl<T> IsrOwned<T> {
    // A cell is created holding the given value.
    pub const fn new(value: T) -> Self {
        Self {
            inner: UnsafeCell::new(value),
        }
    }

    // Shared access to the value is returned.
    // SAFETY: The caller must guarantee that no mutable access happens concurrently,
    // and it must restrict mutation to the interrupt or to code before interrupts enable.
    pub unsafe fn get(&self) -> &T {
        // SAFETY: Caller guarantees shared access is exclusive against writes.
        unsafe { &*self.inner.get() }
    }

    // Exclusive access to the value is returned.
    // SAFETY: The caller must guarantee that no other borrow exists,
    // and it must restrict access to the interrupt or to code before interrupts enable.
    pub unsafe fn get_mut(&self) -> &mut T {
        // SAFETY: Caller guarantees exclusive access against all other uses.
        unsafe { &mut *self.inner.get() }
    }

    // The cell is overwritten with the given value.
    // SAFETY: The caller must guarantee that no other borrow exists,
    // and it must restrict access to the interrupt or to code before interrupts enable.
    pub unsafe fn set(&self, value: T) {
        // SAFETY: Caller guarantees exclusive access against all other uses.
        unsafe { *self.inner.get() = value; }
    }
}

// Shared references are safe to share across threads because they expose only
// guarded borrows, while the caller upholds exclusive access for every unsafe method.
unsafe impl<T> Sync for IsrOwned<T> where T: Send {}

// Moving the cell across threads transfers ownership of its inner value,
// and no shared reference outlives the move.
unsafe impl<T> Send for IsrOwned<T> where T: Send {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dma_buf_holds_initial_bytes() {
        // Assemble: Initialize the DMA buffer with known bytes.
        let buf = DmaBuf::new([1u8, 2, 3, 4]);

        // Act: Reads the shared slice.
        let view = unsafe { buf.as_slice() };

        // Assert: Slice matches the initial bytes.
        assert_eq!(view, &[1, 2, 3, 4]);
    }

    #[test]
    fn dma_buf_ptr_matches_slice_address() {
        // Assemble: Initialize the DMA buffer with known bytes.
        let buf = DmaBuf::new([0u8; 8]);

        // Act: Reads the raw pointer and the slice pointer.
        let ptr = buf.as_ptr() as usize;
        let slice_addr = unsafe { buf.as_slice() }.as_ptr() as usize;

        // Assert: Both addresses match and align to four bytes.
        assert_eq!(ptr, slice_addr);
        assert_eq!(ptr % 4, 0);
    }

    #[test]
    fn dma_buf_mut_slice_writes_bytes() {
        // Assemble: Zeroed buffer.
        let buf = DmaBuf::new([0u8; 4]);

        // Act: Writes through the mutable slice.
        let slice = unsafe { buf.as_mut_slice() };
        slice[0] = 0xAA;
        slice[3] = 0x55;

        // Assert: Shared view shows the writes.
        let view = unsafe { buf.as_slice() };
        assert_eq!(view, &[0xAA, 0, 0, 0x55]);
    }

    #[test]
    fn dma_buf_copy_writes_prefix() {
        // Assemble: Zeroed buffer and source bytes.
        let buf = DmaBuf::new([0u8; 8]);
        let src = [1u8, 2, 3];

        // Act: Copies the source into the buffer.
        unsafe { buf.copy_from_slice(&src) };

        // Assert: Prefix matches source and tail stays zero.
        let view = unsafe { buf.as_slice() };
        assert_eq!(view, &[1, 2, 3, 0, 0, 0, 0, 0]);
    }

    #[test]
    fn dma_buf_copy_supports_split_ranges() {
        // Assemble: Zeroed buffer.
        let buf = DmaBuf::new([0u8; 8]);

        // Act: Splits the mutable slice and writes each half.
        let slice = unsafe { buf.as_mut_slice() };
        let (head, tail) = slice.split_at_mut(4);
        head.copy_from_slice(&[1, 2, 3, 4]);
        tail.copy_from_slice(&[5, 6, 7, 8]);

        // Assert: Shared view shows both halves.
        let view = unsafe { buf.as_slice() };
        assert_eq!(view, &[1, 2, 3, 4, 5, 6, 7, 8]);
    }

    #[test]
    fn isr_owned_get_returns_value() {
        // Assemble: Cell with a known value.
        let cell = IsrOwned::new(0x12u8);

        // Act: Reads through the shared reference.
        let value = unsafe { *cell.get() };

        // Assert: Value matches the initial value.
        assert_eq!(value, 0x12);
    }

    #[test]
    fn isr_owned_set_stores_value() {
        // Assemble: Cell with zero.
        let cell = IsrOwned::new(0u8);

        // Act: Stores a new value.
        unsafe { cell.set(0xAB) };

        // Assert: Readback matches the stored value.
        let value = unsafe { *cell.get() };
        assert_eq!(value, 0xAB);
    }

    #[test]
    fn isr_owned_mut_updates_in_place() {
        // Assemble: Cell with a counter value.
        let cell = IsrOwned::new(10u16);

        // Act: Mutates through exclusive access.
        unsafe { *cell.get_mut() += 5 };

        // Assert: Value reflects the update.
        let value = unsafe { *cell.get() };
        assert_eq!(value, 15);
    }

    #[test]
    fn isr_owned_supports_method_calls() {
        // Assemble: Cell with report-like state.
        struct Counter {
            count: u8,
        }
        impl Counter {
            const fn new() -> Self {
                Self { count: 0 }
            }
            fn inc(&mut self) {
                self.count += 1;
            }
            fn get(&self) -> u8 {
                self.count
            }
        }
        let cell = IsrOwned::new(Counter::new());

        // Act: Mutates through exclusive access and reads through shared access.
        unsafe { cell.get_mut() }.inc();
        let value = unsafe { cell.get() }.get();

        // Assert: Value reflects one increment.
        assert_eq!(value, 1);
    }

    #[test]
    fn isr_owned_holds_slice_reference() {
        // Assemble: Cell with an empty slice and static data.
        static DATA: [u8; 4] = [1, 2, 3, 4];
        let cell: IsrOwned<&'static [u8]> = IsrOwned::new(&[]);

        // Act: Stores the full slice and advances past two bytes.
        unsafe { cell.set(&DATA[..]) };
        let cur = unsafe { *cell.get() };
        let next = &cur[2..];
        unsafe { cell.set(next) };

        // Assert: Remaining slice matches the tail.
        let value = unsafe { *cell.get() };
        assert_eq!(value, &[3, 4]);
    }
}
