//! The Windows C ABI owns every Rust allocation it publishes. Rayon and its
//! epoch collector also keep process-lifetime caches. Give this load of the
//! bridge its own growable heap so unloading releases those caches as well.
use std::alloc::{GlobalAlloc, Layout};
use std::ffi::c_void;
use std::ptr;
use std::sync::atomic::{AtomicBool, AtomicPtr, Ordering};

#[link(name = "kernel32")]
unsafe extern "system" {
    fn HeapCreate(options: u32, initial_size: usize, maximum_size: usize) -> *mut c_void;
    fn HeapDestroy(heap: *mut c_void) -> i32;
    fn HeapAlloc(heap: *mut c_void, flags: u32, size: usize) -> *mut u8;
    fn HeapReAlloc(heap: *mut c_void, flags: u32, ptr: *mut u8, size: usize) -> *mut u8;
    fn HeapFree(heap: *mut c_void, flags: u32, ptr: *mut u8) -> i32;
}

static HEAP: AtomicPtr<c_void> = AtomicPtr::new(ptr::null_mut());
static EXPLICIT_UNLOAD: AtomicBool = AtomicBool::new(false);
const HEAP_ALIGNMENT: usize = 16; // MEMORY_ALLOCATION_ALIGNMENT on Win64
const HEAP_ZERO_MEMORY: u32 = 8;

struct DllHeap;

#[global_allocator]
static ALLOCATOR: DllHeap = DllHeap;

impl DllHeap {
    fn handle() -> *mut c_void {
        let heap = HEAP.load(Ordering::Acquire);
        if !heap.is_null() {
            return heap;
        }
        let new = unsafe { HeapCreate(0, 0, 0) };
        if new.is_null() {
            return new;
        }
        match HEAP.compare_exchange(ptr::null_mut(), new, Ordering::AcqRel, Ordering::Acquire) {
            Ok(_) => new,
            Err(existing) => {
                unsafe { HeapDestroy(new) };
                existing
            }
        }
    }

    unsafe fn allocate(layout: Layout, flags: u32) -> *mut u8 {
        let heap = Self::handle();
        if heap.is_null() {
            return ptr::null_mut();
        }
        if layout.align() <= HEAP_ALIGNMENT {
            return HeapAlloc(heap, flags, layout.size());
        }
        // For over-aligned buffers the base pointer fits directly before
        // the aligned result. HeapAlloc already aligns base to a pointer.
        let Some(size) = layout.size().checked_add(layout.align()) else {
            return ptr::null_mut();
        };
        let base = HeapAlloc(heap, flags, size);
        if base.is_null() {
            return base;
        }
        let offset = layout.align() - (base as usize & (layout.align() - 1));
        let aligned = base.add(offset);
        aligned.cast::<*mut u8>().sub(1).write(base);
        aligned
    }
}

unsafe impl GlobalAlloc for DllHeap {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        Self::allocate(layout, 0)
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        Self::allocate(layout, HEAP_ZERO_MEMORY)
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        let base = if layout.align() <= HEAP_ALIGNMENT {
            ptr
        } else {
            ptr.cast::<*mut u8>().sub(1).read()
        };
        HeapFree(HEAP.load(Ordering::Acquire), 0, base);
    }

    unsafe fn realloc(&self, old: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        if layout.align() <= HEAP_ALIGNMENT {
            return HeapReAlloc(HEAP.load(Ordering::Acquire), 0, old, size);
        }
        let new = self.alloc(Layout::from_size_align_unchecked(size, layout.align()));
        if !new.is_null() {
            ptr::copy_nonoverlapping(old, new, layout.size().min(size));
            self.dealloc(old, layout);
        }
        new
    }
}

// MSVC's CRT invokes the user DllMain after CRT startup and before CRT
// teardown. Register once at attach so later Rust exit handlers finish first.
// Windows reclaims the process at termination, when its heaps may be locked.
#[no_mangle]
unsafe extern "system" fn DllMain(_: *mut c_void, reason: u32, reserved: *mut c_void) -> i32 {
    match reason {
        1 => {
            unsafe extern "C" {
                fn atexit(handler: extern "C" fn()) -> i32;
            }
            i32::from(atexit(release_heap) == 0)
        }
        0 => {
            EXPLICIT_UNLOAD.store(reserved.is_null(), Ordering::Release);
            1
        }
        _ => 1,
    }
}

extern "C" fn release_heap() {
    if !EXPLICIT_UNLOAD.load(Ordering::Acquire) {
        return;
    }
    let heap = HEAP.swap(ptr::null_mut(), Ordering::AcqRel);
    if !heap.is_null() {
        unsafe { HeapDestroy(heap) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn preserves_alignment_and_contents_when_resizing() {
        for align in [1, HEAP_ALIGNMENT, 32, 256, 4096] {
            unsafe {
                let initial = Layout::from_size_align(37, align).unwrap();
                let ptr = ALLOCATOR.alloc_zeroed(initial);
                assert!(!ptr.is_null() && ptr as usize % align == 0);
                assert!(std::slice::from_raw_parts(ptr, initial.size()).iter().all(|&v| v == 0));
                ptr.write_bytes(0xa5, initial.size());
                let grown = Layout::from_size_align(8000, align).unwrap();
                let ptr = ALLOCATOR.realloc(ptr, initial, grown.size());
                assert!(!ptr.is_null() && ptr as usize % align == 0);
                assert!(std::slice::from_raw_parts(ptr, initial.size()).iter().all(|&v| v == 0xa5));
                let small = Layout::from_size_align(1, align).unwrap();
                let ptr = ALLOCATOR.realloc(ptr, grown, small.size());
                assert!(!ptr.is_null() && ptr as usize % align == 0 && *ptr == 0xa5);
                ALLOCATOR.dealloc(ptr, small);
            }
        }
    }
}
