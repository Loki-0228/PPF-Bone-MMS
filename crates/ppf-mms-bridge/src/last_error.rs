use std::ffi::{c_char, CString};
use std::ptr;

#[cfg(not(all(windows, target_env = "msvc")))]
mod storage {
    use super::*;
    use std::cell::RefCell;

    thread_local! { static ERROR: RefCell<Option<CString>> = const { RefCell::new(None) }; }

    pub(super) fn replace(text: Option<CString>) {
        ERROR.with(|slot| *slot.borrow_mut() = text);
    }

    pub(super) fn get() -> *const c_char {
        ERROR.with(|slot| {
            slot.borrow()
                .as_ref()
                .map_or(ptr::null(), |text| text.as_ptr())
        })
    }
}

#[cfg(all(windows, target_env = "msvc"))]
mod storage {
    use super::*;
    use std::cell::Cell;
    use std::ffi::c_void;
    use std::sync::OnceLock;

    // The Rust TLS destructor list itself allocates on the process heap.
    // A Windows FLS destructor receives each caller's actual string even
    // when the unloading thread releases the slot on its behalf.
    static SLOT: OnceLock<u32> = OnceLock::new();
    const INVALID: u32 = u32::MAX;
    thread_local! { static FAILED: Cell<bool> = const { Cell::new(false) }; }

    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn FlsAlloc(callback: unsafe extern "system" fn(*mut c_void)) -> u32;
        fn FlsFree(slot: u32) -> i32;
        fn FlsGetValue(slot: u32) -> *mut c_void;
        fn FlsSetValue(slot: u32, value: *mut c_void) -> i32;
    }
    unsafe extern "C" {
        fn atexit(handler: extern "C" fn()) -> i32;
    }

    unsafe extern "system" fn free(value: *mut c_void) {
        if !value.is_null() {
            drop(CString::from_raw(value.cast()));
        }
    }

    extern "C" fn unload() {
        if let Some(&slot) = SLOT.get() {
            unsafe { FlsFree(slot) };
        }
    }

    pub(super) fn replace(text: Option<CString>) {
        if text.is_none() && SLOT.get().is_none() {
            return;
        }
        let slot = *SLOT.get_or_init(|| unsafe {
            let slot = FlsAlloc(free);
            if slot != INVALID && atexit(unload) != 0 {
                FlsFree(slot);
                return INVALID;
            }
            slot
        });
        let has_error = text.is_some();
        let stored = slot != INVALID
            && unsafe {
                let previous = FlsGetValue(slot);
                let value = text.map_or(ptr::null_mut::<c_void>(), |text| text.into_raw().cast());
                if FlsSetValue(slot, value) != 0 {
                    free(previous);
                    true
                } else {
                    free(value);
                    false
                }
            };
        FAILED.set(has_error && !stored);
    }

    pub(super) fn get() -> *const c_char {
        if FAILED.get() {
            return c"bridge error (diagnostic storage unavailable)".as_ptr();
        }
        match SLOT.get() {
            Some(&slot) if slot != INVALID => unsafe { FlsGetValue(slot).cast() },
            _ => ptr::null(),
        }
    }
}

pub(super) fn get() -> *const c_char {
    storage::get()
}

pub(super) fn set_error(message: impl Into<String>) {
    storage::replace(CString::new(message.into().replace('\0', " ")).ok());
}

pub(super) fn clear_error() {
    storage::replace(None);
}
