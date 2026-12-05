// Copyright (c) 2026 Yoon-Ki Hong
//
// This file is subject to the terms and conditions of the MIT License.
// See the file "LICENSE" in the main directory of this archive for more details.

//! Global dynamic heap allocator for the YSS kernel.
//!
//! Configures [`embedded_alloc::LlffHeap`] as the crate's `#[global_allocator]`
//! and claims all remaining RAM between the end of `.data`/`.bss` (`__sheap`)
//! and the bottom of the Handler-mode stack (MSP).
//!
//! # Notes
//!
//! - Author: Yoon-Ki Hong

use embedded_alloc::LlffHeap as Heap;

use crate::{YSS_MSP_SIZE, YSS_PSP_SIZE, _stack_start};

/// Global heap allocator instance used by `alloc` collections and dynamic stack allocation.
#[global_allocator]
static HEAP: Heap = Heap::empty();

/// Initializes the global heap using all remaining RAM between `__sheap` and the bottom of MSP.
///
/// Calculates the available region from `cortex_m_rt::heap_start()` (aligned up to 8 bytes)
/// to `_stack_start - YSS_PSP_SIZE - YSS_MSP_SIZE` and passes it to [`HEAP`].
///
/// # Memory Layout
///
/// ```text
/// RAM start  -> .data / .bss
/// __sheap    -> Heap start (aligned up to 8 bytes)
/// ...        -> Dynamic heap region
/// heap_end   -> Bottom of MSP (_stack_start - YSS_PSP_SIZE - YSS_MSP_SIZE)
/// ...        -> MSP (YSS_MSP_SIZE)
/// ...        -> PSP (YSS_PSP_SIZE)
/// RAM end    -> _stack_start
/// ```
///
/// # Panics
///
/// Panics if `YSS_PSP_SIZE + YSS_MSP_SIZE` exceeds RAM or if no RAM remains for the heap.
///
/// # Notes
///
/// - Must be called once during startup after `setup_stack()` and before any dynamic allocation.
/// - Author: Yoon-Ki Hong
pub(crate) fn initialize()
{
	// Align the linker-provided heap start symbol (__sheap) up to an 8-byte boundary.
	let raw_start = cortex_m_rt::heap_start() as usize;
	let heap_start = (raw_start + 7) & !7;

	// Reserve PSP and MSP at the top of RAM; everything below MSP is available for the heap.
	let stack_top = core::ptr::addr_of!(_stack_start) as usize;
	let reserved_stack = (YSS_PSP_SIZE as usize) + (YSS_MSP_SIZE as usize);
	let heap_end = stack_top
		.checked_sub(reserved_stack)
		.expect("YSS_PSP_SIZE + YSS_MSP_SIZE exceeds available RAM");

	// Ensure a positive heap region remains after static data and stack reservations.
	assert!(heap_end > heap_start, "Not enough RAM remaining for heap");
	let heap_size = heap_end - heap_start;

	unsafe
	{
		// SAFETY: This region lies strictly between __sheap and the bottom of MSP,
		// is 8-byte aligned, and initialize() is called once during kernel startup.
		HEAP.init(heap_start, heap_size);
	}
}
