// Copyright (c) 2026 Yoon-Ki Hong
//
// This file is subject to the terms and conditions of the MIT License.
// See the file "LICENSE" in the main directory of this archive for more details.

//! Default minimal support package (MSP) for `no_std` targets.
//!
//! Provides a simple infinite-loop panic handler when no custom panic handler is supplied.
//!
//! # Notes
//!
//! - Author: Yoon-Ki Hong

use core::panic::PanicInfo;

/// Default `no_std` panic handler that halts execution in an infinite loop.
///
/// # Arguments
///
/// * `_info` - Panic location and payload information (unused).
#[panic_handler]
fn panic(_info: &PanicInfo) -> !
{
	// Halt the processor indefinitely on unrecoverable panic.
	loop {}
}
