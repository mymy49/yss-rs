// Copyright (c) 2026 Yoon-Ki Hong
//
// This file is subject to the terms and conditions of the MIT License.
// See the file "LICENSE" in the main directory of this archive for more details.

//! ARM Cortex-M Nested Vectored Interrupt Controller (NVIC) helpers.
//!
//! Provides lightweight atomic IRQ enable/disable functions shared by
//! peripheral drivers (`Drv::enable_interrupt`) and [`crate::Mutex`].
//!
//! # Notes
//!
//! - Author: Yoon-Ki Hong

/// Enables or disables the specified external IRQ line in the Cortex-M NVIC.
///
/// Writes directly to the NVIC Interrupt Set-Enable (`ISER`, `0xE000_E100`) or
/// Interrupt Clear-Enable (`ICER`, `0xE000_E180`) register. Because both
/// registers are write-1-to-set/clear, the update is inherently atomic without
/// requiring a read-modify-write sequence.
///
/// # Arguments
///
/// * `irq` - Zero-based external IRQ number (e.g., `16` for `GPA_IRQn` on M251).
/// * `en` - `true` to enable the interrupt in NVIC, `false` to disable it.
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
#[cfg(target_arch = "arm")]
#[inline]
pub fn enable_irq(irq: u16, en: bool)
{
	const NVIC_ISER_BASE: usize = 0xE000_E100;
	const NVIC_ICER_BASE: usize = 0xE000_E180;

	let reg_idx = (irq as usize) >> 5;
	let bit_mask = 1u32 << (irq & 0x1F);

	let base = if en { NVIC_ISER_BASE } else { NVIC_ICER_BASE };
	let reg = (base + (reg_idx * 4)) as *mut u32;

	unsafe
	{
		core::ptr::write_volatile(reg, bit_mask);
		cortex_m::asm::dsb();
		cortex_m::asm::isb();
	}
}
