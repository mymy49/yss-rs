// Copyright (c) 2026 Yoon-Ki Hong
//
// This file is subject to the terms and conditions of the MIT License.
// See the file "LICENSE" in the main directory of this archive for more details.

//! MCU-independent peripheral driver traits and base driver abstractions for YSS.
//!
//! Defines the [`crate::drv::Drv`] base trait (combining [`crate::Mutex`] synchronization with
//! peripheral clock, interrupt, and reset hooks), [`crate::drv::DrvGuard`] for compile-time
//! enforced locking, and peripheral-specific sub-traits such as [`crate::drv::Gpio`].
//!
//! # Notes
//!
//! - Author: Yoon-Ki Hong

use core::marker::PhantomData;

use crate::Mutex;

/// General-Purpose Input/Output (GPIO) driver abstraction.
pub mod gpio;

/// Re-exported GPIO driver trait.
pub use gpio::Gpio;

/// Hardware callback table for peripheral clock gating, NVIC control, and reset.
///
/// Corresponds to C++ `Drv::setup_t`.
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
#[derive(Copy, Clone)]
pub struct DrvSetup
{
	/// Function pointer to enable or disable the peripheral clock.
	pub clock_func: Option<fn(bool)>,
	/// Function pointer to enable or disable the peripheral NVIC interrupt.
	pub nvic_func: Option<fn(bool)>,
	/// Function pointer to assert and release peripheral hardware reset.
	pub reset_func: Option<fn()>,
	/// Function pointer to query the peripheral's current clock frequency in Hz.
	pub get_clock_func: Option<fn() -> u32>,
}

impl DrvSetup
{
	/// Empty setup table with all callbacks unset.
	pub const EMPTY: Self = Self
	{
		clock_func: None,
		nvic_func: None,
		reset_func: None,
		get_clock_func: None,
	};
}

/// Shared base state embedded in concrete peripheral driver structs.
///
/// Combines a [`Mutex`] for thread synchronization with [`DrvSetup`] hardware hooks.
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
pub struct DrvBase
{
	/// Mutex serializing exclusive operations on this peripheral.
	pub mutex: Mutex,
	/// Optional hardware clock/interrupt/reset callbacks.
	pub setup: DrvSetup,
}

impl DrvBase
{
	/// Creates a new [`DrvBase`] with the given [`DrvSetup`] callbacks.
	#[inline]
	pub const fn new(setup: DrvSetup) -> Self
	{
		Self
		{
			mutex: Mutex::new(),
			setup,
		}
	}

	/// Creates a new [`DrvBase`] with no hardware callbacks configured.
	#[inline]
	pub const fn empty() -> Self
	{
		Self::new(DrvSetup::EMPTY)
	}
}

/// RAII lock guard providing exclusive access to a [`Drv`] peripheral.
///
/// Obtained exclusively through [`Drv::lock`]. Methods that require mutex
/// protection (such as [`DrvGuard::set_as_output`]) are exposed only on this
/// guard, enforcing mutual exclusion at compile time and releasing the lock
/// automatically on drop.
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
pub struct DrvGuard<'a, D: Drv + ?Sized>
{
	driver: &'a D,
	_not_send: PhantomData<*const ()>,
}

impl<'a, D: Drv + ?Sized> DrvGuard<'a, D>
{
	/// Returns a shared reference to the underlying locked driver.
	#[inline]
	pub fn inner(&self) -> &'a D
	{
		self.driver
	}
}

impl<D: Drv + ?Sized> Drop for DrvGuard<'_, D>
{
	#[inline]
	fn drop(&mut self)
	{
		self.driver.drv().mutex.unlock();
	}
}

/// Base trait for all YSS peripheral drivers (corresponds to C++ `class Drv : public Mutex`).
///
/// Concrete drivers only need to implement [`Drv::drv`] returning a reference to their
/// embedded [`DrvBase`]; locking, clock control, interrupt control, and reset methods
/// are provided automatically.
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
pub trait Drv
{
	/// Returns a reference to this driver's embedded [`DrvBase`].
	fn drv(&self) -> &DrvBase;

	/// Acquires the driver's [`Mutex`] and returns a [`DrvGuard`] that unlocks on drop.
	#[inline]
	fn lock(&self) -> DrvGuard<'_, Self>
	{
		self.drv().mutex.lock();
		DrvGuard
		{
			driver: self,
			_not_send: PhantomData,
		}
	}

	/// Enables or disables the peripheral clock if `clock_func` is configured.
	#[inline]
	fn enable_clock(&self, en: bool)
	{
		if let Some(f) = self.drv().setup.clock_func
		{
			f(en);
		}
	}

	/// Enables or disables the peripheral NVIC interrupt if `nvic_func` is configured.
	#[inline]
	fn enable_interrupt(&self, en: bool)
	{
		if let Some(f) = self.drv().setup.nvic_func
		{
			f(en);
		}
	}

	/// Resets the peripheral hardware if `reset_func` is configured.
	#[inline]
	fn reset(&self)
	{
		if let Some(f) = self.drv().setup.reset_func
		{
			f();
		}
	}

	/// Returns the peripheral's clock frequency in Hz, or `0` if `get_clock_func` is unset.
	#[inline]
	fn get_clock_frequency(&self) -> u32
	{
		self.drv().setup.get_clock_func.map_or(0, |f| f())
	}
}

/// Performs a volatile read-modify-write update on a bitfield within a 32-bit MMIO register.
///
/// # Arguments
///
/// * `reg_addr` - Memory-mapped address of the 32-bit peripheral register.
/// * `mask` - Pre-shifted bitmask covering the target field.
/// * `value` - Unshifted field value to write into the masked bits.
/// * `shift` - Bit offset of the target field within the register.
///
/// # Safety
///
/// - `reg_addr` must point to a valid, 4-byte aligned 32-bit MMIO register.
/// - Callers must synchronize concurrent accesses (e.g., via critical section or mutex).
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
#[inline]
pub unsafe fn modify_field(reg_addr: usize, mask: u32, value: u32, shift: u32)
{
	let reg = reg_addr as *mut u32;
	unsafe
	{
		let current = core::ptr::read_volatile(reg);
		let updated = (current & !mask) | ((value << shift) & mask);
		core::ptr::write_volatile(reg, updated);
	}
}

/// Sets or clears a single bit within a 32-bit MMIO register via volatile read-modify-write.
///
/// # Arguments
///
/// * `reg_addr` - Memory-mapped address of the 32-bit peripheral register.
/// * `value` - `true` to set the bit (`1`), `false` to clear the bit (`0`).
/// * `bit` - Zero-based bit index (`0..=31`).
///
/// # Safety
///
/// - `reg_addr` must point to a valid, 4-byte aligned 32-bit MMIO register.
/// - Callers must synchronize concurrent accesses (e.g., via critical section or mutex).
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
#[inline]
pub unsafe fn set_bit(reg_addr: usize, value: bool, bit: u32)
{
	unsafe { modify_field(reg_addr, 1 << bit, value as u32, bit) };
}
