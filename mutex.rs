// Copyright (c) 2026 Yoon-Ki Hong
//
// This file is subject to the terms and conditions of the MIT License.
// See the file "LICENSE" in the main directory of this archive for more details.

//! Ticket-based cooperative mutex for the YSS RTOS kernel.
//!
//! Issues monotonically increasing ticket numbers to contending threads so
//! ownership is granted strictly in FIFO order without starvation.
//!
//! # Notes
//!
//! - Author: Yoon-Ki Hong

use core::cell::UnsafeCell;
use core::marker::PhantomData;
use core::ptr;

use crate::Thread;

/// Ticket-based mutex providing FIFO mutual exclusion across YSS threads.
///
/// Automatically protects the calling thread from removal (`Thread::protect`)
/// while waiting for or holding the lock, and releases protection on unlock.
///
/// # Examples
///
/// ```no_run
/// use yss::Mutex;
///
/// static BUS_LOCK: Mutex = Mutex::new();
///
/// {
///     let _guard = BUS_LOCK.lock_guard();
///     // Exclusive access granted until `_guard` is dropped.
/// }
/// ```
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
pub struct Mutex
{
	/// Next ticket number to issue on `lock()`.
	wait_num: UnsafeCell<u32>,
	/// Ticket number currently holding the lock.
	current_num: UnsafeCell<u32>,
	/// Optional peripheral IRQ number associated with this mutex (`-1` if unused).
	irq_num: UnsafeCell<i16>,
}

// SAFETY: Access to internal ticket counters is synchronized via interrupt-masked critical sections.
unsafe impl Sync for Mutex {}

impl Mutex
{
	/// Creates a new unlocked [`Mutex`].
	#[inline]
	pub const fn new() -> Self
	{
		Self
		{
			wait_num: UnsafeCell::new(0),
			current_num: UnsafeCell::new(0),
			irq_num: UnsafeCell::new(-1),
		}
	}

	/// Associates an optional peripheral IRQ number with this mutex.
	///
	/// # Arguments
	///
	/// * `irq` - Peripheral IRQ number, or `-1` for none.
	#[inline]
	pub fn set_irq(&self, irq: i16)
	{
		cortex_m::interrupt::free(|_|
		{
			unsafe { ptr::write_volatile(self.irq_num.get(), irq) };
		});
	}

	/// Acquires the mutex, yielding to other threads until this thread's ticket is served.
	///
	/// Increments the current thread's protection count (`Thread::protect`) to prevent
	/// external removal while waiting for or holding the lock.
	///
	/// # Returns
	///
	/// The ticket number issued to the caller.
	///
	/// # Notes
	///
	/// - Must be paired with [`Mutex::unlock`]. Prefer [`Mutex::lock_guard`] for automatic release.
	/// - Author: Yoon-Ki Hong
	pub fn lock(&self) -> u32
	{
		// Prevent external Thread::remove() while waiting for or holding this mutex.
		Thread::protect();

		// 1. Atomically issue a FIFO ticket number inside an interrupt-masked critical section.
		let ticket = cortex_m::interrupt::free(|_|
		{
			unsafe
			{
				let num = ptr::read_volatile(self.wait_num.get());
				ptr::write_volatile(self.wait_num.get(), num.wrapping_add(1));
				num
			}
		});

		// 2. Yield CPU until the service counter reaches our ticket number.
		while ticket != unsafe { ptr::read_volatile(self.current_num.get()) }
		{
			Thread::r#yield();
		}

		// 3. Disable the associated peripheral IRQ only after acquiring ownership.
		let irq = unsafe { ptr::read_volatile(self.irq_num.get()) };
		if irq >= 0
		{
			crate::nvic::enable_irq(irq as u16, false);
		}

		ticket
	}

	/// Releases the mutex, advancing the service counter to wake the next waiter.
	///
	/// Re-enables any associated peripheral IRQ before handing over ownership,
	/// then decrements the current thread's protection count (`Thread::unprotect`).
	///
	/// # Notes
	///
	/// - Author: Yoon-Ki Hong
	pub fn unlock(&self)
	{
		// 1. Re-enable associated peripheral IRQ and advance service counter atomically.
		cortex_m::interrupt::free(|_|
		{
			unsafe
			{
				let irq = ptr::read_volatile(self.irq_num.get());
				if irq >= 0
				{
					crate::nvic::enable_irq(irq as u16, true);
				}

				let cur = ptr::read_volatile(self.current_num.get());
				ptr::write_volatile(self.current_num.get(), cur.wrapping_add(1));
			}
		});

		// 2. Release thread removal protection acquired in lock().
		Thread::unprotect();
	}

	/// Acquires the mutex and returns an RAII [`MutexGuard`] that unlocks on drop.
	///
	/// # Returns
	///
	/// A [`MutexGuard`] bound to the lifetime of `&self`.
	#[inline]
	pub fn lock_guard(&self) -> MutexGuard<'_>
	{
		self.lock();
		MutexGuard
		{
			mutex: self,
			_not_send: PhantomData,
		}
	}
}

/// RAII guard that automatically calls [`Mutex::unlock`] when dropped.
///
/// Created by [`Mutex::lock_guard`]. Cannot be sent across threads.
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
pub struct MutexGuard<'a>
{
	mutex: &'a Mutex,
	_not_send: PhantomData<*const ()>,
}

impl Drop for MutexGuard<'_>
{
	#[inline]
	fn drop(&mut self)
	{
		self.mutex.unlock();
	}
}
