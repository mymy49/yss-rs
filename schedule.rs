// Copyright (c) 2026 Yoon-Ki Hong
//
// This file is subject to the terms and conditions of the MIT License.
// See the file "LICENSE" in the main directory of this archive for more details.

//! Preemptive thread scheduler for ARM Cortex-M processors.
//!
//! Configures the SysTick timer to periodically trigger the PendSV exception,
//! where callee-saved registers are preserved on the Process Stack Pointer (PSP)
//! and control is transferred to the next scheduled thread context.
//!
//! # Notes
//!
//! - Author: Yoon-Ki Hong

use alloc::alloc::{Layout, alloc, dealloc};
use core::arch::naked_asm;
use core::cell::UnsafeCell;
use core::ffi::c_void;
use core::ptr;
use cortex_m_rt::exception;

use cortex_m::peripheral::{Peripherals, scb::SystemHandler, syst::SystClkSource};

use crate::YSS_MAX_THREAD;

/// Required stack alignment in bytes for ARM Cortex-M targets (AAPCS).
#[cfg(target_arch = "arm")]
const STACK_ALIGN: usize = 8;

/// Minimum allowed thread stack size in bytes for ARM Cortex-M targets.
#[cfg(target_arch = "arm")]
const MIN_STACK_SIZE: usize = 256;

/// Required stack alignment in bytes for ARMv8-A (AArch64) targets.
#[cfg(target_arch = "aarch64")]
const STACK_ALIGN: usize = 16;

/// Minimum allowed thread stack size in bytes for ARMv8-A (AArch64) targets.
#[cfg(target_arch = "aarch64")]
const MIN_STACK_SIZE: usize = 2048;

/// Number of processor cores managed by the scheduler.
pub const YSS_CORE_COUNT: usize = 1;

/// Unique identifier assigned to a scheduler thread slot.
pub type ThreadId = i32;

/// Entry point function signature for a scheduled thread.
pub type EntryFn = extern "C" fn(*mut c_void);

/// Scheduler task control block (TCB) descriptor.
///
/// Uses `#[repr(C)]` to preserve a predictable field layout compatible with
/// low-level context switching routines.
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
#[repr(C)]
#[derive(Copy, Clone)]
pub struct Task
{
	/// Allocated stack memory base pointer.
	pub malloc: *mut usize,
	/// Current stack pointer saved/restored during context switching.
	pub sp: *mut usize,
	/// Stack size in bytes.
	pub size: usize,
	/// Entry function for the thread (`None` when unassigned).
	pub entry: Option<EntryFn>,
	/// User argument passed to the thread entry function.
	pub var: *mut c_void,
	/// Scheduler slot index number.
	pub index_number: ThreadId,
	/// Nested lock/protection count.
	pub lock_cnt: i16,
	/// Indicates whether the thread is runnable.
	pub able: bool,
	/// Indicates whether this task slot is currently allocated.
	pub allocated: bool,
	/// Trigger thread flag.
	pub trigger: bool,
	/// Indicates whether a trigger thread continues from a signal.
	pub trigger_continue_from_signal: bool,
	/// Prevents the thread from receiving signals when `true`.
	pub signal_lock: bool,
	/// Indicates whether the thread is currently waiting for a signal.
	pub waiting_for_signal: bool,
	/// Pending signal flag while waiting for a signal.
	pub waiting_for_signal_pending_flag: bool,
}

impl Task
{
	/// Default empty (unallocated) task descriptor.
	pub const EMPTY: Self = Self
	{
		malloc: ptr::null_mut(),
		sp: ptr::null_mut(),
		size: 0,
		entry: None,
		var: ptr::null_mut(),
		index_number: 0,
		lock_cnt: 0,
		able: false,
		allocated: false,
		trigger: false,
		trigger_continue_from_signal: false,
		signal_lock: false,
		waiting_for_signal: false,
		waiting_for_signal_pending_flag: false,
	};

	/// Initial task descriptor for an active core's main thread.
	pub const MAIN_INIT: Self = Self
	{
		able: true,
		allocated: true,
		..Self::EMPTY
	};
}

/// Delay queue entry tracking a sleeping thread's wake-up timestamp.
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
#[repr(C)]
#[derive(Copy, Clone)]
pub struct Delay
{
	/// Target system time at which the thread should wake up.
	pub endtime: u64,
	/// Thread ID waiting on this delay entry.
	pub id: ThreadId,
}

impl Delay
{
	/// Default empty delay entry.
	pub const EMPTY: Self = Self
	{
		endtime: 0,
		id: 0,
	};
}

/// Builds the initial thread descriptor table with `YSS_CORE_COUNT` active main slots.
///
/// Slots `0..YSS_CORE_COUNT` are initialized with [`Task::MAIN_INIT`], while all
/// remaining slots are initialized with [`Task::EMPTY`].
///
/// # Returns
///
/// A compile-time initialized `[Task; YSS_MAX_THREAD]` array.
const fn init_thread_list() -> [Task; YSS_MAX_THREAD]
{
	let mut list = [Task::EMPTY; YSS_MAX_THREAD];
	let mut i = 0;
	while i < YSS_CORE_COUNT && i < YSS_MAX_THREAD
	{
		// Mark each core's initial main thread slot as allocated and runnable.
		list[i] = Task::MAIN_INIT;
		i += 1;
	}
	list
}

/// Builds an array whose first `YSS_CORE_COUNT` elements are initialized to `0..YSS_CORE_COUNT`.
///
/// Replaces C/C++ preprocessor `#if YSS__CORE_COUNT >= ...` initializer lists
/// at compile time for both per-core arrays and the activated thread list.
///
/// # Returns
///
/// A compile-time initialized `[ThreadId; N]` array.
const fn init_core_indices<const N: usize>() -> [ThreadId; N]
{
	let mut arr = [0; N];
	let mut i = 0;
	while i < YSS_CORE_COUNT && i < N
	{
		arr[i] = i as ThreadId;
		i += 1;
	}
	arr
}

/// Global scheduler state holding thread descriptors, delay queue, and scheduling metadata.
///
/// # Notes
///
/// - Must only be accessed within a critical section (interrupts disabled) or under a spinlock.
/// - Author: Yoon-Ki Hong
#[allow(dead_code)]
pub struct SchedulerState
{
	/// Global task descriptor table.
	pub thread_list: [Task; YSS_MAX_THREAD],
	/// Delay list for sleeping threads.
	pub delay_list: [Delay; YSS_MAX_THREAD],
	/// Number of active thread slots.
	pub num_of_thread: i32,
	/// Round-robin scheduler index.
	pub round_robin_thread_num: ThreadId,
	/// Pending signal/trigger thread queue.
	pub pending_signal_thread_list: [ThreadId; YSS_MAX_THREAD],
	/// Number of queued pending signals/triggers.
	pub pending_signal_thread_count: u32,
	/// Number of currently activated threads.
	pub activated_thread_count: u32,
	/// Number of active delay entries.
	pub delay_count: i32,
	/// List of activated thread IDs.
	pub activated_thread_list: [ThreadId; YSS_MAX_THREAD],
	/// Previously executed thread ID per core.
	pub last_thread_num: [ThreadId; YSS_CORE_COUNT],
	/// Currently executing thread ID per core.
	pub current_thread_num: [ThreadId; YSS_CORE_COUNT],
	/// Deferred stack `(ptr, size)` of a thread currently terminating on each core.
	/// Freed inside `yss_switch_context` once the core has switched onto MSP.
	pub terminating_stack: [Option<(*mut usize, usize)>; YSS_CORE_COUNT],
}

impl SchedulerState
{
	/// Creates a compile-time initialized [`SchedulerState`].
	pub const fn new() -> Self
	{
		Self
		{
			thread_list: init_thread_list(),
			delay_list: [Delay::EMPTY; YSS_MAX_THREAD],
			num_of_thread: YSS_CORE_COUNT as i32,
			round_robin_thread_num: 0,
			pending_signal_thread_list: [0; YSS_MAX_THREAD],
			pending_signal_thread_count: 0,
			activated_thread_count: YSS_CORE_COUNT as u32,
			delay_count: 0,
			activated_thread_list: init_core_indices::<YSS_MAX_THREAD>(),
			last_thread_num: [0; YSS_CORE_COUNT],
			current_thread_num: init_core_indices::<YSS_CORE_COUNT>(),
			terminating_stack: [None; YSS_CORE_COUNT],
		}
	}

	/// Inserts a runnable thread ID into the activated thread list.
	///
	/// Marks the task as runnable (`able = true`), records its position in
	/// `activated_thread_list` via `index_number`, and increments `activated_thread_count`.
	///
	/// # Arguments
	///
	/// * `id` - Scheduler thread ID to mark as runnable.
	#[inline]
	fn insert_to_activated_thread_list(&mut self, id: ThreadId)
	{
		let idx = id as usize;
		let active_cnt = self.activated_thread_count as usize;
		if !self.thread_list[idx].able && active_cnt < YSS_MAX_THREAD
		{
			// Append thread ID to the runnable list and store its list index in the TCB.
			self.activated_thread_list[active_cnt] = id;
			self.thread_list[idx].able = true;
			self.thread_list[idx].index_number = active_cnt as ThreadId;
			self.activated_thread_count += 1;
		}
	}

	/// Removes a thread ID from the activated runnable thread list.
	///
	/// Compacts `activated_thread_list` by shifting subsequent entries down and
	/// updates each moved task's `index_number` to keep O(1) lookup valid.
	///
	/// # Arguments
	///
	/// * `id` - Scheduler thread ID to remove from the runnable list.
	#[inline]
	fn remove_from_activated_thread_list(&mut self, id: ThreadId)
	{
		let idx = id as usize;
		if self.thread_list[idx].able
		{
			self.activated_thread_count -= 1;
			let active_cnt = self.activated_thread_count as usize;
			let pos = self.thread_list[idx].index_number as usize;

			for i in pos..active_cnt
			{
				let moved_id = self.activated_thread_list[i + 1];
				self.activated_thread_list[i] = moved_id;
				self.thread_list[moved_id as usize].index_number = i as ThreadId;
			}
			self.thread_list[idx].able = false;
		}
	}

	/// Attempts to remove a thread slot inside a critical section.
	///
	/// Returns [`RemoveAction::WaitAndYield`] if the target thread currently has a
	/// non-zero protection count (`lock_cnt > 0`), allowing the caller to yield
	/// outside the critical section before retrying.
	///
	/// # Arguments
	///
	/// * `id` - Scheduler thread ID to remove.
	///
	/// # Returns
	///
	/// A [`RemoveAction`] indicating whether removal completed, must wait, or failed.
	///
	/// # Notes
	///
	/// - Author: Yoon-Ki Hong
	fn try_remove_thread(&mut self, id: ThreadId) -> RemoveAction
	{
		// 1. Validate thread ID range and allocation status.
		if id <= 0 || (id as usize) >= YSS_MAX_THREAD
		{
			return RemoveAction::Error(RemoveError::InvalidThread);
		}
		if !self.thread_list[id as usize].allocated
		{
			return RemoveAction::Error(RemoveError::InvalidThread);
		}

		// 2. Reject removal of any thread currently executing on any core.
		if self.current_thread_num.contains(&id)
		{
			return RemoveAction::Error(RemoveError::CannotRemoveRunning);
		}

		// 3. Defer removal if the thread is currently protected (lock_cnt > 0).
		if self.thread_list[id as usize].lock_cnt > 0
		{
			return RemoveAction::WaitAndYield;
		}

		// 4. Remove the thread from the active runnable list.
		self.remove_from_activated_thread_list(id);

		// 5. Purge any pending signal entry for this thread to prevent PendSV UAF.
		let pending_cnt = self.pending_signal_thread_count as usize;
		if let Some(pos) = (0..pending_cnt).find(|&i| self.pending_signal_thread_list[i] == id)
		{
			for j in pos..(pending_cnt - 1)
			{
				self.pending_signal_thread_list[j] = self.pending_signal_thread_list[j + 1];
			}
			self.pending_signal_thread_count -= 1;
			self.pending_signal_thread_list[self.pending_signal_thread_count as usize] = 0;
		}

		// 6. Extract stack allocation metadata and reset the task descriptor.
		let task = &mut self.thread_list[id as usize];
		let stack_to_free = if !task.malloc.is_null() && task.size > 0
		{
			Some((task.malloc, task.size))
		}
		else
		{
			None
		};

		*task = Task::EMPTY;
		task.signal_lock = true;
		self.num_of_thread -= 1;

		RemoveAction::Removed(stack_to_free)
	}

	/// Marks the currently executing thread on `cid` as terminated and defers stack deallocation.
	///
	/// Removes the thread from `activated_thread_list`, purges any pending signal entry,
	/// records its stack `(ptr, size)` in `terminating_stack[cid]`, and resets the task slot.
	/// The stack remains allocated until [`SchedulerState::switch_context`] runs on MSP,
	/// preventing multi-core Use-After-Free during the PendSV transition.
	///
	/// # Arguments
	///
	/// * `cid` - Core ID of the terminating thread.
	///
	/// # Notes
	///
	/// - Author: Yoon-Ki Hong
	fn terminate_current_thread(&mut self, cid: usize)
	{
		let id = self.current_thread_num[cid];
		let idx = id as usize;

		// 1. Remove from active scheduling list.
		self.remove_from_activated_thread_list(id);

		// 2. Purge any pending signal entry for this thread.
		let pending_cnt = self.pending_signal_thread_count as usize;
		if let Some(pos) = (0..pending_cnt).find(|&i| self.pending_signal_thread_list[i] == id)
		{
			for j in pos..(pending_cnt - 1)
			{
				self.pending_signal_thread_list[j] = self.pending_signal_thread_list[j + 1];
			}
			self.pending_signal_thread_count -= 1;
			self.pending_signal_thread_list[self.pending_signal_thread_count as usize] = 0;
		}

		// 3. Defer stack deallocation until PendSV transitions this core onto MSP.
		let task = &mut self.thread_list[idx];
		if !task.malloc.is_null() && task.size > 0
		{
			self.terminating_stack[cid] = Some((task.malloc, task.size));
		}

		// 4. Reset task descriptor and decrement active thread count.
		*task = Task::EMPTY;
		task.signal_lock = true;
		self.num_of_thread -= 1;
	}

	/// Saves the interrupted thread's stack pointer and selects the next runnable thread.
	///
	/// Dispatches pending signal/trigger threads with highest priority; otherwise
	/// advances the round-robin index across `activated_thread_list`. Also extracts
	/// any deferred `terminating_stack[cid]` so the caller can deallocate it safely on MSP.
	///
	/// # Arguments
	///
	/// * `cid` - Core ID performing the context switch.
	/// * `current_sp` - Updated stack pointer of the interrupted thread.
	///
	/// # Returns
	///
	/// A tuple `(next_sp, stack_to_free)` containing the next thread's saved stack pointer
	/// and an optional `(ptr, size)` stack buffer to deallocate.
	///
	/// # Notes
	///
	/// - Author: Yoon-Ki Hong
	#[inline]
	fn switch_context(&mut self, cid: usize, current_sp: usize) -> (usize, Option<(*mut usize, usize)>)
	{
		// 1. Check for a terminating thread on this core; only save SP if still active.
		let stack_to_free = self.terminating_stack[cid].take();
		let cur_id = self.current_thread_num[cid] as usize;
		if stack_to_free.is_none()
		{
			self.thread_list[cur_id].sp = current_sp as *mut usize;
		}
		self.last_thread_num[cid] = self.current_thread_num[cid];

		// 2. Select the next runnable thread based on priority.
		let next_id = if self.pending_signal_thread_count > 0
		{
			// Highest priority: dispatch pending signals/triggers.
			self.pending_signal_thread_count -= 1;
			let idx = self.pending_signal_thread_count as usize;
			let id = self.pending_signal_thread_list[idx];
			self.pending_signal_thread_list[idx] = 0;
			self.current_thread_num[cid] = id;

			let task = &mut self.thread_list[id as usize];
			if task.trigger && !task.trigger_continue_from_signal
			{
				// TODO: Invoke Trigger::prepare_stack(id) once Trigger is implemented.
			}
			task.trigger_continue_from_signal = false;

			id as usize
		}
		else if YSS_CORE_COUNT >= 2
		{
			// Multi-core round-robin: skip threads currently executing on other cores.
			self.current_thread_num[cid] = -1;
			loop
			{
				self.round_robin_thread_num += 1;
				if (self.round_robin_thread_num as u32) >= self.activated_thread_count
				{
					self.round_robin_thread_num = 0;
				}
				let candidate = self.activated_thread_list[self.round_robin_thread_num as usize];
				if !self.current_thread_num.contains(&candidate)
				{
					self.current_thread_num[cid] = candidate;
					break candidate as usize;
				}
			}
		}
		else
		{
			// Single-core round-robin selection among active threads.
			self.round_robin_thread_num += 1;
			if (self.round_robin_thread_num as u32) >= self.activated_thread_count
			{
				self.round_robin_thread_num = 0;
			}
			let id = self.activated_thread_list[self.round_robin_thread_num as usize];
			self.current_thread_num[0] = id;
			id as usize
		};

		// 3. Return the next thread's saved stack pointer and any deferred stack to free.
		(self.thread_list[next_id].sp as usize, stack_to_free)
	}
}

/// Wrapper providing interior mutability for globally shared kernel state.
///
/// # Safety
///
/// Callers must synchronize all accesses using a critical section or hardware spinlock.
pub struct GlobalState<T>(UnsafeCell<T>);

// SAFETY: Access is serialized by scheduler critical sections (interrupt masking / spinlock).
unsafe impl<T> Sync for GlobalState<T> {}

#[allow(dead_code)]
impl<T> GlobalState<T>
{
	/// Wraps `val` in a new [`GlobalState`].
	pub const fn new(val: T) -> Self
	{
		Self(UnsafeCell::new(val))
	}

	/// Returns a raw mutable pointer to the inner value.
	#[inline]
	pub fn as_ptr(&self) -> *mut T
	{
		self.0.get()
	}

	/// Executes `f` with exclusive mutable access to the inner state inside a critical section.
	///
	/// Interrupts are masked for the duration of `f` and automatically restored upon return.
	#[inline]
	pub fn with<R>(&self, f: impl FnOnce(&mut T) -> R) -> R
	{
		cortex_m::interrupt::free(|_|
		{
			// SAFETY: Interrupts are disabled, guaranteeing exclusive single-core access.
			let state = unsafe { &mut *self.0.get() };
			f(state)
		})
	}
}

/// Global scheduler state instance.
pub static SCHEDULER: GlobalState<SchedulerState> = GlobalState::new(SchedulerState::new());

/// Error returned when creating a new thread fails.
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ThreadError
{
	/// Requested stack size is smaller than the minimum supported size or invalid.
	StackTooSmall,
	/// All `YSS_MAX_THREAD` scheduler slots are currently in use.
	NoFreeSlot,
	/// Heap allocation for the thread stack failed.
	OutOfMemory,
}

/// Optional initial register values (`r8`-`r12`) preloaded into a new thread's stack frame.
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
#[derive(Copy, Clone, Default, Debug, PartialEq, Eq)]
pub struct InitialRegs
{
	/// Initial value for register `r8`.
	pub r8: usize,
	/// Initial value for register `r9`.
	pub r9: usize,
	/// Initial value for register `r10`.
	pub r10: usize,
	/// Initial value for register `r11`.
	pub r11: usize,
	/// Initial value for register `r12`.
	pub r12: usize,
}

/// Initial Cortex-M stack frame placed at the top of a newly allocated thread stack.
///
/// Combines the 36-byte software-saved frame expected by [`PendSV`] with the 32-byte
/// hardware exception return frame (68 bytes total).
#[cfg(target_arch = "arm")]
#[repr(C)]
struct InitialStackFrame
{
	// Software-saved frame (36 bytes: [lr(EXC_RETURN), r4-r7, r8-r11]).
	exc_return: usize,
	r4: usize,
	r5: usize,
	r6: usize,
	r7: usize,
	r8: usize,
	r9: usize,
	r10: usize,
	r11: usize,
	// Hardware-saved exception frame (32 bytes, 8-byte aligned).
	r0: usize,
	r1: usize,
	r2: usize,
	r3: usize,
	r12: usize,
	lr: usize,
	pc: usize,
	xpsr: usize,
}

/// Error returned when removing a thread fails.
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum RemoveError
{
	/// Thread ID is out of range, reserved, or already unallocated.
	InvalidThread,
	/// Target thread is currently executing on a core and cannot be removed via `remove()`.
	CannotRemoveRunning,
}

/// Internal result of a single critical-section thread removal attempt.
enum RemoveAction
{
	/// Target thread has `lock_cnt > 0`; release critical section, yield, and retry.
	WaitAndYield,
	/// Target thread was removed; carries optional `(stack_ptr, stack_size)` to deallocate.
	Removed(Option<(*mut usize, usize)>),
	/// Removal rejected with an error.
	Error(RemoveError),
}

/// RAII guard that automatically calls [`Thread::unprotect`] when dropped.
///
/// Created by [`Thread::protect_guard`]. Ensures that nested protection counts
/// are always released even on early returns or error paths.
///
/// # Examples
///
/// ```no_run
/// use yss::Thread;
///
/// {
///     let _guard = Thread::protect_guard();
///     // Protected from Thread::remove() while `_guard` is in scope.
/// }
/// ```
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
pub struct ProtectGuard
{
	// Prevents direct external construction and sending across threads.
	_not_send: core::marker::PhantomData<*const ()>,
}

impl Drop for ProtectGuard
{
	#[inline]
	fn drop(&mut self)
	{
		Thread::unprotect();
	}
}

/// Handle representing a scheduled thread managed by the YSS kernel.
///
/// Wraps a [`ThreadId`] in a distinct handle type so thread operations are
/// type-safe and always synchronized against the single global `SCHEDULER` instance.
///
/// # Examples
///
/// ```no_run
/// use core::ffi::c_void;
/// use core::ptr;
/// use yss::Thread;
///
/// extern "C" fn thread_worker(_arg: *mut c_void)
/// {
///     loop {}
/// }
///
/// let t = Thread::add(thread_worker, ptr::null_mut(), 512, false)
///     .expect("Failed to create thread");
/// let _ = t.remove();
/// ```
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
#[derive(Debug, PartialEq, Eq)]
pub struct Thread(ThreadId);

impl Thread
{
	/// Returns the underlying scheduler thread ID.
	#[inline]
	pub const fn id(&self) -> ThreadId
	{
		self.0
	}

	/// Returns the thread ID of the thread currently executing on this core.
	///
	/// # Returns
	///
	/// The [`ThreadId`] of the currently running thread.
	///
	/// # Notes
	///
	/// - Author: Yoon-Ki Hong
	#[inline]
	pub fn current_id() -> ThreadId
	{
		let cid = 0;
		SCHEDULER.with(|sched| sched.current_thread_num[cid])
	}

	/// Voluntarily yields the CPU to allow another runnable thread to execute.
	///
	/// Pends the PendSV exception and executes memory/instruction synchronization
	/// barriers so the context switch takes effect immediately when interrupts are enabled.
	///
	/// # Notes
	///
	/// - Uses the Rust raw identifier `r#yield` to preserve the original C++ `yield()` name.
	/// - Call as `Thread::r#yield()` from Rust code.
	/// - Author: Yoon-Ki Hong
	#[inline]
	pub fn r#yield()
	{
		cortex_m::peripheral::SCB::set_pendsv();
		cortex_m::asm::dsb();
		cortex_m::asm::isb();
	}

	/// Increments the protection count (`lock_cnt`) of the currently running thread.
	///
	/// While `lock_cnt` is greater than zero, any external [`Thread::remove`] call
	/// targeting this thread waits until protection is fully released.
	///
	/// # Notes
	///
	/// - Must be paired with [`Thread::unprotect`]. Prefer [`Thread::protect_guard`]
	///   to release protection automatically when leaving scope.
	/// - Author: Yoon-Ki Hong
	#[inline]
	pub fn protect()
	{
		let cid = 0;
		SCHEDULER.with(|sched|
		{
			let cur_id = sched.current_thread_num[cid] as usize;
			let task = &mut sched.thread_list[cur_id];
			task.lock_cnt = task.lock_cnt.saturating_add(1);
		});
	}

	/// Decrements the protection count (`lock_cnt`) of the currently running thread.
	///
	/// Prevents underflow below zero. When `lock_cnt` reaches zero, yields outside
	/// the critical section so any pending [`Thread::remove`] call can proceed immediately.
	///
	/// # Notes
	///
	/// - Author: Yoon-Ki Hong
	#[inline]
	pub fn unprotect()
	{
		let cid = 0;
		let is_unprotected = SCHEDULER.with(|sched|
		{
			let cur_id = sched.current_thread_num[cid] as usize;
			let task = &mut sched.thread_list[cur_id];
			if task.lock_cnt > 0
			{
				task.lock_cnt -= 1;
			}
			task.lock_cnt == 0
		});

		// Yield outside the critical section if protection has been fully released.
		if is_unprotected
		{
			Self::r#yield();
		}
	}

	/// Protects the currently running thread and returns a [`ProtectGuard`] RAII guard.
	///
	/// Increments `lock_cnt` immediately and automatically calls [`Thread::unprotect`]
	/// when the returned guard is dropped at the end of its scope.
	///
	/// # Returns
	///
	/// A [`ProtectGuard`] tied to the current scope.
	///
	/// # Notes
	///
	/// - Author: Yoon-Ki Hong
	#[inline]
	pub fn protect_guard() -> ProtectGuard
	{
		Self::protect();
		ProtectGuard
		{
			_not_send: core::marker::PhantomData,
		}
	}

	/// Creates and schedules a new thread with default initial registers (`r8`-`r12` = 0).
	///
	/// # Arguments
	///
	/// * `entry` - Entry point function executed by the thread.
	/// * `var` - User parameter pointer passed to `entry` in `r0`.
	/// * `stack_size` - Requested stack size in bytes (rounded up to `STACK_ALIGN`).
	/// * `signal_lock` - If `true`, prevents this thread from receiving signals.
	///
	/// # Returns
	///
	/// A [`Thread`] handle on success, or a [`ThreadError`] if creation fails.
	///
	/// # Notes
	///
	/// - Author: Yoon-Ki Hong
	pub fn add(
		entry: EntryFn,
		var: *mut c_void,
		stack_size: usize,
		signal_lock: bool,
	) -> Result<Self, ThreadError>
	{
		Self::add_with_regs(entry, var, stack_size, InitialRegs::default(), signal_lock)
	}

	/// Creates and schedules a new thread while preloading registers `r8`-`r12`.
	///
	/// Allocates an aligned stack buffer from the global heap, builds the initial
	/// exception stack frame, initializes the task descriptor, and inserts the
	/// thread into the activated runnable list inside a critical section.
	///
	/// # Arguments
	///
	/// * `entry` - Entry point function executed by the thread.
	/// * `var` - User parameter pointer passed to `entry` in `r0`.
	/// * `stack_size` - Requested stack size in bytes (rounded up to `STACK_ALIGN`).
	/// * `regs` - Initial values for registers `r8`-`r12`.
	/// * `signal_lock` - If `true`, prevents this thread from receiving signals.
	///
	/// # Returns
	///
	/// A [`Thread`] handle on success, or a [`ThreadError`] if creation fails.
	///
	/// # Notes
	///
	/// - Author: Yoon-Ki Hong
	pub fn add_with_regs(
		entry: EntryFn,
		var: *mut c_void,
		stack_size: usize,
		regs: InitialRegs,
		signal_lock: bool,
	) -> Result<Self, ThreadError>
	{
		// 1. Align stack size to architecture boundary and enforce minimum size.
		let aligned_size = (stack_size + (STACK_ALIGN - 1)) & !(STACK_ALIGN - 1);
		if aligned_size < MIN_STACK_SIZE
		{
			return Err(ThreadError::StackTooSmall);
		}

		let layout = Layout::from_size_align(aligned_size, STACK_ALIGN)
			.map_err(|_| ThreadError::StackTooSmall)?;

		// 2. Enter critical section; interrupts are automatically restored on any return path.
		SCHEDULER.with(|sched|
		{
			if sched.num_of_thread as usize >= YSS_MAX_THREAD
			{
				return Err(ThreadError::NoFreeSlot);
			}

			// 3. Locate an available scheduler slot before allocating stack memory.
			let slot_idx = (1..YSS_MAX_THREAD)
				.find(|&i| !sched.thread_list[i].allocated)
				.ok_or(ThreadError::NoFreeSlot)?;

			// 4. Allocate aligned stack buffer from the global heap.
			let stack_raw = unsafe { alloc(layout) };
			if stack_raw.is_null()
			{
				return Err(ThreadError::OutOfMemory);
			}
			let stack_mem = stack_raw as *mut usize;

			// 5. Construct the initial exception frame at the top of the allocated stack.
			#[cfg(target_arch = "arm")]
			let sp = unsafe
			{
				let stack_top = (stack_raw as usize) + aligned_size;
				let frame_ptr = (stack_top - core::mem::size_of::<InitialStackFrame>())
					as *mut InitialStackFrame;

				ptr::write(frame_ptr, InitialStackFrame
				{
					exc_return: 0xFFFF_FFFD, // Return to Thread mode using PSP.
					r4: 0,
					r5: 0,
					r6: 0,
					r7: 0,
					r8: regs.r8,
					r9: regs.r9,
					r10: regs.r10,
					r11: regs.r11,
					r0: var as usize,
					r1: 0,
					r2: 0,
					r3: 0,
					r12: regs.r12,
					lr: terminate_thread as *const () as usize,
					pc: entry as *const () as usize,
					xpsr: 0x0100_0000, // Thumb state (T-bit = 1).
				});

				frame_ptr as *mut usize
			};

			// 6. Initialize the task descriptor metadata.
			let task = &mut sched.thread_list[slot_idx];
			task.malloc = stack_mem;
			task.size = aligned_size;
			task.sp = sp;
			task.lock_cnt = 0;
			task.entry = Some(entry);
			task.var = var;
			task.able = false;
			task.allocated = true;
			task.trigger = false;
			task.trigger_continue_from_signal = false;
			task.signal_lock = signal_lock;
			task.waiting_for_signal = false;
			task.waiting_for_signal_pending_flag = false;

			// 7. Insert the new thread into the active runnable list and increment count.
			sched.insert_to_activated_thread_list(slot_idx as ThreadId);
			sched.num_of_thread += 1;

			Ok(Thread(slot_idx as ThreadId))
		})
	}

	/// Removes this thread from the scheduler and frees its allocated stack memory.
	///
	/// Consumes the [`Thread`] handle so the removed thread cannot be used again
	/// after removal. If the target thread currently holds a non-zero protection
	/// count (`lock_cnt > 0`), yields outside the critical section until it drops to zero.
	///
	/// # Returns
	///
	/// `Ok(())` when the thread has been removed and its stack freed, or a
	/// [`RemoveError`] if the thread is invalid or currently running.
	///
	/// # Notes
	///
	/// - Author: Yoon-Ki Hong
	pub fn remove(self) -> Result<(), RemoveError>
	{
		loop
		{
			match SCHEDULER.with(|sched| sched.try_remove_thread(self.0))
			{
				RemoveAction::WaitAndYield =>
				{
					// Yield outside the critical section so the protected thread can finish.
					Self::r#yield();
				}
				RemoveAction::Removed(stack_info) =>
				{
					// Deallocate the thread's heap-allocated stack buffer.
					if let Some((ptr, size)) = stack_info
					{
						if let Ok(layout) = Layout::from_size_align(size, STACK_ALIGN)
						{
							unsafe { dealloc(ptr as *mut u8, layout) };
						}
					}
					return Ok(());
				}
				RemoveAction::Error(err) => return Err(err),
			}
		}
	}
}

/// Return stub invoked via `LR` when a thread entry function returns normally.
///
/// Marks the current thread as terminated inside a critical section, defers stack
/// deallocation until [`yss_switch_context`] runs on MSP, and yields to PendSV.
/// Never returns to the caller.
///
/// # Notes
///
/// - Deferring `dealloc` to `yss_switch_context` guarantees that no other core can
///   reallocate this thread's stack while this core is still transitioning into PendSV.
/// - Author: Yoon-Ki Hong
extern "C" fn terminate_thread() -> !
{
	let cid = 0;

	// Remove the current thread from scheduling and register its stack for MSP-side deallocation.
	SCHEDULER.with(|sched| sched.terminate_current_thread(cid));

	// Trigger PendSV to switch to the next runnable thread.
	Thread::r#yield();

	// Unreachable once PendSV switches away from this terminated thread.
	loop
	{
		cortex_m::asm::wfi();
	}
}

/// Initializes the SysTick timer and PendSV exception priority for scheduling.
///
/// Takes ownership of the Cortex-M core peripherals, configures SysTick to run
/// from the core clock with interrupts enabled, and sets PendSV to the lowest
/// possible exception priority (`0xFF`) so context switches never preempt
/// higher-priority hardware interrupts.
///
/// # Notes
///
/// - If core peripherals have already been taken elsewhere, initialization is skipped.
/// - Author: Yoon-Ki Hong
pub fn initialize()
{
	if let Some(mut cp) = Peripherals::take()
	{
		// Use the processor core clock as the SysTick clock source.
		cp.SYST.set_clock_source(SystClkSource::Core);
		// Set the 24-bit reload value (maximum allowed value is 0x00FF_FFFF).
		cp.SYST.set_reload(20000);
		// Clear the current SysTick counter value to start from a clean state.
		cp.SYST.clear_current();
		// Enable the SysTick exception request on counter underflow.
		cp.SYST.enable_interrupt();
		// Start the SysTick down-counter.
		cp.SYST.enable_counter();

		unsafe
		{
			// Assign PendSV the lowest interrupt priority so it runs only after
			// all other active ISRs have completed.
			cp.SCB.set_priority(SystemHandler::PendSV, 0xFF);
		}
	}
}

/// SysTick exception handler that requests a deferred context switch.
///
/// Sets the PendSV pending bit in the System Control Block (SCB) so the actual
/// context switch is performed at the lowest exception priority.
#[exception]
fn SysTick()
{
	// Trigger PendSV to schedule a context switch after higher-priority interrupts finish.
	cortex_m::peripheral::SCB::set_pendsv();
}

/// Selects the next thread stack pointer during a PendSV context switch.
///
/// Called from the [`PendSV`] naked assembly handler after saving the current
/// thread's software context onto its Process Stack Pointer (PSP). Saves the
/// current SP, selects the next runnable thread inside a critical section, and
/// resets the SysTick counter so the resumed thread receives a full time-slice.
///
/// # Arguments
///
/// * `current_sp` - The current thread's PSP value after pushing its callee-saved registers.
///
/// # Returns
///
/// The PSP value of the next thread to resume.
///
/// # Notes
///
/// - Author: Yoon-Ki Hong
#[unsafe(no_mangle)]
extern "C" fn yss_switch_context(current_sp: usize) -> usize
{
	let cid = 0;

	// Perform context selection inside a critical section.
	let (next_sp, stack_to_free) = SCHEDULER.with(|sched| sched.switch_context(cid, current_sp));

	// Safely free a terminated thread's stack now that this core is executing on MSP.
	if let Some((ptr, size)) = stack_to_free
	{
		if let Ok(layout) = Layout::from_size_align(size, STACK_ALIGN)
		{
			unsafe { dealloc(ptr as *mut u8, layout) };
		}
	}

	// Reset the SysTick counter so the resumed thread gets a full time-slice.
	unsafe
	{
		(*cortex_m::peripheral::SYST::PTR).cvr.write(0);
	}

	next_sp
}

/// PendSV exception handler that performs the low-level Cortex-M context switch.
///
/// Saves the current thread's `EXC_RETURN` (`lr`) and callee-saved registers
/// (`r4-r7`, `r8-r11`) onto its PSP (36 bytes total), invokes [`yss_switch_context`]
/// to obtain the next thread's PSP, restores the next thread's saved registers,
/// updates PSP, and exits the exception via `bx lr`.
///
/// # Safety
///
/// - Must only be invoked by the Cortex-M hardware exception mechanism via the vector table.
/// - Assumes Thread mode is running on PSP (configured by `setup_stack`) and that
///   each thread's PSP has at least 36 bytes of stack space available for the software frame.
/// - Must not be called directly from Rust code.
///
/// # Notes
///
/// - Software stack frame layout (36 bytes, low address to high address):
///   `[lr, r4, r5, r6, r7, r8, r9, r10, r11]`.
/// - Author: Yoon-Ki Hong
#[unsafe(naked)]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn PendSV()
{
	naked_asm!(
		// Read the current thread's Process Stack Pointer (PSP) into r0.
		"mrs     r0, psp",
		// Preserve EXC_RETURN (lr) in r3 so it can be stored in the software frame.
		"mov     r3, lr",
		// Reserve 36 bytes (9 words: lr, r4-r7, r8-r11) on the thread's stack.
		"subs    r0, #36",
		// Store lr (r3) and low callee-saved registers (r4-r7) at offsets 0..20.
		"stmia   r0!, {{r3-r7}}",
		// Copy high callee-saved registers (r8-r11) into low registers for Thumb-1 stmia.
		"mov     r3, r8",
		"mov     r4, r9",
		"mov     r5, r10",
		"mov     r6, r11",
		// Store r8-r11 at offsets 20..36.
		"stmia   r0!, {{r3-r6}}",
		// Rewind r0 back to the base of the saved software frame (current_sp argument).
		"subs    r0, #36",

		// Call yss_switch_context(current_sp) -> next_sp (passed and returned in r0).
		"bl      {switch_context}",

		// Advance r0 by 20 bytes to point to the saved r8-r11 slot of the next thread.
		"adds    r0, #20",
		// Load saved r8-r11 values into temporary low registers r3-r6.
		"ldmia   r0!, {{r3-r6}}",
		// Restore high callee-saved registers r8-r11.
		"mov     r8, r3",
		"mov     r9, r4",
		"mov     r10, r5",
		"mov     r11, r6",
		// Rewind r0 back to the base of the next thread's software frame (offset 0).
		"subs    r0, #36",
		// Load saved EXC_RETURN into r3 and restore low callee-saved registers r4-r7.
		"ldmia   r0!, {{r3-r7}}",
		// Restore EXC_RETURN into lr for exception return.
		"mov     lr, r3",
		// Advance r0 past the remaining 16 bytes (r8-r11) to the hardware exception frame.
		"adds    r0, #16",
		// Update PSP with the next thread's stack pointer.
		"msr     psp, r0",
		// Return from PendSV exception; hardware unstacks r0-r3, r12, lr, pc, xPSR from PSP.
		"bx      lr",
		switch_context = sym yss_switch_context,
	);
}
