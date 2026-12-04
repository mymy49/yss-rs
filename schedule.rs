//! Preemptive thread scheduler for ARM Cortex-M processors.
//!
//! Configures the SysTick timer to periodically trigger the PendSV exception,
//! where callee-saved registers are preserved on the Process Stack Pointer (PSP)
//! and control is transferred to the next scheduled thread context.
//!
//! # Notes
//!
//! - Author: Yoon-Ki Hong

use core::arch::naked_asm;
use cortex_m_rt::exception;

use cortex_m::peripheral::{Peripherals, scb::SystemHandler, syst::SystClkSource};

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
/// thread's software context onto its Process Stack Pointer (PSP).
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
/// - Currently returns `current_sp` unchanged as a placeholder until the thread queue is added.
#[unsafe(no_mangle)]
extern "C" fn yss_switch_context(current_sp: usize) -> usize
{
	// Return the next thread's stack pointer (currently keeps the same thread active).
	current_sp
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
