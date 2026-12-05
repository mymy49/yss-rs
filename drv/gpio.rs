// Copyright (c) 2026 Yoon-Ki Hong
//
// This file is subject to the terms and conditions of the MIT License.
// See the file "LICENSE" in the main directory of this archive for more details.

//! General-Purpose Input/Output (GPIO) driver trait definition.
//!
//! Splits lock-free atomic operations ([`Gpio::set_output`]) from operations
//! that require mutex protection ([`DrvGuard::set_as_output`]), enforcing
//! [`Drv::lock`] at compile time.
//!
//! # Notes
//!
//! - Author: Yoon-Ki Hong

use crate::drv::{Drv, DrvGuard};

/// Abstract interface for a GPIO port peripheral inheriting [`Drv`].
///
/// Target crates implement this trait for their concrete GPIO port structures
/// and define an MCU-specific [`Gpio::OutputConfig`] struct implementing [`Default`].
///
/// # Examples
///
/// ```no_run
/// use yss::drv::{Drv, Gpio};
///
/// fn blink_once<G: Gpio>(port: &G, pin: u8)
/// {
///     // Compile-time enforced lock for pin mode configuration (auto-unlocks on drop).
///     let _ = port.lock().set_as_output_default(pin);
///
///     // Lock-free atomic output toggle.
///     port.set_output(pin, true);
///     port.set_output(pin, false);
/// }
/// ```
///
/// # Notes
///
/// - Callers must use `port.lock().set_as_output(...)` or `port.lock().set_as_output_default(...)`
///   to configure pin modes safely.
/// - Author: Yoon-Ki Hong
pub trait Gpio: Drv
{
	/// MCU-specific output pin configuration structure.
	type OutputConfig: Default;

	/// Driver-specific error type returned by configuration operations.
	type Error;

	/// Sets the logic output level of the specified pin without requiring a mutex lock.
	///
	/// # Arguments
	///
	/// * `pin` - Zero-based pin index within the GPIO port.
	/// * `data` - Output level (`true` for logic high, `false` for logic low).
	fn set_output(&self, pin: u8, data: bool);

	/// Backend method invoked by [`DrvGuard::set_as_output`] while the driver mutex is held.
	///
	/// Do not call directly from application code; acquire a lock via [`Drv::lock`] first.
	///
	/// # Arguments
	///
	/// * `pin` - Zero-based pin index within the GPIO port.
	/// * `config` - MCU-specific output configuration parameters.
	///
	/// # Returns
	///
	/// `Ok(())` on success, or an error if the pin or configuration is invalid.
	fn set_as_output_locked(&self, pin: u8, config: Self::OutputConfig) -> Result<(), Self::Error>;
}

impl<'a, G: Gpio + ?Sized> DrvGuard<'a, G>
{
	/// Configures the specified pin as an output while holding this GPIO port's mutex.
	///
	/// # Arguments
	///
	/// * `pin` - Zero-based pin index within the GPIO port.
	/// * `config` - MCU-specific output configuration parameters.
	///
	/// # Returns
	///
	/// `Ok(())` on success, or an error if the pin or configuration is invalid.
	#[inline]
	pub fn set_as_output(&mut self, pin: u8, config: G::OutputConfig) -> Result<(), G::Error>
	{
		self.inner().set_as_output_locked(pin, config)
	}

	/// Configures the specified pin as an output using [`Default`] settings while holding the mutex.
	///
	/// # Arguments
	///
	/// * `pin` - Zero-based pin index within the GPIO port.
	///
	/// # Returns
	///
	/// `Ok(())` on success, or an error if the pin is invalid.
	#[inline]
	pub fn set_as_output_default(&mut self, pin: u8) -> Result<(), G::Error>
	{
		self.set_as_output(pin, G::OutputConfig::default())
	}

	/// Sets the logic output level of the specified pin while holding the mutex.
	///
	/// # Arguments
	///
	/// * `pin` - Zero-based pin index within the GPIO port.
	/// * `data` - Output level (`true` for logic high, `false` for logic low).
	#[inline]
	pub fn set_output(&self, pin: u8, data: bool)
	{
		self.inner().set_output(pin, data);
	}
}
