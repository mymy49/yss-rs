// Copyright (c) 2026 Yoon-Ki Hong
//
// This file is subject to the terms and conditions of the MIT License.
// See the file "LICENSE" in the main directory of this archive for more details.

//! Build script for generating compile-time YSS kernel configuration constants.
//!
//! Reads optional environment variables (`YSS_MAX_THREAD`, `YSS_PSP_SIZE`, `YSS_MSP_SIZE`)
//! and writes `config.rs` into Cargo's `OUT_DIR` so the crate can include them at compile time.
//!
//! # Notes
//!
//! - Author: Yoon-Ki Hong

use std::{env, fs, path::Path};

/// Generates `$OUT_DIR/config.rs` from environment variables or default values.
///
/// Instructs Cargo to re-run this script whenever `YSS_MAX_THREAD`, `YSS_PSP_SIZE`,
/// or `YSS_MSP_SIZE` changes.
fn main()
{
	// Re-run the build script if any YSS configuration environment variable changes.
	println!("cargo:rerun-if-env-changed=YSS_MAX_THREAD");
	println!("cargo:rerun-if-env-changed=YSS_PSP_SIZE");
	println!("cargo:rerun-if-env-changed=YSS_MSP_SIZE");

	// Read kernel configuration values from the environment or fall back to defaults.
	let max_thread = env::var("YSS_MAX_THREAD").unwrap_or_else(|_| "8".into());
	let psp_size   = env::var("YSS_PSP_SIZE").unwrap_or_else(|_| "2048".into());
	let msp_size   = env::var("YSS_MSP_SIZE").unwrap_or_else(|_| "2048".into());

	// Write the generated Rust constants into Cargo's OUT_DIR.
	let out_dir = env::var("OUT_DIR").unwrap();
	let dest = Path::new(&out_dir).join("config.rs");
	let code = format!(
		"/// Maximum number of threads managed by the YSS scheduler.\n\
		 pub const YSS_MAX_THREAD: usize = {max_thread};\n\
		 /// Size in bytes reserved for the initial Thread-mode Process Stack Pointer (PSP).\n\
		 pub const YSS_PSP_SIZE: u32 = {psp_size};\n\
		 /// Size in bytes reserved for the Handler-mode Main Stack Pointer (MSP).\n\
		 pub const YSS_MSP_SIZE: u32 = {msp_size};\n"
	);
	fs::write(dest, code).unwrap();
}
