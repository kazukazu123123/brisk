//! brisk: a fast, embeddable RISC-V CPU core (RV32 and RV64).
//!
//! Implements IMAFDC + Zicsr + Zifencei at both register widths
//! (selected per hart via [`Config::xlen`]) with M/S/U privileged
//! architecture, Sv32/Sv39 MMU, PMP, trap delegation, and a decoded
//! basic-block cache. The host supplies memory and devices through
//! the [`Bus`] trait; an optional RAM slice hook gives the core a
//! fast path for fetch/load/store. Floating point is exact
//! soft-float (see [`float`]); `mstatus.FS` resets to Initial so FP
//! code runs out of reset, and FS=0 traps FP instructions and FP
//! CSR access.

pub mod bus;
pub mod config;
pub mod csr;
pub mod decode;
pub mod float;
pub mod hart;

pub use bus::{AtomicOp, Bus, BusError, MemOrder};
pub use config::{Config, Xlen};
pub use hart::{Exit, Hart, Priv, RunResult};
