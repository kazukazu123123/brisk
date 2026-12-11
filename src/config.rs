//! Runtime-selectable extension configuration.
//!
//! Extensions are chosen per hart at construction time (not via
//! Cargo features), so one binary can run harts with different
//! extension sets. A disabled extension's instructions trap as
//! illegal instruction, and `misa` reflects the enabled set. The
//! checks happen at decode time, so the execution hot path pays
//! nothing for configurability.
//!
//! `xlen` selects the register width: [`Xlen::Rv32`] for an RV32
//! hart (Sv32 MMU, 32-bit CSRs, no W-form/doubleword integer
//! instructions, compressed FP word loads/stores) or
//! [`Xlen::Rv64`] for RV64 (Sv39).

use crate::float::Fmt;

/// Register width of a hart.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Xlen {
    /// 32-bit registers (RV32).
    Rv32,
    /// 64-bit registers (RV64).
    Rv64,
}

impl Xlen {
    /// Width in bits: 32 or 64.
    pub fn bits(self) -> u8 {
        match self {
            Xlen::Rv32 => 32,
            Xlen::Rv64 => 64,
        }
    }
}

/// Which extensions a hart implements.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Register width.
    pub xlen: Xlen,
    /// M: integer multiply/divide.
    pub m: bool,
    /// A: atomics (LR/SC/AMO).
    pub a: bool,
    /// F: single-precision floating point. Disabling F also
    /// disables D (D requires F) and removes the FP CSRs.
    pub f: bool,
    /// D: double-precision floating point (requires F).
    pub d: bool,
    /// C: compressed instructions.
    pub c: bool,
    /// S: supervisor mode (S CSRs, sret/sfence.vma, Sv32/Sv39,
    /// trap delegation). Disabling it makes the S CSRs and
    /// sret/sfence.vma trap illegal, clears the misa S bit, treats
    /// MPP=01 as U, and disables delegation.
    pub s: bool,
    /// U: user mode. Disabling it clears the misa U bit and makes
    /// MPP/SPP unable to hold U (WARL-mapped to S, or M when S is
    /// also disabled).
    pub u: bool,
}

impl Config {
    /// RV64GC preset: I + M + A + F + D + C + S + U (plus
    /// Zicsr/Zifencei, which are always present). This is the
    /// default configuration: every extension enabled.
    pub fn rv64gc() -> Config {
        Config {
            xlen: Xlen::Rv64,
            m: true,
            a: true,
            f: true,
            d: true,
            c: true,
            s: true,
            u: true,
        }
    }

    /// Bare RV64I: no optional extensions.
    pub fn rv64i() -> Config {
        Config {
            xlen: Xlen::Rv64,
            m: false,
            a: false,
            f: false,
            d: false,
            c: false,
            s: false,
            u: false,
        }
    }

    /// RV32GC preset: like [`Config::rv64gc`] at 32-bit width.
    pub fn rv32gc() -> Config {
        Config {
            xlen: Xlen::Rv32,
            ..Config::rv64gc()
        }
    }

    /// Bare RV32I: no optional extensions.
    pub fn rv32i() -> Config {
        Config {
            xlen: Xlen::Rv32,
            ..Config::rv64i()
        }
    }

    /// Whether this is an RV32 configuration.
    pub fn is_rv32(&self) -> bool {
        self.xlen == Xlen::Rv32
    }

    /// Apply cross-extension rules: D requires F, and S requires U
    /// (the supported privilege combinations are M, M+U, M+S+U).
    pub fn normalized(mut self) -> Config {
        if !self.f {
            self.d = false;
        }
        if self.s {
            self.u = true;
        }
        self
    }

    /// Whether FP instructions of `fmt` are enabled.
    pub fn fp_enabled(&self, fmt: Fmt) -> bool {
        match fmt {
            Fmt::S => self.f,
            Fmt::D => self.f && self.d,
        }
    }

    /// The `misa` value for this configuration (MXL=1 for RV32,
    /// MXL=2 for RV64, in the top two bits of the register).
    pub fn misa(&self) -> u64 {
        let cfg = self.normalized();
        let mut misa = if cfg.is_rv32() {
            (1u64 << 30) | (1 << 8) // MXL=1, I
        } else {
            (2u64 << 62) | (1 << 8) // MXL=2, I
        };
        if cfg.m {
            misa |= 1 << 12;
        }
        if cfg.a {
            misa |= 1 << 0;
        }
        if cfg.f {
            misa |= 1 << 5;
        }
        if cfg.d {
            misa |= 1 << 3;
        }
        if cfg.c {
            misa |= 1 << 2;
        }
        if cfg.s {
            misa |= 1 << 18;
        }
        if cfg.u {
            misa |= 1 << 20;
        }
        misa
    }
}

impl Default for Config {
    fn default() -> Config {
        Config::rv64gc()
    }
}
