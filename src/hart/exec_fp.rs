//! Floating-point instruction execution (F and D extensions).
//!
//! `mstatus.FS` gates everything here: with FS=0 every FP
//! instruction traps as illegal. Writing an FP register, writing an
//! FP CSR (handled in `exec_csr`), or raising exception flags sets
//! FS=Dirty; pure reads (`fsd`, `fmv.x.*`, `fclass`, exact
//! conversions to integer) do not.

use crate::bus::Bus;
use crate::csr;
use crate::decode::{Decoded, FpOp, Inst};
use crate::float::{self, Cmp, Fmt, Rm};
use crate::hart::{Access, Flow, Hart};

impl Hart {
    pub(crate) fn fs_off(&self) -> bool {
        self.csr.mstatus & csr::MSTATUS_FS_MASK == 0
    }

    pub(crate) fn mark_fs_dirty(&mut self) {
        self.csr.mstatus |= csr::MSTATUS_FS_MASK;
    }

    /// Read an FP register in `fmt`, applying the NaN-boxing rule
    /// for S: an improperly boxed value reads as the canonical NaN.
    fn read_freg(&self, reg: u8, fmt: Fmt) -> u64 {
        let value = self.fregs[reg as usize];
        match fmt {
            Fmt::D => value,
            Fmt::S => {
                if value >> 32 == 0xffff_ffff {
                    value & 0xffff_ffff
                } else {
                    Fmt::S.canonical_nan()
                }
            }
        }
    }

    /// Write an FP register, NaN-boxing S results, and set FS=Dirty.
    fn write_freg(&mut self, reg: u8, fmt: Fmt, bits: u64) {
        self.fregs[reg as usize] = match fmt {
            Fmt::D => bits,
            Fmt::S => 0xffff_ffff_0000_0000 | (bits & 0xffff_ffff),
        };
        self.mark_fs_dirty();
    }

    /// Accrue exception flags; raising any flag dirties FS (fflags
    /// is FP state).
    fn add_flags(&mut self, flags: u32) {
        if flags != 0 {
            self.csr.fflags |= flags & 0x1f;
            self.mark_fs_dirty();
        }
    }

    /// Resolve an `rm` field: 7 means dynamic (frm). Decode already
    /// rejected 5/6, and frm writes are WARL-filtered to 0..=4, so
    /// this only fails if the host poked an invalid frm directly.
    fn resolve_rm(&self, rm: u8) -> Option<Rm> {
        if rm == 7 {
            Rm::from_field(self.csr.frm as u8)
        } else {
            Rm::from_field(rm)
        }
    }

    #[inline(never)]
    pub(crate) fn exec_fp(&mut self, bus: &mut impl Bus, dec: &Decoded) -> Flow {
        if self.fs_off() {
            return Flow::Trap {
                cause: 2,
                tval: dec.raw as u64,
            };
        }
        match dec.inst {
            Inst::FpLoad { fmt, rd, rs1, imm } => {
                let addr = self.regs[rs1 as usize].wrapping_add(imm as u64);
                let size = match fmt {
                    Fmt::S => 4,
                    Fmt::D => 8,
                };
                match self.read_mem(bus, addr, size, Access::Load) {
                    Ok(value) => {
                        self.write_freg(rd, fmt, value);
                        Flow::Next
                    }
                    Err(f) => Flow::Trap {
                        cause: f.cause,
                        tval: f.tval,
                    },
                }
            }
            Inst::FpStore { fmt, rs1, rs2, imm } => {
                let addr = self.regs[rs1 as usize].wrapping_add(imm as u64);
                // FP stores are transfer operations: they move the
                // low bits out of the register ignoring NaN-boxing,
                // exactly like fmv.x.w.
                let value = self.fregs[rs2 as usize];
                let size = match fmt {
                    Fmt::S => 4,
                    Fmt::D => 8,
                };
                match self.write_mem(bus, addr, size, value, Access::Store) {
                    Ok(()) => Flow::Next,
                    Err(f) => Flow::Trap {
                        cause: f.cause,
                        tval: f.tval,
                    },
                }
            }
            Inst::FpFma {
                fmt,
                rd,
                rs1,
                rs2,
                rs3,
                rm,
                negate_product,
                negate_addend,
            } => {
                let Some(rm) = self.resolve_rm(rm) else {
                    return Flow::Trap {
                        cause: 2,
                        tval: dec.raw as u64,
                    };
                };
                let a = self.read_freg(rs1, fmt);
                let b = self.read_freg(rs2, fmt);
                let c = self.read_freg(rs3, fmt);
                let (bits, flags) = float::fma(a, b, c, fmt, rm, negate_product, negate_addend);
                self.add_flags(flags);
                self.write_freg(rd, fmt, bits);
                Flow::Next
            }
            Inst::Fp {
                op,
                fmt,
                rd,
                rs1,
                rs2,
                rm,
            } => self.exec_op_fp(op, fmt, rd, rs1, rs2, rm, dec),
            _ => unreachable!("exec_fp called with non-FP instruction"),
        }
    }

    #[allow(clippy::too_many_arguments)]
    #[inline(always)]
    fn exec_op_fp(
        &mut self,
        op: FpOp,
        fmt: Fmt,
        rd: u8,
        rs1: u8,
        rs2: u8,
        rm: u8,
        dec: &Decoded,
    ) -> Flow {
        let illegal = Flow::Trap {
            cause: 2,
            tval: dec.raw as u64,
        };
        match op {
            FpOp::Add | FpOp::Sub | FpOp::Mul | FpOp::Div => {
                let Some(rm) = self.resolve_rm(rm) else {
                    return illegal;
                };
                let a = self.read_freg(rs1, fmt);
                let b = self.read_freg(rs2, fmt);
                let (bits, flags) = match op {
                    FpOp::Add => float::add(a, b, fmt, rm),
                    FpOp::Sub => float::sub(a, b, fmt, rm),
                    FpOp::Mul => float::mul(a, b, fmt, rm),
                    _ => float::div(a, b, fmt, rm),
                };
                self.add_flags(flags);
                self.write_freg(rd, fmt, bits);
            }
            FpOp::Sqrt => {
                let Some(rm) = self.resolve_rm(rm) else {
                    return illegal;
                };
                let a = self.read_freg(rs1, fmt);
                let (bits, flags) = float::sqrt(a, fmt, rm);
                self.add_flags(flags);
                self.write_freg(rd, fmt, bits);
            }
            FpOp::Sgnj | FpOp::Sgnjn | FpOp::Sgnjx => {
                // Raw bit operation, payloads preserved; operands
                // still pass through the NaN-boxing read rule.
                let a = self.read_freg(rs1, fmt);
                let b = self.read_freg(rs2, fmt);
                let sign_bit = fmt.sign_bit();
                let sign = match op {
                    FpOp::Sgnj => b & sign_bit,
                    FpOp::Sgnjn => !b & sign_bit,
                    _ => (a ^ b) & sign_bit,
                };
                self.write_freg(rd, fmt, (a & !sign_bit) | sign);
            }
            FpOp::Min | FpOp::Max => {
                let a = self.read_freg(rs1, fmt);
                let b = self.read_freg(rs2, fmt);
                let (bits, flags) = if op == FpOp::Min {
                    float::min(a, b, fmt)
                } else {
                    float::max(a, b, fmt)
                };
                self.add_flags(flags);
                self.write_freg(rd, fmt, bits);
            }
            FpOp::Eq | FpOp::Lt | FpOp::Le => {
                let a = self.read_freg(rs1, fmt);
                let b = self.read_freg(rs2, fmt);
                let cmp = match op {
                    FpOp::Eq => Cmp::Eq,
                    FpOp::Lt => Cmp::Lt,
                    _ => Cmp::Le,
                };
                let (result, flags) = float::compare_op(a, b, fmt, cmp);
                self.add_flags(flags);
                self.set_reg(rd, result as u64);
            }
            FpOp::Class => {
                let a = self.read_freg(rs1, fmt);
                self.set_reg(rd, float::class(a, fmt));
            }
            FpOp::MvToInt => {
                // fmv.x.w/d is a bit move: it does not canonicalize an
                // improperly NaN-boxed register, unlike FP operand reads.
                let a = self.fregs[rs1 as usize];
                // fmv.x.w sign-extends the 32-bit pattern.
                let value = match fmt {
                    Fmt::S => a as u32 as i32 as i64 as u64,
                    Fmt::D => a,
                };
                self.set_reg(rd, value);
            }
            FpOp::MvToFp => {
                // fmv.w.x NaN-boxes the 32-bit pattern as-is (done
                // by write_freg); fmv.d.x copies all 64 bits.
                let value = self.regs[rs1 as usize];
                self.write_freg(rd, fmt, value);
            }
            FpOp::CvtToInt(kind) => {
                let Some(rm) = self.resolve_rm(rm) else {
                    return illegal;
                };
                let a = self.read_freg(rs1, fmt);
                let (value, flags) = float::cvt_to_int(a, fmt, kind, rm);
                self.add_flags(flags);
                // W/WU results are sign-extended (masked to 32 bits on RV32).
                let value = if kind.bits() == 32 {
                    value as u32 as i32 as i64 as u64
                } else {
                    value
                };
                self.set_reg(rd, value);
            }
            FpOp::CvtFromInt(kind) => {
                let Some(rm) = self.resolve_rm(rm) else {
                    return illegal;
                };
                let value = self.regs[rs1 as usize];
                let (bits, flags) = float::cvt_from_int(value, kind, fmt, rm);
                self.add_flags(flags);
                self.write_freg(rd, fmt, bits);
            }
            FpOp::CvtFmt => {
                let Some(rm) = self.resolve_rm(rm) else {
                    return illegal;
                };
                let src = match fmt {
                    Fmt::S => Fmt::D,
                    Fmt::D => Fmt::S,
                };
                let a = self.read_freg(rs1, src);
                let (bits, flags) = float::cvt_fmt(a, src, fmt, rm);
                self.add_flags(flags);
                self.write_freg(rd, fmt, bits);
            }
        }
        Flow::Next
    }
}
