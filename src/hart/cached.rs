//! Compact execution records for common instructions. The public decoder
//! retains its full representation, including the raw bits used by traps.

use crate::bus::Bus;
use crate::decode::{AluOp, Decoded, Inst, LoadOp};

use super::{Access, Flow, Hart};

#[derive(Clone, Copy)]
enum Op {
    Lui,
    Auipc,
    Addi,
    Xori,
    Ori,
    Andi,
    Slli,
    Srli,
    Srai,
    Add,
    Sub,
    Xor,
    Or,
    And,
    Mul,
    Sll,
    Srl,
    Sra,
    Lb,
    Lbu,
    Lh,
    Lhu,
    Lw,
    Lwu,
    Ld,
    Sb,
    Sh,
    Sw,
    Sd,
    Nop,
    Fp,
    PrivilegedOrAtomic,
    Other,
}

/// Five bits per register and a byte offset within a 32-instruction block.
#[derive(Clone, Copy)]
pub(super) struct CachedInst {
    op: Op,
    pub(super) offset: u8,
    regs: u16,
    arg: i32,
}

impl CachedInst {
    pub(super) const EMPTY: Self = Self {
        op: Op::Nop,
        offset: 0,
        regs: 0,
        arg: 0,
    };

    pub(super) fn lower(
        decoded: Decoded,
        offset: u8,
        is32: bool,
        other: &mut Vec<Decoded>,
    ) -> Self {
        let (op, rd, rs1, rs2, arg) = match decoded.inst {
            Inst::Lui { rd, imm } => (Op::Lui, rd, 0, 0, imm as i32),
            Inst::Auipc { rd, imm } => (Op::Auipc, rd, 0, 0, imm as i32),
            Inst::AluImm { op, rd, rs1, imm } => {
                let op = match op {
                    AluOp::Add => Op::Addi,
                    AluOp::Xor => Op::Xori,
                    AluOp::Or => Op::Ori,
                    AluOp::And => Op::Andi,
                    AluOp::Sll => {
                        let count = if is32 { imm & 31 } else { imm };
                        return Self::new(Op::Slli, offset, rd, rs1, 0, count as i32);
                    }
                    AluOp::Srl if !is32 => Op::Srli,
                    AluOp::Sra if !is32 => Op::Srai,
                    _ => return Self::other(decoded, offset, other),
                };
                (op, rd, rs1, 0, imm as i32)
            }
            Inst::Alu { op, rd, rs1, rs2 } => {
                let op = match op {
                    AluOp::Add => Op::Add,
                    AluOp::Sub => Op::Sub,
                    AluOp::Xor => Op::Xor,
                    AluOp::Or => Op::Or,
                    AluOp::And => Op::And,
                    AluOp::Mul => Op::Mul,
                    AluOp::Sll if !is32 => Op::Sll,
                    AluOp::Srl if !is32 => Op::Srl,
                    AluOp::Sra if !is32 => Op::Sra,
                    _ => return Self::other(decoded, offset, other),
                };
                (op, rd, rs1, rs2, 0)
            }
            Inst::Load {
                op: LoadOp { size, signed },
                rd,
                rs1,
                imm,
            } => {
                let op = match (size, signed) {
                    (1, true) => Op::Lb,
                    (1, false) => Op::Lbu,
                    (2, true) => Op::Lh,
                    (2, false) => Op::Lhu,
                    (4, true) => Op::Lw,
                    (4, false) => Op::Lwu,
                    (8, _) => Op::Ld,
                    _ => unreachable!("decoded load width"),
                };
                (op, rd, rs1, 0, imm as i32)
            }
            Inst::Store {
                size,
                rs1,
                rs2,
                imm,
            } => {
                let op = match size {
                    1 => Op::Sb,
                    2 => Op::Sh,
                    4 => Op::Sw,
                    8 => Op::Sd,
                    _ => unreachable!("decoded store width"),
                };
                (op, 0, rs1, rs2, imm as i32)
            }
            Inst::FpLoad { .. } | Inst::FpStore { .. } | Inst::Fp { .. } | Inst::FpFma { .. } => {
                return Self::with_decoded(Op::Fp, decoded, offset, other);
            }
            Inst::Lr { .. }
            | Inst::Sc { .. }
            | Inst::Amo { .. }
            | Inst::Mret
            | Inst::Sret
            | Inst::SfenceVma
            | Inst::Wfi => {
                return Self::with_decoded(Op::PrivilegedOrAtomic, decoded, offset, other);
            }
            _ => return Self::other(decoded, offset, other),
        };
        Self::new(op, offset, rd, rs1, rs2, arg)
    }

    fn new(op: Op, offset: u8, rd: u8, rs1: u8, rs2: u8, arg: i32) -> Self {
        let mut inst = Self {
            op,
            offset,
            regs: (rd as u16) | ((rs1 as u16) << 5) | ((rs2 as u16) << 10),
            arg,
        };
        if rd == 0 && inst.is_integer() {
            inst.op = Op::Nop;
        }
        inst
    }

    pub(super) fn link(rd: u8) -> Self {
        // AUIPC with an immediate of zero writes the supplied PC.
        Self::new(Op::Auipc, 0, rd, 0, 0, 0)
    }

    pub(super) fn is_integer(&self) -> bool {
        !matches!(self.op, Op::Other | Op::Fp | Op::PrivilegedOrAtomic) && !self.is_memory()
    }

    pub(super) fn is_memory(&self) -> bool {
        matches!(
            self.op,
            Op::Lb
                | Op::Lbu
                | Op::Lh
                | Op::Lhu
                | Op::Lw
                | Op::Lwu
                | Op::Ld
                | Op::Sb
                | Op::Sh
                | Op::Sw
                | Op::Sd
        )
    }

    #[inline(always)]
    fn exec_integer(&self, regs: &mut [u64; 32], block_pc: u64, mask: u64) {
        let packed = self.regs as usize;
        let rd = packed & 31;
        let rs1 = (packed >> 5) & 31;
        let rs2 = (packed >> 10) & 31;
        let imm = self.arg as i64 as u64;
        let result = match self.op {
            Op::Lui => imm,
            Op::Auipc => self.pc(block_pc, mask).wrapping_add(imm),
            Op::Addi => regs[rs1].wrapping_add(imm),
            Op::Xori => regs[rs1] ^ imm,
            Op::Ori => regs[rs1] | imm,
            Op::Andi => regs[rs1] & imm,
            Op::Slli => regs[rs1].wrapping_shl(imm as u32),
            Op::Srli => regs[rs1].wrapping_shr(imm as u32),
            Op::Srai => (regs[rs1] as i64).wrapping_shr(imm as u32) as u64,
            Op::Add => regs[rs1].wrapping_add(regs[rs2]),
            Op::Sub => regs[rs1].wrapping_sub(regs[rs2]),
            Op::Xor => regs[rs1] ^ regs[rs2],
            Op::Or => regs[rs1] | regs[rs2],
            Op::And => regs[rs1] & regs[rs2],
            Op::Mul => regs[rs1].wrapping_mul(regs[rs2]),
            Op::Sll => regs[rs1].wrapping_shl(regs[rs2] as u32),
            Op::Srl => regs[rs1].wrapping_shr(regs[rs2] as u32),
            Op::Sra => (regs[rs1] as i64).wrapping_shr(regs[rs2] as u32) as u64,
            Op::Nop => return,
            _ => unreachable!("register-only instruction"),
        };
        regs[rd] = result & mask;
    }

    fn other(decoded: Decoded, offset: u8, other: &mut Vec<Decoded>) -> Self {
        Self::with_decoded(Op::Other, decoded, offset, other)
    }

    fn with_decoded(op: Op, decoded: Decoded, offset: u8, other: &mut Vec<Decoded>) -> Self {
        let index = other.len();
        other.push(decoded);
        Self {
            op,
            offset,
            regs: 0,
            arg: index as i32,
        }
    }

    #[inline]
    pub(super) fn pc(&self, base: u64, mask: u64) -> u64 {
        base.wrapping_add(self.offset as u64) & mask
    }
}

impl Hart {
    #[inline(always)]
    pub(super) fn exec_cached(
        &mut self,
        bus: &mut impl Bus,
        inst: &CachedInst,
        other: &[Decoded],
        block_pc: u64,
        fast_data: bool,
        mask: u64,
        steps_before: u64,
        retired_before: u64,
    ) -> Flow {
        let regs = inst.regs as usize;
        let rd = (regs & 31) as u8;
        let rs1 = (regs >> 5) & 31;
        let rs2 = (regs >> 10) & 31;
        let addr = || self.regs[rs1].wrapping_add(inst.arg as i64 as u64);
        match inst.op {
            Op::Lb => self.load_cached::<1, true>(bus, addr(), rd, fast_data, mask),
            Op::Lbu => self.load_cached::<1, false>(bus, addr(), rd, fast_data, mask),
            Op::Lh => self.load_cached::<2, true>(bus, addr(), rd, fast_data, mask),
            Op::Lhu => self.load_cached::<2, false>(bus, addr(), rd, fast_data, mask),
            Op::Lw => self.load_cached::<4, true>(bus, addr(), rd, fast_data, mask),
            Op::Lwu => self.load_cached::<4, false>(bus, addr(), rd, fast_data, mask),
            Op::Ld => self.load_cached::<8, false>(bus, addr(), rd, fast_data, mask),
            Op::Sb => self.store_cached::<1>(bus, addr(), self.regs[rs2], fast_data, mask),
            Op::Sh => self.store_cached::<2>(bus, addr(), self.regs[rs2], fast_data, mask),
            Op::Sw => self.store_cached::<4>(bus, addr(), self.regs[rs2], fast_data, mask),
            Op::Sd => self.store_cached::<8>(bus, addr(), self.regs[rs2], fast_data, mask),
            Op::Fp => self.exec_fp(bus, &other[inst.arg as usize]),
            Op::PrivilegedOrAtomic => self.exec_cold(bus, &other[inst.arg as usize]),
            Op::Other => self.exec(
                bus,
                &other[inst.arg as usize],
                inst.pc(block_pc, mask),
                steps_before,
                retired_before,
            ),
            _ => {
                inst.exec_integer(&mut self.regs, block_pc, mask);
                Flow::Next
            }
        }
    }

    #[inline(always)]
    fn load_cached<const SIZE: u8, const SIGNED: bool>(
        &mut self,
        bus: &mut impl Bus,
        addr: u64,
        rd: u8,
        fast_data: bool,
        mask: u64,
    ) -> Flow {
        let addr = addr & mask;
        let result = if fast_data && addr & (SIZE as u64 - 1) == 0 {
            self.phys_read(bus, addr, SIZE)
                .map_err(|_| super::Fault::access(Access::Load, addr))
        } else {
            self.read_mem_pa(bus, addr, SIZE, Access::Load)
                .map(|(value, _)| value)
        };
        match result {
            Ok(value) => {
                let value = if SIGNED {
                    let shift = (8 - SIZE) * 8;
                    (((value << shift) as i64) >> shift) as u64
                } else {
                    value
                };
                if rd != 0 {
                    self.regs[(rd & 31) as usize] = value & mask;
                }
                Flow::Next
            }
            Err(fault) => Flow::Trap {
                cause: fault.cause,
                tval: fault.tval,
            },
        }
    }

    #[inline(always)]
    fn store_cached<const SIZE: u8>(
        &mut self,
        bus: &mut impl Bus,
        addr: u64,
        value: u64,
        fast_data: bool,
        mask: u64,
    ) -> Flow {
        let addr = addr & mask;
        let result = if fast_data && addr & (SIZE as u64 - 1) == 0 {
            self.phys_write(bus, addr, SIZE, value)
                .map_err(|_| super::Fault::access(Access::Store, addr))
        } else {
            self.write_mem(bus, addr, SIZE, value, Access::Store)
        };
        match result {
            Ok(()) => Flow::Next,
            Err(fault) => Flow::Trap {
                cause: fault.cause,
                tval: fault.tval,
            },
        }
    }

    #[inline(never)]
    pub(super) fn repeat_integer_trace<const RV32: bool>(
        &mut self,
        trace: &[(CachedInst, u64)],
        iterations: u64,
    ) {
        let mask = if RV32 { u32::MAX as u64 } else { u64::MAX };
        for _ in 0..iterations {
            for &(inst, pc) in trace {
                inst.exec_integer(&mut self.regs, pc, mask);
            }
        }
    }

    pub(super) fn repeat_integer_block<const RV32: bool>(
        &mut self,
        body: &[CachedInst],
        pc: u64,
        link_rd: u8,
        link_pc: u64,
        iterations: u64,
    ) {
        let mask = if RV32 { u32::MAX as u64 } else { u64::MAX };
        for _ in 0..iterations {
            for inst in body {
                inst.exec_integer(&mut self.regs, pc, mask);
            }
            if link_rd != 0 {
                self.regs[(link_rd & 31) as usize] = link_pc;
            }
        }
    }
}
