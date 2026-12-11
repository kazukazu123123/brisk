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
    Lw,
    Ld,
    Sw,
    Sd,
    Fence,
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
        op: Op::Fence,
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
                op:
                    LoadOp {
                        size: 4,
                        signed: true,
                    },
                rd,
                rs1,
                imm,
            } => (Op::Lw, rd, rs1, 0, imm as i32),
            Inst::Load {
                op: LoadOp { size: 8, .. },
                rd,
                rs1,
                imm,
            } => (Op::Ld, rd, rs1, 0, imm as i32),
            Inst::Store {
                size: 4,
                rs1,
                rs2,
                imm,
            } => (Op::Sw, 0, rs1, rs2, imm as i32),
            Inst::Store {
                size: 8,
                rs1,
                rs2,
                imm,
            } => (Op::Sd, 0, rs1, rs2, imm as i32),
            Inst::Fence => (Op::Fence, 0, 0, 0, 0),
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
            inst.op = Op::Fence;
        }
        inst
    }

    pub(super) fn is_integer(&self) -> bool {
        !matches!(self.op, Op::Lw | Op::Ld | Op::Sw | Op::Sd | Op::Other)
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
            Op::Fence => return,
            _ => unreachable!("register-only instruction"),
        };
        regs[rd] = result & mask;
    }

    fn other(decoded: Decoded, offset: u8, other: &mut Vec<Decoded>) -> Self {
        let index = other.len();
        other.push(decoded);
        Self {
            op: Op::Other,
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
    ) -> Flow {
        let regs = inst.regs as usize;
        let rd = (regs & 31) as u8;
        let rs1 = (regs >> 5) & 31;
        let rs2 = (regs >> 10) & 31;
        let imm = inst.arg as i64 as u64;
        match inst.op {
            Op::Lw | Op::Ld => {
                let addr = self.regs[rs1].wrapping_add(imm);
                let word = matches!(inst.op, Op::Lw);
                let value = match self.read_mem(bus, addr, if word { 4 } else { 8 }, Access::Load) {
                    Ok(value) if word => value as i32 as i64 as u64,
                    Ok(value) => value,
                    Err(fault) => {
                        return Flow::Trap {
                            cause: fault.cause,
                            tval: fault.tval,
                        };
                    }
                };
                self.set_reg(rd, value);
                Flow::Next
            }
            Op::Sw | Op::Sd => {
                let addr = self.regs[rs1].wrapping_add(imm);
                let size = if matches!(inst.op, Op::Sw) { 4 } else { 8 };
                match self.write_mem(bus, addr, size, self.regs[rs2], Access::Store) {
                    Ok(()) => Flow::Next,
                    Err(fault) => Flow::Trap {
                        cause: fault.cause,
                        tval: fault.tval,
                    },
                }
            }
            Op::Other => self.exec(
                bus,
                &other[inst.arg as usize],
                inst.pc(block_pc, self.xlen_mask),
            ),
            _ => {
                inst.exec_integer(&mut self.regs, block_pc, self.xlen_mask);
                Flow::Next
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
