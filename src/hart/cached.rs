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
                    AluOp::Sll if !is32 => Op::Slli,
                    AluOp::Sll => return Self::other(decoded, offset, other),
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
        Self {
            op,
            offset,
            regs: (rd as u16) | ((rs1 as u16) << 5) | ((rs2 as u16) << 10),
            arg,
        }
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
        let result = match inst.op {
            Op::Lui => imm,
            Op::Auipc => inst.pc(block_pc, self.xlen_mask).wrapping_add(imm),
            Op::Addi => self.regs[rs1].wrapping_add(imm),
            Op::Xori => self.regs[rs1] ^ imm,
            Op::Ori => self.regs[rs1] | imm,
            Op::Andi => self.regs[rs1] & imm,
            Op::Slli => self.regs[rs1].wrapping_shl(imm as u32),
            Op::Srli => self.regs[rs1].wrapping_shr(imm as u32),
            Op::Srai => (self.regs[rs1] as i64).wrapping_shr(imm as u32) as u64,
            Op::Add => self.regs[rs1].wrapping_add(self.regs[rs2]),
            Op::Sub => self.regs[rs1].wrapping_sub(self.regs[rs2]),
            Op::Xor => self.regs[rs1] ^ self.regs[rs2],
            Op::Or => self.regs[rs1] | self.regs[rs2],
            Op::And => self.regs[rs1] & self.regs[rs2],
            Op::Mul => self.regs[rs1].wrapping_mul(self.regs[rs2]),
            Op::Sll => self.regs[rs1].wrapping_shl(self.regs[rs2] as u32),
            Op::Srl => self.regs[rs1].wrapping_shr(self.regs[rs2] as u32),
            Op::Sra => (self.regs[rs1] as i64).wrapping_shr(self.regs[rs2] as u32) as u64,
            Op::Lw | Op::Ld => {
                let addr = self.regs[rs1].wrapping_add(imm);
                let word = matches!(inst.op, Op::Lw);
                match self.read_mem(bus, addr, if word { 4 } else { 8 }, Access::Load) {
                    Ok(value) if word => value as i32 as i64 as u64,
                    Ok(value) => value,
                    Err(fault) => {
                        return Flow::Trap {
                            cause: fault.cause,
                            tval: fault.tval,
                        };
                    }
                }
            }
            Op::Sw | Op::Sd => {
                let addr = self.regs[rs1].wrapping_add(imm);
                let size = if matches!(inst.op, Op::Sw) { 4 } else { 8 };
                return match self.write_mem(bus, addr, size, self.regs[rs2], Access::Store) {
                    Ok(()) => Flow::Next,
                    Err(fault) => Flow::Trap {
                        cause: fault.cause,
                        tval: fault.tval,
                    },
                };
            }
            Op::Fence => return Flow::Next,
            Op::Other => {
                return self.exec(
                    bus,
                    &other[inst.arg as usize],
                    inst.pc(block_pc, self.xlen_mask),
                );
            }
        };
        self.set_reg(rd, result);
        Flow::Next
    }
}
