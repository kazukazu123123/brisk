//! Single-instruction execution.

use crate::bus::{AtomicOp, Bus};
use crate::csr::{self, addr};
use crate::decode::{AluOp, BranchOp, CsrOp, Decoded, Inst};
use crate::hart::{Access, Fault, Flow, Hart, Priv};

impl Hart {
    #[inline]
    pub(crate) fn exec(
        &mut self,
        bus: &mut impl Bus,
        dec: &Decoded,
        pc: u64,
        steps_before: u64,
        retired_before: u64,
    ) -> Flow {
        match dec.inst {
            Inst::Lui { rd, imm } => {
                self.set_reg(rd, imm);
                Flow::Next
            }
            Inst::Auipc { rd, imm } => {
                self.set_reg(rd, pc.wrapping_add(imm));
                Flow::Next
            }
            Inst::Jal { rd, off } => {
                self.set_reg(rd, pc.wrapping_add(dec.len as u64));
                Flow::Jump(pc.wrapping_add(off as u64))
            }
            Inst::Jalr { rd, rs1, imm } => {
                let target = self.regs[rs1 as usize].wrapping_add(imm as u64) & !0x1;
                self.set_reg(rd, pc.wrapping_add(dec.len as u64));
                Flow::Jump(target)
            }
            Inst::Branch { op, rs1, rs2, off } => {
                let a = self.regs[rs1 as usize];
                let b = self.regs[rs2 as usize];
                // On RV32 registers hold zero-extended 32-bit
                // values, so signed compares go through i32.
                let taken = if self.is32 {
                    match op {
                        BranchOp::Eq => a == b,
                        BranchOp::Ne => a != b,
                        BranchOp::Lt => (a as u32 as i32) < (b as u32 as i32),
                        BranchOp::Ge => (a as u32 as i32) >= (b as u32 as i32),
                        BranchOp::Ltu => a < b,
                        BranchOp::Geu => a >= b,
                    }
                } else {
                    match op {
                        BranchOp::Eq => a == b,
                        BranchOp::Ne => a != b,
                        BranchOp::Lt => (a as i64) < (b as i64),
                        BranchOp::Ge => (a as i64) >= (b as i64),
                        BranchOp::Ltu => a < b,
                        BranchOp::Geu => a >= b,
                    }
                };
                if taken {
                    Flow::Jump(pc.wrapping_add(off as u64))
                } else {
                    Flow::Next
                }
            }
            Inst::Load { op, rd, rs1, imm } => {
                let addr = self.regs[rs1 as usize].wrapping_add(imm as u64);
                match self.read_mem(bus, addr, op.size, Access::Load) {
                    Ok(value) => {
                        let value = if op.signed {
                            sign_extend(value, op.size)
                        } else {
                            value
                        };
                        self.set_reg(rd, value);
                        Flow::Next
                    }
                    Err(f) => Flow::Trap {
                        cause: f.cause,
                        tval: f.tval,
                    },
                }
            }
            Inst::Store {
                size,
                rs1,
                rs2,
                imm,
            } => {
                let addr = self.regs[rs1 as usize].wrapping_add(imm as u64);
                let value = self.regs[rs2 as usize];
                match self.write_mem(bus, addr, size, value, Access::Store) {
                    Ok(()) => Flow::Next,
                    Err(f) => Flow::Trap {
                        cause: f.cause,
                        tval: f.tval,
                    },
                }
            }
            Inst::AluImm { op, rd, rs1, imm } => {
                let a = self.regs[rs1 as usize];
                let value = if self.is32 {
                    alu_imm32(op, a, imm)
                } else {
                    alu_imm(op, a, imm)
                };
                self.set_reg(rd, value);
                Flow::Next
            }
            Inst::AluImmW { op, rd, rs1, imm } => {
                let a = self.regs[rs1 as usize];
                self.set_reg(rd, alu_imm_w(op, a, imm));
                Flow::Next
            }
            Inst::Alu { op, rd, rs1, rs2 } => {
                let a = self.regs[rs1 as usize];
                let b = self.regs[rs2 as usize];
                let value = if self.is32 {
                    alu32(op, a, b)
                } else {
                    alu(op, a, b)
                };
                self.set_reg(rd, value);
                Flow::Next
            }
            Inst::AluW { op, rd, rs1, rs2 } => {
                let a = self.regs[rs1 as usize];
                let b = self.regs[rs2 as usize];
                self.set_reg(rd, alu_w(op, a, b));
                Flow::Next
            }
            Inst::Fence { pred, succ } => {
                bus.fence(pred, succ);
                Flow::Next
            }
            Inst::FenceI => {
                self.invalidate_cache();
                bus.fence_i();
                Flow::Next
            }
            Inst::Ecall => Flow::Trap {
                cause: match self.priv_mode {
                    Priv::U => 8,
                    Priv::S => 9,
                    Priv::M => 11,
                },
                tval: 0,
            },
            Inst::Ebreak => Flow::Trap { cause: 3, tval: pc },
            Inst::Csr {
                op,
                rd,
                csr: csr_addr,
                rs1,
            } => self.exec_csr(op, rd, csr_addr, rs1, dec.raw, steps_before, retired_before),
            // Cold arms live in `exec_cold` so the hot dispatch
            // (integer ALU, load/store, control flow) stays small.
            Inst::Lr { .. }
            | Inst::Sc { .. }
            | Inst::Amo { .. }
            | Inst::Mret
            | Inst::Sret
            | Inst::SfenceVma
            | Inst::Wfi => self.exec_cold(bus, dec),
            Inst::FpLoad { .. } | Inst::FpStore { .. } | Inst::Fp { .. } | Inst::FpFma { .. } => {
                self.exec_fp(bus, dec)
            }
        }
    }

    /// Atomics and privilege-return/fence/wait instructions: rare
    /// in hot loops, kept out of the inlined `exec` dispatch.
    #[cold]
    #[inline(never)]
    fn exec_cold(&mut self, bus: &mut impl Bus, dec: &Decoded) -> Flow {
        match dec.inst {
            Inst::Lr {
                rd,
                rs1,
                size,
                order,
            } => {
                let addr = self.regs[rs1 as usize];
                if addr & (size as u64 - 1) != 0 {
                    return Flow::Trap {
                        cause: 4,
                        tval: addr,
                    };
                }
                // The reservation is on the physical address.
                let pa = match self.translate_data(bus, addr, size, Access::Lr) {
                    Ok(pa) => pa,
                    Err(f) => return trap(f),
                };
                match self.phys_load_reserved(bus, pa, size, order) {
                    Ok(value) => {
                        self.reservation = Some(pa);
                        self.set_reg(rd, sign_extend(value, size));
                        Flow::Next
                    }
                    Err(_) => trap(Fault::access(Access::Lr, addr)),
                }
            }
            Inst::Sc {
                rd,
                rs1,
                rs2,
                size,
                order,
            } => {
                let addr = self.regs[rs1 as usize];
                if addr & (size as u64 - 1) != 0 {
                    return Flow::Trap {
                        cause: 6,
                        tval: addr,
                    };
                }
                let pa = match self.translate_data(bus, addr, size, Access::Sc) {
                    Ok(pa) => pa,
                    Err(f) => return trap(f),
                };
                let reserved = self.reservation == Some(pa);
                self.reservation = None;
                if !reserved {
                    bus.reservation_clear();
                    self.set_reg(rd, 1);
                    return Flow::Next;
                }
                let value = self.regs[rs2 as usize];
                match self.phys_store_conditional(bus, pa, size, value, order) {
                    Ok(success) => {
                        self.set_reg(rd, u64::from(!success));
                        Flow::Next
                    }
                    Err(_) => trap(Fault::access(Access::Sc, addr)),
                }
            }
            Inst::Amo {
                op,
                rd,
                rs1,
                rs2,
                size,
                order,
            } => {
                let addr = self.regs[rs1 as usize];
                if addr & (size as u64 - 1) != 0 {
                    return Flow::Trap {
                        cause: 6,
                        tval: addr,
                    };
                }
                let pa = match self.translate_data(bus, addr, size, Access::Amo) {
                    Ok(pa) => pa,
                    Err(f) => return trap(f),
                };
                let operand = self.regs[rs2 as usize];
                let atomic_op = match op {
                    crate::decode::AmoOp::Add => AtomicOp::Add,
                    crate::decode::AmoOp::Swap => AtomicOp::Swap,
                    crate::decode::AmoOp::Xor => AtomicOp::Xor,
                    crate::decode::AmoOp::Or => AtomicOp::Or,
                    crate::decode::AmoOp::And => AtomicOp::And,
                    crate::decode::AmoOp::Min => AtomicOp::Min,
                    crate::decode::AmoOp::Max => AtomicOp::Max,
                    crate::decode::AmoOp::Minu => AtomicOp::Minu,
                    crate::decode::AmoOp::Maxu => AtomicOp::Maxu,
                };
                match self.phys_atomic_rmw(bus, pa, size, atomic_op, operand, order) {
                    Ok(old) => {
                        self.set_reg(rd, sign_extend(old, size));
                        Flow::Next
                    }
                    Err(_) => trap(Fault::access(Access::Amo, addr)),
                }
            }
            Inst::Mret => {
                if self.priv_mode != Priv::M {
                    return illegal(dec.raw);
                }
                let mpp = self.mpp_priv();
                let mpie = self.csr.mstatus & csr::MSTATUS_MPIE;
                self.csr.mstatus &= !(csr::MSTATUS_MIE | csr::MSTATUS_MPIE | csr::MSTATUS_MPP_MASK);
                if mpie != 0 {
                    self.csr.mstatus |= csr::MSTATUS_MIE;
                }
                self.csr.mstatus |= csr::MSTATUS_MPIE;
                // MPP resets to the least-privileged supported mode.
                let least = if self.config.u {
                    0
                } else if self.config.s {
                    1
                } else {
                    3
                };
                self.csr.mstatus |= least << csr::MSTATUS_MPP_SHIFT;
                if mpp != Priv::M {
                    self.csr.mstatus &= !csr::MSTATUS_MPRV;
                }
                self.priv_mode = mpp;
                Flow::Jump(self.csr.mepc)
            }
            Inst::Sret => {
                if !self.config.s
                    || self.priv_mode == Priv::U
                    || (self.priv_mode == Priv::S && self.csr.mstatus & csr::MSTATUS_TSR != 0)
                {
                    return illegal(dec.raw);
                }
                let spp = self.spp_priv();
                let spie = self.csr.mstatus & csr::MSTATUS_SPIE;
                self.csr.mstatus &= !(csr::MSTATUS_SIE | csr::MSTATUS_SPIE | csr::MSTATUS_SPP);
                if spie != 0 {
                    self.csr.mstatus |= csr::MSTATUS_SIE;
                }
                self.csr.mstatus |= csr::MSTATUS_SPIE;
                // SPP resets to U (WARL-mapped to S when U is off).
                if self.csr.normalize_spp(false) {
                    self.csr.mstatus |= csr::MSTATUS_SPP;
                }
                // The new privilege is never M, so MPRV clears.
                self.csr.mstatus &= !csr::MSTATUS_MPRV;
                self.priv_mode = spp;
                Flow::Jump(self.csr.sepc)
            }
            Inst::SfenceVma => {
                if !self.config.s
                    || self.priv_mode == Priv::U
                    || (self.priv_mode == Priv::S && self.csr.mstatus & csr::MSTATUS_TVM != 0)
                {
                    return illegal(dec.raw);
                }
                // Address/ASID operands are ignored: a full flush of
                // TLB and block cache is always correct.
                self.flush_tlb();
                self.invalidate_cache();
                Flow::Next
            }
            Inst::Wfi => {
                // Legal in M and S; illegal in U (an implementation
                // choice the spec allows), and in S when TW=1.
                if self.priv_mode == Priv::U
                    || (self.priv_mode == Priv::S && self.csr.mstatus & csr::MSTATUS_TW != 0)
                {
                    return illegal(dec.raw);
                }
                Flow::Wfi
            }
            _ => unreachable!("exec_cold called with a hot instruction"),
        }
    }

    fn exec_csr(
        &mut self,
        op: CsrOp,
        rd: u8,
        csr_addr: u16,
        rs1: u8,
        raw: u32,
        steps_before: u64,
        retired_before: u64,
    ) -> Flow {
        // Privilege check: CSR address bits [9:8] encode the minimum
        // privilege level.
        let csr_priv = (csr_addr >> 8) & 0x3;
        if (self.priv_mode as u16) < csr_priv {
            return illegal(raw);
        }
        // S-mode CSRs do not exist when S is disabled in the config.
        let is_s_csr = matches!(
            csr_addr,
            addr::SSTATUS
                | addr::SIE
                | addr::STVEC
                | addr::SCOUNTEREN
                | addr::SSCRATCH
                | addr::SEPC
                | addr::SCAUSE
                | addr::STVAL
                | addr::SIP
                | addr::SATP
                | addr::SCONTEXT
                | addr::SENVCFG
        );
        if is_s_csr && !self.config.s {
            return illegal(raw);
        }
        // TVM=1 makes satp access (read or write) illegal in S-mode.
        if csr_addr == addr::SATP
            && self.priv_mode == Priv::S
            && self.csr.mstatus & csr::MSTATUS_TVM != 0
        {
            return illegal(raw);
        }
        // Counter CSRs: S-mode needs the mcounteren bit; U-mode
        // needs mcounteren and (when S exists) scounteren.
        if self.priv_mode != Priv::M {
            let counter_bit = match csr_addr {
                addr::CYCLE | addr::CYCLEH => Some(0),
                addr::TIME | addr::TIMEH => Some(1),
                addr::INSTRET | addr::INSTRETH => Some(2),
                _ => None,
            };
            if let Some(bit) = counter_bit
                && (self.csr.mcounteren & (1 << bit) == 0
                    || (self.priv_mode == Priv::U
                        && self.config.s
                        && self.csr.scounteren & (1 << bit) == 0))
            {
                return illegal(raw);
            }
        }
        // FP CSRs trap when mstatus.FS=0, for reads and writes alike.
        let is_fp_csr = matches!(csr_addr, addr::FFLAGS | addr::FRM | addr::FCSR);
        if is_fp_csr && (!self.config.f || self.fs_off()) {
            return illegal(raw);
        }
        let Some(stored) = self.csr.read(csr_addr) else {
            return illegal(raw);
        };
        // mcycle/minstret are folded in at the end of the run; a
        // guest reading them mid-run must see this run's progress
        // (excluding the CSR instruction itself, not yet retired).
        let old = match csr_addr {
            addr::MCYCLE | addr::CYCLE => {
                stored.wrapping_add(steps_before.wrapping_sub(self.cycle_credit))
            }
            addr::MINSTRET | addr::INSTRET => {
                stored.wrapping_add(retired_before.wrapping_sub(self.retired_credit))
            }
            addr::MCYCLEH | addr::CYCLEH => {
                self.csr
                    .mcycle
                    .wrapping_add(steps_before.wrapping_sub(self.cycle_credit))
                    >> 32
            }
            addr::MINSTRETH | addr::INSTRETH => {
                self.csr
                    .minstret
                    .wrapping_add(retired_before.wrapping_sub(self.retired_credit))
                    >> 32
            }
            _ => stored,
        };
        let (src, write) = match op {
            CsrOp::Rw => (self.regs[rs1 as usize], true),
            CsrOp::Rs => (self.regs[rs1 as usize], rs1 != 0),
            CsrOp::Rc => (self.regs[rs1 as usize], rs1 != 0),
            CsrOp::Rwi => (rs1 as u64, true),
            CsrOp::Rsi => (rs1 as u64, rs1 != 0),
            CsrOp::Rci => (rs1 as u64, rs1 != 0),
        };
        if write {
            // Read-only CSR encoding: bits [11:10] == 0b11.
            if csr_addr & 0xc00 == 0xc00 {
                return illegal(raw);
            }
            let new = match op {
                CsrOp::Rw | CsrOp::Rwi => src,
                CsrOp::Rs | CsrOp::Rsi => old | src,
                CsrOp::Rc | CsrOp::Rci => old & !src,
            };
            if !self.csr.write(csr_addr, new) {
                return illegal(raw);
            }
            match csr_addr {
                addr::MCYCLE | addr::MCYCLEH => self.cycle_credit = steps_before,
                addr::MINSTRET | addr::MINSTRETH => self.retired_credit = retired_before,
                _ => {}
            }
            if is_fp_csr {
                self.mark_fs_dirty();
            }
            // satp writes flush TLB and block cache; PMP writes flush
            // the block cache (cached blocks were fetch-checked
            // against the old PMP configuration). Data accesses
            // re-check PMP per access, so the TLB survives PMP writes.
            if csr_addr == addr::SATP {
                self.flush_tlb();
                self.invalidate_cache();
            } else if (addr::PMPCFG0..=addr::PMPADDR0 + 15).contains(&csr_addr) {
                self.invalidate_cache();
            }
        }
        self.set_reg(rd, old);
        Flow::Next
    }
}

fn trap(f: Fault) -> Flow {
    Flow::Trap {
        cause: f.cause,
        tval: f.tval,
    }
}

fn illegal(raw: u32) -> Flow {
    Flow::Trap {
        cause: 2,
        tval: raw as u64,
    }
}

fn sign_extend(value: u64, size: u8) -> u64 {
    match size {
        1 => value as u8 as i8 as i64 as u64,
        2 => value as u16 as i16 as i64 as u64,
        4 => value as u32 as i32 as i64 as u64,
        _ => value,
    }
}

#[inline(always)]
fn alu_imm(op: AluOp, a: u64, imm: i64) -> u64 {
    match op {
        AluOp::Add => a.wrapping_add(imm as u64),
        AluOp::Slt => ((a as i64) < imm) as u64,
        AluOp::Sltu => (a < imm as u64) as u64,
        AluOp::Xor => a ^ imm as u64,
        AluOp::Or => a | imm as u64,
        AluOp::And => a & imm as u64,
        AluOp::Sll => a << (imm & 0x3f),
        AluOp::Srl => a >> (imm & 0x3f),
        AluOp::Sra => ((a as i64) >> (imm & 0x3f)) as u64,
        _ => unreachable!("immediate form of {op:?}"),
    }
}

#[inline(always)]
fn alu_imm_w(op: AluOp, a: u64, imm: i64) -> u64 {
    let a32 = a as u32;
    let result = match op {
        AluOp::Add => a32.wrapping_add(imm as u32),
        AluOp::Sll => a32 << (imm & 0x1f),
        AluOp::Srl => a32 >> (imm & 0x1f),
        AluOp::Sra => ((a32 as i32) >> (imm & 0x1f)) as u32,
        _ => unreachable!("immediate W form of {op:?}"),
    };
    result as i32 as i64 as u64
}

fn alu(op: AluOp, a: u64, b: u64) -> u64 {
    match op {
        AluOp::Add => a.wrapping_add(b),
        AluOp::Sub => a.wrapping_sub(b),
        AluOp::Sll => a << (b & 0x3f),
        AluOp::Slt => ((a as i64) < (b as i64)) as u64,
        AluOp::Sltu => (a < b) as u64,
        AluOp::Xor => a ^ b,
        AluOp::Srl => a >> (b & 0x3f),
        AluOp::Sra => ((a as i64) >> (b & 0x3f)) as u64,
        AluOp::Or => a | b,
        AluOp::And => a & b,
        AluOp::Mul => a.wrapping_mul(b),
        AluOp::Mulh => (((a as i64) as i128 * (b as i64) as i128) >> 64) as u64,
        AluOp::Mulhsu => (((a as i64) as i128 * b as i128) >> 64) as u64,
        AluOp::Mulhu => ((a as u128 * b as u128) >> 64) as u64,
        AluOp::Div => {
            if b == 0 {
                u64::MAX
            } else if a == i64::MIN as u64 && b == u64::MAX {
                a // overflow: quotient is the dividend
            } else {
                ((a as i64) / (b as i64)) as u64
            }
        }
        AluOp::Divu => {
            if b == 0 {
                u64::MAX
            } else {
                a / b
            }
        }
        AluOp::Rem => {
            if b == 0 {
                a
            } else if a == i64::MIN as u64 && b == u64::MAX {
                0
            } else {
                ((a as i64) % (b as i64)) as u64
            }
        }
        AluOp::Remu => {
            if b == 0 {
                a
            } else {
                a % b
            }
        }
    }
}

fn alu_w(op: AluOp, a: u64, b: u64) -> u64 {
    let a32 = a as u32;
    let b32 = b as u32;
    let result = match op {
        AluOp::Add => a32.wrapping_add(b32),
        AluOp::Sub => a32.wrapping_sub(b32),
        AluOp::Sll => a32 << (b32 & 0x1f),
        AluOp::Srl => a32 >> (b32 & 0x1f),
        AluOp::Sra => ((a32 as i32) >> (b32 & 0x1f)) as u32,
        AluOp::Mul => a32.wrapping_mul(b32),
        AluOp::Div => {
            if b32 == 0 {
                u32::MAX
            } else if a32 == i32::MIN as u32 && b32 == u32::MAX {
                a32
            } else {
                ((a32 as i32) / (b32 as i32)) as u32
            }
        }
        AluOp::Divu => {
            if b32 == 0 {
                u32::MAX
            } else {
                a32 / b32
            }
        }
        AluOp::Rem => {
            if b32 == 0 {
                a32
            } else if a32 == i32::MIN as u32 && b32 == u32::MAX {
                0
            } else {
                ((a32 as i32) % (b32 as i32)) as u32
            }
        }
        AluOp::Remu => {
            if b32 == 0 {
                a32
            } else {
                a32 % b32
            }
        }
        _ => unreachable!("W form of {op:?}"),
    };
    result as i32 as i64 as u64
}

/// RV32 OP-IMM semantics. Registers hold zero-extended 32-bit
/// values; results are masked to 32 bits by `set_reg`, so ops whose
/// low 32 bits agree with the RV64 W forms reuse them.
#[inline(always)]
fn alu_imm32(op: AluOp, a: u64, imm: i64) -> u64 {
    match op {
        AluOp::Add | AluOp::Sll | AluOp::Srl | AluOp::Sra => alu_imm_w(op, a, imm),
        AluOp::Slt => ((a as u32 as i32) < imm as i32) as u64,
        // sltiu: the immediate is sign-extended to 32 bits, then
        // compared unsigned.
        AluOp::Sltu => ((a as u32) < imm as u32) as u64,
        AluOp::Xor => a ^ imm as u64,
        AluOp::Or => a | imm as u64,
        AluOp::And => a & imm as u64,
        _ => unreachable!("immediate form of {op:?}"),
    }
}

/// RV32 OP semantics (see `alu_imm32` for the storage convention).
fn alu32(op: AluOp, a: u64, b: u64) -> u64 {
    match op {
        AluOp::Add
        | AluOp::Sub
        | AluOp::Sll
        | AluOp::Srl
        | AluOp::Sra
        | AluOp::Mul
        | AluOp::Div
        | AluOp::Divu
        | AluOp::Rem
        | AluOp::Remu => alu_w(op, a, b),
        AluOp::Slt => ((a as u32 as i32) < (b as u32 as i32)) as u64,
        AluOp::Sltu => (a < b) as u64, // both zero-extended
        AluOp::Xor => a ^ b,
        AluOp::Or => a | b,
        AluOp::And => a & b,
        AluOp::Mulh => (((a as u32 as i32 as i64) * (b as u32 as i32 as i64)) >> 32) as u64,
        AluOp::Mulhsu => (((a as u32 as i32 as i128) * (b as u32 as i128)) >> 32) as u64,
        AluOp::Mulhu => (((a as u32 as u64) * (b as u32 as u64)) >> 32) as u64,
    }
}
