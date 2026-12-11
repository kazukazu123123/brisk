//! Instruction decoding into a pre-extracted internal form.
//!
//! Both 32-bit and compressed (16-bit) instructions decode into the same
//! [`Inst`] enum; the instruction length travels alongside in
//! [`Decoded`]. Illegal/reserved encodings return `None` and trap as
//! illegal instruction with the raw bits in `mtval`.

/// ALU operation for register/immediate forms. W-forms share the same
/// kinds; the variant of [`Inst`] selects 32-bit semantics.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AluOp {
    Add,
    Sub,
    Sll,
    Slt,
    Sltu,
    Xor,
    Srl,
    Sra,
    Or,
    And,
    Mul,
    Mulh,
    Mulhsu,
    Mulhu,
    Div,
    Divu,
    Rem,
    Remu,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BranchOp {
    Eq,
    Ne,
    Lt,
    Ge,
    Ltu,
    Geu,
}

/// Load kind: size in bytes plus sign extension.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LoadOp {
    pub size: u8,
    pub signed: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AmoOp {
    Add,
    Swap,
    Xor,
    Or,
    And,
    Min,
    Max,
    Minu,
    Maxu,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CsrOp {
    Rw,
    Rs,
    Rc,
    Rwi,
    Rsi,
    Rci,
}

/// OP-FP operation. `rm` in [`Inst::Fp`] is the raw rounding-mode
/// field for operations that round (validated at decode: 5/6 are
/// illegal, 7 is dynamic); for the selector operations (fsgnj*,
/// fmin/fmax, feq/flt/fle, fmv, fclass) the funct3 selector is
/// folded into the operation and `rm` is unused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FpOp {
    Add,
    Sub,
    Mul,
    Div,
    Sqrt,
    Sgnj,
    Sgnjn,
    Sgnjx,
    Min,
    Max,
    Eq,
    Lt,
    Le,
    Class,
    /// fmv.x.w / fmv.x.d: FP register to integer register.
    MvToInt,
    /// fmv.w.x / fmv.d.x: integer register to FP register.
    MvToFp,
    /// `fcvt.<int>.<fmt>`; result sign-extended for W/WU.
    CvtToInt(crate::float::IntKind),
    /// `fcvt.<fmt>.<int>`.
    CvtFromInt(crate::float::IntKind),
    /// fcvt between S and D; `fmt` in [`Inst::Fp`] is the
    /// destination format, the source is the other one.
    CvtFmt,
}

/// A decoded instruction with fields pre-extracted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Inst {
    Lui {
        rd: u8,
        imm: u64,
    },
    Auipc {
        rd: u8,
        imm: u64,
    },
    Jal {
        rd: u8,
        off: i64,
    },
    Jalr {
        rd: u8,
        rs1: u8,
        imm: i64,
    },
    Branch {
        op: BranchOp,
        rs1: u8,
        rs2: u8,
        off: i64,
    },
    Load {
        op: LoadOp,
        rd: u8,
        rs1: u8,
        imm: i64,
    },
    Store {
        size: u8,
        rs1: u8,
        rs2: u8,
        imm: i64,
    },
    AluImm {
        op: AluOp,
        rd: u8,
        rs1: u8,
        imm: i64,
    },
    AluImmW {
        op: AluOp,
        rd: u8,
        rs1: u8,
        imm: i64,
    },
    Alu {
        op: AluOp,
        rd: u8,
        rs1: u8,
        rs2: u8,
    },
    AluW {
        op: AluOp,
        rd: u8,
        rs1: u8,
        rs2: u8,
    },
    Fence {
        pred: u8,
        succ: u8,
    },
    FenceI,
    Ecall,
    Ebreak,
    Csr {
        op: CsrOp,
        rd: u8,
        csr: u16,
        rs1: u8,
    },
    Lr {
        rd: u8,
        rs1: u8,
        size: u8,
        order: crate::bus::MemOrder,
    },
    Sc {
        rd: u8,
        rs1: u8,
        rs2: u8,
        size: u8,
        order: crate::bus::MemOrder,
    },
    Amo {
        op: AmoOp,
        rd: u8,
        rs1: u8,
        rs2: u8,
        size: u8,
        order: crate::bus::MemOrder,
    },
    Mret,
    Sret,
    /// sfence.vma (rs1/rs2 address/ASID operands; the core flushes
    /// everything, so they are not carried).
    SfenceVma,
    Wfi,
    /// flw/fld (also c.fld/c.fldsp, and c.flw/c.flwsp on RV32).
    FpLoad {
        fmt: crate::float::Fmt,
        rd: u8,
        rs1: u8,
        imm: i64,
    },
    /// fsw/fsd (also c.fsd/c.fsdsp, and c.fsw/c.fswsp on RV32).
    FpStore {
        fmt: crate::float::Fmt,
        rs1: u8,
        rs2: u8,
        imm: i64,
    },
    /// OP-FP (0x53). `rd`/`rs1`/`rs2` are FP or integer registers
    /// depending on `op`.
    Fp {
        op: FpOp,
        fmt: crate::float::Fmt,
        rd: u8,
        rs1: u8,
        rs2: u8,
        rm: u8,
    },
    /// Fused multiply-add family; `negate_product`/`negate_addend`
    /// select fmadd/fmsub/fnmadd/fnmsub.
    FpFma {
        fmt: crate::float::Fmt,
        rd: u8,
        rs1: u8,
        rs2: u8,
        rs3: u8,
        rm: u8,
        negate_product: bool,
        negate_addend: bool,
    },
}

impl Inst {
    /// Whether executing this instruction ends a basic block. Control
    /// flow obviously does; CSR writes, `wfi`, `mret` and `fence.i` end
    /// the block so interrupt checks and cache invalidation stay simple.
    pub fn ends_block(&self) -> bool {
        matches!(
            self,
            Inst::Jal { .. }
                | Inst::Jalr { .. }
                | Inst::Branch { .. }
                | Inst::Ecall
                | Inst::Ebreak
                | Inst::Csr { .. }
                | Inst::Mret
                | Inst::Sret
                | Inst::SfenceVma
                | Inst::Wfi
                | Inst::FenceI
        )
    }
}

/// One decoded instruction plus its length and raw encoding.
#[derive(Clone, Copy, Debug)]
pub struct Decoded {
    pub inst: Inst,
    pub len: u8,
    pub raw: u32,
}

fn sext(value: u64, bits: u32) -> i64 {
    ((value << (64 - bits)) as i64) >> (64 - bits)
}

/// Decode one instruction with the default configuration
/// ([`crate::Config::rv64gc`]).
pub fn decode(lo: u16, hi: u16) -> Option<Decoded> {
    decode_with(lo, hi, &crate::Config::default())
}

/// Decode one instruction from its low 16 bits (`lo`) and, for 32-bit
/// instructions, the following 16 bits (`hi`), honouring the hart's
/// extension configuration: instructions of a disabled extension
/// decode as illegal. Returns `None` for illegal/reserved encodings.
pub fn decode_with(lo: u16, hi: u16, config: &crate::Config) -> Option<Decoded> {
    if lo & 0x3 != 0x3 {
        if !config.c {
            return None;
        }
        return decode_compressed(lo, config).map(|inst| Decoded {
            inst,
            len: 2,
            raw: lo as u32,
        });
    }
    // Instructions longer than 32 bits are not supported.
    if lo & 0x1f == 0x1f {
        return None;
    }
    let raw = (hi as u32) << 16 | lo as u32;
    decode32(raw, config).map(|inst| Decoded { inst, len: 4, raw })
}

fn decode32(raw: u32, config: &crate::Config) -> Option<Inst> {
    let rv32 = config.is_rv32();
    let opcode = raw & 0x7f;
    let rd = ((raw >> 7) & 0x1f) as u8;
    let funct3 = (raw >> 12) & 0x7;
    let rs1 = ((raw >> 15) & 0x1f) as u8;
    let rs2 = ((raw >> 20) & 0x1f) as u8;
    let funct7 = raw >> 25;
    let imm_i = sext((raw >> 20) as u64, 12);
    match opcode {
        0x37 => Some(Inst::Lui {
            rd,
            imm: (raw & 0xffff_f000) as i32 as i64 as u64,
        }),
        0x17 => Some(Inst::Auipc {
            rd,
            imm: (raw & 0xffff_f000) as i32 as i64 as u64,
        }),
        0x6f => {
            let imm = ((raw >> 31) & 1) << 20
                | ((raw >> 12) & 0xff) << 12
                | ((raw >> 20) & 1) << 11
                | ((raw >> 21) & 0x3ff) << 1;
            Some(Inst::Jal {
                rd,
                off: sext(imm as u64, 21),
            })
        }
        0x67 => {
            if funct3 != 0 {
                return None;
            }
            Some(Inst::Jalr {
                rd,
                rs1,
                imm: imm_i,
            })
        }
        0x63 => {
            let op = match funct3 {
                0 => BranchOp::Eq,
                1 => BranchOp::Ne,
                4 => BranchOp::Lt,
                5 => BranchOp::Ge,
                6 => BranchOp::Ltu,
                7 => BranchOp::Geu,
                _ => return None,
            };
            let imm = ((raw >> 31) & 1) << 12
                | ((raw >> 7) & 1) << 11
                | ((raw >> 25) & 0x3f) << 5
                | ((raw >> 8) & 0xf) << 1;
            Some(Inst::Branch {
                op,
                rs1,
                rs2,
                off: sext(imm as u64, 13),
            })
        }
        0x03 => {
            let op = match funct3 {
                0 => LoadOp {
                    size: 1,
                    signed: true,
                },
                1 => LoadOp {
                    size: 2,
                    signed: true,
                },
                2 => LoadOp {
                    size: 4,
                    signed: true,
                },
                // ld/lwu exist only on RV64.
                3 if !rv32 => LoadOp {
                    size: 8,
                    signed: true,
                },
                4 => LoadOp {
                    size: 1,
                    signed: false,
                },
                5 => LoadOp {
                    size: 2,
                    signed: false,
                },
                6 if !rv32 => LoadOp {
                    size: 4,
                    signed: false,
                },
                _ => return None,
            };
            Some(Inst::Load {
                op,
                rd,
                rs1,
                imm: imm_i,
            })
        }
        0x23 => {
            let size = match funct3 {
                0 => 1,
                1 => 2,
                2 => 4,
                3 if !rv32 => 8, // sd is RV64-only
                _ => return None,
            };
            let imm = ((raw >> 25) << 5) | ((raw >> 7) & 0x1f);
            Some(Inst::Store {
                size,
                rs1,
                rs2,
                imm: sext(imm as u64, 12),
            })
        }
        0x13 | 0x1b => {
            // OP-IMM-32 (the W forms) exists only on RV64.
            if opcode == 0x1b && rv32 {
                return None;
            }
            let wide = opcode == 0x13;
            let op = match funct3 {
                0 => AluOp::Add,
                2 if wide => AluOp::Slt,
                3 if wide => AluOp::Sltu,
                4 if wide => AluOp::Xor,
                6 if wide => AluOp::Or,
                7 if wide => AluOp::And,
                1 => {
                    // slli / slliw: the shift amount is 6 bits on
                    // RV64, 5 bits on RV32 and in the W forms (the
                    // extra funct7 bit must be zero there).
                    let ok = if wide && !rv32 {
                        funct7 & 0x7e == 0
                    } else {
                        funct7 == 0
                    };
                    if !ok {
                        return None;
                    }
                    AluOp::Sll
                }
                5 => {
                    let ok = if wide && !rv32 {
                        funct7 & 0x7e == 0 || funct7 & 0x7e == 0x20
                    } else {
                        funct7 == 0 || funct7 == 0x20
                    };
                    if !ok {
                        return None;
                    }
                    if funct7 & 0x20 != 0 {
                        AluOp::Sra
                    } else {
                        AluOp::Srl
                    }
                }
                _ => return None,
            };
            let imm = if matches!(op, AluOp::Sll | AluOp::Srl | AluOp::Sra) {
                if wide && !rv32 {
                    ((raw >> 20) & 0x3f) as i64
                } else {
                    ((raw >> 20) & 0x1f) as i64
                }
            } else {
                imm_i
            };
            if wide {
                Some(Inst::AluImm { op, rd, rs1, imm })
            } else {
                Some(Inst::AluImmW { op, rd, rs1, imm })
            }
        }
        0x33 | 0x3b => {
            // OP-32 (the W forms) exists only on RV64.
            if opcode == 0x3b && rv32 {
                return None;
            }
            if funct7 == 0x01 && !config.m {
                return None; // M extension disabled
            }
            let wide = opcode == 0x33;
            let op = match (funct7, funct3) {
                (0x00, 0) => AluOp::Add,
                (0x20, 0) => AluOp::Sub,
                (0x00, 1) => AluOp::Sll,
                (0x00, 2) if wide => AluOp::Slt,
                (0x00, 3) if wide => AluOp::Sltu,
                (0x00, 4) if wide => AluOp::Xor,
                (0x00, 5) => AluOp::Srl,
                (0x20, 5) => AluOp::Sra,
                (0x00, 6) if wide => AluOp::Or,
                (0x00, 7) if wide => AluOp::And,
                (0x01, 0) => AluOp::Mul,
                (0x01, 1) if wide => AluOp::Mulh,
                (0x01, 2) if wide => AluOp::Mulhsu,
                (0x01, 3) if wide => AluOp::Mulhu,
                (0x01, 4) => AluOp::Div,
                (0x01, 5) => AluOp::Divu,
                (0x01, 6) => AluOp::Rem,
                (0x01, 7) => AluOp::Remu,
                _ => return None,
            };
            if wide {
                Some(Inst::Alu { op, rd, rs1, rs2 })
            } else {
                Some(Inst::AluW { op, rd, rs1, rs2 })
            }
        }
        0x07 => {
            let fmt = match funct3 {
                2 => crate::float::Fmt::S,
                3 => crate::float::Fmt::D,
                _ => return None,
            };
            if !config.fp_enabled(fmt) {
                return None;
            }
            Some(Inst::FpLoad {
                fmt,
                rd,
                rs1,
                imm: imm_i,
            })
        }
        0x27 => {
            let fmt = match funct3 {
                2 => crate::float::Fmt::S,
                3 => crate::float::Fmt::D,
                _ => return None,
            };
            if !config.fp_enabled(fmt) {
                return None;
            }
            let imm = ((raw >> 25) << 5) | ((raw >> 7) & 0x1f);
            Some(Inst::FpStore {
                fmt,
                rs1,
                rs2,
                imm: sext(imm as u64, 12),
            })
        }
        0x43 | 0x47 | 0x4b | 0x4f => {
            let fmt = match (raw >> 25) & 0x3 {
                0 => crate::float::Fmt::S,
                1 => crate::float::Fmt::D,
                _ => return None,
            };
            if !config.fp_enabled(fmt) {
                return None;
            }
            if funct3 == 5 || funct3 == 6 {
                return None; // reserved rounding modes
            }
            let (negate_product, negate_addend) = match opcode {
                0x43 => (false, false), // fmadd
                0x47 => (false, true),  // fmsub
                0x4b => (true, false),  // fnmsub
                _ => (true, true),      // fnmadd
            };
            Some(Inst::FpFma {
                fmt,
                rd,
                rs1,
                rs2,
                rs3: (raw >> 27) as u8,
                rm: funct3 as u8,
                negate_product,
                negate_addend,
            })
        }
        0x53 => decode_op_fp(rd, funct3, rs1, rs2, funct7, config),
        0x0f => match funct3 {
            0 => Some(Inst::Fence {
                pred: ((raw >> 24) & 0xf) as u8,
                succ: ((raw >> 20) & 0xf) as u8,
            }),
            1 => {
                if rd != 0 || rs1 != 0 {
                    // Reserved fields; spec says ignore, we accept.
                }
                Some(Inst::FenceI)
            }
            _ => None,
        },
        0x73 => decode_system(raw, rd, funct3, rs1, rs2),
        0x2f => {
            if !config.a {
                return None; // A extension disabled
            }
            decode_atomic(raw, rd, funct3, rs1, rs2, rv32)
        }
        _ => None,
    }
}

/// Decode OP-FP (opcode 0x53). funct7 encodes the operation and the
/// format (low two bits: 0=S, 1=D; 2/3 are H/Q and illegal here).
fn decode_op_fp(
    rd: u8,
    funct3: u32,
    rs1: u8,
    rs2: u8,
    funct7: u32,
    config: &crate::Config,
) -> Option<Inst> {
    use crate::float::{Fmt, IntKind};
    let fmt = match funct7 & 0x3 {
        0 => Fmt::S,
        1 => Fmt::D,
        _ => return None,
    };
    if !config.fp_enabled(fmt) {
        return None;
    }
    let rm = funct3 as u8;
    // Rounding operations reject rm 5/6; 7 is dynamic (frm).
    let rounding = |op: FpOp| -> Option<Inst> {
        if funct3 == 5 || funct3 == 6 {
            None
        } else {
            Some(Inst::Fp {
                op,
                fmt,
                rd,
                rs1,
                rs2,
                rm,
            })
        }
    };
    let selector = |op: FpOp| -> Option<Inst> {
        Some(Inst::Fp {
            op,
            fmt,
            rd,
            rs1,
            rs2,
            rm: 7,
        })
    };
    match funct7 & !0x3 {
        0x00 => rounding(FpOp::Add),
        0x04 => rounding(FpOp::Sub),
        0x08 => rounding(FpOp::Mul),
        0x0c => rounding(FpOp::Div),
        0x2c => {
            if rs2 != 0 {
                return None;
            }
            rounding(FpOp::Sqrt)
        }
        0x10 => match funct3 {
            0 => selector(FpOp::Sgnj),
            1 => selector(FpOp::Sgnjn),
            2 => selector(FpOp::Sgnjx),
            _ => None,
        },
        0x14 => match funct3 {
            0 => selector(FpOp::Min),
            1 => selector(FpOp::Max),
            _ => None,
        },
        0x20 => {
            // fcvt.<dst>.<src>: rs2 holds the source format and must
            // differ from the destination format in funct7.
            let src_ok = match (fmt, rs2) {
                (Fmt::S, 1) | (Fmt::D, 0) => true,
                _ => false,
            };
            if !src_ok || !config.f || !config.d {
                return None;
            }
            rounding(FpOp::CvtFmt)
        }
        0x60 | 0x68 => {
            let kind = match rs2 {
                0 => IntKind::W,
                1 => IntKind::Wu,
                // 64-bit integer conversions exist only on RV64
                // (the integer register cannot hold the value).
                2 if !config.is_rv32() => IntKind::L,
                3 if !config.is_rv32() => IntKind::Lu,
                _ => return None,
            };
            if funct7 & !0x3 == 0x60 {
                rounding(FpOp::CvtToInt(kind))
            } else {
                rounding(FpOp::CvtFromInt(kind))
            }
        }
        0x50 => match funct3 {
            0 => selector(FpOp::Le),
            1 => selector(FpOp::Lt),
            2 => selector(FpOp::Eq),
            _ => None,
        },
        0x70 => {
            if rs2 != 0 {
                return None;
            }
            match funct3 {
                // fmv.x.d is RV64-only (fmv.x.w is fine on RV32);
                // fclass exists at both widths.
                0 if !(fmt == Fmt::D && config.is_rv32()) => selector(FpOp::MvToInt),
                1 => selector(FpOp::Class),
                _ => None,
            }
        }
        0x78 => {
            // fmv.d.x is RV64-only.
            if rs2 != 0 || funct3 != 0 || (fmt == Fmt::D && config.is_rv32()) {
                return None;
            }
            selector(FpOp::MvToFp)
        }
        _ => None,
    }
}

fn decode_system(raw: u32, rd: u8, funct3: u32, rs1: u8, rs2: u8) -> Option<Inst> {
    match funct3 {
        0 => {
            // sfence.vma: funct7=0x09, rs2=ASID reg, rs1=address reg.
            if raw >> 25 == 0x09 && rd == 0 {
                return Some(Inst::SfenceVma);
            }
            if rd != 0 || rs1 != 0 {
                return None;
            }
            match raw >> 20 {
                0x000 => Some(Inst::Ecall),
                0x001 => Some(Inst::Ebreak),
                0x102 => Some(Inst::Sret),
                0x302 => Some(Inst::Mret),
                0x105 => Some(Inst::Wfi),
                _ => None,
            }
        }
        1..=3 | 5..=7 => {
            let op = match funct3 {
                1 => CsrOp::Rw,
                2 => CsrOp::Rs,
                3 => CsrOp::Rc,
                5 => CsrOp::Rwi,
                6 => CsrOp::Rsi,
                _ => CsrOp::Rci,
            };
            let _ = rs2;
            Some(Inst::Csr {
                op,
                rd,
                csr: (raw >> 20) as u16,
                rs1,
            })
        }
        _ => None,
    }
}

fn decode_atomic(raw: u32, rd: u8, funct3: u32, rs1: u8, rs2: u8, rv32: bool) -> Option<Inst> {
    let size = match funct3 {
        2 => 4,
        // Doubleword atomics exist only on RV64.
        3 if !rv32 => 8,
        _ => return None,
    };
    let funct5 = raw >> 27;
    let order = crate::bus::MemOrder::from_aq_rl(raw >> 26 & 1 != 0, raw >> 25 & 1 != 0);
    match funct5 {
        0x02 => {
            if rs2 != 0 {
                return None;
            }
            Some(Inst::Lr {
                rd,
                rs1,
                size,
                order,
            })
        }
        0x03 => Some(Inst::Sc {
            rd,
            rs1,
            rs2,
            size,
            order,
        }),
        0x00 => Some(Inst::Amo {
            op: AmoOp::Add,
            rd,
            rs1,
            rs2,
            size,
            order,
        }),
        0x01 => Some(Inst::Amo {
            op: AmoOp::Swap,
            rd,
            rs1,
            rs2,
            size,
            order,
        }),
        0x04 => Some(Inst::Amo {
            op: AmoOp::Xor,
            rd,
            rs1,
            rs2,
            size,
            order,
        }),
        0x08 => Some(Inst::Amo {
            op: AmoOp::Or,
            rd,
            rs1,
            rs2,
            size,
            order,
        }),
        0x0c => Some(Inst::Amo {
            op: AmoOp::And,
            rd,
            rs1,
            rs2,
            size,
            order,
        }),
        0x10 => Some(Inst::Amo {
            op: AmoOp::Min,
            rd,
            rs1,
            rs2,
            size,
            order,
        }),
        0x14 => Some(Inst::Amo {
            op: AmoOp::Max,
            rd,
            rs1,
            rs2,
            size,
            order,
        }),
        0x18 => Some(Inst::Amo {
            op: AmoOp::Minu,
            rd,
            rs1,
            rs2,
            size,
            order,
        }),
        0x1c => Some(Inst::Amo {
            op: AmoOp::Maxu,
            rd,
            rs1,
            rs2,
            size,
            order,
        }),
        _ => None,
    }
}

fn decode_compressed(raw: u16, config: &crate::Config) -> Option<Inst> {
    let rv32 = config.is_rv32();
    let quadrant = raw & 0x3;
    let funct3 = (raw >> 13) & 0x7;
    // Register fields for the "prime" (x8..x15) encodings.
    let rd_p = (((raw >> 2) & 0x7) + 8) as u8;
    let rs1_p = (((raw >> 7) & 0x7) + 8) as u8;
    let rs2_p = rd_p;
    let rd = ((raw >> 7) & 0x1f) as u8;
    let rs2 = ((raw >> 2) & 0x1f) as u8;
    match quadrant {
        0 => {
            // CIW / CL / CS formats.
            let off_w =
                (((raw >> 6) & 1) << 2) | (((raw >> 10) & 0x7) << 3) | (((raw >> 5) & 1) << 6);
            let off_d = (((raw >> 10) & 0x7) << 3) | (((raw >> 5) & 0x3) << 6);
            match funct3 {
                0 => {
                    let imm = (((raw >> 11) & 0x3) << 4)
                        | (((raw >> 7) & 0xf) << 6)
                        | (((raw >> 5) & 1) << 3)
                        | (((raw >> 6) & 1) << 2);
                    if imm == 0 {
                        return None; // reserved (also the all-zero illegal)
                    }
                    Some(Inst::AluImm {
                        op: AluOp::Add,
                        rd: rd_p,
                        rs1: 2,
                        imm: imm as i64,
                    })
                }
                2 => Some(Inst::Load {
                    op: LoadOp {
                        size: 4,
                        signed: true,
                    },
                    rd: rd_p,
                    rs1: rs1_p,
                    imm: off_w as i64,
                }),
                3 if !rv32 => Some(Inst::Load {
                    op: LoadOp {
                        size: 8,
                        signed: true,
                    },
                    rd: rd_p,
                    rs1: rs1_p,
                    imm: off_d as i64,
                }),
                // On RV32 this slot is c.flw (word offset encoding).
                3 if config.fp_enabled(crate::float::Fmt::S) => Some(Inst::FpLoad {
                    fmt: crate::float::Fmt::S,
                    rd: rd_p,
                    rs1: rs1_p,
                    imm: off_w as i64,
                }),
                6 => Some(Inst::Store {
                    size: 4,
                    rs1: rs1_p,
                    rs2: rs2_p,
                    imm: off_w as i64,
                }),
                7 if !rv32 => Some(Inst::Store {
                    size: 8,
                    rs1: rs1_p,
                    rs2: rs2_p,
                    imm: off_d as i64,
                }),
                // On RV32 this slot is c.fsw.
                7 if config.fp_enabled(crate::float::Fmt::S) => Some(Inst::FpStore {
                    fmt: crate::float::Fmt::S,
                    rs1: rs1_p,
                    rs2: rs2_p,
                    imm: off_w as i64,
                }),
                1 if config.fp_enabled(crate::float::Fmt::D) => Some(Inst::FpLoad {
                    fmt: crate::float::Fmt::D,
                    rd: rd_p,
                    rs1: rs1_p,
                    imm: off_d as i64,
                }),
                5 if config.fp_enabled(crate::float::Fmt::D) => Some(Inst::FpStore {
                    fmt: crate::float::Fmt::D,
                    rs1: rs1_p,
                    rs2: rs2_p,
                    imm: off_d as i64,
                }),
                // 4 is reserved.
                _ => None,
            }
        }
        1 => {
            let imm6 = sext((((raw >> 12) & 1) << 5 | ((raw >> 2) & 0x1f)) as u64, 6);
            match funct3 {
                0 => Some(Inst::AluImm {
                    op: AluOp::Add,
                    rd,
                    rs1: rd,
                    imm: imm6,
                }),
                1 if rv32 => {
                    // c.jal (RV32 only; this slot is c.addiw on RV64).
                    Some(Inst::Jal {
                        rd: 1,
                        off: jump_offset(raw),
                    })
                }
                1 => {
                    if rd == 0 {
                        return None; // reserved
                    }
                    Some(Inst::AluImmW {
                        op: AluOp::Add,
                        rd,
                        rs1: rd,
                        imm: imm6,
                    })
                }
                2 => Some(Inst::AluImm {
                    op: AluOp::Add,
                    rd,
                    rs1: 0,
                    imm: imm6,
                }),
                3 => {
                    if rd == 2 {
                        // c.addi16sp
                        let imm = sext(
                            ((((raw >> 12) & 1) << 9)
                                | (((raw >> 3) & 0x3) << 7)
                                | (((raw >> 5) & 1) << 6)
                                | (((raw >> 2) & 1) << 5)
                                | (((raw >> 6) & 1) << 4)) as u64,
                            10,
                        );
                        if imm == 0 {
                            return None;
                        }
                        Some(Inst::AluImm {
                            op: AluOp::Add,
                            rd: 2,
                            rs1: 2,
                            imm,
                        })
                    } else {
                        // c.lui; rd=x0 with nzimm!=0 is a HINT (NOP).
                        if imm6 == 0 {
                            return None;
                        }
                        Some(Inst::Lui {
                            rd,
                            imm: (imm6 << 12) as u64,
                        })
                    }
                }
                4 => {
                    let funct2 = (raw >> 10) & 0x3;
                    let bit12 = (raw >> 12) & 1;
                    match funct2 {
                        0 | 1 => {
                            // c.srli / c.srai: shamt[5] is reserved
                            // (illegal) on RV32.
                            if rv32 && bit12 != 0 {
                                return None;
                            }
                            let shamt = (bit12 << 5) | ((raw >> 2) & 0x1f);
                            Some(Inst::AluImm {
                                op: if funct2 == 0 { AluOp::Srl } else { AluOp::Sra },
                                rd: rs1_p,
                                rs1: rs1_p,
                                imm: shamt as i64,
                            })
                        }
                        2 => Some(Inst::AluImm {
                            op: AluOp::And,
                            rd: rs1_p,
                            rs1: rs1_p,
                            imm: imm6,
                        }),
                        _ => {
                            let funct2b = (raw >> 5) & 0x3;
                            if bit12 == 0 {
                                // c.sub / c.xor / c.or / c.and (full width)
                                let op = match funct2b {
                                    0 => AluOp::Sub,
                                    1 => AluOp::Xor,
                                    2 => AluOp::Or,
                                    _ => AluOp::And,
                                };
                                Some(Inst::Alu {
                                    op,
                                    rd: rs1_p,
                                    rs1: rs1_p,
                                    rs2: rs2_p,
                                })
                            } else if rv32 {
                                // c.subw / c.addw exist only on RV64.
                                return None;
                            } else {
                                // c.subw / c.addw; funct2b 2/3 reserved
                                let op = match funct2b {
                                    0 => AluOp::Sub,
                                    1 => AluOp::Add,
                                    _ => return None,
                                };
                                Some(Inst::AluW {
                                    op,
                                    rd: rs1_p,
                                    rs1: rs1_p,
                                    rs2: rs2_p,
                                })
                            }
                        }
                    }
                }
                5 => Some(Inst::Jal {
                    rd: 0,
                    off: jump_offset(raw),
                }),
                6 | 7 => {
                    let off = sext(
                        ((((raw >> 12) & 1) << 8)
                            | (((raw >> 5) & 0x3) << 6)
                            | (((raw >> 2) & 1) << 5)
                            | (((raw >> 10) & 0x3) << 3)
                            | (((raw >> 3) & 0x3) << 1)) as u64,
                        9,
                    );
                    Some(Inst::Branch {
                        op: if funct3 == 6 {
                            BranchOp::Eq
                        } else {
                            BranchOp::Ne
                        },
                        rs1: rs1_p,
                        rs2: 0,
                        off,
                    })
                }
                _ => unreachable!(),
            }
        }
        2 => {
            let bit12 = (raw >> 12) & 1;
            match funct3 {
                0 => {
                    // c.slli: shamt[5] is reserved (illegal) on RV32.
                    if rv32 && bit12 != 0 {
                        return None;
                    }
                    let shamt = (bit12 << 5) | ((raw >> 2) & 0x1f);
                    Some(Inst::AluImm {
                        op: AluOp::Sll,
                        rd,
                        rs1: rd,
                        imm: shamt as i64,
                    })
                }
                2 | 3 => {
                    // rd=x0 is reserved for c.lwsp/c.ldsp, but f0 is
                    // a real destination for c.flwsp (RV32 funct3=3).
                    if rd == 0 && !(funct3 == 3 && rv32) {
                        return None;
                    }
                    // funct3=2: c.lwsp. funct3=3: c.ldsp on RV64,
                    // c.flwsp on RV32 (word offset encoding, like
                    // c.lwsp).
                    let imm = if funct3 == 2 || rv32 {
                        (((raw >> 4) & 0x7) << 2)
                            | (((raw >> 12) & 1) << 5)
                            | (((raw >> 2) & 0x3) << 6)
                    } else {
                        (((raw >> 5) & 0x3) << 3)
                            | (((raw >> 12) & 1) << 5)
                            | (((raw >> 2) & 0x7) << 6)
                    };
                    if funct3 == 3 && rv32 {
                        if !config.fp_enabled(crate::float::Fmt::S) {
                            return None;
                        }
                        Some(Inst::FpLoad {
                            fmt: crate::float::Fmt::S,
                            rd,
                            rs1: 2,
                            imm: imm as i64,
                        })
                    } else {
                        Some(Inst::Load {
                            op: LoadOp {
                                size: if funct3 == 2 { 4 } else { 8 },
                                signed: true,
                            },
                            rd,
                            rs1: 2,
                            imm: imm as i64,
                        })
                    }
                }
                4 => {
                    if bit12 == 0 {
                        if rs2 == 0 {
                            if rd == 0 {
                                return None; // reserved
                            }
                            Some(Inst::Jalr {
                                rd: 0,
                                rs1: rd,
                                imm: 0,
                            })
                        } else {
                            Some(Inst::AluImm {
                                op: AluOp::Add,
                                rd,
                                rs1: rs2,
                                imm: 0,
                            })
                        }
                    } else if rs2 == 0 {
                        if rd == 0 {
                            Some(Inst::Ebreak)
                        } else {
                            Some(Inst::Jalr {
                                rd: 1,
                                rs1: rd,
                                imm: 0,
                            })
                        }
                    } else {
                        Some(Inst::Alu {
                            op: AluOp::Add,
                            rd,
                            rs1: rd,
                            rs2,
                        })
                    }
                }
                6 | 7 => {
                    // funct3=6: c.swsp. funct3=7: c.sdsp on RV64,
                    // c.fswsp on RV32 (word offset encoding, like
                    // c.swsp).
                    let imm = if funct3 == 6 || rv32 {
                        (((raw >> 9) & 0xf) << 2) | (((raw >> 7) & 0x3) << 6)
                    } else {
                        (((raw >> 10) & 0x7) << 3) | (((raw >> 7) & 0x7) << 6)
                    };
                    if funct3 == 7 && rv32 {
                        if !config.fp_enabled(crate::float::Fmt::S) {
                            return None;
                        }
                        Some(Inst::FpStore {
                            fmt: crate::float::Fmt::S,
                            rs1: 2,
                            rs2,
                            imm: imm as i64,
                        })
                    } else {
                        Some(Inst::Store {
                            size: if funct3 == 6 { 4 } else { 8 },
                            rs1: 2,
                            rs2,
                            imm: imm as i64,
                        })
                    }
                }
                1 => {
                    // c.fldsp: f0 is a valid destination.
                    if !config.fp_enabled(crate::float::Fmt::D) {
                        return None; // D disabled
                    }
                    let imm = (((raw >> 5) & 0x3) << 3)
                        | (((raw >> 12) & 1) << 5)
                        | (((raw >> 2) & 0x7) << 6);
                    Some(Inst::FpLoad {
                        fmt: crate::float::Fmt::D,
                        rd,
                        rs1: 2,
                        imm: imm as i64,
                    })
                }
                5 => {
                    if !config.fp_enabled(crate::float::Fmt::D) {
                        return None; // D disabled
                    }
                    let imm = (((raw >> 10) & 0x7) << 3) | (((raw >> 7) & 0x7) << 6);
                    Some(Inst::FpStore {
                        fmt: crate::float::Fmt::D,
                        rs1: 2,
                        rs2,
                        imm: imm as i64,
                    })
                }
                _ => None,
            }
        }
        _ => None,
    }
}

fn jump_offset(raw: u16) -> i64 {
    let imm = (((raw >> 12) & 1) << 11)
        | (((raw >> 8) & 0x1) << 10)
        | (((raw >> 9) & 0x3) << 8)
        | (((raw >> 6) & 1) << 7)
        | (((raw >> 7) & 1) << 6)
        | (((raw >> 2) & 1) << 5)
        | (((raw >> 11) & 1) << 4)
        | (((raw >> 3) & 0x7) << 1);
    sext(imm as u64, 12)
}
