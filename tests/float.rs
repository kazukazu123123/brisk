//! Integration tests: F/D floating point, soft-float,
//! rounding/flags, mstatus.FS, compressed FP, and Config gating.

use brisk::{Bus, BusError, Config, Exit, Hart};

const RAM_SIZE: usize = 64 * 1024;

struct RamBus {
    mem: Vec<u8>,
}

impl RamBus {
    fn new() -> Self {
        RamBus {
            mem: vec![0u8; RAM_SIZE],
        }
    }
    fn load(&mut self, addr: usize, words: &[u32]) {
        for (i, w) in words.iter().enumerate() {
            self.mem[addr + i * 4..addr + i * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
    }
    fn load16(&mut self, addr: usize, halfs: &[u16]) {
        for (i, h) in halfs.iter().enumerate() {
            self.mem[addr + i * 2..addr + i * 2 + 2].copy_from_slice(&h.to_le_bytes());
        }
    }
    fn read32(&self, addr: usize) -> u32 {
        u32::from_le_bytes(self.mem[addr..addr + 4].try_into().unwrap())
    }
    fn read64(&self, addr: usize) -> u64 {
        u64::from_le_bytes(self.mem[addr..addr + 8].try_into().unwrap())
    }
    fn write32(&mut self, addr: usize, value: u32) {
        self.mem[addr..addr + 4].copy_from_slice(&value.to_le_bytes());
    }
    fn write64(&mut self, addr: usize, value: u64) {
        self.mem[addr..addr + 8].copy_from_slice(&value.to_le_bytes());
    }
}

impl Bus for RamBus {
    fn read(&mut self, addr: u64, size: u8) -> Result<u64, BusError> {
        let off = addr as usize;
        let bytes = self
            .mem
            .get(off..off + size as usize)
            .ok_or(BusError::AccessFault)?;
        let mut buf = [0u8; 8];
        buf[..size as usize].copy_from_slice(bytes);
        Ok(u64::from_le_bytes(buf))
    }
    fn write(&mut self, addr: u64, size: u8, value: u64) -> Result<(), BusError> {
        let off = addr as usize;
        let bytes = self
            .mem
            .get_mut(off..off + size as usize)
            .ok_or(BusError::AccessFault)?;
        bytes.copy_from_slice(&value.to_le_bytes()[..size as usize]);
        Ok(())
    }
    fn ram(&mut self) -> Option<(&mut [u8], u64)> {
        Some((&mut self.mem, 0))
    }
}

// Encoders.
fn r(op: u32, rd: u32, f3: u32, rs1: u32, rs2: u32, f7: u32) -> u32 {
    op | rd << 7 | f3 << 12 | rs1 << 15 | rs2 << 20 | f7 << 25
}
fn i(op: u32, rd: u32, f3: u32, rs1: u32, imm: i32) -> u32 {
    op | rd << 7 | f3 << 12 | rs1 << 15 | ((imm as u32) & 0xfff) << 20
}
fn s_enc(op: u32, f3: u32, rs1: u32, rs2: u32, imm: i32) -> u32 {
    let imm = imm as u32;
    op | (imm & 0x1f) << 7 | f3 << 12 | rs1 << 15 | rs2 << 20 | (imm >> 5) << 25
}
const EBREAK: u32 = 0x0010_0073;

// Rounding modes.
const RNE: u32 = 0;
const RTZ: u32 = 1;
const RDN: u32 = 2;
const RUP: u32 = 3;
const RMM: u32 = 4;
const DYN: u32 = 7;

// Flag bits.
const NX: u32 = 0x01;
const UF: u32 = 0x02;
const OF: u32 = 0x04;
const DZ: u32 = 0x08;
const NV: u32 = 0x10;

// OP-FP helpers: f7 includes the format bits (S = base, D = base+1).
fn opfp(f7: u32, rd: u32, rs1: u32, rs2: u32, rm: u32) -> u32 {
    r(0x53, rd, rm, rs1, rs2, f7)
}
fn fadd_s(rd: u32, a: u32, b: u32, rm: u32) -> u32 {
    opfp(0x00, rd, a, b, rm)
}
fn fadd_d(rd: u32, a: u32, b: u32, rm: u32) -> u32 {
    opfp(0x01, rd, a, b, rm)
}
fn fsub_s(rd: u32, a: u32, b: u32, rm: u32) -> u32 {
    opfp(0x04, rd, a, b, rm)
}
fn fmul_s(rd: u32, a: u32, b: u32, rm: u32) -> u32 {
    opfp(0x08, rd, a, b, rm)
}
fn fmul_d(rd: u32, a: u32, b: u32, rm: u32) -> u32 {
    opfp(0x09, rd, a, b, rm)
}
fn fdiv_s(rd: u32, a: u32, b: u32, rm: u32) -> u32 {
    opfp(0x0c, rd, a, b, rm)
}
fn fdiv_d(rd: u32, a: u32, b: u32, rm: u32) -> u32 {
    opfp(0x0d, rd, a, b, rm)
}
fn fsqrt_s(rd: u32, a: u32, rm: u32) -> u32 {
    opfp(0x2c, rd, a, 0, rm)
}
fn fsqrt_d(rd: u32, a: u32, rm: u32) -> u32 {
    opfp(0x2d, rd, a, 0, rm)
}
fn fsgnj_s(rd: u32, a: u32, b: u32, f3: u32) -> u32 {
    opfp(0x10, rd, a, b, f3)
}
fn fmin_s(rd: u32, a: u32, b: u32) -> u32 {
    opfp(0x14, rd, a, b, 0)
}
fn fmax_s(rd: u32, a: u32, b: u32) -> u32 {
    opfp(0x14, rd, a, b, 1)
}
fn feq_s(rd: u32, a: u32, b: u32) -> u32 {
    opfp(0x50, rd, a, b, 2)
}
fn flt_s(rd: u32, a: u32, b: u32) -> u32 {
    opfp(0x50, rd, a, b, 1)
}
fn fle_s(rd: u32, a: u32, b: u32) -> u32 {
    opfp(0x50, rd, a, b, 0)
}
fn fclass_s(rd: u32, a: u32) -> u32 {
    opfp(0x70, rd, a, 0, 1)
}
fn fclass_d(rd: u32, a: u32) -> u32 {
    opfp(0x71, rd, a, 0, 1)
}
fn fmv_x_w(rd: u32, a: u32) -> u32 {
    opfp(0x70, rd, a, 0, 0)
}
fn fmv_x_d(rd: u32, a: u32) -> u32 {
    opfp(0x71, rd, a, 0, 0)
}
fn fmv_w_x(rd: u32, a: u32) -> u32 {
    opfp(0x78, rd, a, 0, 0)
}
fn fmv_d_x(rd: u32, a: u32) -> u32 {
    opfp(0x79, rd, a, 0, 0)
}
// fcvt to int: rs2 = 0 W, 1 WU, 2 L, 3 LU.
fn fcvt_w_s(rd: u32, a: u32, rm: u32) -> u32 {
    opfp(0x60, rd, a, 0, rm)
}
fn fcvt_wu_s(rd: u32, a: u32, rm: u32) -> u32 {
    opfp(0x60, rd, a, 1, rm)
}
fn fcvt_l_d(rd: u32, a: u32, rm: u32) -> u32 {
    opfp(0x61, rd, a, 2, rm)
}
fn fcvt_lu_d(rd: u32, a: u32, rm: u32) -> u32 {
    opfp(0x61, rd, a, 3, rm)
}
fn fcvt_w_d(rd: u32, a: u32, rm: u32) -> u32 {
    opfp(0x61, rd, a, 0, rm)
}
// fcvt from int.
fn fcvt_s_w(rd: u32, a: u32, rm: u32) -> u32 {
    opfp(0x68, rd, a, 0, rm)
}
fn fcvt_s_wu(rd: u32, a: u32, rm: u32) -> u32 {
    opfp(0x68, rd, a, 1, rm)
}
fn fcvt_d_l(rd: u32, a: u32, rm: u32) -> u32 {
    opfp(0x69, rd, a, 2, rm)
}
fn fcvt_d_lu(rd: u32, a: u32, rm: u32) -> u32 {
    opfp(0x69, rd, a, 3, rm)
}
// fcvt between formats.
fn fcvt_s_d(rd: u32, a: u32, rm: u32) -> u32 {
    opfp(0x20, rd, a, 1, rm)
}
fn fcvt_d_s(rd: u32, a: u32, rm: u32) -> u32 {
    opfp(0x21, rd, a, 0, rm)
}
// FMA family: fmt 0=S, 1=D.
fn fma(op: u32, rd: u32, a: u32, b: u32, c: u32, fmt: u32, rm: u32) -> u32 {
    op | rd << 7 | rm << 12 | a << 15 | b << 20 | fmt << 25 | c << 27
}
fn flw(rd: u32, rs1: u32, imm: i32) -> u32 {
    i(0x07, rd, 2, rs1, imm)
}
fn fld(rd: u32, rs1: u32, imm: i32) -> u32 {
    i(0x07, rd, 3, rs1, imm)
}
fn fsw(rs1: u32, rs2: u32, imm: i32) -> u32 {
    s_enc(0x27, 2, rs1, rs2, imm)
}
fn fsd(rs1: u32, rs2: u32, imm: i32) -> u32 {
    s_enc(0x27, 3, rs1, rs2, imm)
}
fn csrrw(rd: u32, csr: u32, rs1: u32) -> u32 {
    i(0x73, rd, 1, rs1, csr as i32)
}
fn csrrs(rd: u32, csr: u32, rs1: u32) -> u32 {
    i(0x73, rd, 2, rs1, csr as i32)
}
fn addi(rd: u32, rs1: u32, imm: i32) -> u32 {
    i(0x13, rd, 0, rs1, imm)
}

fn boxs(bits: u32) -> u64 {
    0xffff_ffff_0000_0000 | bits as u64
}
fn sbits(v: f32) -> u64 {
    boxs(v.to_bits())
}
fn dbits(v: f64) -> u64 {
    v.to_bits()
}
const CANON_S: u32 = 0x7fc0_0000;
const CANON_D: u64 = 0x7ff8_0000_0000_0000;
const SNAN_S: u32 = 0x7f80_0001;
const QNAN_S: u32 = 0x7fc0_0000;

/// Run words + ebreak on a fresh hart (default config), with a setup
/// closure to preset registers/memory.
fn run(words: &[u32], setup: impl FnOnce(&mut Hart, &mut RamBus)) -> (Hart, RamBus) {
    let mut bus = RamBus::new();
    let mut prog = words.to_vec();
    prog.push(EBREAK);
    bus.load(0, &prog);
    let mut hart = Hart::new(0, 0);
    setup(&mut hart, &mut bus);
    let result = hart.run(&mut bus, 100_000);
    assert_eq!(result.exit, Some(Exit::Ebreak), "program did not ebreak");
    (hart, bus)
}

/// Run expecting a trap exit (mtvec = 0).
fn run_trap(words: &[u32], config: Config, setup: impl FnOnce(&mut Hart, &mut RamBus)) -> Exit {
    let mut bus = RamBus::new();
    bus.load(0, words);
    let mut hart = Hart::with_config(0, 0, config);
    setup(&mut hart, &mut bus);
    hart.run(&mut bus, 100_000)
        .exit
        .expect("expected trap exit")
}

#[test]
fn nan_boxing_rules() {
    // Improperly boxed f1 (upper bits zero) reads as canonical NaN.
    let (hart, bus) = run(
        &[
            fmv_x_w(3, 1),        // x3 = raw low 32 bits (bit move)
            fadd_s(2, 1, 1, RNE), // f2 = canonical NaN, boxed
            fmv_w_x(4, 5),        // f4 = box(x5 low32)
            flw(6, 7, 0),         // f6 = box(mem32)
            fsw(7, 1, 4),         // stores raw low 32 bits (transfer op)
            fsd(7, 1, 8),         // stores raw 64 bits of f1
        ],
        |hart, bus| {
            hart.fregs[1] = 0x0000_0000_3f80_0000; // 1.0f, improperly boxed
            hart.regs[5] = 0x1234_5678_bf80_0000;
            hart.regs[7] = 0x1000;
            bus.write32(0x1000, 1.5f32.to_bits());
        },
    );
    assert_eq!(hart.regs[3], 0x3f80_0000); // fmv.x.w does not canonicalize
    assert_eq!(hart.fregs[2], boxs(CANON_S));
    assert_eq!(hart.fregs[4], boxs(0xbf80_0000));
    assert_eq!(hart.fregs[6], sbits(1.5));
    assert_eq!(bus.read32(0x1004), 0x3f80_0000); // fsw ignores boxing
    assert_eq!(bus.read64(0x1008), 0x0000_0000_3f80_0000);
    // fmv.x.w sign-extends; fmv.x.d / fmv.d.x move raw bits.
    let (hart, _) = run(&[fmv_x_w(3, 1), fmv_x_d(4, 2), fmv_d_x(5, 6)], |hart, _| {
        hart.fregs[1] = sbits(-1.0);
        hart.fregs[2] = dbits(-2.5);
        hart.regs[6] = 0xdead_beef_cafe_f00d;
    });
    assert_eq!(hart.regs[3], 0xffff_ffff_bf80_0000);
    assert_eq!(hart.regs[4], dbits(-2.5));
    assert_eq!(hart.fregs[5], 0xdead_beef_cafe_f00d);
}

#[test]
fn basic_arithmetic_s_and_d() {
    let (hart, _) = run(
        &[
            fadd_s(3, 1, 2, RNE),
            fsub_s(4, 1, 2, RNE),
            fmul_d(5, 6, 7, RNE),
            fdiv_d(8, 6, 7, RNE),
            fadd_d(9, 6, 7, RNE),
        ],
        |hart, _| {
            hart.fregs[1] = sbits(1.5);
            hart.fregs[2] = sbits(2.25);
            hart.fregs[6] = dbits(1.1);
            hart.fregs[7] = dbits(3.3);
        },
    );
    assert_eq!(hart.fregs[3], sbits(1.5 + 2.25));
    assert_eq!(hart.fregs[4], sbits(1.5 - 2.25));
    assert_eq!(hart.fregs[5], dbits(1.1 * 3.3));
    assert_eq!(hart.fregs[8], dbits(1.1 / 3.3));
    assert_eq!(hart.fregs[9], dbits(1.1 + 3.3));
}

#[test]
fn fflags_cases() {
    // NV: signaling NaN input to fadd.
    let (hart, _) = run(&[fadd_s(3, 1, 2, RNE)], |hart, _| {
        hart.fregs[1] = boxs(SNAN_S);
        hart.fregs[2] = sbits(1.0);
    });
    assert_eq!(hart.fregs[3], boxs(CANON_S));
    assert_eq!(hart.csr.fflags, NV);
    // Quiet NaN: canonical result, no NV.
    let (hart, _) = run(&[fadd_s(3, 1, 2, RNE)], |hart, _| {
        hart.fregs[1] = boxs(QNAN_S);
        hart.fregs[2] = sbits(1.0);
    });
    assert_eq!(hart.fregs[3], boxs(CANON_S));
    assert_eq!(hart.csr.fflags, 0);
    // DZ: finite nonzero / 0.
    let (hart, _) = run(&[fdiv_s(3, 1, 2, RNE)], |hart, _| {
        hart.fregs[1] = sbits(-1.0);
        hart.fregs[2] = sbits(0.0);
    });
    assert_eq!(hart.fregs[3], sbits(f32::NEG_INFINITY));
    assert_eq!(hart.csr.fflags, DZ);
    // 0/0 and inf-inf and 0*inf are NV.
    for (words, a, b) in [
        (fdiv_s(3, 1, 2, RNE), 0.0f32, 0.0f32),
        (fsub_s(3, 1, 2, RNE), f32::INFINITY, f32::INFINITY),
        (fmul_s(3, 1, 2, RNE), 0.0, f32::INFINITY),
    ] {
        let (hart, _) = run(&[words], |hart, _| {
            hart.fregs[1] = sbits(a);
            hart.fregs[2] = sbits(b);
        });
        assert_eq!(hart.fregs[3], boxs(CANON_S), "a={a} b={b}");
        assert_eq!(hart.csr.fflags, NV, "a={a} b={b}");
    }
    // OF: max finite * 2 -> inf with OF|NX under RNE.
    let (hart, _) = run(&[fmul_s(3, 1, 2, RNE)], |hart, _| {
        hart.fregs[1] = sbits(f32::MAX);
        hart.fregs[2] = sbits(2.0);
    });
    assert_eq!(hart.fregs[3], sbits(f32::INFINITY));
    assert_eq!(hart.csr.fflags, OF | NX);
    // UF: 3 * min_subnormal * 0.5 = 1.5 ulp, tie to even -> 2 ulp.
    let (hart, _) = run(&[fmul_s(3, 1, 2, RNE)], |hart, _| {
        hart.fregs[1] = boxs(0x0000_0003);
        hart.fregs[2] = sbits(0.5);
    });
    assert_eq!(hart.fregs[3], boxs(0x0000_0002));
    assert_eq!(hart.csr.fflags, UF | NX);
    // Exact subnormal result: no flags.
    let (hart, _) = run(&[fadd_s(3, 1, 1, RNE)], |hart, _| {
        hart.fregs[1] = boxs(0x0000_0001);
    });
    assert_eq!(hart.fregs[3], boxs(0x0000_0002));
    assert_eq!(hart.csr.fflags, 0);
    // NX only: 1.0 + 2^-25 rounds back to 1.0.
    let (hart, _) = run(&[fadd_s(3, 1, 2, RNE)], |hart, _| {
        hart.fregs[1] = sbits(1.0);
        hart.fregs[2] = boxs(0x3300_0000); // 2^-25
    });
    assert_eq!(hart.fregs[3], sbits(1.0));
    assert_eq!(hart.csr.fflags, NX);
}

#[test]
fn rounding_modes_fcvt_and_add() {
    // fcvt.w.d on ties and inexact values, every mode.
    let cases: &[(f64, u32, i64)] = &[
        (2.5, RNE, 2),
        (2.5, RMM, 3),
        (2.5, RTZ, 2),
        (2.5, RDN, 2),
        (2.5, RUP, 3),
        (-2.5, RNE, -2),
        (-2.5, RMM, -3),
        (-2.5, RTZ, -2),
        (-2.5, RDN, -3),
        (-2.5, RUP, -2),
        (2.1, RNE, 2),
        (2.1, RUP, 3),
        (-2.1, RDN, -3),
        (-2.1, RUP, -2),
        (3.5, RNE, 4), // tie to even upward
    ];
    for &(value, rm, expected) in cases {
        let (hart, _) = run(&[fcvt_w_d(3, 1, rm)], |hart, _| {
            hart.fregs[1] = dbits(value);
        });
        assert_eq!(hart.regs[3], expected as u64, "value={value} rm={rm}");
        assert_eq!(hart.csr.fflags, NX, "value={value} rm={rm}");
    }
    // Dynamic rounding through frm.
    let (hart, _) = run(
        &[
            addi(5, 0, RUP as i32),
            csrrw(0, 0x002, 5), // frm = RUP
            fcvt_w_d(3, 1, DYN),
        ],
        |hart, _| hart.fregs[1] = dbits(2.1),
    );
    assert_eq!(hart.regs[3], 3);
    // fadd.s directed: 1.0 + 2^-25.
    for (rm, expected) in [
        (RUP, 0x3f80_0001u32),
        (RDN, 0x3f80_0000),
        (RNE, 0x3f80_0000),
    ] {
        let (hart, _) = run(&[fadd_s(3, 1, 2, rm)], |hart, _| {
            hart.fregs[1] = sbits(1.0);
            hart.fregs[2] = boxs(0x3300_0000);
        });
        assert_eq!(hart.fregs[3], boxs(expected), "rm={rm}");
        assert_eq!(hart.csr.fflags, NX);
    }
    // Negative directed: -1.0 + -2^-25 under RDN steps away from zero.
    let (hart, _) = run(&[fadd_s(3, 1, 2, RDN)], |hart, _| {
        hart.fregs[1] = sbits(-1.0);
        hart.fregs[2] = boxs(0xb300_0000);
    });
    assert_eq!(hart.fregs[3], boxs(0xbf80_0001));
    // fcvt.d.l inexact: 2^53 + 1.
    for (rm, expected) in [(RNE, (1u64 << 53) as f64), (RUP, (1u64 << 53) as f64 + 2.0)] {
        let (hart, _) = run(&[fcvt_d_l(1, 5, rm)], |hart, _| {
            hart.regs[5] = (1 << 53) + 1;
        });
        assert_eq!(hart.fregs[1], dbits(expected), "rm={rm}");
        assert_eq!(hart.csr.fflags, NX);
    }
    // fdiv.d directed modes bracket the RNE result.
    let mut results = [0u64; 3];
    for (idx, rm) in [RDN, RNE, RUP].iter().enumerate() {
        let (hart, _) = run(&[fdiv_d(3, 1, 2, *rm)], |hart, _| {
            hart.fregs[1] = dbits(1.0);
            hart.fregs[2] = dbits(3.0);
        });
        results[idx] = hart.fregs[3];
        assert_eq!(hart.csr.fflags, NX);
    }
    assert_eq!(results[1], dbits(1.0 / 3.0));
    assert!(results[0] <= results[1] && results[1] < results[2]);
    assert_eq!(results[2], results[1] + 1);
}

#[test]
fn fma_exactness_and_signs() {
    // (1 + 2^-23)^2 - (1 + 2^-22) = 2^-46 exactly when fused; the
    // unfused product would round to 1 + 2^-22 and give zero.
    let (hart, _) = run(&[fma(0x47, 3, 1, 1, 2, 0, RNE)], |hart, _| {
        // fmsub.s f3, f1, f1, f2
        hart.fregs[1] = boxs(0x3f80_0001);
        hart.fregs[2] = boxs(0x3f80_0002);
    });
    assert_eq!(hart.fregs[3], boxs(0x2880_0000)); // 2^-46
    assert_eq!(hart.csr.fflags, 0);
    // Sign variants with simple values: a=2, b=3, c=1.
    for (op, expected) in [(0x43, 7.0f64), (0x47, 5.0), (0x4b, -5.0), (0x4f, -7.0)] {
        let (hart, _) = run(&[fma(op, 4, 1, 2, 3, 1, RNE)], |hart, _| {
            hart.fregs[1] = dbits(2.0);
            hart.fregs[2] = dbits(3.0);
            hart.fregs[3] = dbits(1.0);
        });
        assert_eq!(hart.fregs[4], dbits(expected), "op={op:#x}");
    }
    // Invalid FMA: 0 * inf + 1 -> NV canonical; inf product - inf addend -> NV.
    let (hart, _) = run(&[fma(0x43, 4, 1, 2, 3, 1, RNE)], |hart, _| {
        hart.fregs[1] = dbits(0.0);
        hart.fregs[2] = dbits(f64::INFINITY);
        hart.fregs[3] = dbits(1.0);
    });
    assert_eq!(hart.fregs[4], CANON_D);
    assert_eq!(hart.csr.fflags, NV);
    let (hart, _) = run(&[fma(0x47, 4, 1, 2, 3, 1, RNE)], |hart, _| {
        hart.fregs[1] = dbits(f64::INFINITY);
        hart.fregs[2] = dbits(2.0);
        hart.fregs[3] = dbits(f64::INFINITY);
    });
    assert_eq!(hart.fregs[4], CANON_D);
    assert_eq!(hart.csr.fflags, NV);
}

#[test]
fn fclass_all_classes() {
    let s_cases: &[(u32, u64)] = &[
        (0xff80_0000, 1 << 0), // -inf
        (0xbf80_0000, 1 << 1), // -normal
        (0x8000_0001, 1 << 2), // -subnormal
        (0x8000_0000, 1 << 3), // -0
        (0x0000_0000, 1 << 4), // +0
        (0x0000_0001, 1 << 5), // +subnormal
        (0x3f80_0000, 1 << 6), // +normal
        (0x7f80_0000, 1 << 7), // +inf
        (SNAN_S, 1 << 8),
        (QNAN_S, 1 << 9),
    ];
    for &(bits, expected) in s_cases {
        let (hart, _) = run(&[fclass_s(3, 1)], |hart, _| {
            hart.fregs[1] = boxs(bits);
        });
        assert_eq!(hart.regs[3], expected, "bits={bits:#x}");
        assert_eq!(hart.csr.fflags, 0);
    }
    let (hart, _) = run(&[fclass_d(3, 1), fclass_d(4, 2)], |hart, _| {
        hart.fregs[1] = 0x7ff0_0000_0000_0001; // sNaN D
        hart.fregs[2] = dbits(-0.0);
    });
    assert_eq!(hart.regs[3], 1 << 8);
    assert_eq!(hart.regs[4], 1 << 3);
}

#[test]
fn fcvt_saturation() {
    // NaN -> max positive, NV.
    let (hart, _) = run(&[fcvt_w_s(3, 1, RNE), fcvt_lu_d(4, 2, RNE)], |hart, _| {
        hart.fregs[1] = boxs(QNAN_S);
        hart.fregs[2] = CANON_D;
    });
    assert_eq!(hart.regs[3], 0x7fff_ffff);
    assert_eq!(hart.regs[4], u64::MAX);
    assert_eq!(hart.csr.fflags, NV);
    // +inf / overflow -> max; -inf / underflow -> min (signed) or 0.
    let (hart, _) = run(
        &[
            fcvt_w_s(3, 1, RNE), // +inf
            fcvt_w_s(4, 2, RNE), // -inf -> i32::MIN sign-extended
            fcvt_w_s(5, 6, RNE), // 3e9 overflow
            fcvt_l_d(7, 8, RNE), // -1e30 -> i64::MIN
        ],
        |hart, _| {
            hart.fregs[1] = sbits(f32::INFINITY);
            hart.fregs[2] = sbits(f32::NEG_INFINITY);
            hart.fregs[6] = sbits(3.0e9);
            hart.fregs[8] = dbits(-1.0e30);
        },
    );
    assert_eq!(hart.regs[3], 0x7fff_ffff);
    assert_eq!(hart.regs[4], 0xffff_ffff_8000_0000);
    assert_eq!(hart.regs[5], 0x7fff_ffff);
    assert_eq!(hart.regs[7], 1u64 << 63);
    assert_eq!(hart.csr.fflags, NV);
    // Unsigned negative: -1.5 rounds out of range (NV, 0); -0.4
    // rounds to 0 in range (NX only).
    let (hart, _) = run(&[fcvt_wu_s(3, 1, RNE)], |hart, _| {
        hart.fregs[1] = sbits(-1.5);
    });
    assert_eq!(hart.regs[3], 0);
    assert_eq!(hart.csr.fflags, NV);
    let (hart, _) = run(&[fcvt_wu_s(3, 1, RNE)], |hart, _| {
        hart.fregs[1] = sbits(-0.4);
    });
    assert_eq!(hart.regs[3], 0);
    assert_eq!(hart.csr.fflags, NX);
    // WU result sign-extension: 2^31 -> 0x8000_0000 sign-extended.
    let (hart, _) = run(&[fcvt_wu_s(3, 1, RNE)], |hart, _| {
        hart.fregs[1] = sbits(2147483648.0);
    });
    assert_eq!(hart.regs[3], 0xffff_ffff_8000_0000);
    assert_eq!(hart.csr.fflags, 0);
    // int -> float: fcvt.s.wu of 0xffff_ffff rounds to 2^32, NX.
    let (hart, _) = run(
        &[
            fcvt_s_wu(1, 5, RNE),
            fcvt_s_w(2, 6, RNE),
            fcvt_d_lu(3, 7, RNE),
        ],
        |hart, _| {
            hart.regs[5] = u64::MAX;
            hart.regs[6] = (-3i64) as u64;
            hart.regs[7] = 42;
        },
    );
    assert_eq!(hart.fregs[1], sbits(4294967296.0));
    assert_eq!(hart.fregs[2], sbits(-3.0));
    assert_eq!(hart.fregs[3], dbits(42.0));
    assert_eq!(hart.csr.fflags, NX);
}

#[test]
fn fs_zero_traps_and_dirty_sd() {
    // FS=0: FP arithmetic, FP load, FP CSR read, compressed FP trap.
    for words in [
        vec![fadd_s(3, 1, 2, RNE)],
        vec![flw(3, 0, 0x100)],
        vec![csrrs(3, 0x001, 0)], // fflags
        vec![csrrs(3, 0x003, 0)], // fcsr
    ] {
        let exit = run_trap(&words, Config::default(), |hart, _| {
            hart.csr.mstatus = 0; // FS=0
            hart.fregs[1] = sbits(1.0);
            hart.fregs[2] = sbits(2.0);
        });
        assert_eq!(exit, Exit::Trap(2), "words={words:x?}");
    }
    // c.fld f9, 0(x8) = 0x2401? funct3=001, rs1'=0, off=0, rd'=1, op=01
    let mut bus = RamBus::new();
    bus.load16(0, &[0x2000 | (1 << 2)]); // c.fld f9, 0(x8)
    let mut hart = Hart::new(0, 0);
    hart.csr.mstatus = 0;
    assert_eq!(hart.run(&mut bus, 10).exit, Some(Exit::Trap(2)));

    // FS resets to Initial (1), SD=0; an FP write dirties FS and SD reads 1.
    let (hart, _) = run(
        &[
            csrrs(10, 0x300, 0), // mstatus before
            fadd_s(3, 1, 2, RNE),
            csrrs(11, 0x300, 0), // mstatus after
        ],
        |hart, _| {
            hart.fregs[1] = sbits(1.0);
            hart.fregs[2] = sbits(2.0);
        },
    );
    assert_eq!((hart.regs[10] >> 13) & 3, 1, "FS initial");
    assert_eq!(hart.regs[10] >> 63, 0, "SD clear");
    assert_eq!((hart.regs[11] >> 13) & 3, 3, "FS dirty");
    assert_eq!(hart.regs[11] >> 63, 1, "SD set");
    // Writing an FP CSR dirties FS; a pure FP store does not.
    let (hart, _) = run(
        &[addi(5, 0, 0x1f), csrrw(0, 0x001, 5), csrrs(11, 0x300, 0)],
        |_, _| {},
    );
    assert_eq!((hart.regs[11] >> 13) & 3, 3);
    assert_eq!(hart.csr.fflags, 0x1f);
    let (hart, _) = run(&[fsd(7, 1, 0), csrrs(11, 0x300, 0)], |hart, _| {
        hart.regs[7] = 0x1000;
        hart.fregs[1] = dbits(1.0);
    });
    assert_eq!((hart.regs[11] >> 13) & 3, 1, "fsd must not dirty FS");
}

#[test]
fn fp_csr_warl_and_fcsr_layout() {
    let (hart, _) = run(
        &[
            addi(5, 0, 2),
            csrrw(0, 0x002, 5), // frm = RDN
            addi(5, 0, 7),
            csrrw(6, 0x002, 5), // frm = 7: WARL-ignored, old=2
            csrrs(7, 0x002, 0), // frm still 2
            addi(5, 0, 0x15),
            csrrw(0, 0x001, 5), // fflags = 0x15
            csrrs(8, 0x003, 0), // fcsr = frm<<5 | fflags
            // Write fcsr with frm field 6 (invalid) and fflags 0x02:
            // frm unchanged, fflags updated.
            addi(5, 0, (6 << 5) | 0x02),
            csrrw(0, 0x003, 5),
            csrrs(9, 0x003, 0),
        ],
        |_, _| {},
    );
    assert_eq!(hart.regs[6], 2);
    assert_eq!(hart.regs[7], 2);
    assert_eq!(hart.regs[8], (2 << 5) | 0x15);
    assert_eq!(hart.regs[9], (2 << 5) | 0x02);
}

#[test]
fn compressed_fp_load_store() {
    // c.fsd f9, 8(x8); c.fld f10, 8(x8); c.fsdsp f9, 16(sp);
    // c.fldsp f11, 16(sp); c.ebreak
    fn c_fld(rd_p: u16, rs1_p: u16, off: u16) -> u16 {
        0x2000 | ((off >> 3) & 7) << 10 | (rs1_p - 8) << 7 | ((off >> 6) & 3) << 5 | (rd_p - 8) << 2
    }
    fn c_fsd(rs2_p: u16, rs1_p: u16, off: u16) -> u16 {
        0xa000
            | ((off >> 3) & 7) << 10
            | (rs1_p - 8) << 7
            | ((off >> 6) & 3) << 5
            | (rs2_p - 8) << 2
    }
    fn c_fldsp(rd: u16, off: u16) -> u16 {
        0x2002 | ((off >> 5) & 1) << 12 | rd << 7 | ((off >> 3) & 3) << 5 | ((off >> 6) & 7) << 2
    }
    fn c_fsdsp(rs2: u16, off: u16) -> u16 {
        0xa002 | ((off >> 3) & 7) << 10 | ((off >> 6) & 7) << 7 | rs2 << 2
    }
    let mut bus = RamBus::new();
    bus.load16(
        0,
        &[
            c_fsd(9, 8, 8),
            c_fld(10, 8, 8),
            c_fsdsp(9, 16),
            c_fldsp(11, 16),
            c_fsdsp(9, 256), // offset bit 8
            c_fldsp(12, 256),
            0x9002, // c.ebreak
        ],
    );
    let mut hart = Hart::new(0, 0);
    hart.regs[8] = 0x1000;
    hart.regs[2] = 0x2000; // sp
    hart.fregs[9] = dbits(3.25);
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.fregs[10], dbits(3.25));
    assert_eq!(hart.fregs[11], dbits(3.25));
    assert_eq!(hart.fregs[12], dbits(3.25));
    assert_eq!(bus.read64(0x1008), dbits(3.25));
    // c.fldsp with rd=0 is reserved.
    let mut bus = RamBus::new();
    bus.load16(0, &[c_fldsp(0, 0)]);
    let mut hart = Hart::new(0, 0);
    assert_eq!(hart.run(&mut bus, 10).exit, Some(Exit::Trap(2)));
}

#[test]
fn fmin_fmax_nan_and_signed_zero() {
    let (hart, _) = run(
        &[
            fmin_s(3, 1, 2), // min(-0, +0) = -0
            fmax_s(4, 1, 2), // max(-0, +0) = +0
            fmin_s(5, 6, 7), // min(qNaN, 1) = 1, no NV
            fmax_s(8, 9, 7), // max(sNaN, 1) = 1, NV
        ],
        |hart, _| {
            hart.fregs[1] = sbits(-0.0);
            hart.fregs[2] = sbits(0.0);
            hart.fregs[6] = boxs(QNAN_S);
            hart.fregs[7] = sbits(1.0);
            hart.fregs[9] = boxs(SNAN_S);
        },
    );
    assert_eq!(hart.fregs[3], sbits(-0.0));
    assert_eq!(hart.fregs[4], sbits(0.0));
    assert_eq!(hart.fregs[5], sbits(1.0));
    assert_eq!(hart.fregs[8], sbits(1.0));
    assert_eq!(hart.csr.fflags, NV);
    // Both NaN -> canonical.
    let (hart, _) = run(&[fmin_s(3, 1, 2)], |hart, _| {
        hart.fregs[1] = boxs(0x7fc0_0001);
        hart.fregs[2] = boxs(QNAN_S);
    });
    assert_eq!(hart.fregs[3], boxs(CANON_S));
    assert_eq!(hart.csr.fflags, 0);
}

#[test]
fn compare_nan_flag_difference() {
    // feq is quiet: qNaN gives 0 with no NV; sNaN gives NV.
    // flt/fle are signaling: any NaN gives NV.
    let (hart, _) = run(
        &[
            feq_s(3, 1, 2),
            flt_s(4, 1, 2),
            fle_s(5, 6, 2),
            feq_s(7, 6, 2),
        ],
        |hart, _| {
            hart.fregs[1] = boxs(QNAN_S);
            hart.fregs[2] = sbits(1.0);
            hart.fregs[6] = boxs(SNAN_S);
        },
    );
    assert_eq!(
        (hart.regs[3], hart.regs[4], hart.regs[5], hart.regs[7]),
        (0, 0, 0, 0)
    );
    assert_eq!(hart.csr.fflags, NV);
    // Isolate: feq with qNaN only must not set NV.
    let (hart, _) = run(&[feq_s(3, 1, 2)], |hart, _| {
        hart.fregs[1] = boxs(QNAN_S);
        hart.fregs[2] = sbits(1.0);
    });
    assert_eq!(hart.csr.fflags, 0);
    // Ordinary comparisons, including -0 == +0.
    let (hart, _) = run(
        &[feq_s(3, 1, 2), flt_s(4, 5, 2), fle_s(6, 5, 5)],
        |hart, _| {
            hart.fregs[1] = sbits(-0.0);
            hart.fregs[2] = sbits(0.0);
            hart.fregs[5] = sbits(-1.0);
        },
    );
    assert_eq!((hart.regs[3], hart.regs[4], hart.regs[6]), (1, 1, 1));
}

#[test]
fn fsqrt_cases() {
    let (hart, _) = run(
        &[fsqrt_d(3, 1, RNE), fsqrt_s(4, 2, RNE), fsqrt_d(5, 6, RNE)],
        |hart, _| {
            hart.fregs[1] = dbits(2.0);
            hart.fregs[2] = sbits(-1.0);
            hart.fregs[6] = dbits(-0.0);
        },
    );
    assert_eq!(hart.fregs[3], dbits(2.0f64.sqrt()));
    assert_eq!(hart.fregs[4], boxs(CANON_S));
    assert_eq!(hart.fregs[5], dbits(-0.0));
    assert_eq!(hart.csr.fflags, NV | NX);
}

#[test]
fn fcvt_between_formats() {
    // S -> D exact; sNaN -> NV + canonical D.
    let (hart, _) = run(&[fcvt_d_s(3, 1, RNE), fcvt_d_s(4, 2, RNE)], |hart, _| {
        hart.fregs[1] = sbits(1.5);
        hart.fregs[2] = boxs(SNAN_S);
    });
    assert_eq!(hart.fregs[3], dbits(1.5));
    assert_eq!(hart.fregs[4], CANON_D);
    assert_eq!(hart.csr.fflags, NV);
    // D -> S overflow: 3.5e38 under each mode.
    for (rm, expected) in [
        (RNE, f32::INFINITY),
        (RTZ, f32::MAX),
        (RDN, f32::MAX),
        (RUP, f32::INFINITY),
        (RMM, f32::INFINITY),
    ] {
        let (hart, _) = run(&[fcvt_s_d(3, 1, rm)], |hart, _| {
            hart.fregs[1] = dbits(3.5e38);
        });
        assert_eq!(hart.fregs[3], sbits(expected), "rm={rm}");
        assert_eq!(hart.csr.fflags, OF | NX, "rm={rm}");
    }
    // Negative overflow mirrors.
    let (hart, _) = run(&[fcvt_s_d(3, 1, RDN)], |hart, _| {
        hart.fregs[1] = dbits(-3.5e38);
    });
    assert_eq!(hart.fregs[3], sbits(f32::NEG_INFINITY));
    assert_eq!(hart.csr.fflags, OF | NX);
    // D -> S tie: 1 + 2^-24 is half an S ulp above 1.
    for (rm, expected) in [(RNE, 1.0f32), (RMM, f32::from_bits(0x3f80_0001))] {
        let (hart, _) = run(&[fcvt_s_d(3, 1, rm)], |hart, _| {
            hart.fregs[1] = dbits(1.0 + 2f64.powi(-24));
        });
        assert_eq!(hart.fregs[3], sbits(expected), "rm={rm}");
        assert_eq!(hart.csr.fflags, NX);
    }
    // Tiny D -> S: underflow to zero (RNE) or min subnormal (RUP).
    let (hart, _) = run(&[fcvt_s_d(3, 1, RNE)], |hart, _| {
        hart.fregs[1] = dbits(1e-320);
    });
    assert_eq!(hart.fregs[3], sbits(0.0));
    assert_eq!(hart.csr.fflags, UF | NX);
    let (hart, _) = run(&[fcvt_s_d(3, 1, RUP)], |hart, _| {
        hart.fregs[1] = dbits(1e-320);
    });
    assert_eq!(hart.fregs[3], boxs(0x0000_0001));
    assert_eq!(hart.csr.fflags, UF | NX);
}

#[test]
fn fsgnj_payload_preserved() {
    // NaN payload passes through; only the sign bit changes.
    let (hart, _) = run(
        &[
            fsgnj_s(3, 1, 2, 0), // sign from f2 (negative)
            fsgnj_s(4, 1, 2, 1), // negated sign
            fsgnj_s(5, 1, 2, 2), // xor of signs
        ],
        |hart, _| {
            hart.fregs[1] = boxs(0x7fc0_1234);
            hart.fregs[2] = sbits(-1.0);
        },
    );
    assert_eq!(hart.fregs[3], boxs(0xffc0_1234));
    assert_eq!(hart.fregs[4], boxs(0x7fc0_1234));
    assert_eq!(hart.fregs[5], boxs(0xffc0_1234));
    assert_eq!(hart.csr.fflags, 0);
}

#[test]
fn fp_load_store_misaligned_and_faults() {
    let (hart, bus) = run(&[fld(3, 7, 1), fsd(7, 3, 17), flw(4, 7, 3)], |hart, bus| {
        hart.regs[7] = 0x1000;
        bus.write64(0x1001, dbits(2.5));
    });
    assert_eq!(hart.fregs[3], dbits(2.5));
    assert_eq!(bus.read64(0x1011), dbits(2.5));
    assert_eq!(hart.fregs[4], boxs((dbits(2.5) >> 16) as u32));
    // Faults: load cause 5, store cause 7.
    let exit = run_trap(&[fld(3, 7, 0)], Config::default(), |hart, _| {
        hart.regs[7] = 0x10_0000;
    });
    assert_eq!(exit, Exit::Trap(5));
    let exit = run_trap(&[fsd(7, 3, 0)], Config::default(), |hart, _| {
        hart.regs[7] = 0x10_0000;
    });
    assert_eq!(exit, Exit::Trap(7));
}

#[test]
fn illegal_fp_encodings() {
    for words in [
        vec![fadd_s(3, 1, 2, 5)],            // rm=5 reserved
        vec![fadd_s(3, 1, 2, 6)],            // rm=6 reserved
        vec![opfp(0x2c, 3, 1, 1, RNE)],      // fsqrt rs2 != 0
        vec![opfp(0x02, 3, 1, 2, RNE)],      // fmt=2 (H) not implemented
        vec![fma(0x43, 3, 1, 2, 4, 2, RNE)], // fmadd funct2=2
        vec![opfp(0x70, 3, 1, 1, 0)],        // fmv.x.w rs2 != 0
        vec![opfp(0x20, 3, 1, 0, RNE)],      // fcvt.s.s (src == dst)
        vec![i(0x07, 3, 0, 1, 0)],           // FP load funct3=0
    ] {
        let exit = run_trap(&words, Config::default(), |hart, _| {
            hart.fregs[1] = sbits(1.0);
            hart.fregs[2] = sbits(2.0);
        });
        assert_eq!(exit, Exit::Trap(2), "words={words:x?}");
    }
}

#[test]
fn misa_advertises_imafdc() {
    let (hart, _) = run(&[csrrs(3, 0x301, 0)], |_, _| {});
    let misa = hart.regs[3];
    assert_eq!(misa >> 62, 2);
    for bit in [8, 12, 0, 5, 3, 2] {
        assert!(misa & (1 << bit) != 0, "misa bit {bit} missing");
    }
    // The default preset enables S and U as well.
    assert!(misa & (1 << 18) != 0, "S bit must be on by default");
    assert!(misa & (1 << 20) != 0, "U bit must be on by default");
}

#[test]
fn config_gating() {
    // Disabling M traps mul; add still works.
    let mut cfg = Config::rv64gc();
    cfg.m = false;
    let exit = run_trap(&[r(0x33, 3, 0, 1, 2, 1)], cfg, |hart, _| {
        hart.regs[1] = 6;
        hart.regs[2] = 7;
    });
    assert_eq!(exit, Exit::Trap(2));
    // Disabling A traps amoadd.
    let mut cfg = Config::rv64gc();
    cfg.a = false;
    let exit = run_trap(&[r(0x2f, 3, 3, 1, 2, 0)], cfg, |hart, _| {
        hart.regs[1] = 0x1000;
    });
    assert_eq!(exit, Exit::Trap(2));
    // Disabling C traps a compressed instruction.
    let mut cfg = Config::rv64gc();
    cfg.c = false;
    let mut bus = RamBus::new();
    bus.load16(0, &[0x4095]); // c.li x1, 5
    let mut hart = Hart::with_config(0, 0, cfg);
    assert_eq!(hart.run(&mut bus, 10).exit, Some(Exit::Trap(2)));
    // Disabling F traps FP instructions and FP CSR access, and
    // clears F and D in misa (D requires F).
    let mut cfg = Config::rv64gc();
    cfg.f = false;
    assert!(cfg.d, "preset has D; normalization must clear it");
    let exit = run_trap(&[fadd_d(3, 1, 2, RNE)], cfg, |hart, _| {
        hart.fregs[1] = dbits(1.0);
        hart.fregs[2] = dbits(2.0);
    });
    assert_eq!(exit, Exit::Trap(2));
    let exit = run_trap(&[csrrs(3, 0x001, 0)], cfg, |_, _| {});
    assert_eq!(exit, Exit::Trap(2));
    let hart = Hart::with_config(0, 0, cfg);
    assert!(!hart.config.d);
    assert_eq!(hart.csr.misa & ((1 << 5) | (1 << 3)), 0);
    // F without D: S works, D traps.
    let mut cfg = Config::rv64gc();
    cfg.d = false;
    let exit = run_trap(&[fadd_d(3, 1, 2, RNE)], cfg, |hart, _| {
        hart.fregs[1] = dbits(1.0);
        hart.fregs[2] = dbits(2.0);
    });
    assert_eq!(exit, Exit::Trap(2));
    let mut bus = RamBus::new();
    bus.load(0, &[fadd_s(3, 1, 2, RNE), EBREAK]);
    let mut hart = Hart::with_config(0, 0, cfg);
    hart.fregs[1] = sbits(1.0);
    hart.fregs[2] = sbits(2.0);
    assert_eq!(hart.run(&mut bus, 10).exit, Some(Exit::Ebreak));
    assert_eq!(hart.fregs[3], sbits(3.0));
    // rv64i-only config: misa has only I (plus MXL).
    let hart = Hart::with_config(0, 0, Config::rv64i());
    assert_eq!(hart.csr.misa, (2u64 << 62) | (1 << 8));
    // S/U flags affect misa : on in the preset,
    // clearing them clears the bits.
    let mut cfg = Config::rv64gc();
    cfg.s = false;
    cfg.u = false;
    let hart = Hart::with_config(0, 0, cfg);
    assert_eq!(hart.csr.misa & (1 << 18), 0);
    assert_eq!(hart.csr.misa & (1 << 20), 0);
}

/// Cross-check RNE arithmetic against host floating point on
/// pseudo-random finite operands (including subnormals and wide
/// exponent ranges). NaN results are compared as canonical.
#[test]
fn random_cross_check_vs_host() {
    let mut state = 0x1234_5678_9abc_def0u64;
    let mut next = move || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        state
    };
    for _ in 0..2000 {
        // D operands: random sign/mantissa, exponent field 0..=2046
        // (finite; includes subnormals and near-overflow).
        let mk_d = |next: &mut dyn FnMut() -> u64| {
            let sign = (next() & 1) << 63;
            let exp = (next() % 2047) << 52;
            let frac = next() & ((1u64 << 52) - 1);
            sign | exp | frac
        };
        let a = mk_d(&mut next);
        let b = mk_d(&mut next);
        let (fa, fb) = (f64::from_bits(a), f64::from_bits(b));
        let (hart, _) = run(
            &[
                fadd_d(3, 1, 2, RNE),
                fmul_d(4, 1, 2, RNE),
                fdiv_d(5, 1, 2, RNE),
                fma(0x43, 6, 1, 2, 1, 1, RNE), // fmadd.d f6, f1, f2, f1
            ],
            |hart, _| {
                hart.fregs[1] = a;
                hart.fregs[2] = b;
            },
        );
        let expected = [fa + fb, fa * fb, fa / fb, fa.mul_add(fb, fa)];
        for (idx, exp) in expected.iter().enumerate() {
            let got = hart.fregs[3 + idx];
            if exp.is_nan() {
                assert_eq!(got, CANON_D, "a={a:#x} b={b:#x} op={idx}");
            } else {
                assert_eq!(got, exp.to_bits(), "a={a:#x} b={b:#x} op={idx}");
            }
        }
        // D sqrt (of |a|) and D->S conversion against host.
        let (hart, _) = run(&[fsqrt_d(3, 1, RNE), fcvt_s_d(4, 1, RNE)], |hart, _| {
            hart.fregs[1] = a & 0x7fff_ffff_ffff_ffff;
        });
        assert_eq!(hart.fregs[3], dbits(fa.abs().sqrt()), "a={a:#x} sqrt");
        assert_eq!(
            hart.fregs[4],
            boxs((fa.abs() as f32).to_bits()),
            "a={a:#x} cvt"
        );
        // S operands similarly.
        let mk_s = |next: &mut dyn FnMut() -> u64| {
            let sign = ((next() & 1) as u32) << 31;
            let exp = ((next() % 255) as u32) << 23;
            let frac = (next() as u32) & ((1u32 << 23) - 1);
            sign | exp | frac
        };
        let a = mk_s(&mut next);
        let b = mk_s(&mut next);
        let (fa, fb) = (f32::from_bits(a), f32::from_bits(b));
        let (hart, _) = run(
            &[
                fadd_s(3, 1, 2, RNE),
                fmul_s(4, 1, 2, RNE),
                fdiv_s(5, 1, 2, RNE),
                fsqrt_s(6, 1, RNE),
            ],
            |hart, _| {
                hart.fregs[1] = boxs(a & 0x7fff_ffff); // positive for sqrt
                hart.fregs[2] = boxs(b);
            },
        );
        let fa_pos = f32::from_bits(a & 0x7fff_ffff);
        let expected = [fa_pos + fb, fa_pos * fb, fa_pos / fb, fa_pos.sqrt()];
        for (idx, exp) in expected.iter().enumerate() {
            let got = hart.fregs[3 + idx];
            if exp.is_nan() {
                assert_eq!(got, boxs(CANON_S), "a={a:#x} b={b:#x} op={idx}");
            } else {
                assert_eq!(got, boxs(exp.to_bits()), "a={a:#x} b={b:#x} op={idx}");
            }
        }
        let _ = fa;
    }
}

#[test]
fn fmv_x_w_improper_boxing() {
    // Regression (differential vs rsemu): fmv.x.w is a bit move and must
    // not canonicalize an improperly NaN-boxed register.
    let (hart, _) = run(&[fmv_x_w(7, 5)], |h, _| {
        h.fregs[5] = 0x0000_0000_3fc0_0000; // not NaN-boxed
    });
    assert_eq!(hart.regs[7], 0x0000_0000_3fc0_0000);
    let (hart, _) = run(&[fmv_x_w(7, 5)], |h, _| {
        h.fregs[5] = 0x1234_5678_bfc0_0000; // sign bit set in low word
    });
    assert_eq!(hart.regs[7], 0xffff_ffff_bfc0_0000);
}
