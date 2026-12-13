//! Integration tests: RV32 (Config.xlen = Xlen::Rv32) register width,
//! instruction legality, Sv32 MMU, PMP CSR mapping, high counter
//! CSRs, and trap delegation.

use brisk::{Bus, BusError, Config, Exit, Hart, Priv};

const RAM_SIZE: usize = 8 * 1024 * 1024;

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
    fn write32(&mut self, addr: usize, value: u32) {
        self.mem[addr..addr + 4].copy_from_slice(&value.to_le_bytes());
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

// Minimal encoders.
fn r(op: u32, rd: u32, f3: u32, rs1: u32, rs2: u32, f7: u32) -> u32 {
    op | rd << 7 | f3 << 12 | rs1 << 15 | rs2 << 20 | f7 << 25
}
fn i(op: u32, rd: u32, f3: u32, rs1: u32, imm: i32) -> u32 {
    op | rd << 7 | f3 << 12 | rs1 << 15 | ((imm as u32) & 0xfff) << 20
}
fn s(op: u32, f3: u32, rs1: u32, rs2: u32, imm: i32) -> u32 {
    let imm = imm as u32;
    op | (imm & 0x1f) << 7 | f3 << 12 | rs1 << 15 | rs2 << 20 | (imm >> 5) << 25
}
fn u(op: u32, rd: u32, imm20: u32) -> u32 {
    op | rd << 7 | imm20 << 12
}
const EBREAK: u32 = 0x0010_0073;
const ECALL: u32 = 0x0000_0073;
const MRET: u32 = 0x3020_0073;

fn addi(rd: u32, rs1: u32, imm: i32) -> u32 {
    i(0x13, rd, 0, rs1, imm)
}
fn lui(rd: u32, imm20: u32) -> u32 {
    u(0x37, rd, imm20)
}
fn csrrw(rd: u32, csr: u32, rs1: u32) -> u32 {
    i(0x73, rd, 1, rs1, csr as i32)
}
fn csrrs(rd: u32, csr: u32, rs1: u32) -> u32 {
    i(0x73, rd, 2, rs1, csr as i32)
}
fn lw(rd: u32, rs1: u32, imm: i32) -> u32 {
    i(0x03, rd, 2, rs1, imm)
}
fn sw(rs2: u32, rs1: u32, imm: i32) -> u32 {
    s(0x23, 2, rs1, rs2, imm)
}

// CSR addresses used below.
const SSTATUS: u32 = 0x100;
const SCAUSE: u32 = 0x142;
const SATP: u32 = 0x180;
const MSTATUS: u32 = 0x300;
const MISA: u32 = 0x301;
const MEDELEG: u32 = 0x302;
const MIDELEG: u32 = 0x303;
const MIE: u32 = 0x304;
const MTVEC: u32 = 0x305;
const MENVCFGH: u32 = 0x31a;
const MSTATUSH: u32 = 0x310;
const PMPCFG0: u32 = 0x3a0;
const PMPCFG1: u32 = 0x3a1;
const PMPCFG3: u32 = 0x3a3;
const PMPADDR0: u32 = 0x3b0;
const MEPC: u32 = 0x341;
const MCAUSE: u32 = 0x342;
const MTVAL: u32 = 0x343;
const MIP: u32 = 0x344;
const MCYCLE: u32 = 0xb00;
const MCYCLEH: u32 = 0xb80;
const CYCLEH: u32 = 0xc80;
const TIMEH: u32 = 0xc81;
const STVEC: u32 = 0x105;
const SEPC: u32 = 0x141;

/// Run an RV32 program at pc 0 and return the hart and bus.
fn run32(words: &[u32]) -> (Hart, RamBus) {
    run_cfg(words, Config::rv32gc())
}

fn run_cfg(words: &[u32], config: Config) -> (Hart, RamBus) {
    let mut bus = RamBus::new();
    bus.load(0, words);
    let mut hart = Hart::with_config(0, 0, config);
    let result = hart.run(&mut bus, 100_000);
    assert!(result.exit.is_some(), "program did not stop: {result:?}");
    (hart, bus)
}

/// Assert a single instruction traps as illegal on RV32 (mtvec=0,
/// so the hart halts with Exit::Trap(2)).
fn assert_illegal32(word: u32) {
    let mut bus = RamBus::new();
    bus.load(0, &[word, EBREAK]);
    let mut hart = Hart::with_config(0, 0, Config::rv32gc());
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Trap(2)), "word {word:#010x}");
    assert!(hart.halted);
}

#[test]
fn register_width_masking() {
    let (hart, _) = run32(&[
        lui(1, 0xfffff),              // x1 = 0xfffff000
        addi(1, 1, -1),               // x1 = 0xffffefff
        addi(2, 0, -1),               // x2 = 0xffffffff
        r(0x33, 3, 0, 2, 2, 0),       // add x3, x2, x2 = 0xfffffffe
        i(0x13, 4, 1, 2, 31),         // slli x4, x2, 31 = 0x80000000
        i(0x13, 5, 5, 4, 31),         // srli x5, x4, 31 = 1
        i(0x13, 6, 5, 4, 0x400 | 31), // srai x6, x4, 31 = 0xffffffff
        r(0x33, 7, 2, 2, 0, 0),       // slt x7, x2, x0 = 1 (-1 < 0)
        r(0x33, 8, 3, 2, 0, 0),       // sltu x8, x2, x0 = 0
        i(0x13, 9, 3, 2, -1),         // sltiu x9, x2, -1 = 0
        r(0x33, 10, 1, 2, 2, 1),      // mulh x10, x2, x2 = 0
        r(0x33, 11, 3, 2, 2, 1),      // mulhu x11, x2, x2 = 0xfffffffe
        r(0x33, 12, 4, 2, 0, 1),      // div x12, x2, x0 = 0xffffffff
        addi(13, 0, 33),              // shift amount 33
        r(0x33, 14, 1, 2, 13, 0),     // sll x14, x2, x13 = <<1
        lui(15, 0x80000),             // x15 = 0x80000000 (no sign ext)
        i(0x13, 16, 2, 15, 0),        // slti x16, x15, 0 = 1
        EBREAK,
    ]);
    assert_eq!(hart.regs[1], 0xffff_efff);
    assert_eq!(hart.regs[2], 0xffff_ffff);
    assert_eq!(hart.regs[3], 0xffff_fffe);
    assert_eq!(hart.regs[4], 0x8000_0000);
    assert_eq!(hart.regs[5], 1);
    assert_eq!(hart.regs[6], 0xffff_ffff);
    assert_eq!(hart.regs[7], 1);
    assert_eq!(hart.regs[8], 0);
    assert_eq!(hart.regs[9], 0);
    assert_eq!(hart.regs[10], 0);
    assert_eq!(hart.regs[11], 0xffff_fffe);
    assert_eq!(hart.regs[12], 0xffff_ffff);
    assert_eq!(hart.regs[14], 0xffff_fffe);
    assert_eq!(hart.regs[15], 0x8000_0000);
    assert_eq!(hart.regs[16], 1);
}

#[test]
fn address_wraps_at_32_bits() {
    // lw from 0xffffffff + 1 wraps to address 0 (the first word).
    let first = addi(10, 0, -1);
    let (hart, _) = run32(&[first, lw(11, 10, 1), EBREAK]);
    assert_eq!(hart.regs[11], first as u64);

    // Fetch from a high address faults with a 32-bit tval.
    let (hart, _) = run32(&[
        lui(10, 0xfffff),
        addi(10, 10, -2),     // x10 = 0xffffeffe
        i(0x67, 0, 0, 10, 0), // jalr x0, 0(x10)
        EBREAK,
    ]);
    assert!(hart.halted);
    assert_eq!(hart.csr.mcause, 1); // instruction access fault
    assert_eq!(hart.csr.mtval, 0xffff_effe);
}

#[test]
fn w_and_doubleword_instructions_illegal() {
    assert_illegal32(i(0x1b, 1, 0, 2, 1)); // addiw
    assert_illegal32(r(0x3b, 1, 0, 2, 3, 0)); // addw
    assert_illegal32(r(0x3b, 1, 0, 2, 3, 1)); // mulw
    assert_illegal32(i(0x03, 1, 3, 2, 0)); // ld
    assert_illegal32(i(0x03, 1, 6, 2, 0)); // lwu
    assert_illegal32(s(0x23, 3, 2, 1, 0)); // sd
    assert_illegal32(r(0x2f, 1, 3, 2, 3, 0x00)); // amoadd.d
    assert_illegal32(r(0x2f, 1, 3, 2, 0, 0x02)); // lr.d
    assert_illegal32(i(0x13, 1, 1, 2, 32)); // slli shamt[5] set
    // c.subw x8, x8 (CA format, bit12=1) and c.slli with shamt[5].
    let mut bus = RamBus::new();
    bus.load16(0, &[0x9c01, 0x9002]);
    let mut hart = Hart::with_config(0, 0, Config::rv32gc());
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(2)));
    let mut bus = RamBus::new();
    bus.load16(0, &[0x1082, 0x9002]); // c.slli x1, 32
    let mut hart = Hart::with_config(0, 0, Config::rv32gc());
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(2)));
}

#[test]
fn compressed_fp_word_legal() {
    // c.flw / c.fsw (quadrant 0) and c.flwsp / c.fswsp (quadrant 2)
    // exist on RV32 where RV64 has c.ld/c.sd/c.ldsp/c.sdsp.
    let mut bus = RamBus::new();
    bus.load(
        0,
        &[
            lui(10, 0x10),              // x10 = 0x10000
            lui(11, 0x3f800),           // x11 = 1.0f bits
            sw(11, 10, 0),              // mem[0x10000] = 1.0f
            addi(8, 10, 0),             // x8 = 0x10000 (prime reg)
            0x6004,                     // c.flw f9, 0(x8)  (+ c.nop half)
            r(0x53, 12, 0, 9, 0, 0x70), // fmv.x.w x12, f9
            sw(0, 10, 0),               // clear mem
            0xe004,                     // c.fsw f9, 0(x8)
            lw(13, 10, 0),              // x13 = stored bits
            addi(2, 10, 0),             // sp = 0x10000
            0x6502,                     // c.flwsp f10, 0(sp)
            0xe22a,                     // c.fswsp f10, 4(sp)
            lw(14, 10, 4),              // x14 = stored bits
            EBREAK,
        ],
    );
    // The compressed halfwords above pair with a following c.nop
    // (0x0001) in the high half of each loaded word slot; rewrite
    // those slots precisely.
    bus.load16(16, &[0x6004, 0x0001]);
    bus.load16(28, &[0xe004, 0x0001]);
    bus.load16(40, &[0x6502, 0x0001]);
    bus.load16(44, &[0xe22a, 0x0001]);
    let mut hart = Hart::with_config(0, 0, Config::rv32gc());
    let result = hart.run(&mut bus, 1000);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[12], 0x3f80_0000);
    assert_eq!(hart.regs[13], 0x3f80_0000);
    assert_eq!(hart.regs[14], 0x3f80_0000);
    assert_eq!(hart.fregs[9], 0xffff_ffff_3f80_0000); // NaN-boxed

    // With F disabled the same encoding is illegal (it is not c.ld).
    let mut cfg = Config::rv32gc();
    cfg.f = false;
    let mut bus = RamBus::new();
    bus.load16(0, &[0x6004, 0x9002]);
    let mut hart = Hart::with_config(0, 0, cfg);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(2)));
}

#[test]
fn c_jal() {
    // c.jal +4 skips one c.addi; link register x1 = pc + 2.
    let mut bus = RamBus::new();
    bus.load16(0, &[0x2011, 0x0285, 0x0309, 0x9002]);
    let mut hart = Hart::with_config(0, 0, Config::rv32gc());
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[1], 2);
    assert_eq!(hart.regs[5], 0);
    assert_eq!(hart.regs[6], 2);
}

#[test]
fn misa_and_presets() {
    let (hart, _) = run32(&[csrrs(1, MISA, 0), EBREAK]);
    let misa = hart.regs[1];
    assert_eq!(misa >> 30, 1, "MXL must be 1 (RV32): {misa:#x}");
    for bit in [8, 12, 0, 5, 3, 2, 18, 20] {
        assert!(misa & (1 << bit) != 0, "misa bit {bit} missing");
    }
    assert_eq!(misa >> 32, 0);

    let (hart, _) = run_cfg(&[csrrs(1, MISA, 0), EBREAK], Config::rv32i());
    assert_eq!(hart.regs[1], (1 << 30) | (1 << 8));

    // rv32i has no M extension.
    let mut bus = RamBus::new();
    bus.load(0, &[r(0x33, 1, 0, 2, 3, 1), EBREAK]); // mul
    let mut hart = Hart::with_config(0, 0, Config::rv32i());
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(2)));
}

/// M-mode setup shared by the Sv32 tests: PMP all-ones NAPOT RWX,
/// mtvec handler at 0x30000, satp Sv32 with root table at 0x10000,
/// mret to S-mode at VA 0x400000. S code is loaded at PA 0x20000.
fn sv32_bus(s_code: &[u32]) -> RamBus {
    let mut bus = RamBus::new();
    // Page tables: root 0x10000, level-0 table 0x11000.
    bus.write32(0x1_0000 + 4, (0x11 << 10) | 1); // root[1] -> L0 table
    bus.write32(0x1_1000, (0x20 << 10) | 0x0f); // VA 0x400000 -> PA 0x20000 RWX
    bus.write32(0x1_1004, (0x21 << 10) | 0x07); // VA 0x401000 -> PA 0x21000 RW
    bus.write32(0x1_0000 + 8, (0x400 << 10) | 0xc7); // megapage VA 0x800000 -> PA 0x400000
    bus.write32(0x2_1000, 0xdead_beef);
    bus.write32(0x40_0120, 0x1234_5678);
    bus.load(0x2_0000, s_code);
    bus.load(
        0x3_0000,
        &[csrrs(20, MCAUSE, 0), csrrs(21, MTVAL, 0), 0x0000_006f], // jal x0, 0
    );
    bus.load(
        0,
        &[
            addi(10, 0, -1),
            csrrw(0, PMPADDR0, 10), // all-ones (masked to 30 bits)
            addi(10, 0, 0x1f),      // NAPOT RWX
            csrrw(0, PMPCFG0, 10),
            lui(10, 0x30), // mtvec = 0x30000
            csrrw(0, MTVEC, 10),
            lui(10, 0x80000), // satp = Sv32 | root ppn 0x10
            addi(10, 10, 0x10),
            csrrw(0, SATP, 10),
            lui(10, 0x3), // mstatus = FS=1 | MPP=S (0x2800)
            addi(10, 10, -2048),
            csrrw(0, MSTATUS, 10),
            lui(10, 0x400), // mepc = VA 0x400000
            csrrw(0, MEPC, 10),
            MRET,
        ],
    );
    bus
}

#[test]
fn satp_sv32_walk() {
    let mut bus = sv32_bus(&[
        lui(10, 0x401),     // VA 0x401000 (data page)
        lw(11, 10, 0),      // marker via 4K page
        sw(11, 10, 4),      // store sets D
        lui(12, 0x800),     // VA 0x800000 (megapage)
        lw(13, 12, 0x120),  // marker via megapage
        csrrs(14, SATP, 0), // satp readback
        ECALL,              // to M handler
    ]);
    let mut hart = Hart::with_config(0, 0, Config::rv32gc());
    hart.run(&mut bus, 10_000);
    assert_eq!(hart.regs[11], 0xdead_beef);
    assert_eq!(hart.regs[13], 0x1234_5678);
    assert_eq!(hart.regs[14], 0x8000_0010);
    assert_eq!(hart.regs[20], 9); // ecall from S
    // Hardware A/D update: code leaf got A, data leaf got A|D.
    assert!(bus.read32(0x1_1000) & 0x40 != 0, "code PTE A bit");
    assert_eq!(bus.read32(0x1_1004) & 0xc0, 0xc0, "data PTE A|D bits");
    assert_eq!(bus.read32(0x2_1004), 0xdead_beef);
}

#[test]
fn satp_sv32_page_fault() {
    let mut bus = sv32_bus(&[
        lui(10, 0xc00), // VA 0xc00000: no root entry
        lw(11, 10, 0),
        ECALL,
    ]);
    let mut hart = Hart::with_config(0, 0, Config::rv32gc());
    hart.run(&mut bus, 10_000);
    assert_eq!(hart.regs[20], 13); // load page fault
    assert_eq!(hart.regs[21], 0x00c0_0000);
}

#[test]
fn pmp_cfg_mapping_rv32() {
    let (hart, _) = run32(&[
        addi(10, 0, 0x1f),
        csrrw(0, PMPCFG1, 10), // entry 4 = NAPOT RWX
        csrrs(11, PMPCFG1, 0), // reads back
        csrrs(12, PMPCFG0, 0), // entries 0-3 untouched
        addi(10, 0, -1),
        csrrw(0, PMPADDR0 + 4, 10),
        csrrs(13, PMPADDR0 + 4, 0), // bits 33:2 of the physical address
        addi(10, 0, 0x1f),
        csrrw(0, PMPCFG3, 10), // entry 12
        csrrs(14, PMPCFG3, 0),
        csrrs(15, MSTATUSH, 0), // RV32-only, reads zero
        csrrs(16, MENVCFGH, 0),
        EBREAK,
    ]);
    assert_eq!(hart.regs[11], 0x1f);
    assert_eq!(hart.regs[12], 0);
    assert_eq!(hart.regs[13], u32::MAX as u64);
    assert_eq!(hart.regs[14], 0x1f);
    assert_eq!(hart.regs[15], 0);
    assert_eq!(hart.regs[16], 0);

    // pmpcfg1 does not exist on RV64.
    let mut bus = RamBus::new();
    bus.load(0, &[csrrs(1, PMPCFG1, 0), EBREAK]);
    let mut hart = Hart::new(0, 0);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(2)));
}

#[test]
fn high_counter_csrs() {
    let mut bus = RamBus::new();
    bus.load(
        0,
        &[
            addi(10, 0, 5),
            csrrw(0, MCYCLEH, 10),
            csrrs(11, MCYCLEH, 0),
            csrrs(12, CYCLEH, 0),
            lui(10, 0x12),
            addi(10, 10, 0x345),  // 0x12345
            csrrw(0, MCYCLE, 10), // low write preserves high half
            csrrs(13, MCYCLEH, 0),
            csrrs(14, TIMEH, 0),
            EBREAK,
        ],
    );
    let mut hart = Hart::with_config(0, 0, Config::rv32gc());
    hart.set_time(0x2_0000_0000);
    let result = hart.run(&mut bus, 1000);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[11], 5);
    assert_eq!(hart.regs[12], 5);
    assert_eq!(hart.regs[13], 5);
    assert_eq!(hart.regs[14], 2);

    // mcycleh does not exist on RV64.
    let mut bus = RamBus::new();
    bus.load(0, &[csrrs(1, MCYCLEH, 0), EBREAK]);
    let mut hart = Hart::new(0, 0);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(2)));
}

#[test]
fn fp_conversions_rv32() {
    // fcvt.w.s and fmv.x.w work; 64-bit integer conversions and
    // fmv.x.d/fmv.d.x are RV64-only and trap.
    let (hart, _) = run32(&[
        lui(10, 0x3fc00),           // 1.5f bits
        r(0x53, 8, 0, 10, 0, 0x78), // fmv.w.x f8, x10
        r(0x53, 11, 0, 8, 0, 0x60), // fcvt.w.s x11, f8 (RNE -> 2)
        r(0x53, 12, 0, 8, 0, 0x70), // fmv.x.w x12, f8
        EBREAK,
    ]);
    assert_eq!(hart.regs[11], 2);
    assert_eq!(hart.regs[12], 0x3fc0_0000);

    assert_illegal32(r(0x53, 11, 0, 8, 2, 0x60)); // fcvt.l.s
    assert_illegal32(r(0x53, 11, 0, 8, 3, 0x61)); // fcvt.lu.d
    assert_illegal32(r(0x53, 8, 0, 10, 2, 0x69)); // fcvt.d.l
    assert_illegal32(r(0x53, 11, 0, 8, 0, 0x71)); // fmv.x.d
    assert_illegal32(r(0x53, 8, 0, 10, 0, 0x79)); // fmv.d.x
}

#[test]
fn delegation_and_mret_to_u() {
    let mut bus = RamBus::new();
    // S handler at 0x20000, U code at 0x21000, M handler 0x30000.
    bus.load(0x2_0000, &[csrrs(20, SCAUSE, 0), csrrs(21, SEPC, 0), ECALL]);
    bus.load(0x2_1000, &[ECALL]);
    bus.load(0x3_0000, &[csrrs(22, MCAUSE, 0), 0x0000_006f]);
    bus.load(
        0,
        &[
            addi(10, 0, -1),
            csrrw(0, PMPADDR0, 10),
            addi(10, 0, 0x1f),
            csrrw(0, PMPCFG0, 10),
            lui(10, 0x30),
            csrrw(0, MTVEC, 10),
            lui(10, 0x20),
            csrrw(0, STVEC, 10),
            addi(10, 0, 256), // medeleg: ecall-from-U
            csrrw(0, MEDELEG, 10),
            lui(10, 0x2), // mstatus = FS=1 | MPP=U (0x2000)
            csrrw(0, MSTATUS, 10),
            lui(10, 0x21), // mepc = 0x21000
            csrrw(0, MEPC, 10),
            MRET,
        ],
    );
    let mut hart = Hart::with_config(0, 0, Config::rv32gc());
    hart.run(&mut bus, 10_000);
    assert_eq!(hart.regs[20], 8); // ecall from U, delegated to S
    assert_eq!(hart.regs[21], 0x2_1000);
    assert_eq!(hart.regs[22], 9); // S handler's ecall reaches M
    assert_eq!(hart.priv_mode, Priv::M);
}

#[test]
fn delegated_interrupt_cause_bit31() {
    // STI delegated to S: scause carries the interrupt bit at
    // bit 31 on RV32.
    let mut bus = RamBus::new();
    bus.load(0x2_0000, &[csrrs(20, SCAUSE, 0), ECALL]); // S handler
    bus.load(0x2_1000, &[addi(5, 0, 1), ECALL]); // S code
    bus.load(0x3_0000, &[0x0000_006f]); // M handler: jal x0, 0
    bus.load(
        0,
        &[
            addi(10, 0, -1),
            csrrw(0, PMPADDR0, 10),
            addi(10, 0, 0x1f),
            csrrw(0, PMPCFG0, 10),
            lui(10, 0x30),
            csrrw(0, MTVEC, 10),
            lui(10, 0x20),
            csrrw(0, STVEC, 10),
            addi(10, 0, 32), // mideleg STI, mie STIE, mip STIP
            csrrw(0, MIDELEG, 10),
            csrrw(0, MIE, 10),
            csrrw(0, MIP, 10),
            lui(10, 0x3), // mstatus = FS=1 | MPP=S | SIE (0x2802)
            addi(10, 10, -2046),
            csrrw(0, MSTATUS, 10),
            lui(10, 0x21),
            csrrw(0, MEPC, 10),
            MRET,
        ],
    );
    let mut hart = Hart::with_config(0, 0, Config::rv32gc());
    hart.run(&mut bus, 10_000);
    assert_eq!(hart.regs[20], 0x8000_0005);
    // S code never ran: the interrupt fired on entry to S.
    assert_eq!(hart.regs[5], 0);
    let _ = SSTATUS; // (kept for symmetry with other suites)
}
