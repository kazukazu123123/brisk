//! Integration tests: RV64IMAC + Zicsr + Zifencei, M-mode.

use brisk::{Bus, BusError, Exit, Hart};

const RAM_SIZE: usize = 64 * 1024;

struct RamBus {
    mem: Vec<u8>,
    fast: bool,
}

impl RamBus {
    fn new() -> Self {
        RamBus {
            mem: vec![0u8; RAM_SIZE],
            fast: true,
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
    fn read64(&self, addr: usize) -> u64 {
        u64::from_le_bytes(self.mem[addr..addr + 8].try_into().unwrap())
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
        if self.fast {
            Some((&mut self.mem, 0))
        } else {
            None
        }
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
fn b(f3: u32, rs1: u32, rs2: u32, off: i32) -> u32 {
    let off = off as u32;
    0x63 | ((off >> 11) & 1) << 7
        | ((off >> 1) & 0xf) << 8
        | f3 << 12
        | rs1 << 15
        | rs2 << 20
        | ((off >> 5) & 0x3f) << 25
        | ((off >> 12) & 1) << 31
}
fn u(op: u32, rd: u32, imm20: u32) -> u32 {
    op | rd << 7 | imm20 << 12
}
fn j(rd: u32, off: i32) -> u32 {
    let off = off as u32;
    0x6f | rd << 7
        | ((off >> 12) & 0xff) << 12
        | ((off >> 11) & 1) << 20
        | ((off >> 1) & 0x3ff) << 21
        | ((off >> 20) & 1) << 31
}
const EBREAK: u32 = 0x0010_0073;
const ECALL: u32 = 0x0000_0073;
const MRET: u32 = 0x3020_0073;
const WFI: u32 = 0x1050_0073;
const FENCE_I: u32 = 0x0000_100f;

fn addi(rd: u32, rs1: u32, imm: i32) -> u32 {
    i(0x13, rd, 0, rs1, imm)
}
fn csrrw(rd: u32, csr: u32, rs1: u32) -> u32 {
    i(0x73, rd, 1, rs1, csr as i32)
}
fn csrrs(rd: u32, csr: u32, rs1: u32) -> u32 {
    i(0x73, rd, 2, rs1, csr as i32)
}
fn csrrc(rd: u32, csr: u32, rs1: u32) -> u32 {
    i(0x73, rd, 3, rs1, csr as i32)
}

/// Run a program at pc 0 until ebreak (mtvec=0) and return the hart.
fn run_prog(words: &[u32]) -> (Hart, RamBus) {
    let mut bus = RamBus::new();
    bus.load(0, words);
    let mut hart = Hart::new(0, 0);
    let result = hart.run(&mut bus, 100_000);
    assert_eq!(result.exit, Some(Exit::Ebreak), "program did not ebreak");
    (hart, bus)
}

#[test]
fn basic_alu_and_x0() {
    let (hart, _) = run_prog(&[
        addi(1, 0, 40),
        addi(2, 0, 2),
        r(0x33, 3, 0, 1, 2, 0), // add x3, x1, x2
        r(0x33, 0, 0, 1, 2, 0), // add x0, x1, x2 (suppressed)
        u(0x37, 4, 0x12345),    // lui x4
        i(0x13, 5, 1, 1, 3),    // slli x5, x1, 3
        i(0x1b, 6, 0, 1, -1),   // addiw x6, x1, -1
        EBREAK,
    ]);
    assert_eq!(hart.regs[3], 42);
    assert_eq!(hart.regs[0], 0);
    assert_eq!(hart.regs[4], 0x1234_5000);
    assert_eq!(hart.regs[5], 320);
    assert_eq!(hart.regs[6], 39);
}

#[test]
fn w_form_sign_extension() {
    let mut bus = RamBus::new();
    // addw x3, x1, x2 with x1 = 0x7fff_ffff, x2 = 1 -> 0x8000_0000 sign-extended
    bus.load(0, &[r(0x3b, 3, 0, 1, 2, 0), EBREAK]);
    let mut hart = Hart::new(0, 0);
    hart.regs[1] = 0x7fff_ffff;
    hart.regs[2] = 1;
    hart.run(&mut bus, 10);
    assert_eq!(hart.regs[3], 0xffff_ffff_8000_0000);
}

#[test]
fn div_rem_edge_cases() {
    // (a, b, div, rem, divu, remu)
    let cases: &[(u64, u64, u64, u64, u64, u64)] = &[
        (10, 0, u64::MAX, 10, u64::MAX, 10),
        (
            i64::MIN as u64,
            u64::MAX,
            i64::MIN as u64,
            0,
            0,
            i64::MIN as u64,
        ),
        (
            (-7i64) as u64,
            3,
            (-2i64) as u64,
            (-1i64) as u64,
            (-7i64) as u64 / 3,
            (-7i64) as u64 % 3,
        ),
        (7, (-3i64) as u64, (-2i64) as u64, 1, 0, 7),
    ];
    for &(a, b, div, rem, divu, remu) in cases {
        let mut bus = RamBus::new();
        bus.load(
            0,
            &[
                r(0x33, 3, 4, 1, 2, 1), // div
                r(0x33, 4, 6, 1, 2, 1), // rem
                r(0x33, 5, 5, 1, 2, 1), // divu
                r(0x33, 6, 7, 1, 2, 1), // remu
                EBREAK,
            ],
        );
        let mut hart = Hart::new(0, 0);
        hart.regs[1] = a;
        hart.regs[2] = b;
        hart.run(&mut bus, 10);
        assert_eq!(
            (hart.regs[3], hart.regs[4], hart.regs[5], hart.regs[6]),
            (div, rem, divu, remu),
            "a={a:#x} b={b:#x}"
        );
    }
    // W forms.
    let mut bus = RamBus::new();
    bus.load(
        0,
        &[
            r(0x3b, 3, 4, 1, 2, 1), // divw
            r(0x3b, 4, 6, 1, 2, 1), // remw
            EBREAK,
        ],
    );
    let mut hart = Hart::new(0, 0);
    hart.regs[1] = i32::MIN as i64 as u64;
    hart.regs[2] = u64::MAX;
    hart.run(&mut bus, 10);
    assert_eq!(hart.regs[3], i32::MIN as i64 as u64);
    assert_eq!(hart.regs[4], 0);
}

#[test]
fn mulh_variants() {
    let mut bus = RamBus::new();
    bus.load(
        0,
        &[
            r(0x33, 3, 1, 1, 2, 1), // mulh
            r(0x33, 4, 2, 1, 2, 1), // mulhsu
            r(0x33, 5, 3, 1, 2, 1), // mulhu
            EBREAK,
        ],
    );
    let mut hart = Hart::new(0, 0);
    hart.regs[1] = u64::MAX; // -1
    hart.regs[2] = 2;
    hart.run(&mut bus, 10);
    assert_eq!(hart.regs[3], u64::MAX); // -2 >> 64 arithmetic = -1
    assert_eq!(hart.regs[4], u64::MAX);
    assert_eq!(hart.regs[5], 1);
}

#[test]
fn load_store_sizes_and_sign() {
    let mut bus = RamBus::new();
    bus.write64(0x1000, 0x80ff_7f01_0203_0405);
    bus.load(
        0,
        &[
            u(0x37, 1, 1),        // lui x1, 1 -> 0x1000
            i(0x03, 2, 0, 1, 7),  // lb x2, 7(x1) = 0x80 -> sign extended
            i(0x03, 3, 4, 1, 7),  // lbu
            i(0x03, 4, 1, 1, 6),  // lh
            i(0x03, 5, 2, 1, 4),  // lw
            i(0x03, 6, 6, 1, 4),  // lwu
            i(0x03, 7, 3, 1, 0),  // ld
            s(0x23, 3, 1, 7, 16), // sd x7, 16(x1)
            s(0x23, 0, 1, 2, 24), // sb
            EBREAK,
        ],
    );
    let mut hart = Hart::new(0, 0);
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[2], 0xffff_ffff_ffff_ff80);
    assert_eq!(hart.regs[3], 0x80);
    assert_eq!(hart.regs[4], 0xffff_ffff_ffff_80ff);
    assert_eq!(hart.regs[5], 0xffff_ffff_80ff_7f01);
    assert_eq!(hart.regs[6], 0x80ff_7f01);
    assert_eq!(hart.regs[7], 0x80ff_7f01_0203_0405);
    assert_eq!(bus.read64(0x1010), 0x80ff_7f01_0203_0405);
    assert_eq!(bus.mem[0x1018], 0x80);
}

#[test]
fn misaligned_load_store_decomposed() {
    let mut bus = RamBus::new();
    bus.write64(0x1000, 0x1122_3344_5566_7788);
    bus.load(
        0,
        &[
            u(0x37, 1, 1),
            i(0x03, 2, 3, 1, 1),  // ld x2, 1(x1) misaligned
            i(0x03, 3, 2, 1, 3),  // lw x3, 3(x1) misaligned
            s(0x23, 3, 1, 2, 17), // sd x2, 17(x1) misaligned
            EBREAK,
        ],
    );
    let mut hart = Hart::new(0, 0);
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[2], 0x0011_2233_4455_6677);
    assert_eq!(hart.regs[3], 0x2233_4455);
    assert_eq!(bus.read64(0x1011), 0x0011_2233_4455_6677);
}

#[test]
fn branches_and_jumps() {
    let (hart, _) = run_prog(&[
        addi(1, 0, 0),
        addi(2, 0, 10),
        addi(1, 1, 1),  // loop: x1 += 1
        b(1, 1, 2, -4), // bne x1, x2, loop
        j(3, 8),        // jal x3, +8 (skip next)
        addi(1, 0, -1), // skipped
        addi(4, 0, 7),
        EBREAK,
    ]);
    assert_eq!(hart.regs[1], 10);
    assert_eq!(hart.regs[3], 20); // return address after jal at 16
    assert_eq!(hart.regs[4], 7);
}

#[test]
fn amo_ops() {
    let mut bus = RamBus::new();
    bus.write64(0x1000, 10);
    bus.load(
        0,
        &[
            u(0x37, 1, 1), // x1 = 0x1000
            addi(2, 0, 5),
            r(0x2f, 3, 3, 1, 2, 0x00), // amoadd.d x3, x2, (x1)
            r(0x2f, 4, 3, 1, 2, 0x20), // amoor.d x4, x2, (x1) ; mem=15, 15|5=15
            addi(2, 0, 3),
            r(0x2f, 5, 3, 1, 2, 0x40), // amomin.d x5, x2, (x1) ; min(15,3)=3
            r(0x2f, 6, 2, 1, 2, 0x04), // amoswap.w x6, x2, (x1)
            EBREAK,
        ],
    );
    let mut hart = Hart::new(0, 0);
    hart.run(&mut bus, 100);
    assert_eq!(hart.regs[3], 10);
    assert_eq!(hart.regs[4], 15);
    assert_eq!(hart.regs[5], 15);
    assert_eq!(hart.regs[6], 3);
    assert_eq!(bus.read64(0x1000) & 0xffff_ffff, 3);
}

#[test]
fn lr_sc_success_and_failure() {
    let mut bus = RamBus::new();
    bus.write64(0x1000, 111);
    bus.load(
        0,
        &[
            u(0x37, 1, 1),
            r(0x2f, 2, 3, 1, 0, 0x08), // lr.d x2, (x1)  (funct5=00010 -> f7=0x08)
            addi(3, 0, 222),
            r(0x2f, 4, 3, 1, 3, 0x0c), // sc.d x4, x3, (x1) (funct5=00011 -> f7=0x0c)
            r(0x2f, 5, 3, 1, 3, 0x0c), // sc.d again without lr -> fail
            EBREAK,
        ],
    );
    let mut hart = Hart::new(0, 0);
    hart.run(&mut bus, 100);
    assert_eq!(hart.regs[2], 111);
    assert_eq!(hart.regs[4], 0);
    assert_eq!(hart.regs[5], 1);
    assert_eq!(bus.read64(0x1000), 222);
}

#[test]
fn amo_misaligned_traps() {
    let mut bus = RamBus::new();
    bus.load(
        0,
        &[addi(1, 0, 0x1001 & 0x7ff), r(0x2f, 3, 3, 1, 2, 0), EBREAK],
    );
    // x1 = 1 (misaligned for .d)
    let mut hart = Hart::new(0, 0);
    hart.regs[1] = 0;
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Trap(6)));
    assert!(hart.halted);
}

#[test]
fn compressed_basics() {
    let mut bus = RamBus::new();
    // c.li x1, 5 ; c.addi x1, 3 ; c.mv x2, x1 ; c.add x2, x1 ; c.ebreak
    bus.load16(0, &[0x4095, 0x008d, 0x8106, 0x9106, 0x9002]);
    let mut hart = Hart::new(0, 0);
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[1], 8);
    assert_eq!(hart.regs[2], 16);
}

#[test]
fn compressed_stack_and_memory() {
    let mut bus = RamBus::new();
    // x2 (sp) = 0x2000 set by host.
    // c.sdsp x1, 0(sp) ; c.ldsp x3, 0(sp) ; c.swsp x1, 4(sp) ; c.lwsp x4, 4(sp) ; c.ebreak
    bus.load16(0, &[0xe006, 0x6182, 0xc206, 0x4212, 0x9002]);
    let mut hart = Hart::new(0, 0);
    hart.regs[2] = 0x2000;
    hart.regs[1] = 0xdead_beef_cafe_f00d;
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[3], 0xdead_beef_cafe_f00d);
    assert_eq!(hart.regs[4], 0xffff_ffff_cafe_f00d);
}

#[test]
fn compressed_branch_and_jump() {
    let mut bus = RamBus::new();
    // c.li x8, 3 ; loop: c.addi x8, -1 ; c.bnez x8, loop ; c.j +4 ; c.li x9, -1 ; c.ebreak
    // c.li x8,3 = 0x440d? encode: funct3=010, rd=8, imm=3 -> 0x4000|8<<7|3<<2 = 0x440c
    // c.addi x8,-1: funct3=000 rd=8 imm6=-1 -> sign bit12=1, imm[4:0]=31 -> 0x1000|8<<7|31<<2=0x147c
    // c.bnez x8,-2: funct3=111, rs1'=0, off=-2: imm[8]=1(bit12), imm[2:1]=3(bits4:3)
    //   -> 0xe000|0x1000|3<<3 = 0xf018
    // c.j +4: funct3=101, off4: imm[3]=1 -> bits5:3=001 -> 0xa000|1<<3=0xa008
    // c.li x9,-1: 0x4000|9<<7|1<<12|31<<2 = 0x54fc
    bus.load16(0, &[0x440d, 0x147d, 0xfc7d, 0xa011, 0x54fd, 0x9002]);
    let mut hart = Hart::new(0, 0);
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[8], 0);
    assert_eq!(hart.regs[9], 0);
}

#[test]
fn compressed_illegal_encodings() {
    for raw in [0x0000u16, 0x2001, 0x4002] {
        // 0x0000: illegal; 0x2001: c.addiw x0 (reserved); 0x4002: c.lwsp x0 (reserved)
        let mut bus = RamBus::new();
        bus.load16(0, &[raw]);
        let mut hart = Hart::new(0, 0);
        let result = hart.run(&mut bus, 10);
        assert_eq!(result.exit, Some(Exit::Trap(2)), "raw={raw:#x}");
    }
}

#[test]
fn csr_read_write_set_clear() {
    let (hart, _) = run_prog(&[
        addi(1, 0, 0x123),
        csrrw(2, 0x340, 1), // csrrw x2, mscratch, x1 (old=0)
        csrrs(3, 0x340, 0), // csrrs x3, mscratch, x0 (read)
        addi(4, 0, 0x0f0),
        csrrc(5, 0x340, 4), // clear bits 0xf0
        csrrs(6, 0x340, 0),
        i(0x73, 7, 5, 9, 0x340), // csrrwi x7, mscratch, 9
        csrrs(8, 0x340, 0),
        csrrs(9, 0xf14, 0),  // mhartid
        csrrs(10, 0x301, 0), // misa
        EBREAK,
    ]);
    assert_eq!(hart.regs[2], 0);
    assert_eq!(hart.regs[3], 0x123);
    assert_eq!(hart.regs[5], 0x123);
    assert_eq!(hart.regs[6], 0x103);
    assert_eq!(hart.regs[7], 0x103);
    assert_eq!(hart.regs[8], 9);
    assert_eq!(hart.regs[9], 0);
    assert_eq!(hart.regs[10] >> 62, 2); // MXL=2
    assert_eq!(
        hart.regs[10] & ((1 << 8) | (1 << 12) | (1 << 0) | (1 << 2)),
        (1 << 8) | (1 << 12) | (1 << 0) | (1 << 2)
    );
}

#[test]
fn csr_illegal_and_readonly() {
    // Unknown CSR.
    let mut bus = RamBus::new();
    bus.load(0, &[csrrs(1, 0x7c0, 0), EBREAK]);
    let mut hart = Hart::new(0, 0);
    assert_eq!(hart.run(&mut bus, 10).exit, Some(Exit::Trap(2)));
    // Write to read-only mhartid (0xf14).
    let mut bus = RamBus::new();
    bus.load(0, &[addi(1, 0, 1), csrrw(2, 0xf14, 1), EBREAK]);
    let mut hart = Hart::new(0, 0);
    assert_eq!(hart.run(&mut bus, 10).exit, Some(Exit::Trap(2)));
}

#[test]
fn trap_entry_and_mret() {
    let mut bus = RamBus::new();
    // Handler at 0x100: x5 += 1; mepc += 4; mret
    bus.load(
        0x100,
        &[
            addi(5, 5, 1),
            csrrs(6, 0x341, 0), // csrrs x6, mepc, x0
            addi(6, 6, 4),
            csrrw(0, 0x341, 6),
            csrrs(7, 0x342, 0), // mcause
            MRET,
        ],
    );
    bus.load(
        0,
        &[
            u(0x37, 1, 0), // placeholder replaced below
            ECALL,
            addi(8, 0, 42),
            csrrw(0, 0x305, 0), // mtvec = 0 so ebreak exits
            EBREAK,
        ],
    );
    // Set mtvec = 0x100 via host-side CSR poke for brevity.
    let mut hart = Hart::new(0, 4); // start at ecall
    hart.csr.mtvec = 0x100;
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[5], 1);
    assert_eq!(hart.regs[7], 11); // ecall from M
    assert_eq!(hart.regs[8], 42);
}

#[test]
fn ecall_ebreak_exit_without_mtvec() {
    let mut bus = RamBus::new();
    bus.load(0, &[ECALL]);
    let mut hart = Hart::new(0, 0);
    let result = hart.run(&mut bus, 10);
    assert_eq!(result.exit, Some(Exit::Ecall));
    assert_eq!(result.steps, 1);
}

#[test]
fn interrupt_priority_and_wfi() {
    let mut bus = RamBus::new();
    // Handler at 0x100: record mcause in x5, clear mie, mret.
    bus.load(
        0x100,
        &[
            csrrs(5, 0x342, 0),
            csrrw(0, 0x304, 0), // mie = 0
            MRET,
        ],
    );
    bus.load(
        0,
        &[
            addi(8, 0, 1),
            WFI,
            addi(9, 0, 2),
            csrrw(0, 0x305, 0),
            EBREAK,
        ],
    );
    let mut hart = Hart::new(0, 0);
    hart.csr.mtvec = 0x100;
    hart.csr.mie = (1 << 11) | (1 << 7); // MEIE | MTIE
    hart.csr.mstatus = 1 << 3; // MIE
    hart.set_interrupt((1 << 11) | (1 << 7)); // MEI + MTI pending
    let result = hart.run(&mut bus, 100);
    // MEI wins; handler clears mie; wfi then waits (pending but mie=0).
    assert_eq!(result.exit, Some(Exit::Wfi));
    assert!(hart.is_waiting());
    assert_eq!(hart.regs[5], (1u64 << 63) | 11);
    assert_eq!(hart.regs[8], 1);
    assert_eq!(hart.regs[9], 0);
    // Re-enable MTIE and wake: MIE still set, so MTI traps to handler.
    hart.csr.mie = 1 << 7;
    hart.set_interrupt(1 << 7);
    assert!(!hart.is_waiting());
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[5], (1u64 << 63) | 7);
    assert_eq!(hart.regs[9], 2);
}

#[test]
fn wfi_wake_without_mie_is_nop() {
    let mut bus = RamBus::new();
    bus.load(0, &[WFI, addi(1, 0, 3), EBREAK]);
    let mut hart = Hart::new(0, 0);
    hart.csr.mie = 1 << 7;
    hart.csr.mstatus = 0; // MIE clear: wake but do not trap
    hart.set_interrupt(1 << 7);
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[1], 3);
}

#[test]
fn self_modifying_code_invalidation() {
    // Execute target once (addi x1, x1, 1), overwrite it with
    // addi x1, x1, 10, jump back, execute again. Without invalidation
    // the cached block would add 1 again.
    let mut bus = RamBus::new();
    bus.load(
        0,
        &[
            addi(1, 0, 0),  // 0x00 x1 = 0
            addi(1, 1, 1),  // 0x04 target (first pass: +1)
            b(0, 5, 0, 16), // 0x08 beq x5, x0, +16 -> 0x18 first pass
            EBREAK,         // 0x0c
            0,
            0,                   // padding
            u(0x37, 2, 0),       // 0x18 lui x2, 0 (patched below)
            addi(2, 2, 0),       // 0x1c
            s(0x23, 2, 0, 2, 4), // 0x20 sw x2, 4(x0)
            FENCE_I,             // 0x24
            addi(5, 0, 1),       // 0x28 x5 = 1
            j(0, -0x24),         // 0x2c jal x0, 0x08... wait target is 0x04
        ],
    );
    // Patch: x2 = encoding of addi x1, x1, 10 = 0x00a08093.
    bus.load(
        0x18,
        &[
            u(0x37, 2, 0x00a08),
            addi(2, 2, 0x093 - 0x1000 + 0x1000 - 0x1000),
        ],
    );
    // Simpler: build the constant with lui+addi correctly:
    // 0x00a08093 = lui 0x00a08 << 12 | 0x093; addi imm 0x093 = 147.
    bus.load(0x18, &[u(0x37, 2, 0x00a08), addi(2, 2, 147)]);
    // Fix jump target: at 0x2c jump to 0x04 => off = -0x28.
    bus.load(0x2c, &[j(0, -0x28)]);
    // Second pass: beq x5,x0 not taken -> ebreak with x1 = 1 + 10 = 11.
    let mut hart = Hart::new(0, 0);
    let result = hart.run(&mut bus, 1000);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[1], 11);
}

#[test]
fn budget_exactness() {
    let mut bus = RamBus::new();
    // addi x1, x1, 1 ; jal x0, -4
    bus.load(0, &[0x00108093, 0xffdff06f]);
    let mut hart = Hart::new(0, 0);
    let result = hart.run(&mut bus, 1000);
    assert_eq!(result.steps, 1000);
    assert_eq!(result.exit, None);
    assert_eq!(hart.regs[1], 500);
    // Odd budget stops mid-block; resuming stays correct.
    let result = hart.run(&mut bus, 1);
    assert_eq!(result.steps, 1);
    let result = hart.run(&mut bus, 999);
    assert_eq!(result.steps, 999);
    assert_eq!(hart.regs[1], 1000);
}

#[test]
fn fetch_and_load_faults() {
    // Jump outside RAM.
    let mut bus = RamBus::new();
    bus.load(0, &[u(0x37, 1, 0x10000), i(0x67, 0, 0, 1, 0)]); // lui x1; jalr x0, 0(x1)
    let mut hart = Hart::new(0, 0);
    assert_eq!(hart.run(&mut bus, 10).exit, Some(Exit::Trap(1)));
    // Load outside RAM.
    let mut bus = RamBus::new();
    bus.load(0, &[u(0x37, 1, 0x10000), i(0x03, 2, 3, 1, 0), EBREAK]);
    let mut hart = Hart::new(0, 0);
    assert_eq!(hart.run(&mut bus, 10).exit, Some(Exit::Trap(5)));
}

#[test]
fn bus_trait_path_without_ram_fast_path() {
    let mut bus = RamBus::new();
    bus.fast = false;
    bus.load(
        0,
        &[
            addi(1, 0, 0x100),
            addi(2, 0, 77),
            s(0x23, 3, 1, 2, 0), // sd x2, 0(x1)
            i(0x03, 3, 3, 1, 0), // ld x3, 0(x1)
            EBREAK,
        ],
    );
    let mut hart = Hart::new(0, 0);
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[3], 77);
}

#[test]
fn minstret_and_time() {
    let mut bus = RamBus::new();
    bus.load(
        0,
        &[
            addi(1, 0, 1),
            addi(1, 1, 1),
            csrrs(2, 0xc02, 0), // instret
            csrrs(3, 0xc01, 0), // time
            EBREAK,
        ],
    );
    let mut hart = Hart::new(7, 0);
    hart.set_time(123456);
    hart.run(&mut bus, 100);
    // minstret is updated at run() boundaries, so it lags within a run;
    // after the run it counts all 5 instructions.
    assert_eq!(hart.csr.minstret, 5);
    assert_eq!(hart.regs[3], 123456);
    assert_eq!(hart.steps_total, 5);
}

#[test]
fn compressed_ca_alu() {
    // Regression (differential vs rsemu): c.sub/c.xor/c.or/c.and are the
    // bit12=0 CA forms (64-bit); c.subw/c.addw are bit12=1 (word).
    // x9 = 0xffffffff_80000000, x10 = 0x12345678 via preset registers.
    let cases: &[(u16, u64)] = &[
        (0x8c89, 0xffff_ffff_6dcb_a988), // c.sub x9, x10
        (0x8ca9, 0xffff_ffff_9234_5678), // c.xor x9, x10
        (0x8cc9, 0xffff_ffff_9234_5678), // c.or  x9, x10
        (0x8ce9, 0x0000_0000_0000_0000), // c.and x9, x10
        (0x9c89, 0x0000_0000_6dcb_a988), // c.subw x9, x10
        (0x9ca9, 0xffff_ffff_9234_5678), // c.addw x9, x10
    ];
    for &(instr, expected) in cases {
        let mut bus = RamBus::new();
        bus.load16(0, &[instr, 0x9002]); // instr; c.ebreak
        let mut hart = Hart::new(0, 0);
        hart.regs[9] = 0xffff_ffff_8000_0000;
        hart.regs[10] = 0x1234_5678;
        let result = hart.run(&mut bus, 10);
        assert_eq!(result.exit, Some(Exit::Ebreak), "instr {instr:#06x}");
        assert_eq!(hart.regs[9], expected, "instr {instr:#06x}");
    }
}

#[test]
fn decode_trap_counts_against_budget() {
    // Regression (differential vs rsemu): an illegal instruction traps at
    // decode time; it must still consume budget like an execution trap, so
    // run(1) stops at the handler entry instead of executing into it.
    let mut bus = RamBus::new();
    // mtvec = 0x1000; handler there is a single ebreak.
    bus.load(
        0,
        &[
            addi(5, 0, 0x100),
            i(0x13, 5, 1, 5, 4), // slli x5, x5, 4 -> 0x1000
            csrrw(0, 0x305, 5),
            0x0000_0000, // illegal
        ],
    );
    bus.load(0x1000, &[EBREAK]);
    let mut hart = Hart::new(0, 0);
    hart.run(&mut bus, 3);
    assert_eq!(hart.pc, 0xc); // at illegal instruction
    let result = hart.run(&mut bus, 1);
    assert_eq!(result.steps, 1);
    assert_eq!(hart.pc, 0x1000); // handler entry, not yet executed
    assert_eq!(hart.csr.mcause, 2);
}

#[test]
fn repeated_mixed_width_block_preserves_partial_budget_and_link() {
    for config in [brisk::Config::rv32gc(), brisk::Config::rv64gc()] {
        for budget in 0..=13 {
            let mut bus = RamBus::new();
            bus.load16(0, &[0x0085]); // c.addi x1, 1
            bus.load(2, &[addi(4, 5, 1), j(5, -6)]);
            let mut hart = Hart::with_config(0, 0, config);
            let result = hart.run(&mut bus, budget);
            assert_eq!(result.steps, budget);
            assert_eq!(result.exit, None);
            let full = budget / 3;
            let partial = budget % 3;
            assert_eq!(hart.pc, [0, 2, 6][partial as usize]);
            assert_eq!(hart.regs[1], full + u64::from(partial != 0));
            assert_eq!(hart.regs[5], if full == 0 { 0 } else { 10 });
            assert_eq!(
                hart.regs[4],
                if budget < 2 {
                    0
                } else if budget < 5 {
                    1
                } else {
                    11
                }
            );
            assert_eq!(hart.steps_total, budget);
            assert_eq!(hart.csr.minstret, budget);
        }
    }
}

#[test]
fn cached_memory_fault_reports_the_instruction_after_a_compressed_op() {
    let mut bus = RamBus::new();
    bus.load16(0, &[0x0085]); // c.addi x1, 1
    bus.load(2, &[i(0x03, 0, 3, 2, 0), j(0, -6)]); // ld x0, 0(x2)
    let mut hart = Hart::new(0, 0);
    hart.regs[2] = RAM_SIZE as u64;
    let result = hart.run(&mut bus, 20);
    assert_eq!(result.steps, 2);
    assert_eq!(result.exit, Some(Exit::Trap(5)));
    assert_eq!(hart.pc, 2);
    assert_eq!(hart.csr.mepc, 2);
    assert_eq!(hart.csr.mtval, RAM_SIZE as u64);
    assert_eq!(hart.regs[1], 1);
}

#[test]
fn linked_store_redecodes_a_cross_page_instruction_on_the_next_iteration() {
    let mut bus = RamBus::new();
    bus.load(
        0xffe,
        &[
            addi(1, 1, 1),
            s(0x23, 1, 2, 3, 0), // replace the upper half of addi
            j(0, -8),
        ],
    );
    let mut hart = Hart::new(0, 0xffe);
    hart.regs[2] = 0x1000;
    hart.regs[3] = (addi(1, 1, 9) >> 16) as u64;
    assert_eq!(hart.run(&mut bus, 6).steps, 6);
    assert_eq!(hart.pc, 0xffe);
    assert_eq!(hart.regs[1], 10);
}

#[test]
fn csr_interrupt_enable_is_observed_at_the_next_block() {
    use brisk::csr::{MSTATUS_MIE, addr::MSTATUS};
    for budget in [2, 3] {
        let mut bus = RamBus::new();
        bus.load(0, &[addi(1, 1, 1), csrrs(0, MSTATUS as u32, 2), j(0, 0)]);
        bus.load(0x100, &[addi(3, 0, 7)]);
        let mut hart = Hart::new(0, 0);
        hart.csr.mtvec = 0x100;
        hart.csr.mie = 1 << 7;
        hart.csr.mstatus &= !MSTATUS_MIE;
        hart.regs[2] = MSTATUS_MIE;
        hart.set_interrupt(1 << 7);
        let result = hart.run(&mut bus, budget);
        if budget == 2 {
            assert_eq!(result.steps, 2);
            assert_eq!(hart.pc, 8);
            hart.run(&mut bus, 1);
        } else {
            assert_eq!(result.steps, 3);
        }
        assert_eq!(hart.pc, 0x104);
        assert_eq!(hart.csr.mcause, (1 << 63) | 7);
        assert_eq!(hart.csr.mepc, 8);
        assert_eq!(hart.regs[1], 1);
        assert_eq!(hart.regs[3], 7);
    }
}

#[test]
fn closed_block_trace_matches_single_stepping_and_redecodes_after_host_invalidation() {
    for config in [brisk::Config::rv32gc(), brisk::Config::rv64gc()] {
        let setup = || {
            let mut bus = RamBus::new();
            bus.load(0, &[addi(1, 5, 1), j(5, 12)]);
            bus.load(16, &[u(0x17, 6, 0xfffff), addi(2, 2, 1), j(4, -24)]);
            (Hart::with_config(0, 0, config), bus)
        };
        let (mut hart, mut bus) = setup();
        let (mut single, mut single_bus) = setup();
        for budget in [777, 813] {
            let bulk = hart.run(&mut bus, budget);
            assert_eq!(bulk.steps, budget);
            assert_eq!(bulk.exit, None);
            for _ in 0..budget {
                assert_eq!(single.run(&mut single_bus, 1).exit, None);
            }
            assert_eq!(hart.pc, single.pc);
            assert_eq!(hart.regs, single.regs);
            assert_eq!(hart.csr.mcycle, single.csr.mcycle);

            // The host changes the body of one of the trace's blocks.
            bus.load(20, &[addi(2, 2, 5)]);
            single_bus.load(20, &[addi(2, 2, 5)]);
            hart.invalidate_cache();
            single.invalidate_cache();
        }
    }
}
