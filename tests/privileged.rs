//! Integration tests: S/U privilege modes, Sv39 MMU, PMP,
//! trap delegation, and Config s/u wiring.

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
        Some((&mut self.mem, 0))
    }
}

// Minimal encoders .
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
const SRET: u32 = 0x1020_0073;
const WFI: u32 = 0x1050_0073;
const SFENCE_VMA: u32 = 0x1200_0073;

fn addi(rd: u32, rs1: u32, imm: i32) -> u32 {
    i(0x13, rd, 0, rs1, imm)
}
fn csrrw(rd: u32, csr: u32, rs1: u32) -> u32 {
    i(0x73, rd, 1, rs1, csr as i32)
}
fn csrrs(rd: u32, csr: u32, rs1: u32) -> u32 {
    i(0x73, rd, 2, rs1, csr as i32)
}
fn ld(rd: u32, rs1: u32, imm: i32) -> u32 {
    i(0x03, rd, 3, rs1, imm)
}
fn sd(rs2: u32, rs1: u32, imm: i32) -> u32 {
    s(0x23, 3, rs1, rs2, imm)
}

// CSR addresses used below.
const SSTATUS: u32 = 0x100;
const SIE: u32 = 0x104;
const SEPC: u32 = 0x141;
const SCAUSE: u32 = 0x142;
const STVAL: u32 = 0x143;
const SIP: u32 = 0x144;
const SATP: u32 = 0x180;
const MSTATUS: u32 = 0x300;
const MEDELEG: u32 = 0x302;
const MIDELEG: u32 = 0x303;
const MENVCFG: u32 = 0x30a;
const PMPCFG0: u32 = 0x3a0;
const PMPADDR0: u32 = 0x3b0;
const CYCLE: u32 = 0xc00;

// PTE flags.
const V: u64 = 1;
const R: u64 = 2;
const W: u64 = 4;
const X: u64 = 8;
const U: u64 = 16;
const A: u64 = 64;
const D: u64 = 128;

// Standard layout: page tables at 0x1_0000.., code/data pages above.
const ROOT_PT: u64 = 0x1_0000;
const PA_CODE: u64 = 0x2_0000;
const PA_DATA: u64 = 0x2_1000;
const PA_DATA2: u64 = 0x2_2000;
const VA_CODE: u64 = 0x1_0000_0000;
const VA_DATA: u64 = 0x1_0000_1000;
const VA_DATA2: u64 = 0x1_0000_2000;

/// Tiny Sv39 page-table builder over the test RAM.
struct Pt {
    root: u64,
    next: u64,
}

impl Pt {
    fn new() -> Pt {
        Pt {
            root: ROOT_PT,
            next: ROOT_PT + 0x1000,
        }
    }
    fn map_level(&mut self, bus: &mut RamBus, va: u64, pa: u64, flags: u64, leaf: u8) {
        let mut table = self.root;
        for level in (leaf + 1..=2).rev() {
            let idx = (va >> (12 + 9 * level as u32)) & 0x1ff;
            let pte_addr = (table + idx * 8) as usize;
            let pte = bus.read64(pte_addr);
            if pte & V == 0 {
                let child = self.next;
                self.next += 0x1000;
                bus.write64(pte_addr, ((child >> 12) << 10) | V);
                table = child;
            } else {
                table = ((pte >> 10) & ((1u64 << 44) - 1)) << 12;
            }
        }
        let idx = (va >> (12 + 9 * leaf as u32)) & 0x1ff;
        bus.write64((table + idx * 8) as usize, ((pa >> 12) << 10) | flags);
    }
    fn map(&mut self, bus: &mut RamBus, va: u64, pa: u64, flags: u64) {
        self.map_level(bus, va, pa, flags, 0);
    }
    fn map_2m(&mut self, bus: &mut RamBus, va: u64, pa: u64, flags: u64) {
        self.map_level(bus, va, pa, flags, 1);
    }
    /// Address of the level-0 PTE for `va` (must already be mapped).
    fn pte_addr(&self, bus: &RamBus, va: u64) -> usize {
        let mut table = self.root;
        for level in (1..=2u8).rev() {
            let idx = (va >> (12 + 9 * level as u32)) & 0x1ff;
            let pte = bus.read64((table + idx * 8) as usize);
            table = ((pte >> 10) & ((1u64 << 44) - 1)) << 12;
        }
        (table + (va >> 12 & 0x1ff) * 8) as usize
    }
}

/// The usual M-firmware PMP setup: entry 0 is an unlocked all-ones
/// NAPOT RWX region, so S/U can reach all of memory.
fn allow_all_pmp(hart: &mut Hart) {
    hart.csr.pmpaddr[0] = (1u64 << 54) - 1;
    hart.csr.pmpcfg[0] = 0x1f; // R|W|X | NAPOT<<3
}

fn enable_sv39(hart: &mut Hart) {
    hart.csr.satp = (8u64 << 60) | (ROOT_PT >> 12);
}

#[test]
fn ecall_from_u_delegated_to_s() {
    let mut bus = RamBus::new();
    bus.load(0x1000, &[ECALL]);
    bus.load(
        0x2000,
        &[
            csrrs(5, SCAUSE, 0),
            csrrs(6, SEPC, 0),
            csrrs(7, SSTATUS, 0),
            EBREAK,
        ],
    );
    let mut hart = Hart::new(0, 0x1000);
    hart.priv_mode = Priv::U;
    allow_all_pmp(&mut hart);
    hart.csr.medeleg = 1 << 8; // delegate ecall-from-U
    hart.csr.stvec = 0x2000;
    hart.csr.mstatus |= 1 << 1; // SIE, to check SPIE capture
    // mtvec == 0, but the trap targets S, so it must not surface.
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[5], 8);
    assert_eq!(hart.regs[6], 0x1000);
    assert_eq!(hart.regs[7] & (1 << 8), 0, "SPP must record U");
    assert_ne!(hart.regs[7] & (1 << 5), 0, "SPIE must capture old SIE");
    assert_eq!(hart.regs[7] & (1 << 1), 0, "SIE cleared on entry");
    assert_eq!(hart.priv_mode, Priv::S);
}

#[test]
fn page_fault_delegated_to_s() {
    let mut bus = RamBus::new();
    let mut pt = Pt::new();
    pt.map(&mut bus, VA_CODE, PA_CODE, V | R | X | A);
    pt.map(&mut bus, VA_DATA2, PA_DATA2, V | R | X | A); // handler page
    bus.load(PA_CODE as usize, &[ld(3, 1, 0), EBREAK]);
    bus.load(
        PA_DATA2 as usize,
        &[
            csrrs(5, SCAUSE, 0),
            csrrs(6, STVAL, 0),
            csrrs(7, SEPC, 0),
            EBREAK,
        ],
    );
    let mut hart = Hart::new(0, VA_CODE);
    hart.priv_mode = Priv::S;
    allow_all_pmp(&mut hart);
    enable_sv39(&mut hart);
    hart.csr.medeleg = 1 << 13; // delegate load page faults
    hart.csr.stvec = VA_DATA2;
    hart.regs[1] = VA_DATA; // unmapped
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[5], 13);
    assert_eq!(hart.regs[6], VA_DATA, "stval is the faulting VA");
    assert_eq!(hart.regs[7], VA_CODE);
    assert_ne!(hart.csr.mstatus & (1 << 8), 0, "SPP must record S");
    assert_eq!(hart.priv_mode, Priv::S);
}

#[test]
fn mret_sret_round_trip() {
    let mut bus = RamBus::new();
    // M at 0: mepc = 0x1000, MPP = S, mret.
    bus.load(
        0,
        &[
            u(0x37, 2, 1),      // lui x2, 1 -> 0x1000
            csrrw(0, 0x341, 2), // mepc
            addi(1, 0, 1),
            i(0x13, 1, 1, 1, 11), // slli x1, x1, 11 -> MPP=S
            csrrw(0, MSTATUS, 1),
            MRET,
        ],
    );
    // S at 0x1000: sepc = 0x3000, SPP = U, sret.
    bus.load(
        0x1000,
        &[
            u(0x37, 1, 3), // lui x1, 3 -> 0x3000
            csrrw(0, SEPC, 1),
            csrrw(0, SSTATUS, 0), // SPP=U, SIE=0
            SRET,
        ],
    );
    // U at 0x3000.
    bus.load(0x3000, &[addi(5, 0, 42), ECALL, addi(5, 0, 99)]);
    // S handler at 0x2000.
    bus.load(
        0x2000,
        &[
            csrrs(6, SCAUSE, 0),
            csrrs(7, SEPC, 0),
            addi(8, 0, 7),
            EBREAK,
        ],
    );
    let mut hart = Hart::new(0, 0);
    allow_all_pmp(&mut hart);
    hart.csr.medeleg = 1 << 8;
    hart.csr.stvec = 0x2000;
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[5], 42, "U code ran");
    assert_eq!(hart.regs[6], 8);
    assert_eq!(hart.regs[7], 0x3004, "sepc points at the ecall");
    assert_eq!(hart.regs[8], 7);
    assert_eq!(hart.priv_mode, Priv::S);
}

#[test]
fn sv39_4k_load_store_fetch_and_ad() {
    let mut bus = RamBus::new();
    let mut pt = Pt::new();
    // No A/D anywhere: hardware must set them.
    pt.map(&mut bus, VA_CODE, PA_CODE, V | R | X);
    pt.map(&mut bus, VA_DATA, PA_DATA, V | R | W);
    bus.load(
        PA_CODE as usize,
        &[ld(3, 1, 0), addi(3, 3, 1), sd(3, 1, 0), ld(4, 1, 0), EBREAK],
    );
    bus.write64(PA_DATA as usize, 41);
    let mut hart = Hart::new(0, VA_CODE);
    hart.priv_mode = Priv::S;
    allow_all_pmp(&mut hart);
    enable_sv39(&mut hart);
    hart.regs[1] = VA_DATA;
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[4], 42);
    assert_eq!(bus.read64(PA_DATA as usize), 42);
    let data_pte = bus.read64(pt.pte_addr(&bus, VA_DATA));
    assert_ne!(data_pte & A, 0, "A set by load");
    assert_ne!(data_pte & D, 0, "D set by store");
    let code_pte = bus.read64(pt.pte_addr(&bus, VA_CODE));
    assert_ne!(code_pte & A, 0, "A set by fetch");
    assert_eq!(code_pte & D, 0, "fetch does not set D");
}

#[test]
fn sv39_superpage_2m() {
    let mut bus = RamBus::new();
    let mut pt = Pt::new();
    let va = 0x4000_0000u64;
    let pa = 0x20_0000u64;
    pt.map_2m(&mut bus, va, pa, V | R | W | X | A | D);
    bus.load(pa as usize, &[ld(3, 1, 0), sd(3, 1, 8), EBREAK]);
    bus.write64((pa + 0x10_0000) as usize, 0xdead);
    let mut hart = Hart::new(0, va);
    hart.priv_mode = Priv::S;
    allow_all_pmp(&mut hart);
    enable_sv39(&mut hart);
    hart.regs[1] = va + 0x10_0000;
    let result = hart.run(&mut bus, 100);
    assert_eq!(result.exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[3], 0xdead);
    assert_eq!(bus.read64((pa + 0x10_0008) as usize), 0xdead);
}

#[test]
fn sum_and_mxr() {
    // SUM: S load from a U page faults without SUM, works with it.
    let setup = |data_flags: u64| {
        let mut bus = RamBus::new();
        let mut pt = Pt::new();
        pt.map(&mut bus, VA_CODE, PA_CODE, V | R | X | A);
        pt.map(&mut bus, VA_DATA, PA_DATA, data_flags);
        bus.load(PA_CODE as usize, &[ld(3, 1, 0), EBREAK]);
        bus.write64(PA_DATA as usize, 77);
        let mut hart = Hart::new(0, VA_CODE);
        hart.priv_mode = Priv::S;
        allow_all_pmp(&mut hart);
        enable_sv39(&mut hart);
        hart.regs[1] = VA_DATA;
        (hart, bus)
    };
    let (mut hart, mut bus) = setup(V | R | W | U | A | D);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(13)));
    let (mut hart, mut bus) = setup(V | R | W | U | A | D);
    hart.csr.mstatus |= 1 << 18; // SUM
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[3], 77);
    // MXR: load from an X-only S page faults without MXR.
    let (mut hart, mut bus) = setup(V | X | A);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(13)));
    let (mut hart, mut bus) = setup(V | X | A);
    hart.csr.mstatus |= 1 << 19; // MXR
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[3], 77);
}

#[test]
fn u_mode_page_permissions() {
    // U fetch from an S page: instruction page fault.
    let mut bus = RamBus::new();
    let mut pt = Pt::new();
    pt.map(&mut bus, VA_CODE, PA_CODE, V | R | X | A); // U=0
    bus.load(PA_CODE as usize, &[EBREAK]);
    let mut hart = Hart::new(0, VA_CODE);
    hart.priv_mode = Priv::U;
    allow_all_pmp(&mut hart);
    enable_sv39(&mut hart);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(12)));
    assert_eq!(hart.csr.mtval, VA_CODE);
    // U load from an S page: load page fault (fetch from U page ok).
    let mut bus = RamBus::new();
    let mut pt = Pt::new();
    pt.map(&mut bus, VA_CODE, PA_CODE, V | R | X | U | A);
    pt.map(&mut bus, VA_DATA, PA_DATA, V | R | A); // U=0
    bus.load(PA_CODE as usize, &[ld(3, 1, 0), EBREAK]);
    let mut hart = Hart::new(0, VA_CODE);
    hart.priv_mode = Priv::U;
    allow_all_pmp(&mut hart);
    enable_sv39(&mut hart);
    hart.regs[1] = VA_DATA;
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(13)));
    assert_eq!(hart.csr.mtval, VA_DATA);
}

#[test]
fn pmp_tor() {
    let setup = |addr: u64| {
        let mut bus = RamBus::new();
        bus.load(0x1000, &[ld(3, 1, 0), sd(4, 1, 0), EBREAK]);
        bus.write64(0x2000, 123);
        let mut hart = Hart::new(0, 0x1000);
        hart.priv_mode = Priv::S; // Bare satp
        // Entry 0: TOR [0, 0x2000) RWX. Entry 1: TOR [0x2000, 0x3000) R.
        hart.csr.pmpaddr[0] = 0x2000 >> 2;
        hart.csr.pmpaddr[1] = 0x3000 >> 2;
        hart.csr.pmpcfg[0] = 0xf | (0x9 << 8);
        hart.regs[1] = addr;
        hart.regs[4] = 9;
        (hart, bus)
    };
    // Load allowed, store denied in the R-only TOR region.
    let (mut hart, mut bus) = setup(0x2000);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(7)));
    assert_eq!(hart.regs[3], 123);
    // Both allowed in the RWX region.
    let (mut hart, mut bus) = setup(0x1800);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(bus.read64(0x1800), 9);
    // No matching entry: S-mode is denied.
    let (mut hart, mut bus) = setup(0x3000);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(5)));
}

#[test]
fn pmp_napot_and_na4() {
    let setup = |addr: u64| {
        let mut bus = RamBus::new();
        bus.load(0x4000, &[i(0x03, 3, 2, 1, 0), EBREAK]); // lw x3, 0(x1)
        bus.write64(0x5000, 66);
        let mut hart = Hart::new(0, 0x4000);
        hart.priv_mode = Priv::S;
        // Entry 0: NAPOT 4K at 0x4000 RWX. Entry 1: NA4 at 0x5000 R.
        hart.csr.pmpaddr[0] = (0x4000 >> 2) | 0x1ff;
        hart.csr.pmpaddr[1] = 0x5000 >> 2;
        hart.csr.pmpcfg[0] = 0x1f | (0x11 << 8);
        hart.regs[1] = addr;
        (hart, bus)
    };
    let (mut hart, mut bus) = setup(0x5000);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[3], 66);
    // Just past the NA4 region: no match, denied.
    let (mut hart, mut bus) = setup(0x5004);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(5)));
    let (mut hart, mut bus) = setup(0x6000);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(5)));
}

#[test]
fn pmp_locked_denies_m_and_cfg_write_ignored() {
    let mut bus = RamBus::new();
    bus.load(
        0,
        &[
            csrrw(0, PMPCFG0, 1), // try to clear pmpcfg0 (x1 = 0)
            csrrs(5, PMPCFG0, 0),
            csrrw(0, PMPADDR0, 1), // try to clear pmpaddr0
            csrrs(6, PMPADDR0, 0),
            sd(4, 2, 0), // store into the locked R-only region
            EBREAK,
        ],
    );
    let mut hart = Hart::new(0, 0); // M-mode
    // Entry 0: locked NAPOT 4K at 0x2000, R only.
    hart.csr.pmpaddr[0] = (0x2000 >> 2) | 0x1ff;
    hart.csr.pmpcfg[0] = 0x99; // L | NAPOT<<3 | R
    hart.regs[2] = 0x2000;
    hart.regs[4] = 1;
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(7)));
    assert_eq!(hart.regs[5] & 0xff, 0x99, "locked cfg byte unchanged");
    assert_eq!(hart.regs[6], (0x2000 >> 2) | 0x1ff, "locked addr unchanged");
    assert_eq!(bus.read64(0x2000), 0);
}

#[test]
fn pmp_no_match_denies_s_fetch_and_walk() {
    // Bare S fetch with no PMP entries at all: access fault.
    let mut bus = RamBus::new();
    bus.load(0x1000, &[EBREAK]);
    let mut hart = Hart::new(0, 0x1000);
    hart.priv_mode = Priv::S;
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(1)));
    // Sv39 with no PMP: the page-table walk itself is denied, which
    // surfaces as a page fault of the original access.
    let mut bus = RamBus::new();
    let mut pt = Pt::new();
    pt.map(&mut bus, VA_CODE, PA_CODE, V | R | X | A);
    bus.load(PA_CODE as usize, &[EBREAK]);
    let mut hart = Hart::new(0, VA_CODE);
    hart.priv_mode = Priv::S;
    enable_sv39(&mut hart);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(12)));
}

#[test]
fn satp_unsupported_mode_unchanged() {
    let mut bus = RamBus::new();
    bus.load(
        0,
        &[
            csrrw(0, SATP, 1),
            csrrw(0, SATP, 2),
            csrrs(3, SATP, 0),
            EBREAK,
        ],
    );
    let mut hart = Hart::new(0, 0);
    hart.regs[1] = (8u64 << 60) | 0x10; // Sv39
    hart.regs[2] = (9u64 << 60) | 0x20; // unsupported MODE
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[3], hart.regs[1]);
    assert_eq!(hart.csr.satp, hart.regs[1]);
}

#[test]
fn sfence_vma_and_satp_write_flush() {
    // Remap the data page between two loads; the sfence.vma (or the
    // satp rewrite) in between must make the second load see the
    // new mapping.
    for flush_inst in [SFENCE_VMA, csrrw(0, SATP, 2)] {
        let mut bus = RamBus::new();
        let mut pt = Pt::new();
        pt.map(&mut bus, VA_CODE, PA_CODE, V | R | X | A);
        pt.map(&mut bus, VA_DATA, PA_DATA, V | R | W | A | D);
        bus.load(
            PA_CODE as usize,
            &[ld(3, 1, 0), flush_inst, ld(4, 1, 0), EBREAK],
        );
        bus.write64(PA_DATA as usize, 111);
        bus.write64(PA_DATA2 as usize, 222);
        let mut hart = Hart::new(0, VA_CODE);
        hart.priv_mode = Priv::S;
        allow_all_pmp(&mut hart);
        enable_sv39(&mut hart);
        hart.regs[1] = VA_DATA;
        hart.regs[2] = hart.csr.satp;
        assert_eq!(hart.run(&mut bus, 1).steps, 1);
        assert_eq!(hart.regs[3], 111);
        // Remap VA_DATA -> PA_DATA2 behind the core's back.
        let pte_addr = pt.pte_addr(&bus, VA_DATA);
        bus.write64(pte_addr, ((PA_DATA2 >> 12) << 10) | V | R | W | A | D);
        assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
        assert_eq!(hart.regs[4], 222, "flush_inst={flush_inst:#x}");
    }
}

#[test]
fn mprv_load_store_translation() {
    let mut bus = RamBus::new();
    let mut pt = Pt::new();
    pt.map(&mut bus, VA_DATA, PA_DATA, V | R | W | A | D);
    bus.load(0, &[ld(3, 1, 0), sd(4, 1, 8), EBREAK]);
    bus.write64(PA_DATA as usize, 0xabc);
    let mut hart = Hart::new(0, 0); // M-mode fetch is physical
    allow_all_pmp(&mut hart);
    enable_sv39(&mut hart);
    hart.csr.mstatus |= (1 << 17) | (1 << 11); // MPRV, MPP=S
    hart.regs[1] = VA_DATA;
    hart.regs[4] = 0xdef;
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[3], 0xabc);
    assert_eq!(bus.read64(PA_DATA as usize + 8), 0xdef);
}

#[test]
fn counter_gating() {
    let setup = |priv_mode: Priv, mcounteren: u64, scounteren: u64| {
        let mut bus = RamBus::new();
        bus.load(0x1000, &[csrrs(3, CYCLE, 0), EBREAK]);
        let mut hart = Hart::new(0, 0x1000);
        hart.priv_mode = priv_mode;
        allow_all_pmp(&mut hart);
        hart.csr.mcounteren = mcounteren;
        hart.csr.scounteren = scounteren;
        (hart, bus)
    };
    // U needs both enables.
    let (mut hart, mut bus) = setup(Priv::U, 1, 0);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(2)));
    let (mut hart, mut bus) = setup(Priv::U, 1, 1);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    let (mut hart, mut bus) = setup(Priv::U, 0, 1);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(2)));
    // S needs mcounteren only.
    let (mut hart, mut bus) = setup(Priv::S, 0, 1);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(2)));
    let (mut hart, mut bus) = setup(Priv::S, 1, 0);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
}

#[test]
fn sti_delegated_taken_in_s_and_u_not_m() {
    let setup = |priv_mode: Priv, sie: bool| {
        let mut bus = RamBus::new();
        bus.load(0x1000, &[addi(6, 0, 3), EBREAK]);
        bus.load(0x2000, &[csrrs(5, SCAUSE, 0), csrrw(0, SIE, 0), SRET]);
        let mut hart = Hart::new(0, 0x1000);
        hart.priv_mode = priv_mode;
        allow_all_pmp(&mut hart);
        hart.csr.stvec = 0x2000;
        hart.csr.mideleg = 1 << 5; // delegate STI
        hart.csr.mie = 1 << 5; // STIE
        if sie {
            hart.csr.mstatus |= 1 << 1; // SIE
        }
        hart.csr.mstatus |= 1 << 3; // MIE (must not matter for S-target)
        hart.set_interrupt(1 << 5); // STIP from host
        (hart, bus)
    };
    // In S with SIE: taken to the S handler, sret resumes.
    let (mut hart, mut bus) = setup(Priv::S, true);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[5], (1u64 << 63) | 5);
    assert_eq!(hart.regs[6], 3);
    assert_eq!(hart.csr.mie & (1 << 5), 0, "sie write cleared mie STIE");
    // In U: taken to S even with SIE clear.
    let (mut hart, mut bus) = setup(Priv::U, false);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[5], (1u64 << 63) | 5);
    assert_eq!(hart.regs[6], 3);
    // In M: an S-target interrupt is never taken.
    let (mut hart, mut bus) = setup(Priv::M, true);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[5], 0);
    assert_eq!(hart.csr.scause, 0);
    assert_eq!(hart.priv_mode, Priv::M);
}

#[test]
fn interrupt_priority_across_delegation() {
    let mut bus = RamBus::new();
    bus.load(0x1000, &[EBREAK]);
    // M handler: record cause, then clear mie/mtvec so ebreak exits.
    bus.load(
        0x2000,
        &[
            csrrs(5, 0x342, 0),
            csrrw(0, 0x304, 0),
            csrrw(0, 0x305, 0),
            EBREAK,
        ],
    );
    bus.load(0x3000, &[csrrs(6, SCAUSE, 0), EBREAK]); // S handler
    let mut hart = Hart::new(0, 0x1000);
    hart.priv_mode = Priv::U;
    allow_all_pmp(&mut hart);
    hart.csr.mtvec = 0x2000;
    hart.csr.stvec = 0x3000;
    hart.csr.mideleg = 1 << 5; // STI delegated, MEI not
    hart.csr.mie = (1 << 11) | (1 << 5);
    hart.set_interrupt((1 << 11) | (1 << 5));
    // MEI outranks STI across the eligible sets.
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[5], (1u64 << 63) | 11);
    assert_eq!(hart.regs[6], 0);
    assert_eq!(hart.priv_mode, Priv::M);
}

#[test]
fn vectored_stvec() {
    let mut bus = RamBus::new();
    bus.load(0x1000, &[addi(6, 0, 3), EBREAK]);
    // STI vector slot: base + 4*5.
    bus.load(0x2014, &[csrrs(5, SCAUSE, 0), csrrw(0, SIE, 0), SRET]);
    let mut hart = Hart::new(0, 0x1000);
    hart.priv_mode = Priv::S;
    allow_all_pmp(&mut hart);
    hart.csr.stvec = 0x2001; // vectored
    hart.csr.mideleg = 1 << 5;
    hart.csr.mie = 1 << 5;
    hart.csr.mstatus |= 1 << 1;
    hart.set_interrupt(1 << 5);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[5], (1u64 << 63) | 5);
    assert_eq!(hart.regs[6], 3);
}

#[test]
fn tvm_tw_and_wfi_rules() {
    let run_s = |inst: u32, mstatus_bits: u64| {
        let mut bus = RamBus::new();
        bus.load(0x1000, &[inst, addi(3, 0, 5), EBREAK]);
        let mut hart = Hart::new(0, 0x1000);
        hart.priv_mode = Priv::S;
        allow_all_pmp(&mut hart);
        hart.csr.mstatus |= mstatus_bits;
        hart.run(&mut bus, 100).exit
    };
    assert_eq!(
        run_s(csrrs(3, SATP, 0), 1 << 20),
        Some(Exit::Trap(2)),
        "TVM satp"
    );
    assert_eq!(
        run_s(SFENCE_VMA, 1 << 20),
        Some(Exit::Trap(2)),
        "TVM sfence"
    );
    assert_eq!(run_s(WFI, 1 << 21), Some(Exit::Trap(2)), "TW wfi");
    assert_eq!(run_s(csrrs(3, SATP, 0), 0), Some(Exit::Ebreak));
    // wfi in U is always illegal.
    let mut bus = RamBus::new();
    bus.load(0x1000, &[WFI, EBREAK]);
    let mut hart = Hart::new(0, 0x1000);
    hart.priv_mode = Priv::U;
    allow_all_pmp(&mut hart);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(2)));
    // wfi in S wakes on a pending delegated interrupt even though
    // SIE=0 means it is not taken; execution continues after wfi.
    let mut bus = RamBus::new();
    bus.load(0x1000, &[WFI, addi(3, 0, 5), EBREAK]);
    let mut hart = Hart::new(0, 0x1000);
    hart.priv_mode = Priv::S;
    allow_all_pmp(&mut hart);
    hart.csr.mideleg = 1 << 5;
    hart.csr.mie = 1 << 5;
    hart.set_interrupt(1 << 5);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[3], 5);
}

#[test]
fn config_s_disabled() {
    let mut cfg = Config::rv64gc();
    cfg.s = false;
    let hart = Hart::with_config(0, 0, cfg);
    assert_eq!(hart.csr.misa & (1 << 18), 0, "misa S clear");
    assert_ne!(hart.csr.misa & (1 << 20), 0, "misa U still set");
    // S CSRs and sret/sfence.vma trap illegal even in M.
    for inst in [csrrs(3, SATP, 0), csrrs(3, SSTATUS, 0), SRET, SFENCE_VMA] {
        let mut bus = RamBus::new();
        bus.load(0, &[inst, EBREAK]);
        let mut hart = Hart::with_config(0, 0, cfg);
        assert_eq!(
            hart.run(&mut bus, 100).exit,
            Some(Exit::Trap(2)),
            "inst={inst:#x}"
        );
    }
    // MPP=01 is treated as U (WARL).
    let mut bus = RamBus::new();
    bus.load(0, &[csrrw(0, MSTATUS, 1), csrrs(3, MSTATUS, 0), EBREAK]);
    let mut hart = Hart::with_config(0, 0, cfg);
    hart.regs[1] = 1 << 11; // MPP=S
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!((hart.regs[3] >> 11) & 0x3, 0, "MPP reads back as U");
    // No delegation: ecall from U surfaces via mtvec==0 despite
    // medeleg/stvec being set.
    let mut bus = RamBus::new();
    bus.load(0x1000, &[ECALL]);
    bus.load(0x2000, &[EBREAK]);
    let mut hart = Hart::with_config(0, 0x1000, cfg);
    hart.priv_mode = Priv::U;
    allow_all_pmp(&mut hart);
    hart.csr.medeleg = 1 << 8;
    hart.csr.stvec = 0x2000;
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ecall));
}

#[test]
fn config_u_disabled() {
    let mut cfg = Config::rv64gc();
    cfg.u = false;
    let hart = Hart::with_config(0, 0, cfg);
    assert_eq!(hart.csr.misa & (1 << 20), 0, "misa U clear");
    assert_ne!(hart.csr.misa & (1 << 18), 0, "misa S still set");
    // MPP/SPP cannot hold U: both WARL-map to S.
    let mut bus = RamBus::new();
    bus.load(
        0,
        &[
            csrrw(0, MSTATUS, 0),
            csrrs(3, MSTATUS, 0),
            csrrw(0, SSTATUS, 0),
            csrrs(4, SSTATUS, 0),
            EBREAK,
        ],
    );
    let mut hart = Hart::with_config(0, 0, cfg);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!((hart.regs[3] >> 11) & 0x3, 1, "MPP=U maps to S");
    assert_ne!(hart.regs[4] & (1 << 8), 0, "SPP=U maps to S");
}

#[test]
fn sie_sip_views() {
    // Non-delegated bits read as zero in sie/sip.
    let mut bus = RamBus::new();
    bus.load(0x1000, &[csrrs(3, SIE, 0), csrrs(4, SIP, 0), EBREAK]);
    let mut hart = Hart::new(0, 0x1000);
    hart.priv_mode = Priv::S;
    allow_all_pmp(&mut hart);
    hart.csr.mideleg = 1 << 5; // only STI delegated
    hart.csr.mie = 0x222;
    // Only STIP pending: SSI/SEI enabled-but-not-delegated would be
    // M-target interrupts and trap out of S before the reads.
    hart.set_interrupt(1 << 5);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[3], 1 << 5, "sie hides non-delegated mie bits");
    assert_eq!(hart.regs[4], 1 << 5);
    // sip likewise hides non-delegated pending bits (read from M so
    // the pending M-target bits do not trap first).
    let mut bus = RamBus::new();
    bus.load(0, &[csrrs(4, SIP, 0), EBREAK]);
    let mut hart = Hart::new(0, 0);
    hart.csr.mideleg = 1 << 5;
    hart.set_interrupt(0x222);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[4], 1 << 5, "sip hides non-delegated mip bits");
    // sie writes update mie only where delegated.
    let mut bus = RamBus::new();
    bus.load(0x1000, &[csrrw(0, SIE, 0), EBREAK]);
    let mut hart = Hart::new(0, 0x1000);
    hart.priv_mode = Priv::S;
    allow_all_pmp(&mut hart);
    hart.csr.mideleg = 1 << 5;
    hart.csr.mie = 0x222;
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.csr.mie, 0x222 & !(1 << 5));
    // sip: SSIP writable where delegated, STIP read-only.
    let mut bus = RamBus::new();
    bus.load(
        0x1000,
        &[addi(1, 0, 2), csrrw(0, SIP, 1), csrrs(3, SIP, 0), EBREAK],
    );
    let mut hart = Hart::new(0, 0x1000);
    hart.priv_mode = Priv::S;
    allow_all_pmp(&mut hart);
    hart.csr.mideleg = 0x222;
    hart.set_interrupt(1 << 5); // STIP pending from host
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[3], (1 << 1) | (1 << 5), "SSIP set, STIP visible");
    assert_ne!(hart.csr.mip() & (1 << 5), 0, "sip write did not clear STIP");
}

#[test]
fn sstatus_mstatus_views() {
    let mut bus = RamBus::new();
    bus.load(
        0x1000,
        &[csrrw(0, SSTATUS, 1), csrrs(3, SSTATUS, 0), EBREAK],
    );
    let mut hart = Hart::new(0, 0x1000);
    hart.priv_mode = Priv::S;
    allow_all_pmp(&mut hart);
    // SUM | MXR | SPP | SIE | FS=Dirty.
    hart.regs[1] = (1 << 18) | (1 << 19) | (1 << 8) | (1 << 1) | (3 << 13);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    let sstatus = hart.regs[3];
    assert_eq!((sstatus >> 32) & 0x3, 2, "UXL=2");
    assert_ne!(sstatus >> 63, 0, "SD set when FS dirty");
    assert_eq!(sstatus & (1 << 3), 0, "MIE not visible in sstatus");
    assert_eq!((sstatus >> 11) & 0x3, 0, "MPP not visible in sstatus");
    // The shared fields landed in mstatus storage.
    assert_eq!(hart.csr.mstatus & hart.regs[1], hart.regs[1]);
    // mstatus exposes SXL=2 and UXL=2 read-only.
    let mut bus = RamBus::new();
    bus.load(0, &[csrrs(3, MSTATUS, 0), EBREAK]);
    let mut hart = Hart::new(0, 0);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!((hart.regs[3] >> 34) & 0x3, 2, "SXL=2");
    assert_eq!((hart.regs[3] >> 32) & 0x3, 2, "UXL=2");
}

#[test]
fn deleg_masks_menvcfg_and_pmpcfg1_illegal() {
    let mut bus = RamBus::new();
    bus.load(
        0,
        &[
            csrrw(0, MEDELEG, 1),
            csrrs(3, MEDELEG, 0),
            csrrw(0, MIDELEG, 1),
            csrrs(4, MIDELEG, 0),
            csrrw(0, MENVCFG, 1),
            csrrs(5, MENVCFG, 0),
            EBREAK,
        ],
    );
    let mut hart = Hart::new(0, 0);
    hart.regs[1] = u64::MAX;
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[3], 0xb3ff);
    assert_eq!(hart.regs[4], 0x222);
    assert_eq!(hart.regs[5], 0, "menvcfg is WARL-zero");
    // pmpcfg1/pmpcfg3 are RV32-only: illegal on RV64.
    for csr in [0x3a1, 0x3a3] {
        let mut bus = RamBus::new();
        bus.load(0, &[csrrs(3, csr, 0), EBREAK]);
        let mut hart = Hart::new(0, 0);
        assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Trap(2)));
    }
}

#[test]
fn misaligned_load_crossing_page() {
    let mut bus = RamBus::new();
    let mut pt = Pt::new();
    pt.map(&mut bus, VA_CODE, PA_CODE, V | R | X | A);
    pt.map(&mut bus, VA_DATA, PA_DATA, V | R | A);
    pt.map(&mut bus, VA_DATA2, PA_DATA2, V | R | A);
    bus.load(PA_CODE as usize, &[ld(3, 1, 0), EBREAK]);
    bus.mem[PA_DATA as usize + 0xffc..PA_DATA as usize + 0x1000].copy_from_slice(&[1, 2, 3, 4]);
    bus.mem[PA_DATA2 as usize..PA_DATA2 as usize + 4].copy_from_slice(&[5, 6, 7, 8]);
    let mut hart = Hart::new(0, VA_CODE);
    hart.priv_mode = Priv::S;
    allow_all_pmp(&mut hart);
    enable_sv39(&mut hart);
    hart.regs[1] = VA_DATA + 0xffc;
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[3], 0x0807_0605_0403_0201);
}

#[test]
fn lr_sc_amo_translated() {
    let mut bus = RamBus::new();
    let mut pt = Pt::new();
    pt.map(&mut bus, VA_CODE, PA_CODE, V | R | X | A);
    pt.map(&mut bus, VA_DATA, PA_DATA, V | R | W | A | D);
    // Alias of the same physical page at another VA: the reservation
    // is physical, so SC through the alias succeeds.
    pt.map(&mut bus, VA_DATA2, PA_DATA, V | R | W | A | D);
    bus.load(
        PA_CODE as usize,
        &[
            r(0x2f, 3, 3, 1, 0, 0x08), // lr.d x3, (x1)
            r(0x2f, 4, 3, 2, 5, 0x0c), // sc.d x4, x5, (x2) via alias
            r(0x2f, 6, 3, 1, 5, 0x00), // amoadd.d x6, x5, (x1)
            EBREAK,
        ],
    );
    bus.write64(PA_DATA as usize, 100);
    let mut hart = Hart::new(0, VA_CODE);
    hart.priv_mode = Priv::S;
    allow_all_pmp(&mut hart);
    enable_sv39(&mut hart);
    hart.regs[1] = VA_DATA;
    hart.regs[2] = VA_DATA2;
    hart.regs[5] = 10;
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[3], 100);
    assert_eq!(hart.regs[4], 0, "SC succeeded through the alias");
    assert_eq!(hart.regs[6], 10, "AMO saw the SC result");
    assert_eq!(bus.read64(PA_DATA as usize), 20);
}

#[test]
fn sdtrig_csrs_are_warl_stub() {
    // No triggers are implemented: tselect reads slot 0, tdata1
    // reads type 0 ("no trigger"), and writes to the trigger CSRs
    // (and scontext) must not trap. This is what lets software
    // probing for Sdtrig (e.g. riscv-tests rv64mi/breakpoint) skip
    // cleanly.
    const TSELECT: u32 = 0x7a0;
    const TDATA1: u32 = 0x7a1;
    const TDATA2: u32 = 0x7a2;
    const TCONTROL: u32 = 0x7a5;
    const SCONTEXT: u32 = 0x5a8;
    let mut bus = RamBus::new();
    bus.load(
        0,
        &[
            addi(1, 0, 8),
            csrrs(0, TCONTROL, 1), // tcontrol.mte set, no trap
            csrrw(0, TSELECT, 0),
            csrrs(5, TSELECT, 0), // x5 = tselect = 0
            addi(1, 0, -1),
            csrrw(0, TDATA1, 1), // unsupported type: ignored
            csrrs(6, TDATA1, 0), // x6 = tdata1 = 0 (type 0)
            addi(1, 0, 0x123),
            csrrw(0, TDATA2, 1),
            csrrs(7, TDATA2, 0),   // x7 = tdata2 readback
            csrrs(8, TCONTROL, 0), // x8 = tcontrol (mte)
            csrrw(0, SCONTEXT, 1),
            csrrs(9, SCONTEXT, 0), // x9 = scontext = 0
            EBREAK,
        ],
    );
    let mut hart = Hart::new(0, 0);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(Exit::Ebreak));
    assert_eq!(hart.regs[5], 0, "tselect hard-wired to slot 0");
    assert_eq!(hart.regs[6], 0, "tdata1 type 0 = no trigger");
    assert_eq!(hart.regs[7], 0x123, "tdata2 stores");
    assert_eq!(hart.regs[8], 0x8, "tcontrol.mte stores");
    assert_eq!(hart.regs[9], 0, "scontext WARL zero");
}

#[test]
fn pmp_rejects_the_high_word_of_an_aligned_doubleword_access() {
    let mut bus = RamBus::new();
    bus.load(0, &[ld(3, 1, 0)]);
    let mut hart = Hart::new(0, 0);
    hart.priv_mode = Priv::S;
    hart.regs[1] = 0x1000;
    // Higher-priority NA4 with no permissions covers the second word.
    // Lower-priority TOR includes code and the first word.
    hart.csr.pmpaddr[0] = 0x1004 >> 2;
    hart.csr.pmpaddr[1] = 0;
    hart.csr.pmpaddr[2] = 0x2000 >> 2;
    hart.csr.pmpcfg[0] = 0x0f_00_10;
    let result = hart.run(&mut bus, 1);
    assert_eq!(result.exit, Some(Exit::Trap(5)));
    assert_eq!(result.steps, 1);
    assert_eq!(hart.csr.mtval, 0x1000);
    assert_eq!(hart.regs[3], 0);
}

#[test]
fn cached_machine_code_is_rechecked_after_a_host_privilege_change() {
    let mut bus = RamBus::new();
    bus.load(0, &[0x0000_006f]); // jal x0, 0
    let mut hart = Hart::new(0, 0);
    assert_eq!(hart.run(&mut bus, 3).exit, None);
    hart.priv_mode = Priv::U;
    // U mode has no matching PMP region. The M-mode cache entry
    // must never grant U-mode access to this instruction.
    assert_eq!(hart.run(&mut bus, 1).exit, Some(Exit::Trap(1)));
    assert_eq!(hart.csr.mepc, 0);
}
