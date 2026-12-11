//! Guest-triggerable panic fuzz: a malicious or buggy guest must
//! never crash the host. Random code (byte soup and biased-valid
//! instruction streams), random CSR/privilege/interrupt state, and
//! a bus that faults randomly must only ever trap, fault, or
//! exhaust the run budget. The assertion is simply that the test
//! process survives; it runs under `cargo test` (debug profile,
//! arithmetic overflow checks on) so wrapping bugs panic loudly.

use brisk::{Bus, BusError, Config, Hart, Priv};

/// xorshift64* PRNG; deterministic per seed, no dependencies.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }
    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
    fn chance(&mut self, pct: u64) -> bool {
        self.below(100) < pct
    }
}

const RAM_SIZE: usize = 64 * 1024;

/// RAM at base 0 with an optional fast-path hook and random bus
/// errors. Out-of-range accesses fault like real hardware.
struct FuzzBus {
    mem: Vec<u8>,
    fast: bool,
    err_pct: u64,
    rng: Rng,
}

impl FuzzBus {
    fn maybe_err(&mut self) -> Result<(), BusError> {
        if self.err_pct != 0 && self.rng.chance(self.err_pct) {
            Err(BusError::AccessFault)
        } else {
            Ok(())
        }
    }
}

impl Bus for FuzzBus {
    fn read(&mut self, addr: u64, size: u8) -> Result<u64, BusError> {
        self.maybe_err()?;
        let off = usize::try_from(addr).map_err(|_| BusError::AccessFault)?;
        let end = off
            .checked_add(size as usize)
            .ok_or(BusError::AccessFault)?;
        let bytes = self.mem.get(off..end).ok_or(BusError::AccessFault)?;
        let mut buf = [0u8; 8];
        buf[..size as usize].copy_from_slice(bytes);
        Ok(u64::from_le_bytes(buf))
    }
    fn write(&mut self, addr: u64, size: u8, value: u64) -> Result<(), BusError> {
        self.maybe_err()?;
        let off = usize::try_from(addr).map_err(|_| BusError::AccessFault)?;
        let end = off
            .checked_add(size as usize)
            .ok_or(BusError::AccessFault)?;
        let bytes = self.mem.get_mut(off..end).ok_or(BusError::AccessFault)?;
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

/// A bus where every address is readable/writable code/data, so the
/// guest can execute at the very top of the address space (fetch
/// halfword at pc+2 wrapping, misaligned accesses crossing
/// u64::MAX, trap vectors near the top, and so on).
struct EverywhereBus {
    rng: Rng,
    word: u32,
}

impl Bus for EverywhereBus {
    fn read(&mut self, addr: u64, _size: u8) -> Result<u64, BusError> {
        // Deterministic per-address pattern, plus occasional faults.
        if self.rng.chance(2) {
            return Err(BusError::AccessFault);
        }
        let v =
            addr.wrapping_mul(0x9e37_79b9_7f4a_7c15) ^ (self.word as u64) << 32 | self.word as u64;
        Ok(v)
    }
    fn write(&mut self, _addr: u64, _size: u8, _value: u64) -> Result<(), BusError> {
        Ok(())
    }
    fn ram(&mut self) -> Option<(&mut [u8], u64)> {
        None
    }
}

fn configs() -> [Config; 8] {
    let mut no_su = Config::rv64gc();
    no_su.s = false;
    no_su.u = false;
    let mut no_fp = Config::rv32gc();
    no_fp.f = false; // also disables D
    let mut no_c = Config::rv64gc();
    no_c.c = false;
    let mut bare32_su = Config::rv32i();
    bare32_su.s = true;
    bare32_su.u = true;
    [
        Config::rv64gc(),
        Config::rv32gc(),
        Config::rv64i(),
        Config::rv32i(),
        no_su,
        no_fp,
        no_c,
        bare32_su,
    ]
}

/// Randomize hart state the way a hostile guest could have left it:
/// registers, FP registers, CSRs (including satp/PMP/delegation),
/// privilege mode, and pending interrupts.
fn scramble(hart: &mut Hart, rng: &mut Rng) {
    for r in hart.regs.iter_mut() {
        *r = rng.next();
    }
    for r in hart.fregs.iter_mut() {
        *r = rng.next();
    }
    let csr = &mut hart.csr;
    csr.mstatus = rng.next();
    csr.mie = rng.next();
    csr.mip_sw = rng.next();
    csr.mtvec = rng.next() & !0x2;
    csr.stvec = rng.next() & !0x2;
    csr.medeleg = rng.next();
    csr.mideleg = rng.next();
    csr.mcounteren = rng.next();
    csr.scounteren = rng.next();
    csr.mcountinhibit = rng.next();
    csr.mepc = rng.next();
    csr.sepc = rng.next();
    csr.mscratch = rng.next();
    csr.sscratch = rng.next();
    // satp: half the time a plausible Sv39/Sv32 value pointing into
    // the fuzz RAM, half fully random.
    csr.satp = if rng.chance(50) {
        let ppn = rng.below((RAM_SIZE / 4096) as u64);
        if hart.config.is_rv32() {
            (1u64 << 31) | (rng.below(512) << 22) | ppn
        } else {
            (8u64 << 60) | (rng.below(65536) << 44) | ppn
        }
    } else {
        rng.next()
    };
    for cfg in csr.pmpcfg.iter_mut() {
        *cfg = rng.next();
    }
    for addr in csr.pmpaddr.iter_mut() {
        *addr = rng.next();
    }
    csr.fflags = rng.next() as u32;
    // frm is WARL-filtered on CSR writes; a guest cannot set it
    // outside 0..=4, so keep it in range here.
    csr.frm = rng.below(5) as u32;
    hart.priv_mode = match rng.below(3) {
        0 => Priv::U,
        1 => Priv::S,
        _ => Priv::M,
    };
    hart.reservation = if rng.chance(30) {
        Some(rng.next())
    } else {
        None
    };
    hart.set_interrupt(rng.next());
    hart.set_time(rng.next());
}

/// One biased-valid instruction word: a real opcode with random
/// fields, so execution goes deep instead of trapping immediately.
/// Includes CSR writes to random CSRs (satp/PMP/mstatus included),
/// system instructions, atomics, and FP.
fn biased_inst(rng: &mut Rng) -> u32 {
    const OPCODES: [u32; 20] = [
        0x37, 0x17, 0x6f, 0x67, 0x63, 0x03, 0x23, 0x13, 0x1b, 0x33, 0x3b, 0x07, 0x27, 0x43, 0x47,
        0x4b, 0x4f, 0x53, 0x0f, 0x2f,
    ];
    if rng.chance(12) {
        // SYSTEM: ecall/ebreak/mret/sret/wfi/sfence.vma or a CSR op
        // against a random CSR address.
        if rng.chance(40) {
            let imm12 = [0x000u32, 0x001, 0x102, 0x302, 0x105][rng.below(5) as usize];
            return (imm12 << 20) | 0x73;
        }
        let csr = rng.below(4096) as u32;
        let funct3 = [1u32, 2, 3, 5, 6, 7][rng.below(6) as usize];
        return (csr << 20)
            | ((rng.below(32) as u32) << 15)
            | (funct3 << 12)
            | ((rng.below(32) as u32) << 7)
            | 0x73;
    }
    let opcode = OPCODES[rng.below(OPCODES.len() as u64) as usize];
    ((rng.next() as u32) & !0x7f) | opcode
}

/// Iteration scale for manual audit runs:
/// `BRISK_FUZZ_SCALE=20 cargo test --test fuzz`.
fn scale() -> u64 {
    std::env::var("BRISK_FUZZ_SCALE")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(1)
}

#[test]
fn fuzz_random_guest_state_never_panics() {
    let configs = configs();
    let mut total_steps: u64 = 0;
    for iter in 0..600 * scale() {
        let mut rng = Rng(0x9e37_79b9_7f4a_7c15 ^ iter.wrapping_mul(0x2545_f491_4f6c_dd1d) | 1);
        let config = configs[(iter as usize) % configs.len()];
        let mut bus = FuzzBus {
            mem: vec![0u8; RAM_SIZE],
            fast: rng.chance(50),
            err_pct: [0, 1, 10][rng.below(3) as usize],
            rng: Rng(rng.next() | 1),
        };
        // Fill RAM with byte soup or biased-valid instructions.
        if rng.chance(50) {
            for byte in bus.mem.iter_mut() {
                *byte = rng.next() as u8;
            }
        } else {
            for chunk in bus.mem.chunks_exact_mut(4) {
                chunk.copy_from_slice(&biased_inst(&mut rng).to_le_bytes());
            }
        }
        // Sometimes plant plausible page tables so MMU walks go deep:
        // identity-map the fuzz RAM with leaf PTEs at the root.
        if rng.chance(40) {
            let leaf = |ppn: u64| (ppn << 10) | 0xdf; // V|R|W|X|U|A|D
            if config.is_rv32() {
                for i in 0..16u64 {
                    let pte = leaf(i) as u32;
                    bus.mem[(i as usize) * 4..(i as usize) * 4 + 4]
                        .copy_from_slice(&pte.to_le_bytes());
                }
            } else {
                for i in 0..16u64 {
                    let pte = leaf(i);
                    bus.mem[(i as usize) * 8..(i as usize) * 8 + 8]
                        .copy_from_slice(&pte.to_le_bytes());
                }
            }
        }
        let pc = (rng.below(RAM_SIZE as u64) & !1) as u64;
        let mut hart = Hart::with_config(iter, pc, config);
        scramble(&mut hart, &mut rng);
        // Several runs with fresh interrupts between them, like a
        // host ticking the machine.
        for _ in 0..4 {
            hart.set_interrupt(rng.next());
            if rng.chance(20) {
                hart.priv_mode = match rng.below(3) {
                    0 => Priv::U,
                    1 => Priv::S,
                    _ => Priv::M,
                };
            }
            let budget = 1 + rng.below(4000);
            let result = hart.run(&mut bus, budget);
            assert!(result.steps <= budget, "budget exceeded");
            total_steps += result.steps;
            if hart.halted {
                break;
            }
        }
    }
    assert!(
        total_steps > 100_000,
        "fuzz executed too little: {total_steps}"
    );
}

#[test]
fn fuzz_top_of_address_space_never_panics() {
    // Execute at/near u64::MAX (and 0xffffffff on RV32) where pc+2,
    // misaligned decomposition, link-address and trap-vector
    // arithmetic wrap. The bus answers everywhere.
    let configs = configs();
    for iter in 0..300 * scale() {
        let mut rng = Rng(0x1234_5678_9abc_def0 ^ iter.wrapping_mul(0x9e37_79b9) | 1);
        let config = configs[(iter as usize) % configs.len()];
        let top: u64 = if config.is_rv32() {
            0xffff_ffff
        } else {
            u64::MAX
        };
        let pc = top - rng.below(64) & !1;
        let mut hart = Hart::with_config(0, pc, config);
        scramble(&mut hart, &mut rng);
        // Keep trap vectors near the top too, vectored included.
        hart.csr.mtvec = (top - rng.below(64)) | (rng.next() & 1);
        hart.csr.stvec = (top - rng.below(64)) | (rng.next() & 1);
        // Registers near the top so load/store addresses wrap.
        for r in hart.regs.iter_mut() {
            *r = top - rng.below(64);
        }
        let mut bus = EverywhereBus {
            rng: Rng(rng.next() | 1),
            word: biased_inst(&mut rng),
        };
        for _ in 0..3 {
            hart.set_interrupt(rng.next());
            let budget = 1 + rng.below(2000);
            let result = hart.run(&mut bus, budget);
            assert!(result.steps <= budget, "budget exceeded");
            if hart.halted {
                break;
            }
        }
    }
}

#[test]
fn fuzz_ram_hook_edge_addresses_never_panic() {
    // The RAM fast path with guest addresses near u64::MAX against a
    // small slice at base 0: offset+size must not overflow.
    struct SmallRam {
        mem: [u8; 64],
    }
    impl Bus for SmallRam {
        fn read(&mut self, _addr: u64, _size: u8) -> Result<u64, BusError> {
            Err(BusError::AccessFault)
        }
        fn write(&mut self, _addr: u64, _size: u8, _value: u64) -> Result<(), BusError> {
            Err(BusError::AccessFault)
        }
        fn ram(&mut self) -> Option<(&mut [u8], u64)> {
            Some((&mut self.mem, 0))
        }
    }
    // ld x1, 0(x2) with x2 near the top; sd x1, 0(x2); jalr x0, 0(x2).
    let program: [u32; 3] = [0x0001_3083, 0x0011_3023, 0x0001_0067];
    let mut bus = SmallRam { mem: [0; 64] };
    for (i, w) in program.iter().enumerate() {
        bus.mem[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
    }
    for addr in [u64::MAX, u64::MAX - 1, u64::MAX - 7, u64::MAX - 63] {
        let mut hart = Hart::new(0, 0);
        hart.regs[2] = addr;
        let result = hart.run(&mut bus, 16);
        assert!(result.steps <= 16);
    }
}
