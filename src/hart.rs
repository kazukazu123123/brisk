//! The hart (hardware thread) and its run loop with block cache.

mod exec;
mod exec_fp;
mod mmu;

pub(crate) use mmu::{Access, Fault};
use mmu::{TLB_ENTRIES, TlbEntry};

use std::collections::HashSet;

use crate::bus::Bus;
use crate::config::Config;
use crate::csr::{self, Csrs};
use crate::decode::{Decoded, decode_with};

/// Privilege mode (U=0, S=1, M=3, matching the MPP encoding).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Priv {
    U = 0,
    S = 1,
    M = 3,
}

impl Priv {
    pub(crate) fn from_bits(bits: u64) -> Priv {
        match bits {
            0 => Priv::U,
            1 => Priv::S,
            _ => Priv::M,
        }
    }
}

/// Why [`Hart::run`] stopped before exhausting its budget.
///
/// A trap surfaces here only when its target mode's trap vector is
/// zero (`mtvec == 0` for M-target traps, `stvec == 0` for traps
/// delegated to S): `ecall`/`ebreak` surface as
/// [`Exit::Ecall`]/[`Exit::Ebreak`], which lets a bare-metal host
/// use them as a syscall/halt channel, and other exceptions halt
/// the hart and surface as [`Exit::Trap`] with the cause value.
/// Interrupts never surface: with a zero vector they still enter
/// the handler at address 0.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Exit {
    Ecall,
    Ebreak,
    Wfi,
    Trap(u64),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RunResult {
    /// Instructions executed (never more than the budget).
    pub steps: u64,
    pub exit: Option<Exit>,
}

const CACHE_SLOTS: usize = 8192;
const BLOCK_MAX: usize = 32;

struct Block {
    /// Virtual pc the block was decoded at. The cache tag also
    /// includes the privilege mode and the satp value, so a block
    /// decoded under one privilege/mapping is never executed under
    /// another; `sfence.vma`, `satp` writes and PMP writes flush
    /// the cache outright, covering mapping/permission changes that
    /// keep the same tag.
    tag: u64,
    priv_mode: Priv,
    satp: u64,
    generation: u64,
    insts: Vec<Decoded>,
    /// Physical pages the block's bytes came from, for
    /// self-modifying-code invalidation keyed by physical page.
    phys_pages: Vec<u64>,
}

/// One RISC-V hardware thread.
///
/// Register values are stored in `u64` lanes at both widths: on
/// RV32 every register write is masked to 32 bits (so `regs` always
/// holds zero-extended 32-bit values) and `pc`/effective addresses
/// wrap at 32 bits. Keeping one storage width means the RV64 hot
/// path pays only a single AND with an all-ones mask per register
/// write, and decode selects RV32 legality/encodings up front.
pub struct Hart {
    pub regs: [u64; 32],
    /// Floating-point registers. D values occupy all 64 bits; S
    /// values are NaN-boxed (upper 32 bits all ones). Reading an S
    /// operand whose upper bits are not all ones yields the
    /// canonical NaN, per spec.
    pub fregs: [u64; 32],
    pub pc: u64,
    pub priv_mode: Priv,
    pub csr: Csrs,
    /// Extension configuration this hart was built with.
    pub config: Config,
    /// Register/pc width mask: all ones on RV64, low 32 bits on
    /// RV32. Derived from `config.xlen` at construction; changing
    /// `config.xlen` afterwards does not re-width the hart.
    pub(crate) xlen_mask: u64,
    /// Whether this hart is RV32 (cached from `config.xlen`).
    pub(crate) is32: bool,
    /// LR/SC reservation address, if any.
    pub reservation: Option<u64>,
    pub wfi: bool,
    pub halted: bool,
    /// Total instructions executed since construction/reset.
    pub steps_total: u64,
    /// Instructions already credited to mcycle/minstret by a guest
    /// CSR write during the current run (see exec_csr).
    pub(crate) cycle_credit: u64,
    pub(crate) retired_credit: u64,
    /// Decoded-block cache. Blocks are boxed: the run loop takes
    /// the block out of its slot to execute it (so execution can
    /// mutate the hart/cache) and puts it back afterwards, and
    /// moving a pointer instead of the whole `Block` (tag fields
    /// plus two `Vec`s) is worth roughly 2.5x on short blocks.
    cache: Vec<Option<Box<Block>>>,
    /// Physical pages containing cached blocks.
    code_pages: HashSet<u64>,
    /// One-bit-per-page Bloom filter over `code_pages`, so the
    /// per-store self-modifying-code check usually avoids hashing
    /// into the set. A set bit is only a hint: the set decides.
    code_page_bloom: u64,
    cache_gen: u64,
    tlb: [Option<TlbEntry>; TLB_ENTRIES],
}

/// Internal control flow from executing one instruction.
pub(crate) enum Flow {
    /// Continue at pc + len.
    Next,
    /// Continue at the given pc.
    Jump(u64),
    /// Raise a trap; epc is the faulting instruction's pc.
    Trap { cause: u64, tval: u64 },
    /// `wfi` executed; the run loop decides whether to wait.
    Wfi,
}

impl Hart {
    /// New hart with the default configuration
    /// ([`Config::rv64gc`]).
    pub fn new(hart_id: u64, reset_pc: u64) -> Hart {
        Hart::with_config(hart_id, reset_pc, Config::default())
    }

    /// New hart with an explicit extension configuration.
    pub fn with_config(hart_id: u64, reset_pc: u64, config: Config) -> Hart {
        let config = config.normalized();
        let is32 = config.is_rv32();
        let xlen_mask = if is32 { 0xffff_ffff } else { u64::MAX };
        let mut csr = Csrs::new(hart_id);
        csr.misa = config.misa();
        csr.s_enabled = config.s;
        csr.u_enabled = config.u;
        csr.f_enabled = config.f;
        csr.c_enabled = config.c;
        if !config.f && !config.s {
            csr.mstatus &= !csr::MSTATUS_FS_MASK;
        }
        csr.xlen = config.xlen.bits();
        Hart {
            regs: [0; 32],
            fregs: [0; 32],
            pc: reset_pc & xlen_mask,
            priv_mode: Priv::M,
            csr,
            config,
            xlen_mask,
            is32,
            reservation: None,
            wfi: false,
            halted: false,
            steps_total: 0,
            cycle_credit: 0,
            retired_credit: 0,
            cache: (0..CACHE_SLOTS).map(|_| None).collect(),
            code_pages: HashSet::new(),
            code_page_bloom: 0,
            cache_gen: 0,
            tlb: [None; TLB_ENTRIES],
        }
    }

    pub fn reset(&mut self, reset_pc: u64) {
        let hart_id = self.csr.hart_id;
        let config = self.config;
        *self = Hart::with_config(hart_id, reset_pc, config);
    }

    /// Set host-driven interrupt pending bits, in mip positions
    /// (MEI=bit11, MTI=bit7, MSI=bit3, SEI=bit9, STI=bit5, SSI=bit1).
    /// This replaces the previous external pending mask.
    pub fn set_interrupt(&mut self, mask: u64) {
        self.csr.mip_ext = mask & csr::IRQ_ALL;
        if self.wfi && self.csr.mie & self.csr.mip() != 0 {
            self.wfi = false;
        }
    }

    pub fn is_waiting(&self) -> bool {
        self.wfi
    }

    /// Set the value returned by the `time` CSR.
    pub fn set_time(&mut self, time: u64) {
        self.csr.time = time;
    }

    /// Invalidate the whole decoded-block cache (also done by
    /// fence.i, sfence.vma, satp writes and PMP writes). The host
    /// should call this after poking PMP/satp state directly or
    /// modifying guest code behind the core's back.
    pub fn invalidate_cache(&mut self) {
        self.cache_gen = self.cache_gen.wrapping_add(1);
        self.code_pages.clear();
        self.code_page_bloom = 0;
    }

    fn slot(pc: u64) -> usize {
        ((pc >> 1) as usize) & (CACHE_SLOTS - 1)
    }

    /// Execute up to `budget` instructions. Stops early on `wfi` with no
    /// wakeable interrupt, on `ecall`/`ebreak` with `mtvec == 0`, or on
    /// a trap with `mtvec == 0` (which also halts the hart).
    pub fn run(&mut self, bus: &mut impl Bus, budget: u64) -> RunResult {
        let mut done: u64 = 0;
        // Retired instructions this run: traps (including ecall /
        // ebreak and fetch faults) do not retire and must not count
        // toward minstret, though they consume budget.
        let mut traps: u64 = 0;
        self.cycle_credit = 0;
        self.retired_credit = 0;
        if self.halted {
            return RunResult {
                steps: 0,
                exit: None,
            };
        }
        while done < budget {
            // Interrupt / wfi handling between blocks.
            let pending = self.csr.mie & self.csr.mip();
            if self.wfi {
                if pending != 0 {
                    self.wfi = false;
                } else {
                    return self.finish(done, done - traps, Some(Exit::Wfi));
                }
            }
            if pending != 0 {
                // M-target interrupts (not delegated) are taken when
                // priv < M, or priv == M with MIE set. S-target
                // interrupts (delegated) are taken when priv < S, or
                // priv == S with SIE set; never while in M. The two
                // sets are disjoint; priority decides across them.
                let mideleg = if self.config.s { self.csr.mideleg } else { 0 };
                let m_eligible =
                    if self.priv_mode < Priv::M || self.csr.mstatus & csr::MSTATUS_MIE != 0 {
                        pending & !mideleg
                    } else {
                        0
                    };
                let s_eligible = if self.priv_mode < Priv::S
                    || (self.priv_mode == Priv::S && self.csr.mstatus & csr::MSTATUS_SIE != 0)
                {
                    pending & mideleg
                } else {
                    0
                };
                let eligible = m_eligible | s_eligible;
                if eligible != 0 {
                    let cause = interrupt_cause(eligible);
                    if let Some(exit) = self.enter_trap(cause, 0, self.pc) {
                        return self.finish(done, done - traps, Some(exit));
                    }
                    continue;
                }
            }
            if self.pc & 1 != 0 {
                done += 1;
                if let Some(exit) = self.enter_trap(0, self.pc, self.pc) {
                    return self.finish(done, done - traps, Some(exit));
                }
                continue;
            }

            // Fetch a decoded block (from cache or by decoding).
            let block_pc = self.pc;
            let slot = Self::slot(block_pc);
            let cached = matches!(&self.cache[slot], Some(b) if b.tag == block_pc
                && b.priv_mode == self.priv_mode
                && b.satp == self.csr.satp
                && b.generation == self.cache_gen);
            if !cached {
                match self.decode_block(bus, block_pc) {
                    Ok(block) => {
                        // Bound code_pages growth: a guest executing
                        // from ever-new pages would otherwise grow
                        // host memory without limit across runs.
                        // Flushing is always correct; the block
                        // being inserted simply re-decodes next time.
                        if self.code_pages.len() > 16_384 {
                            self.invalidate_cache();
                        }
                        for page in &block.phys_pages {
                            self.code_pages.insert(*page);
                            self.code_page_bloom |= code_page_bit(*page);
                        }
                        self.cache[slot] = Some(Box::new(block));
                    }
                    Err((cause, tval)) => {
                        // Count the faulting instruction against the
                        // budget, matching execution-time traps, so a
                        // budget of 1 stops at the trap handler entry.
                        done += 1;
                        if let Some(exit) = self.enter_trap(cause, tval, block_pc) {
                            return self.finish(done, done - traps, Some(exit));
                        }
                        continue;
                    }
                }
            }
            // Take the block out so execution can mutate the hart/cache.
            let block = self.cache[slot].take().expect("block present");
            let gen_at_start = self.cache_gen;
            let mut pc = block_pc;
            let mut flow = Flow::Next;
            let mut executed_in_block = 0usize;
            for dec in &block.insts {
                if done >= budget {
                    break;
                }
                flow = self.exec(bus, dec, pc, done, done - traps);
                done += 1;
                if matches!(flow, Flow::Trap { .. }) {
                    traps += 1;
                }
                executed_in_block += 1;
                match flow {
                    Flow::Next => pc = pc.wrapping_add(dec.len as u64) & self.xlen_mask,
                    Flow::Jump(target) => {
                        pc = target & self.xlen_mask;
                        break;
                    }
                    Flow::Trap { .. } | Flow::Wfi => break,
                }
            }
            let _ = executed_in_block;
            self.pc = pc;
            // Put the block back unless execution invalidated the cache
            // (fence.i or a store into a code page).
            if self.cache_gen == gen_at_start && self.cache[slot].is_none() {
                self.cache[slot] = Some(block);
            }
            match flow {
                Flow::Next | Flow::Jump(_) => {}
                Flow::Wfi => {
                    let pending = self.csr.mie & self.csr.mip();
                    if pending == 0 {
                        self.wfi = true;
                        self.pc = pc.wrapping_add(4) & self.xlen_mask; // wfi is always 4 bytes here
                        return self.finish(done, done - traps, Some(Exit::Wfi));
                    }
                    // Wakeable: wfi is a nop; an enabled interrupt (if
                    // MIE set) is taken at the top of the loop.
                    self.pc = pc.wrapping_add(4) & self.xlen_mask;
                }
                Flow::Trap { cause, tval } => {
                    if let Some(exit) = self.enter_trap(cause, tval, pc) {
                        return self.finish(done, done - traps, Some(exit));
                    }
                }
            }
        }
        self.finish(done, done - traps, None)
    }

    fn finish(&mut self, done: u64, retired: u64, exit: Option<Exit>) -> RunResult {
        self.steps_total = self.steps_total.wrapping_add(done);
        if self.csr.mcountinhibit & 0x1 == 0 {
            self.csr.mcycle = self
                .csr
                .mcycle
                .wrapping_add(done.wrapping_sub(self.cycle_credit));
        }
        if self.csr.mcountinhibit & 0x4 == 0 {
            self.csr.minstret = self
                .csr
                .minstret
                .wrapping_add(retired.wrapping_sub(self.retired_credit));
        }
        RunResult { steps: done, exit }
    }

    /// Decode a basic block starting at `pc`. On fetch fault / illegal
    /// instruction at the first instruction, returns the trap to raise;
    /// later faults simply end the block so they trap precisely when
    /// reached.
    #[cold]
    fn decode_block(&mut self, bus: &mut impl Bus, pc: u64) -> Result<Block, (u64, u64)> {
        let mut insts = Vec::with_capacity(16);
        let mut phys_pages: Vec<u64> = Vec::new();
        let mut cur = pc;
        loop {
            let (lo, pa) = match self.read_mem_pa(bus, cur, 2, Access::Fetch) {
                Ok((v, pa)) => (v as u16, pa),
                Err(f) => {
                    if insts.is_empty() {
                        return Err((f.cause, f.tval));
                    }
                    break;
                }
            };
            if !phys_pages.contains(&(pa >> 12)) {
                phys_pages.push(pa >> 12);
            }
            let hi = if lo & 0x3 == 0x3 {
                match self.read_mem_pa(bus, cur.wrapping_add(2), 2, Access::Fetch) {
                    Ok((v, pa)) => {
                        if !phys_pages.contains(&(pa >> 12)) {
                            phys_pages.push(pa >> 12);
                        }
                        v as u16
                    }
                    Err(f) => {
                        if insts.is_empty() {
                            return Err((f.cause, f.tval));
                        }
                        break;
                    }
                }
            } else {
                0
            };
            match decode_with(lo, hi, &self.config) {
                Some(dec) => {
                    let ends = dec.inst.ends_block();
                    cur = cur.wrapping_add(dec.len as u64) & self.xlen_mask;
                    insts.push(dec);
                    if ends || insts.len() >= BLOCK_MAX {
                        break;
                    }
                }
                None => {
                    if insts.is_empty() {
                        let raw = if lo & 0x3 == 0x3 {
                            (hi as u32) << 16 | lo as u32
                        } else {
                            lo as u32
                        };
                        return Err((2, raw as u64)); // illegal instruction
                    }
                    break;
                }
            }
        }
        Ok(Block {
            tag: pc,
            priv_mode: self.priv_mode,
            satp: self.csr.satp,
            generation: self.cache_gen,
            insts,
            phys_pages,
        })
    }

    /// Enter a trap, delegating to S-mode when the config enables S,
    /// the current privilege is S or U, and the medeleg/mideleg bit
    /// for the cause is set. Returns Some(exit) when the run loop
    /// must stop: an exception whose target vector (stvec/mtvec) is
    /// zero surfaces as Exit::Ecall/Ebreak/Trap. Interrupts never
    /// surface; with a zero vector they enter at address 0.
    #[cold]
    fn enter_trap(&mut self, cause: u64, tval: u64, epc: u64) -> Option<Exit> {
        self.wfi = false;
        self.reservation = None;
        // Trap state is XLEN wide: epc/tval wrap at 32 bits on
        // RV32, and the cause interrupt bit sits at bit 31 there
        // (internally causes carry it at bit 63 at both widths).
        let epc = epc & self.xlen_mask;
        let tval = tval & self.xlen_mask;
        let stored_cause = if self.is32 {
            (cause & 0x7fff_ffff) | ((cause >> 63) << 31)
        } else {
            cause
        };
        let is_interrupt = cause >> 63 != 0;
        let delegated = self.config.s
            && self.priv_mode != Priv::M
            && if is_interrupt {
                self.csr.mideleg & (1u64 << (cause & 0x3f)) != 0
            } else {
                cause < 64 && self.csr.medeleg & (1u64 << cause) != 0
            };
        if delegated {
            if self.csr.stvec == 0 && !is_interrupt {
                // Record the trap in the S CSRs for the host, but do
                // not enter a handler (privilege/pc unchanged).
                self.csr.sepc = epc & self.csr.epc_mask();
                self.csr.scause = stored_cause;
                self.csr.stval = tval;
                return Some(self.surface_exit(cause));
            }
            let spp = self.csr.normalize_spp(self.priv_mode == Priv::S);
            let mstatus = &mut self.csr.mstatus;
            let sie = *mstatus & csr::MSTATUS_SIE;
            *mstatus &= !(csr::MSTATUS_SIE | csr::MSTATUS_SPIE | csr::MSTATUS_SPP);
            if sie != 0 {
                *mstatus |= csr::MSTATUS_SPIE;
            }
            if spp {
                *mstatus |= csr::MSTATUS_SPP;
            }
            self.csr.sepc = epc & self.csr.epc_mask();
            self.csr.scause = stored_cause;
            self.csr.stval = tval;
            self.priv_mode = Priv::S;
            self.pc = trap_pc(self.csr.stvec, cause) & self.xlen_mask;
            return None;
        }
        if self.csr.mtvec == 0 && !is_interrupt {
            self.csr.mepc = epc & self.csr.epc_mask();
            self.csr.mcause = stored_cause;
            self.csr.mtval = tval;
            return Some(self.surface_exit(cause));
        }
        let mpp = self.csr.normalize_mpp(self.priv_mode as u64);
        let mstatus = &mut self.csr.mstatus;
        let mie = *mstatus & csr::MSTATUS_MIE;
        *mstatus &= !(csr::MSTATUS_MIE | csr::MSTATUS_MPIE | csr::MSTATUS_MPP_MASK);
        if mie != 0 {
            *mstatus |= csr::MSTATUS_MPIE;
        }
        *mstatus |= mpp << csr::MSTATUS_MPP_SHIFT;
        self.csr.mepc = epc & self.csr.epc_mask();
        self.csr.mcause = stored_cause;
        self.csr.mtval = tval;
        self.priv_mode = Priv::M;
        self.pc = trap_pc(self.csr.mtvec, cause) & self.xlen_mask;
        None
    }

    /// The Exit for an exception whose target vector is zero.
    fn surface_exit(&mut self, cause: u64) -> Exit {
        match cause {
            8 | 9 | 11 => Exit::Ecall,
            3 => Exit::Ebreak,
            _ => {
                self.halted = true;
                Exit::Trap(cause)
            }
        }
    }

    pub(crate) fn set_reg(&mut self, rd: u8, value: u64) {
        if rd != 0 {
            // rd is a 5-bit field from decode, always in range.
            // The mask keeps RV32 registers 32 bits wide (all-ones
            // on RV64, so this is a single AND on the hot path).
            self.regs[rd as usize] = value & self.xlen_mask;
        }
    }

    /// Read `size` bytes (1/2/4/8) at virtual address `addr` for an
    /// access of kind `access`, translating and permission-checking
    /// as needed. Misaligned accesses are decomposed into byte
    /// accesses, each translated separately (so page-crossing
    /// misaligned accesses work), and do not trap for alignment.
    #[inline]
    pub(crate) fn read_mem(
        &mut self,
        bus: &mut impl Bus,
        addr: u64,
        size: u8,
        access: Access,
    ) -> Result<u64, Fault> {
        // Effective addresses are XLEN wide (wrap at 32 bits on RV32).
        let addr = addr & self.xlen_mask;
        // Fast path: aligned, effective privilege M, and no locked
        // PMP entry (unlocked entries never restrict M-mode, and a
        // non-matching access is allowed in M), so the physical
        // address is the virtual address and no check can fail.
        // Everything else takes the full translation path.
        if addr & (size as u64 - 1) == 0 && self.fast_phys(access) {
            return self
                .phys_read(bus, addr, size)
                .map_err(|_| Fault::access(access, addr));
        }
        Ok(self.read_mem_pa(bus, addr, size, access)?.0)
    }

    /// Whether an access of kind `access` is an unrestricted
    /// physical access: current privilege M (fetch), M without MPRV
    /// (data; MPRV with MPP=M also qualifies but takes the slow
    /// path), and no locked PMP entry configured.
    #[inline]
    pub(crate) fn fast_phys(&self, access: Access) -> bool {
        self.priv_mode == Priv::M
            && (access == Access::Fetch || self.csr.mstatus & csr::MSTATUS_MPRV == 0)
            && (self.csr.pmpcfg[0] | self.csr.pmpcfg[1]) & 0x8080_8080_8080_8080 == 0
    }

    /// Like [`Hart::read_mem`], also returning the physical address
    /// of the first byte (fetch uses it for code-page tracking).
    pub(crate) fn read_mem_pa(
        &mut self,
        bus: &mut impl Bus,
        addr: u64,
        size: u8,
        access: Access,
    ) -> Result<(u64, u64), Fault> {
        let addr = addr & self.xlen_mask;
        if addr & (size as u64 - 1) != 0 {
            let mut value = 0u64;
            let mut first_pa = 0;
            for i in 0..size {
                let (byte, pa) = self.read_mem_pa(bus, addr.wrapping_add(i as u64), 1, access)?;
                if i == 0 {
                    first_pa = pa;
                }
                value |= byte << (8 * i);
            }
            return Ok((value, first_pa));
        }
        let eff = if access == Access::Fetch {
            self.priv_mode
        } else {
            self.data_priv()
        };
        let pa = self.translate(bus, addr, size, access, eff)?;
        let value = self
            .phys_read(bus, pa, size)
            .map_err(|_| Fault::access(access, addr))?;
        Ok((value, pa))
    }

    /// Write `size` bytes at virtual address `addr`. Same alignment
    /// and translation policy as [`Hart::read_mem`]; a misaligned
    /// store that faults part-way may have written earlier bytes.
    #[inline]
    pub(crate) fn write_mem(
        &mut self,
        bus: &mut impl Bus,
        addr: u64,
        size: u8,
        value: u64,
        access: Access,
    ) -> Result<(), Fault> {
        let addr = addr & self.xlen_mask;
        // Fast path as in `read_mem`; `phys_write` still performs
        // the reservation and code-page invalidation side effects.
        if addr & (size as u64 - 1) == 0 && self.fast_phys(access) {
            return self
                .phys_write(bus, addr, size, value)
                .map_err(|_| Fault::access(access, addr));
        }
        if addr & (size as u64 - 1) != 0 {
            for i in 0..size {
                self.write_mem(
                    bus,
                    addr.wrapping_add(i as u64),
                    1,
                    value >> (8 * i),
                    access,
                )?;
            }
            return Ok(());
        }
        let eff = self.data_priv();
        let pa = self.translate(bus, addr, size, access, eff)?;
        self.phys_write(bus, pa, size, value)
            .map_err(|_| Fault::access(access, addr))
    }
}

/// Bloom-filter bit for a physical page number.
#[inline]
pub(crate) fn code_page_bit(page: u64) -> u64 {
    1u64 << (page.wrapping_mul(0x9e37_79b9_7f4a_7c15) >> 58)
}

#[inline]
pub(crate) fn ram_read(bus: &mut impl Bus, addr: u64, size: u8) -> Option<u64> {
    let (slice, base) = bus.ram()?;
    let off = addr.checked_sub(base)? as usize;
    let end = off.checked_add(size as usize)?;
    let bytes = slice.get(off..end)?;
    let mut buf = [0u8; 8];
    buf[..size as usize].copy_from_slice(bytes);
    Some(u64::from_le_bytes(buf))
}

#[inline]
pub(crate) fn ram_write(bus: &mut impl Bus, addr: u64, size: u8, value: u64) -> bool {
    let Some((slice, base)) = bus.ram() else {
        return false;
    };
    let Some(off) = addr.checked_sub(base).map(|v| v as usize) else {
        return false;
    };
    let Some(end) = off.checked_add(size as usize) else {
        return false;
    };
    let Some(bytes) = slice.get_mut(off..end) else {
        return false;
    };
    bytes.copy_from_slice(&value.to_le_bytes()[..size as usize]);
    true
}

/// Highest-priority pending interrupt cause (spec order for M-mode:
/// MEI > MSI > MTI > SEI > SSI > STI).
fn interrupt_cause(pending: u64) -> u64 {
    for bit in [11u64, 3, 7, 9, 1, 5] {
        if pending & (1 << bit) != 0 {
            return (1u64 << 63) | bit;
        }
    }
    unreachable!("pending is nonzero")
}

/// Handler pc from a trap vector register (direct or vectored).
fn trap_pc(tvec: u64, cause: u64) -> u64 {
    let base = tvec & !0x3;
    if tvec & 0x1 != 0 && cause >> 63 != 0 {
        base.wrapping_add(4 * (cause & 0x3f))
    } else {
        base
    }
}
