//! The hart (hardware thread) and its run loop with block cache.

mod cached;
mod exec;
mod exec_fp;
mod mmu;

use cached::CachedInst;
pub(crate) use mmu::{Access, Fault};
use mmu::{TLB_ENTRIES, TlbEntry};

use std::collections::HashSet;

use crate::bus::Bus;
use crate::config::Config;
use crate::csr::{self, Csrs};
use crate::decode::{BranchOp, Decoded, Inst, decode_with};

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
const INLINE_INSTS: usize = 4;
type BlockCache = [Option<Box<Block>>; CACHE_SLOTS];

enum BlockBody {
    Inline {
        len: u8,
        insts: [CachedInst; INLINE_INSTS],
    },
    Heap(Box<[CachedInst]>),
}

impl BlockBody {
    fn as_slice(&self) -> &[CachedInst] {
        match self {
            Self::Inline { len, insts } => &insts[..*len as usize],
            Self::Heap(insts) => insts,
        }
    }
}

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
    body: BlockBody,
    integer_loop: bool,
    trace_candidate: bool,
    integer_mem: bool,
    poll_after: bool,
    other: Vec<Decoded>,
    tail_pc: u64,
    tail: BlockTail,
    /// PC immediately after the last instruction, already wrapped to XLEN.
    end_pc: u64,
}

/// Control transfers end a block. In particular, a direct jump's target
/// and link address are known at decode time.
enum BlockTail {
    Fallthrough,
    Direct {
        rd: u8,
        target: u64,
    },
    Indirect {
        rd: u8,
        rs1: u8,
        imm: i64,
    },
    Branch {
        op: BranchOp,
        rs1: u8,
        rs2: u8,
        target: u64,
    },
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
    /// Budget steps and retirements already accounted for in this run.
    pub(crate) cycle_credit: u64,
    pub(crate) retired_credit: u64,
    /// Borrowed separately from the hart state during execution.
    cache: Option<Box<BlockCache>>,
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
            cache: Some(Self::empty_cache()),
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

    fn empty_cache() -> Box<BlockCache> {
        let entries: Box<[_]> = (0..CACHE_SLOTS).map(|_| None).collect();
        entries
            .try_into()
            .unwrap_or_else(|_| unreachable!("fixed cache length"))
    }

    fn slot(pc: u64) -> usize {
        let halfword = pc >> 1;
        ((halfword ^ (halfword >> CACHE_SLOTS.ilog2())) as usize) & (CACHE_SLOTS - 1)
    }

    /// Execute up to `budget` instructions. Stops early on `wfi` with no
    /// wakeable interrupt, on `ecall`/`ebreak` with `mtvec == 0`, or on
    /// a trap with `mtvec == 0` (which also halts the hart).
    pub fn run(&mut self, bus: &mut impl Bus, budget: u64) -> RunResult {
        if self.halted || budget == 0 {
            return RunResult {
                steps: 0,
                exit: None,
            };
        }
        self.cycle_credit = 0;
        self.retired_credit = 0;
        // Move the table once so execution can borrow blocks without taking
        // them out of their slots. Invalidation only changes the generation.
        // An unwinding host Bus drops this table. A subsequent run can
        // safely start with a new table and fresh code-page tracking.
        let mut cache = self.cache.take().unwrap_or_else(|| {
            self.invalidate_cache();
            Self::empty_cache()
        });
        let result = if self.is32 {
            self.run_cached::<true, _>(bus, budget, &mut cache)
        } else {
            self.run_cached::<false, _>(bus, budget, &mut cache)
        };
        self.cache = Some(cache);
        result
    }

    fn run_cached<const RV32: bool, B: Bus>(
        &mut self,
        bus: &mut B,
        budget: u64,
        cache: &mut BlockCache,
    ) -> RunResult {
        let mask = if RV32 { u32::MAX as u64 } else { u64::MAX };
        let mut done = 0;
        let mut traps = 0;
        let mut poll_interrupts = true;
        let mut next_trace_probe = 0;
        'blocks: while done < budget {
            if poll_interrupts {
                let pending = self.csr.mie & self.csr.mip();
                if self.wfi || pending != 0 {
                    if pending == 0 {
                        return self.finish(done, done - traps, Some(Exit::Wfi));
                    }
                    self.wfi = false;
                    if self.take_interrupt(pending) {
                        continue;
                    }
                }
            }
            // Fetch a decoded block (from cache or by decoding).
            let block_pc = self.pc;
            let slot = Self::slot(block_pc);
            let entry = &mut cache[slot];
            if !matches!(entry, Some(b) if b.tag == block_pc
                && b.priv_mode == self.priv_mode
                && b.satp == self.csr.satp
                && b.generation == self.cache_gen)
            {
                if block_pc & self.inst_alignment_mask() != 0 {
                    done += 1;
                    traps += 1;
                    if let Some(exit) = self.enter_trap(0, block_pc, block_pc) {
                        return self.finish(done, done - traps, Some(exit));
                    }
                    poll_interrupts = true;
                    continue;
                }
                match self.decode_block(bus, block_pc) {
                    Ok(block) => match entry {
                        Some(existing) => **existing = block,
                        None => *entry = Some(Box::new(block)),
                    },
                    Err((cause, tval)) => {
                        // Count the faulting fetch like an execution-time trap.
                        done += 1;
                        traps += 1;
                        if let Some(exit) = self.enter_trap(cause, tval, block_pc) {
                            return self.finish(done, done - traps, Some(exit));
                        }
                        poll_interrupts = true;
                        continue;
                    }
                }
            }
            let block = cache[slot].as_deref().expect("block present");
            let generation = self.cache_gen;
            poll_interrupts = block.poll_after;
            let has_tail = !matches!(block.tail, BlockTail::Fallthrough);
            let body = block.body.as_slice();
            let block_steps = body.len() as u64 + u64::from(has_tail);
            if block.integer_loop
                && let BlockTail::Direct { rd, .. } = block.tail
            {
                // Nothing in this loop can touch the bus, CSRs or cache, or
                // change interrupt eligibility. Run only whole iterations.
                let iterations = (budget - done) / block_steps;
                self.repeat_integer_block::<RV32>(body, block_pc, rd, block.end_pc, iterations);
                done += iterations * block_steps;
                if done == budget {
                    break;
                }
            }
            // Probe at a bounded rate. A trace can only use cached
            // direct successors with the same fetch context.
            if block.trace_candidate && done >= next_trace_probe && budget - done >= 512 {
                next_trace_probe = done.saturating_add(256);
                if let Some((trace, steps)) = self.find_integer_trace(cache, block_pc) {
                    let iterations = (budget - done) / steps;
                    self.repeat_integer_trace::<RV32>(&trace, iterations);
                    done += iterations * steps;
                    if done == budget {
                        break;
                    }
                }
            }
            // CSR writes and privilege returns end the block. No
            // instruction can change this permission during its body.
            let fast_data = block.integer_mem && self.fast_phys(Access::Load);
            loop {
                let remaining = budget - done;
                let limit = (body.len() as u64).min(remaining) as usize;
                for (index, inst) in body[..limit].iter().enumerate() {
                    let steps_before = done + index as u64;
                    match self.exec_cached(
                        bus,
                        inst,
                        &block.other,
                        block_pc,
                        fast_data,
                        mask,
                        steps_before,
                        steps_before - traps,
                    ) {
                        Flow::Next => {
                            if self.cache_gen != generation {
                                done = steps_before + 1;
                                self.pc = body
                                    .get(index + 1)
                                    .map_or(block.tail_pc, |next| next.pc(block_pc, mask));
                                poll_interrupts = true;
                                continue 'blocks;
                            }
                        }
                        Flow::Jump(target) => {
                            // Privileged returns still use the single-instruction executor.
                            self.pc = target & mask;
                            done += index as u64 + 1;
                            poll_interrupts = true;
                            continue 'blocks;
                        }
                        Flow::Wfi => {
                            self.pc = inst.pc(block_pc, mask).wrapping_add(4) & mask;
                            done += index as u64 + 1;
                            if self.csr.mie & self.csr.mip() == 0 {
                                self.wfi = true;
                                return self.finish(done, done - traps, Some(Exit::Wfi));
                            }
                            poll_interrupts = true;
                            continue 'blocks;
                        }
                        Flow::Trap { cause, tval } => {
                            let pc = inst.pc(block_pc, mask);
                            self.pc = pc;
                            done += index as u64 + 1;
                            traps += 1;
                            if let Some(exit) = self.enter_trap(cause, tval, pc) {
                                return self.finish(done, done - traps, Some(exit));
                            }
                            poll_interrupts = true;
                            continue 'blocks;
                        }
                    }
                }
                if remaining < block_steps {
                    self.pc = body
                        .get(limit)
                        .map_or(block.tail_pc, |inst| inst.pc(block_pc, mask));
                    return self.finish(budget, budget - traps, None);
                }
                done += block_steps;
                let next = match block.tail {
                    BlockTail::Fallthrough => block.end_pc,
                    BlockTail::Direct { rd, target } => {
                        self.set_reg(rd, block.end_pc);
                        target
                    }
                    BlockTail::Indirect { rd, rs1, imm } => {
                        let target = (self.regs[rs1 as usize].wrapping_add(imm as u64) & !1) & mask;
                        if target & self.inst_alignment_mask() != 0 {
                            self.pc = block.tail_pc;
                            traps += 1;
                            if let Some(exit) = self.enter_trap(0, target, block.tail_pc) {
                                return self.finish(done, done - traps, Some(exit));
                            }
                            poll_interrupts = true;
                            continue 'blocks;
                        }
                        self.set_reg(rd, block.end_pc);
                        target
                    }
                    BlockTail::Branch {
                        op,
                        rs1,
                        rs2,
                        target,
                    } => {
                        if self.branch_taken(op, rs1, rs2) {
                            target
                        } else {
                            block.end_pc
                        }
                    }
                };
                if next != block_pc || !has_tail || self.cache_gen != generation || done == budget {
                    self.pc = next;
                    break;
                }
                // A branch/jump block cannot change interrupt eligibility.
                // Stores can still invalidate its decoded bytes.
            }
        }
        self.finish(done, done - traps, None)
    }

    /// Find a small closed cycle whose cached instructions can only write
    /// integer registers. Static edges do not need a separate dispatch once
    /// their links and original instruction counts are represented.
    #[cold]
    fn find_integer_trace(
        &self,
        cache: &BlockCache,
        start: u64,
    ) -> Option<(Vec<(CachedInst, u64)>, u64)> {
        const MAX_BLOCKS: usize = 32;
        const MAX_STEPS: u64 = 128;
        let mut blocks = [None; MAX_BLOCKS];
        let mut steps = 0;
        let mut pc = start;
        for slot in &mut blocks {
            let block = cache[Self::slot(pc)].as_deref()?;
            if !block.trace_candidate
                || block.tag != pc
                || block.generation != self.cache_gen
                || block.satp != self.csr.satp
                || block.priv_mode != self.priv_mode
            {
                return None;
            }
            let BlockTail::Direct { rd, target } = block.tail else {
                return None;
            };
            let insts = block.body.as_slice();
            steps += insts.len() as u64 + 1;
            if steps > MAX_STEPS {
                return None;
            }
            *slot = Some((insts, pc, rd, block.end_pc));
            if target == start {
                let mut trace = Vec::with_capacity(steps as usize);
                for (insts, pc, rd, end_pc) in blocks.into_iter().flatten() {
                    trace.extend(insts.iter().copied().map(|inst| (inst, pc)));
                    if rd != 0 {
                        trace.push((CachedInst::link(rd), end_pc));
                    }
                }
                return (!trace.is_empty()).then_some((trace, steps));
            }
            pc = target;
        }
        None
    }

    #[cold]
    fn take_interrupt(&mut self, pending: u64) -> bool {
        // Delegation selects the target. Interrupts are always enabled below
        // that target's mode, and use its global enable bit in that mode.
        let mideleg = if self.config.s { self.csr.mideleg } else { 0 };
        let m_eligible = if self.priv_mode < Priv::M || self.csr.mstatus & csr::MSTATUS_MIE != 0 {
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
        let eligible = if m_eligible != 0 {
            m_eligible
        } else {
            s_eligible
        };
        if eligible != 0 {
            self.enter_trap(interrupt_cause(eligible), 0, self.pc);
            return true;
        }
        false
    }

    fn finish(&mut self, done: u64, retired: u64, exit: Option<Exit>) -> RunResult {
        self.steps_total = self.steps_total.wrapping_add(done);
        self.account_counters(done, retired);
        RunResult { steps: done, exit }
    }

    fn account_counters(&mut self, done: u64, retired: u64) {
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
        self.cycle_credit = done;
        self.retired_credit = retired;
    }

    fn inst_alignment_mask(&self) -> u64 {
        if self.config.c { 1 } else { 3 }
    }

    /// Decode a basic block starting at `pc`. On fetch fault / illegal
    /// instruction at the first instruction, returns the trap to raise;
    /// later faults simply end the block so they trap precisely when
    /// reached.
    #[cold]
    fn decode_block(&mut self, bus: &mut impl Bus, pc: u64) -> Result<Block, (u64, u64)> {
        let mut insts = [CachedInst::EMPTY; BLOCK_MAX];
        let mut len = 0;
        let mut other = Vec::new();
        // At most 32 four-byte instructions span at most two virtual
        // pages. Each page keeps its translation throughout the fetch.
        let mut first_page = None;
        let mut last_page = 0;
        let mut record = |pa: u64| {
            let page = pa >> 12;
            first_page.get_or_insert(page);
            last_page = page;
        };
        let mut cur = pc;
        let mut tail = BlockTail::Fallthrough;
        let mut tail_pc = pc;
        let mut poll_after = false;
        let fast_fetch = self.fast_phys(Access::Fetch);
        loop {
            let (lo, pa) = match self.fetch_half(bus, cur, fast_fetch) {
                Ok((v, pa)) => (v as u16, pa),
                Err(f) => {
                    if len == 0 {
                        return Err((f.cause, f.tval));
                    }
                    break;
                }
            };
            record(pa);
            let hi = if lo & 0x3 == 0x3 {
                match self.fetch_half(bus, cur.wrapping_add(2), fast_fetch) {
                    Ok((v, pa)) => {
                        record(pa);
                        v as u16
                    }
                    Err(f) => {
                        if len == 0 {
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
                    let inst_pc = cur;
                    cur = cur.wrapping_add(dec.len as u64) & self.xlen_mask;
                    let target = |off: i64| inst_pc.wrapping_add(off as u64) & self.xlen_mask;
                    tail = match dec.inst {
                        Inst::Jal { rd, off } if target(off) & self.inst_alignment_mask() == 0 => {
                            BlockTail::Direct {
                                rd,
                                target: target(off),
                            }
                        }
                        Inst::Jalr { rd, rs1, imm } => BlockTail::Indirect { rd, rs1, imm },
                        Inst::Branch { op, rs1, rs2, off }
                            if target(off) & self.inst_alignment_mask() == 0 =>
                        {
                            BlockTail::Branch {
                                op,
                                rs1,
                                rs2,
                                target: target(off),
                            }
                        }
                        _ => {
                            let offset = inst_pc.wrapping_sub(pc) as u8;
                            insts[len] = CachedInst::lower(dec, offset, self.is32, &mut other);
                            len += 1;
                            if dec.inst.ends_block() || len == BLOCK_MAX {
                                poll_after = matches!(dec.inst, Inst::Csr { .. });
                                break;
                            }
                            continue;
                        }
                    };
                    tail_pc = inst_pc;
                    break;
                }
                None => {
                    if len == 0 {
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
        // Bound tracking for a guest executing from ever-new pages.
        if self.code_pages.len() > 16_384 {
            self.invalidate_cache();
        }
        let first_page = first_page.expect("successful block has a fetched page");
        self.record_code_page(first_page);
        if last_page != first_page {
            self.record_code_page(last_page);
        }
        let integer_only = insts[..len].iter().all(CachedInst::is_integer);
        let integer_loop = integer_only
            && len != 0
            && matches!(tail, BlockTail::Direct { target, .. } if target == pc);
        let trace_candidate =
            integer_only && matches!(tail, BlockTail::Direct { target, .. } if target != pc);
        let integer_mem = insts[..len].iter().any(CachedInst::is_memory);
        let body = if len <= INLINE_INSTS {
            BlockBody::Inline {
                len: len as u8,
                insts: insts[..INLINE_INSTS].try_into().unwrap(),
            }
        } else {
            BlockBody::Heap(insts[..len].into())
        };
        Ok(Block {
            tag: pc,
            priv_mode: self.priv_mode,
            satp: self.csr.satp,
            generation: self.cache_gen,
            body,
            integer_loop,
            trace_candidate,
            integer_mem,
            poll_after,
            other,
            tail_pc: if matches!(tail, BlockTail::Fallthrough) {
                cur
            } else {
                tail_pc
            },
            tail,
            end_pc: cur,
        })
    }

    #[inline]
    fn fetch_half(
        &mut self,
        bus: &mut impl Bus,
        addr: u64,
        fast_fetch: bool,
    ) -> Result<(u64, u64), Fault> {
        if fast_fetch {
            let pa = addr & self.xlen_mask;
            self.phys_read(bus, pa, 2)
                .map(|bits| (bits, pa))
                .map_err(|_| Fault::access(Access::Fetch, pa))
        } else {
            self.read_mem_pa(bus, addr, 2, Access::Fetch)
        }
    }

    fn record_code_page(&mut self, page: u64) {
        self.code_pages.insert(page);
        self.code_page_bloom |= code_page_bit(page);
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
        // Aligned unrestricted M-mode accesses can bypass translation.
        // Everything else takes the full translation path.
        if addr & (size as u64 - 1) == 0 && self.fast_phys(access) {
            return self
                .phys_read(bus, addr, size)
                .map_err(|_| Fault::access(access, addr));
        }
        Ok(self.read_mem_pa(bus, addr, size, access)?.0)
    }

    /// Whether an access of kind `access` is an unrestricted
    /// physical access: current privilege M, with MPRV off for data
    /// and every PMP entry disabled.
    #[inline]
    pub(crate) fn fast_phys(&self, access: Access) -> bool {
        self.priv_mode == Priv::M
            && (access == Access::Fetch || self.csr.mstatus & csr::MSTATUS_MPRV == 0)
            && (self.csr.pmpcfg[0] | self.csr.pmpcfg[1]) & 0x1818_1818_1818_1818 == 0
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
