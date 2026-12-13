//! Address translation (Sv39 on RV64, Sv32 on RV32), TLB, and PMP
//! checking.
//!
//! Translation is active when the effective privilege is S or U
//! (for loads/stores under MPRV, the effective privilege is MPP)
//! and `satp.MODE` selects Sv39/Sv32. M-mode accesses, and S/U
//! accesses with `satp` Bare, are physical. Every physical access
//! is then checked against PMP: if no entry matches, M-mode is
//! allowed and S/U is denied (so S/U firmware needs an explicit
//! PMP entry, typically an unlocked all-ones NAPOT RWX entry set
//! up by M-mode).
//!
//! The TLB is a 64-entry direct-mapped cache keyed by (VPN, ASID)
//! storing the leaf PPN, level and flags. Permission checks
//! (privilege, SUM, MXR, U bit) are re-evaluated from the cached
//! flags on every access, and PMP is checked on the final physical
//! address every time, so only the page-table walk is cached. The
//! G bit is ignored: `sfence.vma` and `satp` writes flush the whole
//! TLB (and the decoded-block cache), which is always correct.
//! A/D bits are updated in hardware during the walk; a TLB hit
//! whose cached flags lack A (or D for a store) re-walks.

use crate::bus::{AtomicOp, Bus, BusError, MemOrder};
use crate::csr;
use crate::hart::{Hart, Priv, code_page_bit, ram_read, ram_write};

/// Kind of memory access, for permission and fault-cause purposes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Access {
    Fetch,
    Load,
    Store,
    /// LR: needs R.
    Lr,
    /// SC: needs W.
    Sc,
    /// AMO: needs R+W, faults as store/AMO.
    Amo,
}

impl Access {
    fn page_fault_cause(self) -> u64 {
        match self {
            Access::Fetch => 12,
            Access::Load | Access::Lr => 13,
            Access::Store | Access::Sc | Access::Amo => 15,
        }
    }
    fn access_fault_cause(self) -> u64 {
        match self {
            Access::Fetch => 1,
            Access::Load | Access::Lr => 5,
            Access::Store | Access::Sc | Access::Amo => 7,
        }
    }
    /// Whether the access sets the PTE D bit.
    fn is_store(self) -> bool {
        matches!(self, Access::Store | Access::Sc | Access::Amo)
    }
    /// PMP cfg bits required (R=1, W=2, X=4).
    fn pmp_bits(self) -> u8 {
        match self {
            Access::Fetch => 0x4,
            Access::Load | Access::Lr => 0x1,
            Access::Store | Access::Sc => 0x2,
            Access::Amo => 0x3,
        }
    }
}

/// A translation/permission fault to raise as a trap. `tval` is the
/// faulting virtual address for both page faults and access faults
/// (for access faults the spec allows the faulting address; the VA
/// is used consistently).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Fault {
    pub cause: u64,
    pub tval: u64,
}

impl Fault {
    pub(crate) fn page(access: Access, va: u64) -> Fault {
        Fault {
            cause: access.page_fault_cause(),
            tval: va,
        }
    }
    pub(crate) fn access(access: Access, va: u64) -> Fault {
        Fault {
            cause: access.access_fault_cause(),
            tval: va,
        }
    }
}

// PTE flag bits.
const PTE_V: u64 = 1 << 0;
const PTE_R: u64 = 1 << 1;
const PTE_W: u64 = 1 << 2;
const PTE_X: u64 = 1 << 3;
const PTE_U: u64 = 1 << 4;
const PTE_A: u64 = 1 << 6;
const PTE_D: u64 = 1 << 7;

#[derive(Clone, Copy)]
pub(crate) struct TlbEntry {
    vpn: u64,
    asid: u64,
    ppn: u64,
    /// Page offset width in bits (12 for 4K pages; 21/30 for Sv39
    /// superpages, 22 for an Sv32 megapage).
    shift: u8,
    flags: u64,
}

pub(crate) const TLB_ENTRIES: usize = 64;

impl Hart {
    /// Effective privilege for loads/stores/AMOs: MPP when in M-mode
    /// with MPRV set, else the current privilege. Fetch always uses
    /// the current privilege.
    pub(crate) fn data_priv(&self) -> Priv {
        if self.priv_mode == Priv::M && self.csr.mstatus & csr::MSTATUS_MPRV != 0 {
            self.mpp_priv()
        } else {
            self.priv_mode
        }
    }

    /// The privilege MPP currently selects, with config WARL mapping
    /// (S reads as U when S is disabled, U as S/M when U is).
    pub(crate) fn mpp_priv(&self) -> Priv {
        let bits = (self.csr.mstatus & csr::MSTATUS_MPP_MASK) >> csr::MSTATUS_MPP_SHIFT;
        Priv::from_bits(self.csr.normalize_mpp(bits))
    }

    /// The privilege SPP currently selects.
    pub(crate) fn spp_priv(&self) -> Priv {
        if self
            .csr
            .normalize_spp(self.csr.mstatus & csr::MSTATUS_SPP != 0)
        {
            Priv::S
        } else {
            Priv::U
        }
    }

    pub(crate) fn flush_tlb(&mut self) {
        self.tlb = [None; TLB_ENTRIES];
    }

    /// Translate `va` for an access of `size` bytes at effective
    /// privilege `eff`, checking page permissions (when the MMU is
    /// active) and PMP on the resulting physical address.
    pub(crate) fn translate(
        &mut self,
        bus: &mut impl Bus,
        va: u64,
        size: u8,
        access: Access,
        eff: Priv,
    ) -> Result<u64, Fault> {
        let va = va & self.xlen_mask;
        let mmu_active = if self.is32 {
            self.csr.satp >> 31 != 0 // Sv32
        } else {
            self.csr.satp >> 60 == 8 // Sv39
        };
        if eff == Priv::M || !self.config.s || !mmu_active {
            // Physical access (M-mode, S disabled, or Bare): PMP only. This is
            // the bench fast path: one satp/priv check plus the PMP
            // no-entries check inside pmp_allowed.
            if self.pmp_allowed(va, size, access, eff) {
                return Ok(va);
            }
            return Err(Fault::access(access, va));
        }
        // Sv39: the VA must be canonical (bits 63:39 = bit 38).
        // Sv32 VAs are already 32 bits, so no canonicality check.
        if !self.is32 && ((va << 25) as i64 >> 25) as u64 != va {
            return Err(Fault::page(access, va));
        }
        let asid = if self.is32 {
            (self.csr.satp >> 22) & 0x1ff
        } else {
            (self.csr.satp >> 44) & 0xffff
        };
        let vpn = va >> 12;
        let idx = ((vpn ^ asid) as usize) & (TLB_ENTRIES - 1);
        let pa = match self.tlb[idx] {
            Some(e) if e.vpn == vpn && e.asid == asid => {
                if !self.pte_permits(e.flags, access, eff) {
                    return Err(Fault::page(access, va));
                }
                if e.flags & PTE_A == 0 || (access.is_store() && e.flags & PTE_D == 0) {
                    // Cached flags lack A/D: re-walk to update them.
                    self.walk(bus, va, access, eff, asid, idx)?
                } else {
                    compose_pa(e.ppn, e.shift, va)
                }
            }
            _ => self.walk(bus, va, access, eff, asid, idx)?,
        };
        if self.pmp_allowed(pa, size, access, eff) {
            Ok(pa)
        } else {
            Err(Fault::access(access, va))
        }
    }

    /// Translate a data access (LR/SC/AMO), skipping the full
    /// translation when `fast_phys` says it cannot fail and the
    /// physical address is the virtual address.
    #[inline]
    pub(crate) fn translate_data(
        &mut self,
        bus: &mut impl Bus,
        va: u64,
        size: u8,
        access: Access,
    ) -> Result<u64, Fault> {
        if self.fast_phys(access) {
            Ok(va)
        } else {
            self.translate(bus, va, size, access, self.data_priv())
        }
    }

    /// Whether a leaf PTE's flags permit `access` at `eff`, honouring
    /// SUM (S loads/stores to U pages; never fetch) and MXR (loads
    /// from X pages; never fetch/store).
    fn pte_permits(&self, flags: u64, access: Access, eff: Priv) -> bool {
        let user_page = flags & PTE_U != 0;
        match eff {
            Priv::U => {
                if !user_page {
                    return false;
                }
            }
            Priv::S => {
                if user_page
                    && (access == Access::Fetch || self.csr.mstatus & csr::MSTATUS_SUM == 0)
                {
                    return false;
                }
            }
            Priv::M => return false, // translation never runs for M
        }
        let (r, w, x) = (flags & PTE_R != 0, flags & PTE_W != 0, flags & PTE_X != 0);
        match access {
            Access::Fetch => x,
            Access::Load | Access::Lr => r || (x && self.csr.mstatus & csr::MSTATUS_MXR != 0),
            Access::Store | Access::Sc => w,
            Access::Amo => r && w,
        }
    }

    /// Walk Sv32 or Sv39, updating A/D before publishing a translation.
    fn walk(
        &mut self,
        bus: &mut impl Bus,
        va: u64,
        access: Access,
        eff: Priv,
        asid: u64,
        tlb_idx: usize,
    ) -> Result<u64, Fault> {
        let (levels, vpn_bits, pte_size, ppn_bits) = if self.is32 {
            (2, 10, 4, 22)
        } else {
            (3, 9, 8, 44)
        };
        let vpn_mask = (1u64 << vpn_bits) - 1;
        let ppn_mask = (1u64 << ppn_bits) - 1;
        let mut table_pa = (self.csr.satp & ppn_mask) << 12;
        for level in (0..levels).rev() {
            let shift = 12 + vpn_bits * level;
            let pte_pa = table_pa + ((va >> shift) & vpn_mask) * u64::from(pte_size);
            loop {
                let pte = self
                    .walk_read(bus, pte_pa, pte_size)
                    .map_err(|()| Fault::access(access, va))?;
                if pte >> 54 != 0 || pte & PTE_V == 0 || (pte & PTE_R == 0 && pte & PTE_W != 0) {
                    return Err(Fault::page(access, va));
                }
                let ppn = pte >> 10;
                if pte & (PTE_R | PTE_W | PTE_X) == 0 {
                    if level == 0 || pte & (PTE_D | PTE_A | PTE_U) != 0 {
                        return Err(Fault::page(access, va));
                    }
                    table_pa = ppn << 12;
                    break;
                }
                if ppn & ((1u64 << (shift - 12)) - 1) != 0 || !self.pte_permits(pte, access, eff) {
                    return Err(Fault::page(access, va));
                }
                let want = PTE_A | if access.is_store() { PTE_D } else { 0 };
                if pte & want != want
                    && !self
                        .walk_set_ad(bus, pte_pa, pte_size, pte, pte | want)
                        .map_err(|_| Fault::access(access, va))?
                {
                    // Software or another hart changed this PTE. Check the
                    // replacement at this level before using its permissions or PPN.
                    continue;
                }
                self.tlb[tlb_idx] = Some(TlbEntry {
                    vpn: va >> 12,
                    asid,
                    ppn,
                    shift,
                    flags: pte & 0xff | want,
                });
                return Ok(compose_pa(ppn, shift, va));
            }
        }
        unreachable!("level 0 always returns")
    }

    /// Read a PTE: PMP-checked as an S-mode load.
    fn walk_read(&mut self, bus: &mut impl Bus, pa: u64, size: u8) -> Result<u64, ()> {
        if !self.pmp_allowed(pa, size, Access::Load, Priv::S) {
            return Err(());
        }
        self.phys_read(bus, pa, size).map_err(|_| ())
    }

    fn walk_set_ad(
        &mut self,
        bus: &mut impl Bus,
        pa: u64,
        size: u8,
        expected: u64,
        value: u64,
    ) -> Result<bool, BusError> {
        if !self.pmp_allowed(pa, size, Access::Store, Priv::S) {
            return Err(BusError::AccessFault);
        }
        if let Some(old) = ram_read(bus, pa, size) {
            if old != expected {
                return Ok(false);
            }
            if ram_write(bus, pa, size, value) {
                self.note_phys_write(pa, size);
                return Ok(true);
            }
        }
        let written = bus.compare_exchange(pa, size, expected, value)?;
        if written {
            self.note_phys_write(pa, size);
        }
        Ok(written)
    }

    /// The first entry that overlaps a memory operation must cover
    /// the whole operation before its permission bits can apply.
    #[inline]
    fn pmp_allowed(&self, pa: u64, size: u8, access: Access, priv_mode: Priv) -> bool {
        if (self.csr.pmpcfg[0] | self.csr.pmpcfg[1]) & 0x1818_1818_1818_1818 == 0 {
            return priv_mode == Priv::M;
        }
        let Some(last) = pa.checked_add(u64::from(size) - 1) else {
            return false;
        };
        let addr_mask = (1u64 << if self.is32 { 32 } else { 54 }) - 1;
        for entry in 0..16 {
            let cfg = self.csr.pmp_cfg_byte(entry);
            let encoded = self.csr.pmpaddr[entry] & addr_mask;
            let (start, end) = match (cfg >> 3) & 3 {
                0 => continue,
                1 => {
                    let start = if entry == 0 {
                        0
                    } else {
                        (self.csr.pmpaddr[entry - 1] & addr_mask) << 2
                    };
                    (start, encoded << 2)
                }
                2 => (encoded << 2, (encoded + 1) << 2),
                _ => {
                    let size = 1u64 << (encoded.trailing_ones() + 3);
                    let start = (encoded << 2) & !(size - 1);
                    (start, start + size)
                }
            };
            if start < end && pa < end && start <= last {
                return pa >= start
                    && last < end
                    && ((priv_mode == Priv::M && cfg & 0x80 == 0)
                        || cfg & access.pmp_bits() == access.pmp_bits());
            }
        }
        priv_mode == Priv::M
    }

    /// Read `size` bytes at a physical address (RAM fast path, else
    /// the host bus).
    #[inline]
    pub(crate) fn phys_read(
        &mut self,
        bus: &mut impl Bus,
        pa: u64,
        size: u8,
    ) -> Result<u64, BusError> {
        if let Some(value) = ram_read(bus, pa, size) {
            return Ok(value);
        }
        bus.read(pa, size)
    }

    /// Write `size` bytes at a physical address. Stores into a
    /// physical page holding cached blocks invalidate the block
    /// cache (code_pages is keyed by physical page), and a store
    /// overlapping the LR/SC reservation clears it.
    #[inline]
    pub(crate) fn phys_write(
        &mut self,
        bus: &mut impl Bus,
        pa: u64,
        size: u8,
        value: u64,
    ) -> Result<(), BusError> {
        let result = if ram_write(bus, pa, size, value) {
            Ok(())
        } else {
            bus.write(pa, size, value)
        };
        if result.is_ok() {
            self.note_phys_write(pa, size);
        }
        result
    }

    /// Side effects of a successful physical write by this hart:
    /// clear an overlapping LR/SC reservation and invalidate the
    /// decoded-block cache if the page holds cached code.
    pub(crate) fn note_phys_write(&mut self, pa: u64, size: u8) {
        if let Some(res) = self.reservation
            && pa < res.wrapping_add(8)
            && res < pa.wrapping_add(size as u64)
        {
            self.reservation = None;
        }
        // Bloom pre-filter first: most stores miss it and skip
        // the hash-set lookup entirely.
        let page = pa >> 12;
        if self.code_page_bloom & code_page_bit(page) != 0 && self.code_pages.contains(&page) {
            self.invalidate_cache();
        }
    }

    /// Atomic RMW at a physical address. Inside the exclusive RAM
    /// slice it is done directly on the slice; otherwise the host's
    /// atomic hook is responsible for cross-hart atomicity.
    pub(crate) fn phys_atomic_rmw(
        &mut self,
        bus: &mut impl Bus,
        pa: u64,
        size: u8,
        op: AtomicOp,
        operand: u64,
        order: MemOrder,
    ) -> Result<u64, BusError> {
        let result = match ram_atomic_rmw(bus, pa, size, op, operand) {
            Some(old) => Ok(old),
            None => bus.atomic_rmw(pa, size, op, operand, order),
        };
        if result.is_ok() {
            self.note_phys_write(pa, size);
        }
        result
    }

    /// Load-reserved at a physical address (see
    /// [`Bus::load_reserved`] for the host contract).
    pub(crate) fn phys_load_reserved(
        &mut self,
        bus: &mut impl Bus,
        pa: u64,
        size: u8,
        order: MemOrder,
    ) -> Result<u64, BusError> {
        if let Some(value) = ram_read(bus, pa, size) {
            order.fence_after();
            return Ok(value);
        }
        bus.load_reserved(pa, size, order)
    }

    /// Store-conditional at a physical address. The caller has
    /// already verified brisk's local reservation matches `pa`.
    pub(crate) fn phys_store_conditional(
        &mut self,
        bus: &mut impl Bus,
        pa: u64,
        size: u8,
        value: u64,
        order: MemOrder,
    ) -> Result<bool, BusError> {
        // Exclusive RAM slice: the local reservation is the whole
        // story, so the store always succeeds.
        order.fence_before();
        if ram_write(bus, pa, size, value) {
            self.note_phys_write(pa, size);
            return Ok(true);
        }
        let result = bus.store_conditional(pa, size, value, order);
        if matches!(result, Ok(true)) {
            self.note_phys_write(pa, size);
        }
        result
    }
}

/// Atomic RMW inside the exclusive RAM slice, if `pa` lies in it.
fn ram_atomic_rmw(
    bus: &mut impl Bus,
    pa: u64,
    size: u8,
    op: AtomicOp,
    operand: u64,
) -> Option<u64> {
    let old = ram_read(bus, pa, size)?;
    let new = op.compute(old, operand, size);
    if ram_write(bus, pa, size, new) {
        Some(old)
    } else {
        None
    }
}

/// Physical address from a leaf PPN and the VA offset bits below
/// the page size (`shift` is the page offset width: 12 for 4K
/// pages, 21/30 for Sv39 superpages, 22 for an Sv32 megapage).
fn compose_pa(ppn: u64, shift: u8, va: u64) -> u64 {
    ((ppn << 12) & (!0u64 << shift)) | (va & ((1u64 << shift) - 1))
}
