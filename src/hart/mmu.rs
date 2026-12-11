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
//! storing the resolved physical 4 KiB page and leaf flags. Permission checks
//! (privilege, SUM, MXR, U bit) are re-evaluated from the cached
//! flags on every access, and PMP is checked on the final physical
//! address every time, so only the page-table walk is cached. The
//! G bit is ignored: `sfence.vma` and `satp` writes flush the whole
//! TLB (and the decoded-block cache), which is always correct.
//! A/D bits are updated in hardware during the walk; a TLB hit
//! for a store whose cached flags lack D re-walks.

use crate::bus::{Bus, BusError};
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
    tag: u64,
    pa_page: u64,
    flags: u64,
}

impl TlbEntry {
    pub(super) const EMPTY: Self = Self {
        tag: u64::MAX,
        pa_page: 0,
        flags: 0,
    };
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
        self.tlb = [TlbEntry::EMPTY; TLB_ENTRIES];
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
        // The low 27 bits encode the VPN of a canonical Sv39 address;
        // all higher VPN bits are fixed by its sign bit. Sv32 fits in 20
        // bits. XOR the ASID above those bits to form a collision-free tag.
        let tag = vpn ^ (asid << 27);
        let entry = self.tlb[idx];
        let pa = if entry.tag == tag {
            if !self.pte_permits(entry.flags, access, eff) {
                return Err(Fault::page(access, va));
            }
            if access.is_store() && entry.flags & PTE_D == 0 {
                self.walk(bus, va, access, eff, tag, idx)?
            } else {
                entry.pa_page | (va & 0xfff)
            }
        } else {
            self.walk(bus, va, access, eff, tag, idx)?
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
            Access::Load => r || (x && self.csr.mstatus & csr::MSTATUS_MXR != 0),
            Access::Store | Access::Sc => w,
            Access::Lr => r,
            Access::Amo => r && w,
        }
    }

    /// Walk the page table for `va` (Sv39 or Sv32 by XLEN). On
    /// success, updates A/D in hardware, fills the TLB slot, and
    /// returns the physical address (PMP on the final address is
    /// the caller's job). Page-table accesses are S-mode accesses
    /// for PMP; PMP or bus failure during the walk is a page fault
    /// of the original access, per spec.
    #[cold]
    #[inline(never)]
    fn walk(
        &mut self,
        bus: &mut impl Bus,
        va: u64,
        access: Access,
        eff: Priv,
        tag: u64,
        tlb_idx: usize,
    ) -> Result<u64, Fault> {
        if self.is32 {
            return self.walk_sv32(bus, va, access, eff, tag, tlb_idx);
        }
        let mut table_pa = (self.csr.satp & ((1u64 << 44) - 1)) << 12;
        for level in (0..=2u8).rev() {
            let vpn_i = (va >> (12 + 9 * level as u32)) & 0x1ff;
            let pte_pa = table_pa + vpn_i * 8;
            let pte = self
                .walk_read(bus, pte_pa, 8)
                .map_err(|()| Fault::page(access, va))?;
            // Reserved bits 63:54, V=0, and R=0/W=1 all fault.
            if pte >> 54 != 0 || pte & PTE_V == 0 || (pte & PTE_R == 0 && pte & PTE_W != 0) {
                return Err(Fault::page(access, va));
            }
            let ppn = (pte >> 10) & ((1u64 << 44) - 1);
            if pte & (PTE_R | PTE_W | PTE_X) == 0 {
                // Non-leaf. D/A/U set on a non-leaf is reserved; we
                // fault (documented choice).
                if level == 0 || pte & (PTE_D | PTE_A | PTE_U) != 0 {
                    return Err(Fault::page(access, va));
                }
                table_pa = ppn << 12;
                continue;
            }
            // Leaf. Misaligned superpage: low PPN bits must be zero.
            if level > 0 && ppn & ((1u64 << (9 * level as u32)) - 1) != 0 {
                return Err(Fault::page(access, va));
            }
            if !self.pte_permits(pte, access, eff) {
                return Err(Fault::page(access, va));
            }
            // Hardware A/D update.
            let want = PTE_A | if access.is_store() { PTE_D } else { 0 };
            let flags = pte & 0xff | want;
            if pte & want != want {
                self.walk_write(bus, pte_pa, 8, pte | want)
                    .map_err(|()| Fault::page(access, va))?;
            }
            let pa = compose_pa(ppn, 12 + 9 * level, va);
            self.tlb[tlb_idx] = TlbEntry {
                tag,
                pa_page: pa & !0xfff,
                flags,
            };
            return Ok(pa);
        }
        unreachable!("level 0 always returns")
    }

    /// Sv32 walk: two levels of 4-byte PTEs, 10-bit VPN fields,
    /// 22-bit PPN (34-bit physical addresses), 4K pages and 4M
    /// megapages. Same A/D, permission and fault policy as Sv39.
    fn walk_sv32(
        &mut self,
        bus: &mut impl Bus,
        va: u64,
        access: Access,
        eff: Priv,
        tag: u64,
        tlb_idx: usize,
    ) -> Result<u64, Fault> {
        let mut table_pa = (self.csr.satp & ((1u64 << 22) - 1)) << 12;
        for level in (0..=1u8).rev() {
            let vpn_i = (va >> (12 + 10 * level as u32)) & 0x3ff;
            let pte_pa = table_pa + vpn_i * 4;
            let pte = self
                .walk_read(bus, pte_pa, 4)
                .map_err(|()| Fault::page(access, va))?;
            // V=0 and R=0/W=1 fault. (Bits 9:8 are RSW, ignored;
            // Sv32 PTEs have no reserved high bits.)
            if pte & PTE_V == 0 || (pte & PTE_R == 0 && pte & PTE_W != 0) {
                return Err(Fault::page(access, va));
            }
            let ppn = (pte >> 10) & ((1u64 << 22) - 1);
            if pte & (PTE_R | PTE_W | PTE_X) == 0 {
                // Non-leaf. D/A/U set on a non-leaf is reserved; we
                // fault (documented choice, as for Sv39).
                if level == 0 || pte & (PTE_D | PTE_A | PTE_U) != 0 {
                    return Err(Fault::page(access, va));
                }
                table_pa = ppn << 12;
                continue;
            }
            // Leaf. Misaligned megapage: ppn[0] must be zero.
            if level > 0 && ppn & 0x3ff != 0 {
                return Err(Fault::page(access, va));
            }
            if !self.pte_permits(pte, access, eff) {
                return Err(Fault::page(access, va));
            }
            let want = PTE_A | if access.is_store() { PTE_D } else { 0 };
            let flags = pte & 0xff | want;
            if pte & want != want {
                self.walk_write(bus, pte_pa, 4, pte | want)
                    .map_err(|()| Fault::page(access, va))?;
            }
            let pa = compose_pa(ppn, 12 + 10 * level, va);
            self.tlb[tlb_idx] = TlbEntry {
                tag,
                pa_page: pa & !0xfff,
                flags,
            };
            return Ok(pa);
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

    /// Write back a PTE (A/D update): PMP-checked as an S-mode store.
    fn walk_write(&mut self, bus: &mut impl Bus, pa: u64, size: u8, value: u64) -> Result<(), ()> {
        if !self.pmp_allowed(pa, size, Access::Store, Priv::S) {
            return Err(());
        }
        self.phys_write(bus, pa, size, value).map_err(|_| ())
    }

    /// PMP permissions are constant within an aligned 4-byte word.
    /// Preserve the byte-wise lowest-entry priority across PMP boundaries.
    #[inline]
    fn pmp_allowed(&self, pa: u64, size: u8, access: Access, priv_mode: Priv) -> bool {
        if self.csr.pmpcfg == [0, 0] {
            return priv_mode == Priv::M;
        }
        let bits = access.pmp_bits();
        let addr_mask = if self.is32 {
            (1u64 << 30) - 1
        } else {
            (1u64 << 54) - 1
        };
        let first = self.csr.pmpcfg[0] as u8;
        let last = pa.wrapping_add(size as u64 - 1);
        // Firmware commonly uses the first entry to cover all RAM.
        // When that entry contains the entire access, lower-priority
        // entries cannot affect the result.
        if last >= pa
            && let Some((start, end)) = self.pmp_range(0, first, addr_mask)
            && pa >= start
            && last <= end
        {
            return pmp_permits(first, bits, priv_mode);
        }
        self.pmp_allowed_by_word(pa, size, bits, priv_mode, addr_mask)
    }

    #[inline(never)]
    fn pmp_allowed_by_word(
        &self,
        pa: u64,
        size: u8,
        bits: u8,
        priv_mode: Priv,
        addr_mask: u64,
    ) -> bool {
        let mut offset = 0;
        while offset < size as u64 {
            let addr = pa.wrapping_add(offset);
            let entry = (0..16).find_map(|i| {
                let cfg = self.csr.pmp_cfg_byte(i);
                let (start, end) = self.pmp_range(i, cfg, addr_mask)?;
                (start <= addr && addr <= end).then_some(cfg)
            });
            if !entry.map_or(priv_mode == Priv::M, |cfg| {
                pmp_permits(cfg, bits, priv_mode)
            }) {
                return false;
            }
            offset += 4 - (addr & 3);
        }
        true
    }

    /// Inclusive range of an enabled PMP entry. Bounds are byte addresses.
    #[inline]
    fn pmp_range(&self, i: usize, cfg: u8, addr_mask: u64) -> Option<(u64, u64)> {
        let pmpaddr = self.csr.pmpaddr[i] & addr_mask;
        match (cfg >> 3) & 3 {
            0 => None,
            1 => {
                let start = if i == 0 {
                    0
                } else {
                    (self.csr.pmpaddr[i - 1] & addr_mask) << 2
                };
                let end = pmpaddr << 2;
                (start < end).then(|| (start, end - 1))
            }
            2 => Some((pmpaddr << 2, (pmpaddr << 2) | 3)),
            _ => {
                let trailing = pmpaddr.trailing_ones();
                if trailing >= if self.is32 { 30 } else { 53 } {
                    return Some((0, u64::MAX));
                }
                let mask = (1u64 << (trailing + 3)) - 1;
                let start = (pmpaddr << 2) & !mask;
                Some((start, start | mask))
            }
        }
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
            if let Some(res) = self.reservation
                && pa < res.wrapping_add(8)
                && res < pa.wrapping_add(size as u64)
            {
                self.reservation = None;
            }
            // Bloom pre-filter first: most stores miss it and skip
            // the hash-set lookup entirely.
            let page = pa >> 12;
            if self.code_page_bloom & code_page_bit(page) != 0 {
                self.check_code_page(page);
            }
        }
        result
    }
    #[cold]
    fn check_code_page(&mut self, page: u64) {
        if self.code_pages.contains(&page) {
            self.invalidate_cache();
        }
    }
}

#[inline]
fn pmp_permits(cfg: u8, bits: u8, priv_mode: Priv) -> bool {
    (priv_mode == Priv::M && cfg & 0x80 == 0) || cfg & bits == bits
}

/// Physical address from a leaf PPN and the VA offset bits below
/// the page size (`shift` is the page offset width: 12 for 4K
/// pages, 21/30 for Sv39 superpages, 22 for an Sv32 megapage).
fn compose_pa(ppn: u64, shift: u8, va: u64) -> u64 {
    ((ppn << 12) & (!0u64 << shift)) | (va & ((1u64 << shift) - 1))
}
