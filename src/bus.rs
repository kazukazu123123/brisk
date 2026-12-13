//! Host memory/device interface.
//!
//! # SMP contract
//!
//! brisk models one hart; coherence between harts is the host's
//! responsibility, expressed through this trait:
//!
//! * Plain aligned loads/stores go through [`Bus::read`]/
//!   [`Bus::write`] (or the exclusive [`Bus::ram`] slice). The host
//!   must make each naturally aligned access single-copy atomic and
//!   must not reorder accesses in ways RVWMO forbids for the
//!   ordering the guest requested (see [`Bus::fence`] and
//!   [`MemOrder`]). On a weakly ordered host, relaxed atomic cells
//!   plus the fences brisk issues are sufficient.
//! * AMO, LR and SC go through [`Bus::atomic_rmw`],
//!   [`Bus::load_reserved`] and [`Bus::store_conditional`]. The
//!   default implementations are a plain read-modify-write /
//!   read / write sequence: correct for a single hart, **not**
//!   atomic against other harts or DMA. A host sharing memory
//!   between harts must override them so that the RMW is one atomic
//!   operation on the memory itself (a host compare-exchange loop
//!   over atomic cells, not merely a lock other plain stores do not
//!   take), LR records a reservation in a shared monitor before
//!   reading, and SC succeeds only if that reservation still stands
//!   (any store to the reservation granule by any hart or device
//!   breaks it; the host's [`Bus::write`] path must therefore notify
//!   its monitor).
//! * Page-table A/D updates use [`Bus::compare_exchange`]. A host
//!   sharing page tables with other harts or devices must override it
//!   with an atomic comparison and store against all other accesses.
//! * [`Bus::ram`] returns an exclusive slice: the host must not
//!   hand out a slice that other harts/devices access concurrently.
//!   SMP hosts should leave it `None` and serve accesses through
//!   `read`/`write`/the atomic hooks over shared atomic cells.

use std::sync::atomic::{Ordering, fence};

/// Error returned by host bus accesses.
///
/// The enum is `#[non_exhaustive]` so variants can be added without
/// breaking hosts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum BusError {
    /// The address is unmapped or the access is not permitted.
    AccessFault,
}

/// Atomic read-modify-write operation (the A-extension AMO set).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AtomicOp {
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

impl AtomicOp {
    /// The value an AMO of `size` bytes stores, given the old memory
    /// value and the guest operand. Only the low `size` bytes of the
    /// result are meaningful.
    pub fn compute(self, old: u64, operand: u64, size: u8) -> u64 {
        if size == 4 {
            let (old, operand) = (old as u32, operand as u32);
            let result = match self {
                AtomicOp::Add => old.wrapping_add(operand),
                AtomicOp::Swap => operand,
                AtomicOp::Xor => old ^ operand,
                AtomicOp::Or => old | operand,
                AtomicOp::And => old & operand,
                AtomicOp::Min => (old as i32).min(operand as i32) as u32,
                AtomicOp::Max => (old as i32).max(operand as i32) as u32,
                AtomicOp::Minu => old.min(operand),
                AtomicOp::Maxu => old.max(operand),
            };
            result as u64
        } else {
            match self {
                AtomicOp::Add => old.wrapping_add(operand),
                AtomicOp::Swap => operand,
                AtomicOp::Xor => old ^ operand,
                AtomicOp::Or => old | operand,
                AtomicOp::And => old & operand,
                AtomicOp::Min => (old as i64).min(operand as i64) as u64,
                AtomicOp::Max => (old as i64).max(operand as i64) as u64,
                AtomicOp::Minu => old.min(operand),
                AtomicOp::Maxu => old.max(operand),
            }
        }
    }
}

/// Memory ordering requested by an atomic instruction's aq/rl bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MemOrder {
    Relaxed,
    Acquire,
    Release,
    AcqRel,
}

impl MemOrder {
    pub fn from_aq_rl(aq: bool, rl: bool) -> MemOrder {
        match (aq, rl) {
            (false, false) => MemOrder::Relaxed,
            (true, false) => MemOrder::Acquire,
            (false, true) => MemOrder::Release,
            (true, true) => MemOrder::AcqRel,
        }
    }

    /// Host ordering for the atomic operation itself.
    pub fn host_ordering(self) -> Ordering {
        match self {
            MemOrder::Relaxed => Ordering::Relaxed,
            MemOrder::Acquire => Ordering::Acquire,
            MemOrder::Release => Ordering::Release,
            MemOrder::AcqRel => Ordering::AcqRel,
        }
    }

    /// Fence a host needs before a release operation it implements
    /// with plain accesses.
    pub fn fence_before(self) {
        if matches!(self, MemOrder::Release | MemOrder::AcqRel) {
            fence(Ordering::Release);
        }
    }

    /// Fence a host needs after an acquire operation it implements
    /// with plain accesses.
    pub fn fence_after(self) {
        if matches!(self, MemOrder::Acquire | MemOrder::AcqRel) {
            fence(Ordering::Acquire);
        }
    }
}

/// Byte-addressed memory and device bus implemented by the host.
///
/// `size` is one of 1, 2, 4 or 8. Reads return the value zero-extended
/// to 64 bits (little-endian); writes use the low `size` bytes of `value`.
/// The core only issues naturally aligned accesses through this trait,
/// except for single-byte accesses when decomposing a misaligned
/// load/store. Atomic accesses are always naturally aligned and
/// 4 or 8 bytes (A/D updates match the PTE width).
pub trait Bus {
    fn read(&mut self, addr: u64, size: u8) -> Result<u64, BusError>;
    fn write(&mut self, addr: u64, size: u8, value: u64) -> Result<(), BusError>;

    /// Optional fast-RAM hook: return a mutable slice of guest RAM and
    /// its base guest address. When an access falls fully inside the
    /// slice the core uses it directly instead of calling
    /// [`Bus::read`]/[`Bus::write`]. The slice may be re-queried on every
    /// access, so it must be cheap to produce. The slice must be
    /// exclusive to this hart for the duration of the run: returning
    /// memory other harts or devices touch concurrently is unsound
    /// from the guest's point of view (torn accesses, lost atomicity)
    /// and the core's atomic hooks are bypassed for addresses inside
    /// it only in the sense that plain accesses go to the slice;
    /// AMO/LR/SC still call the atomic hooks below.
    fn ram(&mut self) -> Option<(&mut [u8], u64)> {
        None
    }

    /// Atomic read-modify-write: replace the `size`-byte value at
    /// `addr` with `op.compute(old, operand, size)` and return the
    /// old value, as one atomic operation with `order` semantics.
    ///
    /// The default is a non-atomic read/compute/write sequence,
    /// suitable only when no other hart or device can touch the
    /// address concurrently. SMP hosts must override it (see the
    /// module-level SMP contract). Returning
    /// [`BusError::AccessFault`] is the correct answer for addresses
    /// that do not support atomics (most MMIO).
    fn atomic_rmw(
        &mut self,
        addr: u64,
        size: u8,
        op: AtomicOp,
        operand: u64,
        order: MemOrder,
    ) -> Result<u64, BusError> {
        order.fence_before();
        let old = self.read(addr, size)?;
        self.write(addr, size, op.compute(old, operand, size))?;
        order.fence_after();
        Ok(old)
    }

    /// Update a page-table entry only if all its bytes still match
    /// `expected`. Return whether the store occurred. A successful
    /// write has the same reservation effects as [`Bus::write`].
    /// The default read/compare/write is for single-hart memory.
    fn compare_exchange(
        &mut self,
        addr: u64,
        size: u8,
        expected: u64,
        value: u64,
    ) -> Result<bool, BusError> {
        if self.read(addr, size)? != expected {
            return Ok(false);
        }
        self.write(addr, size, value)?;
        Ok(true)
    }

    /// Load-reserved: record a reservation on `addr` in the host's
    /// shared monitor and return the `size`-byte value there.
    /// The reservation must be recorded before (or atomically with)
    /// the read, so a concurrent store cannot slip between the read
    /// and the reservation. The default only reads, which is correct
    /// for a single hart (brisk tracks the reservation locally and
    /// gates the matching SC).
    fn load_reserved(&mut self, addr: u64, size: u8, order: MemOrder) -> Result<u64, BusError> {
        let value = self.read(addr, size)?;
        order.fence_after();
        Ok(value)
    }

    /// Store-conditional: if this hart's reservation on `addr` still
    /// stands, store `value` and return `Ok(true)`; if it was broken
    /// (or never taken), store nothing and return `Ok(false)`.
    /// brisk only calls this when its local reservation matches
    /// `addr`, and clears that reservation either way. The default
    /// unconditionally writes and reports success, which is correct
    /// for a single hart; SMP hosts must check their shared monitor
    /// and make the check-and-store atomic against plain stores as
    /// far as their memory implementation allows.
    fn store_conditional(
        &mut self,
        addr: u64,
        size: u8,
        value: u64,
        order: MemOrder,
    ) -> Result<bool, BusError> {
        order.fence_before();
        self.write(addr, size, value)?;
        Ok(true)
    }

    /// Drop any reservation this hart holds in the host monitor
    /// (called when brisk clears its local reservation without an
    /// SC: trap entry is handled by brisk gating later SCs locally,
    /// so this is a courtesy that lets the host stop tracking).
    fn reservation_clear(&mut self) {}

    /// `fence` with predecessor/successor sets (bits: W=1, R=2,
    /// O=4, I=8 in each nibble, as encoded). The default issues a
    /// full host fence whenever both sides name memory accesses,
    /// which is stronger than RVWMO requires and therefore correct
    /// for hosts whose plain accesses are relaxed atomics. Hosts
    /// with device-ordering requirements may override.
    fn fence(&mut self, pred: u8, succ: u8) {
        const MEMORY: u8 = 0x3; // R|W
        if pred & MEMORY != 0 && succ & MEMORY != 0 {
            fence(Ordering::SeqCst);
        }
    }

    /// `fence.i`: this hart has invalidated its own instruction
    /// cache. Hosts running other harts that may hold stale decoded
    /// blocks for code this hart (or DMA) just wrote should arrange
    /// for those harts to invalidate theirs (for example a shared
    /// generation counter each hart checks between run slices).
    fn fence_i(&mut self) {}
}
