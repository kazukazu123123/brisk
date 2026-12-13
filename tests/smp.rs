//! SMP / atomicity regression tests.
//!
//! The shared bus here implements the host side of brisk's SMP
//! contract (atomic RMW, shared reservation monitor) over a mutex,
//! which is enough to verify brisk drives the hooks correctly under
//! contention. The pre-fix behaviour (AMO as plain read/write over
//! the bus, LR/SC reservation local to each hart) lost roughly half
//! the updates in `amoadd_no_lost_updates_across_harts`.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use brisk::{AtomicOp, Bus, BusError, Hart, MemOrder, Priv};

struct RamBus {
    mem: Vec<u8>,
}
impl RamBus {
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

#[test]
fn minstret_counts_only_retired() {
    // addi x1,x0,1 ; csrr x5,instret ; ebreak
    let mut bus = RamBus { mem: vec![0; 4096] };
    bus.load(0, &[0x0010_0093, 0xc020_22f3, 0x0010_0073]);
    let mut hart = Hart::new(0, 0);
    hart.run(&mut bus, 100);
    assert_eq!(hart.regs[5], 1, "instret read mid-run");
    assert_eq!(hart.csr.minstret, 2, "ebreak traps, does not retire");
}

/// Shared memory + reservation monitor, one bus instance per hart.
struct Shared {
    mem: Vec<u8>,
    reservations: HashMap<u64, (u64, u8)>,
}
#[derive(Clone)]
struct SharedBus {
    id: u64,
    shared: Arc<Mutex<Shared>>,
}
impl SharedBus {
    fn break_reservations(shared: &mut Shared, addr: u64, size: u8) {
        shared
            .reservations
            .retain(|_, (a, s)| addr >= *a + u64::from(*s) || *a >= addr + u64::from(size));
    }
    fn read_locked(shared: &Shared, addr: u64, size: u8) -> Result<u64, BusError> {
        let off = addr as usize;
        let bytes = shared
            .mem
            .get(off..off + size as usize)
            .ok_or(BusError::AccessFault)?;
        let mut buf = [0u8; 8];
        buf[..size as usize].copy_from_slice(bytes);
        Ok(u64::from_le_bytes(buf))
    }
    fn write_locked(shared: &mut Shared, addr: u64, size: u8, value: u64) -> Result<(), BusError> {
        let off = addr as usize;
        let bytes = shared
            .mem
            .get_mut(off..off + size as usize)
            .ok_or(BusError::AccessFault)?;
        bytes.copy_from_slice(&value.to_le_bytes()[..size as usize]);
        Ok(())
    }
}
impl Bus for SharedBus {
    fn read(&mut self, addr: u64, size: u8) -> Result<u64, BusError> {
        Self::read_locked(&self.shared.lock().unwrap(), addr, size)
    }
    fn write(&mut self, addr: u64, size: u8, value: u64) -> Result<(), BusError> {
        let mut shared = self.shared.lock().unwrap();
        Self::break_reservations(&mut shared, addr, size);
        Self::write_locked(&mut shared, addr, size, value)
    }
    fn atomic_rmw(
        &mut self,
        addr: u64,
        size: u8,
        op: AtomicOp,
        operand: u64,
        _order: MemOrder,
    ) -> Result<u64, BusError> {
        let mut shared = self.shared.lock().unwrap();
        let old = Self::read_locked(&shared, addr, size)?;
        Self::break_reservations(&mut shared, addr, size);
        Self::write_locked(&mut shared, addr, size, op.compute(old, operand, size))?;
        Ok(old)
    }
    fn load_reserved(&mut self, addr: u64, size: u8, _order: MemOrder) -> Result<u64, BusError> {
        let mut shared = self.shared.lock().unwrap();
        shared.reservations.insert(self.id, (addr, size));
        Self::read_locked(&shared, addr, size)
    }
    fn store_conditional(
        &mut self,
        addr: u64,
        size: u8,
        value: u64,
        _order: MemOrder,
    ) -> Result<bool, BusError> {
        let mut shared = self.shared.lock().unwrap();
        if shared.reservations.remove(&self.id) != Some((addr, size)) {
            return Ok(false);
        }
        Self::break_reservations(&mut shared, addr, size);
        Self::write_locked(&mut shared, addr, size, value)?;
        Ok(true)
    }
    fn reservation_clear(&mut self) {
        self.shared.lock().unwrap().reservations.remove(&self.id);
    }
}

fn shared_with_program(prog: &[u32]) -> Arc<Mutex<Shared>> {
    let mut mem = vec![0u8; 8192];
    for (i, w) in prog.iter().enumerate() {
        mem[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
    }
    Arc::new(Mutex::new(Shared {
        mem,
        reservations: HashMap::new(),
    }))
}

#[test]
fn amoadd_no_lost_updates_across_harts() {
    // amoadd.w x0,x3,(x2) ; addi x4,x4,-1 ; bnez x4,-8 ; ebreak
    let prog = [0x0031_202f, 0xfff2_0213, 0xfe02_1ce3, 0x0010_0073];
    let shared = shared_with_program(&prog);
    let mut handles = Vec::new();
    for id in 0..4u64 {
        let bus = SharedBus {
            id,
            shared: shared.clone(),
        };
        handles.push(std::thread::spawn(move || {
            let mut bus = bus;
            let mut hart = Hart::new(id, 0);
            hart.regs[2] = 0x1000;
            hart.regs[3] = 1;
            hart.regs[4] = 2000;
            hart.run(&mut bus, 1_000_000);
        }));
    }
    for h in handles {
        h.join().unwrap();
    }
    let shared = shared.lock().unwrap();
    let counter = u32::from_le_bytes(shared.mem[0x1000..0x1004].try_into().unwrap());
    assert_eq!(counter, 8000);
}

#[test]
fn lr_sc_increment_across_harts() {
    // retry: lr.w x5,(x2) ; addi x5,x5,1 ; sc.w x6,x5,(x2) ;
    //        bnez x6,retry ; addi x4,x4,-1 ; bnez x4,retry ; ebreak
    let prog = [
        0x1001_22af, // lr.w x5,(x2)
        0x0012_8293, // addi x5,x5,1
        0x1851_232f, // sc.w x6,x5,(x2)
        0xfe03_1ae3, // bnez x6,-12
        0xfff2_0213, // addi x4,x4,-1
        0xfe02_18e3, // bnez x4,-16
        0x0010_0073, // ebreak
    ];
    let shared = shared_with_program(&prog);
    let mut handles = Vec::new();
    for id in 0..4u64 {
        let bus = SharedBus {
            id,
            shared: shared.clone(),
        };
        handles.push(std::thread::spawn(move || {
            let mut bus = bus;
            let mut hart = Hart::new(id, 0);
            hart.regs[2] = 0x1000;
            hart.regs[4] = 500;
            hart.run(&mut bus, 10_000_000);
        }));
    }
    for h in handles {
        h.join().unwrap();
    }
    let shared = shared.lock().unwrap();
    let counter = u32::from_le_bytes(shared.mem[0x1000..0x1004].try_into().unwrap());
    assert_eq!(counter, 2000);
}

#[test]
fn sc_fails_after_other_hart_store() {
    // Hart A: lr.w x5,(x2) ; ebreak   (reservation held across run)
    // then hart B stores to the address; hart A resumes:
    // sc.w x6,x5,(x2) ; ebreak  -> x6 must be 1.
    let prog = [
        0x1001_22af, // lr.w x5,(x2)
        0x0010_0073, // ebreak
        0x1851_232f, // sc.w x6,x5,(x2)
        0x0010_0073, // ebreak
    ];
    let shared = shared_with_program(&prog);
    let mut bus_a = SharedBus {
        id: 0,
        shared: shared.clone(),
    };
    let mut a = Hart::new(0, 0);
    a.regs[2] = 0x1000;
    a.run(&mut bus_a, 100);
    // Other hart's plain store breaks the reservation.
    let mut bus_b = SharedBus {
        id: 1,
        shared: shared.clone(),
    };
    bus_b.write(0x1000, 4, 7).unwrap();
    a.pc = 8;
    a.run(&mut bus_a, 100);
    assert_eq!(a.regs[6], 1, "SC must fail after intervening store");
    let shared = shared.lock().unwrap();
    let counter = u32::from_le_bytes(shared.mem[0x1000..0x1004].try_into().unwrap());
    assert_eq!(counter, 7, "failed SC must not store");
}

// --- Sv39 A/D atomicity and MXR scope ---

const V: u64 = 1;
const R: u64 = 2;
const W: u64 = 4;
const X: u64 = 8;
const U: u64 = 16;
const A: u64 = 64;
const D: u64 = 128;
const ROOT_PT: u64 = 0x1_0000;
const PA_CODE: u64 = 0x2_0000;
const PA_DATA: u64 = 0x2_1000;
const VA_CODE: u64 = 0x1_0000_0000;
const VA_DATA: u64 = 0x1_0000_1000;

/// Simulate a concurrent RSW update between the walk's read and
/// its first compare-exchange.
struct RacyPteBus {
    inner: RamBus,
    comparisons: u32,
}
impl Bus for RacyPteBus {
    fn read(&mut self, addr: u64, size: u8) -> Result<u64, BusError> {
        self.inner.read(addr, size)
    }
    fn write(&mut self, addr: u64, size: u8, value: u64) -> Result<(), BusError> {
        self.inner.write(addr, size, value)
    }
    fn compare_exchange(
        &mut self,
        addr: u64,
        size: u8,
        expected: u64,
        value: u64,
    ) -> Result<bool, BusError> {
        if self.comparisons == 0 {
            let current = self.inner.read(addr, size)?;
            self.inner.write(addr, size, current | (1 << 8))?;
        }
        self.comparisons += 1;
        self.inner.compare_exchange(addr, size, expected, value)
    }
}

fn setup_sv39(bus: &mut RamBus, data_flags: u64) -> usize {
    // Root -> L1 -> L0 tables at ROOT_PT, +0x1000, +0x2000.
    let va = VA_CODE;
    let idx2 = (va >> 30) & 0x1ff;
    bus.write64(
        (ROOT_PT + idx2 * 8) as usize,
        (((ROOT_PT + 0x1000) >> 12) << 10) | V,
    );
    let idx1 = (va >> 21) & 0x1ff;
    bus.write64(
        (ROOT_PT + 0x1000 + idx1 * 8) as usize,
        (((ROOT_PT + 0x2000) >> 12) << 10) | V,
    );
    let l0 = ROOT_PT + 0x2000;
    bus.write64(
        (l0 + ((VA_CODE >> 12) & 0x1ff) * 8) as usize,
        ((PA_CODE >> 12) << 10) | V | R | X | A,
    );
    let data_pte = (l0 + ((VA_DATA >> 12) & 0x1ff) * 8) as usize;
    bus.write64(data_pte, ((PA_DATA >> 12) << 10) | data_flags);
    data_pte
}

fn sv39_hart(priv_mode: Priv) -> Hart {
    let mut hart = Hart::new(0, VA_CODE);
    hart.priv_mode = priv_mode;
    hart.csr.pmpaddr[0] = (1u64 << 54) - 1;
    hart.csr.pmpcfg[0] = 0x1f;
    hart.csr.satp = (8u64 << 60) | (ROOT_PT >> 12);
    hart.regs[1] = VA_DATA;
    hart
}

#[test]
fn pte_ad_update_preserves_concurrent_update() {
    let mut bus = RacyPteBus {
        comparisons: 0,
        inner: RamBus {
            mem: vec![0; 0x4_0000],
        },
    };
    let data_pte = setup_sv39(&mut bus.inner, V | R | W);
    // ld x3,0(x1) ; ebreak
    bus.inner
        .load(PA_CODE as usize, &[0x0000_b183, 0x0010_0073]);
    bus.inner.write64(PA_DATA as usize, 41);
    let mut hart = sv39_hart(Priv::S);
    hart.run(&mut bus, 100);
    assert_eq!(hart.regs[3], 41);
    assert_eq!(bus.comparisons, 2, "the changed PTE was re-read");
    let pte = bus.inner.read64(data_pte);
    assert_ne!(pte & A, 0, "A set");
    assert_ne!(pte & (1 << 8), 0, "concurrent RSW update preserved");
}

#[test]
fn mxr_applies_to_u_mode_loads() {
    let mut bus = RamBus {
        mem: vec![0; 0x4_0000],
    };
    setup_sv39(&mut bus, V | X | U | A | D);
    let l0 = ROOT_PT + 0x2000;
    let code_pte = (l0 + ((VA_CODE >> 12) & 0x1ff) * 8) as usize;
    let pte = bus.read64(code_pte);
    bus.write64(code_pte, pte | U);
    bus.load(PA_CODE as usize, &[0x0000_b183, 0x0010_0073]);
    bus.write64(PA_DATA as usize, 41);

    let mut hart = sv39_hart(Priv::U);
    assert_eq!(hart.run(&mut bus, 100).exit, Some(brisk::Exit::Trap(13)));

    let mut hart = sv39_hart(Priv::U);
    hart.csr.mstatus |= 1 << 19; // MXR
    assert_eq!(hart.run(&mut bus, 100).exit, Some(brisk::Exit::Ebreak));
    assert_eq!(hart.regs[3], 41);
}

#[test]
fn compressed_hint_and_fp_zero_destination_decode() {
    use brisk::decode::decode;
    assert!(decode(0x6005, 0).is_some(), "c.lui x0,1 is a HINT");
    assert!(decode(0x2002, 0).is_some(), "c.fldsp f0,0(sp) is legal");
    assert!(decode(0x6001, 0).is_none(), "c.lui nzimm=0 is reserved");
}

#[test]
fn decoded_blocks_forward_fence_hooks() {
    struct FenceBus {
        ram: RamBus,
        events: Vec<(u8, u8)>,
        instruction_fences: u32,
    }

    impl Bus for FenceBus {
        fn read(&mut self, addr: u64, size: u8) -> Result<u64, BusError> {
            self.ram.read(addr, size)
        }

        fn write(&mut self, addr: u64, size: u8, value: u64) -> Result<(), BusError> {
            self.ram.write(addr, size, value)
        }

        fn fence(&mut self, pred: u8, succ: u8) {
            self.events.push((pred, succ));
        }

        fn fence_i(&mut self) {
            self.instruction_fences += 1;
        }
    }

    let mut bus = FenceBus {
        ram: RamBus { mem: vec![0; 4096] },
        events: Vec::new(),
        instruction_fences: 0,
    };
    // fence rw,w; fence.i; ebreak
    bus.ram.load(0, &[0x0310_000f, 0x0000_100f, 0x0010_0073]);
    assert_eq!(
        Hart::new(0, 0).run(&mut bus, 3).exit,
        Some(brisk::Exit::Ebreak)
    );
    assert_eq!(bus.events, [(3, 1)]);
    assert_eq!(bus.instruction_fences, 1);
}
