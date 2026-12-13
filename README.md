# brisk

A fast, embeddable RISC-V CPU core in pure Rust, no dependencies.
Decoded basic blocks are cached, so hot loops run at hundreds of MIPS
instead of re-decoding every instruction.

Implements RV32/RV64 IMAFDC + Zicsr + Zifencei, M/S/U privilege
modes, Sv32/Sv39 MMU with TLB, PMP (16 entries), and trap
delegation. Floating point is exact soft-float: all rounding modes
and exception flags, no host FP involved.

## Usage

Implement `Bus` for your memory/devices and drive a `Hart`:

```rust
use brisk::{Bus, BusError, Hart};

struct MyBus { ram: Vec<u8> }
impl Bus for MyBus {
    fn read(&mut self, addr: u64, size: u8) -> Result<u64, BusError> { /* ... */ }
    fn write(&mut self, addr: u64, size: u8, value: u64) -> Result<(), BusError> { /* ... */ }
    // Optional but recommended: expose RAM for the fast path.
    fn ram(&mut self) -> Option<(&mut [u8], u64)> { Some((&mut self.ram, 0)) }
}

let mut hart = Hart::new(0, reset_pc);
hart.set_interrupt(1 << 11); // MEI pending, mip bit positions
let result = hart.run(&mut bus, 100_000); // up to 100k instructions
```

`run` stops early on `wfi` with no wakeable interrupt. If the target
trap vector is zero, `ecall`/`ebreak` surface as `Exit::Ecall` /
`Exit::Ebreak` (a bare-metal syscall/halt channel) and other
exceptions halt the hart as `Exit::Trap(cause)`.

## Selecting extensions and width

Extensions and register width are runtime-selectable per hart via
`Config`, defaulting to RV64GC (`Config::rv64gc()`). Presets:
`rv64gc()`, `rv64i()`, `rv32gc()`, `rv32i()`. Disabled extensions
trap as illegal instruction and are cleared from `misa`:

```rust
use brisk::{Config, Hart};

let mut config = Config::rv32gc(); // 32-bit hart, Sv32 MMU
config.f = false; // also disables D
let hart = Hart::with_config(0, reset_pc, config);
```

On RV32, registers/pc/effective addresses wrap at 32 bits, CSRs are
32 bits wide (including `mcycleh`/`timeh` and friends, `pmpcfg1/3`,
`mstatush`), W-form and doubleword integer instructions trap, and
the compressed FP word loads/stores (`c.flw`/`c.fsw` and stack
forms) take the slots RV64 uses for `c.ld`/`c.sd`.

## Notes

- Block cache: 8192 direct-mapped slots, max 32 instructions per
  block, tagged by (pc, privilege, satp). Stores into code pages,
  `fence.i`, `sfence.vma`, `satp` and PMP writes invalidate it, so
  self-modifying code works.
- Misaligned loads/stores are decomposed and do not trap;
  misaligned fetch and LR/SC/AMO trap per spec.
- `time` is host-driven via `set_time`; `mcycle`/`minstret` count
  instructions and lag within a `run()`.
- LR/SC reservation is per-hart; cross-hart invalidation is the
  host's responsibility.
- No hypervisor, vector, or Sstc extension.

## Benchmark

`cargo run --release --example bench`

## SMP hosts

brisk models one hart; coherence is the host's side of the `Bus`
contract. The default `atomic_rmw`/`load_reserved`/
`store_conditional` implementations are plain read-modify-write
sequences, correct for a single hart only. A host sharing memory
between harts must override them: AMO as one atomic operation on
the memory itself (host CAS over atomic cells, not a lock plain
stores do not take), LR recording a reservation in a shared
monitor before reading, SC succeeding only while that reservation
stands, and plain stores notifying the monitor. Page-table A/D
updates use `compare_exchange`; shared-memory hosts must override it
with an atomic conditional store so the walker can retry after a
concurrent PTE change. The `ram()` fast-path slice must
be exclusive to the hart; SMP hosts should serve shared RAM
through `read`/`write` and the atomic hooks instead. `fence`
defaults to a full host fence; `fence_i` lets the host invalidate
sibling harts' decoded-block caches. See `src/bus.rs` for the full
contract.
