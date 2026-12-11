# Interpreter performance

Seven alternating runs per revision on an AMD EPYC 9V74 Linux VM with Rust 1.100.1. Both revisions used the default release profile and ran on the same logical CPU. The baseline was `41c32a6` and the optimized revision was `5128e9b`.

| Workload | Baseline MIPS | Optimized MIPS | Speedup |
|---|---:|---:|---:|
| Compute | 247.58 | 1,215.31 | 4.91× |
| RAM load | 187.41 | 356.97 | 1.90× |
| RAM store | 144.86 | 345.49 | 2.38× |
| Block transitions | 224.60 | 1,330.07 | 5.92× |
| Mixed loads and stores | 179.15 | 361.31 | 2.02× |
| CRC-32 | 196.16 | 369.90 | 1.89× |

The highest median was **1,591.10 MIPS** in the 16-block cache-conflict case. The cache-capacity-miss case reached 23.70 MIPS. Conditional branches and SoftFloat were roughly unchanged.

The interpreter caches compact integer instructions, chains short register-only loops, and specializes RV32/RV64 execution and RAM accesses. It remains dependency-free Pure Rust without JIT compilation.

## Reproduce

```sh
cargo run --release --example bench
cargo run --release --example bench_workloads -- 30000000
```

The original suite runs 200 million guest instructions per case. The command for the extended suite uses 30 million per case. All 98 tests passed in debug and release, and RV32/RV64 register and memory snapshots matched QEMU.

See the [full Japanese report](PERFORMANCE.md) for all results, baseline setup, and validation commands.
