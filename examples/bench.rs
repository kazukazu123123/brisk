//! MIPS measurement for simple loops through the RAM fast path.

use std::time::Instant;

use brisk::{Bus, BusError, Config, Hart};

struct RamBus {
    mem: Vec<u8>,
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

fn bench(name: &str, program: &[u32], steps: u64) {
    bench_cfg(name, program, steps, Config::rv64gc());
}

fn bench_cfg(name: &str, program: &[u32], steps: u64, config: Config) {
    let mut bus = RamBus {
        mem: vec![0u8; 1024 * 1024],
    };
    for (i, word) in program.iter().enumerate() {
        bus.mem[i * 4..i * 4 + 4].copy_from_slice(&word.to_le_bytes());
    }
    let mut hart = Hart::with_config(0, 0, config);
    let begin = Instant::now();
    let result = hart.run(&mut bus, steps);
    let elapsed = begin.elapsed().as_secs_f64();
    println!(
        "{name}: {:.2} MIPS ({} steps in {elapsed:.3}s)",
        result.steps as f64 / elapsed / 1e6,
        result.steps
    );
}

fn main() {
    // addi x1, x1, 1 ; jal x0, -4
    bench("compute", &[0x00108093, 0xffdff06f], 200_000_000);
    // auipc x2, 0 ; ld x1, 0(x2) ; jal x0, -4
    bench(
        "ram-load",
        &[0x00000117, 0x00013083, 0xffdff06f],
        200_000_000,
    );
    // auipc x2, 2 ; sd x1, 0(x2) ; jal x0, -4 (store to a data page)
    bench(
        "ram-store",
        &[0x00002117, 0x00113023, 0xffdff06f],
        200_000_000,
    );
    // mul x1, x1, x2 ; jal x0, -4
    bench("mul", &[0x022080b3, 0xffdff06f], 200_000_000);
    // addi x1,x1,1 ; addi x3,x3,2 ; xor x4,x4,x1 ; jal x0,-12 (longer block)
    bench(
        "block4",
        &[0x00108093, 0x00218193, 0x0011c233, 0xff5ff06f],
        200_000_000,
    );
    // RV32 variants of the compute and load loops (lw, not ld).
    bench_cfg(
        "rv32-compute",
        &[0x00108093, 0xffdff06f],
        200_000_000,
        Config::rv32gc(),
    );
    bench_cfg(
        "rv32-ram-load",
        &[0x00000117, 0x00012083, 0xffdff06f],
        200_000_000,
        Config::rv32gc(),
    );
}
