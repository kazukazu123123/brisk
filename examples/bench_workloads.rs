//! Standalone interpreter workloads. Pass an instruction budget and optionally case names.

use std::{env, time::Instant};

use brisk::{Bus, BusError, Config, Hart, Priv};

struct Ram(Vec<u8>);

impl Ram {
    fn bytes(&mut self, addr: usize, bytes: &[u8]) -> Option<()> {
        self.0
            .get_mut(addr..addr.checked_add(bytes.len())?)?
            .copy_from_slice(bytes);
        Some(())
    }

    fn word(&mut self, addr: usize, value: u32) {
        self.bytes(addr, &value.to_le_bytes()).unwrap();
    }

    fn code(&mut self, addr: usize, words: &[u32]) {
        for (index, &word) in words.iter().enumerate() {
            self.word(addr + index * 4, word);
        }
    }

    fn pte(&mut self, addr: usize, size: usize, value: u64) {
        self.bytes(addr, &value.to_le_bytes()[..size]).unwrap();
    }
}

impl Bus for Ram {
    fn read(&mut self, addr: u64, size: u8) -> Result<u64, BusError> {
        let addr = usize::try_from(addr).map_err(|_| BusError::AccessFault)?;
        let end = addr
            .checked_add(size as usize)
            .ok_or(BusError::AccessFault)?;
        let mut word = [0; 8];
        word[..size as usize].copy_from_slice(self.0.get(addr..end).ok_or(BusError::AccessFault)?);
        Ok(u64::from_le_bytes(word))
    }

    fn write(&mut self, addr: u64, size: u8, value: u64) -> Result<(), BusError> {
        let addr = usize::try_from(addr).map_err(|_| BusError::AccessFault)?;
        self.bytes(addr, &value.to_le_bytes()[..size as usize])
            .ok_or(BusError::AccessFault)
    }

    fn ram(&mut self) -> Option<(&mut [u8], u64)> {
        Some((&mut self.0, 0))
    }
}

fn imm(op: u32, rd: u32, f3: u32, rs1: u32, value: i32) -> u32 {
    ((value as u32 & 0xfff) << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op
}

fn reg(op: u32, rd: u32, f3: u32, rs1: u32, rs2: u32, f7: u32) -> u32 {
    (f7 << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op
}

fn addi(rd: u32, rs1: u32, value: i32) -> u32 {
    imm(0x13, rd, 0, rs1, value)
}

fn load(rd: u32, rs1: u32, offset: i32) -> u32 {
    imm(0x03, rd, 2, rs1, offset)
}

fn store(rs1: u32, rs2: u32, f3: u32) -> u32 {
    reg(0x23, 0, f3, rs1, rs2, 0)
}

fn xor(rd: u32, rs1: u32, rs2: u32) -> u32 {
    reg(0x33, rd, 4, rs1, rs2, 0)
}

fn jal(offset: i32) -> u32 {
    let off = offset as u32;
    ((off & 0x10_0000) << 11)
        | ((off & 0x7fe) << 20)
        | ((off & 0x800) << 9)
        | (off & 0xff000)
        | 0x6f
}

fn branch(f3: u32, rs1: u32, rs2: u32, offset: i32) -> u32 {
    let off = offset as u32;
    ((off & 0x1000) << 19)
        | ((off & 0x7e0) << 20)
        | (rs2 << 20)
        | (rs1 << 15)
        | (f3 << 12)
        | ((off & 0x1e) << 7)
        | ((off & 0x800) >> 4)
        | 0x63
}

fn permit_ram(hart: &mut Hart) {
    hart.priv_mode = Priv::S;
    // Entry 0: TOR RWX at [0, 16 MiB).
    hart.csr.pmpcfg[0] = 0x0f;
    hart.csr.pmpaddr[0] = (16 << 20) / 4;
}

fn virtual_memory(hart: &mut Hart, ram: &mut Ram, rv32: bool, miss: bool) {
    permit_ram(hart);
    let root = 0x100000;
    let middle = root + 0x1000;
    let leaf = middle + 0x1000;
    let pte_size = if rv32 { 4 } else { 8 };
    let pointer = |addr: usize| ((addr as u64 >> 12) << 10) | 1;
    let entry = |addr: usize, flags: u64| ((addr as u64 >> 12) << 10) | flags;
    if rv32 {
        ram.pte(root, pte_size, pointer(leaf));
        hart.csr.satp = (1 << 31) | (root as u64 >> 12);
    } else {
        ram.pte(root, pte_size, pointer(middle));
        ram.pte(middle, pte_size, pointer(leaf));
        hart.csr.satp = (8 << 60) | (root as u64 >> 12);
    }
    hart.regs[2] = 0x1000;
    hart.regs[3] = if miss { 0x41000 } else { 0x2000 };
    ram.pte(leaf, pte_size, entry(0, 0x4b)); // V/R/X/A
    ram.pte(leaf + pte_size, pte_size, entry(0x1000, 0xc7)); // V/R/W/A/D
    ram.pte(
        leaf + (hart.regs[3] as usize >> 12) * pte_size,
        pte_size,
        entry(0x2000, 0xc7),
    );
    ram.code(
        0,
        &[
            load(4, 2, 0),
            load(5, 3, 0),
            xor(4, 4, 5),
            store(2, 4, 2),
            jal(-16),
        ],
    );
}

const CRC_DATA: usize = 0x2000;
const CRC_BYTES: usize = 64 * 1024;
const CRC_POLY: u32 = 0xedb8_8320;

fn crc_bits(mut crc: u32) -> u32 {
    for _ in 0..8 {
        crc = (crc >> 1) ^ (CRC_POLY & 0u32.wrapping_sub(crc & 1));
    }
    crc
}

fn prepare_crc32(hart: &mut Hart, ram: &mut Ram) {
    let table = 0x1000;
    for byte in 0..256 {
        ram.word(table + byte * 4, crc_bits(byte as u32));
    }
    for (index, byte) in ram.0[CRC_DATA..CRC_DATA + CRC_BYTES].iter_mut().enumerate() {
        *byte = (index as u32 ^ (index as u32 >> 6)).wrapping_mul(173) as u8;
    }
    hart.regs[1] = CRC_DATA as u64;
    hart.regs[2] = (CRC_DATA + CRC_BYTES) as u64;
    hart.regs[3] = hart.regs[1];
    hart.regs[4] = u32::MAX as u64;
    hart.regs[5] = table as u64;
    hart.regs[10] = u32::MAX as u64;
    ram.code(
        0,
        &[
            imm(0x03, 6, 4, 3, 0), // lbu
            xor(6, 4, 6),
            imm(0x13, 6, 7, 6, 255),
            imm(0x13, 6, 1, 6, 2),
            reg(0x33, 6, 0, 5, 6, 0),
            imm(0x03, 6, 6, 6, 0), // lwu from the CRC table
            imm(0x13, 4, 5, 4, 8),
            xor(4, 4, 6),
            addi(3, 3, 1),
            branch(1, 3, 2, -36),
            imm(0x13, 8, 4, 4, -1), // retain the completed checksum
            addi(3, 1, 0),
            addi(4, 10, 0),
            jal(-52),
        ],
    );
}

const CASES: &[&str] = &[
    "long-block",
    "block-transitions",
    "conditional",
    "indirect",
    "load-store",
    "working-set-8m",
    "block-cache-conflict",
    "block-cache-miss",
    "sv32-tlb-hit",
    "sv32-tlb-miss",
    "sv39-tlb-hit",
    "sv39-tlb-miss",
    "pmp",
    "compressed",
    "atomic",
    "softfloat",
    "self-modifying",
    "xorshift-checksum",
    "crc32",
];

fn setup(name: &str) -> (Hart, Ram) {
    let config = if name.starts_with("sv32") {
        Config::rv32gc()
    } else {
        Config::rv64gc()
    };
    let mut hart = Hart::with_config(0, 0, config);
    let mut ram = Ram(vec![
        0;
        if name == "working-set-8m" {
            9 << 20
        } else {
            2 << 20
        }
    ]);
    match name {
        "long-block" => {
            for i in 0..31 {
                let rd = 1 + (i % 8);
                ram.word(i as usize * 4, addi(rd, rd, (i + 1) as i32));
            }
            ram.word(124, jal(-124));
        }
        "block-transitions" | "block-cache-conflict" | "block-cache-miss" => {
            let (count, stride): (i32, i32) = match name {
                "block-transitions" => (16, 32),
                // Aliases a single slot in the original direct-mapped cache.
                "block-cache-conflict" => (16, 16_384),
                // The cycle exceeds the capacity of either cache.
                "block-cache-miss" => (16_384, 8),
                _ => unreachable!(),
            };
            for i in 0..count {
                let rd = 1 + (i as u32 % 8);
                let next = if i == count - 1 { -i * stride } else { stride };
                ram.code(
                    (i * stride) as usize,
                    &[addi(rd, rd, 1 + i % 127), jal(next - 4)],
                );
            }
        }
        "conditional" => ram.code(
            0,
            &[
                addi(1, 1, 1),
                imm(0x13, 2, 7, 1, 1),
                branch(0, 2, 0, 8),
                addi(3, 3, 1),
                jal(-16),
            ],
        ),
        "indirect" => {
            hart.regs[2] = 16;
            ram.code(0, &[addi(1, 1, 1), imm(0x67, 0, 0, 2, 0)]);
            ram.code(16, &[addi(3, 3, 3), imm(0x67, 0, 0, 0, 0)]);
        }
        "load-store" | "pmp" => {
            if name == "pmp" {
                permit_ram(&mut hart);
            }
            hart.regs[2] = 0x1000;
            ram.code(0, &[load(1, 2, 0), addi(1, 1, 3), store(2, 1, 2), jal(-12)]);
        }
        "working-set-8m" => {
            hart.regs[2] = 4096;
            hart.regs[3] = 4096;
            hart.regs[4] = 4096 + (8 << 20);
            for addr in (4096..hart.regs[4] as usize).step_by(64) {
                ram.word(addr, addr as u32);
            }
            ram.code(
                0,
                &[
                    load(1, 2, 0),
                    addi(1, 1, 1),
                    store(2, 1, 2),
                    addi(2, 2, 64),
                    branch(1, 2, 4, -16),
                    addi(2, 3, 0),
                    jal(-24),
                ],
            );
        }
        "sv32-tlb-hit" | "sv32-tlb-miss" | "sv39-tlb-hit" | "sv39-tlb-miss" => virtual_memory(
            &mut hart,
            &mut ram,
            name.starts_with("sv32"),
            name.ends_with("miss"),
        ),
        "compressed" => {
            for (addr, insn) in [(0, 0x0085u16), (2, 0x0189), (4, 0xbff5)] {
                // c.addi x1,1 / c.addi x3,2 / c.j -4.
                ram.bytes(addr, &insn.to_le_bytes()).unwrap();
            }
        }
        "atomic" => {
            hart.regs[2] = 0x1000;
            hart.regs[3] = 3;
            ram.code(0, &[reg(0x2f, 1, 2, 2, 3, 0), jal(-4)]); // amoadd.w
        }
        "softfloat" => {
            hart.fregs[1] = 0xffff_ffff_3f80_0000;
            hart.fregs[2] = 0xffff_ffff_3e00_0000;
            ram.code(
                0,
                &[reg(0x53, 1, 0, 1, 2, 0), reg(0x53, 1, 0, 1, 2, 4), jal(-8)],
            ); // fadd.s / fsub.s (RNE), keeping the operands finite and nonzero.
        }
        "self-modifying" => {
            hart.regs[1] = addi(5, 5, 3) as u64;
            hart.regs[2] = 16;
            hart.regs[3] = 1 << 21;
            ram.code(
                0,
                &[
                    store(2, 1, 2),
                    0x0000_100f,
                    xor(1, 1, 3),
                    jal(4),
                    addi(5, 5, 1),
                    jal(-20),
                ],
            );
        }
        "crc32" => prepare_crc32(&mut hart, &mut ram),
        "xorshift-checksum" => {
            // xorshift64 (13, 7, 17), streaming words through a 4 KiB ring
            // and folding a shifted word into a rolling checksum.
            hart.regs[1] = 0x3141_5926_5358_9793;
            hart.regs[3] = 0x1000;
            hart.regs[4] = 0x2000;
            hart.regs[5] = 0x1000;
            ram.code(
                0,
                &[
                    imm(0x13, 2, 1, 1, 13),
                    xor(1, 1, 2),
                    imm(0x13, 2, 5, 1, 7),
                    xor(1, 1, 2),
                    imm(0x13, 2, 1, 1, 17),
                    xor(1, 1, 2),
                    store(3, 1, 3),
                    imm(0x13, 2, 5, 1, 32),
                    reg(0x33, 6, 0, 6, 2, 0),
                    xor(6, 6, 1),
                    addi(3, 3, 8),
                    branch(1, 3, 4, -44),
                    addi(3, 5, 0),
                    jal(-52),
                ],
            );
        }
        _ => unreachable!("unknown workload {name}"),
    }
    (hart, ram)
}

fn main() {
    let mut args = env::args().skip(1);
    let budget = args
        .next()
        .map(|value| value.parse::<u64>().expect("instruction budget"))
        .unwrap_or(10_000_000);
    assert!(budget > 0);
    let filters: Vec<_> = args.collect();
    assert!(
        filters.iter().all(|name| CASES.contains(&name.as_str())),
        "unknown workload"
    );
    for &name in CASES {
        if !filters.is_empty() && !filters.iter().any(|filter| filter == name) {
            continue;
        }
        let (mut hart, mut ram) = setup(name);
        let begin = Instant::now();
        let result = hart.run(&mut ram, budget);
        let elapsed = begin.elapsed().as_secs_f64();
        assert_eq!(
            result.exit, None,
            "{name} at {:x}, trap {:x}",
            hart.pc, hart.csr.mcause
        );
        assert_eq!(result.steps, budget, "{name}");
        if name == "crc32" && budget > CRC_BYTES as u64 * 10 {
            let data = &ram.0[CRC_DATA..CRC_DATA + CRC_BYTES];
            let expected = !data
                .iter()
                .fold(u32::MAX, |crc, &byte| crc_bits(crc ^ byte as u32));
            assert_eq!(hart.regs[8] as u32, expected, "guest CRC-32");
        }
        println!(
            "{name}: {:.2} MIPS ({} steps in {elapsed:.3}s)",
            result.steps as f64 / elapsed / 1e6,
            result.steps
        );
    }
}
