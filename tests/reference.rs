//! Optional differential test against QEMU linux-user, for RV32 and RV64.
//! See PERFORMANCE.md for invocation. The guest ELF uses no C runtime.

#![cfg(unix)]

use std::{env, fs, os::unix::fs::PermissionsExt, process::Command};

use brisk::{Bus, BusError, Config, Exit, Hart};

const BASE: u64 = 0x10000;
const ENTRY: u64 = 0x11000;
const DATA: u64 = 0x18000;
const SNAPSHOT: u64 = 0x19000;
const ECALL: u32 = 0x73;

struct Ram(Vec<u8>);

impl Bus for Ram {
    fn read(&mut self, _: u64, _: u8) -> Result<u64, BusError> {
        Err(BusError::AccessFault)
    }

    fn write(&mut self, _: u64, _: u8, _: u64) -> Result<(), BusError> {
        Err(BusError::AccessFault)
    }

    fn ram(&mut self) -> Option<(&mut [u8], u64)> {
        Some((&mut self.0, BASE))
    }
}

fn i(op: u32, rd: u32, f3: u32, a: u32, imm: u32) -> u32 {
    op | (rd << 7) | (f3 << 12) | (a << 15) | ((imm & 0xfff) << 20)
}

fn r(op: u32, rd: u32, f3: u32, a: u32, b: u32, f7: u32) -> u32 {
    op | (rd << 7) | (f3 << 12) | (a << 15) | (b << 20) | (f7 << 25)
}

fn store(f3: u32, a: u32, b: u32, off: u32) -> u32 {
    r(0x23, off & 31, f3, a, b, off >> 5)
}

fn branch_equal(a: u32, b: u32) -> u32 {
    r(0x63, 8, 0, a, b, 0) // beq +8
}

fn guest(rv32: bool) -> Vec<u8> {
    let mut code = Vec::new();
    let mut emit = |word: u32| code.extend_from_slice(&word.to_le_bytes());
    for rd in 1..31 {
        emit(i(0x13, rd, 0, 0, rd * 179));
    }
    emit(DATA as u32 | (29 << 7) | 0x37);
    emit(0x3f00_0e37); // lui x28, 0x3f000: +0.5 as an f32 bit pattern
    emit(r(0x53, 0, 0, 28, 0, 0x78)); // fmv.w.x f0, x28
    emit(r(0x53, 1, 0, 0, 0, 0)); // fadd.s f1, f0, f0
    emit(r(0x53, 28, 0, 1, 0, 0x70)); // fmv.x.w x28, f1

    // A backwards conditional branch plus a counter update.
    emit(i(0x13, 26, 0, 0, 117));
    emit(i(0x13, 26, 0, 26, 0xfff));
    emit(0xfe0d_1ee3); // bne x26, x0, -4

    let mut seed = 0x8b6c_f135_24ab_e079u64;
    for n in 0..1536 {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        let rd = (seed % 24) as u32 + 1;
        let a = ((seed >> 9) % 25) as u32;
        let b = ((seed >> 17) % 25) as u32;
        let imm = (seed >> 33) as u32 & 0xfff;
        let word = match n % 19 {
            0 => i(0x13, rd, 0, a, imm),
            1 => i(0x13, rd, 4, a, imm),
            2 => i(0x13, rd, 5, a, (imm & if rv32 { 31 } else { 63 }) | 0x400),
            3 => i(0x13, rd, 1, a, imm & if rv32 { 31 } else { 63 }),
            4 => r(0x33, rd, 0, a, b, 1),    // mul
            5 => r(0x33, rd, 0, a, b, 0x20), // sub
            6 => r(0x33, rd, imm & 7, a, b, 0),
            7 => store(0, 29, b, imm & 0x1ff),
            8 => i(0x03, rd, if imm & 1 == 0 { 0 } else { 4 }, 29, imm & 0x1ff),
            9 => store(1, 29, b, imm & 0x1fe),
            10 => i(0x03, rd, if imm & 1 == 0 { 1 } else { 5 }, 29, imm & 0x1fe),
            11 => store(if rv32 { 2 } else { 3 }, 29, b, imm & 0x1f8),
            12 => i(0x03, rd, if rv32 { 2 } else { 3 }, 29, imm & 0x1f8),
            13 => {
                for word in [branch_equal(a, b), i(0x13, rd, 0, rd, 1)] {
                    code.extend_from_slice(&word.to_le_bytes());
                }
                continue;
            }
            14 => {
                let c_addi = 0x0001 | ((rd as u16) << 7) | ((imm as u16 & 31) << 2) | (1 << 12);
                code.extend_from_slice(&c_addi.to_le_bytes());
                continue;
            }
            15 => {
                // JALR reads the old source even when the link uses that register.
                code.extend_from_slice(&0x0000_0d97u32.to_le_bytes()); // auipc x27, 0
                code.extend_from_slice(&i(0x67, 27, 0, 27, 12).to_le_bytes());
                i(0x13, rd, 0, a, 1) // skipped
            }
            16 => r(0x2f, rd, 2, 29, b, 0), // amoadd.w
            17 => i(0x13, rd, 6, a, imm),
            _ => i(0x13, rd, 7, a, imm),
        };
        code.extend_from_slice(&word.to_le_bytes());
    }

    let mut emit = |word: u32| code.extend_from_slice(&word.to_le_bytes());
    emit(SNAPSHOT as u32 | (31 << 7) | 0x37);
    let (width, f3) = if rv32 { (4, 2) } else { (8, 3) };
    for reg in 0..32 {
        emit(store(f3, 31, reg, reg * width));
    }
    emit(i(0x13, 10, 0, 0, 1)); // stdout
    emit(i(0x13, 11, 0, 31, 0)); // snapshot
    emit(i(0x13, 12, 0, 0, width * 32));
    emit(i(0x13, 17, 0, 0, 64)); // Linux write
    emit(ECALL);
    emit(i(0x13, 10, 0, 0, 1));
    emit(i(0x13, 11, 0, 29, 0)); // data written by the workload
    emit(i(0x13, 12, 0, 0, 512));
    emit(ECALL);
    emit(i(0x13, 10, 0, 0, 0));
    emit(i(0x13, 17, 0, 0, 93)); // Linux exit
    emit(ECALL);
    code
}

fn elf(rv32: bool, code: &[u8]) -> Vec<u8> {
    let mut image = vec![0; 0xa000];
    let entry = (ENTRY - BASE) as usize;
    image[entry..entry + code.len()].copy_from_slice(code);
    image[..7].copy_from_slice(&[0x7f, b'E', b'L', b'F', if rv32 { 1 } else { 2 }, 1, 1]);
    let size = image.len() as u64;
    let mut field = |off: usize, len: usize, value: u64| {
        image[off..off + len].copy_from_slice(&value.to_le_bytes()[..len]);
    };
    field(16, 2, 2); // ET_EXEC
    field(18, 2, 243); // EM_RISCV
    field(20, 4, 1);
    if rv32 {
        field(24, 4, ENTRY);
        field(28, 4, 52); // program header offset
        field(36, 4, 5); // RVC, double-float ABI
        field(40, 2, 52); // ELF header size
        field(42, 2, 32); // program header size
        field(44, 2, 1);
        field(52, 4, 1); // PT_LOAD
        field(60, 4, BASE);
        field(64, 4, BASE);
        field(68, 4, size);
        field(72, 4, size);
        field(76, 4, 7); // RWX
        field(80, 4, 4096);
    } else {
        field(24, 8, ENTRY);
        field(32, 8, 64);
        field(48, 4, 5);
        field(52, 2, 64);
        field(54, 2, 56);
        field(56, 2, 1);
        field(64, 4, 1);
        field(68, 4, 7);
        field(80, 8, BASE);
        field(88, 8, BASE);
        field(96, 8, size);
        field(104, 8, size);
        field(112, 8, 4096);
    }
    image
}

#[test]
#[ignore = "requires QEMU linux-user (qemu-riscv32 and qemu-riscv64)"]
fn integer_and_memory_state_matches_qemu() {
    for (rv32, config, variable, default) in [
        (true, Config::rv32gc(), "QEMU_RISCV32", "qemu-riscv32"),
        (false, Config::rv64gc(), "QEMU_RISCV64", "qemu-riscv64"),
    ] {
        let image = elf(rv32, &guest(rv32));
        let file = env::temp_dir().join(format!("brisk-{default}-{}.elf", std::process::id()));
        fs::write(&file, &image).unwrap();
        fs::set_permissions(&file, fs::Permissions::from_mode(0o700)).unwrap();
        let qemu = env::var_os(variable).unwrap_or_else(|| default.into());
        let reference = Command::new(qemu).arg(&file).output();
        fs::remove_file(&file).unwrap();
        let reference = reference.unwrap_or_else(|error| panic!("{default}: {error}"));
        assert!(
            reference.status.success(),
            "{default}: {} {}",
            reference.status,
            String::from_utf8_lossy(&reference.stderr)
        );

        let mut hart = Hart::with_config(0, ENTRY, config);
        let mut ram = Ram(image);
        let result = hart.run(&mut ram, 10_000);
        assert_eq!(result.exit, Some(Exit::Ecall), "{default} at {:x}", hart.pc);
        let offset = (SNAPSHOT - BASE) as usize;
        let stride = if rv32 { 4 } else { 8 };
        assert_eq!(reference.stdout.len(), 32 * stride + 512);
        let (registers, data) = reference.stdout.split_at(32 * stride);
        for (reg, expected) in registers.chunks_exact(stride).enumerate() {
            let start = offset + reg * stride;
            assert_eq!(&ram.0[start..start + stride], expected, "{default} x{reg}");
        }
        let data_start = (DATA - BASE) as usize;
        assert_eq!(&ram.0[data_start..data_start + 512], data, "{default} RAM");
    }
}
