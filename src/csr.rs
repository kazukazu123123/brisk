//! CSR state: M-mode, S-mode (a masked view of the shared mstatus
//! fields plus its own trap/satp registers), PMP, and the F/D
//! floating-point CSRs. Addresses and bit positions follow the
//! privileged specification.

pub mod addr {
    pub const FFLAGS: u16 = 0x001;
    pub const FRM: u16 = 0x002;
    pub const FCSR: u16 = 0x003;
    pub const SSTATUS: u16 = 0x100;
    pub const SIE: u16 = 0x104;
    pub const STVEC: u16 = 0x105;
    pub const SCOUNTEREN: u16 = 0x106;
    /// Supervisor environment configuration (WARL zero here).
    pub const SENVCFG: u16 = 0x10a;
    pub const SSCRATCH: u16 = 0x140;
    pub const SEPC: u16 = 0x141;
    pub const SCAUSE: u16 = 0x142;
    pub const STVAL: u16 = 0x143;
    pub const SIP: u16 = 0x144;
    pub const SATP: u16 = 0x180;
    /// Sdtrig debug trigger context (WARL zero; no triggers).
    pub const SCONTEXT: u16 = 0x5a8;
    pub const MSTATUS: u16 = 0x300;
    pub const MISA: u16 = 0x301;
    pub const MEDELEG: u16 = 0x302;
    pub const MIDELEG: u16 = 0x303;
    pub const MIE: u16 = 0x304;
    pub const MTVEC: u16 = 0x305;
    pub const MCOUNTEREN: u16 = 0x306;
    pub const MENVCFG: u16 = 0x30a;
    /// RV32-only high half of mstatus (MBE/SBE; reads zero here).
    pub const MSTATUSH: u16 = 0x310;
    /// RV32-only high half of menvcfg (WARL zero, like menvcfg).
    pub const MENVCFGH: u16 = 0x31a;
    pub const MCOUNTINHIBIT: u16 = 0x320;
    pub const PMPCFG0: u16 = 0x3a0;
    /// RV32-only: entries 4-7 (on RV64 they live in pmpcfg0's
    /// upper half and this address is illegal).
    pub const PMPCFG1: u16 = 0x3a1;
    pub const PMPCFG2: u16 = 0x3a2;
    /// RV32-only: entries 12-15.
    pub const PMPCFG3: u16 = 0x3a3;
    pub const PMPADDR0: u16 = 0x3b0; // ..= 0x3bf (16 entries)
    // Sdtrig debug trigger CSRs. No triggers are implemented:
    // tselect selects the single slot 0, whose tdata1.type reads 0
    // ("no trigger"), so software probing for triggers sees a
    // spec-defined empty implementation instead of trapping.
    pub const TSELECT: u16 = 0x7a0;
    pub const TDATA1: u16 = 0x7a1;
    pub const TDATA2: u16 = 0x7a2;
    pub const TCONTROL: u16 = 0x7a5;
    pub const MSCRATCH: u16 = 0x340;
    pub const MEPC: u16 = 0x341;
    pub const MCAUSE: u16 = 0x342;
    pub const MTVAL: u16 = 0x343;
    pub const MIP: u16 = 0x344;
    pub const MCYCLE: u16 = 0xb00;
    pub const MINSTRET: u16 = 0xb02;
    /// RV32-only high halves of the 64-bit counters.
    pub const MCYCLEH: u16 = 0xb80;
    pub const MINSTRETH: u16 = 0xb82;
    pub const CYCLE: u16 = 0xc00;
    pub const TIME: u16 = 0xc01;
    pub const INSTRET: u16 = 0xc02;
    pub const CYCLEH: u16 = 0xc80;
    pub const TIMEH: u16 = 0xc81;
    pub const INSTRETH: u16 = 0xc82;
    pub const MVENDORID: u16 = 0xf11;
    pub const MARCHID: u16 = 0xf12;
    pub const MIMPID: u16 = 0xf13;
    pub const MHARTID: u16 = 0xf14;
    /// Machine configuration pointer (reads zero: no config blob).
    pub const MCONFIGPTR: u16 = 0xf15;
}

// mstatus/sstatus fields. sstatus is a masked view of mstatus: the
// SIE/SPIE/SPP/SUM/MXR/FS bits are shared storage, SD is computed,
// and on RV64 UXL is read-only 2. mstatus additionally exposes
// MIE/MPIE/MPP/MPRV/TVM/TW/TSR and (RV64 only) read-only
// SXL=2/UXL=2. On RV32 there are no SXL/UXL fields and SD is
// bit 31.
pub const MSTATUS_SIE: u64 = 1 << 1;
pub const MSTATUS_MIE: u64 = 1 << 3;
pub const MSTATUS_SPIE: u64 = 1 << 5;
pub const MSTATUS_MPIE: u64 = 1 << 7;
pub const MSTATUS_SPP: u64 = 1 << 8;
pub const MSTATUS_MPP_SHIFT: u32 = 11;
pub const MSTATUS_MPP_MASK: u64 = 0x3 << MSTATUS_MPP_SHIFT;
pub const MSTATUS_FS_SHIFT: u32 = 13;
pub const MSTATUS_FS_MASK: u64 = 0x3 << MSTATUS_FS_SHIFT;
pub const MSTATUS_MPRV: u64 = 1 << 17;
pub const MSTATUS_SUM: u64 = 1 << 18;
pub const MSTATUS_MXR: u64 = 1 << 19;
pub const MSTATUS_TVM: u64 = 1 << 20;
pub const MSTATUS_TW: u64 = 1 << 21;
pub const MSTATUS_TSR: u64 = 1 << 22;
/// Read-only UXL=2 (RV64 user XLEN), bits 33:32 of sstatus/mstatus.
pub const MSTATUS_UXL: u64 = 2 << 32;
/// Read-only SXL=2 (RV64 supervisor XLEN), bits 35:34 of mstatus.
pub const MSTATUS_SXL: u64 = 2 << 34;
/// mstatus.SD (summary dirty), computed on read from FS; not stored.
/// Bit 63 on RV64; on RV32 SD is bit 31 of the 32-bit mstatus.
pub const MSTATUS_SD: u64 = 1 << 63;
pub const MSTATUS_SD32: u64 = 1 << 31;
/// Bits of mstatus writable when S-mode is enabled (the S fields are
/// dropped from the mask when it is not; see `Csrs::mstatus_writable`).
pub const MSTATUS_WRITABLE: u64 = MSTATUS_SIE
    | MSTATUS_MIE
    | MSTATUS_SPIE
    | MSTATUS_MPIE
    | MSTATUS_SPP
    | MSTATUS_MPP_MASK
    | MSTATUS_FS_MASK
    | MSTATUS_MPRV
    | MSTATUS_SUM
    | MSTATUS_MXR
    | MSTATUS_TVM
    | MSTATUS_TW
    | MSTATUS_TSR;
/// Shared fields visible/writable through sstatus.
pub const SSTATUS_MASK: u64 =
    MSTATUS_SIE | MSTATUS_SPIE | MSTATUS_SPP | MSTATUS_FS_MASK | MSTATUS_SUM | MSTATUS_MXR;
/// medeleg writable bits: the delegateable exceptions (all except
/// ecall-from-M and the reserved causes).
pub const MEDELEG_MASK: u64 = 0xb3ff;
/// mideleg writable bits: SSI/STI/SEI.
pub const MIDELEG_MASK: u64 = 0x222;

// Interrupt pending/enable bit positions (shared by mie and mip).
pub const IRQ_SSI: u64 = 1 << 1;
pub const IRQ_MSI: u64 = 1 << 3;
pub const IRQ_STI: u64 = 1 << 5;
pub const IRQ_MTI: u64 = 1 << 7;
pub const IRQ_SEI: u64 = 1 << 9;
pub const IRQ_MEI: u64 = 1 << 11;
pub const IRQ_ALL: u64 = IRQ_SSI | IRQ_MSI | IRQ_STI | IRQ_MTI | IRQ_SEI | IRQ_MEI;
/// mip bits software may write directly. MEIP/MTIP/MSIP are driven by
/// the host through `Hart::set_interrupt`.
pub const MIP_WRITABLE: u64 = IRQ_SSI | IRQ_STI | IRQ_SEI;

/// Default misa (the [`crate::Config::rv64gc`] preset): MXL=2
/// (RV64), extensions I, M, A, F, D, C, S, U. Each hart stores its
/// own misa value derived from its `Config`.
pub const MISA: u64 = (2u64 << 62)
    | (1 << 8)  // I
    | (1 << 12) // M
    | (1 << 0)  // A
    | (1 << 5)  // F
    | (1 << 3)  // D
    | (1 << 2)  // C
    | (1 << 18) // S
    | (1 << 20); // U

/// CSR file (M-mode, S-mode, PMP, FP).
#[derive(Clone, Debug)]
pub struct Csrs {
    pub mstatus: u64,
    pub mie: u64,
    /// Software-written mip bits (masked by [`MIP_WRITABLE`]).
    pub mip_sw: u64,
    /// Host-driven pending bits from `set_interrupt`.
    pub mip_ext: u64,
    pub mtvec: u64,
    pub mcounteren: u64,
    pub mcountinhibit: u64,
    pub mscratch: u64,
    pub mepc: u64,
    pub mcause: u64,
    pub mtval: u64,
    pub medeleg: u64,
    pub mideleg: u64,
    pub stvec: u64,
    pub scounteren: u64,
    pub sscratch: u64,
    pub sepc: u64,
    pub scause: u64,
    pub stval: u64,
    pub satp: u64,
    /// PMP config bytes packed eight entries per word regardless of
    /// XLEN: `pmpcfg[0]` holds entries 0-7, `pmpcfg[1]` entries
    /// 8-15, one cfg byte per entry, low entry in the low byte.
    /// The CSR mapping differs by XLEN (RV64: pmpcfg0/pmpcfg2 read
    /// the whole words; RV32: pmpcfg0-3 read 4 entries each).
    pub pmpcfg: [u64; 2],
    /// PMP address registers, each holding addr>>2 (54 bits on
    /// RV64, 30 bits on RV32 where physical addresses are 34 bits).
    pub pmpaddr: [u64; 16],
    /// Register width of the owning hart (32 or 64), set from its
    /// `Config`; drives CSR widths and RV32-only CSR existence.
    pub xlen: u8,
    /// Whether S-mode is enabled in the hart's `Config` (drives the
    /// WARL mapping of MPP/SPP and the mstatus writable mask).
    pub s_enabled: bool,
    /// Whether U-mode is enabled in the hart's `Config`.
    pub u_enabled: bool,
    /// Whether F is enabled (drives mstatus.FS existence).
    pub f_enabled: bool,
    /// Whether C is enabled (drives mepc/sepc low-bit masking).
    pub c_enabled: bool,
    pub mcycle: u64,
    pub minstret: u64,
    /// Host-maintained time CSR value.
    pub time: u64,
    pub hart_id: u64,
    /// Floating-point accrued exception flags (fflags, 5 bits).
    pub fflags: u32,
    /// Floating-point rounding mode (frm). Values 5..=7 are stored
    /// and read back; a dynamic-rounding FP instruction then traps
    /// illegal, per spec (frm is not WARL).
    pub frm: u32,
    /// misa value for this hart's configuration.
    pub misa: u64,
    /// Sdtrig tdata2 storage (the selected slot has no trigger, so
    /// the value is inert but reads back as written).
    pub tdata2: u64,
    /// Sdtrig tcontrol storage (mpte/mte bits only; inert with no
    /// triggers implemented).
    pub tcontrol: u64,
}

impl Csrs {
    pub fn new(hart_id: u64) -> Self {
        Csrs {
            // FS resets to Initial (1): the spec leaves the reset
            // value unspecified, and Initial lets FP code run out of
            // reset while FS=0 trapping stays testable.
            mstatus: 1 << MSTATUS_FS_SHIFT,
            mie: 0,
            mip_sw: 0,
            mip_ext: 0,
            mtvec: 0,
            mcounteren: 0,
            mcountinhibit: 0,
            mscratch: 0,
            mepc: 0,
            mcause: 0,
            mtval: 0,
            medeleg: 0,
            mideleg: 0,
            stvec: 0,
            scounteren: 0,
            sscratch: 0,
            sepc: 0,
            scause: 0,
            stval: 0,
            satp: 0,
            pmpcfg: [0; 2],
            pmpaddr: [0; 16],
            xlen: 64,
            s_enabled: true,
            u_enabled: true,
            f_enabled: true,
            c_enabled: true,
            mcycle: 0,
            minstret: 0,
            time: 0,
            hart_id,
            fflags: 0,
            frm: 0,
            misa: MISA,
            tdata2: 0,
            tcontrol: 0,
        }
    }

    /// Current mip value as seen by software.
    pub fn mip(&self) -> u64 {
        let all = if self.s_enabled {
            IRQ_ALL
        } else {
            IRQ_MSI | IRQ_MTI | IRQ_MEI
        };
        (self.mip_sw & MIP_WRITABLE & all) | (self.mip_ext & all)
    }

    /// WARL-normalize an MPP field value (2 bits) for this config:
    /// 0b10 is reserved and maps to U; S maps to U when S is
    /// disabled; U maps to S (or M when S is also disabled) when U
    /// is disabled.
    pub fn normalize_mpp(&self, bits: u64) -> u64 {
        match bits & 0x3 {
            3 => 3,
            1 if self.s_enabled => 1,
            // S with S disabled, and the reserved 0b10, both read as U.
            1 | 2 if self.u_enabled => 0,
            0 if self.u_enabled => 0,
            _ if self.s_enabled => 1,
            _ => 3,
        }
    }

    /// WARL-normalize the SPP bit: U (0) maps to S when U is disabled.
    pub fn normalize_spp(&self, spp: bool) -> bool {
        spp || !self.u_enabled
    }

    fn mstatus_writable(&self) -> u64 {
        let mut mask = MSTATUS_MIE | MSTATUS_MPIE | MSTATUS_MPP_MASK;
        if self.s_enabled {
            mask |= MSTATUS_SIE
                | MSTATUS_SPIE
                | MSTATUS_SPP
                | MSTATUS_SUM
                | MSTATUS_MXR
                | MSTATUS_TVM
                | MSTATUS_TSR;
        }
        // TW is writable whenever a mode below M exists.
        if self.s_enabled || self.u_enabled {
            mask |= MSTATUS_TW;
        }
        // MPRV exists only with U-mode.
        if self.u_enabled {
            mask |= MSTATUS_MPRV;
        }
        // FS is hardwired zero when neither F nor S is present.
        if self.f_enabled || self.s_enabled {
            mask |= MSTATUS_FS_MASK;
        }
        mask
    }

    /// Whether the owning hart is RV32.
    pub fn rv32(&self) -> bool {
        self.xlen == 32
    }

    fn sd(&self) -> u64 {
        // SD is computed: set exactly when FS is Dirty (there is no
        // XS/VS state in this core). Bit 63 on RV64, bit 31 on RV32.
        if self.mstatus & MSTATUS_FS_MASK == MSTATUS_FS_MASK {
            if self.rv32() {
                MSTATUS_SD32
            } else {
                MSTATUS_SD
            }
        } else {
            0
        }
    }

    /// Mask for mepc/sepc writes: bit 0 always zero, bit 1 too
    /// when C is disabled (IALIGN=32).
    pub fn epc_mask(&self) -> u64 {
        if self.c_enabled { !0x1 } else { !0x3 }
    }

    /// One PMP entry's cfg byte.
    pub fn pmp_cfg_byte(&self, entry: usize) -> u8 {
        (self.pmpcfg[entry / 8] >> (8 * (entry % 8))) as u8
    }

    /// Read a CSR. `None` means the CSR does not exist (illegal).
    /// On RV32 every CSR is 32 bits wide and the result is masked.
    pub fn read(&self, csr: u16) -> Option<u64> {
        let rv32 = self.rv32();
        let value = match csr {
            addr::MSTATUS => {
                (self.mstatus & !MSTATUS_SD)
                    | self.sd()
                    | if rv32 { 0 } else { MSTATUS_SXL | MSTATUS_UXL }
            }
            addr::SSTATUS => {
                (self.mstatus & SSTATUS_MASK) | self.sd() | if rv32 { 0 } else { MSTATUS_UXL }
            }
            // sie/sip are views of mie/mip restricted to the
            // mideleg-delegated SS/ST/SE bits; non-delegated bits
            // read as zero.
            addr::SIE => self.mie & self.mideleg,
            addr::SIP => self.mip() & self.mideleg,
            addr::STVEC => self.stvec,
            addr::SCOUNTEREN => self.scounteren,
            addr::SSCRATCH => self.sscratch,
            addr::SEPC => self.sepc,
            addr::SCAUSE => self.scause,
            addr::STVAL => self.stval,
            addr::SATP => self.satp,
            addr::MEDELEG if self.s_enabled => self.medeleg,
            addr::MIDELEG if self.s_enabled => self.mideleg,
            // menvcfg/menvcfgh/mstatush are WARL read-as-zero (no
            // Sstc, little-endian only); writes are ignored in
            // `write`. The high halves exist only on RV32.
            addr::MENVCFG if self.u_enabled => 0,
            addr::SENVCFG => 0,
            addr::MENVCFGH if rv32 && self.u_enabled => 0,
            addr::MSTATUSH if rv32 => 0,
            // pmpcfg CSR mapping: RV64 reads 8 entries per CSR
            // (pmpcfg0/pmpcfg2; pmpcfg1/pmpcfg3 do not exist), RV32
            // reads 4 entries per CSR (pmpcfg0-3).
            addr::PMPCFG0 => self.pmpcfg[0],
            addr::PMPCFG1 if rv32 => self.pmpcfg[0] >> 32,
            addr::PMPCFG2 => self.pmpcfg[1],
            addr::PMPCFG3 if rv32 => self.pmpcfg[1] >> 32,
            c if (addr::PMPADDR0..addr::PMPADDR0 + 16).contains(&c) => {
                self.pmpaddr[(c - addr::PMPADDR0) as usize]
            }
            addr::FFLAGS => self.fflags as u64,
            addr::FRM => self.frm as u64,
            addr::FCSR => ((self.frm as u64) << 5) | self.fflags as u64,
            addr::MISA => self.misa,
            addr::MIE => self.mie,
            addr::MTVEC => self.mtvec,
            addr::MCOUNTEREN if self.u_enabled => self.mcounteren,
            addr::MCOUNTINHIBIT => self.mcountinhibit,
            addr::MSCRATCH => self.mscratch,
            addr::MEPC => self.mepc,
            addr::MCAUSE => self.mcause,
            addr::MTVAL => self.mtval,
            addr::MIP => self.mip(),
            addr::MCYCLE | addr::CYCLE => self.mcycle,
            addr::MINSTRET | addr::INSTRET => self.minstret,
            addr::TIME => self.time,
            // High counter halves exist only on RV32.
            addr::MCYCLEH | addr::CYCLEH if rv32 => self.mcycle >> 32,
            addr::MINSTRETH | addr::INSTRETH if rv32 => self.minstret >> 32,
            addr::TIMEH if rv32 => self.time >> 32,
            // Sdtrig stub: tselect is hard-wired to slot 0 and
            // tdata1 reads type 0 (no trigger); tdata2/tcontrol are
            // plain WARL storage. scontext is WARL zero.
            addr::TSELECT => 0,
            addr::TDATA1 => 0,
            addr::TDATA2 => self.tdata2,
            addr::TCONTROL => self.tcontrol,
            addr::SCONTEXT => 0,
            addr::MVENDORID | addr::MARCHID | addr::MIMPID | addr::MCONFIGPTR => 0,
            addr::MHARTID => self.hart_id,
            _ => return None,
        };
        Some(if rv32 { value & 0xffff_ffff } else { value })
    }

    /// Write a CSR. Returns false if the CSR does not exist or is
    /// read-only in a way software must not write (misa and the ID
    /// registers silently ignore writes per spec WARL behaviour, but
    /// the read-only address encoding check happens in the caller).
    pub fn write(&mut self, csr: u16, value: u64) -> bool {
        let rv32 = self.rv32();
        // CSRs are XLEN wide; on RV32 the upper half of a write is
        // dropped (software already holds 32-bit values, this also
        // covers csrrs/csrrc merging and host pokes).
        let value = if rv32 { value & 0xffff_ffff } else { value };
        match csr {
            addr::MSTATUS => {
                self.mstatus = value & self.mstatus_writable();
                let mpp =
                    self.normalize_mpp((self.mstatus & MSTATUS_MPP_MASK) >> MSTATUS_MPP_SHIFT);
                self.mstatus = (self.mstatus & !MSTATUS_MPP_MASK) | (mpp << MSTATUS_MPP_SHIFT);
                if !self.normalize_spp(self.mstatus & MSTATUS_SPP != 0) {
                    self.mstatus &= !MSTATUS_SPP;
                } else if self.s_enabled {
                    self.mstatus |= MSTATUS_SPP;
                }
            }
            addr::SSTATUS => {
                // Update only the shared fields.
                let shared = value & SSTATUS_MASK;
                self.mstatus = (self.mstatus & !SSTATUS_MASK) | shared;
                if self.normalize_spp(shared & MSTATUS_SPP != 0) {
                    self.mstatus |= MSTATUS_SPP;
                } else {
                    self.mstatus &= !MSTATUS_SPP;
                }
            }
            addr::SIE => {
                // Only delegated bits of mie are writable via sie.
                self.mie = (self.mie & !self.mideleg) | (value & self.mideleg);
            }
            addr::SIP => {
                // Only SSIP is writable via sip, and only where
                // delegated; STIP/SEIP are read-only in sip.
                if self.mideleg & IRQ_SSI != 0 {
                    self.mip_sw = (self.mip_sw & !IRQ_SSI) | (value & IRQ_SSI);
                }
            }
            addr::STVEC => self.stvec = value & !0x2, // mode 2/3 -> direct
            addr::SCOUNTEREN => self.scounteren = value & 0x7,
            addr::SSCRATCH => self.sscratch = value,
            addr::SEPC => self.sepc = value & self.epc_mask(),
            addr::SCAUSE => self.scause = value,
            addr::STVAL => self.stval = value,
            addr::SATP => {
                if rv32 {
                    // Sv32: MODE is bit 31 (0=Bare, 1=Sv32); both
                    // values are supported, ASID/PPN stored as-is.
                    self.satp = value;
                } else {
                    // MODE (bits 63:60): only Bare (0) and Sv39 (8)
                    // are supported; writing any other MODE leaves
                    // satp completely unchanged, per spec.
                    let mode = value >> 60;
                    if mode == 0 || mode == 8 {
                        self.satp = value;
                    }
                }
            }
            addr::MEDELEG if self.s_enabled => self.medeleg = value & MEDELEG_MASK,
            addr::MIDELEG if self.s_enabled => self.mideleg = value & MIDELEG_MASK,
            addr::MENVCFG if self.u_enabled => {} // WARL zero
            addr::SENVCFG => {}                   // WARL zero
            addr::MENVCFGH if rv32 && self.u_enabled => {}
            addr::MSTATUSH if rv32 => {}
            // pmpcfg writes cover 8 entries on RV64, 4 on RV32 (see
            // the mapping note in `read`).
            addr::PMPCFG0 => self.write_pmpcfg(0, if rv32 { 4 } else { 8 }, value),
            addr::PMPCFG1 if rv32 => self.write_pmpcfg(4, 4, value),
            addr::PMPCFG2 => self.write_pmpcfg(8, if rv32 { 4 } else { 8 }, value),
            addr::PMPCFG3 if rv32 => self.write_pmpcfg(12, 4, value),
            c if (addr::PMPADDR0..addr::PMPADDR0 + 16).contains(&c) => {
                let i = (c - addr::PMPADDR0) as usize;
                // A locked entry's addr is frozen until reset; so is
                // pmpaddr[i-1] when entry i is a locked TOR entry
                // (it forms that entry's lower bound).
                let locked = self.pmp_cfg_byte(i) & 0x80 != 0;
                let next_locked_tor = i + 1 < 16 && {
                    let cfg = self.pmp_cfg_byte(i + 1);
                    cfg & 0x80 != 0 && (cfg >> 3) & 0x3 == 1
                };
                if !locked && !next_locked_tor {
                    // addr>>2: 54 bits on RV64, 30 on RV32 (34-bit
                    // physical addresses).
                    let bits = if rv32 { 30 } else { 54 };
                    self.pmpaddr[i] = value & ((1u64 << bits) - 1);
                }
            }
            addr::MISA => {}
            addr::MIE => {
                self.mie = value
                    & if self.s_enabled {
                        IRQ_ALL
                    } else {
                        IRQ_MSI | IRQ_MTI | IRQ_MEI
                    }
            }
            addr::MTVEC => self.mtvec = value & !0x2, // mode 2/3 reserved -> direct
            addr::MCOUNTEREN if self.u_enabled => self.mcounteren = value & 0x7,
            addr::MCOUNTINHIBIT => self.mcountinhibit = value & 0x5,
            addr::MSCRATCH => self.mscratch = value,
            addr::MEPC => self.mepc = value & self.epc_mask(),
            addr::MCAUSE => self.mcause = value,
            addr::MTVAL => self.mtval = value,
            addr::MIP => self.mip_sw = value & MIP_WRITABLE,
            addr::FFLAGS => self.fflags = (value & 0x1f) as u32,
            addr::FRM => self.frm = (value & 0x7) as u32,
            addr::FCSR => {
                self.fflags = (value & 0x1f) as u32;
                self.frm = ((value >> 5) & 0x7) as u32;
            }
            addr::MCYCLE => {
                // On RV32 this writes only the low half; mcycleh
                // writes the high half.
                self.mcycle = if rv32 {
                    (self.mcycle & !0xffff_ffff) | value
                } else {
                    value
                };
            }
            addr::MINSTRET => {
                self.minstret = if rv32 {
                    (self.minstret & !0xffff_ffff) | value
                } else {
                    value
                };
            }
            // Sdtrig stub writes never trap: tselect/tdata1 are
            // WARL-ignored (only slot 0, type 0 exists), tdata2 and
            // tcontrol (mpte/mte) store, scontext is WARL zero.
            addr::TSELECT | addr::TDATA1 | addr::SCONTEXT => {}
            addr::TDATA2 => self.tdata2 = value,
            addr::TCONTROL => self.tcontrol = value & 0x88,
            addr::MCYCLEH if rv32 => {
                self.mcycle = (self.mcycle & 0xffff_ffff) | (value << 32);
            }
            addr::MINSTRETH if rv32 => {
                self.minstret = (self.minstret & 0xffff_ffff) | (value << 32);
            }
            _ => return false,
        }
        true
    }

    /// Write `count` pmpcfg entry bytes starting at entry `first`
    /// (8 entries per CSR on RV64, 4 on RV32). Locked entries keep
    /// their cfg byte; other bytes in the same CSR stay writable.
    /// Reserved cfg bits 6:5 read as zero.
    fn write_pmpcfg(&mut self, first: usize, count: usize, value: u64) {
        for i in 0..count {
            let entry = first + i;
            let old_byte = self.pmp_cfg_byte(entry);
            if old_byte & 0x80 != 0 {
                continue; // locked until reset
            }
            let mut byte = ((value >> (8 * i)) as u8) & 0x9f;
            if byte & 0x3 == 0x2 {
                byte &= !0x2; // R=0,W=1 is reserved; legalize to no access
            }
            let shift = 8 * (entry % 8);
            self.pmpcfg[entry / 8] =
                (self.pmpcfg[entry / 8] & !(0xffu64 << shift)) | ((byte as u64) << shift);
        }
    }
}
