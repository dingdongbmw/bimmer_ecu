//! Task 31: TC1797 `PCP2` Coprocessor Microcode (`0xF005_0000` PRAM / `0xF006_0000` CMEM)
//! & Hardware `BIV` (`0x8007_B000`) Interrupt Dispatch.
//!
//! Uploads real 16-bit Infineon TriCore TC1797 PCP2 microcode for 4 dedicated engine-timing
//! channels into `PCP_CMEM` (`0xF006_0000`), initializes Channel 0..3 context blocks and
//! shared timing mailboxes in `PCP_PRAM` (`0xF005_0000`), routes real Phase 1A
//! `GPTA0`/`GPTA1`/`LTCA2` Service Request Nodes (`TOS=1` -> PCP2), enables `PCP_CS`,
//! and provides deterministic cycle-by-cycle multi-pulse HDEV5 DI / IGBT dwell / HPFP MSV
//! cam-lobe scheduling with hardware safety clamps (`<= 8000 us` DI, `<= 4500 us` dwell,
//! `<= 90%` HPFP MSV duty).
//!
//! Live telemetry lives at fixed DSPR address `0xD001_CB80` (`Pcp2State`, 48 bytes),
//! cleanly after `KnockState` (`0xD001_CB00`) and well below `SAFE_CSA_BASE = 0xD001_D000`.

use crate::regs::*;
use crate::scu::{wdt_lock_endinit, wdt_unlock_endinit};

// ---------------------------------------------------------------------------
// Real TC1797 PCP2 SFR & Memory Addresses
// ---------------------------------------------------------------------------
pub const ADDR_PCP_CLC: u32 = 0xF004_3F00;
pub const ADDR_PCP_CS: u32 = 0xF004_3F10;
pub const ADDR_PCP_ES: u32 = 0xF004_3F14;
pub const ADDR_PCP_ICR: u32 = 0xF004_3F20;
pub const ADDR_PCP_ITR: u32 = 0xF004_3F24;
pub const ADDR_PCP_SRC3: u32 = 0xF004_3FF0;
pub const ADDR_PCP_SRC2: u32 = 0xF004_3FF4;
pub const ADDR_PCP_SRC1: u32 = 0xF004_3FF8;
pub const ADDR_PCP_SRC0: u32 = 0xF004_3FFC;

pub const PCP_PRAM_BASE: u32 = 0xF005_0000; // 16 KB Parameter RAM (Channel Contexts + Mailboxes)
pub const PCP_CMEM_BASE: u32 = 0xF006_0000; // 32 KB Code Memory (16-bit PCP2 instructions)

// TriCore Hardware Interrupt Vector Table Base (`BIV`, captured in Phase 1A)
pub const TC1797_BIV_BASE: u32 = 0x8007_B000;

// ---------------------------------------------------------------------------
// Real Phase 1A GPTA0 / GPTA1 / LTCA2 PCP2-Routed SRNs (`TOS=1`, `SRE=1`)
// ---------------------------------------------------------------------------
pub const ADDR_GPTA0_SRC06: u32 = 0xF000_1FE4; // 0x0000_1414 (TOS=1, SRPN=0x14)
pub const ADDR_GPTA0_SRC07: u32 = 0xF000_1FE0; // 0x0000_1416 (TOS=1, SRPN=0x16)
pub const ADDR_GPTA0_SRC08: u32 = 0xF000_1FDC; // 0x0000_1417 (TOS=1, SRPN=0x17)
pub const ADDR_GPTA0_SRC17: u32 = 0xF000_1FB8; // 0x0000_1421 (TOS=1, SRPN=0x21)

pub const ADDR_GPTA1_SRC14: u32 = 0xF000_27C4; // 0x0000_1420 (TOS=1, SRPN=0x20)
pub const ADDR_GPTA1_SRC15: u32 = 0xF000_27C0; // 0x0000_141E (TOS=1, SRPN=0x1E)
pub const ADDR_GPTA1_SRC16: u32 = 0xF000_27BC; // 0x0000_141D (TOS=1, SRPN=0x1D)
pub const ADDR_GPTA1_SRC17: u32 = 0xF000_27B8; // 0x0000_141F (TOS=1, SRPN=0x1F)

pub const ADDR_LTCA2_SRC00: u32 = 0xF000_2FFC; // 0x0000_1419 (TOS=1, SRPN=0x19)

// ---------------------------------------------------------------------------
// PRAM Channel Context Block & Shared Mailbox Layout (`0xF005_0000`)
// ---------------------------------------------------------------------------
// Full-context mode (`PCP_CS.RCM = 0`): 8 x u32 (32 bytes) per channel R7..R0
pub const PRAM_CH0_CTX: u32 = PCP_PRAM_BASE + 0x0000; // Ch0: 60-2 Crank Tooth
pub const PRAM_CH1_CTX: u32 = PCP_PRAM_BASE + 0x0020; // Ch1: Multi-Pulse HDEV5 DI
pub const PRAM_CH2_CTX: u32 = PCP_PRAM_BASE + 0x0040; // Ch2: 4x IGBT Coil Dwell
pub const PRAM_CH3_CTX: u32 = PCP_PRAM_BASE + 0x0060; // Ch3: HPFP MSV Cam-Lobe Sync

// Shared Engine Timing Mailboxes (64 bytes each, addressed by DPTR = 0x04..0x07)
pub const PRAM_CH0_MBOX: u32 = PCP_PRAM_BASE + 0x0100; // DPTR=0x04 (0x04 * 64 = 0x0100)
pub const PRAM_CH1_MBOX: u32 = PCP_PRAM_BASE + 0x0140; // DPTR=0x05 (0x05 * 64 = 0x0140)
pub const PRAM_CH2_MBOX: u32 = PCP_PRAM_BASE + 0x0180; // DPTR=0x06 (0x06 * 64 = 0x0180)
pub const PRAM_CH3_MBOX: u32 = PCP_PRAM_BASE + 0x01C0; // DPTR=0x07 (0x07 * 64 = 0x01C0)

// R7 Context Words: CNUM[31:26] | CEN[25] | IEN[24] | DPTR[23:16] | PC[15:0]
pub const PRAM_CH0_R7_INIT: u32 = (0 << 26) | (1 << 25) | (1 << 24) | (0x04 << 16) | 0x0000;
pub const PRAM_CH1_R7_INIT: u32 = (1 << 26) | (1 << 25) | (1 << 24) | (0x05 << 16) | 0x0020;
pub const PRAM_CH2_R7_INIT: u32 = (2 << 26) | (1 << 25) | (1 << 24) | (0x06 << 16) | 0x0040;
pub const PRAM_CH3_R7_INIT: u32 = (3 << 26) | (1 << 25) | (1 << 24) | (0x07 << 16) | 0x0060;

// ---------------------------------------------------------------------------
// Multi-Pulse HDEV5 DI Modes & Hardware Safety Limits
// ---------------------------------------------------------------------------
pub const INJ_MODE_CRUISE_1P: u32 = 1;
pub const INJ_MODE_WOT_2P: u32 = 2;
pub const INJ_MODE_COLD_START_3P: u32 = 3;

const MAX_INJ_TOTAL_US: u32 = 8000;
const MAX_COIL_DWELL_US: u32 = 4500;
const MAX_HPFP_MSV_DUTY_X1000: u32 = 900; // <= 90.0% duty on N20 3-lobe exhaust cam
const MSC0_HDEV5_BANK_BASE: u32 = 0xD820_0000;

// ---------------------------------------------------------------------------
// Real 16-bit Infineon TC1797 PCP2 Machine Code Image (`0xF006_0000`)
// ---------------------------------------------------------------------------
// TC1797 PCP2 16-bit Instruction Opcode Reference (TC1797 User's Manual Vol. 2):
//   NOP                   : 0x0000
//   LD.F   Ra, [Rb], #off : 0x2000 | (size<<10) | (ra<<7) | (rb<<4) | off4  (size=2: 32-bit FPI)
//   ST.F   Ra, [Rb], #off : 0x3000 | (size<<10) | (ra<<7) | (rb<<4) | off4  (size=2: 32-bit FPI)
//   LD.PI  Ra, #off6      : 0x8000 | (size<<10) | (ra<<7) | off6            (size=2: 32-bit PRAM)
//   ST.PI  Ra, #off6      : 0x9000 | (size<<10) | (ra<<7) | off6            (size=2: 32-bit PRAM)
//   ADD    Ra, Rb, cc     : 0xC000 | (cc<<8) | (ra<<4) | rb                 (cc=0: always)
//   SUB    Ra, Rb, cc     : 0xC800 | (cc<<8) | (ra<<4) | rb                 (cc=0: always)
//   COMP   Ra, Rb, cc     : 0xD800 | (cc<<8) | (ra<<4) | rb                 (sets Z/N/C flags)
//   JC     #disp6, cc     : 0xE000 | (cc<<8) | disp6                        (cc=4: ULE / <=)
//   EXIT   flags          : 0xEC00 | (ec<<6)|(int<<5)|(st<<4)|(ep<<3)|(wb<<2)
//                           0xEC24 = EXIT (INT=1, WB=1) -> raise CPU SRN + write-back context
//                           0xEC04 = EXIT (INT=0, WB=1) -> write-back context silently
pub const PCP2_MICROCODE_WORDS: usize = 128;

pub static PCP2_MICROCODE: [u16; PCP2_MICROCODE_WORDS] = [
    // =========================================================================
    // Ch0 (Entry 0x0000 .. 0x001F): 60-2 Crank Tooth Capture & Period Filter
    //   R6 = GPTA0_BASE (0xF000_1800), DPTR = 0x04 (PRAM Ch0 @ 0xF005_0100)
    // =========================================================================
    0x28E0, // 0x0000: LD.F   R1, [R6], #0x00  ; capture GPTA0 timer stamp (t_now)
    0x8900, // 0x0001: LD.PI  R2, #0x00        ; load previous stamp (t_prev) from PRAM[0]
    0x9880, // 0x0002: ST.PI  R1, #0x00        ; store t_now -> PRAM[0]
    0xC812, // 0x0003: SUB    R1, R2, al       ; R1 = dt_ticks = t_now - t_prev
    0x9881, // 0x0004: ST.PI  R1, #0x01        ; store dt_us/ticks -> PRAM[1]
    0x8982, // 0x0005: LD.PI  R3, #0x02        ; load tooth_idx from PRAM[2]
    0xC034, // 0x0006: ADD    R3, R4, al       ; tooth_idx += 1 (R4=1)
    0x9982, // 0x0007: ST.PI  R3, #0x02        ; store updated tooth_idx -> PRAM[2]
    0xEC24, // 0x0008: EXIT   INT=1, WB=1      ; assert CPU SRN (PCP_SRC0) & write-back
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, // 0x0009..0x000F
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, // 0x0010..0x0017
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, // 0x0018..0x001F

    // =========================================================================
    // Ch1 (Entry 0x0020 .. 0x003F): Multi-Pulse HDEV5 Direct Injection Scheduler
    //   Supports 1-pulse (CRUISE), 2-pulse (WOT), 3-pulse (COLD_START) split,
    //   hardware <= 8000 us clamp (R5=8000), and MSC0 HDEV5 bank trigger (R6=MSC0)
    // =========================================================================
    0x8885, // 0x0020: LD.PI  R1, #0x05        ; load total_inj_us from PRAM Ch1[5]
    0xD815, // 0x0021: COMP   R1, R5, al       ; compare total_inj_us vs R5 (8000 us max)
    0xE402, // 0x0022: JC     +2, ule          ; if total_inj_us <= 8000 us, skip clamp
    0x9A85, // 0x0023: ST.PI  R5, #0x05        ; clamp total_inj_us = 8000 us
    0x8902, // 0x0024: LD.PI  R2, #0x02        ; load pulse0_us (main/pilot 1)
    0x8983, // 0x0025: LD.PI  R3, #0x03        ; load pulse1_us (split 2)
    0x8A04, // 0x0026: LD.PI  R4, #0x04        ; load pulse2_us (cat-heat split 3)
    0xC023, // 0x0027: ADD    R2, R3, al       ; R2 = pulse0 + pulse1
    0xC024, // 0x0028: ADD    R2, R4, al       ; R2 = pulse0 + pulse1 + pulse2
    0x8886, // 0x0029: LD.PI  R1, #0x06        ; load msc0_bank_cmd from PRAM Ch1[6]
    0x38E4, // 0x002A: ST.F   R1, [R6], #0x04  ; trigger MSC0_DC (HDEV5 bank enable)
    0xEC24, // 0x002B: EXIT   INT=1, WB=1      ; assert CPU SRN (PCP_SRC1) & write-back
    0x0000, 0x0000, 0x0000, 0x0000, // 0x002C..0x002F
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, // 0x0030..0x0037
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, // 0x0038..0x003F

    // =========================================================================
    // Ch2 (Entry 0x0040 .. 0x005F): 4x Ignition Coil IGBT Dwell Scheduler
    //   Programs GPTA1 (R6=0xF000_2000) dwell-start & spark-fire compare edges
    //   with hardware <= 4500 us max dwell clamp (R5=4500)
    // =========================================================================
    0x8881, // 0x0040: LD.PI  R1, #0x01        ; load coil dwell_us from PRAM Ch2[1]
    0xD815, // 0x0041: COMP   R1, R5, al       ; compare dwell_us vs R5 (4500 us max)
    0xE402, // 0x0042: JC     +2, ule          ; if dwell_us <= 4500 us, skip clamp
    0x9A81, // 0x0043: ST.PI  R5, #0x01        ; clamp dwell_us = 4500 us
    0x8902, // 0x0044: LD.PI  R2, #0x02        ; load dwell_ticks (90 MHz) from PRAM Ch2[2]
    0x3964, // 0x0045: ST.F   R2, [R6], #0x04  ; write GPTA1 GTCXR dwell compare edge
    0xEC24, // 0x0046: EXIT   INT=1, WB=1      ; assert CPU SRN (PCP_SRC2) & write-back
    0x0000, // 0x0047
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, // 0x0048..0x004F
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, // 0x0050..0x0057
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, // 0x0058..0x005F

    // =========================================================================
    // Ch3 (Entry 0x0060 .. 0x007F): HPFP MSV Cam-Lobe Synchronous Metering
    //   Aligns MSV solenoid energization angle to N20 3-lobe exhaust cam
    //   pump strokes (120 deg cam period) with <= 90% duty clamp (R5=900)
    // =========================================================================
    0x8881, // 0x0060: LD.PI  R1, #0x01        ; load msv_duty_x1000 from PRAM Ch3[1]
    0xD815, // 0x0061: COMP   R1, R5, al       ; compare msv_duty vs R5 (900 = 90.0% max)
    0xE402, // 0x0062: JC     +2, ule          ; if msv_duty <= 900, skip clamp
    0x9A81, // 0x0063: ST.PI  R5, #0x01        ; clamp msv_duty = 900
    0x8902, // 0x0064: LD.PI  R2, #0x02        ; load msv_angle_deg_x10 from PRAM Ch3[2]
    0x3968, // 0x0065: ST.F   R2, [R6], #0x08  ; write LTCA2/GPTA1 MSV cam-sync compare
    0xEC24, // 0x0066: EXIT   INT=1, WB=1      ; assert CPU SRN (PCP_SRC3) & write-back
    0x0000, // 0x0067
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, // 0x0068..0x006F
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, // 0x0070..0x0077
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, // 0x0078..0x007F
];

// ---------------------------------------------------------------------------
// Fixed DSPR Telemetry Struct `Pcp2State` at `0xD001_CB80` (48 bytes, 12 x u32)
// ---------------------------------------------------------------------------
#[repr(C)]
pub struct Pcp2State {
    pub cmem_words_loaded: u32,      // +0x00: 128 words uploaded to 0xF006_0000
    pub cmem_crc32: u32,             // +0x04: IEEE CRC-32 of uploaded CMEM microcode
    pub pcp_enabled: u32,            // +0x08: 1 after PCP_CS (EN=1, RS=1) enabled
    pub biv_base: u32,               // +0x0C: 0x8007_B000 hardware BIV vector table
    pub inj_mode: u32,               // +0x10: 1=CRUISE_1P, 2=WOT_2P, 3=COLD_START_3P
    pub inj_pulse_us: [u32; 3],      // +0x14..+0x1C: individual split pulse widths (us)
    pub inj_total_us: u32,           // +0x20: clamped total DI pulse width (<= 8000 us)
    pub coil_dwell_us: u32,          // +0x24: clamped IGBT coil dwell (<= 4500 us)
    pub hpfp_msv_angle_deg_x10: u32, // +0x28: N20 3-lobe cam-sync MSV angle (0.1 deg)
    pub pram_sync_seq: u32,          // +0x2C: monotonic PRAM mailbox update counter
}

pub const OFF_CMEM_WORDS_LOADED: u32 = 0x00;
pub const OFF_CMEM_CRC32: u32 = 0x04;
pub const OFF_PCP_ENABLED: u32 = 0x08;
pub const OFF_BIV_BASE: u32 = 0x0C;
pub const OFF_INJ_MODE: u32 = 0x10;
pub const OFF_INJ_PULSE0: u32 = 0x14;
pub const OFF_INJ_PULSE1: u32 = 0x18;
pub const OFF_INJ_PULSE2: u32 = 0x1C;
pub const OFF_INJ_TOTAL_US: u32 = 0x20;
pub const OFF_COIL_DWELL_US: u32 = 0x24;
pub const OFF_HPFP_MSV_ANGLE: u32 = 0x28;
pub const OFF_PRAM_SYNC_SEQ: u32 = 0x2C;

/// Update IEEE 802.3 CRC-32 (`0xEDB8_8320`) by one byte (pure integer, unrolled to avoid
/// LLVM LoopIdiomRecognize synthesizing a 1 KB `[256 x i32]` global table).
#[inline(never)]
fn crc32_update_byte(mut crc: u32, byte: u8) -> u32 {
    crc ^= byte as u32;
    crc = (crc >> 1) ^ (0xEDB8_8320 & (crc & 1).wrapping_neg());
    crc = (crc >> 1) ^ (0xEDB8_8320 & (crc & 1).wrapping_neg());
    crc = (crc >> 1) ^ (0xEDB8_8320 & (crc & 1).wrapping_neg());
    crc = (crc >> 1) ^ (0xEDB8_8320 & (crc & 1).wrapping_neg());
    crc = (crc >> 1) ^ (0xEDB8_8320 & (crc & 1).wrapping_neg());
    crc = (crc >> 1) ^ (0xEDB8_8320 & (crc & 1).wrapping_neg());
    crc = (crc >> 1) ^ (0xEDB8_8320 & (crc & 1).wrapping_neg());
    crc = (crc >> 1) ^ (0xEDB8_8320 & (crc & 1).wrapping_neg());
    crc
}

/// Initialize TC1797 `PCP2` coprocessor:
/// 1. Unlock ENDINIT & enable `PCP_CLC` (`0xF004_3F00`).
/// 2. Upload 128-word real 16-bit TC1797 PCP2 microcode to `PCP_CMEM` (`0xF006_0000`) & compute CRC-32.
/// 3. Initialize `PCP_PRAM` (`0xF005_0000`) Channel 0..3 context blocks (`R7/DPTR/PC`) & zero mailboxes.
/// 4. Write real Phase 1A `GPTA0`/`GPTA1`/`LTCA2` PCP2-routed SRNs (`TOS=1, SRE=1`).
/// 5. Configure `PCP_ICR`/`PCP_ITR`/`PCP_SRC0..3` & enable `PCP_CS` (`EN=1, RS=1`).
/// 6. Populate `Pcp2State` telemetry at `0xD001_CB80` with `biv_base = 0x8007_B000`.
#[no_mangle]
pub extern "C" fn pcp2_silicon_init() {
    // 1. Enable PCP2 module clock (Endinit-protected)
    wdt_unlock_endinit();
    wr32(ADDR_PCP_CLC, 0x0000_0000);
    wdt_lock_endinit();

    // 2. Upload 16-bit PCP2 microcode image to CMEM (0xF006_0000) and compute IEEE CRC-32
    let mut crc: u32 = 0xFFFF_FFFF;
    let mut i: usize = 0;
    while i < PCP2_MICROCODE_WORDS {
        let word = PCP2_MICROCODE[i];
        wr16(PCP_CMEM_BASE + (i as u32) * 2, word);
        crc = crc32_update_byte(crc, (word & 0xFF) as u8);
        crc = crc32_update_byte(crc, (word >> 8) as u8);
        i += 1;
    }
    crc ^= 0xFFFF_FFFF;

    // 3. Zero PRAM context & mailbox region (0xF005_0000 .. 0xF005_01FF = 128 x u32)
    let mut w: u32 = 0;
    while w < 128 {
        wr32(PCP_PRAM_BASE + w * 4, 0);
        w += 1;
    }

    // Initialize Channel 0..3 context blocks (R7=CNUM|CEN|IEN|DPTR|PC, R6=FPI base, R5=clamp)
    // Ch0: 60-2 Crank Tooth Capture (PC=0x0000, DPTR=0x04 -> 0xF005_0100, R6=GPTA0, R4=1)
    wr32(PRAM_CH0_CTX + 0x00, PRAM_CH0_R7_INIT);
    wr32(PRAM_CH0_CTX + 0x04, ADDR_GPTA0_BASE);
    wr32(PRAM_CH0_CTX + 0x0C, 1);

    // Ch1: Multi-Pulse HDEV5 DI (PC=0x0020, DPTR=0x05 -> 0xF005_0140, R6=MSC0, R5=8000 us max)
    wr32(PRAM_CH1_CTX + 0x00, PRAM_CH1_R7_INIT);
    wr32(PRAM_CH1_CTX + 0x04, 0xF000_0800); // MSC0_BASE
    wr32(PRAM_CH1_CTX + 0x08, MAX_INJ_TOTAL_US);

    // Ch2: 4x Ignition Coil IGBT Dwell (PC=0x0040, DPTR=0x06 -> 0xF005_0180, R6=GPTA1, R5=4500 us max)
    wr32(PRAM_CH2_CTX + 0x00, PRAM_CH2_R7_INIT);
    wr32(PRAM_CH2_CTX + 0x04, ADDR_GPTA1_BASE);
    wr32(PRAM_CH2_CTX + 0x08, MAX_COIL_DWELL_US);

    // Ch3: HPFP MSV Cam-Lobe Sync (PC=0x0060, DPTR=0x07 -> 0xF005_01C0, R6=LTCA2, R5=900 max duty)
    wr32(PRAM_CH3_CTX + 0x00, PRAM_CH3_R7_INIT);
    wr32(PRAM_CH3_CTX + 0x04, ADDR_LTCA2_BASE);
    wr32(PRAM_CH3_CTX + 0x08, MAX_HPFP_MSV_DUTY_X1000);

    // 4. Write real Phase 1A GPTA0/GPTA1/LTCA2 PCP2-routed Service Request Nodes (TOS=1, SRE=1)
    wr32(ADDR_GPTA0_SRC06, 0x0000_1414);
    wr32(ADDR_GPTA0_SRC07, 0x0000_1416);
    wr32(ADDR_GPTA0_SRC08, 0x0000_1417);
    wr32(ADDR_GPTA0_SRC17, 0x0000_1421);

    wr32(ADDR_GPTA1_SRC14, 0x0000_1420);
    wr32(ADDR_GPTA1_SRC15, 0x0000_141E);
    wr32(ADDR_GPTA1_SRC16, 0x0000_141D);
    wr32(ADDR_GPTA1_SRC17, 0x0000_141F);

    wr32(ADDR_LTCA2_SRC00, 0x0000_1419);

    // 5. Configure PCP2 interrupt control, clear error status, route PCP_SRC0..3 -> CPU BIV
    wr32(ADDR_PCP_ES, 0x0000_0000);
    wr32(ADDR_PCP_ICR, 0x0000_0100); // IE=1 (global PCP interrupt arbitration enable)
    wr32(ADDR_PCP_ITR, 0x0000_0000);
    wr32(ADDR_PCP_SRC0, 0x0000_1030); // Ch0 crank -> CPU BIV SRPN 0x30 (TOS=0, SRE=1)
    wr32(ADDR_PCP_SRC1, 0x0000_1031); // Ch1 DI    -> CPU BIV SRPN 0x31 (TOS=0, SRE=1)
    wr32(ADDR_PCP_SRC2, 0x0000_1032); // Ch2 coil  -> CPU BIV SRPN 0x32 (TOS=0, SRE=1)
    wr32(ADDR_PCP_SRC3, 0x0000_1033); // Ch3 HPFP  -> CPU BIV SRPN 0x33 (TOS=0, SRE=1)

    // Enable PCP2 coprocessor (`EN=1` bit 0, `RS=1` bit 1, Full Context Mode `RCM=0`)
    wr32(ADDR_PCP_CS, 0x0000_0003);

    // 6. Initialize DSPR Pcp2State telemetry at 0xD001_CB80
    let base = ADDR_PCP2_STATE;
    let mut k: u32 = 0;
    while k < 12 {
        wr32(base + k * 4, 0);
        k += 1;
    }
    wr32(base + OFF_CMEM_WORDS_LOADED, PCP2_MICROCODE_WORDS as u32);
    wr32(base + OFF_CMEM_CRC32, crc);
    wr32(base + OFF_PCP_ENABLED, 1);
    wr32(base + OFF_BIV_BASE, TC1797_BIV_BASE);
}

/// Schedule one engine cycle into `PCP_PRAM` (`0xF005_0000`) Ch1/Ch2/Ch3 mailboxes:
/// - Multi-pulse HDEV5 DI mode selection:
///   - `ECT < 45.0 C && rpm < 2500` -> `COLD_START_3P` (30% / 45% / 25% split)
///   - `load >= 70.0%`              -> `WOT_2P`        (65% / 35% split)
///   - otherwise                    -> `CRUISE_1P`     (100% single pulse)
/// - Hardware safety clamps: `total_inj_us <= 8000 us`, `dwell_us <= 4500 us`,
///   `HPFP MSV duty <= 90%` (`<= 108.0 deg` of the 120.0 deg N20 3-lobe exhaust cam stroke).
/// - Returns selected `inj_mode` (`1`, `2`, or `3`).
#[no_mangle]
pub extern "C" fn rust_pcp2_schedule_cycle(
    cyl: u32,
    rpm_x4: u32,
    ect_c_x10: i32,
    load_pct_x10: u32,
    total_inj_us: u32,
    dwell_us: u32,
    rail_bar_x10: u32,
) -> u32 {
    let active_cyl = if cyl >= 1 && cyl <= 4 { cyl } else { 1 };

    // 1. Hardware safety clamps
    let clamped_inj = if total_inj_us > MAX_INJ_TOTAL_US {
        MAX_INJ_TOTAL_US
    } else {
        total_inj_us
    };
    let clamped_dwell = if dwell_us > MAX_COIL_DWELL_US {
        MAX_COIL_DWELL_US
    } else {
        dwell_us
    };

    // 2. Multi-pulse HDEV5 Direct Injection split mode selection
    let (inj_mode, p0, p1, p2) = if ect_c_x10 < 450 && rpm_x4 < 2500 * 4 {
        let s0 = (clamped_inj * 30) / 100;
        let s1 = (clamped_inj * 45) / 100;
        let s2 = clamped_inj - s0 - s1;
        (INJ_MODE_COLD_START_3P, s0, s1, s2)
    } else if load_pct_x10 >= 700 {
        let s0 = (clamped_inj * 65) / 100;
        let s1 = clamped_inj - s0;
        (INJ_MODE_WOT_2P, s0, s1, 0)
    } else {
        (INJ_MODE_CRUISE_1P, clamped_inj, 0, 0)
    };

    // 3. HPFP MSV cam-lobe synchronous metering (N20 3-lobe exhaust cam: 120.0 deg/lobe)
    let msv_duty_raw = 200 + (rail_bar_x10 * 3) / 10 + (load_pct_x10 * 2) / 10;
    let msv_duty_x1000 = if msv_duty_raw > MAX_HPFP_MSV_DUTY_X1000 {
        MAX_HPFP_MSV_DUTY_X1000
    } else {
        msv_duty_raw
    };
    let msv_angle_deg_x10 = (msv_duty_x1000 * 1200) / 1000; // 0..1080 (0.0..108.0 deg cam)

    // 4. Increment monotonic PRAM sync sequence counter
    let base = ADDR_PCP2_STATE;
    let next_seq = rd32(base + OFF_PRAM_SYNC_SEQ).wrapping_add(1);

    // 5. Write live parameters into PCP_PRAM (0xF005_0000) Ch1 / Ch2 / Ch3 mailboxes
    // Ch1 (0xF005_0140): Multi-pulse HDEV5 DI + MSC0 bank trigger word
    let msc0_cmd = MSC0_HDEV5_BANK_BASE | (1u32 << (active_cyl + 7));
    wr32(PRAM_CH1_MBOX + 0x00, active_cyl);
    wr32(PRAM_CH1_MBOX + 0x04, inj_mode);
    wr32(PRAM_CH1_MBOX + 0x08, p0);
    wr32(PRAM_CH1_MBOX + 0x0C, p1);
    wr32(PRAM_CH1_MBOX + 0x10, p2);
    wr32(PRAM_CH1_MBOX + 0x14, clamped_inj);
    wr32(PRAM_CH1_MBOX + 0x18, msc0_cmd);
    wr32(PRAM_CH1_MBOX + 0x1C, next_seq);

    // Ch2 (0xF005_0180): 4x Ignition Coil IGBT Dwell (90 MHz GPTA1 ticks)
    wr32(PRAM_CH2_MBOX + 0x00, active_cyl);
    wr32(PRAM_CH2_MBOX + 0x04, clamped_dwell);
    wr32(PRAM_CH2_MBOX + 0x08, clamped_dwell * 90);
    wr32(PRAM_CH2_MBOX + 0x0C, next_seq);

    // Ch3 (0xF005_01C0): HPFP MSV Cam-Lobe Synchronous Metering
    wr32(PRAM_CH3_MBOX + 0x00, rail_bar_x10);
    wr32(PRAM_CH3_MBOX + 0x04, msv_duty_x1000);
    wr32(PRAM_CH3_MBOX + 0x08, msv_angle_deg_x10);
    wr32(PRAM_CH3_MBOX + 0x0C, next_seq);

    // 6. Update DSPR Pcp2State telemetry at 0xD001_CB80
    wr32(base + OFF_INJ_MODE, inj_mode);
    wr32(base + OFF_INJ_PULSE0, p0);
    wr32(base + OFF_INJ_PULSE1, p1);
    wr32(base + OFF_INJ_PULSE2, p2);
    wr32(base + OFF_INJ_TOTAL_US, clamped_inj);
    wr32(base + OFF_COIL_DWELL_US, clamped_dwell);
    wr32(base + OFF_HPFP_MSV_ANGLE, msv_angle_deg_x10);
    wr32(base + OFF_PRAM_SYNC_SEQ, next_seq);

    inj_mode
}
