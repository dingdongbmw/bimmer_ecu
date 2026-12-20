//! Task 37: Long-Term Fuel / Air / Knock / VVT / DK Adaptation Learning &
//! TC1797 `DFLASH` NVM Persistence Across Key Cycles.
//!
//! Fixed DSPR layout (`AdaptationState`, 128 B at `0xD001_B800..0xD001_B87F`,
//! inside free DSPR `0xD001_B000..0xD001_C7FF`):
//!   - `0x00`: `stft_x1000: i32`          (`-250..+250` = `-25.0%..+25.0%`)
//!   - `0x04`: `ltft_add_x1000: i32`      (`-250..+250`, idle additive LTFT)
//!   - `0x08`: `ltft_mult_x1000: i32`     (`-250..+250`, part-load multiplicative LTFT)
//!   - `0x0C`: `octane_trim_deg_x10: i32` (`-60..+20` = `-6.0..+2.0 deg`)
//!   - `0x10`: `vvt_min_mv: u32`          (default `450 mV`)
//!   - `0x14`: `vvt_max_mv: u32`          (default `4550 mV`)
//!   - `0x18`: `dk_min_mv: u32`           (default `520 mV`)
//!   - `0x1C`: `dk_max_mv: u32`           (default `4480 mV`)
//!   - `0x20..0x2F`: `ima_trim_x1000[4]: [i32; 4]` (per-cyl HDEV5 IMA `-50..+50`)
//!   - `0x30`: `nvm_save_count: u32`
//!   - `0x34`: `nvm_valid: u32`
//!   - `0x38`: `nvm_crc32: u32`
//!   - `0x3C`: `lean_fault_active: u32`
//!   - `0x40`: `rich_fault_active: u32`
//!   - `0x44..0x7F`: reserved (`0`)
//!
//! DFLASH NVM block (`128 B` at `0xAF00_E000..0xAF00_E07F`, inside 64 KB DFLASH):
//!   - `0x00`: `magic` (`0x4E56_4D31` = `"NVM1"`)
//!   - `0x04`: `version` (`1`)
//!   - `0x08`: `save_count`
//!   - `0x0C..0x40`: serialized `AdaptationState` fields
//!   - `0x44`: `dtc_count` (`0..8`)
//!   - `0x48..0x67`: `dfc_ids[8]` (up to 8 persisted Bosch DFC IDs)
//!   - `0x68..0x7B`: reserved (`0`)
//!   - `0x7C`: `crc32` (IEEE 802.3 CRC-32 over bytes `0x00..0x7B`)

use crate::dsm;
use crate::regs::*;

// ---------------------------------------------------------------------------
// Bosch MEVD17.2.9 Real DFC Indices (verified in generated_tables.c)
// ---------------------------------------------------------------------------

/// Bosch DFC 947 -> BMW 24-bit DTC `0x118001` (Mixture control: Fuel-air mixture too lean / P0171).
pub const DFC_SYS_LEAN: u32 = 947;

/// Bosch DFC 948 -> BMW 24-bit DTC `0x118002` (Mixture control: Fuel-air mixture too rich / P0172).
pub const DFC_SYS_RICH: u32 = 948;

// ---------------------------------------------------------------------------
// AdaptationState DSPR Offsets (0xD001_B800, 128 B)
// ---------------------------------------------------------------------------

pub const OFF_ADAPT_STFT: u32 = 0x00;
pub const OFF_ADAPT_LTFT_ADD: u32 = 0x04;
pub const OFF_ADAPT_LTFT_MULT: u32 = 0x08;
pub const OFF_ADAPT_OCTANE_TRIM: u32 = 0x0C;
pub const OFF_ADAPT_VVT_MIN_MV: u32 = 0x10;
pub const OFF_ADAPT_VVT_MAX_MV: u32 = 0x14;
pub const OFF_ADAPT_DK_MIN_MV: u32 = 0x18;
pub const OFF_ADAPT_DK_MAX_MV: u32 = 0x1C;
pub const OFF_ADAPT_IMA_0: u32 = 0x20;
pub const OFF_ADAPT_IMA_1: u32 = 0x24;
pub const OFF_ADAPT_IMA_2: u32 = 0x28;
pub const OFF_ADAPT_IMA_3: u32 = 0x2C;
pub const OFF_ADAPT_NVM_SAVE_CNT: u32 = 0x30;
pub const OFF_ADAPT_NVM_VALID: u32 = 0x34;
pub const OFF_ADAPT_NVM_CRC32: u32 = 0x38;
pub const OFF_ADAPT_LEAN_FAULT: u32 = 0x3C;
pub const OFF_ADAPT_RICH_FAULT: u32 = 0x40;

pub const DEFAULT_VVT_MIN_MV: u32 = 450;
pub const DEFAULT_VVT_MAX_MV: u32 = 4550;
pub const DEFAULT_DK_MIN_MV: u32 = 520;
pub const DEFAULT_DK_MAX_MV: u32 = 4480;

pub const TRIM_MIN_X1000: i32 = -250;
pub const TRIM_MAX_X1000: i32 = 250;
pub const LTFT_FAULT_THRESH: i32 = 200;

pub const OCTANE_MIN_DEG_X10: i32 = -60;
pub const OCTANE_MAX_DEG_X10: i32 = 20;
pub const OCTANE_RECOVER_TARGET: i32 = 10;

pub const IMA_MIN_X1000: i32 = -50;
pub const IMA_MAX_X1000: i32 = 50;

// ---------------------------------------------------------------------------
// DFLASH NVM Block Offsets (0xAF00_E000, 128 B)
// ---------------------------------------------------------------------------

pub const NVM_MAGIC: u32 = 0x4E56_4D31; // "NVM1"
pub const NVM_VERSION: u32 = 1;
pub const NVM_MAX_DTCS: u32 = 8;

pub const NVM_OFF_MAGIC: u32 = 0x00;
pub const NVM_OFF_VERSION: u32 = 0x04;
pub const NVM_OFF_SAVE_CNT: u32 = 0x08;
pub const NVM_OFF_STFT: u32 = 0x0C;
pub const NVM_OFF_LTFT_ADD: u32 = 0x10;
pub const NVM_OFF_LTFT_MULT: u32 = 0x14;
pub const NVM_OFF_OCTANE_TRIM: u32 = 0x18;
pub const NVM_OFF_VVT_MIN_MV: u32 = 0x1C;
pub const NVM_OFF_VVT_MAX_MV: u32 = 0x20;
pub const NVM_OFF_DK_MIN_MV: u32 = 0x24;
pub const NVM_OFF_DK_MAX_MV: u32 = 0x28;
pub const NVM_OFF_IMA_0: u32 = 0x2C;
pub const NVM_OFF_IMA_1: u32 = 0x30;
pub const NVM_OFF_IMA_2: u32 = 0x34;
pub const NVM_OFF_IMA_3: u32 = 0x38;
pub const NVM_OFF_LEAN_FAULT: u32 = 0x3C;
pub const NVM_OFF_RICH_FAULT: u32 = 0x40;
pub const NVM_OFF_DTC_CNT: u32 = 0x44;
pub const NVM_OFF_DFC_BASE: u32 = 0x48; // 8 x u32 = 32 B (0x48..0x67)
pub const NVM_OFF_CRC32: u32 = 0x7C;

/// Update IEEE 802.3 CRC-32 (`0xEDB8_8320`) by one byte (unrolled to avoid LLVM `.crctable`).
#[inline(always)]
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

/// Compute standard IEEE 802.3 CRC-32 (`0xEDB88320`) over `[addr .. addr + len)`.
fn crc32_mem(addr: u32, len: u32) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    let mut i: u32 = 0;
    while i < len {
        crc = crc32_update_byte(crc, rd8(addr + i));
        i += 1;
    }
    crc ^ 0xFFFF_FFFF
}

/// Reset all fuel/air/knock/IMA trims to `0` and restore default VVT/DK mechanical end-stops.
/// Also invoked by UDS `0x31 01 F0 07` (Reset All Adaptations).
#[no_mangle]
pub extern "C" fn rust_adapt_reset() {
    let base = ADDR_ADAPTATION_STATE;
    let mut i: u32 = 0;
    while i < 32 {
        wr32(base + i * 4, 0);
        i += 1;
    }
    wr32(base + OFF_ADAPT_VVT_MIN_MV, DEFAULT_VVT_MIN_MV);
    wr32(base + OFF_ADAPT_VVT_MAX_MV, DEFAULT_VVT_MAX_MV);
    wr32(base + OFF_ADAPT_DK_MIN_MV, DEFAULT_DK_MIN_MV);
    wr32(base + OFF_ADAPT_DK_MAX_MV, DEFAULT_DK_MAX_MV);
}

/// Closed-loop lambda STFT/LTFT adaptation step.
///
/// - `lambda_meas_x1000`, `lambda_tgt_x1000`: lambda x 1000 (1000 = stoich)
/// - `rpm_x4`: engine speed x 4 (`4400` = `1100 rpm`)
/// - `load_pct_x10`: relative air load x 10 (`300` = `30.0%`)
///
/// Returns total fuel trim (`stft_x1000 + active_ltft_x1000`).
#[no_mangle]
pub extern "C" fn rust_adapt_fuel_step(
    lambda_meas_x1000: u32,
    lambda_tgt_x1000: u32,
    rpm_x4: u32,
    load_pct_x10: u32,
) -> i32 {
    let base = ADDR_ADAPTATION_STATE;

    // Positive error -> lean -> add fuel (+trim); negative -> rich -> subtract fuel (-trim)
    let err = (lambda_meas_x1000 as i32) - (lambda_tgt_x1000 as i32);

    let mut stft = rd32_i(base + OFF_ADAPT_STFT);
    let mut ltft_add = rd32_i(base + OFF_ADAPT_LTFT_ADD);
    let mut ltft_mult = rd32_i(base + OFF_ADAPT_LTFT_MULT);

    // Update short-term fuel trim (PI proportional+integral step)
    let stft_delta = err / 4;
    stft = clamp_i32(stft + stft_delta, TRIM_MIN_X1000, TRIM_MAX_X1000);

    // Transfer sustained STFT into idle additive LTFT or part-load multiplicative LTFT
    let is_idle_zone = rpm_x4 < 4400 && load_pct_x10 < 300;
    let is_part_load_zone = rpm_x4 >= 4400 && load_pct_x10 >= 300;

    if abs_i32(stft) >= 20 {
        let ltft_step = stft / 20;
        if is_idle_zone {
            ltft_add = clamp_i32(ltft_add + ltft_step, TRIM_MIN_X1000, TRIM_MAX_X1000);
        } else if is_part_load_zone {
            ltft_mult = clamp_i32(ltft_mult + ltft_step, TRIM_MIN_X1000, TRIM_MAX_X1000);
        }
    }

    wr32_i(base + OFF_ADAPT_STFT, stft);
    wr32_i(base + OFF_ADAPT_LTFT_ADD, ltft_add);
    wr32_i(base + OFF_ADAPT_LTFT_MULT, ltft_mult);

    // System Too Lean fault (LTFT >= +20.0%) -> Bosch DFC 947 -> BMW DTC 0x118001
    if ltft_add >= LTFT_FAULT_THRESH || ltft_mult >= LTFT_FAULT_THRESH {
        wr32(base + OFF_ADAPT_LEAN_FAULT, 1);
        dsm::rust_dsm_report(DFC_SYS_LEAN, 1);
    }

    // System Too Rich fault (LTFT <= -20.0%) -> Bosch DFC 948 -> BMW DTC 0x118002
    if ltft_add <= -LTFT_FAULT_THRESH || ltft_mult <= -LTFT_FAULT_THRESH {
        wr32(base + OFF_ADAPT_RICH_FAULT, 1);
        dsm::rust_dsm_report(DFC_SYS_RICH, 1);
    }

    let active_ltft = if is_idle_zone { ltft_add } else { ltft_mult };
    stft + active_ltft
}

/// Global knock-learned octane adaptation step.
///
/// - If `max_knock_retard_deg_x10 >= 30` (`>= 3.0 deg`): steps `octane_trim_deg_x10` down by `-5`
///   (`-0.5 deg`, clamped to `-60` = `-6.0 deg`).
/// - If `max_knock_retard_deg_x10 == 0`: slowly recovers `+1` toward `+10` (`+1.0 deg`, clamped `-60..+20`).
#[no_mangle]
pub extern "C" fn rust_adapt_octane_step(max_knock_retard_deg_x10: u32) -> i32 {
    let base = ADDR_ADAPTATION_STATE;
    let mut oct = rd32_i(base + OFF_ADAPT_OCTANE_TRIM);

    if max_knock_retard_deg_x10 >= 30 {
        oct = clamp_i32(oct - 5, OCTANE_MIN_DEG_X10, OCTANE_MAX_DEG_X10);
    } else if max_knock_retard_deg_x10 == 0 && oct < OCTANE_RECOVER_TARGET {
        oct = clamp_i32(oct + 1, OCTANE_MIN_DEG_X10, OCTANE_MAX_DEG_X10);
    }

    wr32_i(base + OFF_ADAPT_OCTANE_TRIM, oct);
    oct
}

/// Store per-cylinder HDEV5 injector IMA flow compensation (`cyl` = `1..=4`, clamped `-50..+50`).
#[no_mangle]
pub extern "C" fn rust_adapt_set_ima(cyl: u32, trim_x1000: i32) -> i32 {
    if cyl < 1 || cyl > 4 {
        return 0;
    }
    let clamped = clamp_i32(trim_x1000, IMA_MIN_X1000, IMA_MAX_X1000);
    let idx = cyl - 1;
    wr32_i(ADDR_ADAPTATION_STATE + OFF_ADAPT_IMA_0 + idx * 4, clamped);
    clamped
}

/// Persist `AdaptationState` + up to 8 active DFES DFC IDs + CRC-32 to TC1797 `DFLASH` (`0xAF00_E000`).
#[no_mangle]
pub extern "C" fn rust_nvm_save() -> u32 {
    let st = ADDR_ADAPTATION_STATE;
    let nvm = ADDR_DFLASH_NVM_BLOCK;

    let save_cnt = rd32(st + OFF_ADAPT_NVM_SAVE_CNT).wrapping_add(1);
    wr32(st + OFF_ADAPT_NVM_SAVE_CNT, save_cnt);

    // Header
    wr32(nvm + NVM_OFF_MAGIC, NVM_MAGIC);
    wr32(nvm + NVM_OFF_VERSION, NVM_VERSION);
    wr32(nvm + NVM_OFF_SAVE_CNT, save_cnt);

    // Serialized AdaptationState fields
    wr32(nvm + NVM_OFF_STFT, rd32(st + OFF_ADAPT_STFT));
    wr32(nvm + NVM_OFF_LTFT_ADD, rd32(st + OFF_ADAPT_LTFT_ADD));
    wr32(nvm + NVM_OFF_LTFT_MULT, rd32(st + OFF_ADAPT_LTFT_MULT));
    wr32(nvm + NVM_OFF_OCTANE_TRIM, rd32(st + OFF_ADAPT_OCTANE_TRIM));
    wr32(nvm + NVM_OFF_VVT_MIN_MV, rd32(st + OFF_ADAPT_VVT_MIN_MV));
    wr32(nvm + NVM_OFF_VVT_MAX_MV, rd32(st + OFF_ADAPT_VVT_MAX_MV));
    wr32(nvm + NVM_OFF_DK_MIN_MV, rd32(st + OFF_ADAPT_DK_MIN_MV));
    wr32(nvm + NVM_OFF_DK_MAX_MV, rd32(st + OFF_ADAPT_DK_MAX_MV));
    wr32(nvm + NVM_OFF_IMA_0, rd32(st + OFF_ADAPT_IMA_0));
    wr32(nvm + NVM_OFF_IMA_1, rd32(st + OFF_ADAPT_IMA_1));
    wr32(nvm + NVM_OFF_IMA_2, rd32(st + OFF_ADAPT_IMA_2));
    wr32(nvm + NVM_OFF_IMA_3, rd32(st + OFF_ADAPT_IMA_3));
    wr32(nvm + NVM_OFF_LEAN_FAULT, rd32(st + OFF_ADAPT_LEAN_FAULT));
    wr32(nvm + NVM_OFF_RICH_FAULT, rd32(st + OFF_ADAPT_RICH_FAULT));

    // Snapshot up to 8 active DFES DFC IDs
    let mut dtc_cnt: u32 = 0;
    let mut slot: u32 = 0;
    while slot < (MAX_FAULT_SLOTS as u32) && dtc_cnt < NVM_MAX_DTCS {
        let dfc_id = rd16(DSPR_DFC_SLOT_IDS + slot * 2) as u32;
        let flags = rd8(DSPR_SLOT_FLAGS_LO + slot);
        if dfc_id != 0 && (flags & 0x08) != 0 {
            wr32(nvm + NVM_OFF_DFC_BASE + dtc_cnt * 4, dfc_id);
            dtc_cnt += 1;
        }
        slot += 1;
    }
    let mut pad = dtc_cnt;
    while pad < NVM_MAX_DTCS {
        wr32(nvm + NVM_OFF_DFC_BASE + pad * 4, 0);
        pad += 1;
    }
    wr32(nvm + NVM_OFF_DTC_CNT, dtc_cnt);

    // Zero reserved words (0x68..0x7B)
    let mut off: u32 = 0x68;
    while off < NVM_OFF_CRC32 {
        wr32(nvm + off, 0);
        off += 4;
    }

    // Trailing CRC-32 over first 124 bytes (0x00..0x7B)
    let crc = crc32_mem(nvm, NVM_OFF_CRC32);
    wr32(nvm + NVM_OFF_CRC32, crc);

    wr32(st + OFF_ADAPT_NVM_VALID, 1);
    wr32(st + OFF_ADAPT_NVM_CRC32, crc);
    1
}

/// Verify `"NVM1"` magic & CRC-32 at `0xAF00_E000`; if valid, restore `AdaptationState`
/// and replay persisted DFCs into DFES. Returns `1` on valid load, `0` on blank/corrupt NVM.
#[no_mangle]
pub extern "C" fn rust_nvm_load() -> u32 {
    let st = ADDR_ADAPTATION_STATE;
    let nvm = ADDR_DFLASH_NVM_BLOCK;

    let magic = rd32(nvm + NVM_OFF_MAGIC);
    let version = rd32(nvm + NVM_OFF_VERSION);
    if magic != NVM_MAGIC || version != NVM_VERSION {
        wr32(st + OFF_ADAPT_NVM_VALID, 0);
        return 0;
    }

    let stored_crc = rd32(nvm + NVM_OFF_CRC32);
    let calc_crc = crc32_mem(nvm, NVM_OFF_CRC32);
    if stored_crc != calc_crc {
        wr32(st + OFF_ADAPT_NVM_VALID, 0);
        return 0;
    }

    // Restore AdaptationState fields
    wr32(st + OFF_ADAPT_STFT, rd32(nvm + NVM_OFF_STFT));
    wr32(st + OFF_ADAPT_LTFT_ADD, rd32(nvm + NVM_OFF_LTFT_ADD));
    wr32(st + OFF_ADAPT_LTFT_MULT, rd32(nvm + NVM_OFF_LTFT_MULT));
    wr32(st + OFF_ADAPT_OCTANE_TRIM, rd32(nvm + NVM_OFF_OCTANE_TRIM));
    wr32(st + OFF_ADAPT_VVT_MIN_MV, rd32(nvm + NVM_OFF_VVT_MIN_MV));
    wr32(st + OFF_ADAPT_VVT_MAX_MV, rd32(nvm + NVM_OFF_VVT_MAX_MV));
    wr32(st + OFF_ADAPT_DK_MIN_MV, rd32(nvm + NVM_OFF_DK_MIN_MV));
    wr32(st + OFF_ADAPT_DK_MAX_MV, rd32(nvm + NVM_OFF_DK_MAX_MV));
    wr32(st + OFF_ADAPT_IMA_0, rd32(nvm + NVM_OFF_IMA_0));
    wr32(st + OFF_ADAPT_IMA_1, rd32(nvm + NVM_OFF_IMA_1));
    wr32(st + OFF_ADAPT_IMA_2, rd32(nvm + NVM_OFF_IMA_2));
    wr32(st + OFF_ADAPT_IMA_3, rd32(nvm + NVM_OFF_IMA_3));
    wr32(st + OFF_ADAPT_NVM_SAVE_CNT, rd32(nvm + NVM_OFF_SAVE_CNT));
    wr32(st + OFF_ADAPT_NVM_VALID, 1);
    wr32(st + OFF_ADAPT_NVM_CRC32, stored_crc);
    wr32(st + OFF_ADAPT_LEAN_FAULT, rd32(nvm + NVM_OFF_LEAN_FAULT));
    wr32(st + OFF_ADAPT_RICH_FAULT, rd32(nvm + NVM_OFF_RICH_FAULT));

    // Replay persisted DFCs into DFES so stored DTCs survive key-off/key-on
    let mut dtc_cnt = rd32(nvm + NVM_OFF_DTC_CNT);
    if dtc_cnt > NVM_MAX_DTCS {
        dtc_cnt = NVM_MAX_DTCS;
    }
    let mut i: u32 = 0;
    while i < dtc_cnt {
        let dfc_id = rd32(nvm + NVM_OFF_DFC_BASE + i * 4);
        if dfc_id > 0 && dfc_id < 1327 {
            dsm::rust_dsm_report(dfc_id, 1);
        }
        i += 1;
    }

    1
}
