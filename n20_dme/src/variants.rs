//! Task 39: Runtime BMW N20/N26 Variant Coding Engine
//! (`N26 SULEV PremAir`, `ZF8HP` vs `6MT`, `RWD` vs `xDrive`, `US/EU/CN` Regional Emissions
//! & `Eco-Pro/Comfort/Sport` Drive Modes).
//!
//! Fixed DSPR layout:
//! - `VariantState` (128 B at `0xD001_BA00..0xD001_BA7F`, right after `ThermalTransientState`
//!   @ `0xD001_B900`, well below `SAFE_CSA_BASE = 0xD001_D000`):
//!   - `+0x00`: `variant_flags: u32`
//!     - `bit0`:      `0 = N20_ULEV`, `1 = N26_SULEV`
//!     - `bit1`:      `0 = AUTO_ZF8HP`, `1 = MANUAL_6MT`
//!     - `bit2`:      `0 = RWD_SDRIVE`, `1 = AWD_XDRIVE`
//!     - `bits[4:3]`: Region (`0 = US_EPA_CARB`, `1 = EU_ECE`, `2 = CN_GB6`)
//!     - `bits[6:5]`: Drive Mode (`0 = COMFORT`, `1 = ECO_PRO`, `2 = SPORT`)
//!   - `+0x04`: `crank_interlock_ok: u32` (`1` = allowed to crank for configured transmission)
//!   - `+0x08`: `shaped_pedal_pct_x10: u32` (`0..1000`, Eco-Pro 75% / Comfort 100% / Sport 125%)
//!   - `+0x0C`: `effective_tq_cap_nm: u32` (min of base `350 Nm`, `egs_tq_req_nm` on 8HP, `vtg_tq_limit_nm` on xDrive)
//!   - `+0x10`: `premair_fault: u32`
//!   - `+0x14`: `egs_timeout_fault: u32`
//!   - `+0x18`: `clutch_fault: u32`
//!   - `+0x1C`: `vtg_timeout_fault: u32`
//!   - `+0x20`: `gpf_fault: u32`
//!   - `+0x24`: `evap_monitor_enabled: u32` (`1` on US/CN, `0` on EU_ECE)
//!   - `+0x28`: `osc_thresh_x1000: u32` (`600` on N26 SULEV, `750` on N20 ULEV)
//!   - `+0x2C`: `evap_thresh_pa: u32` (`80` on N26 SULEV, `120` on N20 ULEV)
//!   - `+0x30`: `readiness_supported_mask: u32` (`0x7F` US/CN, `0x3F` EU_ECE)
//!   - `+0x34..+0x7F`: reserved (`0`)
//!
//! - `VariantStepInput` (64 B = 16 x u32 at `0xD001_BA80..0xD001_BABF`, zero-arg ABI):
//!   - `[0]`  `+0x00`: `raw_pedal_x10`
//!   - `[1]`  `+0x04`: `brake_pressed`
//!   - `[2]`  `+0x08`: `gear_pn_ok` (`1` = Park/Neutral on 8HP)
//!   - `[3]`  `+0x0C`: `clutch_pressed`
//!   - `[4]`  `+0x10`: `clutch_sw_mv` (`< 200` or `> 4800` = fault)
//!   - `[5]`  `+0x14`: `egs_hb_ok` (`1` = EGS CAN alive)
//!   - `[6]`  `+0x18`: `egs_tq_req_nm`
//!   - `[7]`  `+0x1C`: `vtg_hb_ok` (`1` = VTG CAN alive)
//!   - `[8]`  `+0x20`: `vtg_tq_limit_nm`
//!   - `[9]`  `+0x24`: `premair_mv` (healthy `500..4500 mV`, torn/aftermarket `< 200` or `> 4800 mV`)
//!   - `[10]` `+0x28`: `gpf_dp_kpa` (`> 35 kPa` clogged on CN_GB6)
//!   - `[11..15]` `+0x2C..+0x3C`: reserved (`0`)

use crate::dsm;
use crate::regs::*;

// ---------------------------------------------------------------------------
// 5 Distinct Real Bosch MEVD17.2.9 DFC Indices (verified in generated_tables.c)
// ---------------------------------------------------------------------------

/// Bosch DFC 928 -> BMW 24-bit DTC `0x1D2401`
/// (N26 SULEV Radiator PremAir / Direct Ozone Reduction [DOR] Sensor Electrical/Plausibility Fault).
pub const DFC_PREMAIR_SULEV: u32 = 928;

/// Bosch DFC 174 -> BMW 24-bit DTC `0xCD9404`
/// (ZF8HP Automatic Transmission `EGS` CAN Message Missing / Timeout).
pub const DFC_EGS_CAN_TIMEOUT: u32 = 174;

/// Bosch DFC 356 -> BMW 24-bit DTC `0x1B5202`
/// (6MT Manual Transmission Clutch Switch Electrical / Plausibility Fault).
pub const DFC_CLUTCH_SW_FAULT: u32 = 356;

/// Bosch DFC 179 -> BMW 24-bit DTC `0xCDA004`
/// (xDrive Transfer Case `VTG` CAN/FlexRay Timeout / Torque-Split Fault).
pub const DFC_VTG_XDRIVE_TIMEOUT: u32 = 179;

/// Bosch DFC 554 -> BMW 24-bit DTC `0x180110`
/// (China GB6 Exhaust / Gasoline Particulate Filter [GPF] Differential Pressure Fault).
pub const DFC_CN_GPF_DP_FAULT: u32 = 554;

// ---------------------------------------------------------------------------
// VariantState DSPR Offsets (0xD001_BA00, 128 B)
// ---------------------------------------------------------------------------

pub const OFF_VAR_FLAGS: u32 = 0x00;
pub const OFF_VAR_CRANK_INTERLOCK_OK: u32 = 0x04;
pub const OFF_VAR_SHAPED_PEDAL_X10: u32 = 0x08;
pub const OFF_VAR_EFFECTIVE_TQ_CAP_NM: u32 = 0x0C;
pub const OFF_VAR_PREMAIR_FAULT: u32 = 0x10;
pub const OFF_VAR_EGS_TIMEOUT_FAULT: u32 = 0x14;
pub const OFF_VAR_CLUTCH_FAULT: u32 = 0x18;
pub const OFF_VAR_VTG_TIMEOUT_FAULT: u32 = 0x1C;
pub const OFF_VAR_GPF_FAULT: u32 = 0x20;
pub const OFF_VAR_EVAP_MON_ENABLED: u32 = 0x24;
pub const OFF_VAR_OSC_THRESH_X1000: u32 = 0x28;
pub const OFF_VAR_EVAP_THRESH_PA: u32 = 0x2C;
pub const OFF_VAR_READINESS_MASK: u32 = 0x30;

// ---------------------------------------------------------------------------
// VariantStepInput DSPR Offsets (0xD001_BA80, 64 B)
// ---------------------------------------------------------------------------

pub const IN_VAR_RAW_PEDAL_X10: u32 = 0x00;
pub const IN_VAR_BRAKE_PRESSED: u32 = 0x04;
pub const IN_VAR_GEAR_PN_OK: u32 = 0x08;
pub const IN_VAR_CLUTCH_PRESSED: u32 = 0x0C;
pub const IN_VAR_CLUTCH_SW_MV: u32 = 0x10;
pub const IN_VAR_EGS_HB_OK: u32 = 0x14;
pub const IN_VAR_EGS_TQ_REQ_NM: u32 = 0x18;
pub const IN_VAR_VTG_HB_OK: u32 = 0x1C;
pub const IN_VAR_VTG_TQ_LIMIT_NM: u32 = 0x20;
pub const IN_VAR_PREMAIR_MV: u32 = 0x24;
pub const IN_VAR_GPF_DP_KPA: u32 = 0x28;

// ---------------------------------------------------------------------------
// Variant Flag Bit Definitions
// ---------------------------------------------------------------------------

pub const BIT_N26_SULEV: u32 = 1 << 0;
pub const BIT_MANUAL_6MT: u32 = 1 << 1;
pub const BIT_AWD_XDRIVE: u32 = 1 << 2;

pub const REGION_US_EPA_CARB: u32 = 0;
pub const REGION_EU_ECE: u32 = 1;
pub const REGION_CN_GB6: u32 = 2;

pub const MODE_COMFORT: u32 = 0;
pub const MODE_ECO_PRO: u32 = 1;
pub const MODE_SPORT: u32 = 2;

// Packed fault return bits from rust_variant_step()
pub const FAULT_BIT_PREMAIR: u32 = 1 << 0;
pub const FAULT_BIT_EGS: u32 = 1 << 1;
pub const FAULT_BIT_CLUTCH: u32 = 1 << 2;
pub const FAULT_BIT_VTG: u32 = 1 << 3;
pub const FAULT_BIT_GPF: u32 = 1 << 4;

pub const BASE_N20_TORQUE_CAP_NM: u32 = 350;

/// Zero `VariantState` (`0xD001_BA00`) & `VariantStepInput` (`0xD001_BA80`) and
/// apply default F30 328i N20 ULEV / US EPA-CARB / AUTO ZF8HP / RWD / COMFORT (`flags = 0`).
#[no_mangle]
pub extern "C" fn rust_variant_reset() {
    let st = ADDR_VARIANT_STATE;
    let mut i: u32 = 0;
    while i < 32 {
        wr32(st + i * 4, 0);
        i += 1;
    }
    let inp = ADDR_VARIANT_STEP_INPUT;
    let mut j: u32 = 0;
    while j < 16 {
        wr32(inp + j * 4, 0);
        j += 1;
    }
    let _ = rust_variant_set(0);
}

/// Set runtime vehicle variant coding (`variant_flags`), update derived emissions /
/// readiness calibration parameters, and clear variant-specific fault latches.
#[no_mangle]
pub extern "C" fn rust_variant_set(flags: u32) -> u32 {
    let st = ADDR_VARIANT_STATE;
    let is_sulev = (flags & BIT_N26_SULEV) != 0;
    let region = (flags >> 3) & 0x3;

    let evap_en: u32 = if region == REGION_EU_ECE { 0 } else { 1 };
    let osc_thresh: u32 = if is_sulev { 600 } else { 750 };
    let evap_thresh: u32 = if is_sulev { 80 } else { 120 };
    let readiness_mask: u32 = if region == REGION_EU_ECE { 0x3F } else { 0x7F };

    wr32(st + OFF_VAR_FLAGS, flags);
    wr32(st + OFF_VAR_EFFECTIVE_TQ_CAP_NM, BASE_N20_TORQUE_CAP_NM);
    wr32(st + OFF_VAR_PREMAIR_FAULT, 0);
    wr32(st + OFF_VAR_EGS_TIMEOUT_FAULT, 0);
    wr32(st + OFF_VAR_CLUTCH_FAULT, 0);
    wr32(st + OFF_VAR_VTG_TIMEOUT_FAULT, 0);
    wr32(st + OFF_VAR_GPF_FAULT, 0);
    wr32(st + OFF_VAR_EVAP_MON_ENABLED, evap_en);
    wr32(st + OFF_VAR_OSC_THRESH_X1000, osc_thresh);
    wr32(st + OFF_VAR_EVAP_THRESH_PA, evap_thresh);
    wr32(st + OFF_VAR_READINESS_MASK, readiness_mask);

    flags
}

/// Read current `variant_flags` from `VariantState` (`0xD001_BA00`).
#[inline(always)]
pub fn get_variant_flags() -> u32 {
    rd32(ADDR_VARIANT_STATE + OFF_VAR_FLAGS)
}

/// Evaluate one runtime variant-coding step from `VariantStepInput` (`0xD001_BA80`),
/// update `VariantState` (`0xD001_BA00`), report applicable real Bosch DFCs via
/// `dsm::rust_dsm_report()`, and return the packed fault mask:
/// `bit0=PREMAIR, bit1=EGS, bit2=CLUTCH, bit3=VTG, bit4=GPF`.
#[no_mangle]
pub extern "C" fn rust_variant_step() -> u32 {
    let st = ADDR_VARIANT_STATE;
    let inp = ADDR_VARIANT_STEP_INPUT;

    let flags = rd32(st + OFF_VAR_FLAGS);
    let is_sulev = (flags & BIT_N26_SULEV) != 0;
    let is_6mt = (flags & BIT_MANUAL_6MT) != 0;
    let is_xdrive = (flags & BIT_AWD_XDRIVE) != 0;
    let region = (flags >> 3) & 0x3;
    let drive_mode = (flags >> 5) & 0x3;

    let raw_pedal_x10 = rd32(inp + IN_VAR_RAW_PEDAL_X10);
    let brake_pressed = rd32(inp + IN_VAR_BRAKE_PRESSED);
    let gear_pn_ok = rd32(inp + IN_VAR_GEAR_PN_OK);
    let clutch_pressed = rd32(inp + IN_VAR_CLUTCH_PRESSED);
    let clutch_sw_mv = rd32(inp + IN_VAR_CLUTCH_SW_MV);
    let egs_hb_ok = rd32(inp + IN_VAR_EGS_HB_OK);
    let egs_tq_req_nm = rd32(inp + IN_VAR_EGS_TQ_REQ_NM);
    let vtg_hb_ok = rd32(inp + IN_VAR_VTG_HB_OK);
    let vtg_tq_limit_nm = rd32(inp + IN_VAR_VTG_TQ_LIMIT_NM);
    let premair_mv = rd32(inp + IN_VAR_PREMAIR_MV);
    let gpf_dp_kpa = rd32(inp + IN_VAR_GPF_DP_KPA);

    let mut fault_mask: u32 = 0;

    // 1. N26 SULEV PremAir (DOR) Radiator Sensor (suppressed on N20_ULEV)
    let premair_fault: u32 = if is_sulev {
        if premair_mv < 200 || premair_mv > 4800 {
            dsm::rust_dsm_report(DFC_PREMAIR_SULEV, 1);
            fault_mask |= FAULT_BIT_PREMAIR;
            1
        } else {
            0
        }
    } else {
        0
    };

    // 2. Transmission: ZF8HP Auto vs. 6MT Manual
    let mut tq_cap: u32 = BASE_N20_TORQUE_CAP_NM;
    let crank_interlock_ok: u32;
    let mut egs_timeout_fault: u32 = 0;
    let mut clutch_fault: u32 = 0;

    if !is_6mt {
        // AUTO_ZF8HP: P/N + brake interlock, EGS shift torque cut, EGS CAN heartbeat
        crank_interlock_ok = if brake_pressed != 0 && gear_pn_ok != 0 { 1 } else { 0 };
        if egs_tq_req_nm != 0 && egs_tq_req_nm < tq_cap {
            tq_cap = egs_tq_req_nm;
        }
        if egs_hb_ok == 0 {
            egs_timeout_fault = 1;
            dsm::rust_dsm_report(DFC_EGS_CAN_TIMEOUT, 1);
            fault_mask |= FAULT_BIT_EGS;
        }
    } else {
        // MANUAL_6MT: clutch interlock, suppress EGS timeout, monitor clutch switch voltage
        crank_interlock_ok = if clutch_pressed != 0 { 1 } else { 0 };
        if clutch_sw_mv < 200 || clutch_sw_mv > 4800 {
            clutch_fault = 1;
            dsm::rust_dsm_report(DFC_CLUTCH_SW_FAULT, 1);
            fault_mask |= FAULT_BIT_CLUTCH;
        }
    }

    // 3. Drivetrain: RWD sDrive vs. AWD xDrive (VTG transfer case)
    let mut vtg_timeout_fault: u32 = 0;
    if is_xdrive {
        if vtg_tq_limit_nm != 0 && vtg_tq_limit_nm < tq_cap {
            tq_cap = vtg_tq_limit_nm;
        }
        if vtg_hb_ok == 0 {
            vtg_timeout_fault = 1;
            dsm::rust_dsm_report(DFC_VTG_XDRIVE_TIMEOUT, 1);
            fault_mask |= FAULT_BIT_VTG;
        }
    }

    // 4. Regional Emissions: US EPA/CARB vs. EU ECE vs. China GB6 (GPF)
    let evap_en: u32 = if region == REGION_EU_ECE { 0 } else { 1 };
    let osc_thresh: u32 = if is_sulev { 600 } else { 750 };
    let evap_thresh: u32 = if is_sulev { 80 } else { 120 };
    let readiness_mask: u32 = if region == REGION_EU_ECE { 0x3F } else { 0x7F };

    let gpf_fault: u32 = if region == REGION_CN_GB6 && gpf_dp_kpa > 35 {
        dsm::rust_dsm_report(DFC_CN_GPF_DP_FAULT, 1);
        fault_mask |= FAULT_BIT_GPF;
        1
    } else {
        0
    };

    // 5. Drive Mode Pedal Shaping (ECO_PRO 75% / COMFORT 100% / SPORT 125%, capped at 1000)
    let raw_clamped = if raw_pedal_x10 > 1000 { 1000 } else { raw_pedal_x10 };
    let shaped_raw: u32 = if drive_mode == MODE_ECO_PRO {
        (raw_clamped * 75) / 100
    } else if drive_mode == MODE_SPORT {
        (raw_clamped * 125) / 100
    } else {
        raw_clamped
    };
    let shaped_pedal = if shaped_raw > 1000 { 1000 } else { shaped_raw };

    // Write VariantState back to DSPR
    wr32(st + OFF_VAR_CRANK_INTERLOCK_OK, crank_interlock_ok);
    wr32(st + OFF_VAR_SHAPED_PEDAL_X10, shaped_pedal);
    wr32(st + OFF_VAR_EFFECTIVE_TQ_CAP_NM, tq_cap);
    wr32(st + OFF_VAR_PREMAIR_FAULT, premair_fault);
    wr32(st + OFF_VAR_EGS_TIMEOUT_FAULT, egs_timeout_fault);
    wr32(st + OFF_VAR_CLUTCH_FAULT, clutch_fault);
    wr32(st + OFF_VAR_VTG_TIMEOUT_FAULT, vtg_timeout_fault);
    wr32(st + OFF_VAR_GPF_FAULT, gpf_fault);
    wr32(st + OFF_VAR_EVAP_MON_ENABLED, evap_en);
    wr32(st + OFF_VAR_OSC_THRESH_X1000, osc_thresh);
    wr32(st + OFF_VAR_EVAP_THRESH_PA, evap_thresh);
    wr32(st + OFF_VAR_READINESS_MASK, readiness_mask);

    fault_mask
}
