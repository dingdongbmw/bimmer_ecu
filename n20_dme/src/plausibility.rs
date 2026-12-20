//! Task 35: 24 Individual N20B20O0 Sensor Plausibility & Electrical Diagnostics.
//!
//! Live telemetry lives at fixed DSPR address `0xD001_CD80` (`PlausibilityState`, 64 bytes),
//! and caller/HIL/SIL sensor snapshots live at `0xD001_CDC0` (`PlausSensorInput`, 64 bytes),
//! cleanly after `ObdSafetyState` (`0xD001_CD00`) and below `SAFE_CSA_BASE = 0xD001_D000`.
//!
//! Every triggered monitor `M00..M23` reports a **distinct, real** Bosch MEVD17.2.9 DFC
//! index via `dsm::rust_dsm_report(DFC_PLAUS[i], 1)`, surfacing 24 genuine BMW 24-bit DTCs
//! through `rust_dfes_read()` / UDS `0x19 02 FF`.
//!
//! Note: Uses constant `MON_BIT_MASK` lookup table instead of variable bit-shifts (`1 << i`)
//! to remain 100% immune to Unicorn 2.1.4 TriCore `insert` (`0xD7`) emulation quirks.

use crate::dsm::{dfc_to_dtc24, rust_dsm_report};
use crate::regs::*;

// ---------------------------------------------------------------------------
// PlausibilityState DSPR Telemetry Layout (0xD001_CD80, 64 bytes = 16 x u32)
// ---------------------------------------------------------------------------

#[repr(C)]
pub struct PlausibilityState {
    pub active_mask_lo: u32,       // +0x00: monitors 0..23 bitmask (1 = fault active)
    pub active_count: u32,         // +0x04: count of active faults in last eval
    pub koeo_checked: u32,         // +0x08: 1 once KOEO (rpm == 0) check has run
    pub last_dfc_triggered: u32,   // +0x0C: last Bosch DFC index triggered
    pub last_dtc24_triggered: u32, // +0x10: last BMW 24-bit DTC triggered
    pub maf_expected_mg_s: u32,    // +0x14: Speed-Density expected MAF (mg/s)
    pub boost_err_kpa: i32,        // +0x18: boost_kpa - boost_target_kpa (kPa)
    pub rail_err_bar: i32,         // +0x1C: rail_bar - rail_target_bar (bar)
    pub eval_count: u32,           // +0x20: total rust_plausibility_eval() invocations
    pub reserved: [u32; 7],        // +0x24..+0x3C: reserved (zeroed)
}

pub const OFF_PLAUS_ACTIVE_MASK_LO: u32 = 0x00;
pub const OFF_PLAUS_ACTIVE_COUNT: u32 = 0x04;
pub const OFF_PLAUS_KOEO_CHECKED: u32 = 0x08;
pub const OFF_PLAUS_LAST_DFC: u32 = 0x0C;
pub const OFF_PLAUS_LAST_DTC24: u32 = 0x10;
pub const OFF_PLAUS_MAF_EXPECTED: u32 = 0x14;
pub const OFF_PLAUS_BOOST_ERR: u32 = 0x18;
pub const OFF_PLAUS_RAIL_ERR: u32 = 0x1C;
pub const OFF_PLAUS_EVAL_COUNT: u32 = 0x20;

// ---------------------------------------------------------------------------
// PlausSensorInput DSPR Snapshot Layout (0xD001_CDC0, 64 bytes = 16 x u32)
// ---------------------------------------------------------------------------

#[repr(C)]
pub struct PlausSensorInput {
    pub rpm_x4: u32,           // [0]  +0x00: engine speed (0.25 rpm/LSB)
    pub maf_mg_s: u32,         // [1]  +0x04: measured MAF (mg/s)
    pub maf_mv: u32,           // [2]  +0x08: MAF sensor voltage (mV)
    pub map_kpa: u32,          // [3]  +0x0C: intake manifold pressure MAP (kPa)
    pub map_mv: u32,           // [4]  +0x10: MAP sensor voltage (mV)
    pub boost_kpa: u32,        // [5]  +0x14: charge-pipe boost TMAP pressure (kPa)
    pub boost_target_kpa: u32, // [6]  +0x18: boost pressure target (kPa)
    pub baro_kpa: u32,         // [7]  +0x1C: ambient barometric pressure (kPa)
    pub rail_bar: u32,         // [8]  +0x20: HDP rail pressure actual (bar)
    pub rail_target_bar: u32,  // [9]  +0x24: HDP rail pressure target (bar)
    pub lpfp_kpa: u32,         // [10] +0x28: EKPS low-pressure fuel supply (kPa)
    pub ect_c_x10_bias: u32,   // [11] +0x2C: ECT (0.1 C) + 1000 bias
    pub iat_c_x10_bias: u32,   // [12] +0x30: IAT (0.1 C) + 1000 bias
    pub oil_kpa: u32,          // [13] +0x34: engine oil pressure (kPa)
    pub app1_mv_app2_mv: u32,  // [14] +0x38: (app1_mv << 16) | (app2_mv & 0xFFFF)
    pub flags_and_vbat: u32,   // [15] +0x3C: (vbat_mv & 0xFFFF) | ((cam_err & 0xFF) << 16) | ((vvt_err & 0xFF) << 24)
}

pub const IN_RPM_X4: u32 = 0x00;
pub const IN_MAF_MG_S: u32 = 0x04;
pub const IN_MAF_MV: u32 = 0x08;
pub const IN_MAP_KPA: u32 = 0x0C;
pub const IN_MAP_MV: u32 = 0x10;
pub const IN_BOOST_KPA: u32 = 0x14;
pub const IN_BOOST_TARGET_KPA: u32 = 0x18;
pub const IN_BARO_KPA: u32 = 0x1C;
pub const IN_RAIL_BAR: u32 = 0x20;
pub const IN_RAIL_TARGET_BAR: u32 = 0x24;
pub const IN_LPFP_KPA: u32 = 0x28;
pub const IN_ECT_BIAS: u32 = 0x2C;
pub const IN_IAT_BIAS: u32 = 0x30;
pub const IN_OIL_KPA: u32 = 0x34;
pub const IN_APP1_APP2: u32 = 0x38;
pub const IN_FLAGS_VBAT: u32 = 0x3C;

// ---------------------------------------------------------------------------
// 24 Distinct Real Bosch MEVD17.2.9 DFC Indices (verified in generated_tables.c)
// ---------------------------------------------------------------------------

/// Monitor M00..M23 -> Real Bosch MEVD17.2.9 DFC index -> BMW 24-bit DTC:
///   M00: DFC 1054 -> 0x102A32 (MAF electrical low / short to GND)
///   M01: DFC 1053 -> 0x102A22 (MAF electrical high / short to B+)
///   M02: DFC  464 -> 0x101F01 (MAF vs. MAP Speed-Density air mass plausibility)
///   M03: DFC  582 -> 0x104302 (MAP electrical low / short to GND)
///   M04: DFC  581 -> 0x104301 (MAP electrical high / short to B+)
///   M05: DFC 1182 -> 0x104B01 (KOEO Baro vs. MAP plausibility)
///   M06: DFC 1196 -> 0x121002 (Charge-pipe Boost TMAP low/open)
///   M07: DFC 1195 -> 0x121001 (Charge-pipe Boost TMAP high/short)
///   M08: DFC 1197 -> 0x12152F (KOEO Baro vs. Boost TMAP plausibility)
///   M09: DFC  558 -> 0x120308 (Boost underboost deviation)
///   M10: DFC  559 -> 0x120208 (Boost overboost deviation)
///   M11: DFC  848 -> 0x119302 (HDP rail pressure sensor low/short)
///   M12: DFC  847 -> 0x119301 (HDP rail pressure sensor high/short)
///   M13: DFC 1023 -> 0x11A002 (HDP rail pressure too low vs. target)
///   M14: DFC 1022 -> 0x11A001 (HDP rail pressure too high vs. target)
///   M15: DFC  551 -> 0x11A201 (EKPS low-pressure fuel too low)
///   M16: DFC 1273 -> 0x10A001 (ECT sensor electrical range fault)
///   M17: DFC 1278 -> 0x10AA20 (Cold-soak ECT vs. IAT plausibility)
///   M18: DFC 1285 -> 0x1D2008 (Thermostat stuck open / slow warmup)
///   M19: DFC 1252 -> 0x108A01 (IAT sensor electrical range fault)
///   M20: DFC  568 -> 0x1C2001 (Engine oil pressure too low for RPM)
///   M21: DFC  831 -> 0x100C08 (APP1 vs. APP2 dual pedal 2:1 ratio fault)
///   M22: DFC  936 -> 0x130E20 (Crank vs. Cam phase correlation fault)
///   M23: DFC 1322 -> 0x133010 (Valvetronic lift tracking / BSD voltage fault)
static DFC_PLAUS: [u16; 24] = [
    1054, 1053, 464, 582, 581, 1182,
    1196, 1195, 1197, 558, 559, 848,
    847, 1023, 1022, 551, 1273, 1278,
    1285, 1252, 568, 831, 936, 1322,
];

/// Constant bitmask table for M00..M23 (avoids TriCore variable shift `insert` 0xD7).
static MON_BIT_MASK: [u32; 24] = [
    0x0000_0001, 0x0000_0002, 0x0000_0004, 0x0000_0008,
    0x0000_0010, 0x0000_0020, 0x0000_0040, 0x0000_0080,
    0x0000_0100, 0x0000_0200, 0x0000_0400, 0x0000_0800,
    0x0000_1000, 0x0000_2000, 0x0000_4000, 0x0000_8000,
    0x0001_0000, 0x0002_0000, 0x0004_0000, 0x0008_0000,
    0x0010_0000, 0x0020_0000, 0x0040_0000, 0x0080_0000,
];

/// Reset `PlausibilityState` (`0xD001_CD80`) and `PlausSensorInput` (`0xD001_CDC0`).
#[no_mangle]
pub extern "C" fn rust_plausibility_reset() {
    let st = ADDR_PLAUSIBILITY_STATE;
    let inp = ADDR_PLAUS_SENSOR_INPUT;
    let mut i: u32 = 0;
    while i < 16 {
        wr32(st + i * 4, 0);
        wr32(inp + i * 4, 0);
        i += 1;
    }
}

/// Evaluate all 24 N20B20O0 sensor plausibility & electrical monitors (`M00..M23`)
/// from the `PlausSensorInput` snapshot at `0xD001_CDC0`, write telemetry to
/// `PlausibilityState` at `0xD001_CD80`, report every triggered monitor's real
/// Bosch DFC via `dsm::rust_dsm_report(DFC_PLAUS[i], 1)`, and return `active_mask_lo`.
#[no_mangle]
pub extern "C" fn rust_plausibility_eval() -> u32 {
    let st = ADDR_PLAUSIBILITY_STATE;
    let inp = ADDR_PLAUS_SENSOR_INPUT;

    let rpm_x4 = rd32(inp + IN_RPM_X4);
    let rpm = rpm_x4 >> 2;
    let maf_mg_s = rd32(inp + IN_MAF_MG_S);
    let maf_mv = rd32(inp + IN_MAF_MV);
    let map_kpa = rd32(inp + IN_MAP_KPA);
    let map_mv = rd32(inp + IN_MAP_MV);
    let boost_kpa = rd32(inp + IN_BOOST_KPA);
    let boost_target_kpa = rd32(inp + IN_BOOST_TARGET_KPA);
    let baro_kpa = rd32(inp + IN_BARO_KPA);
    let rail_bar = rd32(inp + IN_RAIL_BAR);
    let rail_target_bar = rd32(inp + IN_RAIL_TARGET_BAR);
    let lpfp_kpa = rd32(inp + IN_LPFP_KPA);
    let ect_c_x10: i32 = (rd32(inp + IN_ECT_BIAS) as i32) - 1000;
    let iat_c_x10: i32 = (rd32(inp + IN_IAT_BIAS) as i32) - 1000;
    let oil_kpa = rd32(inp + IN_OIL_KPA);
    let app_packed = rd32(inp + IN_APP1_APP2);
    let app1_mv: i32 = ((app_packed >> 16) & 0xFFFF) as i32;
    let app2_mv: i32 = (app_packed & 0xFFFF) as i32;
    let fv_packed = rd32(inp + IN_FLAGS_VBAT);
    let vbat_mv = fv_packed & 0xFFFF;
    let cam_phase_err_deg = (fv_packed >> 16) & 0xFF;
    let vvt_err_mm_x10 = (fv_packed >> 24) & 0xFF;

    // Derived diagnostics stored in PlausibilityState
    let boost_err_kpa: i32 = (boost_kpa as i32) - (boost_target_kpa as i32);
    let rail_err_bar: i32 = (rail_bar as i32) - (rail_target_bar as i32);

    // Speed-Density expected MAF for N20B20O0 (Vd = 2.0 L, VE = 0.85, R = 0.28705):
    // m_dot [mg/s] = ((map_kpa * rpm) / 100) * 4935 / T_K
    let t_k_raw: i32 = (iat_c_x10 / 10) + 273;
    let t_k: u32 = clamp_i32(t_k_raw, 220, 420) as u32;
    let map_rpm_scaled: u32 = (map_kpa.wrapping_mul(rpm)) / 100;
    let maf_expected_mg_s: u32 = map_rpm_scaled.wrapping_mul(4935) / t_k;

    let mut fault_flags: [u8; 24] = [0; 24];

    // --- Electrical range checks first (used for FIM inhibition of dependent plausibility) ---
    let maf_elec_bad = maf_mv < 200 || maf_mv > 4800;
    let map_elec_bad = map_mv < 200 || map_mv > 4850;
    let boost_elec_bad = boost_kpa < 20 || boost_kpa > 320;
    let rail_elec_bad = (rpm > 0 && rail_bar < 10) || rail_bar > 250;
    let ect_elec_bad = ect_c_x10 < -450 || ect_c_x10 > 1450;
    let iat_elec_bad = iat_c_x10 < -450 || iat_c_x10 > 1250;

    // M00: MAF electrical low (< 200 mV)
    if maf_mv < 200 {
        fault_flags[0] = 1;
    }
    // M01: MAF electrical high (> 4800 mV)
    if maf_mv > 4800 {
        fault_flags[1] = 1;
    }
    // M02: MAF vs. MAP Speed-Density cross-check (rpm >= 1000, |maf - exp| > 35%)
    if rpm >= 1000 && !maf_elec_bad && !map_elec_bad && !iat_elec_bad && maf_expected_mg_s > 0 {
        let diff = abs_i32((maf_mg_s as i32) - (maf_expected_mg_s as i32)) as u32;
        if diff.wrapping_mul(100) > maf_expected_mg_s.wrapping_mul(35) {
            fault_flags[2] = 1;
        }
    }

    // M03: MAP electrical low (< 200 mV)
    if map_mv < 200 {
        fault_flags[3] = 1;
    }
    // M04: MAP electrical high (> 4850 mV)
    if map_mv > 4850 {
        fault_flags[4] = 1;
    }
    // M05: KOEO Baro vs. MAP plausibility (rpm == 0, |map - baro| > 15 kPa)
    if rpm == 0 && !map_elec_bad {
        let diff = abs_i32((map_kpa as i32) - (baro_kpa as i32));
        if diff > 15 {
            fault_flags[5] = 1;
        }
    }

    // M06: Charge-pipe Boost TMAP low/open (< 20 kPa)
    if boost_kpa < 20 {
        fault_flags[6] = 1;
    }
    // M07: Charge-pipe Boost TMAP high/short (> 320 kPa)
    if boost_kpa > 320 {
        fault_flags[7] = 1;
    }
    // M08: KOEO Baro vs. Boost TMAP plausibility (rpm == 0, |boost - baro| > 15 kPa)
    if rpm == 0 && !boost_elec_bad {
        let diff = abs_i32((boost_kpa as i32) - (baro_kpa as i32));
        if diff > 15 {
            fault_flags[8] = 1;
        }
    }
    // M09: Boost underboost deviation (rpm >= 2000, target >= 150, boost + 35 < target)
    if rpm >= 2000
        && !boost_elec_bad
        && boost_target_kpa >= 150
        && boost_kpa.wrapping_add(35) < boost_target_kpa
    {
        fault_flags[9] = 1;
    }
    // M10: Boost overboost deviation (rpm >= 1500, boost > target + 35)
    if rpm >= 1500 && !boost_elec_bad && boost_kpa > boost_target_kpa.wrapping_add(35) {
        fault_flags[10] = 1;
    }

    // M11: Rail pressure (HDP) sensor low/short (rpm > 0, rail_bar < 10)
    if rpm > 0 && rail_bar < 10 {
        fault_flags[11] = 1;
    }
    // M12: Rail pressure (HDP) sensor high/short (rail_bar > 250 bar)
    if rail_bar > 250 {
        fault_flags[12] = 1;
    }
    // M13: Rail pressure too low vs. target (rpm >= 800, rail + 30 < target)
    if rpm >= 800 && !rail_elec_bad && rail_bar.wrapping_add(30) < rail_target_bar {
        fault_flags[13] = 1;
    }
    // M14: Rail pressure too high vs. target (rpm >= 800, rail > target + 35)
    if rpm >= 800 && !rail_elec_bad && rail_bar > rail_target_bar.wrapping_add(35) {
        fault_flags[14] = 1;
    }
    // M15: Low-pressure fuel (EKPS) too low (rpm >= 600, lpfp_kpa < 300)
    if rpm >= 600 && lpfp_kpa < 300 {
        fault_flags[15] = 1;
    }

    // M16: ECT sensor electrical range fault (< -45.0 C or > 145.0 C)
    if ect_elec_bad {
        fault_flags[16] = 1;
    }
    // M17: Cold-soak ECT vs. IAT plausibility (rpm == 0, |ect - iat| > 25.0 C)
    if rpm == 0 && !ect_elec_bad && !iat_elec_bad {
        let diff = abs_i32(ect_c_x10 - iat_c_x10);
        if diff > 250 {
            fault_flags[17] = 1;
        }
    }
    // M18: Thermostat stuck open / slow warmup (rpm >= 1000, map >= 50 kPa, ect < 60.0 C)
    if rpm >= 1000 && !ect_elec_bad && map_kpa >= 50 && ect_c_x10 < 600 {
        fault_flags[18] = 1;
    }
    // M19: IAT sensor electrical range fault (< -45.0 C or > 125.0 C)
    if iat_elec_bad {
        fault_flags[19] = 1;
    }

    // M20: Oil pressure too low for RPM (rpm >= 1500, oil_kpa < 120)
    if rpm >= 1500 && oil_kpa < 120 {
        fault_flags[20] = 1;
    }
    // M21: Dual pedal potentiometer APP1 vs. APP2 2:1 ratio (|app1 - 2*app2| > 300 mV)
    let app_diff = abs_i32(app1_mv - (app2_mv * 2));
    if app_diff > 300 {
        fault_flags[21] = 1;
    }
    // M22: Crank vs. Cam phase correlation (> 18 deg)
    if cam_phase_err_deg > 18 {
        fault_flags[22] = 1;
    }
    // M23: Valvetronic resolver lift error (> 2.0 mm) OR running BSD battery voltage (< 10.5V or > 15.8V)
    if vvt_err_mm_x10 > 20 || (rpm > 0 && (vbat_mv < 10500 || vbat_mv > 15800)) {
        fault_flags[23] = 1;
    }

    // Aggregate bitmask, count, and report each triggered monitor to Bosch DSM/DFES
    let mut active_mask: u32 = 0;
    let mut active_cnt: u32 = 0;
    let mut last_dfc: u32 = rd32(st + OFF_PLAUS_LAST_DFC);
    let mut last_dtc: u32 = rd32(st + OFF_PLAUS_LAST_DTC24);

    let mut i: usize = 0;
    while i < 24 {
        if fault_flags[i] != 0 {
            active_mask |= MON_BIT_MASK[i];
            active_cnt += 1;
            let dfc = DFC_PLAUS[i];
            rust_dsm_report(dfc as u32, 1);
            last_dfc = dfc as u32;
            last_dtc = dfc_to_dtc24(dfc);
        }
        i += 1;
    }

    let koeo_checked = if rpm == 0 {
        1
    } else {
        rd32(st + OFF_PLAUS_KOEO_CHECKED)
    };
    let eval_cnt = rd32(st + OFF_PLAUS_EVAL_COUNT).wrapping_add(1);

    wr32(st + OFF_PLAUS_ACTIVE_MASK_LO, active_mask);
    wr32(st + OFF_PLAUS_ACTIVE_COUNT, active_cnt);
    wr32(st + OFF_PLAUS_KOEO_CHECKED, koeo_checked);
    wr32(st + OFF_PLAUS_LAST_DFC, last_dfc);
    wr32(st + OFF_PLAUS_LAST_DTC24, last_dtc);
    wr32(st + OFF_PLAUS_MAF_EXPECTED, maf_expected_mg_s);
    wr32_i(st + OFF_PLAUS_BOOST_ERR, boost_err_kpa);
    wr32_i(st + OFF_PLAUS_RAIL_ERR, rail_err_bar);
    wr32(st + OFF_PLAUS_EVAL_COUNT, eval_cnt);

    active_mask
}
