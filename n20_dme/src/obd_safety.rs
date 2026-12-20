//! Task 34: OBD-II Emissions (Catalyst OSC, EVAP Leak/Purge, Mode 0x01 PID 0x01
//! Readiness & MIL), Crank-Acceleration Misfire Detection, ISO 26262 EGAS Level 2/3
//! Torque Monitoring, and Auto Start-Stop (`MSA`) / Cruise-LIM.
//!
//! Live telemetry lives at fixed DSPR address `0xD001_CD00` (`ObdSafetyState`, 80 bytes),
//! after `Cy320State` (`0xD001_CC80`) and cleanly below `SAFE_CSA_BASE = 0xD001_D000`.
//!
//! Every detected misfire, catalyst degradation, EVAP leak, or EGAS L2/L3 torque
//! plausibility violation reports a **real** Bosch MEVD17.2.9 DFC index via
//! `dsm::rust_dsm_report(dfc_id, 1)`, surfacing genuine BMW 24-bit DTCs through
//! `rust_dfes_read()` / UDS `0x19 02 FF`.

use crate::dsm::rust_dsm_report;
use crate::regs::*;

// ---------------------------------------------------------------------------
// ObdSafetyState DSPR Telemetry Layout (0xD001_CD00, 80 bytes = 20 x u32)
// ---------------------------------------------------------------------------

#[repr(C)]
pub struct ObdSafetyState {
    pub misfire_cnt_200: [u32; 4],  // +0x00..+0x0C: 200-rev catalyst-damaging window per cyl
    pub misfire_cnt_1000: [u32; 4], // +0x10..+0x1C: 1000-rev emission window per cyl
    pub misfire_fuel_cut_mask: u32, // +0x20: bit0..3 = Cyl 1..4 fuel cut active
    pub osc_ratio_x1000: u32,       // +0x24: rear/front O2 amplitude ratio (>750 = degraded cat)
    pub evap_leak_pa: u32,          // +0x28: tank pressure decay (>120 Pa = leak)
    pub obd_readiness_mask: u32,    // +0x2C: bit0=MIS,1=FUEL,2=COMP,3=CAT,4=O2,5=O2_HTR,6=EVAP
    pub mil_state: u32,             // +0x30: 0=OFF, 1=STEADY, 2=FLASHING_CAT_DAMAGE
    pub egas_level: u32,            // +0x34: 0=OK, 1=L2_TORQUE_LIMP, 2=L3_HARD_CUTOFF
    pub egas_viol_cnt: u32,         // +0x38: consecutive torque plausibility violations
    pub brake_override_active: u32, // +0x3C: 1 = brake + accelerator > 15% override active
    pub msa_state: u32,             // +0x40: 0=INHIBITED, 1=READY, 2=AUTO_STOPPED, 3=AUTO_RESTARTING
    pub msa_inhibit_mask: u32,      // +0x44: bit0=COLD,1=LOW_SOC,2=AC,3=HOOD,4=NO_BRAKE
    pub cruise_lim_active: u32,     // +0x48: 1 = speed limiter active
    pub cruise_tq_cap_nm: u32,      // +0x4C: torque ceiling in Nm (0 when LIM active, 400 uncapped)
}

pub const OFF_MISFIRE_CNT_200_0: u32 = 0x00;
pub const OFF_MISFIRE_CNT_1000_0: u32 = 0x10;
pub const OFF_MISFIRE_FUEL_CUT_MASK: u32 = 0x20;
pub const OFF_OSC_RATIO_X1000: u32 = 0x24;
pub const OFF_EVAP_LEAK_PA: u32 = 0x28;
pub const OFF_OBD_READINESS_MASK: u32 = 0x2C;
pub const OFF_MIL_STATE: u32 = 0x30;
pub const OFF_EGAS_LEVEL: u32 = 0x34;
pub const OFF_EGAS_VIOL_CNT: u32 = 0x38;
pub const OFF_BRAKE_OVERRIDE_ACTIVE: u32 = 0x3C;
pub const OFF_MSA_STATE: u32 = 0x40;
pub const OFF_MSA_INHIBIT_MASK: u32 = 0x44;
pub const OFF_CRUISE_LIM_ACTIVE: u32 = 0x48;
pub const OFF_CRUISE_TQ_CAP_NM: u32 = 0x4C;

// ---------------------------------------------------------------------------
// OBD-II Readiness Bits (Mode 0x01 PID 0x01)
// ---------------------------------------------------------------------------

pub const READY_MISFIRE: u32 = 1 << 0;
pub const READY_FUEL: u32 = 1 << 1;
pub const READY_COMP: u32 = 1 << 2;
pub const READY_CAT: u32 = 1 << 3;
pub const READY_O2: u32 = 1 << 4;
pub const READY_O2_HTR: u32 = 1 << 5;
pub const READY_EVAP: u32 = 1 << 6;

// ---------------------------------------------------------------------------
// MSA Inhibit Bits & States
// ---------------------------------------------------------------------------

pub const MSA_INHIB_COLD_ECT: u32 = 1 << 0;
pub const MSA_INHIB_LOW_SOC: u32 = 1 << 1;
pub const MSA_INHIB_AC_REQ: u32 = 1 << 2;
pub const MSA_INHIB_HOOD_OPEN: u32 = 1 << 3;
pub const MSA_INHIB_NO_BRAKE: u32 = 1 << 4;

pub const MSA_STATE_INHIBITED: u32 = 0;
pub const MSA_STATE_READY: u32 = 1;
pub const MSA_STATE_AUTO_STOPPED: u32 = 2;
pub const MSA_STATE_AUTO_RESTARTING: u32 = 3;

pub const CRUISE_TQ_UNCAPPED_NM: u32 = 400;

// ---------------------------------------------------------------------------
// Real Bosch MEVD17.2.9 DFC Indices (verified in generated_tables.c)
// ---------------------------------------------------------------------------

/// Cylinder 1..4 Misfire (injection switched off / cat-damaging):
///   Cyl 1 -> DFC 1107 (0x140101)
///   Cyl 2 -> DFC 1116 (0x140201)
///   Cyl 3 -> DFC 1110 (0x140301)
///   Cyl 4 -> DFC 1113 (0x140401)
static DFC_MISFIRE: [u16; 4] = [1107, 1116, 1110, 1113];
static CYL_BIT_MASK: [u8; 4] = [0x01, 0x02, 0x04, 0x08];

/// Catalyst Efficiency Below Threshold (P0420) -> BMW DTC 0x180001
pub const DFC_CAT_EFF: u32 = 1296;

/// EVAP System Leak Detected -> BMW DTC 0x190302
pub const DFC_EVAP_LEAK: u32 = 1155;

/// ISO 26262 EGAS Level 2 Torque Plausibility Fault -> BMW DTC 0x1F0513
pub const DFC_EGAS_L2: u32 = 840;

/// ISO 26262 EGAS Level 3 Hard Torque Cutoff Fault -> BMW DTC 0x1F0515
pub const DFC_EGAS_L3: u32 = 842;

/// Reset `ObdSafetyState` at `0xD001_CD00`.
#[no_mangle]
pub extern "C" fn rust_obd_safety_reset() {
    let base = ADDR_OBD_SAFETY_STATE;
    let mut i: u32 = 0;
    while i < 20 {
        wr32(base + i * 4, 0);
        i += 1;
    }
    wr32(base + OFF_CRUISE_TQ_CAP_NM, CRUISE_TQ_UNCAPPED_NM);
}

/// Crank-acceleration roughness misfire evaluation per cylinder (`cyl = 1..=4`).
///
/// - Computes `delta_dt = seg_dt_us.saturating_sub(prev_seg_dt_us)`.
/// - Speed-scaled threshold: `thresh_us = prev_seg_dt_us / 12` (~8.3% segment slowdown).
/// - If `delta_dt > thresh_us && prev_seg_dt_us > 0`, increments `misfire_cnt_200[idx]`
///   and `misfire_cnt_1000[idx]`.
/// - When `misfire_cnt_200[idx] >= 10` (5% cat-damaging rate): sets `misfire_fuel_cut_mask |= 1 << idx`,
///   sets `mil_state = 2` (`FLASHING_CAT_DAMAGE`), and reports `DFC_MISFIRE[idx]` via `rust_dsm_report`.
/// - Marks `obd_readiness_mask |= 0x07` (Misfire/Fuel/Comp ready).
/// - Returns `misfire_fuel_cut_mask`.
#[no_mangle]
pub extern "C" fn rust_misfire_eval(
    cyl: u32,
    seg_dt_us: u32,
    prev_seg_dt_us: u32,
    rpm_x4: u32,
) -> u32 {
    let base = ADDR_OBD_SAFETY_STATE;
    if cyl < 1 || cyl > 4 {
        return rd32(base + OFF_MISFIRE_FUEL_CUT_MASK);
    }

    let idx = cyl - 1;
    let off = idx * 4;
    let delta_dt = if seg_dt_us > prev_seg_dt_us {
        seg_dt_us - prev_seg_dt_us
    } else {
        0
    };
    let thresh_us = prev_seg_dt_us / 12;

    if delta_dt > thresh_us && prev_seg_dt_us > 0 && rpm_x4 > 0 {
        let c200 = rd32(base + OFF_MISFIRE_CNT_200_0 + off).wrapping_add(1);
        let c1000 = rd32(base + OFF_MISFIRE_CNT_1000_0 + off).wrapping_add(1);
        wr32(base + OFF_MISFIRE_CNT_200_0 + off, c200);
        wr32(base + OFF_MISFIRE_CNT_1000_0 + off, c1000);

        if c200 >= 10 {
            let fcm = rd32(base + OFF_MISFIRE_FUEL_CUT_MASK) | (CYL_BIT_MASK[idx as usize] as u32);
            wr32(base + OFF_MISFIRE_FUEL_CUT_MASK, fcm);
            wr32(base + OFF_MIL_STATE, 2);
            rust_dsm_report(DFC_MISFIRE[idx as usize] as u32, 1);
        }
    }

    let readiness =
        rd32(base + OFF_OBD_READINESS_MASK) | READY_MISFIRE | READY_FUEL | READY_COMP;
    wr32(base + OFF_OBD_READINESS_MASK, readiness);
    rd32(base + OFF_MISFIRE_FUEL_CUT_MASK)
}

/// OBD-II Catalyst Oxygen Storage Capacity (OSC) & EVAP leak monitor.
///
/// - Runs when engine is warmed up (`ect_c_x10 >= 750`, `75.0 C`).
/// - `osc_ratio_x1000 = (rear_o2_amp_mv * 1000) / max(front_o2_amp_mv, 1)`.
/// - `osc_ratio_x1000 > 750` -> reports `DFC_CAT_EFF` (`0x180001`), sets `mil_state = max(mil, 1)`.
/// - Marks `READY_CAT | READY_O2 | READY_O2_HTR` (`0x38`).
/// - `evap_decay_pa > 120` -> reports `DFC_EVAP_LEAK` (`0x190302`), sets `mil_state = max(mil, 1)`.
/// - Marks `READY_EVAP` (`0x40`).
/// - Returns `obd_readiness_mask`.
#[no_mangle]
pub extern "C" fn rust_emissions_eval(
    front_o2_amp_mv: u32,
    rear_o2_amp_mv: u32,
    evap_decay_pa: u32,
    ect_c_x10: i32,
) -> u32 {
    let base = ADDR_OBD_SAFETY_STATE;
    let mut readiness = rd32(base + OFF_OBD_READINESS_MASK);
    if ect_c_x10 < 750 {
        return readiness;
    }

    let denom = if front_o2_amp_mv > 0 {
        front_o2_amp_mv
    } else {
        1
    };
    let osc_ratio = rear_o2_amp_mv.wrapping_mul(1000) / denom;
    wr32(base + OFF_OSC_RATIO_X1000, osc_ratio);

    let mut mil = rd32(base + OFF_MIL_STATE);
    if osc_ratio > 750 {
        rust_dsm_report(DFC_CAT_EFF, 1);
        if mil < 1 {
            mil = 1;
        }
    }
    readiness |= READY_CAT | READY_O2 | READY_O2_HTR;

    wr32(base + OFF_EVAP_LEAK_PA, evap_decay_pa);
    if evap_decay_pa > 120 {
        rust_dsm_report(DFC_EVAP_LEAK, 1);
        if mil < 1 {
            mil = 1;
        }
    }
    readiness |= READY_EVAP;

    wr32(base + OFF_MIL_STATE, mil);
    wr32(base + OFF_OBD_READINESS_MASK, readiness);
    readiness
}

/// ISO 26262 EGAS Level 2 / Level 3 Torque Plausibility & Brake-Override Monitor.
///
/// - Brake-Override: `brake_pressed != 0 && pedal_pct_x10 > 150` (>15%) ->
///   `brake_override_active = 1`, `egas_level = max(egas_level, 1)` (`L2_TORQUE_LIMP`).
/// - Torque Plausibility: `actual_tq_nm > allowed_tq_nm + 25` increments `egas_viol_cnt`:
///   - `>= 3` -> `egas_level = 1` (`L2_TORQUE_LIMP`) + `DFC_EGAS_L2` (`0x1F0513`).
///   - `>= 6` -> `egas_level = 2` (`L3_HARD_CUTOFF`) + `DFC_EGAS_L3` (`0x1F0515`).
/// - Otherwise decays `egas_viol_cnt` toward 0 and clears `brake_override_active`.
/// - Returns `egas_level`.
#[no_mangle]
pub extern "C" fn rust_egas_monitor(
    pedal_pct_x10: u32,
    actual_tq_nm: i32,
    allowed_tq_nm: i32,
    brake_pressed: u32,
) -> u32 {
    let base = ADDR_OBD_SAFETY_STATE;

    let brake_ovr: u32 = if brake_pressed != 0 && pedal_pct_x10 > 150 {
        1
    } else {
        0
    };

    let mut viol = rd32(base + OFF_EGAS_VIOL_CNT);
    let mut level: u32 = 0;

    if actual_tq_nm > allowed_tq_nm.wrapping_add(25) {
        viol = viol.wrapping_add(1);
        if viol >= 6 {
            level = 2;
            rust_dsm_report(DFC_EGAS_L3, 1);
        } else if viol >= 3 {
            level = 1;
            rust_dsm_report(DFC_EGAS_L2, 1);
        }
    } else if viol > 0 {
        viol -= 1;
    }

    if brake_ovr != 0 && level < 1 {
        level = 1;
    }

    wr32(base + OFF_BRAKE_OVERRIDE_ACTIVE, brake_ovr);
    wr32(base + OFF_EGAS_VIOL_CNT, viol);
    wr32(base + OFF_EGAS_LEVEL, level);
    level
}

/// BMW Auto Start-Stop (`MSA`) & Cruise / Speed Limiter (`LIM`) Coordinator.
///
/// - Computes `msa_inhibit_mask`:
///   - `bit0`: `COLD_ECT` (`ect_c_x10 < 600`, <60.0 C)
///   - `bit1`: `LOW_SOC` (`soc_pct < 70`)
///   - `bit2`: `AC_REQ` (`ac_req != 0`)
///   - `bit3`: `HOOD_OPEN` (`hood_open != 0`)
///   - `bit4`: `NO_BRAKE` (`brake_pressed == 0`)
/// - If `msa_inhibit_mask == 0 && vss_kph == 0` -> `AUTO_STOPPED` (`2`).
/// - If previously `AUTO_STOPPED` and `brake_pressed == 0` -> `AUTO_RESTARTING` (`3`).
/// - Else if non-brake inhibit bits (`0x0F`) are clear -> `READY` (`1`); else `INHIBITED` (`0`).
/// - Speed Limiter (`LIM`): if `lim_kph > 0 && vss_kph >= lim_kph` -> `cruise_lim_active = 1`,
///   `cruise_tq_cap_nm = 0`; else `cruise_lim_active = 0`, `cruise_tq_cap_nm = 400`.
/// - Returns `msa_state`.
#[no_mangle]
pub extern "C" fn rust_msa_cruise_step(
    ect_c_x10: i32,
    soc_pct: u32,
    brake_pressed: u32,
    vss_kph: u32,
    ac_req: u32,
    hood_open: u32,
    lim_kph: u32,
) -> u32 {
    let base = ADDR_OBD_SAFETY_STATE;

    let mut inhib: u32 = 0;
    if ect_c_x10 < 600 {
        inhib |= MSA_INHIB_COLD_ECT;
    }
    if soc_pct < 70 {
        inhib |= MSA_INHIB_LOW_SOC;
    }
    if ac_req != 0 {
        inhib |= MSA_INHIB_AC_REQ;
    }
    if hood_open != 0 {
        inhib |= MSA_INHIB_HOOD_OPEN;
    }
    if brake_pressed == 0 {
        inhib |= MSA_INHIB_NO_BRAKE;
    }
    wr32(base + OFF_MSA_INHIBIT_MASK, inhib);

    let prev_msa = rd32(base + OFF_MSA_STATE);
    let msa_state = if prev_msa == MSA_STATE_AUTO_STOPPED && brake_pressed == 0 {
        MSA_STATE_AUTO_RESTARTING
    } else if inhib == 0 && vss_kph == 0 {
        MSA_STATE_AUTO_STOPPED
    } else if (inhib & 0x0F) == 0 {
        MSA_STATE_READY
    } else {
        MSA_STATE_INHIBITED
    };
    wr32(base + OFF_MSA_STATE, msa_state);

    if lim_kph > 0 && vss_kph >= lim_kph {
        wr32(base + OFF_CRUISE_LIM_ACTIVE, 1);
        wr32(base + OFF_CRUISE_TQ_CAP_NM, 0);
    } else {
        wr32(base + OFF_CRUISE_LIM_ACTIVE, 0);
        wr32(base + OFF_CRUISE_TQ_CAP_NM, CRUISE_TQ_UNCAPPED_NM);
    }

    msa_state
}
