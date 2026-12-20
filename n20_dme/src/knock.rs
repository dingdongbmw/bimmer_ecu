//! Task 30: Real TC1797 FADC Knock Control (Per-Cylinder Crank-Window DSP,
//! Individual Spark Retard & Boost Protection).
//!
//! Initializes TC1797 Fast ADC (`FADC` @ `0xF010_0400`) with exact Bosch MEVD17.2.9
//! register values extracted in Phase 1A (`mevd1729_hardware_map.json`).
//!
//! Live telemetry lives at fixed DSPR address `0xD001_CB00` (`KnockState`, 92 bytes),
//! cleanly below `SAFE_CSA_BASE = 0xD001_D000` and after `MechatronicsState` (`0xD001_CA80`).

use crate::regs::*;
use crate::scu::{wdt_lock_endinit, wdt_unlock_endinit};

// ---------------------------------------------------------------------------
// TC1797 FADC Silicon Register Addresses (0xF010_0400)
// ---------------------------------------------------------------------------
pub const ADDR_FADC_CLC: u32 = ADDR_FADC_BASE + 0x00;   // 0xF010_0400
pub const ADDR_FADC_FDR: u32 = ADDR_FADC_BASE + 0x0C;   // 0xF010_040C
pub const ADDR_FADC_ACR2: u32 = ADDR_FADC_BASE + 0x1C;  // 0xF010_041C
pub const ADDR_FADC_GCR: u32 = ADDR_FADC_BASE + 0x30;   // 0xF010_0430
pub const ADDR_FADC_CFGR2: u32 = ADDR_FADC_BASE + 0x58; // 0xF010_0458

// ---------------------------------------------------------------------------
// Knock Sensor Fault Flags
// ---------------------------------------------------------------------------
pub const KNOCK_FAULT_OPEN_CIRCUIT: u32 = 1 << 0;    // 0x01
pub const KNOCK_FAULT_SHORT_SATURATED: u32 = 1 << 1; // 0x02

// ---------------------------------------------------------------------------
// Knock Control Calibration Constants (pure integer math)
// ---------------------------------------------------------------------------
const BG_NOISE_INIT: u32 = 500;
const BG_NOISE_MIN: u32 = 100;
const RPM_X4_MIN_ACTIVE: u32 = 4000;      // 1000 rpm (0.25 rpm/LSB)
const RPM_X4_OPEN_DIAG: u32 = 6000;       // 1500 rpm
const ENERGY_OPEN_MIN: u32 = 20;
const ENERGY_SHORT_MAX: u32 = 60000;
const RETARD_MAX_X10: u32 = 120;          // 12.0 deg
const RETARD_MOD_STEP_X10: u32 = 15;      // +1.5 deg
const RETARD_SEV_STEP_X10: u32 = 30;      // +3.0 deg
const RETARD_REC_STEP_X10: u32 = 3;       // -0.3 deg
const RETARD_FAULT_FAILSAFE_X10: u32 = 60; // 6.0 deg
const QUIET_CYCLES_FOR_RECOVERY: u32 = 8;
const BOOST_CUT_TRIGGER_X10: u32 = 90;    // 9.0 deg
const BOOST_CUT_CLEAR_X10: u32 = 60;      // 6.0 deg

/// Fixed DSPR telemetry struct at `0xD001_CB00` (92 bytes, 23 x u32).
#[repr(C)]
pub struct KnockState {
    pub bg_noise: [u32; 4],           // +0x00..+0x0C: per-cyl EMA noise floor (init 500)
    pub last_energy: [u32; 4],        // +0x10..+0x1C: last crank-window integrated energy
    pub retard_deg_x10: [u32; 4],     // +0x20..+0x2C: 0..120 (0.0..12.0 deg individual retard)
    pub quiet_cycles: [u32; 4],       // +0x30..+0x3C: consecutive quiet cycles per cylinder
    pub knock_count: [u32; 4],        // +0x40..+0x4C: total knock events per cylinder
    pub sensor_fault_flags: u32,      // +0x50: bit0=OPEN_CIRCUIT, bit1=SHORT_SATURATED
    pub boost_cut_active: u32,        // +0x54: 1 when max retard >= 9.0 deg or sensor fault
    pub global_retard_deg_x10: u32,   // +0x58: max retard across cylinders (or >= 60 on fault)
}

pub const OFF_BG_NOISE0: u32 = 0x00;
pub const OFF_LAST_ENERGY0: u32 = 0x10;
pub const OFF_RETARD0: u32 = 0x20;
pub const OFF_QUIET_CYCLES0: u32 = 0x30;
pub const OFF_KNOCK_COUNT0: u32 = 0x40;
pub const OFF_SENSOR_FAULT_FLAGS: u32 = 0x50;
pub const OFF_BOOST_CUT_ACTIVE: u32 = 0x54;
pub const OFF_GLOBAL_RETARD: u32 = 0x58;

/// Initialize TC1797 Fast ADC (`FADC` @ `0xF010_0400`) using exact Bosch MEVD17.2.9
/// silicon register values from Phase 1A (`mevd1729_hardware_map.json`).
pub fn fadc_silicon_init() {
    wdt_unlock_endinit();
    wr32(ADDR_FADC_CLC, 0x0000_0000);
    wr32(ADDR_FADC_FDR, 0x0000_43FF);
    wdt_lock_endinit();

    wr32(ADDR_FADC_GCR, 0x0000_1800);
    wr32(ADDR_FADC_CFGR2, 0x0036_1885);
    wr32(ADDR_FADC_ACR2, 0x0000_0005);
}

/// Reset `KnockState` at `0xD001_CB00`: zero all counters/retards/faults and set
/// per-cylinder EMA background noise floors to `500`.
#[no_mangle]
pub extern "C" fn rust_knock_reset() {
    let base = ADDR_KNOCK_STATE;
    let mut i: u32 = 0;
    while i < 23 {
        wr32(base + i * 4, 0);
        i += 1;
    }
    let mut c: u32 = 0;
    while c < 4 {
        wr32(base + OFF_BG_NOISE0 + c * 4, BG_NOISE_INIT);
        c += 1;
    }
}

/// Process one per-cylinder crank-angle knock window sample.
///
/// - `cyl`: cylinder number `1..=4` (firing order 1-3-4-2)
/// - `rpm_x4`: engine speed in `0.25 rpm/LSB` (`4000` = `1000 rpm`)
/// - `raw_energy`: bandpass-filtered FADC window energy
/// - Returns effective spark retard for `cyl` in `0.1 deg` (`0..120`, or `60` failsafe on fault).
#[no_mangle]
pub extern "C" fn rust_knock_window_process(
    cyl: u32,
    rpm_x4: u32,
    raw_energy: u32,
) -> u32 {
    if cyl < 1 || cyl > 4 {
        return 0;
    }

    let base = ADDR_KNOCK_STATE;
    let idx = cyl - 1;
    let off = idx * 4;

    // Always record raw window energy for telemetry
    wr32(base + OFF_LAST_ENERGY0 + off, raw_energy);

    // Inactive below 1000 rpm (rpm_x4 < 4000)
    if rpm_x4 < RPM_X4_MIN_ACTIVE {
        return rd32(base + OFF_RETARD0 + off);
    }

    // 1. Knock sensor open-circuit / short-circuit diagnostics
    let mut fault_flags = rd32(base + OFF_SENSOR_FAULT_FLAGS);
    if rpm_x4 >= RPM_X4_OPEN_DIAG && raw_energy < ENERGY_OPEN_MIN {
        fault_flags |= KNOCK_FAULT_OPEN_CIRCUIT;
    } else if raw_energy > ENERGY_SHORT_MAX {
        fault_flags |= KNOCK_FAULT_SHORT_SATURATED;
    } else {
        fault_flags = 0;
    }
    wr32(base + OFF_SENSOR_FAULT_FLAGS, fault_flags);

    // 2. Per-cylinder knock detection & individual retard (skip DSP update on sensor fault)
    let mut cyl_retard = rd32(base + OFF_RETARD0 + off);
    if fault_flags == 0 {
        let mut bg = rd32(base + OFF_BG_NOISE0 + off);
        if bg < BG_NOISE_MIN {
            bg = BG_NOISE_MIN;
        }
        let thresh_mod = (bg * 25) / 10; // 2.5x noise floor
        let thresh_sev = bg * 4;         // 4.0x noise floor

        if raw_energy >= thresh_sev {
            let next_r = cyl_retard + RETARD_SEV_STEP_X10;
            cyl_retard = if next_r > RETARD_MAX_X10 { RETARD_MAX_X10 } else { next_r };
            wr32(base + OFF_RETARD0 + off, cyl_retard);
            wr32(base + OFF_QUIET_CYCLES0 + off, 0);
            let kc = rd32(base + OFF_KNOCK_COUNT0 + off) + 1;
            wr32(base + OFF_KNOCK_COUNT0 + off, kc);
        } else if raw_energy >= thresh_mod {
            let next_r = cyl_retard + RETARD_MOD_STEP_X10;
            cyl_retard = if next_r > RETARD_MAX_X10 { RETARD_MAX_X10 } else { next_r };
            wr32(base + OFF_RETARD0 + off, cyl_retard);
            wr32(base + OFF_QUIET_CYCLES0 + off, 0);
            let kc = rd32(base + OFF_KNOCK_COUNT0 + off) + 1;
            wr32(base + OFF_KNOCK_COUNT0 + off, kc);
        } else {
            // Quiet cycle: update EMA noise floor (7/8 old + 1/8 new), clamped >= 100
            let mut next_bg = (bg * 7 + raw_energy) / 8;
            if next_bg < BG_NOISE_MIN {
                next_bg = BG_NOISE_MIN;
            }
            wr32(base + OFF_BG_NOISE0 + off, next_bg);

            let mut qc = rd32(base + OFF_QUIET_CYCLES0 + off) + 1;
            if qc >= QUIET_CYCLES_FOR_RECOVERY && cyl_retard > 0 {
                let dec = clamp_i32(
                    (cyl_retard as i32) - (RETARD_REC_STEP_X10 as i32),
                    0,
                    RETARD_MAX_X10 as i32,
                );
                cyl_retard = dec as u32;
                wr32(base + OFF_RETARD0 + off, cyl_retard);
                qc = 0;
            }
            wr32(base + OFF_QUIET_CYCLES0 + off, qc);
        }
    }

    // 3. Global max retard & boost-cut hysteresis
    let mut max_retard: u32 = 0;
    let mut c: u32 = 0;
    while c < 4 {
        let r = rd32(base + OFF_RETARD0 + c * 4);
        if r > max_retard {
            max_retard = r;
        }
        c += 1;
    }

    let global_retard = if fault_flags != 0 && max_retard < RETARD_FAULT_FAILSAFE_X10 {
        RETARD_FAULT_FAILSAFE_X10
    } else {
        max_retard
    };
    wr32(base + OFF_GLOBAL_RETARD, global_retard);

    let prev_boost_cut = rd32(base + OFF_BOOST_CUT_ACTIVE);
    let boost_cut = if max_retard >= BOOST_CUT_TRIGGER_X10 || fault_flags != 0 {
        1
    } else if prev_boost_cut != 0 && max_retard >= BOOST_CUT_CLEAR_X10 {
        1
    } else {
        0
    };
    wr32(base + OFF_BOOST_CUT_ACTIVE, boost_cut);

    if fault_flags != 0 && cyl_retard < RETARD_FAULT_FAILSAFE_X10 {
        RETARD_FAULT_FAILSAFE_X10
    } else {
        cyl_retard
    }
}
