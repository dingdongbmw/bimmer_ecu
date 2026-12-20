//! Phase 1D: N20B20O0 Loose-Engine Power-Stage Actuator Drivers & Safety Interlocks.
//!
//! Configures real MEVD17.2.9 GPTA0/GPTA1 silicon registers (extracted in Phase 1A),
//! schedules 4x IGBT ignition coil dwell, 4x HDEV5 65 V DI injector pulse width + MSC0
//! bank enable, HPFP MSV metering valve duty, and DK electronic throttle PWM with
//! hard safety cutoffs (E-Stop, redline, overtemp, low oil, dual-TPS mismatch, no-sync).
//!
//! Live actuator telemetry is written to fixed DSPR address `0xD001_C980` (`DynoActuatorState`),
//! cleanly below `SAFE_CSA_BASE = 0xD001_D000`.

use crate::asic;
use crate::regs::*;

// ---------------------------------------------------------------------------
// Real MEVD17.2.9 GPTA0 / GPTA1 Silicon Register Addresses (Phase 1A)
// ---------------------------------------------------------------------------
pub const ADDR_GPTA0_FDR: u32 = ADDR_GPTA0_BASE + 0x0C;      // 0xF000_180C
pub const ADDR_GPTA0_PDLCTR: u32 = ADDR_GPTA0_BASE + 0x70;   // 0xF000_1870
pub const ADDR_GPTA0_CKBCTR: u32 = ADDR_GPTA0_BASE + 0xB8;   // 0xF000_18B8
pub const ADDR_GPTA0_LTCXR00: u32 = ADDR_GPTA0_BASE + 0x204; // 0xF000_1A04 (stride 8)

pub const ADDR_GPTA1_FPCCTR2: u32 = ADDR_GPTA1_BASE + 0x48;  // 0xF000_2048
pub const ADDR_GPTA1_FPCCTR4: u32 = ADDR_GPTA1_BASE + 0x50;  // 0xF000_2050
pub const ADDR_GPTA1_PDLCTR: u32 = ADDR_GPTA1_BASE + 0x70;   // 0xF000_2070
pub const ADDR_GPTA1_GTCXR00: u32 = ADDR_GPTA1_BASE + 0x104; // 0xF000_2104 (stride 8)
pub const ADDR_GPTA1_LTCXR00: u32 = ADDR_GPTA1_BASE + 0x204; // 0xF000_2204 (HPFP MSV)
pub const ADDR_GPTA1_LTCXR01: u32 = ADDR_GPTA1_BASE + 0x20C; // 0xF000_220C (DK Throttle)

// ---------------------------------------------------------------------------
// Safety Flag Bitmask
// ---------------------------------------------------------------------------
pub const SAFETY_ESTOP: u32 = 1 << 0;
pub const SAFETY_REDLINE_CUT: u32 = 1 << 1;
pub const SAFETY_OVERTEMP_CUT: u32 = 1 << 2;
pub const SAFETY_LOW_OIL_CUT: u32 = 1 << 3;
pub const SAFETY_TPS_MISMATCH: u32 = 1 << 4;
pub const SAFETY_NO_SYNC_CUT: u32 = 1 << 5;

const HARD_CUTOFF_MASK: u32 =
    SAFETY_ESTOP | SAFETY_REDLINE_CUT | SAFETY_OVERTEMP_CUT | SAFETY_LOW_OIL_CUT | SAFETY_NO_SYNC_CUT;

// MSC0 HDEV5 power-stage commands
pub const MSC0_CMD_SAFE_DISABLE: u32 = 0xD800_0000;
pub const MSC0_CMD_HDEV5_ENABLE_BASE: u32 = 0xD820_0000;

// Hardware actuator limits
const MAX_COIL_DWELL_US: u32 = 4500;
const MIN_INJ_PW_US: u32 = 300;
const MAX_INJ_PW_US: u32 = 8000;
const MAX_HPFP_MSV_DUTY_X1000: u32 = 900;
const DK_LIMP_HOME_PWM_X1000: u32 = 70;

/// Fixed DSPR telemetry struct at `0xD001_C980` (52 bytes, 13 x u32).
#[repr(C)]
pub struct DynoActuatorState {
    pub coil_dwell_us: [u32; 4],    // +0x00..+0x0C (<= 4500 us)
    pub inj_pw_us: [u32; 4],        // +0x10..+0x1C (<= 8000 us)
    pub hpfp_msv_duty_x1000: u32,   // +0x20 (<= 900)
    pub dk_pwm_x1000: u32,          // +0x24 (0..1000)
    pub safety_flags: u32,          // +0x28
    pub msc0_last_cmd: u32,         // +0x2C
    pub active_cyl: u32,            // +0x30 (1..4)
}

const OFF_COIL0: u32 = 0x00;
const OFF_INJ0: u32 = 0x10;
const OFF_HPFP_MSV: u32 = 0x20;
const OFF_DK_PWM: u32 = 0x24;
const OFF_SAFETY_FLAGS: u32 = 0x28;
const OFF_MSC0_LAST_CMD: u32 = 0x2C;
const OFF_ACTIVE_CYL: u32 = 0x30;

#[inline(always)]
fn clamp_u32(v: u32, lo: u32, hi: u32) -> u32 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

/// Initialize TC1797 GPTA0 / GPTA1 silicon timer dividers and phase discriminators
/// using the exact values captured from stock MEVD17.2.9 in Phase 1A.
pub fn gpta_silicon_init() {
    wr32(ADDR_GPTA0_FDR, 0x0000_80E4);
    wr32(ADDR_GPTA0_PDLCTR, 0x0028_0000);
    wr32(ADDR_GPTA0_CKBCTR, 0x0000_0000);

    wr32(ADDR_GPTA1_FPCCTR2, 0x0000_07D0);
    wr32(ADDR_GPTA1_FPCCTR4, 0x0010_00C8);
    wr32(ADDR_GPTA1_PDLCTR, 0x0008_0014);

    // Zero DynoActuatorState telemetry struct in DSPR
    let base = ADDR_DYNO_ACTUATOR_STATE;
    let mut i: u32 = 0;
    while i < 13 {
        wr32(base + i * 4, 0);
        i += 1;
    }
}

/// Evaluate loose-engine safety interlocks and drive GPTA0/1 + MSC0 power-stage actuators.
///
/// - `estop_pin`: non-zero when dyno emergency stop is active
/// - `tps1_mv`, `tps2_mv`: dual complementary throttle position voltages (nominal sum ~5000 mV)
/// - `ect_c_x10`: coolant temperature in 0.1 deg C (e.g. 900 = 90.0 C)
/// - `oil_kpa`: oil gallery pressure in kPa
/// - Returns `safety_flags` bitmask.
#[no_mangle]
pub extern "C" fn rust_dyno_actuators_step(
    estop_pin: u32,
    tps1_mv: u32,
    tps2_mv: u32,
    ect_c_x10: i32,
    oil_kpa: u32,
) -> u32 {
    // Read live crank sync state from DSPR 0xD001_C900
    let sync_state = rd32(ADDR_CRANK_SYNC_STATE + 0x00);
    let rpm_x4 = rd32(ADDR_CRANK_SYNC_STATE + 0x10);
    let next_fire_cyl = rd32(ADDR_CRANK_SYNC_STATE + 0x14);

    // Read closed-loop controller demands from RustActuatorOut at DSPR 0xD001_C800
    let throttle_x100 = rd32_i(ADDR_RUST_ACTUATOR_OUT + 0x00);
    let rail_kpa = rd32_i(ADDR_RUST_ACTUATOR_OUT + 0x18);

    // Evaluate all 6 safety interlocks + Phase 2 chassis STOPPING cutoff
    let chassis_state = rd32(ADDR_CHASSIS_STATE + 0x00);
    let mut safety_flags: u32 = 0;
    if estop_pin != 0 || chassis_state == 4 {
        safety_flags |= SAFETY_ESTOP;
    }
    if rpm_x4 > 7200 * 4 {
        safety_flags |= SAFETY_REDLINE_CUT;
    }
    if ect_c_x10 > 1180 {
        safety_flags |= SAFETY_OVERTEMP_CUT;
    }
    if rpm_x4 > 1200 * 4 && oil_kpa < 80 {
        safety_flags |= SAFETY_LOW_OIL_CUT;
    }
    let tps_sum = tps1_mv.wrapping_add(tps2_mv);
    if tps_sum < 4400 || tps_sum > 5600 {
        safety_flags |= SAFETY_TPS_MISMATCH;
    }
    if sync_state < 1 || rpm_x4 < 80 * 4 {
        safety_flags |= SAFETY_NO_SYNC_CUT;
    }

    let active_cyl = if next_fire_cyl >= 1 && next_fire_cyl <= 4 {
        next_fire_cyl
    } else {
        1
    };

    let base = ADDR_DYNO_ACTUATOR_STATE;

    if (safety_flags & HARD_CUTOFF_MASK) != 0 {
        // Hard cutoff: immediately zero all 4 coils, all 4 injectors, and HPFP MSV
        let mut c: u32 = 0;
        while c < 4 {
            wr32(base + OFF_COIL0 + c * 4, 0);
            wr32(base + OFF_INJ0 + c * 4, 0);
            wr32(ADDR_GPTA1_GTCXR00 + c * 8, 0);
            wr32(ADDR_GPTA0_LTCXR00 + c * 8, 0);
            c += 1;
        }
        let dk_pwm = if (safety_flags & SAFETY_TPS_MISMATCH) != 0 {
            DK_LIMP_HOME_PWM_X1000
        } else {
            0
        };
        wr32(ADDR_GPTA1_LTCXR00, 0);
        wr32(ADDR_GPTA1_LTCXR01, dk_pwm);
        asic::msc0_hdev5_send(MSC0_CMD_SAFE_DISABLE);

        wr32(base + OFF_HPFP_MSV, 0);
        wr32(base + OFF_DK_PWM, dk_pwm);
        wr32(base + OFF_SAFETY_FLAGS, safety_flags);
        wr32(base + OFF_MSC0_LAST_CMD, MSC0_CMD_SAFE_DISABLE);
        wr32(base + OFF_ACTIVE_CYL, active_cyl);
        return safety_flags;
    }

    // 1. Ignition coil dwell (us): 3200 us at crank/idle down to 2400 us at high RPM, clamped <= 4500 us
    let rpm = rpm_x4 / 4;
    let dwell_raw = if rpm <= 1000 {
        3200
    } else if rpm >= 6500 {
        2400
    } else {
        3200 - ((rpm - 1000) * 800) / 5500
    };
    let dwell_us = clamp_u32(dwell_raw, 1500, MAX_COIL_DWELL_US);

    // 2. HDEV5 DI injector pulse width (us): scaled from fuel mass / throttle demand, clamped 300..8000 us
    let mkhs_raw = rd16(RAM_MKHS_MAIN1) as u32;
    let thr_u32 = if throttle_x100 > 0 {
        throttle_x100 as u32
    } else {
        0
    };
    let inj_raw = if mkhs_raw > 0 {
        800 + mkhs_raw * 2
    } else {
        1200 + (thr_u32 * 6) / 10
    };
    let inj_pw_us = clamp_u32(inj_raw, MIN_INJ_PW_US, MAX_INJ_PW_US);

    // 3. HPFP MSV solenoid duty (x1000): derived from rail pressure target, clamped <= 900
    let rail_u32 = if rail_kpa > 0 { rail_kpa as u32 } else { 5000 };
    let msv_duty = clamp_u32(250 + (rail_u32 * 30) / 1000, 100, MAX_HPFP_MSV_DUTY_X1000);

    // 4. DK electronic throttle PWM (x1000): 70 (7% limp-home) on TPS mismatch, else tracks throttle demand
    let dk_pwm = if (safety_flags & SAFETY_TPS_MISMATCH) != 0 {
        DK_LIMP_HOME_PWM_X1000
    } else {
        clamp_u32((thr_u32 * 1000) / 9000, 0, 1000)
    };

    // Write per-cylinder telemetry & active cylinder GPTA1 GTC (ignition) / GPTA0 LTC (injection) compare regs
    let cyl_idx = active_cyl - 1;
    let mut c: u32 = 0;
    while c < 4 {
        wr32(base + OFF_COIL0 + c * 4, dwell_us);
        wr32(base + OFF_INJ0 + c * 4, inj_pw_us);
        c += 1;
    }
    wr32(ADDR_GPTA1_GTCXR00 + cyl_idx * 8, dwell_us * 90);
    wr32(ADDR_GPTA0_LTCXR00 + cyl_idx * 8, inj_pw_us * 90);

    // Write HPFP MSV & DK throttle GPTA1 LTC channels
    wr32(ADDR_GPTA1_LTCXR00, msv_duty);
    wr32(ADDR_GPTA1_LTCXR01, dk_pwm);

    // Send MSC0 HDEV5 bank-enable command for the active cylinder
    let msc_cmd = MSC0_CMD_HDEV5_ENABLE_BASE | (1u32 << (active_cyl + 7));
    asic::msc0_hdev5_send(msc_cmd);

    wr32(base + OFF_HPFP_MSV, msv_duty);
    wr32(base + OFF_DK_PWM, dk_pwm);
    wr32(base + OFF_SAFETY_FLAGS, safety_flags);
    wr32(base + OFF_MSC0_LAST_CMD, msc_cmd);
    wr32(base + OFF_ACTIVE_CYL, active_cyl);

    safety_flags
}
