//! Phase 2B: BMW N20B20O0 Full Mechatronics Driver (VVT III, Dual VANOS, EWG, CJ125, BSD EWP).
//!
//! Lives at fixed DSPR address `0xD001_CA80` (`MechatronicsState`, 28 bytes).
//! Drives `Hubev_soll` (`0xC000_1388`), `wnwse_w` (`0xC000_1816`), `wnwsa_w` (`0xC000_1804`),
//! `newpsoll` (`0xC000_2205`), and `ASC0_TBUF` (`0xF000_0A20`) for 1200-baud BSD EWP control,
//! with hard `> 240 kPa` overboost failsafe (snaps EWG open).

use crate::chassis::{STATE_CRANKING_KL50, STATE_OFF, STATE_RUNNING, STATE_STOPPING};
use crate::knock::OFF_BOOST_CUT_ACTIVE;
use crate::regs::*;
use crate::scu::{wdt_lock_endinit, wdt_unlock_endinit};

/// Fixed DSPR telemetry struct at `0xD001_CA80` (28 bytes, 7 x 32-bit).
#[repr(C)]
pub struct MechatronicsState {
    pub vvt_lift_mm_x100: u32, // +0x00: 30..990 (0.30..9.90 mm)
    pub vanos_in_deg_x10: i32, // +0x04: -700..+550 (-70.0..+55.0 deg)
    pub vanos_ex_deg_x10: i32, // +0x08: -500..+500 (-50.0..+50.0 deg)
    pub ewg_duty_x1000: u32,   // +0x0C: 0..950 (0 on overboost > 240 kPa)
    pub cj125_heater_pwm: u32, // +0x10: 0..1000
    pub ewp_bsd_speed: u32,    // +0x14: 0..255 -> newpsoll & ASC0_TBUF
    pub overboost_cut: u32,    // +0x18: 0 or 1
}

const OFF_VVT_LIFT: u32 = 0x00;
const OFF_VANOS_IN: u32 = 0x04;
const OFF_VANOS_EX: u32 = 0x08;
const OFF_EWG_DUTY: u32 = 0x0C;
const OFF_CJ125_HEATER: u32 = 0x10;
const OFF_EWP_BSD: u32 = 0x14;
const OFF_OVERBOOST_CUT: u32 = 0x18;

const OVERBOOST_LIMIT_KPA: u32 = 240;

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

/// Initialize `ASC0` (1200-baud BSD master) and zero `MechatronicsState` (`0xD001_CA80`).
pub fn mechatronics_init() {
    wdt_unlock_endinit();
    wr32(ADDR_ASC0_CLC, 0x0000_0100);
    wdt_lock_endinit();

    let base = ADDR_MECHATRONICS_STATE;
    let mut i: u32 = 0;
    while i < 7 {
        wr32(base + i * 4, 0);
        i += 1;
    }
}

/// Execute one N20 mechatronics control step (Valvetronic III, Dual VANOS, EWG, CJ125, BSD EWP).
///
/// - `load_pct_x10`: engine load in `0.1%` (`0..1000` = `0.0..100.0%`)
/// - `rpm_x4`: engine speed in `0.25 rpm/LSB`
/// - `ect_c_x10`: coolant temperature in `0.1 deg C` (e.g. `960` = `96.0 C`)
/// - `boost_kpa`: intake manifold boost pressure in `kPa` abs (e.g. `185` = `1.85 bar` abs)
/// - `chassis_state`: `0=OFF, 1=WAKE_KL15, 2=CRANKING_KL50, 3=RUNNING, 4=STOPPING`
/// - Returns `overboost_cut` (`0` normal, `1` overboost failsafe triggered).
#[no_mangle]
pub extern "C" fn rust_mechatronics_step(
    load_pct_x10: u32,
    rpm_x4: u32,
    ect_c_x10: i32,
    boost_kpa: u32,
    chassis_state: u32,
) -> u32 {
    let load_clamped = clamp_u32(load_pct_x10, 0, 1000);

    // 1. Valvetronic III (0.30..9.90 mm -> 30..990)
    let vvt_lift = if chassis_state == STATE_CRANKING_KL50 {
        400
    } else if chassis_state == STATE_RUNNING {
        clamp_u32(45 + (load_clamped * 945) / 1000, 30, 990)
    } else {
        30
    };
    // Write Bosch RAM Hubev_soll (0xC000_1388, 0.001 mm/LSB)
    wr16(RAM_HUBEV_SOLL, (vvt_lift * 10) as u16);

    // 2. Dual VANOS (intake -70.0..+55.0 deg, exhaust -50.0..+50.0 deg)
    let rpm_i = (rpm_x4 / 4) as i32;
    let load_i = load_clamped as i32;
    let (vanos_in, vanos_ex) = if chassis_state == STATE_RUNNING {
        let vin = clamp_i32(-100 + (load_i * 45) / 100 + (rpm_i * 2) / 100, -700, 550);
        let vex = clamp_i32((load_i * 25) / 100 - rpm_i / 100, -500, 500);
        (vin, vex)
    } else {
        (0, 0)
    };
    // Write Bosch RAM wnwse_w (0xC000_1816) & wnwsa_w (0xC000_1804) in 1/128 deg/LSB
    wr16_i(RAM_WNWSE_W, ((vanos_in * 128) / 10) as i16);
    wr16_i(RAM_WNWSA_W, ((vanos_ex * 128) / 10) as i16);

    // 3. Electric Wastegate (EWG): failsafe open (0) on overboost > 240 kPa
    //    OR severe knock / knock sensor fault (KnockState.boost_cut_active != 0)
    let knock_boost_cut = rd32(ADDR_KNOCK_STATE + OFF_BOOST_CUT_ACTIVE);
    let (overboost_cut, ewg_duty) = if boost_kpa > OVERBOOST_LIMIT_KPA {
        (1, 0)
    } else if knock_boost_cut != 0 {
        (0, 0)
    } else if chassis_state == STATE_RUNNING {
        (0, clamp_u32((load_clamped * 950) / 1000, 0, 950))
    } else {
        (0, 0)
    };

    // 4. CJ125 Wideband Lambda Heater PWM (0..1000)
    let cj125_heater = if chassis_state == STATE_OFF || chassis_state == STATE_STOPPING {
        0
    } else if ect_c_x10 < 400 {
        200
    } else {
        850
    };

    // 5. BSD Electric Water Pump (EWP via ASC0, 0..255)
    let ewp_speed = if chassis_state == STATE_OFF || chassis_state == STATE_STOPPING {
        if ect_c_x10 > 950 {
            140 // Post-shutdown turbo/head after-run cooling
        } else {
            0
        }
    } else if chassis_state == STATE_RUNNING {
        if ect_c_x10 < 800 {
            51
        } else if ect_c_x10 >= 950 {
            255
        } else {
            let delta = (ect_c_x10 - 800) as u32;
            clamp_u32(51 + (delta * 153) / 150, 51, 204)
        }
    } else {
        // WAKE_KL15 / CRANKING_KL50
        64
    };
    wr8(RAM_NEWPSOLL, ewp_speed as u8);
    wr32(ADDR_ASC0_TBUF, ewp_speed);

    // Store MechatronicsState in DSPR 0xD001_CA80
    let base = ADDR_MECHATRONICS_STATE;
    wr32(base + OFF_VVT_LIFT, vvt_lift);
    wr32_i(base + OFF_VANOS_IN, vanos_in);
    wr32_i(base + OFF_VANOS_EX, vanos_ex);
    wr32(base + OFF_EWG_DUTY, ewg_duty);
    wr32(base + OFF_CJ125_HEATER, cj125_heater);
    wr32(base + OFF_EWP_BSD, ewp_speed);
    wr32(base + OFF_OVERBOOST_CUT, overboost_cut);

    overboost_cut
}
