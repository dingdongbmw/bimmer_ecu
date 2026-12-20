//! Task 38: Transient Air-Charge, Wall-Wetting, DFCO & Thermal / Turbo Component-Protection Models.
//!
//! Fixed DSPR layout (`ThermalTransientState`, 128 B at `0xD001_B900..0xD001_B97F`,
//! right after `AdaptationState` @ `0xD001_B800`, well below `SAFE_CSA_BASE = 0xD001_D000`):
//!   - `0x00`: `wall_film_mg_x100: u32`       (intake-port / cylinder wall-film fuel mass x 100)
//!   - `0x04`: `tip_in_enrich_x1000: u32`     (`1000..1350` = `1.00..1.35x` transient enrichment)
//!   - `0x08`: `dfco_active: u32`             (`1` = Deceleration Fuel Cut-Off active)
//!   - `0x0C`: `egt_est_c: u32`               (modeled turbine-inlet EGT `250..1080 C`)
//!   - `0x10`: `cat_temp_c: u32`              (modeled catalyst core temp `200..1050 C`)
//!   - `0x14`: `comp_prot_lambda_x1000: u32`  (`1000` normal -> `780` (`lambda = 0.78`) when `egt > 920 C`)
//!   - `0x18`: `thermal_tq_limit_pct: u32`    (`100%` normal -> `60%` when `egt > 980 C` or `ect > 112 C`)
//!   - `0x1C`: `kfk_thermostat_pwm: u32`      (`0..1000` map-controlled thermostat heater PWM)
//!   - `0x20`: `rad_fan_pwm: u32`             (`0..1000` closed-loop radiator cooling fan PWM)
//!   - `0x24`: `diverter_valve_open: u32`     (`1` = compressor surge diverter/BOV opened)
//!   - `0x28`: `turbo_overspeed_cut: u32`     (`1` = wastegate snapped open on turbo overspeed)
//!   - `0x2C`: `prev_load_x10: u32`           (previous relative air load % x 10)
//!   - `0x30`: `prev_pedal_x10: u32`          (previous accelerator pedal % x 10)
//!   - `0x34..0x7F`: reserved (`0`)

use crate::dsm;
use crate::regs::*;

// ---------------------------------------------------------------------------
// Bosch MEVD17.2.9 Real DFC Indices (verified in generated_tables.c)
// ---------------------------------------------------------------------------

/// Bosch DFC 1274 -> BMW 24-bit DTC `0x10A108`
/// (Engine Over-Temperature / Cooling Component Protection Thermal Derate).
pub const DFC_THERMAL_PROTECT: u32 = 1274;

/// Bosch DFC 361 -> BMW 24-bit DTC `0x120408`
/// (Charging Pressure Control: Switch-off as consequence / Turbo Overspeed Protection Cutoff).
pub const DFC_TURBO_OVERSPEED: u32 = 361;

// ---------------------------------------------------------------------------
// ThermalTransientState DSPR Offsets (0xD001_B900, 128 B)
// ---------------------------------------------------------------------------

pub const OFF_TT_WALL_FILM: u32 = 0x00;
pub const OFF_TT_TIP_IN_ENRICH: u32 = 0x04;
pub const OFF_TT_DFCO_ACTIVE: u32 = 0x08;
pub const OFF_TT_EGT_EST_C: u32 = 0x0C;
pub const OFF_TT_CAT_TEMP_C: u32 = 0x10;
pub const OFF_TT_COMP_PROT_LAM: u32 = 0x14;
pub const OFF_TT_THERMAL_TQ_LIM: u32 = 0x18;
pub const OFF_TT_KFK_PWM: u32 = 0x1C;
pub const OFF_TT_RAD_FAN_PWM: u32 = 0x20;
pub const OFF_TT_DIVERTER_OPEN: u32 = 0x24;
pub const OFF_TT_TURBO_OVERSPEED: u32 = 0x28;
pub const OFF_TT_PREV_LOAD: u32 = 0x2C;
pub const OFF_TT_PREV_PEDAL: u32 = 0x30;

// ---------------------------------------------------------------------------
// Packed Protection Status Bitmask Returned by rust_transient_step()
// ---------------------------------------------------------------------------

pub const FLAG_DFCO: u32 = 1 << 0;
pub const FLAG_COMP_PROT_ENRICH: u32 = 1 << 1;
pub const FLAG_THERMAL_DERATE: u32 = 1 << 2;
pub const FLAG_SURGE_DIVERTER: u32 = 1 << 3;
pub const FLAG_TURBO_OVERSPEED: u32 = 1 << 4;

// ---------------------------------------------------------------------------
// Calibration Thresholds
// ---------------------------------------------------------------------------

pub const EGT_MIN_C: u32 = 250;
pub const EGT_MAX_C: u32 = 1080;
pub const CAT_MIN_C: u32 = 200;
pub const CAT_MAX_C: u32 = 1050;

pub const EGT_COMP_PROT_C: u32 = 920;
pub const EGT_THERMAL_DERATE_C: u32 = 980;
pub const ECT_THERMAL_DERATE_X10: i32 = 1120; // 112.0 C

pub const DFCO_ENGAGE_RPM: u32 = 1500;
pub const DFCO_RESUME_RPM: u32 = 1200;
pub const DFCO_MIN_ECT_X10: i32 = 550; // 55.0 C

pub const SURGE_MIN_BOOST_KPA: u32 = 135;
pub const SURGE_PEDAL_DROP_X10: u32 = 300; // 30.0% drop

pub const TURBO_OVERSPEED_RPM: u32 = 5500;
pub const TURBO_OVERSPEED_BOOST_KPA: u32 = 225;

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

/// First-order integer lag filter that always moves at least 1 unit when `cur != tgt`.
#[inline(always)]
fn lag_step_u32(cur: u32, tgt: u32, div: u32) -> u32 {
    if tgt > cur {
        let diff = tgt - cur;
        let step = (diff + div - 1) / div;
        cur + step
    } else if cur > tgt {
        let diff = cur - tgt;
        let step = (diff + div - 1) / div;
        cur - step
    } else {
        cur
    }
}

/// Reset `ThermalTransientState` at `0xD001_B900` to nominal warm-idle baseline.
#[no_mangle]
pub extern "C" fn rust_thermal_transient_reset() {
    let base = ADDR_THERMAL_TRANSIENT_STATE;
    let mut i: u32 = 0;
    while i < 32 {
        wr32(base + i * 4, 0);
        i += 1;
    }
    wr32(base + OFF_TT_TIP_IN_ENRICH, 1000);
    wr32(base + OFF_TT_EGT_EST_C, 300);
    wr32(base + OFF_TT_CAT_TEMP_C, 280);
    wr32(base + OFF_TT_COMP_PROT_LAM, 1000);
    wr32(base + OFF_TT_THERMAL_TQ_LIM, 100);
}

/// Execute one transient air-charge, wall-wetting, DFCO & thermal/turbo protection step.
///
/// - `rpm_x4`: engine speed x 4 (`8800` = `2200 rpm`)
/// - `load_pct_x10`: relative air load % x 10 (`400` = `40.0%`)
/// - `pedal_pct_x10`: accelerator pedal % x 10 (`900` = `90.0%`)
/// - `ect_c_x10`: engine coolant temp C x 10 (`900` = `90.0 C`)
/// - `boost_kpa`: charge-pipe / manifold absolute pressure in kPa (`190` = `1.90 bar abs`)
///
/// Returns packed protection status flags:
/// `bit0=DFCO, bit1=COMP_PROT_ENRICH, bit2=THERMAL_DERATE, bit3=SURGE_DIVERTER, bit4=TURBO_OVERSPEED`.
#[no_mangle]
pub extern "C" fn rust_transient_step(
    rpm_x4: u32,
    load_pct_x10: u32,
    pedal_pct_x10: u32,
    ect_c_x10: i32,
    boost_kpa: u32,
) -> u32 {
    let base = ADDR_THERMAL_TRANSIENT_STATE;
    let rpm = rpm_x4 / 4;

    let prev_load = rd32(base + OFF_TT_PREV_LOAD);
    let prev_pedal = rd32(base + OFF_TT_PREV_PEDAL);
    let mut wall_film = rd32(base + OFF_TT_WALL_FILM);
    let mut dfco = rd32(base + OFF_TT_DFCO_ACTIVE);
    let cur_egt = rd32(base + OFF_TT_EGT_EST_C);
    let cur_cat = rd32(base + OFF_TT_CAT_TEMP_C);

    // 1. Deceleration Fuel Cut-Off (DFCO) with hysteresis (>= 1500 engage, <= 1200 resume)
    if pedal_pct_x10 == 0 && ect_c_x10 >= DFCO_MIN_ECT_X10 {
        if dfco != 0 {
            if rpm <= DFCO_RESUME_RPM {
                dfco = 0;
            }
        } else if rpm >= DFCO_ENGAGE_RPM {
            dfco = 1;
        }
    } else {
        dfco = 0;
    }

    // 2. Tip-in transient enrichment & intake-port wall-film puddle dynamics
    let mut tip_in_enrich: u32 = 1000;
    if dfco != 0 {
        // Fuel cut: wall-film puddle evaporates rapidly
        wall_film = (wall_film * 3) / 4;
    } else {
        let wall_film_eq = load_pct_x10 * 3;
        wall_film = lag_step_u32(wall_film, wall_film_eq, 3);
        if load_pct_x10 > prev_load {
            let d_load = load_pct_x10 - prev_load;
            if d_load > 20 {
                let enrich_add = (d_load * 3) / 8;
                tip_in_enrich = clamp_u32(1000 + enrich_add, 1000, 1350);
            }
        }
    }

    // 3. Compressor surge diverter / BOV on rapid throttle lift under boost
    let diverter_open: u32 = if boost_kpa > SURGE_MIN_BOOST_KPA
        && prev_pedal >= pedal_pct_x10.saturating_add(SURGE_PEDAL_DROP_X10)
    {
        1
    } else {
        0
    };

    // 4. Modeled turbine-inlet EGT & catalyst core temperature (first-order thermal lag)
    let egt_target: u32 = if dfco != 0 {
        EGT_MIN_C
    } else {
        let raw_egt = 260 + (rpm / 16) + (load_pct_x10 / 2) + ((rpm * load_pct_x10) / 80_000);
        clamp_u32(raw_egt, EGT_MIN_C, 1050)
    };
    let egt_est = clamp_u32(lag_step_u32(cur_egt, egt_target, 8), EGT_MIN_C, EGT_MAX_C);

    let cat_target = if egt_est > 40 {
        clamp_u32(egt_est - 40, CAT_MIN_C, CAT_MAX_C)
    } else {
        CAT_MIN_C
    };
    let cat_temp = clamp_u32(lag_step_u32(cur_cat, cat_target, 12), CAT_MIN_C, CAT_MAX_C);

    // 5. Component-protection enrichment (lambda = 0.78 above 920 C) & thermal torque derate (60%)
    let comp_prot_lam: u32 = if egt_est > EGT_COMP_PROT_C { 780 } else { 1000 };

    let thermal_derate = egt_est > EGT_THERMAL_DERATE_C || ect_c_x10 > ECT_THERMAL_DERATE_X10;
    let thermal_tq_lim: u32 = if thermal_derate {
        dsm::rust_dsm_report(DFC_THERMAL_PROTECT, 1);
        60
    } else {
        100
    };

    // 6. Map-controlled thermostat (KFK) heater PWM (0% cold, 20% cruise, 90..100% high-load/hot)
    let kfk_pwm: u32 = if ect_c_x10 < 750 && !thermal_derate {
        0
    } else if thermal_derate || ect_c_x10 >= 1080 {
        950
    } else if load_pct_x10 >= 1000 || egt_est > 900 || ect_c_x10 >= 1020 {
        900
    } else {
        200
    };

    // 7. Closed-loop radiator cooling fan PWM (0% < 88 C, linear 88..105 C, 100% >= 105 C or derate)
    let rad_fan_pwm: u32 = if thermal_derate || ect_c_x10 >= 1050 {
        1000
    } else if ect_c_x10 < 880 {
        0
    } else {
        let span = (ect_c_x10 - 880) as u32;
        clamp_u32((span * 1000) / 170, 0, 1000)
    };

    // 8. Turbocharger overspeed protection (rpm >= 5500 && boost_kpa >= 225)
    let turbo_overspeed: u32 = if rpm >= TURBO_OVERSPEED_RPM && boost_kpa >= TURBO_OVERSPEED_BOOST_KPA {
        dsm::rust_dsm_report(DFC_TURBO_OVERSPEED, 1);
        1
    } else {
        0
    };

    // Store updated ThermalTransientState in DSPR
    wr32(base + OFF_TT_WALL_FILM, wall_film);
    wr32(base + OFF_TT_TIP_IN_ENRICH, tip_in_enrich);
    wr32(base + OFF_TT_DFCO_ACTIVE, dfco);
    wr32(base + OFF_TT_EGT_EST_C, egt_est);
    wr32(base + OFF_TT_CAT_TEMP_C, cat_temp);
    wr32(base + OFF_TT_COMP_PROT_LAM, comp_prot_lam);
    wr32(base + OFF_TT_THERMAL_TQ_LIM, thermal_tq_lim);
    wr32(base + OFF_TT_KFK_PWM, kfk_pwm);
    wr32(base + OFF_TT_RAD_FAN_PWM, rad_fan_pwm);
    wr32(base + OFF_TT_DIVERTER_OPEN, diverter_open);
    wr32(base + OFF_TT_TURBO_OVERSPEED, turbo_overspeed);
    wr32(base + OFF_TT_PREV_LOAD, load_pct_x10);
    wr32(base + OFF_TT_PREV_PEDAL, pedal_pct_x10);

    // Pack protection status bitmask
    let mut flags: u32 = 0;
    if dfco != 0 {
        flags |= FLAG_DFCO;
    }
    if comp_prot_lam < 1000 {
        flags |= FLAG_COMP_PROT_ENRICH;
    }
    if thermal_derate {
        flags |= FLAG_THERMAL_DERATE;
    }
    if diverter_open != 0 {
        flags |= FLAG_SURGE_DIVERTER;
    }
    if turbo_overspeed != 0 {
        flags |= FLAG_TURBO_OVERSPEED;
    }
    flags
}
