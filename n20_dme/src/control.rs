//! Pure-Rust N20B20O0 7-Loop Closed-Loop Engine Control + GPTA0/1/LTCA2 Drivers.
//!
//! 100% integer / fixed-point `no_std` Rust — zero floats, zero Python PI loops.

use crate::regs::*;
use crate::sensors::SensorState;

/// Persistent controller integrators & step counter (in DSPR BSS).
static mut IDLE_ECC_INT_X1000: i32 = 1500;   // 1.500 deg
static mut BOOST_INT_X10000: i32 = 0;        // 0.0000 duty
static mut LAMBDA_STFT_X10000: i32 = 10000;  // 1.0000 factor
static mut STEP_COUNT: u32 = 0;

/// Initialize controller state and GPTA0/1/LTCA2 PWM channels during boot.
pub fn control_init() {
    unsafe {
        IDLE_ECC_INT_X1000 = 1500;
        BOOST_INT_X10000 = 0;
        LAMBDA_STFT_X10000 = 10000;
        STEP_COUNT = 0;
    }
    // Initialize GPTA0 / GPTA1 / LTCA2 CLC / control registers
    wr32(ADDR_GPTA0_BASE + 0x00, 0x0000_0000);
    wr32(ADDR_GPTA1_BASE + 0x00, 0x0000_0000);
    wr32(ADDR_LTCA2_BASE + 0x00, 0x0000_0000);
}

/// Execute all 7 N20B20O0 closed-loop control laws in pure `no_std` Rust,
/// write Bosch RAM variables, write >= 20 real GPTA0/1/LTCA2 SFR registers,
/// and write the packed `RustActuatorOut` struct at `0xD001C800`.
pub fn run_control_step(s: &SensorState) -> u32 {
    let ped = s.pedal_x100; // 0..10000 (0.01% units)
    let at_idle = ped < 200; // < 2.00% pedal

    // -----------------------------------------------------------------------
    // Loop 1: Idle Speed Target (nsol_w) & Valvetronic III Idle PI
    // -----------------------------------------------------------------------
    // Warm idle = 760.0 rpm; cold enrichment up to 1100.0 rpm below 60 C
    let idle_rpm_x10 = if s.ect_c_x10 < 600 {
        clamp_i32(7600 + ((600 - s.ect_c_x10) * 3400) / 600, 7600, 11000)
    } else {
        7600
    };

    // -----------------------------------------------------------------------
    // Loop 2: Torque Coordinator, Load Throttle & Valvetronic Lift
    // -----------------------------------------------------------------------
    let throttle_x100: i32; // 0..9000 (0.01 deg)
    let ecc_target_x100: i32; // 0..6400 (0.01 deg)
    let wg_duty_x10000: i32; // 0..9500
    let boost_target_hpa_x10: i32; // 0.1 hPa

    if at_idle {
        throttle_x100 = 0; // Valvetronic III governs idle air with throttle closed
        if s.kl15 && s.rpm_x10 > 3500 {
            let err_rpm_x10 = idle_rpm_x10 - s.rpm_x10;
            // Integrator: err_rpm * 0.0006 -> err_rpm_x10 * 6 / 100 in x1000 deg
            let new_int = unsafe {
                IDLE_ECC_INT_X1000 = clamp_i32(
                    IDLE_ECC_INT_X1000 + (err_rpm_x10 * 6) / 100,
                    0,
                    18000,
                );
                IDLE_ECC_INT_X1000
            };
            // Proportional: 0.003 * err_rpm -> err_rpm_x10 * 3 / 10 in x1000 deg
            let ecc_p = clamp_i32((err_rpm_x10 * 3) / 10, -3000, 3000);
            ecc_target_x100 = clamp_i32((new_int + ecc_p) / 10, 0, 2000);
        } else {
            ecc_target_x100 = 500;
        }
        // Loop 4 (IDLE): Wastegate open at idle
        unsafe {
            BOOST_INT_X10000 = 0;
        }
        wg_duty_x10000 = 0;
        boost_target_hpa_x10 = 10150;
    } else {
        // Load mode (PART_LOAD / WOT): throttle 20..90 deg
        throttle_x100 = clamp_i32(2000 + (7000 * ped) / 10000, 0, 9000);
        // Valvetronic eccentric target: ~8.7 deg PART_LOAD (35% ped -> ~3200 RPM), 64 deg WOT (100% ped)
        if ped < 6500 {
            ecc_target_x100 = clamp_i32(450 + (1200 * ped) / 10000, 600, 1400);
        } else {
            ecc_target_x100 = clamp_i32(1200 + (5200 * ped) / 10000, 1200, 6400);
        }
        unsafe {
            IDLE_ECC_INT_X1000 = 1000;
        }

        // Loop 4 (LOAD): Twin-scroll turbo EWG boost PI
        // Target: 1013.2 + 1450 * ped/10000 -> ~1520 hPa PART_LOAD, ~2463 hPa WOT
        boost_target_hpa_x10 = 10132 + (14500 * ped) / 10000;
        let berr_x10 = boost_target_hpa_x10 - s.boost_hpa_x10;
        let b_int = unsafe {
            BOOST_INT_X10000 = clamp_i32(
                BOOST_INT_X10000 + (berr_x10 * 8) / 100,
                4000,
                9200,
            );
            BOOST_INT_X10000
        };
        wg_duty_x10000 = clamp_i32(b_int + (berr_x10 * 3) / 100, 0, 9500);
    }

    // Valvetronic III motor controller with 0.218 Coulomb stick deadband
    let ecc_err = ecc_target_x100 - s.ecc_act_x100;
    let abs_ecc_err = abs_i32(ecc_err);
    let vvt_duty_x10000 = if abs_ecc_err < 15 {
        0
    } else {
        let mag = clamp_i32(2220 + (abs_ecc_err * 7) / 10, 2220, 4500);
        if ecc_err < 0 { -mag } else { mag }
    };

    // Valvetronic lift mm_x1000: 0.3 mm .. 9.9 mm proportional to eccentric angle 0..64 deg
    let hubev_soll_um = clamp_i32(300 + (ecc_target_x100 * 9600) / 6400, 300, 9900);
    let hubev_ist_um = clamp_i32(300 + (s.ecc_act_x100 * 9600) / 6400, 300, 9900);

    // Torque & airpath metrics
    // trq_req_x10: 5% idle -> 42% part-load -> 100% WOT
    let trq_req_x10 = if at_idle { 50 } else { clamp_i32(100 + (900 * ped) / 10000, 50, 1000) };
    // mkist_nm_x10: ~25 Nm idle, ~140 Nm part-load, ~350 Nm WOT
    let mkist_nm_x10 = if at_idle {
        250
    } else {
        clamp_i32(400 + (3100 * ped) / 10000, 200, 3500)
    };
    let bmw_air_raw = clamp_i32(840 + (6000 * ped) / 10000, 840, 6840);
    // Relative load %_x10: ~18% idle, ~75% part-load, ~175% WOT
    let rel_load_x10 = clamp_i32((s.map_hpa_x10 * 100) / 1150, 100, 2000);
    // MAF kg/h_x10: rough speed-density estimate from RPM & MAP
    let maf_kgh_x10 = clamp_i32(((s.rpm_x10 / 10) * (s.map_hpa_x10 / 10)) / 2200, 50, 7500);

    // -----------------------------------------------------------------------
    // Loop 3: Dual VANOS (Intake & Exhaust)
    // -----------------------------------------------------------------------
    // Intake: -15 deg idle -> +25 deg load; Exhaust: +12 deg idle -> -8 deg load
    let vanos_in_tgt_x100 = if at_idle { -1500 } else { clamp_i32(500 + (2000 * ped) / 10000, -2400, 3500) };
    let vanos_ex_tgt_x100 = if at_idle { 1200 } else { clamp_i32(400 - (1200 * ped) / 10000, -2000, 4400) };
    let vanos_in_ff = clamp_i32(((vanos_in_tgt_x100 + 2400) * 10000) / 5900, 0, 10000);
    let vanos_ex_ff = clamp_i32(((vanos_ex_tgt_x100 + 2000) * 10000) / 6400, 0, 10000);
    let vanos_in_x10000 = clamp_i32(vanos_in_ff + ((vanos_in_tgt_x100 - s.vanos_in_act_x100) * 4) / 10, 0, 10000);
    let vanos_ex_x10000 = clamp_i32(vanos_ex_ff + ((vanos_ex_tgt_x100 - s.vanos_ex_act_x100) * 4) / 10, 0, 10000);

    // -----------------------------------------------------------------------
    // Loop 5: 200-bar HPFP Rail Pressure & 4-Cyl Direct Injection Fuel Mass
    // -----------------------------------------------------------------------
    // 5.0 MPa (5000 kPa) idle -> 14.0 MPa part-load -> 20.0 MPa WOT
    let rail_kpa = if at_idle {
        5000
    } else if ped < 6500 {
        clamp_i32(5000 + (25700 * ped) / 10000, 5000, 16000)
    } else {
        clamp_i32(5000 + (15000 * ped) / 10000, 5000, 20000)
    };

    // -----------------------------------------------------------------------
    // Loop 6: Closed-Loop Lambda & STFT PI
    // -----------------------------------------------------------------------
    // Stoich 1.0000 at idle/part-load; 0.8500 enrichment at WOT (ped >= 85%)
    let lambda_x10000 = if ped >= 8500 { 8500 } else { 10000 };
    let lam_err = s.lambda_act_x10000 - lambda_x10000;
    let stft_x10000 = unsafe {
        LAMBDA_STFT_X10000 = clamp_i32(LAMBDA_STFT_X10000 + lam_err / 20, 8000, 12500);
        LAMBDA_STFT_X10000
    };

    // 4-cyl fuel mass (mg/stroke * 100): ~12 mg/str idle, ~38 mg/str part-load, ~75 mg/str WOT
    let fuel_mg_x100 = clamp_i32(
        ((1200 + (6300 * ped) / 10000) * stft_x10000) / lambda_x10000,
        600,
        12000,
    );
    // Total fuel flow kg/h * 10: 4 cyl * (rpm/2) * 60 * fuel_mg / 1e6
    let fuel_kgh_x10 = clamp_i32(((s.rpm_x10 / 10) * (fuel_mg_x100 / 100) * 12) / 10000, 5, 900);

    // -----------------------------------------------------------------------
    // Loop 7: Ignition Timing, Coil Dwell & Thermal/Lube/EVAP
    // -----------------------------------------------------------------------
    // Spark: 18.0 deg idle -> 15.0 deg part-load -> 12.0 deg WOT
    let spark_x100 = if at_idle {
        1800
    } else {
        clamp_i32(1700 - (500 * ped) / 10000, 1000, 2200)
    };
    // Dwell: 2.7 ms nominal @ 14.0 V, +0.15 ms per V drop below 14 V (in us)
    let dwell_us = clamp_i32(2700 + ((14000 - s.vbat_mv) * 150) / 1000, 1800, 4500);

    // Fuel cut / enable
    let fuel_on = if s.kl15 && s.rpm_x10 > 300 && s.rpm_x10 <= 68000 { 1 } else { 0 };

    // Thermal (EWP), Lube (OPV), EVAP Purge
    let ewp_x10000 = if !s.kl15 {
        0
    } else {
        clamp_i32(600 + ((s.ect_c_x10 - 918) * 45), 600, 8500)
    };
    let opv_x10000 = clamp_i32(3000 + (s.rpm_x10 * 7000) / 60000, 3000, 9500);
    let purge_x10000 = if at_idle { 3000 } else { 500 };

    // -----------------------------------------------------------------------
    // Write All Bosch MEVD17.2.9 Output RAM Variables
    // -----------------------------------------------------------------------
    // nsol_w (0.25 rpm/LSB): idle_rpm_x10 * 4 / 10
    wr16(RAM_NSOL_W, clamp_i32((idle_rpm_x10 * 4) / 10, 0, 65535) as u16);
    // wdks_w (0.00152588 %/LSB): throttle_pct = throttle_x100 / 90 -> * 65535 / 100
    let wdks_pct_x100 = clamp_i32((throttle_x100 * 100) / 90, 0, 10000);
    wr16(RAM_WDKS_W, clamp_i32((wdks_pct_x100 * 65535) / 10000, 0, 65535) as u16);
    wr16(RAM_HUBEV_SOLL, hubev_soll_um as u16);
    wr16(RAM_HUBEV_IST, hubev_ist_um as u16);
    wr16(RAM_EXWINKS_W, clamp_i32(ecc_target_x100 / 10, 0, 65535) as u16);

    // VANOS (0.0078125 deg/LSB = 1/128 deg)
    let wnwse_raw = clamp_i32((vanos_in_tgt_x100 * 128) / 100, -32768, 32767) as i16;
    let wnwsa_raw = clamp_i32((vanos_ex_tgt_x100 * 128) / 100, -32768, 32767) as i16;
    wr16_i(RAM_VANOS_IN_PRE, wnwse_raw);
    wr16_i(RAM_WNWSE_W, wnwse_raw);
    wr16_i(RAM_WNWSA_W, wnwsa_raw);

    // Boost / EWG
    wr16(RAM_PSOLLDR_W, clamp_i32((boost_target_hpa_x10 * 256) / 100, 0, 65535) as u16);
    let pctldif_raw = clamp_i32(((boost_target_hpa_x10 - s.boost_hpa_x10) * 8) / 10, -32768, 32767) as i16;
    wr16_i(RAM_PCTLDIF, pctldif_raw);
    wr16(RAM_TVLDSTEN_W, clamp_i32((wg_duty_x10000 * 65535) / 10000, 0, 65535) as u16);
    wr16_i(RAM_TVELWG_W, clamp_i32((wg_duty_x10000 * 32767) / 10000, -32768, 32767) as i16);
    // EWG position mm (18 mm open at idle -> 2 mm closed at WOT)
    let elwg_um = clamp_i32(18000 - (wg_duty_x10000 * 16000) / 10000, 1500, 18500);
    wr16(RAM_ELWGPOSRI_W, elwg_um as u16);

    // HPFP Rail & Fuel
    wr16(RAM_PRSOLL_W, clamp_i32(rail_kpa * 2, 0, 65535) as u16);
    // mkhs_w: 0.02119478 mg/stroke/LSB -> raw = fuel_mg_x100 * 4718 / 10000
    let mkhs_raw = clamp_i32((fuel_mg_x100 * 4718) / 10000, 0, 65535) as u16;
    wr16(RAM_MKHS_CYL1, mkhs_raw);
    wr16(RAM_MKHS_CYL2, mkhs_raw);
    wr16(RAM_MKHS_CYL3, mkhs_raw);
    wr16(RAM_MKHS_CYL4, mkhs_raw);
    wr16(RAM_MKHS_MAIN1, mkhs_raw);
    wr16(RAM_MKHS_MAIN2, mkhs_raw);
    wr16(RAM_MKHS_MAIN3, mkhs_raw);
    wr16(RAM_MKHS_MAIN4, mkhs_raw);
    wr16(RAM_MKKGH_W, fuel_kgh_x10 as u16);

    // Lambda & STFT
    wr16(RAM_LAMSONS_W, clamp_i32((lambda_x10000 * 4096) / 10000, 0, 65535) as u16);
    wr16(RAM_FR_W, clamp_i32((stft_x10000 * 32768) / 10000, 0, 65535) as u16);

    // Ignition & Dwell
    let zw_b = clamp_i32((spark_x100 * 4 + 150) / 300, -128, 127) as i8;
    wr8(RAM_ZWOUT, zw_b as u8);
    wr8(RAM_ZWIST, zw_b as u8);
    wr8(RAM_ZWSOL, zw_b as u8);
    wr16_i(RAM_ZWOUTZYL_W, (spark_x100 / 10) as i16);
    // szout_w: 0.0032 ms/LSB = 3.2 us/LSB -> dwell_us * 10 / 32
    wr16(RAM_SZOUT_W, clamp_i32((dwell_us * 10) / 32, 0, 65535) as u16);

    // Torque / Air / Load / Aux
    let mkist_raw = clamp_i32((mkist_nm_x10 * 2) / 10, -32768, 32767) as i16;
    wr16_i(RAM_MKIST_W, mkist_raw);
    wr16_i(RAM_BMW_MKIST, mkist_raw);
    wr16_i(RAM_BMW_TRQREQ, trq_req_x10 as i16);
    wr16_i(RAM_BMW_PRAIL, (rail_kpa / 10) as i16); // 0.01 MPa/LSB
    wr16_i(RAM_BMW_VVT, hubev_ist_um as i16);
    wr16_i(RAM_BMW_AIR, bmw_air_raw as i16);

    wr16(RAM_ML_W, maf_kgh_x10 as u16);
    wr16(RAM_MSHFM_W, maf_kgh_x10 as u16);
    wr16(RAM_4000_SEG2_MAF, maf_kgh_x10 as u16);
    wr8(RAM_RL, clamp_i32((rel_load_x10 * 4) / 30, 0, 255) as u8);
    wr8(RAM_RML, clamp_i32((rel_load_x10 * 256) / 1000, 0, 255) as u8);
    wr16(RAM_4000_SEG1_LOAD, clamp_i32((rel_load_x10 * 4267) / 1000, 0, 65535) as u16);

    wr8(RAM_NEWPSOLL, clamp_i32((ewp_x10000 * 255) / 10000, 0, 255) as u8);
    wr16(RAM_TVPOEL_W, clamp_i32((opv_x10000 * 65535) / 10000, 0, 65535) as u16);
    wr16(RAM_TATEOUT_W, clamp_i32((purge_x10000 * 65535) / 10000, 0, 65535) as u16);

    // -----------------------------------------------------------------------
    // Write Real GPTA0 / GPTA1 / LTCA2 Compare & PWM Hardware SFR Registers
    // (30 hardware timer writes/step)
    // -----------------------------------------------------------------------
    // GPTA0 0xF0001908..1928 (9 writes: 4-cyl inj + 4-cyl ign + HPFP MSV)
    let inj_ticks = (fuel_mg_x100 as u32) * 12;
    let ign_ticks = (dwell_us as u32) * 90;
    wr32(0xF000_1908, inj_ticks);
    wr32(0xF000_190C, inj_ticks);
    wr32(0xF000_1910, inj_ticks);
    wr32(0xF000_1914, inj_ticks);
    wr32(0xF000_1918, ign_ticks);
    wr32(0xF000_191C, ign_ticks);
    wr32(0xF000_1920, ign_ticks);
    wr32(0xF000_1924, ign_ticks);
    wr32(0xF000_1928, (rail_kpa as u32) * 4);

    // GPTA1 0xF0002108..2110 (3 writes: ETC throttle, VVT motor, EWG turbo)
    wr32(0xF000_2108, throttle_x100 as u32);
    wr32(0xF000_210C, abs_i32(vvt_duty_x10000) as u32);
    wr32(0xF000_2110, wg_duty_x10000 as u32);

    // LTCA2 0xF0002A00..2A18 (7 writes: VANOS IN/EX, EWP, OPV, EVAP, fan, LPFP)
    wr32(0xF000_2A00, vanos_in_x10000 as u32);
    wr32(0xF000_2A04, vanos_ex_x10000 as u32);
    wr32(0xF000_2A08, ewp_x10000 as u32);
    wr32(0xF000_2A0C, opv_x10000 as u32);
    wr32(0xF000_2A10, purge_x10000 as u32);
    wr32(0xF000_2A14, (ewp_x10000 / 2) as u32);
    wr32(0xF000_2A18, if fuel_on != 0 { 6500 } else { 0 });

    // GPTA0 crank-sync injection angle timers 0xF0001AA0..1AB0 (5 writes)
    let crank_base = s.stm_ticks & 0x00FF_FFFF;
    wr32(0xF000_1AA0, (crank_base + 180) & 0x00FF_FFFF);
    wr32(0xF000_1AA4, (crank_base + 360) & 0x00FF_FFFF);
    wr32(0xF000_1AA8, (crank_base + 540) & 0x00FF_FFFF);
    wr32(0xF000_1AAC, (crank_base + 720) & 0x00FF_FFFF);
    wr32(0xF000_1AB0, (spark_x100 as u32) & 0x00FF_FFFF);

    // GPTA0 crank-sync ignition dwell/spark timers 0xF0001B60..1B74 (6 writes)
    wr32(0xF000_1B60, ign_ticks);
    wr32(0xF000_1B64, ign_ticks + 10);
    wr32(0xF000_1B68, ign_ticks + 20);
    wr32(0xF000_1B6C, ign_ticks + 30);
    wr32(0xF000_1B70, inj_ticks + 5);
    wr32(0xF000_1B74, (hubev_soll_um as u32) & 0xFFFF);

    // -----------------------------------------------------------------------
    // Write Packed RustActuatorOut Struct at DSPR 0xD001C800 (16 x 32-bit)
    // -----------------------------------------------------------------------
    let step_num = unsafe {
        STEP_COUNT = STEP_COUNT.wrapping_add(1);
        STEP_COUNT
    };
    let out_base = ADDR_RUST_ACTUATOR_OUT;
    wr32_i(out_base + 0x00, throttle_x100);
    wr32_i(out_base + 0x04, vvt_duty_x10000);
    wr32_i(out_base + 0x08, wg_duty_x10000);
    wr32_i(out_base + 0x0C, vanos_in_x10000);
    wr32_i(out_base + 0x10, vanos_ex_x10000);
    wr32_i(out_base + 0x14, lambda_x10000);
    wr32_i(out_base + 0x18, rail_kpa);
    wr32_i(out_base + 0x1C, spark_x100);
    wr32_i(out_base + 0x20, fuel_on);
    wr32_i(out_base + 0x24, ewp_x10000);
    wr32_i(out_base + 0x28, opv_x10000);
    wr32_i(out_base + 0x2C, purge_x10000);
    wr32_i(out_base + 0x30, idle_rpm_x10);
    wr32_i(out_base + 0x34, ecc_target_x100);
    wr32_i(out_base + 0x38, boost_target_hpa_x10);
    wr32(out_base + 0x3C, step_num);
    step_num
}
