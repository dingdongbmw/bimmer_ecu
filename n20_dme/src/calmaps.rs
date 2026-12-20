//! Task 32: Full 3D N20B20O0 Calibration Map Engine (`src/calmaps.rs`).
//!
//! Pure-integer (`no_std`, zero floats) Bosch-compatible 2D linear and 3D bilinear
//! calibration map interpolation engine with 8 complete BMW N20B20O0 (245 hp TwinScroll
//! Turbo) calibration maps embedded in `.rodata` AND live CAL-flash override support
//! via a magic-tagged descriptor header (`"N20C"` = `0x4E32_3043`) at `0x801F_F000`
//! inside `swfl_00001ce7`.
//!
//! Live telemetry lives at fixed DSPR address `0xD001_CC00` (`CalMapSnapshot`, 44 bytes),
//! cleanly after `Pcp2State` (`0xD001_CB80`) and well below `SAFE_CSA_BASE = 0xD001_D000`.

use crate::knock::{OFF_RETARD0, OFF_SENSOR_FAULT_FLAGS};
use crate::regs::*;

// ---------------------------------------------------------------------------
// CAL-Flash Override Descriptor Header (`0x801F_F000` inside `swfl_00001ce7`)
// ---------------------------------------------------------------------------
pub const ADDR_CAL_FLASH_HDR: u32 = 0x801F_F000;
pub const CAL_FLASH_MAGIC: u32 = 0x4E32_3043; // "N20C"
pub const CAL_FLASH_MIN_ADDR: u32 = 0x8018_0000;
pub const CAL_FLASH_MAX_ADDR: u32 = 0x801F_FE00;

pub const CAL_HDR_OFF_MAGIC: u32 = 0x00;
pub const CAL_HDR_OFF_VERSION: u32 = 0x04;
pub const CAL_HDR_OFF_MAP_MASK: u32 = 0x08;
pub const CAL_HDR_OFF_VE_PTR: u32 = 0x0C;
pub const CAL_HDR_OFF_ZWGRU_PTR: u32 = 0x10;
pub const CAL_HDR_OFF_LAMFA_PTR: u32 = 0x14;
pub const CAL_HDR_OFF_PLSOL_PTR: u32 = 0x18;
pub const CAL_HDR_OFF_HUBEV_PTR: u32 = 0x1C;
pub const CAL_HDR_OFF_WNWSE_PTR: u32 = 0x20;
pub const CAL_HDR_OFF_WNWSA_PTR: u32 = 0x24;
pub const CAL_HDR_OFF_WL_ECT_PTR: u32 = 0x28;
pub const CAL_HDR_OFF_SZOUT_PTR: u32 = 0x2C;

// Hardware safety clamp for ignition coil dwell
const MAX_COIL_DWELL_US: u32 = 4500;
// Failsafe retard when knock sensor fault flag is active (6.0 deg)
const KNOCK_FAULT_FAILSAFE_X10: u32 = 60;

// ---------------------------------------------------------------------------
// Fixed DSPR Telemetry Struct `CalMapSnapshot` at `0xD001_CC00` (44 bytes)
// ---------------------------------------------------------------------------
#[repr(C)]
pub struct CalMapSnapshot {
    pub ve_x1000: u32,             // +0x00: Volumetric efficiency x1000 (550..1120)
    pub base_spark_deg_x10: i32,   // +0x04: Base MBT spark advance x10 deg BTDC
    pub eff_spark_deg_x10: i32,    // +0x08: Effective spark = base - cyl knock retard
    pub lambda_target_x1000: u32,  // +0x0C: Target lambda x1000 (820..1000)
    pub boost_target_kpa: u32,     // +0x10: Target boost kPa abs (100..215)
    pub vvt_lift_mm_x100: u32,     // +0x14: Valvetronic III lift mm x100 (45..990)
    pub vanos_in_deg_x10: i32,     // +0x18: Intake VANOS phasing deg x10
    pub vanos_ex_deg_x10: i32,     // +0x1C: Exhaust VANOS phasing deg x10
    pub warmup_mult_x1000: u32,    // +0x20: Cold-start fuel enrichment x1000 (1000..1650)
    pub dwell_vbat_us: u32,        // +0x24: Battery-compensated coil dwell us (<= 4500)
    pub cal_override_active: u32,  // +0x28: 1 if 0x801F_F000 "N20C" override active
}

pub const OFF_CAL_VE: u32 = 0x00;
pub const OFF_CAL_BASE_SPARK: u32 = 0x04;
pub const OFF_CAL_EFF_SPARK: u32 = 0x08;
pub const OFF_CAL_LAMBDA: u32 = 0x0C;
pub const OFF_CAL_BOOST: u32 = 0x10;
pub const OFF_CAL_VVT: u32 = 0x14;
pub const OFF_CAL_VANOS_IN: u32 = 0x18;
pub const OFF_CAL_VANOS_EX: u32 = 0x1C;
pub const OFF_CAL_WARMUP: u32 = 0x20;
pub const OFF_CAL_DWELL: u32 = 0x24;
pub const OFF_CAL_OVERRIDE: u32 = 0x28;

// ---------------------------------------------------------------------------
// Bosch-Compatible Pure-Integer Interpolation Primitives
// ---------------------------------------------------------------------------

/// Find lower bracket index `i` (`0..n-2`) and Q8 interpolation fraction `f` (`0..256`)
/// for unsigned coordinate `x` along monotonically increasing `axis` of length `n`.
/// Clamps cleanly at both ends (`x <= axis[0]` -> `(0, 0)`, `x >= axis[n-1]` -> `(n-2, 256)`).
#[inline(always)]
unsafe fn axis_bracket_q8_ptr(x: u32, axis: *const u16, n: usize) -> (usize, u32) {
    if n < 2 {
        return (0, 0);
    }
    let first = core::ptr::read_volatile(axis) as u32;
    if x <= first {
        return (0, 0);
    }
    let last_idx = n - 1;
    let last = core::ptr::read_volatile(axis.add(last_idx)) as u32;
    if x >= last {
        return (last_idx - 1, 256);
    }
    let mut i: usize = 0;
    while i < last_idx - 1 {
        if x < (core::ptr::read_volatile(axis.add(i + 1)) as u32) {
            break;
        }
        i += 1;
    }
    let x0 = core::ptr::read_volatile(axis.add(i)) as u32;
    let x1 = core::ptr::read_volatile(axis.add(i + 1)) as u32;
    if x1 <= x0 {
        return (i, 0);
    }
    let dx = x1 - x0;
    let frac = ((x - x0) * 256 + (dx / 2)) / dx;
    let f = if frac > 256 { 256 } else { frac };
    (i, f)
}

#[inline(never)]
unsafe fn interp_2d_u16_ptr(x: u32, axis_x: *const u16, table: *const u16, nx: usize) -> u32 {
    if nx == 0 {
        return 0;
    }
    if nx == 1 {
        return core::ptr::read_volatile(table) as u32;
    }
    let (ix, fx) = axis_bracket_q8_ptr(x, axis_x, nx);
    let z0 = core::ptr::read_volatile(table.add(ix)) as u32;
    let z1 = core::ptr::read_volatile(table.add(ix + 1)) as u32;
    let inv_fx = 256 - fx;
    (inv_fx * z0 + fx * z1 + 128) >> 8
}

#[inline(never)]
unsafe fn interp_3d_u16_ptr(
    x: u32,
    y: u32,
    axis_x: *const u16,
    axis_y: *const u16,
    table: *const u16,
    nx: usize,
    ny: usize,
) -> u32 {
    if nx == 0 || ny == 0 {
        return 0;
    }
    let (ix, fx) = axis_bracket_q8_ptr(x, axis_x, nx);
    let (iy, fy) = axis_bracket_q8_ptr(y, axis_y, ny);
    let ix1 = if ix + 1 < nx { ix + 1 } else { ix };
    let iy1 = if iy + 1 < ny { iy + 1 } else { iy };

    let z00 = core::ptr::read_volatile(table.add(iy * nx + ix)) as u32;
    let z10 = core::ptr::read_volatile(table.add(iy * nx + ix1)) as u32;
    let z01 = core::ptr::read_volatile(table.add(iy1 * nx + ix)) as u32;
    let z11 = core::ptr::read_volatile(table.add(iy1 * nx + ix1)) as u32;

    let inv_fx = 256 - fx;
    let inv_fy = 256 - fy;
    let w00 = inv_fx * inv_fy;
    let w10 = fx * inv_fy;
    let w01 = inv_fx * fy;
    let w11 = fx * fy;

    let acc = w00 * z00 + w10 * z10 + w01 * z01 + w11 * z11;
    (acc + 32768) >> 16
}

#[inline(never)]
unsafe fn interp_3d_i16_ptr(
    x: u32,
    y: u32,
    axis_x: *const u16,
    axis_y: *const u16,
    table: *const i16,
    nx: usize,
    ny: usize,
) -> i32 {
    if nx == 0 || ny == 0 {
        return 0;
    }
    let (ix, fx) = axis_bracket_q8_ptr(x, axis_x, nx);
    let (iy, fy) = axis_bracket_q8_ptr(y, axis_y, ny);
    let ix1 = if ix + 1 < nx { ix + 1 } else { ix };
    let iy1 = if iy + 1 < ny { iy + 1 } else { iy };

    let z00 = core::ptr::read_volatile(table.add(iy * nx + ix)) as i32;
    let z10 = core::ptr::read_volatile(table.add(iy * nx + ix1)) as i32;
    let z01 = core::ptr::read_volatile(table.add(iy1 * nx + ix)) as i32;
    let z11 = core::ptr::read_volatile(table.add(iy1 * nx + ix1)) as i32;

    let inv_fx = (256 - fx) as i32;
    let inv_fy = (256 - fy) as i32;
    let fx_i = fx as i32;
    let fy_i = fy as i32;

    let w00 = inv_fx * inv_fy;
    let w10 = fx_i * inv_fy;
    let w01 = inv_fx * fy_i;
    let w11 = fx_i * fy_i;

    let acc = w00 * z00 + w10 * z10 + w01 * z01 + w11 * z11;
    let round = if acc >= 0 { 32768 } else { -32768 };
    (acc + round) / 65536
}

/// 2D unsigned linear interpolation (`table[nx]`, clamped at both axis ends).
pub fn interp_2d_u16(x: u32, axis_x: &[u16], table: &[u16], nx: usize) -> u32 {
    if nx == 0 || nx > axis_x.len() || nx > table.len() {
        return 0;
    }
    unsafe { interp_2d_u16_ptr(x, axis_x.as_ptr(), table.as_ptr(), nx) }
}

/// 3D unsigned 4-corner bilinear interpolation (`table[ny * nx]`, row-major `[iy * nx + ix]`):
/// `(1-fx)(1-fy)*z00 + fx*(1-fy)*z10 + (1-fx)*fy*z01 + fx*fy*z11`.
/// Overflow-free in 32-bit unsigned arithmetic for any `u16` table values (`65536 * 65535 < 2^32`).
pub fn interp_3d_u16(
    x: u32,
    y: u32,
    axis_x: &[u16],
    axis_y: &[u16],
    table: &[u16],
    nx: usize,
    ny: usize,
) -> u32 {
    if nx == 0 || ny == 0 || nx > axis_x.len() || ny > axis_y.len() || (nx * ny) > table.len() {
        return 0;
    }
    unsafe { interp_3d_u16_ptr(x, y, axis_x.as_ptr(), axis_y.as_ptr(), table.as_ptr(), nx, ny) }
}

/// 3D signed 4-corner bilinear interpolation (`table[ny * nx]`, row-major `[iy * nx + ix]`):
/// `(1-fx)(1-fy)*z00 + fx*(1-fy)*z10 + (1-fx)*fy*z01 + fx*fy*z11`.
/// Overflow-free in 32-bit signed arithmetic for MBT spark advance & VANOS phasing (`i16`).
pub fn interp_3d_i16(
    x: u32,
    y: u32,
    axis_x: &[u16],
    axis_y: &[u16],
    table: &[i16],
    nx: usize,
    ny: usize,
) -> i32 {
    if nx == 0 || ny == 0 || nx > axis_x.len() || ny > axis_y.len() || (nx * ny) > table.len() {
        return 0;
    }
    unsafe { interp_3d_i16_ptr(x, y, axis_x.as_ptr(), axis_y.as_ptr(), table.as_ptr(), nx, ny) }
}

// ---------------------------------------------------------------------------
// Shared N20B20O0 Calibration Map Axes
// ---------------------------------------------------------------------------

// 12-point RPM axis [600..7000 rpm]
pub static AXIS_RPM_12: [u16; 12] = [
    600, 900, 1200, 1600, 2000, 2500, 3000, 3500, 4200, 5000, 6000, 7000,
];

// 10-point MAP axis [30..230 kPa abs]
pub static AXIS_MAP_10: [u16; 10] = [
    30, 50, 70, 90, 110, 130, 155, 180, 205, 230,
];

// 10-point Load axis [10.0..180.0 %] scaled x10
pub static AXIS_LOAD_10: [u16; 10] = [
    100, 250, 400, 550, 750, 950, 1150, 1350, 1550, 1800,
];

// 10-point Pedal axis [0.0..100.0 %] scaled x10
pub static AXIS_PEDAL_10: [u16; 10] = [
    0, 100, 200, 300, 400, 550, 700, 800, 900, 1000,
];

// 10-point RPM axis for Valvetronic / Dual VANOS [600..7000 rpm]
pub static AXIS_RPM_10: [u16; 10] = [
    600, 1000, 1500, 2000, 2500, 3200, 4000, 5000, 6000, 7000,
];

// 8-point Load axis for Valvetronic / Dual VANOS [10.0..180.0 %] scaled x10
pub static AXIS_LOAD_8: [u16; 8] = [
    100, 250, 400, 600, 850, 1100, 1400, 1800,
];

// 8-point ECT axis [-20.0..+110.0 C] stored as (ect_c_x10 + 400)
pub static AXIS_ECT_8: [u16; 8] = [
    200, 300, 400, 600, 800, 1000, 1150, 1500,
];

// 8-point Battery Voltage axis [8.0..16.0 V] in mV
pub static AXIS_VBAT_8: [u16; 8] = [
    8000, 9500, 10500, 11500, 12500, 13800, 14800, 16000,
];

// ---------------------------------------------------------------------------
// 1. 3D Volumetric Efficiency (`VE`, 12 x 10: RPM x MAP, scaled x1000: 550..1120)
// ---------------------------------------------------------------------------
pub static MAP_VE_12X10: [u16; 120] = [
    // MAP = 30 kPa
    550, 580, 610, 640, 660, 680, 690, 700, 695, 680, 660, 630,
    // MAP = 50 kPa
    630, 665, 700, 735, 760, 780, 795, 800, 795, 780, 755, 720,
    // MAP = 70 kPa
    700, 735, 770, 805, 830, 850, 865, 870, 865, 850, 825, 790,
    // MAP = 90 kPa
    755, 790, 825, 860, 885, 905, 920, 925, 920, 905, 880, 845,
    // MAP = 110 kPa
    790, 830, 870, 910, 940, 960, 975, 980, 975, 955, 925, 890,
    // MAP = 130 kPa
    810, 855, 900, 945, 980, 1005, 1020, 1025, 1015, 995, 960, 920,
    // MAP = 155 kPa
    820, 870, 925, 975, 1015, 1045, 1060, 1065, 1055, 1030, 990, 945,
    // MAP = 180 kPa
    825, 880, 940, 995, 1040, 1075, 1090, 1095, 1085, 1055, 1010, 960,
    // MAP = 205 kPa
    830, 885, 950, 1010, 1060, 1095, 1110, 1115, 1105, 1075, 1025, 970,
    // MAP = 230 kPa
    830, 890, 955, 1015, 1065, 1100, 1115, 1120, 1110, 1080, 1030, 975,
];

// ---------------------------------------------------------------------------
// 2. 3D Base MBT Ignition Advance (`ZWGRU`, 12 x 10: RPM x Load, deg x10 BTDC)
//    N20B20O0 98 RON TwinScroll: ~32-36 deg light-load cruise, ~10-14 deg WOT
// ---------------------------------------------------------------------------
pub static MAP_ZWGRU_12X10: [i16; 120] = [
    // Load = 10%
    100, 140, 200, 260, 310, 340, 360, 370, 375, 380, 380, 375,
    // Load = 25%
     95, 135, 195, 255, 315, 345, 360, 365, 370, 375, 375, 370,
    // Load = 40%
     85, 125, 185, 250, 310, 340, 350, 355, 355, 360, 360, 355,
    // Load = 55%
     70, 110, 165, 225, 280, 305, 315, 320, 320, 325, 325, 320,
    // Load = 75%
     50,  85, 135, 185, 230, 255, 265, 270, 275, 280, 285, 285,
    // Load = 95%
     30,  60, 100, 145, 185, 210, 220, 225, 235, 245, 250, 255,
    // Load = 115%
     10,  35,  70, 105, 145, 165, 180, 190, 200, 210, 220, 225,
    // Load = 135%
    -10,  10,  40,  75, 110, 130, 145, 155, 165, 180, 195, 200,
    // Load = 155%
    -25,  -5,  20,  50,  80, 105, 120, 130, 140, 155, 170, 180,
    // Load = 180%
    -40, -20,   5,  30,  60,  85, 100, 110, 120, 135, 150, 160,
];

// ---------------------------------------------------------------------------
// 3. 3D Target Lambda (`LAMFA`, 12 x 10: RPM x Load, scaled x1000: 820..1000)
//    1.000 stoich at idle/cruise, stepping smoothly to 0.82..0.85 at WOT
// ---------------------------------------------------------------------------
pub static MAP_LAMFA_12X10: [u16; 120] = [
    // Load = 10%
    1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000,
    // Load = 25%
    1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000,
    // Load = 40%
    1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000,
    // Load = 55%
    1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000,
    // Load = 75%
    1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000,
    // Load = 95%
    1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 990,  980,  970,  960,
    // Load = 115%
     960,  960,  955,  950,  945,  940,  935,  930, 920,  910,  900,  890,
    // Load = 135%
     910,  905,  900,  895,  890,  885,  880,  875, 870,  865,  855,  850,
    // Load = 155%
     870,  865,  860,  855,  850,  848,  845,  842, 838,  835,  830,  825,
    // Load = 180%
     850,  845,  840,  838,  835,  832,  830,  828, 825,  822,  820,  820,
];

// ---------------------------------------------------------------------------
// 4. 3D Target Boost Pressure (`PLSOL`, 12 x 10: RPM x Pedal, kPa abs 100..215)
//    Peaks 215 kPa (~16.7 psi gauge) in midrange 2000..5000 rpm, tapers to 185 kPa
// ---------------------------------------------------------------------------
pub static MAP_PLSOL_12X10: [u16; 120] = [
    // Pedal = 0%
    100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100,
    // Pedal = 10%
    100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100,
    // Pedal = 20%
    100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100,
    // Pedal = 30%
    100, 100, 100, 102, 105, 108, 110, 110, 108, 105, 102, 100,
    // Pedal = 40%
    100, 100, 104, 112, 118, 122, 125, 125, 122, 118, 112, 105,
    // Pedal = 55%
    100, 105, 115, 130, 142, 148, 150, 150, 148, 142, 132, 122,
    // Pedal = 70%
    100, 110, 128, 152, 168, 175, 178, 178, 175, 168, 155, 142,
    // Pedal = 80%
    100, 115, 138, 170, 188, 195, 198, 198, 195, 188, 172, 158,
    // Pedal = 90%
    100, 120, 148, 185, 205, 208, 210, 210, 208, 202, 186, 172,
    // Pedal = 100%
    100, 125, 155, 198, 215, 215, 215, 215, 215, 212, 195, 185,
];

// ---------------------------------------------------------------------------
// 5. 3D Valvetronic III Lift (`HUBEV`, 10 x 8: RPM x Load, mm x100: 45..990)
// ---------------------------------------------------------------------------
pub static MAP_HUBEV_10X8: [u16; 80] = [
    // Load = 10%
     45,  50,  55,  65,  80,  95, 115, 135, 160, 185,
    // Load = 25%
     65,  80, 105, 130, 155, 185, 220, 260, 300, 340,
    // Load = 40%
    140, 175, 215, 255, 300, 355, 410, 470, 530, 580,
    // Load = 60%
    280, 330, 390, 455, 520, 595, 670, 740, 810, 860,
    // Load = 85%
    520, 590, 665, 740, 810, 875, 930, 965, 990, 990,
    // Load = 110%
    780, 850, 910, 955, 985, 990, 990, 990, 990, 990,
    // Load = 140%
    950, 980, 990, 990, 990, 990, 990, 990, 990, 990,
    // Load = 180%
    990, 990, 990, 990, 990, 990, 990, 990, 990, 990,
];

// ---------------------------------------------------------------------------
// 6a. 3D Dual VANOS Intake Phasing (`WNWSE`, 10 x 8: RPM x Load, deg x10: -550..+450)
// ---------------------------------------------------------------------------
pub static MAP_WNWSE_10X8: [i16; 80] = [
    // Load = 10%
    -150, -140, -120, -100,  -80,  -60,  -40,  -20,    0,    0,
    // Load = 25%
    -120, -100,  -60,  -20,   20,   60,   80,   90,   80,   60,
    // Load = 40%
     -60,  -20,   40,  100,  140,  180,  190,  180,  150,  110,
    // Load = 60%
      20,   80,  150,  210,  250,  280,  270,  240,  200,  150,
    // Load = 85%
     100,  180,  260,  320,  350,  360,  340,  290,  230,  170,
    // Load = 110%
     160,  250,  340,  390,  410,  400,  370,  310,  240,  170,
    // Load = 140%
     200,  300,  390,  430,  440,  420,  380,  310,  230,  150,
    // Load = 180%
     220,  320,  410,  450,  450,  430,  380,  300,  220,  140,
];

// ---------------------------------------------------------------------------
// 6b. 3D Dual VANOS Exhaust Phasing (`WNWSA`, 10 x 8: RPM x Load, deg x10: -400..+350)
// ---------------------------------------------------------------------------
pub static MAP_WNWSA_10X8: [i16; 80] = [
    // Load = 10%
     -20,  -30,  -50,  -80, -100, -110, -100,  -80,  -60,  -40,
    // Load = 25%
     -40,  -80, -130, -170, -190, -190, -170, -140, -100,  -60,
    // Load = 40%
     -60, -120, -180, -220, -240, -230, -200, -150, -100,  -50,
    // Load = 60%
     -40,  -80, -130, -160, -170, -150, -110,  -60,  -20,   20,
    // Load = 85%
       0,   20,   40,   60,   80,   90,  100,  110,  120,  120,
    // Load = 110%
      40,   80,  120,  150,  170,  180,  185,  180,  165,  150,
    // Load = 140%
      80,  130,  180,  220,  240,  250,  245,  230,  205,  180,
    // Load = 180%
     100,  160,  220,  260,  280,  285,  275,  255,  225,  195,
];

// ---------------------------------------------------------------------------
// 7. 2D Cold-Start Fuel Enrichment (`WL_ECT`, 8 x 1: ECT -20..+110 C, x1000)
// ---------------------------------------------------------------------------
pub static MAP_WL_ECT_8: [u16; 8] = [
    1650, 1480, 1340, 1180, 1080, 1030, 1000, 1000,
];

// ---------------------------------------------------------------------------
// 8. 2D Ignition Coil Dwell vs Battery Voltage (`SZOUT`, 8 x 1: 8..16 V, us)
// ---------------------------------------------------------------------------
pub static MAP_SZOUT_8: [u16; 8] = [
    4400, 4100, 3850, 3600, 3400, 3200, 2950, 2700,
];

// ---------------------------------------------------------------------------
// CAL-Flash Live Override Helpers (`0x801F_F000`, magic "N20C")
// ---------------------------------------------------------------------------

#[inline(always)]
fn valid_cal_ptr(ptr: u32) -> bool {
    ptr >= CAL_FLASH_MIN_ADDR && ptr <= CAL_FLASH_MAX_ADDR
}

#[inline(always)]
fn select_u16_ptr(override_active: bool, mask: u32, bit: u32, hdr_off: u32, default: *const u16) -> *const u16 {
    if override_active && ((mask & (1u32 << bit)) != 0) {
        let ptr = rd32(ADDR_CAL_FLASH_HDR + hdr_off);
        if valid_cal_ptr(ptr) {
            return ptr as *const u16;
        }
    }
    default
}

#[inline(always)]
fn select_i16_ptr(override_active: bool, mask: u32, bit: u32, hdr_off: u32, default: *const i16) -> *const i16 {
    if override_active && ((mask & (1u32 << bit)) != 0) {
        let ptr = rd32(ADDR_CAL_FLASH_HDR + hdr_off);
        if valid_cal_ptr(ptr) {
            return ptr as *const i16;
        }
    }
    default
}

/// Evaluate all 8 N20B20O0 3D/2D calibration maps via exact bilinear/linear interpolation,
/// apply per-cylinder Task 30 `FADC` knock retard from `KnockState` (`0xD001_CB00`),
/// write `CalMapSnapshot` to `0xD001_CC00`, and return `eff_spark_deg_x10`.
#[no_mangle]
pub extern "C" fn rust_calmaps_eval(
    rpm: u32,
    load_pct_x10: u32,
    pedal_pct_x10: u32,
    map_kpa: u32,
    ect_c_x10: i32,
    vbat_mv: u32,
    cyl: u32,
) -> i32 {
    // 1. Check for live CAL-flash override header at 0x801F_F000 ("N20C")
    let magic = rd32(ADDR_CAL_FLASH_HDR + CAL_HDR_OFF_MAGIC);
    let override_active = magic == CAL_FLASH_MAGIC;
    let map_mask = if override_active {
        rd32(ADDR_CAL_FLASH_HDR + CAL_HDR_OFF_MAP_MASK)
    } else {
        0
    };

    let ve_ptr = select_u16_ptr(override_active, map_mask, 0, CAL_HDR_OFF_VE_PTR, MAP_VE_12X10.as_ptr());
    let zwgru_ptr = select_i16_ptr(override_active, map_mask, 1, CAL_HDR_OFF_ZWGRU_PTR, MAP_ZWGRU_12X10.as_ptr());
    let lamfa_ptr = select_u16_ptr(override_active, map_mask, 2, CAL_HDR_OFF_LAMFA_PTR, MAP_LAMFA_12X10.as_ptr());
    let plsol_ptr = select_u16_ptr(override_active, map_mask, 3, CAL_HDR_OFF_PLSOL_PTR, MAP_PLSOL_12X10.as_ptr());
    let hubev_ptr = select_u16_ptr(override_active, map_mask, 4, CAL_HDR_OFF_HUBEV_PTR, MAP_HUBEV_10X8.as_ptr());
    let wnwse_ptr = select_i16_ptr(override_active, map_mask, 5, CAL_HDR_OFF_WNWSE_PTR, MAP_WNWSE_10X8.as_ptr());
    let wnwsa_ptr = select_i16_ptr(override_active, map_mask, 6, CAL_HDR_OFF_WNWSA_PTR, MAP_WNWSA_10X8.as_ptr());
    let wl_ect_ptr = select_u16_ptr(override_active, map_mask, 7, CAL_HDR_OFF_WL_ECT_PTR, MAP_WL_ECT_8.as_ptr());
    let szout_ptr = select_u16_ptr(override_active, map_mask, 8, CAL_HDR_OFF_SZOUT_PTR, MAP_SZOUT_8.as_ptr());

    // 2. Evaluate all 8 N20B20O0 calibration maps
    let (
        ve_x1000,
        base_spark_deg_x10,
        lambda_target_x1000,
        boost_target_kpa,
        vvt_lift_mm_x100,
        vanos_in_deg_x10,
        vanos_ex_deg_x10,
        warmup_mult_x1000,
        dwell_raw,
    ) = unsafe {
        let ect_off = clamp_i32(ect_c_x10 + 400, 0, 2000) as u32;
        (
            interp_3d_u16_ptr(rpm, map_kpa, AXIS_RPM_12.as_ptr(), AXIS_MAP_10.as_ptr(), ve_ptr, 12, 10),
            interp_3d_i16_ptr(rpm, load_pct_x10, AXIS_RPM_12.as_ptr(), AXIS_LOAD_10.as_ptr(), zwgru_ptr, 12, 10),
            interp_3d_u16_ptr(rpm, load_pct_x10, AXIS_RPM_12.as_ptr(), AXIS_LOAD_10.as_ptr(), lamfa_ptr, 12, 10),
            interp_3d_u16_ptr(rpm, pedal_pct_x10, AXIS_RPM_12.as_ptr(), AXIS_PEDAL_10.as_ptr(), plsol_ptr, 12, 10),
            interp_3d_u16_ptr(rpm, load_pct_x10, AXIS_RPM_10.as_ptr(), AXIS_LOAD_8.as_ptr(), hubev_ptr, 10, 8),
            interp_3d_i16_ptr(rpm, load_pct_x10, AXIS_RPM_10.as_ptr(), AXIS_LOAD_8.as_ptr(), wnwse_ptr, 10, 8),
            interp_3d_i16_ptr(rpm, load_pct_x10, AXIS_RPM_10.as_ptr(), AXIS_LOAD_8.as_ptr(), wnwsa_ptr, 10, 8),
            interp_2d_u16_ptr(ect_off, AXIS_ECT_8.as_ptr(), wl_ect_ptr, 8),
            interp_2d_u16_ptr(vbat_mv, AXIS_VBAT_8.as_ptr(), szout_ptr, 8),
        )
    };
    let dwell_vbat_us = if dwell_raw > MAX_COIL_DWELL_US {
        MAX_COIL_DWELL_US
    } else {
        dwell_raw
    };

    // 3. Apply Task 30 FADC per-cylinder knock retard from KnockState (0xD001_CB00)
    let knock_retard_x10 = if cyl >= 1 && cyl <= 4 {
        let idx = cyl - 1;
        let cyl_r = rd32(ADDR_KNOCK_STATE + OFF_RETARD0 + idx * 4);
        let fault_flags = rd32(ADDR_KNOCK_STATE + OFF_SENSOR_FAULT_FLAGS);
        if fault_flags != 0 && cyl_r < KNOCK_FAULT_FAILSAFE_X10 {
            KNOCK_FAULT_FAILSAFE_X10
        } else {
            cyl_r
        }
    } else {
        0
    };
    let eff_spark_deg_x10 = base_spark_deg_x10 - (knock_retard_x10 as i32);

    // 4. Write CalMapSnapshot telemetry to fixed DSPR address 0xD001_CC00
    let base = ADDR_CALMAP_SNAPSHOT;
    wr32(base + OFF_CAL_VE, ve_x1000);
    wr32_i(base + OFF_CAL_BASE_SPARK, base_spark_deg_x10);
    wr32_i(base + OFF_CAL_EFF_SPARK, eff_spark_deg_x10);
    wr32(base + OFF_CAL_LAMBDA, lambda_target_x1000);
    wr32(base + OFF_CAL_BOOST, boost_target_kpa);
    wr32(base + OFF_CAL_VVT, vvt_lift_mm_x100);
    wr32_i(base + OFF_CAL_VANOS_IN, vanos_in_deg_x10);
    wr32_i(base + OFF_CAL_VANOS_EX, vanos_ex_deg_x10);
    wr32(base + OFF_CAL_WARMUP, warmup_mult_x1000);
    wr32(base + OFF_CAL_DWELL, dwell_vbat_us);
    wr32(base + OFF_CAL_OVERRIDE, if override_active { 1 } else { 0 });

    eff_spark_deg_x10
}
