//! Phase 1D: 60-2 Crankshaft + 4-Window Camshaft Hall Synchronization ISR Driver.
//!
//! Pure integer `no_std` decoder targeting BMW N20B20O0 (firing order 1-3-4-2).
//! Live telemetry state is stored at fixed DSPR address `0xD001_C900` (`CrankSyncState`),
//! cleanly separated from `RustActuatorOut` (`0xD001_C800`) and `SAFE_CSA_BASE` (`0xD001_D000`).

use crate::regs::*;

pub const SYNC_NONE: u32 = 0;
pub const SYNC_CRANK_360: u32 = 1;
pub const SYNC_FULL_720: u32 = 2;

/// Fixed DSPR telemetry struct at `0xD001_C900` (40 bytes, 10 x u32).
#[repr(C)]
pub struct CrankSyncState {
    pub sync_state: u32,    // +0x00: 0=NONE, 1=CRANK_360, 2=FULL_720
    pub tooth_idx: u32,     // +0x04: 0..57
    pub rev_phase: u32,     // +0x08: 0 = 0..360 deg (Cyl 1 TDC), 1 = 360..720 deg (Cyl 4 TDC)
    pub angle_deg_x10: u32, // +0x0C: 0..7199
    pub rpm_x4: u32,        // +0x10: RPM * 4 (0.25 rpm/LSB)
    pub next_fire_cyl: u32, // +0x14: 1, 3, 4, 2 firing order
    pub gap_count: u32,     // +0x18
    pub tooth_count: u32,   // +0x1C
    pub prev_dt_us: u32,    // +0x20
    pub last_cam_high: u32, // +0x24
}

const OFF_SYNC_STATE: u32 = 0x00;
const OFF_TOOTH_IDX: u32 = 0x04;
const OFF_REV_PHASE: u32 = 0x08;
const OFF_ANGLE_DEG_X10: u32 = 0x0C;
const OFF_RPM_X4: u32 = 0x10;
const OFF_NEXT_FIRE_CYL: u32 = 0x14;
const OFF_GAP_COUNT: u32 = 0x18;
const OFF_TOOTH_COUNT: u32 = 0x1C;
const OFF_PREV_DT_US: u32 = 0x20;
const OFF_LAST_CAM_HIGH: u32 = 0x24;

#[inline(always)]
fn fire_cyl_for_angle(angle_deg_x10: u32) -> u32 {
    if angle_deg_x10 < 1800 {
        1
    } else if angle_deg_x10 < 3600 {
        3
    } else if angle_deg_x10 < 5400 {
        4
    } else {
        2
    }
}

/// Reset `CrankSyncState` at `0xD001_C900` to unsynchronized power-on defaults.
#[no_mangle]
pub extern "C" fn rust_crank_reset() {
    let base = ADDR_CRANK_SYNC_STATE;
    wr32(base + OFF_SYNC_STATE, SYNC_NONE);
    wr32(base + OFF_TOOTH_IDX, 0);
    wr32(base + OFF_REV_PHASE, 0);
    wr32(base + OFF_ANGLE_DEG_X10, 0);
    wr32(base + OFF_RPM_X4, 0);
    wr32(base + OFF_NEXT_FIRE_CYL, 1);
    wr32(base + OFF_GAP_COUNT, 0);
    wr32(base + OFF_TOOTH_COUNT, 0);
    wr32(base + OFF_PREV_DT_US, 0);
    wr32(base + OFF_LAST_CAM_HIGH, 0);
}

/// 60-2 Crankshaft tooth-capture ISR with 4-window intake cam Hall phase resolver.
///
/// - `tooth_dt_us`: elapsed microseconds since the previous rising crank tooth edge.
///   On a 60-2 wheel, 1 revolution = 60 tooth periods, so `rpm = 1_000_000 / dt_us`
///   and `rpm_x4 = 4_000_000 / dt_us`. Across the 2-tooth missing gap, `dt_us` spans
///   3 tooth periods, so `norm_dt = tooth_dt_us / 3` is used for `rpm_x4`.
/// - `cam_high`: non-zero when the intake cam Hall window is high at the missing-tooth gap
///   (`rev_phase = 0`, 0..360 deg Cyl 1 TDC), zero for `rev_phase = 1` (360..720 deg Cyl 4 TDC).
/// - Returns updated `sync_state` (`0=NONE, 1=CRANK_360, 2=FULL_720`).
#[no_mangle]
pub extern "C" fn rust_crank_tooth_isr(tooth_dt_us: u32, cam_high: u32) -> u32 {
    let base = ADDR_CRANK_SYNC_STATE;

    let mut sync_state = rd32(base + OFF_SYNC_STATE);
    let mut tooth_idx = rd32(base + OFF_TOOTH_IDX);
    let mut rev_phase = rd32(base + OFF_REV_PHASE);
    let mut gap_count = rd32(base + OFF_GAP_COUNT);
    let tooth_count = rd32(base + OFF_TOOTH_COUNT).wrapping_add(1);
    let mut prev_dt_us = rd32(base + OFF_PREV_DT_US);

    // 60-2 missing-tooth detector: dt > 1.5 * prev_dt  <=>  dt * 2 > prev_dt * 3
    let is_gap = prev_dt_us > 0 && (tooth_dt_us.wrapping_mul(2) > prev_dt_us.wrapping_mul(3));

    let rpm_x4: u32;
    if is_gap {
        tooth_idx = 0;
        gap_count = gap_count.wrapping_add(1);
        rev_phase = if cam_high != 0 { 0 } else { 1 };
        sync_state = if gap_count >= 2 {
            SYNC_FULL_720
        } else {
            SYNC_CRANK_360
        };
        let norm_dt = tooth_dt_us / 3;
        rpm_x4 = if norm_dt > 0 { 4_000_000 / norm_dt } else { 0 };
        if norm_dt > 0 {
            prev_dt_us = norm_dt;
        }
    } else {
        tooth_idx = if tooth_idx + 1 >= 58 { 0 } else { tooth_idx + 1 };
        prev_dt_us = tooth_dt_us;
        rpm_x4 = if tooth_dt_us > 0 {
            4_000_000 / tooth_dt_us
        } else {
            0
        };
    }

    let angle_deg_x10 = (rev_phase * 3600) + (tooth_idx * 60);
    let next_fire_cyl = fire_cyl_for_angle(angle_deg_x10);

    wr32(base + OFF_SYNC_STATE, sync_state);
    wr32(base + OFF_TOOTH_IDX, tooth_idx);
    wr32(base + OFF_REV_PHASE, rev_phase);
    wr32(base + OFF_ANGLE_DEG_X10, angle_deg_x10);
    wr32(base + OFF_RPM_X4, rpm_x4);
    wr32(base + OFF_NEXT_FIRE_CYL, next_fire_cyl);
    wr32(base + OFF_GAP_COUNT, gap_count);
    wr32(base + OFF_TOOTH_COUNT, tooth_count);
    wr32(base + OFF_PREV_DT_US, prev_dt_us);
    wr32(base + OFF_LAST_CAM_HIGH, cam_high);

    sync_state
}
