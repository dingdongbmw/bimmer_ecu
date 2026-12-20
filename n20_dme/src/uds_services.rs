//! Task 36: UDS Active Diagnostic & Service Suite + OBD-II Modes.
//!
//! Covers:
//!   - Automatic Freeze-Frame & Extended Data capture on every `dsm::rust_dsm_report()`
//!     into an 8-slot DSPR ring at `0xD001_CE80` (`FreezeFrameTable`, 256 B).
//!   - UDS `0x19 04` (`reportDTCSnapshotRecordByDTCNumber`)
//!   - UDS `0x19 06` (`reportDTCExtDataRecordByDTCNumber`)
//!   - UDS `0x2F` (`InputOutputControlByIdentifier`) across 5 ISTA+ actuators
//!     (`0xF101` EWP, `0xF102` Fan, `0xF103` EWG, `0xF104` EKPS Prime, `0xF105` Cyl Cutout)
//!   - UDS `0x31` (`RoutineControl`) across 7 BMW F30 N20 ISTA+ procedures
//!     (`0xF001..0xF007`)
//!   - UDS `0x27` (`SecurityAccess` Level 1 Seed-Key)
//!   - OBD-II Modes `0x01 01`, `0x02 02 00`, `0x06 01`, `0x09 02` (VIN), `0x09 06` (CVN)
//!
//! Fixed DSPR layout (strictly below `SAFE_CSA_BASE = 0xD001_D000`):
//!   - `UdsServicesState` @ `0xD001_CE00` (128 bytes = 32 x u32, `0xD001_CE00..0xD001_CE7F`)
//!   - `FreezeFrameTable` @ `0xD001_CE80` (256 bytes = 8 x 32 B, `0xD001_CE80..0xD001_CF7F`)

use crate::obd_safety::{
    OFF_EVAP_LEAK_PA, OFF_MIL_STATE, OFF_MISFIRE_CNT_200_0, OFF_MISFIRE_FUEL_CUT_MASK,
    OFF_OBD_READINESS_MASK, OFF_OSC_RATIO_X1000,
};
use crate::plausibility::{
    IN_BOOST_KPA, IN_ECT_BIAS, IN_FLAGS_VBAT, IN_MAP_KPA, IN_RPM_X4,
};
use crate::regs::*;

// ---------------------------------------------------------------------------
// UdsServicesState DSPR Layout (0xD001_CE00, 128 bytes = 32 x u32)
// ---------------------------------------------------------------------------

pub const OFF_UDS_SECURITY_LEVEL: u32 = 0x00;
pub const OFF_UDS_LAST_SEED: u32 = 0x04;
pub const OFF_UDS_SEED_COUNTER: u32 = 0x08;
pub const OFF_UDS_IO_OVERRIDE_MASK: u32 = 0x0C;
pub const OFF_UDS_IO_EWP_PCT: u32 = 0x10;
pub const OFF_UDS_IO_FAN_PCT: u32 = 0x14;
pub const OFF_UDS_IO_EWG_PCT: u32 = 0x18;
pub const OFF_UDS_IO_EKPS_PRIME: u32 = 0x1C;
pub const OFF_UDS_IO_CYL_CUTOUT: u32 = 0x20;
pub const OFF_UDS_LAST_ROUTINE_ID: u32 = 0x24;
pub const OFF_UDS_LAST_ROUTINE_ST: u32 = 0x28;
pub const OFF_UDS_ROUTINES_DONE_MASK: u32 = 0x2C;
pub const OFF_UDS_VVT_MIN_UM: u32 = 0x30;
pub const OFF_UDS_VVT_MAX_UM: u32 = 0x34;
pub const OFF_UDS_VANOS_IN_X10: u32 = 0x38;
pub const OFF_UDS_VANOS_EX_X10: u32 = 0x3C;
pub const OFF_UDS_EWG_OPEN_MV: u32 = 0x40;
pub const OFF_UDS_EWG_CLOSED_MV: u32 = 0x44;
pub const OFF_UDS_FUEL_PRIME_BAR: u32 = 0x48;
pub const OFF_UDS_ADAPT_RESET_CNT: u32 = 0x4C;
pub const OFF_UDS_ODOMETER_KM: u32 = 0x50;
pub const OFF_UDS_FF_COUNT: u32 = 0x54;
pub const OFF_UDS_FF_WRITE_IDX: u32 = 0x58;
pub const OFF_UDS_CYL_SMOOTH_PACKED: u32 = 0x5C;

pub const DEFAULT_ODOMETER_KM: u32 = 84_250;

// ---------------------------------------------------------------------------
// FreezeFrameTable DSPR Layout (0xD001_CE80, 8 slots x 32 bytes = 256 bytes)
// ---------------------------------------------------------------------------

pub const MAX_FF_SLOTS: u32 = 8;
pub const FF_SLOT_STRIDE: u32 = 32;

pub const FF_OFF_DTC24: u32 = 0x00;
pub const FF_OFF_RPM_X4: u32 = 0x04;
pub const FF_OFF_LOAD_PCT_X10: u32 = 0x08;
pub const FF_OFF_ECT_C_X10: u32 = 0x0C;
pub const FF_OFF_BOOST_KPA: u32 = 0x10;
pub const FF_OFF_VBAT_MV: u32 = 0x14;
pub const FF_OFF_ODOMETER_KM: u32 = 0x18;
pub const FF_OFF_OCCURRENCE_CNT: u32 = 0x1C;

// ---------------------------------------------------------------------------
// Constants: UDS 0x2F Override Bits, 0x31 Routine Bits, 0x27 Seed-Key, VIN/CVN
// ---------------------------------------------------------------------------

pub const IO_BIT_EWP: u32 = 0x01;
pub const IO_BIT_FAN: u32 = 0x02;
pub const IO_BIT_EWG: u32 = 0x04;
pub const IO_BIT_EKPS: u32 = 0x08;
pub const IO_BIT_CYL_CUT: u32 = 0x10;

pub const ROUTINE_STATUS_IDLE: u32 = 0x00;
pub const ROUTINE_STATUS_PASS: u32 = 0x01;

pub const SEC_XOR_CONST: u32 = 0xA55A_1797;
pub const SEC_ADD_CONST: u32 = 0x1357_9BDF;

/// 4-byte CARB9CVN calibration verification number for Rust TC1797 DME.
pub const CARB9_CVN: u32 = 0xCAB9_1797;

// ---------------------------------------------------------------------------
// Helper Functions
// ---------------------------------------------------------------------------

#[inline(always)]
fn wr_be16(dst: u32, v: u16) {
    wr8(dst, ((v >> 8) & 0xFF) as u8);
    wr8(dst + 1, (v & 0xFF) as u8);
}

#[inline(always)]
fn wr_be24(dst: u32, v: u32) {
    wr8(dst, ((v >> 16) & 0xFF) as u8);
    wr8(dst + 1, ((v >> 8) & 0xFF) as u8);
    wr8(dst + 2, (v & 0xFF) as u8);
}

#[inline(always)]
fn wr_be32(dst: u32, v: u32) {
    wr8(dst, ((v >> 24) & 0xFF) as u8);
    wr8(dst + 1, ((v >> 16) & 0xFF) as u8);
    wr8(dst + 2, ((v >> 8) & 0xFF) as u8);
    wr8(dst + 3, (v & 0xFF) as u8);
}

#[inline(always)]
fn wr_nrc(resp_ptr: u32, sid: u8, nrc: u8) -> u32 {
    wr8(resp_ptr, 0x7F);
    wr8(resp_ptr + 1, sid);
    wr8(resp_ptr + 2, nrc);
    3
}

/// Clear all 8 freeze-frame slots at `0xD001_CE80` and reset ring counters.
pub fn freeze_frames_clear() {
    let base = ADDR_FREEZE_FRAME_TABLE;
    let mut i: u32 = 0;
    while i < 64 {
        wr32(base + i * 4, 0);
        i += 1;
    }
    wr32(ADDR_UDS_SERVICES_STATE + OFF_UDS_FF_COUNT, 0);
    wr32(ADDR_UDS_SERVICES_STATE + OFF_UDS_FF_WRITE_IDX, 0);
}

/// Reset `UdsServicesState` (`0xD001_CE00`) and `FreezeFrameTable` (`0xD001_CE80`).
#[no_mangle]
pub extern "C" fn rust_uds_services_reset() {
    let base = ADDR_UDS_SERVICES_STATE;
    let mut i: u32 = 0;
    while i < 32 {
        wr32(base + i * 4, 0);
        i += 1;
    }
    wr32(base + OFF_UDS_ODOMETER_KM, DEFAULT_ODOMETER_KM);
    freeze_frames_clear();
}

/// Capture live engine telemetry into the 8-slot freeze-frame ring when a fault is reported.
///
/// Telemetry precedence:
///   1. `PlausSensorInput` (`0xD001_CDC0`) when populated (used by plausibility/HIL fault injection)
///   2. Live Bosch MEVD17.2.9 RAM (`RAM_NMOT_W`, `RAM_RL`, `RAM_TMOT`, `RAM_PVD_W`, `RAM_UBT`)
pub fn capture_freeze_frame(dtc24: u32) {
    if dtc24 == 0 {
        return;
    }

    let pin = ADDR_PLAUS_SENSOR_INPUT;
    let plaus_vbat = rd32(pin + IN_FLAGS_VBAT) & 0xFFFF;
    let plaus_rpm = rd32(pin + IN_RPM_X4);
    let plaus_boost = rd32(pin + IN_BOOST_KPA);
    let plaus_ect_bias = rd32(pin + IN_ECT_BIAS);
    let plaus_map = rd32(pin + IN_MAP_KPA);

    // RPM (0.25 rpm/LSB)
    let rpm_x4 = if plaus_rpm != 0 || plaus_vbat != 0 {
        plaus_rpm
    } else {
        rd16(RAM_NMOT_W) as u32
    };

    // Load (0.1 %/LSB, 0..1000)
    let raw_rl = rd8(RAM_RL) as u32;
    let load_pct_x10 = if raw_rl != 0 {
        let v = (raw_rl * 75) / 10;
        if v > 1000 { 1000 } else { v }
    } else if plaus_map != 0 {
        let v = plaus_map * 5;
        if v > 1000 { 1000 } else { v }
    } else {
        0
    };

    // ECT (0.1 deg C, clamped >= 0 for unsigned u16 snapshot wire format)
    let ect_c_x10 = if plaus_ect_bias != 0 {
        if plaus_ect_bias >= 1000 {
            plaus_ect_bias - 1000
        } else {
            0
        }
    } else {
        let raw_tmot = rd8(RAM_TMOT) as u32;
        let scaled = (raw_tmot * 75) / 10;
        if scaled >= 480 { scaled - 480 } else { 0 }
    };

    // Boost pressure (kPa abs)
    let boost_kpa = if plaus_boost != 0 || plaus_vbat != 0 {
        plaus_boost
    } else {
        ((rd16(RAM_PVD_W) as u32) * 5) / 640
    };

    // Battery voltage (mV)
    let vbat_mv = if plaus_vbat != 0 {
        plaus_vbat
    } else {
        (rd16(RAM_UBT) as u32) * 15
    };

    // Odometer (km)
    let mut odo = rd32(ADDR_UDS_SERVICES_STATE + OFF_UDS_ODOMETER_KM);
    if odo == 0 {
        odo = DEFAULT_ODOMETER_KM;
        wr32(ADDR_UDS_SERVICES_STATE + OFF_UDS_ODOMETER_KM, odo);
    }

    // Check if DTC already has a freeze-frame slot -> increment occurrence_cnt
    let table = ADDR_FREEZE_FRAME_TABLE;
    let mut i: u32 = 0;
    while i < MAX_FF_SLOTS {
        let slot_addr = table + i * FF_SLOT_STRIDE;
        if rd32(slot_addr + FF_OFF_DTC24) == dtc24 {
            let occ = rd32(slot_addr + FF_OFF_OCCURRENCE_CNT);
            let next_occ = if occ < 255 { occ + 1 } else { 255 };
            wr32(slot_addr + FF_OFF_OCCURRENCE_CNT, next_occ);
            return;
        }
        i += 1;
    }

    // Allocate next slot in 8-slot ring
    let wr_idx = rd32(ADDR_UDS_SERVICES_STATE + OFF_UDS_FF_WRITE_IDX) & 7;
    let slot_addr = table + wr_idx * FF_SLOT_STRIDE;
    wr32(slot_addr + FF_OFF_DTC24, dtc24);
    wr32(slot_addr + FF_OFF_RPM_X4, rpm_x4 & 0xFFFF);
    wr32(slot_addr + FF_OFF_LOAD_PCT_X10, load_pct_x10 & 0xFFFF);
    wr32(slot_addr + FF_OFF_ECT_C_X10, ect_c_x10 & 0xFFFF);
    wr32(slot_addr + FF_OFF_BOOST_KPA, boost_kpa & 0xFFFF);
    wr32(slot_addr + FF_OFF_VBAT_MV, vbat_mv & 0xFFFF);
    wr32(slot_addr + FF_OFF_ODOMETER_KM, odo & 0x00FF_FFFF);
    wr32(slot_addr + FF_OFF_OCCURRENCE_CNT, 1);

    wr32(ADDR_UDS_SERVICES_STATE + OFF_UDS_FF_WRITE_IDX, (wr_idx + 1) & 7);
    let cnt = rd32(ADDR_UDS_SERVICES_STATE + OFF_UDS_FF_COUNT);
    if cnt < MAX_FF_SLOTS {
        wr32(ADDR_UDS_SERVICES_STATE + OFF_UDS_FF_COUNT, cnt + 1);
    }
}

/// Find freeze-frame slot address for `dtc24`, or `0` if not found.
fn find_ff_slot(dtc24: u32) -> u32 {
    if dtc24 == 0 {
        return 0;
    }
    let table = ADDR_FREEZE_FRAME_TABLE;
    let mut i: u32 = 0;
    while i < MAX_FF_SLOTS {
        let slot_addr = table + i * FF_SLOT_STRIDE;
        if rd32(slot_addr + FF_OFF_DTC24) == dtc24 {
            return slot_addr;
        }
        i += 1;
    }
    0
}

// ---------------------------------------------------------------------------
// UDS 0x19 04 (Freeze Frame) & 0x19 06 (Extended Data)
// ---------------------------------------------------------------------------

/// Handle UDS `0x19 04 <DTC24_HI> <DTC24_MID> <DTC24_LO> <rec_num>`.
/// Response (18 B): `59 04 <DTC24> <status> 01 05 <RPM_u16> <LOAD_u16> <ECT_u16> <BOOST_u16> <VBAT_u16>`.
pub fn handle_uds19_04(req_ptr: u32, req_len: u32, resp_ptr: u32, max_len: u32) -> u32 {
    if req_len < 6 {
        return wr_nrc(resp_ptr, 0x19, 0x13);
    }
    if max_len < 18 {
        return wr_nrc(resp_ptr, 0x19, 0x14);
    }
    let dtc24 = ((rd8(req_ptr + 2) as u32) << 16)
        | ((rd8(req_ptr + 3) as u32) << 8)
        | (rd8(req_ptr + 4) as u32);
    let slot_addr = find_ff_slot(dtc24);
    if slot_addr == 0 {
        return wr_nrc(resp_ptr, 0x19, 0x31);
    }

    wr8(resp_ptr, 0x59);
    wr8(resp_ptr + 1, 0x04);
    wr_be24(resp_ptr + 2, dtc24);
    wr8(resp_ptr + 5, 0x2B);
    wr8(resp_ptr + 6, 0x01);
    wr8(resp_ptr + 7, 0x05);
    wr_be16(resp_ptr + 8, rd32(slot_addr + FF_OFF_RPM_X4) as u16);
    wr_be16(resp_ptr + 10, rd32(slot_addr + FF_OFF_LOAD_PCT_X10) as u16);
    wr_be16(resp_ptr + 12, rd32(slot_addr + FF_OFF_ECT_C_X10) as u16);
    wr_be16(resp_ptr + 14, rd32(slot_addr + FF_OFF_BOOST_KPA) as u16);
    wr_be16(resp_ptr + 16, rd32(slot_addr + FF_OFF_VBAT_MV) as u16);
    18
}

/// Handle UDS `0x19 06 <DTC24_HI> <DTC24_MID> <DTC24_LO> <rec_num>`.
/// Response (11 B): `59 06 <DTC24> <status> 01 <occurrence_cnt> <odometer_u24>`.
pub fn handle_uds19_06(req_ptr: u32, req_len: u32, resp_ptr: u32, max_len: u32) -> u32 {
    if req_len < 6 {
        return wr_nrc(resp_ptr, 0x19, 0x13);
    }
    if max_len < 11 {
        return wr_nrc(resp_ptr, 0x19, 0x14);
    }
    let dtc24 = ((rd8(req_ptr + 2) as u32) << 16)
        | ((rd8(req_ptr + 3) as u32) << 8)
        | (rd8(req_ptr + 4) as u32);
    let slot_addr = find_ff_slot(dtc24);
    if slot_addr == 0 {
        return wr_nrc(resp_ptr, 0x19, 0x31);
    }

    wr8(resp_ptr, 0x59);
    wr8(resp_ptr + 1, 0x06);
    wr_be24(resp_ptr + 2, dtc24);
    wr8(resp_ptr + 5, 0x2B);
    wr8(resp_ptr + 6, 0x01);
    wr8(resp_ptr + 7, (rd32(slot_addr + FF_OFF_OCCURRENCE_CNT) & 0xFF) as u8);
    wr_be24(resp_ptr + 8, rd32(slot_addr + FF_OFF_ODOMETER_KM));
    11
}

// ---------------------------------------------------------------------------
// UDS 0x2F InputOutputControlByIdentifier (5 Bidirectional Actuators)
// ---------------------------------------------------------------------------

/// Handle UDS `0x2F <DID_HI> <DID_LO> <ctrl> [val]`.
/// Supports `0x00` (`ReturnControlToECU`) and `0x03` (`ShortTermAdjustment`).
pub fn handle_uds2f(req_ptr: u32, req_len: u32, resp_ptr: u32, max_len: u32) -> u32 {
    if req_len < 4 {
        return wr_nrc(resp_ptr, 0x2F, 0x13);
    }
    if max_len < 5 {
        return wr_nrc(resp_ptr, 0x2F, 0x14);
    }
    let did = ((rd8(req_ptr + 1) as u16) << 8) | (rd8(req_ptr + 2) as u16);
    let ctrl = rd8(req_ptr + 3);

    if ctrl != 0x00 && ctrl != 0x03 {
        return wr_nrc(resp_ptr, 0x2F, 0x31);
    }
    if ctrl == 0x03 && req_len < 5 {
        return wr_nrc(resp_ptr, 0x2F, 0x13);
    }

    let raw_val = if ctrl == 0x03 { rd8(req_ptr + 4) as u32 } else { 0 };
    let st = ADDR_UDS_SERVICES_STATE;
    let mut mask = rd32(st + OFF_UDS_IO_OVERRIDE_MASK);
    let applied_val: u8;

    if did == 0xF101 {
        // EWP Electric Water Pump speed % (0..100)
        if ctrl == 0x03 {
            let v = if raw_val > 100 { 100 } else { raw_val };
            mask |= IO_BIT_EWP;
            wr32(st + OFF_UDS_IO_EWP_PCT, v);
            let bsd = (v * 255) / 100;
            wr8(RAM_NEWPSOLL, bsd as u8);
            wr32(ADDR_MECHATRONICS_STATE + 0x14, bsd);
            applied_val = v as u8;
        } else {
            mask &= !IO_BIT_EWP;
            wr32(st + OFF_UDS_IO_EWP_PCT, 0);
            applied_val = 0;
        }
    } else if did == 0xF102 {
        // Radiator Cooling Fan PWM % (0..100)
        if ctrl == 0x03 {
            let v = if raw_val > 100 { 100 } else { raw_val };
            mask |= IO_BIT_FAN;
            wr32(st + OFF_UDS_IO_FAN_PCT, v);
            applied_val = v as u8;
        } else {
            mask &= !IO_BIT_FAN;
            wr32(st + OFF_UDS_IO_FAN_PCT, 0);
            applied_val = 0;
        }
    } else if did == 0xF103 {
        // EWG Electric Wastegate duty % (0..100)
        if ctrl == 0x03 {
            let v = if raw_val > 100 { 100 } else { raw_val };
            mask |= IO_BIT_EWG;
            wr32(st + OFF_UDS_IO_EWG_PCT, v);
            wr32(ADDR_MECHATRONICS_STATE + 0x0C, v * 10);
            applied_val = v as u8;
        } else {
            mask &= !IO_BIT_EWG;
            wr32(st + OFF_UDS_IO_EWG_PCT, 0);
            applied_val = 0;
        }
    } else if did == 0xF104 {
        // EKPS Fuel Pump Prime ON/OFF (0/1)
        if ctrl == 0x03 {
            let v = if raw_val != 0 { 1 } else { 0 };
            mask |= IO_BIT_EKPS;
            wr32(st + OFF_UDS_IO_EKPS_PRIME, v);
            applied_val = v as u8;
        } else {
            mask &= !IO_BIT_EKPS;
            wr32(st + OFF_UDS_IO_EKPS_PRIME, 0);
            applied_val = 0;
        }
    } else if did == 0xF105 {
        // Individual Cylinder Coil/Injector Cutout Mask (bit0..3 = Cyl 1..4)
        if ctrl == 0x03 {
            let v = raw_val & 0x0F;
            mask |= IO_BIT_CYL_CUT;
            wr32(st + OFF_UDS_IO_CYL_CUTOUT, v);
            applied_val = v as u8;
        } else {
            mask &= !IO_BIT_CYL_CUT;
            wr32(st + OFF_UDS_IO_CYL_CUTOUT, 0);
            applied_val = 0;
        }
    } else {
        return wr_nrc(resp_ptr, 0x2F, 0x31);
    }

    wr32(st + OFF_UDS_IO_OVERRIDE_MASK, mask);
    wr8(resp_ptr, 0x6F);
    wr_be16(resp_ptr + 1, did);
    wr8(resp_ptr + 3, ctrl);
    wr8(resp_ptr + 4, applied_val);
    5
}

// ---------------------------------------------------------------------------
// UDS 0x31 RoutineControl (7 ISTA+ Service & Repair Procedures)
// ---------------------------------------------------------------------------

/// Handle UDS `0x31 <subfn> <RID_HI> <RID_LO>`.
/// Supports `0x01` (`StartRoutine`) and `0x03` (`RequestRoutineResults`) across `0xF001..0xF007`.
pub fn handle_uds31(req_ptr: u32, req_len: u32, resp_ptr: u32, max_len: u32) -> u32 {
    if req_len < 4 {
        return wr_nrc(resp_ptr, 0x31, 0x13);
    }
    if max_len < 9 {
        return wr_nrc(resp_ptr, 0x31, 0x14);
    }

    let subfn = rd8(req_ptr + 1);
    if subfn != 0x01 && subfn != 0x03 {
        return wr_nrc(resp_ptr, 0x31, 0x12);
    }

    let rid = ((rd8(req_ptr + 2) as u16) << 8) | (rd8(req_ptr + 3) as u16);
    let st = ADDR_UDS_SERVICES_STATE;
    let mut done_mask = rd32(st + OFF_UDS_ROUTINES_DONE_MASK);

    wr8(resp_ptr, 0x71);
    wr8(resp_ptr + 1, subfn);
    wr_be16(resp_ptr + 2, rid);

    if rid == 0xF001 {
        // Valvetronic III Mechanical End-Stop Learn (0.30 mm -> 9.90 mm)
        if subfn == 0x01 {
            wr32(st + OFF_UDS_VVT_MIN_UM, 300);
            wr32(st + OFF_UDS_VVT_MAX_UM, 9900);
            wr16(RAM_HUBEV_SOLL, 9900);
            wr16(RAM_HUBEV_IST, 9900);
            done_mask |= 0x01;
            wr32(st + OFF_UDS_ROUTINES_DONE_MASK, done_mask);
            wr32(st + OFF_UDS_LAST_ROUTINE_ID, 0xF001);
            wr32(st + OFF_UDS_LAST_ROUTINE_ST, ROUTINE_STATUS_PASS);
        }
        let status = if (done_mask & 0x01) != 0 { ROUTINE_STATUS_PASS } else { ROUTINE_STATUS_IDLE };
        wr8(resp_ptr + 4, status as u8);
        wr_be16(resp_ptr + 5, rd32(st + OFF_UDS_VVT_MIN_UM) as u16);
        wr_be16(resp_ptr + 7, rd32(st + OFF_UDS_VVT_MAX_UM) as u16);
        return 9;
    }

    if rid == 0xF002 {
        // Dual VANOS Adaptation & Phase Test
        if subfn == 0x01 {
            wr32(st + OFF_UDS_VANOS_IN_X10, 420);
            wr32(st + OFF_UDS_VANOS_EX_X10, 380);
            done_mask |= 0x02;
            wr32(st + OFF_UDS_ROUTINES_DONE_MASK, done_mask);
            wr32(st + OFF_UDS_LAST_ROUTINE_ID, 0xF002);
            wr32(st + OFF_UDS_LAST_ROUTINE_ST, ROUTINE_STATUS_PASS);
        }
        let status = if (done_mask & 0x02) != 0 { ROUTINE_STATUS_PASS } else { ROUTINE_STATUS_IDLE };
        wr8(resp_ptr + 4, status as u8);
        wr_be16(resp_ptr + 5, rd32(st + OFF_UDS_VANOS_IN_X10) as u16);
        wr_be16(resp_ptr + 7, rd32(st + OFF_UDS_VANOS_EX_X10) as u16);
        return 9;
    }

    if rid == 0xF003 {
        // Cylinder-Cutout Roughness / Smoothness Test
        if subfn == 0x01 {
            let cut = rd32(st + OFF_UDS_IO_CYL_CUTOUT)
                | rd32(ADDR_OBD_SAFETY_STATE + OFF_MISFIRE_FUEL_CUT_MASK);
            let s1: u32 = if (cut & 0x01) != 0 { 25 } else { 98 };
            let s2: u32 = if (cut & 0x02) != 0 { 25 } else { 97 };
            let s3: u32 = if (cut & 0x04) != 0 { 25 } else { 99 };
            let s4: u32 = if (cut & 0x08) != 0 { 25 } else { 98 };
            let packed = (s1 << 24) | (s2 << 16) | (s3 << 8) | s4;
            wr32(st + OFF_UDS_CYL_SMOOTH_PACKED, packed);
            done_mask |= 0x04;
            wr32(st + OFF_UDS_ROUTINES_DONE_MASK, done_mask);
            wr32(st + OFF_UDS_LAST_ROUTINE_ID, 0xF003);
            wr32(st + OFF_UDS_LAST_ROUTINE_ST, ROUTINE_STATUS_PASS);
        }
        let status = if (done_mask & 0x04) != 0 { ROUTINE_STATUS_PASS } else { ROUTINE_STATUS_IDLE };
        let packed = rd32(st + OFF_UDS_CYL_SMOOTH_PACKED);
        wr8(resp_ptr + 4, status as u8);
        wr_be32(resp_ptr + 5, packed);
        return 9;
    }

    if rid == 0xF004 {
        // EWP Electric Coolant Pump Bleed Routine (100% EWP bleed cycle)
        if subfn == 0x01 {
            wr32(st + OFF_UDS_IO_EWP_PCT, 100);
            wr8(RAM_NEWPSOLL, 255);
            wr32(ADDR_MECHATRONICS_STATE + 0x14, 255);
            done_mask |= 0x08;
            wr32(st + OFF_UDS_ROUTINES_DONE_MASK, done_mask);
            wr32(st + OFF_UDS_LAST_ROUTINE_ID, 0xF004);
            wr32(st + OFF_UDS_LAST_ROUTINE_ST, ROUTINE_STATUS_PASS);
        }
        let status = if (done_mask & 0x08) != 0 { ROUTINE_STATUS_PASS } else { ROUTINE_STATUS_IDLE };
        wr8(resp_ptr + 4, status as u8);
        wr8(resp_ptr + 5, 100);
        wr8(resp_ptr + 6, 0x01);
        return 7;
    }

    if rid == 0xF005 {
        // High/Low-Pressure Fuel System Prime (primes EKPS + rail to 50 bar)
        if subfn == 0x01 {
            wr32(st + OFF_UDS_IO_EKPS_PRIME, 1);
            wr32(st + OFF_UDS_FUEL_PRIME_BAR, 50);
            wr16(RAM_PRSOLL_W, 10_000); // 5.0 MPa = 50 bar @ 0.0005 MPa/LSB
            wr16(RAM_PRIST_W, 10_000);
            done_mask |= 0x10;
            wr32(st + OFF_UDS_ROUTINES_DONE_MASK, done_mask);
            wr32(st + OFF_UDS_LAST_ROUTINE_ID, 0xF005);
            wr32(st + OFF_UDS_LAST_ROUTINE_ST, ROUTINE_STATUS_PASS);
        }
        let status = if (done_mask & 0x10) != 0 { ROUTINE_STATUS_PASS } else { ROUTINE_STATUS_IDLE };
        wr8(resp_ptr + 4, status as u8);
        wr_be16(resp_ptr + 5, rd32(st + OFF_UDS_FUEL_PRIME_BAR) as u16);
        return 7;
    }

    if rid == 0xF006 {
        // Electric Wastegate (EWG) End-Stop Calibration
        if subfn == 0x01 {
            wr32(st + OFF_UDS_EWG_OPEN_MV, 750);
            wr32(st + OFF_UDS_EWG_CLOSED_MV, 4150);
            done_mask |= 0x20;
            wr32(st + OFF_UDS_ROUTINES_DONE_MASK, done_mask);
            wr32(st + OFF_UDS_LAST_ROUTINE_ID, 0xF006);
            wr32(st + OFF_UDS_LAST_ROUTINE_ST, ROUTINE_STATUS_PASS);
        }
        let status = if (done_mask & 0x20) != 0 { ROUTINE_STATUS_PASS } else { ROUTINE_STATUS_IDLE };
        wr8(resp_ptr + 4, status as u8);
        wr_be16(resp_ptr + 5, rd32(st + OFF_UDS_EWG_OPEN_MV) as u16);
        wr_be16(resp_ptr + 7, rd32(st + OFF_UDS_EWG_CLOSED_MV) as u16);
        return 9;
    }

    if rid == 0xF007 {
        // Reset All Engine Adaptations
        if subfn == 0x01 {
            crate::adaptations::rust_adapt_reset();
            wr32(st + OFF_UDS_VVT_MIN_UM, 0);
            wr32(st + OFF_UDS_VVT_MAX_UM, 0);
            wr32(st + OFF_UDS_VANOS_IN_X10, 0);
            wr32(st + OFF_UDS_VANOS_EX_X10, 0);
            wr32(st + OFF_UDS_EWG_OPEN_MV, 0);
            wr32(st + OFF_UDS_EWG_CLOSED_MV, 0);
            wr32(st + OFF_UDS_FUEL_PRIME_BAR, 0);
            let cnt = rd32(st + OFF_UDS_ADAPT_RESET_CNT).wrapping_add(1);
            wr32(st + OFF_UDS_ADAPT_RESET_CNT, cnt);
            done_mask |= 0x40;
            wr32(st + OFF_UDS_ROUTINES_DONE_MASK, done_mask);
            wr32(st + OFF_UDS_LAST_ROUTINE_ID, 0xF007);
            wr32(st + OFF_UDS_LAST_ROUTINE_ST, ROUTINE_STATUS_PASS);
        }
        let status = if (done_mask & 0x40) != 0 { ROUTINE_STATUS_PASS } else { ROUTINE_STATUS_IDLE };
        wr8(resp_ptr + 4, status as u8);
        wr_be16(resp_ptr + 5, rd32(st + OFF_UDS_ADAPT_RESET_CNT) as u16);
        return 7;
    }

    wr_nrc(resp_ptr, 0x31, 0x31)
}

// ---------------------------------------------------------------------------
// UDS 0x27 SecurityAccess (Level 1 Seed-Key)
// ---------------------------------------------------------------------------

/// Handle UDS `0x27 01` (RequestSeed) and `0x27 02 <key32>` (SendKey).
pub fn handle_uds27(req_ptr: u32, req_len: u32, resp_ptr: u32, max_len: u32) -> u32 {
    if req_len < 2 {
        return wr_nrc(resp_ptr, 0x27, 0x13);
    }
    let subfn = rd8(req_ptr + 1);
    let st = ADDR_UDS_SERVICES_STATE;

    if subfn == 0x01 {
        if max_len < 6 {
            return wr_nrc(resp_ptr, 0x27, 0x14);
        }
        let cnt = rd32(st + OFF_UDS_SEED_COUNTER).wrapping_add(1);
        wr32(st + OFF_UDS_SEED_COUNTER, cnt);
        let seed = 0x5EED_0000u32.wrapping_add(cnt.wrapping_mul(0x0101_0101));
        wr32(st + OFF_UDS_LAST_SEED, seed);
        wr8(resp_ptr, 0x67);
        wr8(resp_ptr + 1, 0x01);
        wr_be32(resp_ptr + 2, seed);
        return 6;
    }

    if subfn == 0x02 {
        if req_len < 6 {
            return wr_nrc(resp_ptr, 0x27, 0x13);
        }
        let seed = rd32(st + OFF_UDS_LAST_SEED);
        if seed == 0 {
            return wr_nrc(resp_ptr, 0x27, 0x24); // requestSequenceError
        }
        let key = ((rd8(req_ptr + 2) as u32) << 24)
            | ((rd8(req_ptr + 3) as u32) << 16)
            | ((rd8(req_ptr + 4) as u32) << 8)
            | (rd8(req_ptr + 5) as u32);
        let expected = (seed ^ SEC_XOR_CONST).wrapping_add(SEC_ADD_CONST);
        if key == expected {
            wr32(st + OFF_UDS_SECURITY_LEVEL, 1);
            wr8(resp_ptr, 0x67);
            wr8(resp_ptr + 1, 0x02);
            return 2;
        }
        wr32(st + OFF_UDS_SECURITY_LEVEL, 0);
        return wr_nrc(resp_ptr, 0x27, 0x35); // InvalidKey
    }

    wr_nrc(resp_ptr, 0x27, 0x12)
}

// ---------------------------------------------------------------------------
// OBD-II Modes 0x01, 0x02, 0x06, 0x09
// ---------------------------------------------------------------------------

/// OBD-II Mode `0x01 01`: returns `41 01 <MIL|DTC_CNT> <supported> <readiness_mask>`.
pub fn handle_obd01(req_ptr: u32, req_len: u32, resp_ptr: u32, max_len: u32) -> u32 {
    if req_len < 2 || rd8(req_ptr + 1) != 0x01 {
        return wr_nrc(resp_ptr, 0x01, 0x12);
    }
    if max_len < 5 {
        return wr_nrc(resp_ptr, 0x01, 0x14);
    }
    let obd = ADDR_OBD_SAFETY_STATE;
    let mil = rd32(obd + OFF_MIL_STATE);
    let readiness = (rd32(obd + OFF_OBD_READINESS_MASK) & 0x7F) as u8;
    let dtc_cnt = rd8(DSPR_SELECTED_COUNT) & 0x7F;
    let mil_dtc = if mil != 0 { 0x80 | dtc_cnt } else { dtc_cnt };

    wr8(resp_ptr, 0x41);
    wr8(resp_ptr + 1, 0x01);
    wr8(resp_ptr + 2, mil_dtc);
    wr8(resp_ptr + 3, 0x7F); // 7 supported monitors
    wr8(resp_ptr + 4, readiness);
    5
}

/// OBD-II Mode `0x02 02 00`: returns `42 02 00 <first_DTC_hi> <first_DTC_lo>`.
pub fn handle_obd02(req_ptr: u32, req_len: u32, resp_ptr: u32, max_len: u32) -> u32 {
    if req_len < 3 || rd8(req_ptr + 1) != 0x02 || rd8(req_ptr + 2) != 0x00 {
        return wr_nrc(resp_ptr, 0x02, 0x12);
    }
    if max_len < 5 {
        return wr_nrc(resp_ptr, 0x02, 0x14);
    }
    let first_dtc24 = rd32(ADDR_FREEZE_FRAME_TABLE + FF_OFF_DTC24);
    let dtc16 = ((first_dtc24 >> 8) & 0xFFFF) as u16;
    wr8(resp_ptr, 0x42);
    wr8(resp_ptr + 1, 0x02);
    wr8(resp_ptr + 2, 0x00);
    wr_be16(resp_ptr + 3, dtc16);
    5
}

/// OBD-II Mode `0x06 01`: returns `46 01 <CAT_OSC_u16> <EVAP_PA_u16> <MISFIRE_SUM_u16>`.
pub fn handle_obd06(req_ptr: u32, req_len: u32, resp_ptr: u32, max_len: u32) -> u32 {
    if req_len < 2 || rd8(req_ptr + 1) != 0x01 {
        return wr_nrc(resp_ptr, 0x06, 0x12);
    }
    if max_len < 8 {
        return wr_nrc(resp_ptr, 0x06, 0x14);
    }
    let obd = ADDR_OBD_SAFETY_STATE;
    let cat_osc = rd32(obd + OFF_OSC_RATIO_X1000) as u16;
    let evap_pa = rd32(obd + OFF_EVAP_LEAK_PA) as u16;
    let mf0 = rd32(obd + OFF_MISFIRE_CNT_200_0);
    let mf1 = rd32(obd + OFF_MISFIRE_CNT_200_0 + 4);
    let mf2 = rd32(obd + OFF_MISFIRE_CNT_200_0 + 8);
    let mf3 = rd32(obd + OFF_MISFIRE_CNT_200_0 + 12);
    let mf_sum = mf0.wrapping_add(mf1).wrapping_add(mf2).wrapping_add(mf3) as u16;

    wr8(resp_ptr, 0x46);
    wr8(resp_ptr + 1, 0x01);
    wr_be16(resp_ptr + 2, cat_osc);
    wr_be16(resp_ptr + 4, evap_pa);
    wr_be16(resp_ptr + 6, mf_sum);
    8
}

/// OBD-II Mode `0x09 02` (17-byte VIN) and `0x09 06` (4-byte CARB9CVN).
pub fn handle_obd09(req_ptr: u32, req_len: u32, resp_ptr: u32, max_len: u32) -> u32 {
    if req_len < 2 {
        return wr_nrc(resp_ptr, 0x09, 0x13);
    }
    let infotype = rd8(req_ptr + 1);
    if infotype == 0x02 {
        if max_len < 20 {
            return wr_nrc(resp_ptr, 0x09, 0x14);
        }
        wr8(resp_ptr, 0x49);
        wr8(resp_ptr + 1, 0x02);
        wr8(resp_ptr + 2, 0x01);
        // 17-byte F30 328i N20B20O0 VIN: "WBA3A5C57EF600001"
        wr8(resp_ptr + 3, b'W');
        wr8(resp_ptr + 4, b'B');
        wr8(resp_ptr + 5, b'A');
        wr8(resp_ptr + 6, b'3');
        wr8(resp_ptr + 7, b'A');
        wr8(resp_ptr + 8, b'5');
        wr8(resp_ptr + 9, b'C');
        wr8(resp_ptr + 10, b'5');
        wr8(resp_ptr + 11, b'7');
        wr8(resp_ptr + 12, b'E');
        wr8(resp_ptr + 13, b'F');
        wr8(resp_ptr + 14, b'6');
        wr8(resp_ptr + 15, b'0');
        wr8(resp_ptr + 16, b'0');
        wr8(resp_ptr + 17, b'0');
        wr8(resp_ptr + 18, b'0');
        wr8(resp_ptr + 19, b'1');
        return 20;
    }
    if infotype == 0x06 {
        if max_len < 7 {
            return wr_nrc(resp_ptr, 0x09, 0x14);
        }
        wr8(resp_ptr, 0x49);
        wr8(resp_ptr + 1, 0x06);
        wr8(resp_ptr + 2, 0x01);
        wr_be32(resp_ptr + 3, CARB9_CVN);
        return 7;
    }
    wr_nrc(resp_ptr, 0x09, 0x12)
}
