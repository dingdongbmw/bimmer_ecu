//! Task 33: Live Bosch CY320 / R2S2 SPI Q&A Watchdog Seed-Key &
//! Power-Stage Open/Short Fault Readback (`SSC0` @ `0xF010_0100`).
//!
//! Live telemetry lives at fixed DSPR address `0xD001_CC80` (`Cy320State`, 52 bytes),
//! after `CalMapSnapshot` (`0xD001_CC00`) and cleanly below `SAFE_CSA_BASE = 0xD001_D000`.
//!
//! Every detected watchdog cutoff or power-stage open/short fault reports a **real**
//! Bosch MEVD17.2.9 DFC index via `dsm::rust_dsm_report(dfc_id, 1)`, surfacing genuine
//! BMW 24-bit DTCs through `rust_dfes_read()` / UDS `0x19 02 FF`.

use crate::asic::{ssc_xfer16, ADDR_SSC0_BASE};
use crate::dsm::rust_dsm_report;
use crate::regs::*;

// ---------------------------------------------------------------------------
// Cy320State DSPR Telemetry Layout (0xD001_CC80, 52 bytes = 13 x u32)
// ---------------------------------------------------------------------------

#[repr(C)]
pub struct Cy320State {
    pub qa_last_question: u32,   // +0x00: 0..15 4-bit CY320 question token
    pub qa_answers: [u32; 4],    // +0x04..+0x10: [A3, A2, A1, A0] sequential SPI answer bytes
    pub qa_err_counter: u32,     // +0x14: 0..7; >= 7 trips abe_enabled = 0
    pub abe_enabled: u32,        // +0x18: 1 = Actuator Bank Enable active, 0 = safety cutoff
    pub coil_fault_mask: u32,    // +0x1C: 4 cyls x 2 bits (0=OK, 1=OL, 2=SCG, 3=SCB)
    pub inj_fault_mask: u32,     // +0x20: 4 cyls x 2 bits (0=OK, 1=OL, 2=SCG, 3=SCB)
    pub hbridge_fault_mask: u32, // +0x24: bit0=DK, bit1=EWG, bit2=MSV, bit3=VANOS, bit4=VVT
    pub isolated_cyl_mask: u32,  // +0x28: bit0..3 = Cyl 1..4 disabled due to coil/inj fault
    pub active_fault_count: u32, // +0x2C: total active power-stage faults
    pub qa_tx_count: u32,        // +0x30: total Q&A SPI answer frames transmitted to SSC0_TB
}

pub const OFF_QA_LAST_QUESTION: u32 = 0x00;
pub const OFF_QA_ANSWERS0: u32 = 0x04;
pub const OFF_QA_ERR_COUNTER: u32 = 0x14;
pub const OFF_ABE_ENABLED: u32 = 0x18;
pub const OFF_COIL_FAULT_MASK: u32 = 0x1C;
pub const OFF_INJ_FAULT_MASK: u32 = 0x20;
pub const OFF_HBRIDGE_FAULT_MASK: u32 = 0x24;
pub const OFF_ISOLATED_CYL_MASK: u32 = 0x28;
pub const OFF_ACTIVE_FAULT_COUNT: u32 = 0x2C;
pub const OFF_QA_TX_COUNT: u32 = 0x30;

// ---------------------------------------------------------------------------
// Real Bosch MEVD17.2.9 DFC Indices (verified in generated_tables.c)
// ---------------------------------------------------------------------------

/// CY320 Q&A Watchdog ABE hardware cutoff -> BMW DTC 0x1F0532 (DME internal monitoring)
pub const DFC_CY320_WDG_ABE: u32 = 167;

/// Ignition Coil Cyl 1..4 Open-Circuit (OL) -> BMW DTCs 0x152108, 0x152208, 0x152308, 0x152408
static COIL_DFC_OL: [u16; 4] = [1227, 1230, 1228, 1229];
/// Ignition Coil Cyl 1..4 Short-to-Ground (SCG) -> BMW DTCs 0x150102, 0x150202, 0x150302, 0x150402
static COIL_DFC_SCG: [u16; 4] = [901, 904, 902, 903];
/// Ignition Coil Cyl 1..4 Short-to-B+ (SCB) -> BMW DTCs 0x150C11, 0x150C12, 0x150C13, 0x150C14
static COIL_DFC_SCB: [u16; 4] = [897, 900, 898, 899];

/// HDEV5 Injector Cyl 1..4 Open-Circuit (OL) -> BMW DTCs 0x110104, 0x110204, 0x110304, 0x110404
static INJ_DFC_OL: [u16; 4] = [990, 993, 991, 992];
/// HDEV5 Injector Cyl 1..4 Short-to-Ground (SCG) -> BMW DTCs 0x110102, 0x110202, 0x110302, 0x110402
static INJ_DFC_SCG: [u16; 4] = [1002, 1005, 1003, 1004];
/// HDEV5 Injector Cyl 1..4 Short-to-B+ (SCB) -> BMW DTCs 0x110101, 0x110201, 0x110301, 0x110401
static INJ_DFC_SCB: [u16; 4] = [994, 997, 995, 996];

/// H-Bridge & Solenoid Drivers (bit 0..4):
///   bit0 DK_OT/SC    -> DFC 879  (0x101408)
///   bit1 EWG_OT/SC   -> DFC 674  (0x123401)
///   bit2 MSV_OL/SC   -> DFC 1022 (0x11A001)
///   bit3 VANOS_OL/SC -> DFC 911  (0x130001)
///   bit4 VVT_OT/SC   -> DFC 873  (0x133208)
static HBRIDGE_DFC: [u16; 5] = [879, 674, 1022, 911, 873];

// ---------------------------------------------------------------------------
// Bosch CY320 / R2S2 16 x 4 Q&A Watchdog Seed-Key Answer Table [A3, A2, A1, A0]
// ---------------------------------------------------------------------------

static CY320_QA_TABLE: [[u8; 4]; 16] = [
    [0xFF, 0x0F, 0xF0, 0x00], // Q=0
    [0xB0, 0x40, 0xBF, 0x4F], // Q=1
    [0xE9, 0x19, 0xE6, 0x16], // Q=2
    [0xA6, 0x56, 0xA9, 0x59], // Q=3
    [0x75, 0x85, 0x7A, 0x8A], // Q=4
    [0x3A, 0xCA, 0x35, 0xC5], // Q=5
    [0x63, 0x93, 0x6C, 0x9C], // Q=6
    [0x2C, 0xDC, 0x23, 0xD3], // Q=7
    [0xD2, 0x22, 0xDD, 0x2D], // Q=8
    [0x9D, 0x6D, 0x92, 0x62], // Q=9
    [0xC4, 0x34, 0xCB, 0x3B], // Q=10
    [0x8B, 0x7B, 0x84, 0x74], // Q=11
    [0x58, 0xA8, 0x57, 0xA7], // Q=12
    [0x17, 0xE7, 0x18, 0xE8], // Q=13
    [0x4E, 0xBE, 0x41, 0xB1], // Q=14
    [0x01, 0xF1, 0x0E, 0xFE], // Q=15
];

/// Reset `Cy320State` at `0xD001_CC80` and enable Actuator Bank Enable (`abe_enabled = 1`).
#[no_mangle]
pub extern "C" fn rust_cy320_reset() {
    let base = ADDR_CY320_STATE;
    let mut i: u32 = 0;
    while i < 13 {
        wr32(base + i * 4, 0);
        i += 1;
    }
    wr32(base + OFF_ABE_ENABLED, 1);
}

/// Execute one Bosch CY320 / R2S2 4-byte Q&A SPI watchdog seed-key exchange.
///
/// - Computes `[A3, A2, A1, A0]` for `question_4bit & 0x0F`.
/// - Transmits all 4 answer frames (`0xDC00 | answer_byte`) to `SSC0_TB` (`0xF010_0120`).
/// - On `force_bad_resp != 0`, increments `qa_err_counter` up to 7; at `>= 7`, drops
///   `abe_enabled = 0` (hardware actuator bank cutoff) and reports `DFC_CY320_WDG_ABE` (0x1F0532).
/// - On valid response (`force_bad_resp == 0`), decrements `qa_err_counter` toward 0 and
///   keeps/restores `abe_enabled = 1`.
/// - Returns `abe_enabled`.
#[no_mangle]
pub extern "C" fn rust_cy320_qa_exchange(question_4bit: u32, force_bad_resp: u32) -> u32 {
    let base = ADDR_CY320_STATE;
    let q = (question_4bit & 0x0F) as usize;
    wr32(base + OFF_QA_LAST_QUESTION, q as u32);

    let mut tx_cnt = rd32(base + OFF_QA_TX_COUNT);
    let mut k: usize = 0;
    while k < 4 {
        let ans = CY320_QA_TABLE[q][k] as u32;
        wr32(base + OFF_QA_ANSWERS0 + (k as u32) * 4, ans);
        let wire_byte = if force_bad_resp != 0 {
            (ans ^ 0xFF) & 0xFF
        } else {
            ans
        };
        let frame: u16 = (0xDC00u32 | wire_byte) as u16;
        let _ = ssc_xfer16(ADDR_SSC0_BASE, frame);
        tx_cnt += 1;
        k += 1;
    }
    wr32(base + OFF_QA_TX_COUNT, tx_cnt);

    let err = rd32(base + OFF_QA_ERR_COUNTER);
    if force_bad_resp != 0 {
        let next_err = if err < 7 { err.wrapping_add(1) } else { 7 };
        wr32(base + OFF_QA_ERR_COUNTER, next_err);
        if next_err >= 7 {
            wr32(base + OFF_ABE_ENABLED, 0);
            rust_dsm_report(DFC_CY320_WDG_ABE, 1);
            return 0;
        }
        return rd32(base + OFF_ABE_ENABLED);
    }
    if err != 0 {
        wr32(base + OFF_QA_ERR_COUNTER, err.wrapping_sub(1));
    }
    wr32(base + OFF_ABE_ENABLED, 1);
    1
}

/// Poll Bosch CY320 / HDEV5 power-stage diagnostic readback registers.
///
/// - `coil_diag`: 4 cylinders x 2 bits (`0=OK, 1=OL, 2=SCG, 3=SCB`)
/// - `inj_diag`:  4 cylinders x 2 bits (`0=OK, 1=OL, 2=SCG, 3=SCB`)
/// - `hbridge_diag`: `bit0=DK, bit1=EWG, bit2=MSV, bit3=VANOS, bit4=VVT`
///
/// Sets `isolated_cyl_mask` for any cylinder with an open/short coil or injector fault
/// and reports real Bosch DFC IDs via `dsm::rust_dsm_report(dfc_id, 1)`.
/// Returns `active_fault_count`.
#[no_mangle]
pub extern "C" fn rust_cy320_poll_power_stages(
    coil_diag: u32,
    inj_diag: u32,
    hbridge_diag: u32,
) -> u32 {
    let base = ADDR_CY320_STATE;
    let c_mask = coil_diag & 0xFF;
    let i_mask = inj_diag & 0xFF;
    let h_mask = hbridge_diag & 0x1F;

    let mut isolated: u32 = 0;
    let mut fault_cnt: u32 = 0;

    // 4x Ignition Coils (2 bits per cylinder)
    let mut cyl: usize = 0;
    while cyl < 4 {
        let code = (c_mask >> ((cyl as u32) * 2)) & 0x03;
        if code != 0 {
            isolated |= 1u32 << (cyl as u32);
            fault_cnt += 1;
            let dfc: u32 = if code == 1 {
                COIL_DFC_OL[cyl] as u32
            } else if code == 2 {
                COIL_DFC_SCG[cyl] as u32
            } else {
                COIL_DFC_SCB[cyl] as u32
            };
            rust_dsm_report(dfc, 1);
        }
        cyl += 1;
    }

    // 4x HDEV5 Direct Injectors (2 bits per cylinder)
    cyl = 0;
    while cyl < 4 {
        let code = (i_mask >> ((cyl as u32) * 2)) & 0x03;
        if code != 0 {
            isolated |= 1u32 << (cyl as u32);
            fault_cnt += 1;
            let dfc: u32 = if code == 1 {
                INJ_DFC_OL[cyl] as u32
            } else if code == 2 {
                INJ_DFC_SCG[cyl] as u32
            } else {
                INJ_DFC_SCB[cyl] as u32
            };
            rust_dsm_report(dfc, 1);
        }
        cyl += 1;
    }

    // 5x H-Bridge & Solenoid Drivers (bits 0..4)
    let mut hb: usize = 0;
    while hb < 5 {
        if ((h_mask >> (hb as u32)) & 1) != 0 {
            fault_cnt += 1;
            rust_dsm_report(HBRIDGE_DFC[hb] as u32, 1);
        }
        hb += 1;
    }

    wr32(base + OFF_COIL_FAULT_MASK, c_mask);
    wr32(base + OFF_INJ_FAULT_MASK, i_mask);
    wr32(base + OFF_HBRIDGE_FAULT_MASK, h_mask);
    wr32(base + OFF_ISOLATED_CYL_MASK, isolated);
    wr32(base + OFF_ACTIVE_FAULT_COUNT, fault_cnt);
    fault_cnt
}
