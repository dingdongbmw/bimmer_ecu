//! Phase 2B: BMW F30 328i Start-Button / KL15 / KL50 Chassis State Machine & PT-CAN TX.
//!
//! Lives at fixed DSPR address `0xD001_CA00` (`ChassisState`, 64 bytes `0xD001_CA00..0xD001_CA3F`).
//! Coordinates `FEM_BODY` KL15 wake, EWS4 immobilizer authorization, brake + Start/Stop button
//! starter engagement (`KL50`) with 8000 ms crank protection, automatic starter release at
//! `>= 450 rpm` (`0x137` running flag), and MultiCAN TX status publishing (`0x0A5`, `0x0DC`,
//! `0x0F3`, `0x137`, `0x3F9`, `0x512`).

use crate::regs::*;

pub const STATE_OFF: u32 = 0;
pub const STATE_WAKE_KL15: u32 = 1;
pub const STATE_CRANKING_KL50: u32 = 2;
pub const STATE_RUNNING: u32 = 3;
pub const STATE_STOPPING: u32 = 4;

const CRANK_TIMEOUT_MS: u32 = 8000;
const RUNNING_RPM_X4_THRESH: u32 = 450 * 4; // 450 rpm

/// Fixed DSPR telemetry struct at `0xD001_CA00` (64 bytes, 16 x u32).
#[repr(C)]
pub struct ChassisState {
    pub state: u32,                  // +0x00: 0=OFF, 1=WAKE_KL15, 2=CRANKING_KL50, 3=RUNNING, 4=STOPPING
    pub ews4_authorized: u32,        // +0x04
    pub starter_kl50_on: u32,        // +0x08
    pub crank_timer_ms: u32,         // +0x0C (hard starter cutoff at 8000 ms)
    pub can_0x137_running_flag: u32, // +0x10 (FEM_BODY starter release & engine running)
    pub can_0x0dc_starter_fb: u32,   // +0x14
    pub can_0x512_nm_active: u32,    // +0x18
    pub ews4_resp_lo: u32,           // +0x1C
    pub ews4_resp_hi: u32,           // +0x20
    pub estop_latched: u32,          // +0x24
    pub _reserved: [u32; 6],         // +0x28..+0x3C
}

const OFF_STATE: u32 = 0x00;
const OFF_EWS4_AUTH: u32 = 0x04;
const OFF_STARTER_KL50: u32 = 0x08;
const OFF_CRANK_TIMER: u32 = 0x0C;
const OFF_CAN_137_RUN: u32 = 0x10;
const OFF_CAN_0DC_FB: u32 = 0x14;
const OFF_CAN_512_NM: u32 = 0x18;
const OFF_EWS4_RESP_LO: u32 = 0x1C;
const OFF_EWS4_RESP_HI: u32 = 0x20;
const OFF_ESTOP_LATCHED: u32 = 0x24;

// Exact MultiCAN TX Message Object indices from Phase 2A (`Can_Init` 0x800CFB24)
const MO_TX_0A5: u32 = 2;
const MO_TX_137: u32 = 9;
const MO_TX_0DC: u32 = 15;
const MO_TX_0F3: u32 = 16;
const MO_TX_3F9: u32 = 51;
const MO_TX_512: u32 = 74;

// MultiCAN MOCTR SET bits: MSGVAL (21) | TXEN0 (25) | TXEN1 (26) | TXRQ (24) | NEWDAT (19)
const MOCTR_SET_TX_SEND: u32 = (1 << 21) | (1 << 24) | (1 << 25) | (1 << 26) | (1 << 19);

/// Zero `ChassisState` (`0xD001_CA00..0xD001_CA3F`) on boot.
pub fn chassis_init() {
    let base = ADDR_CHASSIS_STATE;
    let mut i: u32 = 0;
    while i < 16 {
        wr32(base + i * 4, 0);
        i += 1;
    }
}

/// Helper called by `ews4.rs` to record EWS4 authorization state and response words.
pub fn set_ews4_result(authorized: u32, resp_lo: u32, resp_hi: u32) {
    let base = ADDR_CHASSIS_STATE;
    wr32(base + OFF_EWS4_AUTH, authorized);
    wr32(base + OFF_EWS4_RESP_LO, resp_lo);
    wr32(base + OFF_EWS4_RESP_HI, resp_hi);
}

/// Read current `ChassisState.state` (`0..4`).
#[inline(always)]
pub fn read_chassis_state() -> u32 {
    rd32(ADDR_CHASSIS_STATE + OFF_STATE)
}

/// Write an 11-bit standard CAN frame into MultiCAN `MO[mo_idx]` TX buffer.
#[inline(always)]
fn can_tx_mo(mo_idx: u32, std_id: u32, data_lo: u32, data_hi: u32) {
    let mo_base = ADDR_MULTICAN_MO_BASE + mo_idx * 0x20;
    wr32(mo_base + 0x10, data_lo);
    wr32(mo_base + 0x14, data_hi);
    wr32(mo_base + 0x18, 0x8000_0000 | ((std_id & 0x7FF) << 18));
    wr32(mo_base + 0x1C, MOCTR_SET_TX_SEND);
}

/// Execute one F30 328i Start-Button / KL15 / KL50 chassis state machine step.
///
/// - `kl15`: terminal 15 ignition wake (`0` or `1`)
/// - `start_btn`: F30 Start/Stop button pressed (`0` or `1`)
/// - `brake_pressed`: brake pedal switch active (`0` or `1`)
/// - `dt_ms`: elapsed step time in milliseconds
/// - Returns updated `ChassisState.state` (`0..4`).
#[no_mangle]
pub extern "C" fn rust_chassis_step(
    kl15: u32,
    start_btn: u32,
    brake_pressed: u32,
    dt_ms: u32,
) -> u32 {
    let base = ADDR_CHASSIS_STATE;
    let rpm_x4 = rd32(ADDR_CRANK_SYNC_STATE + 0x10);

    let mut state = rd32(base + OFF_STATE);
    let ews4_auth = rd32(base + OFF_EWS4_AUTH);
    let starter_on: u32;
    let mut crank_timer = rd32(base + OFF_CRANK_TIMER);
    let run_flag: u32;
    let starter_fb: u32;
    let nm_active: u32;
    let estop_latched = rd32(base + OFF_ESTOP_LATCHED);

    if state == STATE_OFF {
        if kl15 != 0 && estop_latched == 0 {
            state = STATE_WAKE_KL15;
            nm_active = 1;
            starter_on = 0;
            starter_fb = 0;
            run_flag = 0;
            crank_timer = 0;
        } else {
            nm_active = 0;
            starter_on = 0;
            starter_fb = 0;
            run_flag = 0;
            crank_timer = 0;
        }
    } else if state == STATE_WAKE_KL15 {
        if kl15 == 0 {
            state = STATE_OFF;
            nm_active = 0;
            starter_on = 0;
            starter_fb = 0;
            run_flag = 0;
            crank_timer = 0;
        } else if start_btn != 0 && brake_pressed != 0 && ews4_auth != 0 && estop_latched == 0 {
            state = STATE_CRANKING_KL50;
            nm_active = 1;
            starter_on = 1;
            starter_fb = 1;
            run_flag = 0;
            crank_timer = 0;
        } else {
            nm_active = 1;
            starter_on = 0;
            starter_fb = 0;
            run_flag = 0;
        }
    } else if state == STATE_CRANKING_KL50 {
        nm_active = 1;
        if kl15 == 0 || estop_latched != 0 {
            state = STATE_STOPPING;
            starter_on = 0;
            starter_fb = 0;
            run_flag = 0;
        } else if rpm_x4 >= RUNNING_RPM_X4_THRESH {
            state = STATE_RUNNING;
            starter_on = 0;
            starter_fb = 0;
            run_flag = 1;
        } else {
            crank_timer = crank_timer.wrapping_add(dt_ms);
            if crank_timer >= CRANK_TIMEOUT_MS {
                // Hard 8000 ms starter thermal protection cutoff
                state = STATE_WAKE_KL15;
                starter_on = 0;
                starter_fb = 0;
                run_flag = 0;
                crank_timer = 0;
            } else {
                starter_on = 1;
                starter_fb = 1;
                run_flag = 0;
            }
        }
    } else if state == STATE_RUNNING {
        nm_active = 1;
        starter_on = 0;
        starter_fb = 0;
        if kl15 == 0 || start_btn != 0 || estop_latched != 0 {
            state = STATE_STOPPING;
            run_flag = 0;
        } else {
            run_flag = 1;
        }
    } else {
        // STATE_STOPPING
        starter_on = 0;
        starter_fb = 0;
        run_flag = 0;
        if kl15 == 0 && rpm_x4 == 0 {
            state = STATE_OFF;
            nm_active = 0;
        } else {
            nm_active = if kl15 != 0 { 1 } else { 0 };
        }
    }

    // Store updated ChassisState in DSPR
    wr32(base + OFF_STATE, state);
    wr32(base + OFF_STARTER_KL50, starter_on);
    wr32(base + OFF_CRANK_TIMER, crank_timer);
    wr32(base + OFF_CAN_137_RUN, run_flag);
    wr32(base + OFF_CAN_0DC_FB, starter_fb);
    wr32(base + OFF_CAN_512_NM, nm_active);
    wr8(RAM_B_KL15, if kl15 != 0 { 1 } else { 0 });

    // Publish live status frames to MultiCAN TX Message Objects
    let rpm_u16 = (rpm_x4 & 0xFFFF) as u32;
    let tmot_u8 = rd8(RAM_TMOT) as u32;
    let toel_u8 = rd8(RAM_TOEL) as u32;

    // 0x0A5: RPM, state, running flag
    can_tx_mo(MO_TX_0A5, 0x0A5, (rpm_u16 << 16) | (state & 0xFF), run_flag);
    // 0x0DC: Starter feedback
    can_tx_mo(MO_TX_0DC, 0x0DC, (starter_fb & 0xFF) | ((starter_on & 1) << 8), crank_timer);
    // 0x0F3: Engine RPM / gearbox interface
    can_tx_mo(MO_TX_0F3, 0x0F3, rpm_u16, (state & 0xFF) | ((run_flag & 1) << 8));
    // 0x137: FEM_BODY starter release & engine running status
    can_tx_mo(MO_TX_137, 0x137, (run_flag & 0xFF) | ((ews4_auth & 1) << 8), state);
    // 0x3F9: Coolant/oil temp & engine running state
    can_tx_mo(MO_TX_3F9, 0x3F9, (tmot_u8) | (toel_u8 << 8) | ((run_flag & 1) << 16), state);
    // 0x512: BMW AUTOSAR Network Management heartbeat (ECU addr 0x12)
    can_tx_mo(MO_TX_512, 0x512, 0x0000_0012 | ((nm_active & 1) << 8), state);

    state
}
