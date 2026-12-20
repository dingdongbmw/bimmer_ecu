//! Pure-Rust Bosch MEVD17.2.9 DSM / DFES Fault Memory Manager.

use crate::regs::*;

extern "C" {
    static RUST_DME_DFC_DTC24: [u32; 1327];
}

/// Exact Bosch 3-byte DTC lookup for all 1,327 DFC IDs (`.rodata` table in `generated_tables.c`).
pub fn dfc_to_dtc24(dfc_id: u16) -> u32 {
    let idx = dfc_id as usize;
    if idx < 1327 {
        unsafe { *RUST_DME_DFC_DTC24.as_ptr().add(idx) }
    } else {
        0
    }
}

/// Clear all DSM/DFES fault slots cleanly (0 DTCs).
pub fn dsm_init() {
    let mut slot: u32 = 0;
    while slot < (MAX_FAULT_SLOTS as u32) {
        wr16(DSPR_DFC_SLOT_IDS + slot * 2, 0);
        wr8(DSPR_SLOT_FLAGS_LO + slot, 0);
        wr8(DSPR_SLOT_FLAGS_HI + slot, 0);
        wr8(DSPR_SELECTED_SLOTS + slot, 0);
        slot += 1;
    }
    wr8(DSPR_SELECTED_COUNT, 0);
    wr32(DSPR_ACCESS_MASK, 0xFFFF_FFFF);

    let mut i: u32 = 0;
    while i < 1327 {
        wr8(DSPR_DFC_STATUS + i, 0);
        i += 1;
    }
    crate::uds_services::freeze_frames_clear();
}

/// Real TriCore DSM_ReportCheck entrypoint (`0x80085E0E`).
///
/// Records an active fault into the Bosch DSPR fault slot table (`DSPR_DFC_SLOT_IDS`,
/// `DSPR_SLOT_FLAGS_LO`, `DSPR_SELECTED_SLOTS`, `DSPR_SELECTED_COUNT`, `DSPR_DFC_STATUS`).
#[inline(never)]
pub fn dsm_report_check_impl(dfc_id: u32, status: u32, fault_active: u32, _debounce: u32) {
    if dfc_id == 0 || dfc_id >= 1327 {
        return;
    }
    if fault_active == 0 && status == 0 {
        return;
    }

    // Store UDS DTC status byte (0x2B = confirmed + pending + testFailed + testFailedThisOpCycle)
    let uds_status: u8 = 0x2B;
    wr8(DSPR_DFC_STATUS + dfc_id, uds_status);

    // Check if DFC already exists in a fault slot, else allocate first free slot
    let mut slot: u32 = 0;
    let mut found_slot: u32 = MAX_FAULT_SLOTS as u32;
    let mut free_slot: u32 = MAX_FAULT_SLOTS as u32;
    while slot < (MAX_FAULT_SLOTS as u32) {
        let existing = rd16(DSPR_DFC_SLOT_IDS + slot * 2) as u32;
        if existing == dfc_id {
            found_slot = slot;
            break;
        }
        if existing == 0 && free_slot == (MAX_FAULT_SLOTS as u32) {
            free_slot = slot;
        }
        slot += 1;
    }

    let target = if found_slot < (MAX_FAULT_SLOTS as u32) {
        found_slot
    } else {
        free_slot
    };
    if target >= (MAX_FAULT_SLOTS as u32) {
        return;
    }

    wr16(DSPR_DFC_SLOT_IDS + target * 2, dfc_id as u16);
    wr8(DSPR_SLOT_FLAGS_LO + target, 0x08); // visible flag
    wr8(DSPR_SLOT_FLAGS_HI + target, 0x00);

    // Rebuild selected slots list & count
    let mut count: u32 = 0;
    let mut s: u32 = 0;
    while s < (MAX_FAULT_SLOTS as u32) {
        let id = rd16(DSPR_DFC_SLOT_IDS + s * 2);
        let fl = rd8(DSPR_SLOT_FLAGS_LO + s);
        if id != 0 && (fl & 0x08) != 0 {
            wr8(DSPR_SELECTED_SLOTS + count, s as u8);
            count += 1;
        }
        s += 1;
    }
    wr8(DSPR_SELECTED_COUNT, count as u8);
    crate::uds_services::capture_freeze_frame(dfc_to_dtc24(dfc_id as u16));
}

/// Direct Rust/C entrypoint to report a Bosch DFC fault into DSPR DSM/DFES memory.
#[no_mangle]
pub extern "C" fn rust_dsm_report(dfc_id: u32, fault_active: u32) {
    if fault_active != 0 {
        dsm_report_check_impl(dfc_id, 0x0F, 1, 0x0F);
    }
}
