//! Pure-Rust Bosch MEVD17.2.9 UDS 0x22 (`0x800EF328`) & UDS 0x19 (`0x800EFF02`) Handlers.
//!
//! Message descriptor struct (`msg_ptr`):
//!   +0x00: buf_ptr  (u32)
//!   +0x04: max_len  (u16)
//!   +0x06: req_len  (u16)
//!   +0x08: resp_len (u16)
//!   +0x0A: status   (u8) — 1 = positive response, 2 = negative response (buf[0] = NRC)

use crate::dsm::dfc_to_dtc24;
use crate::regs::*;

extern "C" {
    static RUST_DME_DID_COUNT: u32;
    /// Sorted ascending by 16-bit DID.
    /// Packed layout: `[31:16] = did`, `[15:5] = seg_offset`, `[4:0] = seg_count`.
    static RUST_DME_DID_ENTRIES: [u32; 547];
    /// Flat segment descriptor pairs: `[2*i] = ram_addr`, `[2*i + 1] = byte_len`.
    static RUST_DME_DID_SEGS: [u32; 1138];
}

/// Copy `byte_len` (1, 2, or 4) from little-endian RAM into big-endian UDS wire buffer.
fn copy_le_to_be(dst: u32, ram_addr: u32, byte_len: u32) -> u32 {
    if byte_len == 1 {
        wr8(dst, rd8(ram_addr));
        1
    } else if byte_len == 2 {
        let v = rd16(ram_addr);
        wr8(dst, ((v >> 8) & 0xFF) as u8);
        wr8(dst + 1, (v & 0xFF) as u8);
        2
    } else {
        let v = rd32(ram_addr);
        wr8(dst, ((v >> 24) & 0xFF) as u8);
        wr8(dst + 1, ((v >> 16) & 0xFF) as u8);
        wr8(dst + 2, ((v >> 8) & 0xFF) as u8);
        wr8(dst + 3, (v & 0xFF) as u8);
        4
    }
}

/// O(log N) binary search over the sorted `.rodata` DID table.
/// Returns `(seg_offset, seg_count)`, or `(0, 0)` if unknown.
#[inline(always)]
fn lookup_did_entry(did: u16) -> (u32, u32) {
    let mut lo: u32 = 0;
    let mut hi: u32 = unsafe { RUST_DME_DID_COUNT };
    while lo < hi {
        let mid = lo + ((hi - lo) >> 1);
        let entry = unsafe { *RUST_DME_DID_ENTRIES.as_ptr().add(mid as usize) };
        let entry_did = (entry >> 16) as u16;
        if entry_did == did {
            let seg_offset = (entry >> 5) & 0x7FF;
            let seg_count = entry & 0x1F;
            return (seg_offset, seg_count);
        } else if entry_did < did {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    (0, 0)
}

/// Real TriCore UDS `0x22` (`ReadDataByIdentifier`) handler (`0x800EF328`).
pub fn uds22_handler_impl(_cfg_ptr: u32, msg_ptr: u32) {
    let buf_ptr = rd32(msg_ptr);
    let max_len = rd16(msg_ptr + 4) as u32;
    let req_len = rd16(msg_ptr + 6) as u32;

    if req_len < 2 || (req_len & 1) != 0 || max_len < 3 {
        wr8(buf_ptr, 0x13); // NRC incorrectMessageLength
        wr16(msg_ptr + 8, 1);
        wr8(msg_ptr + 10, 2);
        return;
    }

    // Read requested 16-bit DID (big-endian in buf[0..2])
    let hi = rd8(buf_ptr) as u16;
    let lo = rd8(buf_ptr + 1) as u16;
    let did = (hi << 8) | lo;

    // Task 39: Runtime BMW N20/N26 Variant Coding DID 0xF1A0 (u32 BE)
    if did == 0xF1A0 {
        if max_len < 6 {
            wr8(buf_ptr, 0x14);
            wr16(msg_ptr + 8, 1);
            wr8(msg_ptr + 10, 2);
            return;
        }
        let vf = crate::variants::get_variant_flags();
        wr8(buf_ptr + 2, ((vf >> 24) & 0xFF) as u8);
        wr8(buf_ptr + 3, ((vf >> 16) & 0xFF) as u8);
        wr8(buf_ptr + 4, ((vf >> 8) & 0xFF) as u8);
        wr8(buf_ptr + 5, (vf & 0xFF) as u8);
        wr16(msg_ptr + 8, 6);
        wr8(msg_ptr + 10, 1);
        return;
    }

    let (seg_offset, seg_count) = lookup_did_entry(did);
    if seg_count == 0 {
        wr8(buf_ptr, 0x31); // NRC requestOutOfRange
        wr16(msg_ptr + 8, 1);
        wr8(msg_ptr + 10, 2);
        return;
    }

    let mut out_off: u32 = 2; // Keep DID echo at buf[0..2]
    let mut i: u32 = 0;
    while i < seg_count {
        let base_idx = ((seg_offset + i) * 2) as usize;
        let ram_addr = unsafe { *RUST_DME_DID_SEGS.as_ptr().add(base_idx) };
        let byte_len = unsafe { *RUST_DME_DID_SEGS.as_ptr().add(base_idx + 1) };
        if out_off + byte_len > max_len {
            wr8(buf_ptr, 0x14); // NRC responseTooLong
            wr16(msg_ptr + 8, 1);
            wr8(msg_ptr + 10, 2);
            return;
        }
        out_off += copy_le_to_be(buf_ptr + out_off, ram_addr, byte_len);
        i += 1;
    }

    wr16(msg_ptr + 8, out_off as u16);
    wr8(msg_ptr + 10, 1);
}

/// Real TriCore UDS `0x19 02 <mask>` (`reportDTCByStatusMask`) handler (`0x800EFF02`).
pub fn uds19_handler_impl(cfg_ptr: u32, msg_ptr: u32) {
    let buf_ptr = rd32(msg_ptr);
    let max_len = rd16(msg_ptr + 4) as u32;
    let req_len = rd16(msg_ptr + 6) as u32;

    if req_len < 2 || max_len < 2 {
        wr8(buf_ptr, 0x13);
        wr16(msg_ptr + 8, 1);
        wr8(msg_ptr + 10, 2);
        return;
    }

    let subfn = rd8(buf_ptr);
    let mask = rd8(buf_ptr + 1);
    if subfn != 0x02 {
        wr8(buf_ptr, 0x12); // subFunctionNotSupported
        wr16(msg_ptr + 8, 1);
        wr8(msg_ptr + 10, 2);
        return;
    }

    let avail_mask = if cfg_ptr != 0 { rd8(cfg_ptr + 0x14) } else { 0xFF };
    wr8(buf_ptr, 0x02);
    wr8(buf_ptr + 1, avail_mask);

    let mut out_off: u32 = 2;
    let sel_count = rd8(DSPR_SELECTED_COUNT) as u32;
    let mut i: u32 = 0;
    while i < sel_count && i < (MAX_FAULT_SLOTS as u32) {
        let slot = rd8(DSPR_SELECTED_SLOTS + i) as u32;
        if slot < (MAX_FAULT_SLOTS as u32) {
            let dfc_id = rd16(DSPR_DFC_SLOT_IDS + slot * 2);
            if dfc_id != 0 && (dfc_id as u32) < 1327 {
                let raw_st = rd8(DSPR_DFC_STATUS + (dfc_id as u32));
                let dtc_st = if raw_st != 0 { raw_st } else { 0x2B };
                if (dtc_st & mask) != 0 && (out_off + 4) <= max_len {
                    let dtc24 = dfc_to_dtc24(dfc_id);
                    wr8(buf_ptr + out_off, ((dtc24 >> 16) & 0xFF) as u8);
                    wr8(buf_ptr + out_off + 1, ((dtc24 >> 8) & 0xFF) as u8);
                    wr8(buf_ptr + out_off + 2, (dtc24 & 0xFF) as u8);
                    wr8(buf_ptr + out_off + 3, dtc_st);
                    out_off += 4;
                }
            }
        }
        i += 1;
    }

    wr16(msg_ptr + 8, out_off as u16);
    wr8(msg_ptr + 10, 1);
}

/// Direct DFES fault-memory readout (`59 02 FF <dtc24><status>...`) into `buf_ptr`.
/// Returns total byte length written (`3` when 0 DTCs are active).
#[no_mangle]
pub extern "C" fn rust_dfes_read(buf_ptr: u32, max_len: u32) -> u32 {
    if max_len < 3 {
        return 0;
    }
    wr8(buf_ptr, 0x59);
    wr8(buf_ptr + 1, 0x02);
    wr8(buf_ptr + 2, 0xFF);

    let mut out_off: u32 = 3;
    let sel_count = rd8(DSPR_SELECTED_COUNT) as u32;
    let mut i: u32 = 0;
    while i < sel_count && i < (MAX_FAULT_SLOTS as u32) {
        let slot = rd8(DSPR_SELECTED_SLOTS + i) as u32;
        if slot < (MAX_FAULT_SLOTS as u32) {
            let dfc_id = rd16(DSPR_DFC_SLOT_IDS + slot * 2);
            if dfc_id != 0 && (dfc_id as u32) < 1327 && (out_off + 4) <= max_len {
                let raw_st = rd8(DSPR_DFC_STATUS + (dfc_id as u32));
                let dtc_st = if raw_st != 0 { raw_st } else { 0x2B };
                let dtc24 = dfc_to_dtc24(dfc_id);
                wr8(buf_ptr + out_off, ((dtc24 >> 16) & 0xFF) as u8);
                wr8(buf_ptr + out_off + 1, ((dtc24 >> 8) & 0xFF) as u8);
                wr8(buf_ptr + out_off + 2, (dtc24 & 0xFF) as u8);
                wr8(buf_ptr + out_off + 3, dtc_st);
                out_off += 4;
            }
        }
        i += 1;
    }
    out_off
}

/// Lightweight UDS service dispatcher (`0x14` ClearDTC, `0x19 02` ReadDTC, `0x22` ReadDID).
/// Returns response length written to `resp_ptr`.
#[no_mangle]
pub extern "C" fn rust_uds_dispatch(
    req_ptr: u32,
    req_len: u32,
    resp_ptr: u32,
    max_len: u32,
) -> u32 {
    if req_len == 0 || max_len < 3 {
        return 0;
    }
    let sid = rd8(req_ptr);
    if sid == 0x14 {
        // ClearDiagnosticInformation (14 FF FF FF)
        if req_len >= 4
            && rd8(req_ptr + 1) == 0xFF
            && rd8(req_ptr + 2) == 0xFF
            && rd8(req_ptr + 3) == 0xFF
        {
            crate::dsm::dsm_init();
            wr8(resp_ptr, 0x54);
            return 1;
        }
        wr8(resp_ptr, 0x7F);
        wr8(resp_ptr + 1, 0x14);
        wr8(resp_ptr + 2, 0x31);
        return 3;
    }
    if sid == 0x19 {
        if req_len >= 2 {
            let subfn = rd8(req_ptr + 1);
            if subfn == 0x02 && req_len >= 3 {
                let mask = rd8(req_ptr + 2);
                wr8(resp_ptr, 0x59);
                wr8(resp_ptr + 1, 0x02);
                wr8(resp_ptr + 2, 0xFF);
                let mut out_off: u32 = 3;
                let sel_count = rd8(DSPR_SELECTED_COUNT) as u32;
                let mut i: u32 = 0;
                while i < sel_count && i < (MAX_FAULT_SLOTS as u32) {
                    let slot = rd8(DSPR_SELECTED_SLOTS + i) as u32;
                    if slot < (MAX_FAULT_SLOTS as u32) {
                        let dfc_id = rd16(DSPR_DFC_SLOT_IDS + slot * 2);
                        if dfc_id != 0 && (dfc_id as u32) < 1327 {
                            let raw_st = rd8(DSPR_DFC_STATUS + (dfc_id as u32));
                            let dtc_st = if raw_st != 0 { raw_st } else { 0x2B };
                            if (dtc_st & mask) != 0 && (out_off + 4) <= max_len {
                                let dtc24 = dfc_to_dtc24(dfc_id);
                                wr8(resp_ptr + out_off, ((dtc24 >> 16) & 0xFF) as u8);
                                wr8(resp_ptr + out_off + 1, ((dtc24 >> 8) & 0xFF) as u8);
                                wr8(resp_ptr + out_off + 2, (dtc24 & 0xFF) as u8);
                                wr8(resp_ptr + out_off + 3, dtc_st);
                                out_off += 4;
                            }
                        }
                    }
                    i += 1;
                }
                return out_off;
            }
            if subfn == 0x04 {
                return crate::uds_services::handle_uds19_04(req_ptr, req_len, resp_ptr, max_len);
            }
            if subfn == 0x06 {
                return crate::uds_services::handle_uds19_06(req_ptr, req_len, resp_ptr, max_len);
            }
        }
        wr8(resp_ptr, 0x7F);
        wr8(resp_ptr + 1, 0x19);
        wr8(resp_ptr + 2, 0x12);
        return 3;
    }
    if sid == 0x22 {
        if req_len >= 3 {
            let did = ((rd8(req_ptr + 1) as u16) << 8) | (rd8(req_ptr + 2) as u16);
            // Task 39: Runtime BMW N20/N26 Variant Coding DID 0xF1A0 (u32 BE)
            if did == 0xF1A0 {
                if max_len < 7 {
                    wr8(resp_ptr, 0x7F);
                    wr8(resp_ptr + 1, 0x22);
                    wr8(resp_ptr + 2, 0x14);
                    return 3;
                }
                let vf = crate::variants::get_variant_flags();
                wr8(resp_ptr, 0x62);
                wr8(resp_ptr + 1, 0xF1);
                wr8(resp_ptr + 2, 0xA0);
                wr8(resp_ptr + 3, ((vf >> 24) & 0xFF) as u8);
                wr8(resp_ptr + 4, ((vf >> 16) & 0xFF) as u8);
                wr8(resp_ptr + 5, ((vf >> 8) & 0xFF) as u8);
                wr8(resp_ptr + 6, (vf & 0xFF) as u8);
                return 7;
            }
            let (seg_offset, seg_count) = lookup_did_entry(did);
            if seg_count != 0 {
                wr8(resp_ptr, 0x62);
                wr8(resp_ptr + 1, (did >> 8) as u8);
                wr8(resp_ptr + 2, (did & 0xFF) as u8);
                let mut out_off: u32 = 3;
                let mut i: u32 = 0;
                while i < seg_count {
                    let base_idx = ((seg_offset + i) * 2) as usize;
                    let ram_addr = unsafe { *RUST_DME_DID_SEGS.as_ptr().add(base_idx) };
                    let byte_len = unsafe { *RUST_DME_DID_SEGS.as_ptr().add(base_idx + 1) };
                    if out_off + byte_len > max_len {
                        wr8(resp_ptr, 0x7F);
                        wr8(resp_ptr + 1, 0x22);
                        wr8(resp_ptr + 2, 0x14);
                        return 3;
                    }
                    out_off += copy_le_to_be(resp_ptr + out_off, ram_addr, byte_len);
                    i += 1;
                }
                return out_off;
            }
        }
        wr8(resp_ptr, 0x7F);
        wr8(resp_ptr + 1, 0x22);
        wr8(resp_ptr + 2, 0x31);
        return 3;
    }
    if sid == 0x2E {
        // WriteDataByIdentifier: Task 39 Runtime Variant Coding (0x2E F1 A0 <4-byte flags BE>)
        if req_len < 3 {
            wr8(resp_ptr, 0x7F);
            wr8(resp_ptr + 1, 0x2E);
            wr8(resp_ptr + 2, 0x13);
            return 3;
        }
        let did = ((rd8(req_ptr + 1) as u16) << 8) | (rd8(req_ptr + 2) as u16);
        if did == 0xF1A0 {
            if req_len < 7 {
                wr8(resp_ptr, 0x7F);
                wr8(resp_ptr + 1, 0x2E);
                wr8(resp_ptr + 2, 0x13);
                return 3;
            }
            let b0 = rd8(req_ptr + 3) as u32;
            let b1 = rd8(req_ptr + 4) as u32;
            let b2 = rd8(req_ptr + 5) as u32;
            let b3 = rd8(req_ptr + 6) as u32;
            let flags = (b0 << 24) | (b1 << 16) | (b2 << 8) | b3;
            let _ = crate::variants::rust_variant_set(flags);
            wr8(resp_ptr, 0x6E);
            wr8(resp_ptr + 1, 0xF1);
            wr8(resp_ptr + 2, 0xA0);
            return 3;
        }
        wr8(resp_ptr, 0x7F);
        wr8(resp_ptr + 1, 0x2E);
        wr8(resp_ptr + 2, 0x31);
        return 3;
    }
    if sid == 0x2F {
        return crate::uds_services::handle_uds2f(req_ptr, req_len, resp_ptr, max_len);
    }
    if sid == 0x31 {
        return crate::uds_services::handle_uds31(req_ptr, req_len, resp_ptr, max_len);
    }
    if sid == 0x27 {
        return crate::uds_services::handle_uds27(req_ptr, req_len, resp_ptr, max_len);
    }
    if sid == 0x01 {
        return crate::uds_services::handle_obd01(req_ptr, req_len, resp_ptr, max_len);
    }
    if sid == 0x02 {
        return crate::uds_services::handle_obd02(req_ptr, req_len, resp_ptr, max_len);
    }
    if sid == 0x06 {
        return crate::uds_services::handle_obd06(req_ptr, req_len, resp_ptr, max_len);
    }
    if sid == 0x09 {
        return crate::uds_services::handle_obd09(req_ptr, req_len, resp_ptr, max_len);
    }
    wr8(resp_ptr, 0x7F);
    wr8(resp_ptr + 1, sid);
    wr8(resp_ptr + 2, 0x11);
    3
}
