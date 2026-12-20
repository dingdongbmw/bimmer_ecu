//! Phase 2B: TC1797 FlexRay ERAY (`0xF001_0000`) Silicon Driver for BMW F30 328i.
//!
//! Writes the exact F30 MEVD17.2.9 FlexRay ERAY silicon configuration captured in Phase 2A
//! (`task_28_artifacts/f30_chassis_bus_map.json`): 80 MHz ERAY PLL (`SCU_PLLERAYCON0`),
//! 10 Mbps Channel A, 5.000 ms cycle (`GTUC01 = 0x0003_0D40`), 62 Message Buffers (`MRC`),
//! and Slot `103.0.4` (`MB[29]`) EWS4 TX Input Buffer helper.

use crate::regs::*;
use crate::scu::{wdt_lock_endinit, wdt_unlock_endinit};

// SCU ERAY PLL Control Register (Endinit-protected, 80 MHz sample clock)
pub const ADDR_SCU_PLLERAYCON0: u32 = 0xF000_0520;

// TC1797 ERAY Base & Register Addresses (0xF001_0000)
pub const ADDR_ERAY_BASE: u32 = 0xF001_0000;
pub const ADDR_ERAY_CLC: u32 = ADDR_ERAY_BASE + 0x000;
pub const ADDR_ERAY_EIR: u32 = ADDR_ERAY_BASE + 0x020;
pub const ADDR_ERAY_SIR: u32 = ADDR_ERAY_BASE + 0x024;
pub const ADDR_ERAY_SILS: u32 = ADDR_ERAY_BASE + 0x02C;
pub const ADDR_ERAY_SIES: u32 = ADDR_ERAY_BASE + 0x038;
pub const ADDR_ERAY_SIER: u32 = ADDR_ERAY_BASE + 0x03C;
pub const ADDR_ERAY_ILE: u32 = ADDR_ERAY_BASE + 0x040;
pub const ADDR_ERAY_SUCC1: u32 = ADDR_ERAY_BASE + 0x080;
pub const ADDR_ERAY_SUCC2: u32 = ADDR_ERAY_BASE + 0x084;
pub const ADDR_ERAY_SUCC3: u32 = ADDR_ERAY_BASE + 0x088;
pub const ADDR_ERAY_PRTC1: u32 = ADDR_ERAY_BASE + 0x090;
pub const ADDR_ERAY_PRTC2: u32 = ADDR_ERAY_BASE + 0x094;
pub const ADDR_ERAY_MHDC: u32 = ADDR_ERAY_BASE + 0x098;
pub const ADDR_ERAY_GTUC01: u32 = ADDR_ERAY_BASE + 0x0A0;
pub const ADDR_ERAY_GTUC02: u32 = ADDR_ERAY_BASE + 0x0A4;
pub const ADDR_ERAY_GTUC03: u32 = ADDR_ERAY_BASE + 0x0A8;
pub const ADDR_ERAY_GTUC04: u32 = ADDR_ERAY_BASE + 0x0AC;
pub const ADDR_ERAY_GTUC05: u32 = ADDR_ERAY_BASE + 0x0B0;
pub const ADDR_ERAY_GTUC06: u32 = ADDR_ERAY_BASE + 0x0B4;
pub const ADDR_ERAY_GTUC07: u32 = ADDR_ERAY_BASE + 0x0B8;
pub const ADDR_ERAY_GTUC08: u32 = ADDR_ERAY_BASE + 0x0BC;
pub const ADDR_ERAY_GTUC09: u32 = ADDR_ERAY_BASE + 0x0C0;
pub const ADDR_ERAY_GTUC10: u32 = ADDR_ERAY_BASE + 0x0C4;
pub const ADDR_ERAY_GTUC11: u32 = ADDR_ERAY_BASE + 0x0C8;
pub const ADDR_ERAY_ACS: u32 = ADDR_ERAY_BASE + 0x128;
pub const ADDR_ERAY_MRC: u32 = ADDR_ERAY_BASE + 0x300;
pub const ADDR_ERAY_TINT0SRC: u32 = ADDR_ERAY_BASE + 0x3EC;

// ERAY Input Buffer (IBF) Data & Command Registers
pub const ADDR_ERAY_WRDS1: u32 = ADDR_ERAY_BASE + 0x400; // 0xF001_0400
pub const ADDR_ERAY_WRDS2: u32 = ADDR_ERAY_BASE + 0x404; // 0xF001_0404
pub const ADDR_ERAY_WRHS1: u32 = ADDR_ERAY_BASE + 0x500; // 0xF001_0500
pub const ADDR_ERAY_WRHS2: u32 = ADDR_ERAY_BASE + 0x504; // 0xF001_0504
pub const ADDR_ERAY_WRHS3: u32 = ADDR_ERAY_BASE + 0x508; // 0xF001_0508
pub const ADDR_ERAY_IBCM: u32 = ADDR_ERAY_BASE + 0x510;  // 0xF001_0510
pub const ADDR_ERAY_IBCR: u32 = ADDR_ERAY_BASE + 0x514;  // 0xF001_0514

/// EWS4 TX Message Buffer index (`MB[29]` = Slot `103.0.4`, Channel A).
pub const ERAY_MB_EWS4_TX: u32 = 29;
/// EWS4 RX Message Buffer index (`MB[49]` = Slot `103.1.4`, Channel A).
pub const ERAY_MB_EWS4_RX: u32 = 49;

/// Initialize TC1797 FlexRay ERAY PLL and protocol registers using the exact
/// BMW F30 328i MEVD17.2.9 configuration captured in Phase 2A.
pub fn flexray_silicon_init() {
    // 1. Configure 80 MHz ERAY PLL & module clock (Endinit-protected)
    wdt_unlock_endinit();
    wr32(ADDR_SCU_PLLERAYCON0, 0x0080_BA05);
    wr32(ADDR_ERAY_CLC, 0x0000_0200);
    wdt_lock_endinit();

    // 2. Clear and configure ERAY interrupt & timer service request routing
    wr32(ADDR_ERAY_EIR, 0xFFFF_FFFF);
    wr32(ADDR_ERAY_SIR, 0xFFFF_FFFF);
    wr32(ADDR_ERAY_SILS, 0x0000_0000);
    wr32(ADDR_ERAY_SIER, 0xFFFF_FFFF);
    wr32(ADDR_ERAY_SIES, 0x0000_0004);
    wr32(ADDR_ERAY_ILE, 0x0000_0001);
    wr32(ADDR_ERAY_TINT0SRC, 0x0000_0003);

    // 3. Protocol timing, Channel A, 10 Mbps, 5.000 ms cycle (exact Phase 2A values)
    wr32(ADDR_ERAY_SUCC1, 0x0780_4301);
    wr32(ADDR_ERAY_SUCC2, 0x0106_1B72);
    wr32(ADDR_ERAY_SUCC3, 0x0000_0022);
    wr32(ADDR_ERAY_PRTC1, 0x852D_04F9);
    wr32(ADDR_ERAY_PRTC2, 0x3CB4_323B);
    wr32(ADDR_ERAY_MHDC, 0x0119_0008);

    // 4. Global Time Unit Configuration GTUC01..11 (200,000 uT = 5.000 ms, 91 static slots)
    wr32(ADDR_ERAY_GTUC01, 0x0003_0D40);
    wr32(ADDR_ERAY_GTUC02, 0x000F_0E34);
    wr32(ADDR_ERAY_GTUC03, 0x0003_0606);
    wr32(ADDR_ERAY_GTUC04, 0x0E2F_0E2C);
    wr32(ADDR_ERAY_GTUC05, 0x3002_0101);
    wr32(ADDR_ERAY_GTUC06, 0x0079_00D4);
    wr32(ADDR_ERAY_GTUC07, 0x005B_0018);
    wr32(ADDR_ERAY_GTUC08, 0x0121_0005);
    wr32(ADDR_ERAY_GTUC09, 0x0001_0202);
    wr32(ADDR_ERAY_GTUC10, 0x0079_007E);
    wr32(ADDR_ERAY_GTUC11, 0x0000_0000);
    wr32(ADDR_ERAY_ACS, 0x0000_0000);

    // 5. Message RAM Configuration: 62 Message Buffers (LCB=61, FDB=0, FFB=255)
    wr32(ADDR_ERAY_MRC, 0x003D_FF00);

    // 6. Program EWS4 TX MB[29] (103.0.4) & RX MB[49] (103.1.4) headers
    wr32(ADDR_ERAY_WRHS1, 0x1504_0067);
    wr32(ADDR_ERAY_WRHS2, 0x0004_01E6);
    wr32(ADDR_ERAY_WRHS3, 0x0000_0161);
    wr32(ADDR_ERAY_IBCM, 0x0000_0001);
    wr32(ADDR_ERAY_IBCR, ERAY_MB_EWS4_TX);

    wr32(ADDR_ERAY_WRHS1, 0x0105_0067);
    wr32(ADDR_ERAY_WRHS2, 0x0004_0000);
    wr32(ADDR_ERAY_WRHS3, 0x0000_01E3);
    wr32(ADDR_ERAY_IBCM, 0x0000_0001);
    wr32(ADDR_ERAY_IBCR, ERAY_MB_EWS4_RX);
}

/// Transmit 8-byte EWS4 response into FlexRay ERAY Input Buffer targeting
/// `MB[29]` (Slot `103.0.4`, Channel A).
pub fn flexray_tx_slot103(resp_lo: u32, resp_hi: u32) {
    wr32(ADDR_ERAY_WRDS1, resp_lo);
    wr32(ADDR_ERAY_WRDS2, resp_hi);
    // IBCM: LDSH (bit 1) | STXRH (bit 2) = load data section + request TX
    wr32(ADDR_ERAY_IBCM, 0x0000_0006);
    wr32(ADDR_ERAY_IBCR, ERAY_MB_EWS4_TX);
}
