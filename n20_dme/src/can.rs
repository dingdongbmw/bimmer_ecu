//! TC1797 MultiCAN Silicon Initialization Driver (PT-CAN, PT-CAN2, XCP).
//!
//! Exact clock divider and bit-timing (`NBTR`) registers extracted from
//! BMW F30 328i N20B20O0 Bosch MEVD17.2.9 (`mevd1729_hardware_map.json`).

use crate::regs::*;
use crate::scu::{wdt_lock_endinit, wdt_unlock_endinit};

// MultiCAN Base & Global Register Addresses (0xF000_4000)
pub const ADDR_CAN_BASE: u32 = 0xF000_4000;
pub const ADDR_CAN_CLC: u32 = ADDR_CAN_BASE + 0x00;      // 0xF000_4000
pub const ADDR_CAN_FDR: u32 = ADDR_CAN_BASE + 0x0C;      // 0xF000_400C
pub const ADDR_CAN_MCR: u32 = ADDR_CAN_BASE + 0xD0;      // 0xF000_40D0
pub const ADDR_CAN_MITR: u32 = ADDR_CAN_BASE + 0xD4;     // 0xF000_40D4
pub const ADDR_CAN_SRC5: u32 = ADDR_CAN_BASE + 0xE8;     // 0xF000_40E8
pub const ADDR_CAN_SRC2: u32 = ADDR_CAN_BASE + 0xF4;     // 0xF000_40F4
pub const ADDR_CAN_SRC1: u32 = ADDR_CAN_BASE + 0xF8;     // 0xF000_40F8

// MultiCAN Node Control & Bit Timing Registers
// Node 0: PT-CAN (500 kbps), Node 1: PT-CAN2 (500 kbps), Node 2: XCP (1 Mbps)
pub const ADDR_CAN_NCR0: u32 = ADDR_CAN_BASE + 0x200;    // 0xF000_4200
pub const ADDR_CAN_NBTR0: u32 = ADDR_CAN_BASE + 0x20C;   // 0xF000_420C
pub const ADDR_CAN_NCR1: u32 = ADDR_CAN_BASE + 0x300;    // 0xF000_4300
pub const ADDR_CAN_NBTR1: u32 = ADDR_CAN_BASE + 0x30C;   // 0xF000_430C
pub const ADDR_CAN_NCR2: u32 = ADDR_CAN_BASE + 0x400;    // 0xF000_4400
pub const ADDR_CAN_NBTR2: u32 = ADDR_CAN_BASE + 0x40C;   // 0xF000_440C

/// `NCR` bitmask: `CCE` (bit 6) | `INIT` (bit 0) to unlock `NBTR` configuration.
const CAN_NCR_INIT_CCE: u32 = 0x0000_0041;
const CAN_NCR_INIT_ONLY: u32 = 0x0000_0001;
const CAN_NCR_BUS_ACTIVE: u32 = 0x0000_0000;

/// Exact MEVD17.2.9 bit-timing values at 40 MHz f_CAN (`CAN_FDR = 0x81C7`, 80% sample point).
const CAN_NBTR_500KBPS: u32 = 0x0000_1607; // BRP=7, TSEG1=6, TSEG2=1, SJW=0 (10 TQ)
const CAN_NBTR_1MBPS: u32 = 0x0000_1603;   // BRP=3, TSEG1=6, TSEG2=1, SJW=0 (10 TQ)

/// Initialize TC1797 MultiCAN clock (40 MHz), configure Nodes 0/1/2 bit timing,
/// and clear `INIT` on Nodes 0 (PT-CAN) and 1 (PT-CAN2) to go bus-active.
pub fn can_silicon_init() {
    wdt_unlock_endinit();
    wr32(ADDR_CAN_CLC, 0x0000_0000);
    wr32(ADDR_CAN_FDR, 0x0000_81C7);
    wdt_lock_endinit();

    // Global MultiCAN control & service request nodes from MEVD17.2.9 capture
    wr32(ADDR_CAN_MCR, 0x0000_0004);
    wr32(ADDR_CAN_MITR, 0x0000_141C);
    wr32(ADDR_CAN_SRC5, 0x0000_0020);
    wr32(ADDR_CAN_SRC2, 0x0000_001F);
    wr32(ADDR_CAN_SRC1, 0x0000_001E);

    // Node 0 (PT-CAN, 500 kbps) -> bus-active
    wr32(ADDR_CAN_NCR0, CAN_NCR_INIT_CCE);
    wr32(ADDR_CAN_NBTR0, CAN_NBTR_500KBPS);
    wr32(ADDR_CAN_NCR0, CAN_NCR_BUS_ACTIVE);

    // Node 1 (PT-CAN2, 500 kbps) -> bus-active
    wr32(ADDR_CAN_NCR1, CAN_NCR_INIT_CCE);
    wr32(ADDR_CAN_NBTR1, CAN_NBTR_500KBPS);
    wr32(ADDR_CAN_NCR1, CAN_NCR_BUS_ACTIVE);

    // Node 2 (XCP calibration bus, 1 Mbps) -> configured, INIT retained until XCP active
    wr32(ADDR_CAN_NCR2, CAN_NCR_INIT_CCE);
    wr32(ADDR_CAN_NBTR2, CAN_NBTR_1MBPS);
    wr32(ADDR_CAN_NCR2, CAN_NCR_INIT_ONLY);
}
