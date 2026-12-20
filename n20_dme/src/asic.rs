//! Bosch ASIC Hardware Drivers:
//! - SSC0 (`0xF010_0100`): Bosch CY320 / R2S2 Power Supply & External Watchdog ASIC
//! - SSC1 (`0xF010_0200`): Bosch CJ125 Wideband Lambda (LSU 4.9) ASIC
//! - MSC0 (`0xF000_0800`): Bosch HDEV5 65 V Direct-Injection Power-Stage ASIC
//!
//! All register addresses, baud/clock dividers, and SPI/MSC command sequences are
//! extracted directly from `mevd1729_hardware_map.json` (Phase 1A).

use crate::regs::*;
use crate::scu::{wdt_lock_endinit, wdt_unlock_endinit};

// ---------------------------------------------------------------------------
// SSC0 & SSC1 Register Offsets
// ---------------------------------------------------------------------------
pub const ADDR_SSC0_BASE: u32 = 0xF010_0100;
pub const ADDR_SSC1_BASE: u32 = 0xF010_0200;

const SSC_OFF_CLC: u32 = 0x00;
const SSC_OFF_PISEL: u32 = 0x04;
const SSC_OFF_FDR: u32 = 0x0C;
const SSC_OFF_CON: u32 = 0x10;
const SSC_OFF_BR: u32 = 0x14;
const SSC_OFF_SSOC: u32 = 0x18;
const SSC_OFF_SSOTC: u32 = 0x1C;
const SSC_OFF_TB: u32 = 0x20;
const SSC_OFF_RB: u32 = 0x24;
const SSC_OFF_TSRC: u32 = 0xF4;
const SSC_OFF_RSRC: u32 = 0xF8;
const SSC_OFF_ESRC: u32 = 0xFC;

/// `SSCx_CON.BSY` (bit 12): 1 while SPI shift register is busy.
const SSC_CON_BSY_MASK: u32 = 0x0000_1000;

// ---------------------------------------------------------------------------
// MSC0 Register Addresses (0xF000_0800)
// ---------------------------------------------------------------------------
pub const ADDR_MSC0_BASE: u32 = 0xF000_0800;
pub const ADDR_MSC0_CLC: u32 = ADDR_MSC0_BASE + 0x00;
pub const ADDR_MSC0_FDR: u32 = ADDR_MSC0_BASE + 0x0C;
pub const ADDR_MSC0_USR: u32 = ADDR_MSC0_BASE + 0x10;
pub const ADDR_MSC0_DSC: u32 = ADDR_MSC0_BASE + 0x14;
pub const ADDR_MSC0_DSS: u32 = ADDR_MSC0_BASE + 0x18;
pub const ADDR_MSC0_DD: u32 = ADDR_MSC0_BASE + 0x1C;
pub const ADDR_MSC0_DSDSL: u32 = ADDR_MSC0_BASE + 0x24;
pub const ADDR_MSC0_DSDSH: u32 = ADDR_MSC0_BASE + 0x28;
pub const ADDR_MSC0_ICR: u32 = ADDR_MSC0_BASE + 0x40;
pub const ADDR_MSC0_OCR: u32 = ADDR_MSC0_BASE + 0x4C;

/// `MSC0_DSS.DFA` (bit 16): 1 while downstream data frame is active.
const MSC_DSS_DFA_MASK: u32 = 0x0001_0000;

/// Exact 24-word CY320 / R2S2 `cstart` SPI init sequence (`SSC0_TB`).
static CY320_INIT_SEQ: [u16; 24] = [
    0xC000, 0xC200, 0xE400, 0xCE00,
    0xC800, 0xCA00, 0xF600, 0xE400,
    0xFC00, 0xE400, 0xFC00, 0xDC55,
    0xD010, 0xD215, 0xF490, 0xE220,
    0xDEAA, 0xC800, 0xCA00, 0xF600,
    0xE400, 0xFC00, 0xE400, 0xFC00,
];

/// Exact 14-word CJ125 wideband lambda ASIC SPI init sequence (`SSC1_TB`).
static CJ125_INIT_SEQ: [u16; 14] = [
    0x7800, 0x9A08, 0xAAF7, 0x8200,
    0x9A00, 0xAAFF, 0x8200, 0x7800,
    0x5689, 0x5A00, 0x6C00, 0x7E00,
    0x8200, 0x8200,
];

/// Bounded non-blocking 16-bit SPI transfer on `SSC0` or `SSC1`.
#[inline(always)]
pub fn ssc_xfer16(base: u32, word: u16) -> u16 {
    let mut tries: u32 = 0;
    while tries < 32 {
        if (rd32(base + SSC_OFF_CON) & SSC_CON_BSY_MASK) == 0 {
            break;
        }
        tries += 1;
    }
    wr32(base + SSC_OFF_TB, word as u32);
    tries = 0;
    while tries < 32 {
        if (rd32(base + SSC_OFF_CON) & SSC_CON_BSY_MASK) == 0 {
            break;
        }
        tries += 1;
    }
    (rd32(base + SSC_OFF_RB) & 0xFFFF) as u16
}

/// Initialize `SSC0` (`0xF010_0100`) and run the Bosch CY320/R2S2 power & watchdog ASIC
/// initialization sequence.
pub fn ssc0_cy320_init() {
    wdt_unlock_endinit();
    wr32(ADDR_SSC0_BASE + SSC_OFF_CLC, 0x0000_0000);
    wr32(ADDR_SSC0_BASE + SSC_OFF_FDR, 0x0000_80E4);
    wdt_lock_endinit();

    wr32(ADDR_SSC0_BASE + SSC_OFF_PISEL, 0x0000_0000);
    wr32(ADDR_SSC0_BASE + SSC_OFF_BR, 0x0000_0009);
    wr32(ADDR_SSC0_BASE + SSC_OFF_SSOC, 0x0000_4000);
    wr32(ADDR_SSC0_BASE + SSC_OFF_SSOTC, 0x0000_0011);
    wr32(ADDR_SSC0_BASE + SSC_OFF_CON, 0x0000_C01F);
    wr32(ADDR_SSC0_BASE + SSC_OFF_TSRC, 0x0000_4000);
    wr32(ADDR_SSC0_BASE + SSC_OFF_RSRC, 0x0000_4000);
    wr32(ADDR_SSC0_BASE + SSC_OFF_ESRC, 0x0000_0025);

    let mut i: usize = 0;
    while i < CY320_INIT_SEQ.len() {
        let _ = ssc_xfer16(ADDR_SSC0_BASE, CY320_INIT_SEQ[i]);
        i += 1;
    }
}

/// Periodic CY320/R2S2 external SPI watchdog keepalive (`0xDC55` trigger / `0xC000` status).
pub fn ssc0_cy320_service_watchdog(step_counter: u32) -> u16 {
    let cmd: u16 = if (step_counter & 1) == 0 {
        0xDC55
    } else {
        0xC000
    };
    ssc_xfer16(ADDR_SSC0_BASE, cmd)
}

/// Initialize `SSC1` (`0xF010_0200`) and run the Bosch CJ125 wideband lambda ASIC
/// 14-word initialization sequence.
pub fn ssc1_cj125_init() {
    wdt_unlock_endinit();
    wr32(ADDR_SSC1_BASE + SSC_OFF_CLC, 0x0000_0000);
    wr32(ADDR_SSC1_BASE + SSC_OFF_FDR, 0x0000_80E4);
    wdt_lock_endinit();

    wr32(ADDR_SSC1_BASE + SSC_OFF_PISEL, 0x0000_0000);
    wr32(ADDR_SSC1_BASE + SSC_OFF_BR, 0x0000_0009);
    wr32(ADDR_SSC1_BASE + SSC_OFF_SSOC, 0x0000_0200);
    wr32(ADDR_SSC1_BASE + SSC_OFF_SSOTC, 0x0000_0011);
    wr32(ADDR_SSC1_BASE + SSC_OFF_CON, 0x0000_C01F);
    wr32(ADDR_SSC1_BASE + SSC_OFF_TSRC, 0x0000_4000);
    wr32(ADDR_SSC1_BASE + SSC_OFF_RSRC, 0x0000_4000);
    wr32(ADDR_SSC1_BASE + SSC_OFF_ESRC, 0x0000_0026);

    let mut i: usize = 0;
    while i < CJ125_INIT_SEQ.len() {
        let _ = ssc_xfer16(ADDR_SSC1_BASE, CJ125_INIT_SEQ[i]);
        i += 1;
    }
}

/// Transmit one 32-bit downstream frame to the HDEV5 65 V DI injector power-stage ASIC via `MSC0`.
pub fn msc0_hdev5_send(cmd: u32) {
    let mut tries: u32 = 0;
    while tries < 32 {
        if (rd32(ADDR_MSC0_DSS) & MSC_DSS_DFA_MASK) == 0 {
            break;
        }
        tries += 1;
    }
    wr32(ADDR_MSC0_DD, cmd);
}

/// Initialize `MSC0` (`0xF000_0800`, 30 MHz) and send the HDEV5 65 V DI injector
/// power-stage enable frame (`0xD820_0000`).
pub fn msc0_hdev5_init() {
    wdt_unlock_endinit();
    wr32(ADDR_MSC0_CLC, 0x0000_0000);
    wr32(ADDR_MSC0_FDR, 0x0000_43FD);
    wdt_lock_endinit();

    wr32(ADDR_MSC0_USR, 0x0000_000A);
    wr32(ADDR_MSC0_DSC, 0x0210_5001);
    wr32(ADDR_MSC0_DSS, 0x0000_0000);
    wr32(ADDR_MSC0_DSDSL, 0x0000_0000);
    wr32(ADDR_MSC0_DSDSH, 0x082A_A22A);
    wr32(ADDR_MSC0_ICR, 0x0000_0007);
    wr32(ADDR_MSC0_OCR, 0x0000_0804);
    wr32(ADDR_MSC0_OCR, 0x0000_0904);

    // Enable HDEV5 65 V high-pressure direct-injection power stage
    msc0_hdev5_send(0xD820_0000);
}
