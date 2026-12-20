//! TC1797 System Control Unit (SCU), Watchdog (Endinit), and System Timer (STM) Driver.
//!
//! Exact register addresses and initialization values extracted from BMW F30 328i N20B20O0
//! Bosch MEVD17.2.9 (`mevd1729_hardware_map.json`, Phase 1A).

use crate::regs::*;

// SCU Base & Register Addresses (0xF000_0500)
pub const ADDR_SCU_BASE: u32 = 0xF000_0500;
pub const ADDR_SCU_FDR: u32 = ADDR_SCU_BASE + 0x38;      // 0xF000_0538
pub const ADDR_SCU_EXTCON: u32 = ADDR_SCU_BASE + 0x3C;   // 0xF000_053C
pub const ADDR_SCU_ESRCFG1: u32 = ADDR_SCU_BASE + 0x74;  // 0xF000_0574
pub const ADDR_SCU_EIFR: u32 = ADDR_SCU_BASE + 0x80;     // 0xF000_0580
pub const ADDR_SCU_FMR: u32 = ADDR_SCU_BASE + 0x84;      // 0xF000_0584
pub const ADDR_SCU_IOCR: u32 = ADDR_SCU_BASE + 0x94;     // 0xF000_0594
pub const ADDR_SCU_OUT: u32 = ADDR_SCU_BASE + 0x98;      // 0xF000_0598
pub const ADDR_SCU_WDT_CON0: u32 = ADDR_SCU_BASE + 0xF0; // 0xF000_05F0
pub const ADDR_SCU_WDT_CON1: u32 = ADDR_SCU_BASE + 0xF4; // 0xF000_05F4

// STM Base & Register Addresses (0xF000_0200, 90 MHz f_STM)
pub const ADDR_STM_BASE: u32 = 0xF000_0200;
pub const ADDR_STM_CLC: u32 = ADDR_STM_BASE + 0x00;      // 0xF000_0200
pub const ADDR_STM_CMP1: u32 = ADDR_STM_BASE + 0x34;     // 0xF000_0234
pub const ADDR_STM_CMCON: u32 = ADDR_STM_BASE + 0x38;    // 0xF000_0238
pub const ADDR_STM_ICR: u32 = ADDR_STM_BASE + 0x3C;      // 0xF000_023C
pub const ADDR_STM_ISRR: u32 = ADDR_STM_BASE + 0x40;     // 0xF000_0240
pub const ADDR_STM_SRC1: u32 = ADDR_STM_BASE + 0xF8;     // 0xF000_02F8
pub const ADDR_STM_SRC0: u32 = ADDR_STM_BASE + 0xFC;     // 0xF000_02FC

/// Default WDT reload value observed in Bosch MEVD17.2.9 runtime servicing.
const WDT_DEFAULT_REL: u32 = 0xD6CE_0000;

/// Perform TC1797 WDT Password Access on `SCU_WDT_CON0`.
///
/// Matches Bosch MEVD17.2.9 `0x800F8066` sequence:
/// `((con0 & 0xFFFF_FF00) | 0x00F0 | (con1 & 0x000C)) ^ 0x0002`.
#[inline(always)]
fn wdt_password_access() -> u32 {
    let con0 = rd32(ADDR_SCU_WDT_CON0);
    let con1 = rd32(ADDR_SCU_WDT_CON1);
    let pw = ((con0 & 0xFFFF_FF00) | 0x00F0 | (con1 & 0x000C)) ^ 0x0002;
    wr32(ADDR_SCU_WDT_CON0, pw);
    pw
}

/// Unlock TC1797 `ENDINIT` protection (Password Access + Modify Access with `ENDINIT=0, LCK=1`).
pub fn wdt_unlock_endinit() {
    let pw = wdt_password_access();
    let mod_val = (pw & 0xFFFF_FFF0) | 0x0002; // WDTLCK=1, ENDINIT=0
    wr32(ADDR_SCU_WDT_CON0, mod_val);
    let mut tries: u32 = 0;
    while tries < 16 {
        if (rd32(ADDR_SCU_WDT_CON0) & 0x0001) == 0 {
            break;
        }
        tries += 1;
    }
}

/// Relock TC1797 `ENDINIT` protection (Password Access + Modify Access with `ENDINIT=1, LCK=1`).
pub fn wdt_lock_endinit() {
    let pw = wdt_password_access();
    let mod_val = (pw & 0xFFFF_FFF0) | 0x0003; // WDTLCK=1, ENDINIT=1
    wr32(ADDR_SCU_WDT_CON0, mod_val);
    let mut tries: u32 = 0;
    while tries < 16 {
        if (rd32(ADDR_SCU_WDT_CON0) & 0x0001) != 0 {
            break;
        }
        tries += 1;
    }
}

/// Service / reload the TC1797 hardware Watchdog Timer while keeping `ENDINIT=1` locked.
pub fn wdt_service() {
    let pw = wdt_password_access();
    let rel = if (pw & 0xFFFF_0000) == 0 {
        WDT_DEFAULT_REL
    } else {
        pw & 0xFFFF_0000
    };
    let mod_val = rel | (pw & 0x0000_FFF0) | 0x0003; // WDTLCK=1, ENDINIT=1
    wr32(ADDR_SCU_WDT_CON0, mod_val);
}

/// Initialize TC1797 SCU clock/ESR registers and 90 MHz System Timer (STM).
pub fn scu_stm_init() {
    wdt_unlock_endinit();

    // SCU fractional divider, external clock control, and ESR1 config (Endinit-protected)
    wr32(ADDR_SCU_FDR, 0x0000_80B6);
    wr32(ADDR_SCU_EXTCON, 0x0000_0001);
    wr32(ADDR_SCU_ESRCFG1, 0x0000_0110);
    wr32(ADDR_SCU_EIFR, 0x0000_0000);
    wr32(ADDR_SCU_FMR, 0x0000_0000);
    wr32(ADDR_SCU_IOCR, 0x0000_0000);
    wr32(ADDR_SCU_OUT, 0x0000_0000);

    // Enable STM module clock (Endinit-protected)
    wr32(ADDR_STM_CLC, 0x0000_0000);

    wdt_lock_endinit();

    // Configure STM compare match width, interrupt control, and service request nodes
    wr32(ADDR_STM_CMCON, 0x001F_001F);
    wr32(ADDR_STM_ICR, 0x0000_0070);
    wr32(ADDR_STM_ISRR, 0x0000_0005);
    wr32(ADDR_STM_SRC0, 0x0000_5007);
    wr32(ADDR_STM_SRC1, 0x0000_5008);
}

/// Read current System Timer (`STM_TIM0`) converted to microseconds (90 MHz -> /90).
#[no_mangle]
pub extern "C" fn stm_read_us() -> u32 {
    rd32(ADDR_STM_TIM0) / 90
}
