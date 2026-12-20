//! TC1797 Hardware SFR & Bosch MEVD17.2.9 DSPR/PSPR Memory Map + MMIO Helpers.

use core::ptr::{read_volatile, write_volatile};

// ---------------------------------------------------------------------------
// TC1797 Peripheral SFR Addresses
// ---------------------------------------------------------------------------

pub const ADDR_STM_TIM0: u32 = 0xF000_0210;

pub const ADDR_GPTA0_BASE: u32 = 0xF000_1800;
pub const ADDR_GPTA1_BASE: u32 = 0xF000_2000;
pub const ADDR_LTCA2_BASE: u32 = 0xF000_2800;

pub const ADDR_MULTICAN_MO_BASE: u32 = 0xF000_5000;

pub const ADDR_FADC_BASE: u32 = 0xF010_0400;
pub const ADDR_FADC_RCH0: u32 = ADDR_FADC_BASE + 0x94;
pub const ADDR_FADC_RCH1: u32 = ADDR_FADC_BASE + 0xD4;

pub const ADDR_ADC0_BASE: u32 = 0xF010_1000;
pub const ADDR_ADC1_BASE: u32 = 0xF010_1400;
pub const ADDR_ADC2_BASE: u32 = 0xF010_1800;

pub const ADC_OFF_GLOBCTR: u32 = 0x10;
pub const ADC_OFF_GLOBCFG: u32 = 0x14;
pub const ADC_OFF_GLOBSTR: u32 = 0x38;
pub const ADC_OFF_CHCTR0: u32 = 0x100;
pub const ADC_OFF_RESR0: u32 = 0x180;

// ---------------------------------------------------------------------------
// Bosch MEVD17.2.9 Live Sensor & Actuator RAM Addresses (PSPR / DSPR)
// ---------------------------------------------------------------------------

// RPM & engine sync
pub const RAM_NMOT_W: u32 = 0xD000_2A92;        // u16, 0.25 rpm/LSB (0x4807)
pub const RAM_NSOL_W: u32 = 0xC000_1438;        // u16, 0.25 rpm/LSB (0x4808)
pub const RAM_NMOT: u32 = 0xD000_11D8;          // u8,  40 rpm/LSB   (0x580C)
pub const RAM_EPM_NENG: u32 = 0xD000_2E50;      // i16, 0.5 rpm/LSB  (0x5819)
pub const RAM_EPM_STSYNC: u32 = 0xC000_1E20;    // u8,  8 = FULL SYNC

// Temperatures
pub const RAM_TMOT: u32 = 0xC000_1C4E;          // u8,  0.75 C - 48  (0x4300)
pub const RAM_TMOTLINF: u32 = 0xC000_1E62;      // u8,  0.75 C - 48  (0x4A21)
pub const RAM_TOEL_W: u32 = 0xC000_15D6;        // u16, 0.75 C - 48  (0x4402)
pub const RAM_TOEL: u32 = 0xC000_21FA;          // u8,  1.0 C - 60   (0x5822)
pub const RAM_TANS: u32 = 0xC000_1D26;          // u8,  0.75 C - 48  (0x580F)
pub const RAM_TUMG: u32 = 0xC000_1CB4;          // u8,  0.75 C - 48  (0x5817)

// Pressures
pub const RAM_PVD_W: u32 = 0xC000_0B74;         // u16, 0.078125 hPa (0x4205)
pub const RAM_PVDR_W: u32 = 0xD000_2B9E;        // u16, 0.078125 hPa
pub const RAM_PS_W: u32 = 0xD000_2D36;          // u16, 0.0390625 hPa (0x580B)
pub const RAM_PSRG_W: u32 = 0xD000_2AF6;        // u16, 0.0390625 hPa
pub const RAM_PU_W: u32 = 0xC000_0B6A;          // u16, 0.0390625 hPa (0x4201)
pub const RAM_PRIST_W: u32 = 0xC000_1204;       // u16, 0.0005 MPa   (0x58EF)
pub const RAM_PRROH_W: u32 = 0xC000_10D8;       // u16, 0.0005 MPa   (0x58F0)
pub const RAM_PRSOLL_W: u32 = 0xC000_14EE;      // u16, 0.0005 MPa   (0x5837)
pub const RAM_PISTNDR_W: u32 = 0xC000_17CC;     // u16, 0.1 kPa      (0x58F3)
pub const RAM_PSOLLDR_W: u32 = 0xC000_1360;     // u16, 0.0390625 hPa
pub const RAM_PCTLDIF: u32 = 0xD000_2EDC;       // i16, 0.125 hPa

// Throttle / Pedal / Valvetronic / VANOS / EWG
pub const RAM_WDKBA_W: u32 = 0xD000_2B02;       // i16, 0.02441406 % (0x4600)
pub const RAM_WDKS_W: u32 = 0xC000_1376;        // u16, 0.00152588 % (0x4601)
pub const RAM_WPED_W: u32 = 0xC000_1160;        // u16, 0.0015259 %  (0x480B)
pub const RAM_UPWG1_W: u32 = 0xD000_2BE0;       // u16, 0.0012207 V  (0x5846)
pub const RAM_EXWNKI_W: u32 = 0xD000_2BC2;      // u16, 0.1 deg      (0x58A2)
pub const RAM_EXWINKS_W: u32 = 0xD000_2D4E;     // u16, 0.1 deg      (0x589E)
pub const RAM_HUBEV_IST: u32 = 0xC000_1386;     // u16, 0.001 mm     (0x4602)
pub const RAM_HUBEV_SOLL: u32 = 0xC000_1388;    // u16, 0.001 mm     (0x4603)
pub const RAM_WNWE_W: u32 = 0xD000_2AA2;        // i16, 0.0078125 deg (0x581A)
pub const RAM_WNWSE_W: u32 = 0xC000_1816;       // i16, 0.0078125 deg (0x581B)
pub const RAM_VANOS_IN_PRE: u32 = 0xC000_1814;  // i16, 0.0078125 deg
pub const RAM_WNWA_W: u32 = 0xD000_2AA0;        // i16, 0.0078125 deg (0x581C)
pub const RAM_WNWSA_W: u32 = 0xC000_1804;       // i16, 0.0078125 deg (0x581D)
pub const RAM_TVLDSTEN_W: u32 = 0xC000_1362;    // u16, 0.00152588 %
pub const RAM_TVELWG_W: u32 = 0xD000_2D26;      // i16, 0.00305176 %
pub const RAM_ELWGPOSRI_W: u32 = 0xC000_1134;   // u16, 0.001 mm

// Lambda / Ignition / Air / Fuel
pub const RAM_LAMSONI_W: u32 = 0xD000_2B92;     // u16, 1/4096       (0x5889)
pub const RAM_LAMSONS_W: u32 = 0xC000_0ACC;     // u16, 1/4096       (0x5816)
pub const RAM_FR_W: u32 = 0xC000_16AE;          // u16, 1/32768      (0x5806)
pub const RAM_ZWIST: u32 = 0xD000_12C3;         // i8,  0.75 deg     (0x59FA)
pub const RAM_ZWOUT: u32 = 0xD000_12CA;         // i8,  0.75 deg     (0x59FC)
pub const RAM_ZWSOL: u32 = 0xC000_2207;         // i8,  0.75 deg
pub const RAM_ZWOUTZYL_W: u32 = 0xD000_3746;    // i16, 0.1 deg      (0x4A49)
pub const RAM_SZOUT_W: u32 = 0xC000_1B16;       // u16, 0.0032 ms    (0x57F6)
pub const RAM_MKKGH_W: u32 = 0xC000_14EA;       // u16, 0.1 kg/h     (0x4521)
pub const RAM_MKHS_CYL1: u32 = 0xD000_2D8C;     // u16, 0.02119478 mg/str (0x4522)
pub const RAM_MKHS_CYL2: u32 = 0xD000_2D92;     // u16 (0x4523)
pub const RAM_MKHS_CYL3: u32 = 0xD000_2D98;     // u16 (0x4524)
pub const RAM_MKHS_CYL4: u32 = 0xD000_2D9E;     // u16 (0x4525)
pub const RAM_MKHS_MAIN1: u32 = 0xD000_2D90;    // u16 main injection slot 1
pub const RAM_MKHS_MAIN2: u32 = 0xD000_2D96;    // u16 main injection slot 2
pub const RAM_MKHS_MAIN3: u32 = 0xD000_2D9C;    // u16 main injection slot 3
pub const RAM_MKHS_MAIN4: u32 = 0xD000_2DA2;    // u16 main injection slot 4
pub const RAM_ML_W: u32 = 0xD000_2D2C;          // u16, 0.1 kg/h     (0x4ABC)
pub const RAM_MSHFM_W: u32 = 0xD000_2B14;       // u16, 0.1 kg/h     (0x5812)
pub const RAM_RL: u32 = 0xD000_12A6;            // u8,  0.75 %       (0x5813)
pub const RAM_RML: u32 = 0xC000_2415;           // u8,  0.390625 %   (0x5804)

// Electrical / Vehicle / Driveline / Aux
pub const RAM_UBT: u32 = 0xC000_1924;           // u16, 0.015 V      (0x460A)
pub const RAM_UB: u32 = 0xD000_0AA3;            // u8,  0.0942 V     (0x5815)
pub const RAM_B_KL15: u32 = 0xC000_23BF;        // u8,  0/1          (0x5820)
pub const RAM_VFZG_W: u32 = 0xC000_11F4;        // u16, 0.0078125 km/h (0x4AB1)
pub const RAM_MKIST_W: u32 = 0xC000_15EC;       // i16, 0.5 Nm       (0x5891)
pub const RAM_GANGI: u32 = 0xC000_1C03;         // u8,  gear         (0x5881)
pub const RAM_NEWPSOLL: u32 = 0xC000_2205;      // u8,  EWP rpm/duty
pub const RAM_TVPOEL_W: u32 = 0xC000_15DA;      // u16, OPV %
pub const RAM_TATEOUT_W: u32 = 0xC000_1956;     // u16, EVAP purge %

// Knock sensors (0x4A37/3C/3B/39)
pub const RAM_RKRNV6_1: u32 = 0xC000_0EB2;      // u16, 0.00488281 V (0x4A37)
pub const RAM_RKRNV6_3: u32 = 0xC000_0EB4;      // u16 (0x4A3B)
pub const RAM_RKRNV6_4: u32 = 0xC000_0EB6;      // u16 (0x4A39)
pub const RAM_RKRNV6_2: u32 = 0xC000_0EB8;      // u16 (0x4A3C)

// 0x4000 composite-only segments
pub const RAM_4000_SEG0_MS: u32 = 0xC000_0928;  // u32, timestamp ms
pub const RAM_4000_SEG1_LOAD: u32 = 0xD000_2D76; // u16, 0.0234375 %
pub const RAM_4000_SEG2_MAF: u32 = 0xC000_1A8A;  // u16, 0.1 kg/h
pub const RAM_4000_SEG12_PED: u32 = 0xD000_2B0E; // u16, 0.0015259 %

// 0x402B IBS Battery segments
pub const RAM_TBATT_W: u32 = 0xC000_15A2;       // i16, 0.1 C
pub const RAM_UBATT_W: u32 = 0xC000_15A6;       // u16, 0.00025 V + 6.0 V
pub const RAM_IBATT_W: u32 = 0xC000_1550;       // u16, 0.08 A - 200.0 A

// BMW-ASW mirrors (for drop-in compatibility with FIRMWARE_OUTPUT_SPECS)
pub const RAM_BMW_TRQREQ: u32 = 0xD000_6856;    // i16, 0.1 %
pub const RAM_BMW_MKIST: u32 = 0xD000_6E20;     // i16, 0.5 Nm
pub const RAM_BMW_PRAIL: u32 = 0xD000_618A;     // i16, 0.01 MPa
pub const RAM_BMW_VVT: u32 = 0xD000_5F6A;       // i16, 0.001 mm
pub const RAM_BMW_AIR: u32 = 0xD000_6006;       // i16, raw

// DSM / DFES Fault Memory (exact Bosch DSPR addresses)
pub const DSPR_DFC_SLOT_IDS: u32 = 0xD001_AF72;    // u16[20]
pub const DSPR_SLOT_FLAGS_LO: u32 = 0xD001_2AFB;   // u8[20]
pub const DSPR_SLOT_FLAGS_HI: u32 = 0xD001_2AE7;   // u8[20]
pub const DSPR_SELECTED_SLOTS: u32 = 0xD001_2ABF;  // u8[20]
pub const DSPR_DFC_STATUS: u32 = 0xD001_AA3A;      // u8[1327]
pub const DSPR_SELECTED_COUNT: u32 = 0xD000_3FCC;  // u8
pub const DSPR_ACCESS_MASK: u32 = 0xD000_23B0;     // u32
pub const MAX_FAULT_SLOTS: usize = 20;

// Packed RustActuatorOut struct in DSPR (64 bytes, 16 x 32-bit words)
pub const ADDR_RUST_ACTUATOR_OUT: u32 = 0xD001_C800;

// Phase 1D CrankSyncState (40 bytes) & DynoActuatorState (52 bytes) in DSPR
// Phase 2B ChassisState (64 bytes), DFLASH ISN mirror (16 bytes), MechatronicsState (28 bytes)
// Placed cleanly below SAFE_CSA_BASE = 0xD001_D000
pub const ADDR_CRANK_SYNC_STATE: u32 = 0xD001_C900;
pub const ADDR_DYNO_ACTUATOR_STATE: u32 = 0xD001_C980;
pub const ADDR_CHASSIS_STATE: u32 = 0xD001_CA00;
pub const ADDR_DFLASH_ISN_MIRROR: u32 = 0xD001_CA40;
pub const ADDR_MECHATRONICS_STATE: u32 = 0xD001_CA80;
pub const ADDR_KNOCK_STATE: u32 = 0xD001_CB00;
pub const ADDR_PCP2_STATE: u32 = 0xD001_CB80;
pub const ADDR_CALMAP_SNAPSHOT: u32 = 0xD001_CC00;
pub const ADDR_CY320_STATE: u32 = 0xD001_CC80;
pub const ADDR_OBD_SAFETY_STATE: u32 = 0xD001_CD00;
pub const ADDR_PLAUSIBILITY_STATE: u32 = 0xD001_CD80;
pub const ADDR_PLAUS_SENSOR_INPUT: u32 = 0xD001_CDC0;
pub const ADDR_UDS_SERVICES_STATE: u32 = 0xD001_CE00;
pub const ADDR_FREEZE_FRAME_TABLE: u32 = 0xD001_CE80;

// Task 37 AdaptationState (128 B in free DSPR window 0xD001_B800..0xD001_B87F)
pub const ADDR_ADAPTATION_STATE: u32 = 0xD001_B800;

// Task 38 ThermalTransientState (128 B in free DSPR window 0xD001_B900..0xD001_B97F)
pub const ADDR_THERMAL_TRANSIENT_STATE: u32 = 0xD001_B900;

// Task 39 VariantState (128 B @ 0xD001_BA00..0xD001_BA7F) & VariantStepInput (64 B @ 0xD001_BA80..0xD001_BABF)
pub const ADDR_VARIANT_STATE: u32 = 0xD001_BA00;
pub const ADDR_VARIANT_STEP_INPUT: u32 = 0xD001_BA80;

// TC1797 DFLASH (64 KB EEPROM emulation: EWS4 ISN @ 0xAF00_0000, NVM block @ 0xAF00_E000)
pub const ADDR_DFLASH_BASE: u32 = 0xAF00_0000;
pub const ADDR_DFLASH_NVM_BLOCK: u32 = 0xAF00_E000;
pub const ADDR_ASC0_BASE: u32 = 0xF000_0A00;
pub const ADDR_ASC0_CLC: u32 = ADDR_ASC0_BASE + 0x00;
pub const ADDR_ASC0_TBUF: u32 = ADDR_ASC0_BASE + 0x20;

// ---------------------------------------------------------------------------
// Volatile MMIO / RAM Read-Write Helpers
// ---------------------------------------------------------------------------

#[inline(always)]
pub fn rd8(addr: u32) -> u8 {
    unsafe { read_volatile(addr as *const u8) }
}

#[inline(always)]
pub fn wr8(addr: u32, val: u8) {
    unsafe { write_volatile(addr as *mut u8, val) }
}

#[inline(always)]
pub fn rd16(addr: u32) -> u16 {
    unsafe { read_volatile(addr as *const u16) }
}

#[inline(always)]
pub fn wr16(addr: u32, val: u16) {
    unsafe { write_volatile(addr as *mut u16, val) }
}

#[inline(always)]
pub fn rd16_i(addr: u32) -> i16 {
    unsafe { read_volatile(addr as *const i16) }
}

#[inline(always)]
pub fn wr16_i(addr: u32, val: i16) {
    unsafe { write_volatile(addr as *mut i16, val) }
}

#[inline(always)]
pub fn rd32(addr: u32) -> u32 {
    unsafe { read_volatile(addr as *const u32) }
}

#[inline(always)]
pub fn wr32(addr: u32, val: u32) {
    unsafe { write_volatile(addr as *mut u32, val) }
}

#[inline(always)]
pub fn rd32_i(addr: u32) -> i32 {
    unsafe { read_volatile(addr as *const i32) }
}

#[inline(always)]
pub fn wr32_i(addr: u32, val: i32) {
    unsafe { write_volatile(addr as *mut i32, val) }
}

#[inline(always)]
pub fn clamp_i32(v: i32, lo: i32, hi: i32) -> i32 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

#[inline(always)]
pub fn abs_i32(v: i32) -> i32 {
    if v < 0 { -v } else { v }
}
