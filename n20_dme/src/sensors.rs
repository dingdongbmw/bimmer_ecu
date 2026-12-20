//! Pure-Rust TC1797 Sensor Acquisition (ADC0/1/2, FADC, STM, MultiCAN RX MOs).
//!
//! All conversions are 100% integer / fixed-point (zero floating-point).

use crate::regs::*;

/// Decoded live engine sensor snapshot in clean fixed-point integer units.
#[derive(Copy, Clone)]
pub struct SensorState {
    pub stm_ticks: u32,
    pub rpm_x10: i32,              // 0.1 rpm (e.g. 7500 = 750.0 rpm)
    pub ect_c_x10: i32,            // 0.1 degC (e.g. 900 = 90.0 C)
    pub iat_c_x10: i32,            // 0.1 degC
    pub oil_c_x10: i32,            // 0.1 degC
    pub map_hpa_x10: i32,          // 0.1 hPa (e.g. 10132 = 1013.2 hPa)
    pub boost_hpa_x10: i32,        // 0.1 hPa
    pub baro_hpa_x10: i32,         // 0.1 hPa
    pub rail_kpa: i32,             // kPa (e.g. 5000 = 5.0 MPa, 20000 = 20.0 MPa)
    pub pedal_x100: i32,           // 0.01 % (0..10000)
    pub throttle_x100: i32,        // 0.01 % (0..10000)
    pub vbat_mv: i32,              // mV (e.g. 14000 = 14.0 V)
    pub lambda_act_x10000: i32,    // 10000 = 1.0000
    pub ecc_act_x100: i32,         // 0.01 deg (e.g. 2500 = 25.00 deg)
    pub vanos_in_act_x100: i32,    // 0.01 deg
    pub vanos_ex_act_x100: i32,    // 0.01 deg
    pub knock_0: i32,              // 12-bit FADC count
    pub knock_1: i32,              // 12-bit FADC count
    pub kl15: bool,
    pub can_rx_active: u32,
}

/// Piece-wise linear Bosch NTC (R25=2500, Beta=3450, Rpullup=1000) 12-bit ADC -> 0.1 degC.
/// Table pairs: (adc_12bit, temp_c_x10), descending ADC as temperature rises.
const NTC_TABLE: [(i32, i32); 13] = [
    (4031, -400),
    (3896, -200),
    (3596, 0),
    (3083, 200),
    (2759, 300),
    (2414, 400),
    (1743, 600),
    (1196, 800),
    (981, 900),
    (804, 1000),
    (659, 1100),
    (542, 1200),
    (372, 1400),
];

fn adc12_to_ntc_c_x10(adc: i32) -> i32 {
    if adc >= NTC_TABLE[0].0 {
        return NTC_TABLE[0].1;
    }
    let last = NTC_TABLE.len() - 1;
    if adc <= NTC_TABLE[last].0 {
        return NTC_TABLE[last].1;
    }
    let mut i: usize = 0;
    while i < last {
        let a_hi = NTC_TABLE[i].0;
        let a_lo = NTC_TABLE[i + 1].0;
        if adc <= a_hi && adc >= a_lo {
            let t_lo = NTC_TABLE[i].1;
            let t_hi = NTC_TABLE[i + 1].1;
            let span = a_hi - a_lo;
            if span <= 0 {
                return t_lo;
            }
            return t_lo + ((a_hi - adc) * (t_hi - t_lo)) / span;
        }
        i += 1;
    }
    900
}

/// Convert 12-bit ratiometric ADC count (v_min..v_max in mV out of 5000 mV) to linear range.
fn adc12_to_linear(adc: i32, vmin_mv: i32, vmax_mv: i32, out_min: i32, out_max: i32) -> i32 {
    let mv = (adc * 5000) / 4095;
    let clamped = clamp_i32(mv, vmin_mv, vmax_mv);
    let span = vmax_mv - vmin_mv;
    if span <= 0 {
        return out_min;
    }
    out_min + ((clamped - vmin_mv) * (out_max - out_min)) / span
}

/// Initialize ADC0/1/2 hardware configuration registers during boot.
pub fn adc_hw_init() {
    let banks = [ADDR_ADC0_BASE, ADDR_ADC1_BASE, ADDR_ADC2_BASE];
    let mut b: usize = 0;
    while b < 3 {
        let base = banks[b];
        wr32(base + ADC_OFF_GLOBCTR, 0x0000_030F); // ANON=3 (normal), 12-bit
        wr32(base + ADC_OFF_GLOBCFG, 0x0000_0001); // calibration enable
        let mut ch: u32 = 0;
        while ch < 16 {
            wr32(base + ADC_OFF_CHCTR0 + ch * 4, ch & 0xF);
            ch += 1;
        }
        b += 1;
    }
}

/// Read all live TC1797 hardware peripherals + Bosch sensor RAM and populate Bosch RAM variables.
pub fn acquire_sensors() -> SensorState {
    // 1. Read monotonic 90 MHz STM timer
    let stm_ticks = rd32(ADDR_STM_TIM0);

    // 2. Read ADC0, ADC1, ADC2 GLOBSTR + RESR0..15 (12-bit counts)
    let _gstr0 = rd32(ADDR_ADC0_BASE + ADC_OFF_GLOBSTR);
    let _gstr1 = rd32(ADDR_ADC1_BASE + ADC_OFF_GLOBSTR);
    let _gstr2 = rd32(ADDR_ADC2_BASE + ADC_OFF_GLOBSTR);

    let mut adc0 = [0i32; 16];
    let mut ch: usize = 0;
    while ch < 16 {
        let off = ADC_OFF_RESR0 + (ch as u32) * 4;
        let r0 = (rd32(ADDR_ADC0_BASE + off) & 0xFFF) as i32;
        let r1 = (rd32(ADDR_ADC1_BASE + off) & 0xFFF) as i32;
        let r2 = (rd32(ADDR_ADC2_BASE + off) & 0xFFF) as i32;
        // Average redundant banks (ADC0/1/2)
        adc0[ch] = (r0 + r1 + r2) / 3;
        ch += 1;
    }

    // 3. Read FADC knock channels
    let knock_0 = (rd32(ADDR_FADC_RCH0) & 0xFFF) as i32;
    let knock_1 = (rd32(ADDR_FADC_RCH1) & 0xFFF) as i32;

    // 4. Scan first 16 MultiCAN RX MOs for live bus activity
    let mut can_rx_active: u32 = 0;
    let mut mo: u32 = 0;
    while mo < 16 {
        let mo_base = ADDR_MULTICAN_MO_BASE + mo * 0x20;
        let mostat = rd32(mo_base + 0x08);
        if (mostat & 0x09) != 0 {
            let _dl = rd32(mo_base + 0x10);
            let _dh = rd32(mo_base + 0x14);
            can_rx_active += 1;
        }
        mo += 1;
    }

    // 5. Decode ADC channels into physical fixed-point units
    let ect_c_x10 = adc12_to_ntc_c_x10(adc0[0]);
    let iat_c_x10 = adc12_to_ntc_c_x10(adc0[1]);
    let map_hpa_x10 = adc12_to_linear(adc0[2], 500, 4500, 1000, 25000);
    let boost_hpa_x10 = adc12_to_linear(adc0[3], 500, 4500, 1000, 25000);
    let rail_kpa = adc12_to_linear(adc0[4], 500, 4500, 0, 25000);
    let pedal_x100 = adc12_to_linear(adc0[5], 750, 4200, 0, 10000);
    let throttle_x100 = adc12_to_linear(adc0[7], 500, 4500, 0, 10000);
    // vbat: adc0[9] = vbat / 4.0 (0..5000 mV -> 0..20000 mV)
    let vbat_mv = clamp_i32((adc0[9] * 20000) / 4095, 6000, 18000);
    let oil_c_x10 = adc12_to_ntc_c_x10(adc0[10]);
    let baro_hpa_x10 = adc12_to_linear(adc0[13], 500, 4500, 5000, 11500);

    // 6. Read crank/cam/VVT/KL15 state from Bosch sensor RAM
    let rpm_raw = rd16(RAM_NMOT_W) as i32; // 0.25 rpm/LSB
    let rpm_x10 = (rpm_raw * 25) / 10;     // 0.1 rpm
    let ecc_raw = rd16(RAM_EXWNKI_W) as i32; // 0.1 deg/LSB
    let ecc_act_x100 = ecc_raw * 10;
    let vanos_in_raw = rd16_i(RAM_WNWE_W) as i32; // 0.0078125 deg/LSB = 1/128 deg
    let vanos_in_act_x100 = (vanos_in_raw * 100) / 128;
    let vanos_ex_raw = rd16_i(RAM_WNWA_W) as i32;
    let vanos_ex_act_x100 = (vanos_ex_raw * 100) / 128;
    let lam_raw = rd16(RAM_LAMSONI_W) as i32; // 1/4096
    let lambda_act_x10000 = if lam_raw > 512 {
        (lam_raw * 10000) / 4096
    } else {
        10000
    };
    let kl15 = rd8(RAM_B_KL15) != 0;

    // 7. Update all Bosch sensor RAM variables from decoded ADC/peripheral readings
    // Temperatures: raw = (temp_c + 48) / 0.75 = (temp_c_x10 + 480) * 4 / 30
    let tmot_b = clamp_i32(((ect_c_x10 + 480) * 4 + 15) / 30, 0, 255) as u8;
    let tmotlinf_b = clamp_i32(((ect_c_x10 - 60 + 480) * 4 + 15) / 30, 0, 255) as u8;
    let tans_b = clamp_i32(((iat_c_x10 + 480) * 4 + 15) / 30, 0, 255) as u8;
    let toel_w_raw = clamp_i32(((oil_c_x10 + 480) * 4 + 15) / 30, 0, 65535) as u16;
    let toel_b = clamp_i32((oil_c_x10 + 600) / 10, 0, 255) as u8;
    wr8(RAM_TMOT, tmot_b);
    wr8(RAM_TMOTLINF, tmotlinf_b);
    wr8(RAM_TANS, tans_b);
    wr8(RAM_TUMG, 93); // ~22.0 C ambient
    wr16(RAM_TOEL_W, toel_w_raw);
    wr8(RAM_TOEL, toel_b);

    // Pressures
    // ps_w / pu_w: 0.0390625 hPa/LSB = 1/25.6 -> raw = hpa_x10 * 256 / 100
    let ps_raw = clamp_i32((map_hpa_x10 * 256) / 100, 0, 65535) as u16;
    let pu_raw = clamp_i32((baro_hpa_x10 * 256) / 100, 0, 65535) as u16;
    // pvd_w: 0.078125 hPa/LSB = 1/12.8 -> raw = hpa_x10 * 128 / 100
    let pvd_raw = clamp_i32((boost_hpa_x10 * 128) / 100, 0, 65535) as u16;
    // prist_w / prroh_w: 0.0005 MPa/LSB = 0.5 kPa/LSB -> raw = rail_kpa * 2
    let pr_raw = clamp_i32(rail_kpa * 2, 0, 65535) as u16;
    wr16(RAM_PS_W, ps_raw);
    wr16(RAM_PSRG_W, ps_raw);
    wr16(RAM_PU_W, pu_raw);
    wr16(RAM_PVD_W, pvd_raw);
    wr16(RAM_PVDR_W, pvd_raw);
    wr16(RAM_PRIST_W, pr_raw);
    wr16(RAM_PRROH_W, pr_raw);
    wr16(RAM_PISTNDR_W, 5000); // 500.0 kPa LP fuel pressure

    // Pedal & throttle
    // wped_w: 0.0015259 %/LSB = 100/65535 -> raw = pedal_x100 * 65535 / 10000
    let wped_raw = clamp_i32((pedal_x100 * 65535) / 10000, 0, 65535) as u16;
    // upwg1_w: 0.0012207 V/LSB (5V/4096): pedal_1 voltage 0.75..4.2V
    let upwg1_mv = 750 + (pedal_x100 * 3450) / 10000;
    let upwg1_raw = clamp_i32((upwg1_mv * 4096) / 5000, 0, 65535) as u16;
    // wdkba_w: 0.02441406 %/LSB = 100/4096 -> raw = throttle_x100 * 4096 / 10000
    let wdkba_raw = clamp_i32((throttle_x100 * 4096) / 10000, -32768, 32767) as i16;
    wr16(RAM_WPED_W, wped_raw);
    wr16(RAM_4000_SEG12_PED, wped_raw);
    wr16(RAM_UPWG1_W, upwg1_raw);
    wr16_i(RAM_WDKBA_W, wdkba_raw);

    // RPM mirrors
    let nmot_b = clamp_i32(rpm_x10 / 400, 0, 255) as u8;
    let epm_neng = clamp_i32(rpm_x10 / 5, -32768, 32767) as i16;
    wr8(RAM_NMOT, nmot_b);
    wr16_i(RAM_EPM_NENG, epm_neng);
    wr8(RAM_EPM_STSYNC, if rpm_x10 > 3000 { 8 } else { 0 });

    // Battery & 0x402B IBS segments
    // ubt: 0.015 V/LSB -> vbat_mv / 15
    let ubt_raw = clamp_i32(vbat_mv / 15, 0, 65535) as u16;
    // ub: 0.0942 V/LSB -> vbat_mv * 10 / 942
    let ub_raw = clamp_i32((vbat_mv * 10) / 942, 0, 255) as u8;
    wr16(RAM_UBT, ubt_raw);
    wr8(RAM_UB, ub_raw);
    // 0x402B IBS: tbatt_w (0.1 C = 250), ubatt_w (0.00025 V + 6.0 V -> (vbat_mv - 6000) * 4),
    // ibatt_w (0.08 A - 200.0 A -> (5.0 + 200.0) / 0.08 = 2562)
    wr16_i(RAM_TBATT_W, 250);
    let ubatt_raw = clamp_i32((vbat_mv - 6000) * 4, 0, 65535) as u16;
    wr16(RAM_UBATT_W, ubatt_raw);
    wr16(RAM_IBATT_W, 2562);

    // Knock voltage RAM (0x4A37/3C/3B/39)
    wr16(RAM_RKRNV6_1, knock_0 as u16);
    wr16(RAM_RKRNV6_2, knock_1 as u16);
    wr16(RAM_RKRNV6_3, knock_0 as u16);
    wr16(RAM_RKRNV6_4, knock_1 as u16);

    // Timestamp ms for 0x4000 seg 0 (stm_ticks / 90000)
    wr32(RAM_4000_SEG0_MS, stm_ticks / 90_000);

    SensorState {
        stm_ticks,
        rpm_x10,
        ect_c_x10,
        iat_c_x10,
        oil_c_x10,
        map_hpa_x10,
        boost_hpa_x10,
        baro_hpa_x10,
        rail_kpa,
        pedal_x100,
        throttle_x100,
        vbat_mv,
        lambda_act_x10000,
        ecc_act_x100,
        vanos_in_act_x100,
        vanos_ex_act_x100,
        knock_0,
        knock_1,
        kl15,
        can_rx_active,
    }
}
