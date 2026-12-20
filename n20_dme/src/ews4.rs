//! Phase 2B: BMW F30 EWS4 Immobilizer AES-128 Challenge-Response Driver.
//!
//! Compact `no_std` FIPS-197 AES-128 single-block encryption (zero external crates).
//! Reads the 16-byte vehicle ISN from `DFLASH_ISN_MIRROR` (`0xD001_CA40`, initialized
//! from TC1797 `DFLASH` `0xAF00_0000` on boot if valid), computes the EWS4 response,
//! transmits it on FlexRay Slot `103.0.4` (`MB[29]`), and authorizes `ChassisState`.

use crate::chassis;
use crate::flexray;
use crate::regs::*;

/// Standard FIPS-197 AES S-box (256 bytes in `.rodata`).
static SBOX: [u8; 256] = [
    0x63, 0x7C, 0x77, 0x7B, 0xF2, 0x6B, 0x6F, 0xC5, 0x30, 0x01, 0x67, 0x2B, 0xFE, 0xD7, 0xAB, 0x76,
    0xCA, 0x82, 0xC9, 0x7D, 0xFA, 0x59, 0x47, 0xF0, 0xAD, 0xD4, 0xA2, 0xAF, 0x9C, 0xA4, 0x72, 0xC0,
    0xB7, 0xFD, 0x93, 0x26, 0x36, 0x3F, 0xF7, 0xCC, 0x34, 0xA5, 0xE5, 0xF1, 0x71, 0xD8, 0x31, 0x15,
    0x04, 0xC7, 0x23, 0xC3, 0x18, 0x96, 0x05, 0x9A, 0x07, 0x12, 0x80, 0xE2, 0xEB, 0x27, 0xB2, 0x75,
    0x09, 0x83, 0x2C, 0x1A, 0x1B, 0x6E, 0x5A, 0xA0, 0x52, 0x3B, 0xD6, 0xB3, 0x29, 0xE3, 0x2F, 0x84,
    0x53, 0xD1, 0x00, 0xED, 0x20, 0xFC, 0xB1, 0x5B, 0x6A, 0xCB, 0xBE, 0x39, 0x4A, 0x4C, 0x58, 0xCF,
    0xD0, 0xEF, 0xAA, 0xFB, 0x43, 0x4D, 0x33, 0x85, 0x45, 0xF9, 0x02, 0x7F, 0x50, 0x3C, 0x9F, 0xA8,
    0x51, 0xA3, 0x40, 0x8F, 0x92, 0x9D, 0x38, 0xF5, 0xBC, 0xB6, 0xDA, 0x21, 0x10, 0xFF, 0xF3, 0xD2,
    0xCD, 0x0C, 0x13, 0xEC, 0x5F, 0x97, 0x44, 0x17, 0xC4, 0xA7, 0x7E, 0x3D, 0x64, 0x5D, 0x19, 0x73,
    0x60, 0x81, 0x4F, 0xDC, 0x22, 0x2A, 0x90, 0x88, 0x46, 0xEE, 0xB8, 0x14, 0xDE, 0x5E, 0x0B, 0xDB,
    0xE0, 0x32, 0x3A, 0x0A, 0x49, 0x06, 0x24, 0x5C, 0xC2, 0xD3, 0xAC, 0x62, 0x91, 0x95, 0xE4, 0x79,
    0xE7, 0xC8, 0x37, 0x6D, 0x8D, 0xD5, 0x4E, 0xA9, 0x6C, 0x56, 0xF4, 0xEA, 0x65, 0x7A, 0xAE, 0x08,
    0xBA, 0x78, 0x25, 0x2E, 0x1C, 0xA6, 0xB4, 0xC6, 0xE8, 0xDD, 0x74, 0x1F, 0x4B, 0xBD, 0x8B, 0x8A,
    0x70, 0x3E, 0xB5, 0x66, 0x48, 0x03, 0xF6, 0x0E, 0x61, 0x35, 0x57, 0xB9, 0x86, 0xC1, 0x1D, 0x9E,
    0xE1, 0xF8, 0x98, 0x11, 0x69, 0xD9, 0x8E, 0x94, 0x9B, 0x1E, 0x87, 0xE9, 0xCE, 0x55, 0x28, 0xDF,
    0x8C, 0xA1, 0x89, 0x0D, 0xBF, 0xE6, 0x42, 0x68, 0x41, 0x99, 0x2D, 0x0F, 0xB0, 0x54, 0xBB, 0x16,
];

#[inline(always)]
fn xtime(x: u8) -> u8 {
    let hi = x & 0x80;
    let sh = x << 1;
    if hi != 0 {
        sh ^ 0x1B
    } else {
        sh
    }
}

/// FIPS-197 AES-128 single-block encryption (`16-byte` key, in-place `16-byte` state).
pub fn aes128_encrypt_block(key: &[u8; 16], block: &mut [u8; 16]) {
    let mut rk = [0u8; 176];

    // Copy original 16-byte key into round key 0
    let mut i: usize = 0;
    while i < 16 {
        rk[i] = key[i];
        i += 1;
    }

    // Expand key schedule (words 4..43 -> bytes 16..175)
    let mut rcon: u8 = 0x01;
    let mut pos: usize = 16;
    while pos < 176 {
        let mut t0 = rk[pos - 4];
        let mut t1 = rk[pos - 3];
        let mut t2 = rk[pos - 2];
        let mut t3 = rk[pos - 1];

        if (pos & 15) == 0 {
            let tmp = t0;
            t0 = SBOX[t1 as usize] ^ rcon;
            t1 = SBOX[t2 as usize];
            t2 = SBOX[t3 as usize];
            t3 = SBOX[tmp as usize];
            rcon = xtime(rcon);
        }

        rk[pos] = rk[pos - 16] ^ t0;
        rk[pos + 1] = rk[pos - 15] ^ t1;
        rk[pos + 2] = rk[pos - 14] ^ t2;
        rk[pos + 3] = rk[pos - 13] ^ t3;
        pos += 4;
    }

    // Initial AddRoundKey (round 0)
    i = 0;
    while i < 16 {
        block[i] ^= rk[i];
        i += 1;
    }

    // Rounds 1..=10
    let mut round: usize = 1;
    while round <= 10 {
        // SubBytes
        i = 0;
        while i < 16 {
            block[i] = SBOX[block[i] as usize];
            i += 1;
        }

        // ShiftRows (column-major 4x4 state)
        // Row 1: left by 1 (indices 1, 5, 9, 13)
        let tmp1 = block[1];
        block[1] = block[5];
        block[5] = block[9];
        block[9] = block[13];
        block[13] = tmp1;

        // Row 2: left by 2 (indices 2, 6, 10, 14)
        let tmp2a = block[2];
        let tmp2b = block[6];
        block[2] = block[10];
        block[6] = block[14];
        block[10] = tmp2a;
        block[14] = tmp2b;

        // Row 3: left by 3 / right by 1 (indices 3, 7, 11, 15)
        let tmp3 = block[15];
        block[15] = block[11];
        block[11] = block[7];
        block[7] = block[3];
        block[3] = tmp3;

        // MixColumns (rounds 1..=9 only)
        if round < 10 {
            let mut col: usize = 0;
            while col < 4 {
                let b = col * 4;
                let a0 = block[b];
                let a1 = block[b + 1];
                let a2 = block[b + 2];
                let a3 = block[b + 3];
                let t = a0 ^ a1 ^ a2 ^ a3;
                block[b] = a0 ^ t ^ xtime(a0 ^ a1);
                block[b + 1] = a1 ^ t ^ xtime(a1 ^ a2);
                block[b + 2] = a2 ^ t ^ xtime(a2 ^ a3);
                block[b + 3] = a3 ^ t ^ xtime(a3 ^ a0);
                col += 1;
            }
        }

        // AddRoundKey
        let rk_off = round * 16;
        i = 0;
        while i < 16 {
            block[i] ^= rk[rk_off + i];
            i += 1;
        }

        round += 1;
    }
}

/// Initialize `DFLASH_ISN_MIRROR` (`0xD001_CA40`) on boot from TC1797 `DFLASH` (`0xAF00_0000`)
/// if `DFLASH` holds a non-zero, non-0xFF 16-byte ISN; otherwise zero the mirror.
pub fn ews4_init() {
    let mut all_zero = true;
    let mut all_ff = true;
    let mut buf = [0u8; 16];

    let mut i: usize = 0;
    while i < 16 {
        let v = rd8(ADDR_DFLASH_BASE + (i as u32));
        buf[i] = v;
        if v != 0x00 {
            all_zero = false;
        }
        if v != 0xFF {
            all_ff = false;
        }
        i += 1;
    }

    i = 0;
    if !all_zero && !all_ff {
        while i < 16 {
            wr8(ADDR_DFLASH_ISN_MIRROR + (i as u32), buf[i]);
            i += 1;
        }
    } else {
        while i < 16 {
            wr8(ADDR_DFLASH_ISN_MIRROR + (i as u32), 0);
            i += 1;
        }
    }
}

#[inline(always)]
fn put_le32(dst: &mut [u8; 16], off: usize, val: u32) {
    dst[off] = (val & 0xFF) as u8;
    dst[off + 1] = ((val >> 8) & 0xFF) as u8;
    dst[off + 2] = ((val >> 16) & 0xFF) as u8;
    dst[off + 3] = ((val >> 24) & 0xFF) as u8;
}

#[inline(always)]
fn get_le32(src: &[u8; 16], off: usize) -> u32 {
    (src[off] as u32)
        | ((src[off + 1] as u32) << 8)
        | ((src[off + 2] as u32) << 16)
        | ((src[off + 3] as u32) << 24)
}

/// Process an 8-byte `FEM_BODY` EWS4 challenge (`Slot 103.1.4`) using the 16-byte ISN
/// at `DFLASH_ISN_MIRROR` (`0xD001_CA40`).
///
/// - Builds `[chal_lo, chal_hi, chal_lo ^ 0xA55A_5AA5, chal_hi ^ 0x5AA5_A55A]`
/// - Encrypts with FIPS-197 AES-128
/// - Stores `resp_lo`/`resp_hi` into `ChassisState`, transmits on FlexRay Slot `103.0.4`,
///   sets `ews4_authorized = 1`, and returns `resp_lo` (`0` if ISN is blank/all-zero).
#[no_mangle]
pub extern "C" fn rust_ews4_process_challenge(chal_lo: u32, chal_hi: u32) -> u32 {
    let mut isn = [0u8; 16];
    let mut all_zero = true;
    let mut all_ff = true;

    let mut i: usize = 0;
    while i < 16 {
        let b = rd8(ADDR_DFLASH_ISN_MIRROR + (i as u32));
        isn[i] = b;
        if b != 0x00 {
            all_zero = false;
        }
        if b != 0xFF {
            all_ff = false;
        }
        i += 1;
    }

    if all_zero || all_ff {
        chassis::set_ews4_result(0, 0, 0);
        return 0;
    }

    let mut block = [0u8; 16];
    put_le32(&mut block, 0, chal_lo);
    put_le32(&mut block, 4, chal_hi);
    put_le32(&mut block, 8, chal_lo ^ 0xA55A_5AA5);
    put_le32(&mut block, 12, chal_hi ^ 0x5AA5_A55A);

    aes128_encrypt_block(&isn, &mut block);

    let resp_lo = get_le32(&block, 0);
    let resp_hi = get_le32(&block, 4);

    chassis::set_ews4_result(1, resp_lo, resp_hi);
    flexray::flexray_tx_slot103(resp_lo, resp_hi);

    resp_lo
}
