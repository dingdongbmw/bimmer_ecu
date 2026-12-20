#!/usr/bin/env python3
"""
Hardware-Formatted PSdZData SWE & 4 MB Bench Flash Packager for the Drop-In Rust TC1797 DME.

Generates `/media/stan/data/toopo.ai/vast_opencode/task_26_artifacts/flash_package/`:
  1. `swfl_00001bc9.bin.029_150_001` (3,407,360 B = 0x33FE00) — 100% pure Rust TC1797 program SWE
  2. `swfl_00001bc9.xml.029_150_001` — PSdZData SWE XML manifest with verified CRC-16/ARC checksums
  3. `rust_dme_bench_4mb.bin`        (4,194,304 B = 0x400000) — combined bench-flashable PFLASH:
       stock `btld_000018ff` + Rust `swfl_00001bc9` + stock `swfl_00001ce7` (BTLD/CAL 100% untouched!)
  4. `FLASH_README.md`               — hardware packaging guide, hashes, TPROT/RSA-1024 notes & safety warning

Usage:
    /media/stan/data/toopo.ai/vast_opencode/.venv/bin/python \
        /media/stan/data/toopo.ai/vast_opencode/task_26_artifacts/package_rust_swe.py
"""

from __future__ import annotations

import hashlib
import re
import struct
import sys
import zlib
from pathlib import Path
from typing import Dict, List, Tuple

ROOT = Path("/media/stan/data/toopo.ai/vast_opencode")
sys.path.insert(0, str(ROOT / "task_29_artifacts"))
import mevd1729_checksum as mevd_csum  # noqa: E402
STOCK_FW_DIR = ROOT / "task_19_artifacts" / "firmware"
RUST_BIN_PATH = ROOT / "task_25_artifacts" / "rust_dme_tc1797" / "build" / "rust_dme_tc1797.bin"
OUT_DIR = ROOT / "task_26_artifacts" / "flash_package"

STOCK_BTLD_BIN = STOCK_FW_DIR / "btld_000018ff.bin.001_049_002"
STOCK_BTLD_XML = STOCK_FW_DIR / "btld_000018ff.xml.001_049_002"
STOCK_CAL_BIN = STOCK_FW_DIR / "swfl_00001ce7.bin.029_150_007"
STOCK_CAL_XML = STOCK_FW_DIR / "swfl_00001ce7.xml.029_150_007"
STOCK_PROG_BIN = STOCK_FW_DIR / "swfl_00001bc9.bin.029_150_001"
STOCK_PROG_XML = STOCK_FW_DIR / "swfl_00001bc9.xml.029_150_001"

PFLASH_BASE = 0x80000000
PFLASH_SIZE = 0x400000  # 4,194,304 B
SWFL_PROG_SIZE = 0x33FE00  # 3,407,360 B


# ---------------------------------------------------------------------------
# Verified PSdZData SWE Segment Checksum Algorithm: CRC-16/ARC (IBM / LHA)
#   Polynomial : 0x8005 (reflected 0xA001)
#   Init       : 0x0000
#   RefIn      : True
#   RefOut     : True
#   XorOut     : 0x0000
# ---------------------------------------------------------------------------


def _make_crc16_arc_table() -> List[int]:
    tbl: List[int] = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c >> 1) ^ 0xA001) if (c & 1) else (c >> 1)
        tbl.append(c)
    return tbl


_CRC16_ARC_TABLE = _make_crc16_arc_table()


def crc16_arc(data: bytes) -> int:
    crc = 0x0000
    tbl = _CRC16_ARC_TABLE
    for b in data:
        crc = (crc >> 8) ^ tbl[(crc ^ b) & 0xFF]
    return crc


def sha256_hex(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def verify_stock_checksums() -> List[Tuple[str, int, int]]:
    """Empirically verify CRC-16/ARC against all 8 segments of stock BTLD, CAL, and PROG SWEs."""
    btld = STOCK_BTLD_BIN.read_bytes()
    cal = STOCK_CAL_BIN.read_bytes()
    prog = STOCK_PROG_BIN.read_bytes()

    checks: List[Tuple[str, bytes, int]] = [
        ("btld_000018ff seg1 (0x80000000..0x8000FBFF)", btld[0x000000:0x00FC00], 0x70FE),
        ("btld_000018ff seg2 (0x8000FD00..0x8000FFFF)", btld[0x00FC00:0x00FF00], 0xA697),
        ("swfl_00001ce7 seg1 (0x80180000..0x801FFBFF)", cal[0x000000:0x07FC00], 0xA36F),
        ("swfl_00001ce7 seg2 (0x801FFD00..0x801FFFFF)", cal[0x07FC00:0x07FF00], 0x9B3B),
        ("swfl_00001bc9 seg1 (0x80020000..0x8017FBFF)", prog[0x000000:0x15FC00], 0xEEB6),
        ("swfl_00001bc9 seg2 (0x8017FD00..0x8017FFFF)", prog[0x15FC00:0x15FF00], 0x201F),
        ("swfl_00001bc9 seg3 (0x80220000..0x803FFBFF)", prog[0x15FF00:0x33FB00], 0x0B9F),
        ("swfl_00001bc9 seg4 (0x803FFD00..0x803FFFFF)", prog[0x33FB00:0x33FE00], 0x10B5),
    ]

    results: List[Tuple[str, int, int]] = []
    for label, seg, expected in checks:
        got = crc16_arc(seg)
        if got != expected:
            raise AssertionError(
                f"CRC-16/ARC mismatch on {label}: got 0x{got:04X}, expected 0x{expected:04X}"
            )
        results.append((label, got, expected))
    return results


# ---------------------------------------------------------------------------
# SWE Segment Builders
# ---------------------------------------------------------------------------


def build_swe_description_table() -> Tuple[bytes, int]:
    """
    Build Segment 4 (0x0300 B -> Target 0x803FFD00..0x803FFFFF):
      +0x000..+0x007 : SWFL SGBMID = 08 00 00 1B C9 1D 96 01 (swfl_00001bc9-029.150.001)
      +0x008..+0x08B : 132-byte zeroed signature block (4B hdr + 128B RSA-1024 slot = UNSIGNED)
      +0x08C..       : Development info field (length-prefixed, BTLD ref + ASCII RUST-DME-TC1797-N20B20O0)
      remainder      : 0xC3 padding (matching stock MEVD17.2.9 layout)
    """
    buf = bytearray(b"\xC3" * 0x0300)

    # 8-byte SGBMID at 0x803FFD00
    sgbmid = bytes.fromhex("0800001BC91D9601")
    buf[0x000:0x008] = sgbmid

    # 132-byte unsigned signature block at 0x803FFD08..0x803FFD8B (all 0x00)
    buf[0x008:0x08C] = b"\x00" * 0x84

    # Development info field at 0x803FFD8C (matching BMW SWE-Generator structure):
    #   [len_byte] [num_refs=0x01] [8B BTLD ref] [ASCII dev info] [\x00\x00]
    btld_ref = bytes.fromhex("06000018FF013102")
    ascii_info = b"#MEVD17.2.9#C1#PST##RUST-DME-TC1797-N20B20O0\x00\x00"
    dev_payload = bytes([0x01]) + btld_ref + ascii_info
    dev_field = bytes([len(dev_payload)]) + dev_payload
    assert 0x08C + len(dev_field) <= 0x0300, "Dev info field overflows Segment 4"
    buf[0x08C : 0x08C + len(dev_field)] = dev_field

    end_addr = 0x803FFD00 + 0x08C + len(dev_field) - 1
    return bytes(buf), end_addr


def build_rust_swfl_prog(rust_pflash: bytes) -> Tuple[bytes, Dict[str, Tuple[int, int, int, int, int]], int]:
    """
    Build `swfl_00001bc9.bin.029_150_001` (exact 3,407,360 B = 0x33FE00) purely from
    `rust_dme_tc1797.bin` (ZERO Bosch proprietary bytes).
    """
    if len(rust_pflash) != PFLASH_SIZE:
        raise ValueError(f"Expected 4 MB rust_dme_tc1797.bin, got {len(rust_pflash)} B")

    seg1_buf = bytearray(rust_pflash[0x020000:0x17FC00])  # 0x15FC00 B -> 0x80020000..0x8017FBFF
    seg2 = b"\xC3" * 0x0300                             # 0x000300 B -> 0x8017FD00..0x8017FFFF
    seg3_buf = bytearray(rust_pflash[0x220000:0x3FFC00])  # 0x1DFC00 B -> 0x80220000..0x803FFBFF
    seg4, desc_end_addr = build_swe_description_table()  # 0x000300 B -> 0x803FFD00..0x803FFFFF

    # Embed native Bosch MEVD17.2.9 ASW0 (0x40) & ASW1 (0x50) 512-byte block headers
    # (Rust .text starts at 0x80020200, so 0x80020000..0x800201FF & 0x80220000..0x802201FF are free)
    hdr_asw0, hdr_asw1 = mevd_csum.build_rust_asw_block_headers(asw0_entry_addr=0x800F7F3E)
    seg1_buf[0x000000:0x000200] = hdr_asw0
    seg3_buf[0x000000:0x000200] = hdr_asw1

    # Pre-compute valid standalone SUM16+LAST32 comp words at end of seg1 & seg3
    struct.pack_into("<I", seg1_buf, len(seg1_buf) - 4, mevd_csum.solve_sum16_last32_comp(seg1_buf[:-4]))
    struct.pack_into("<I", seg3_buf, len(seg3_buf) - 4, mevd_csum.solve_sum16_last32_comp(seg3_buf[:-4]))

    seg1 = bytes(seg1_buf)
    seg3 = bytes(seg3_buf)

    assert len(seg1) == 0x15FC00
    assert len(seg2) == 0x000300
    assert len(seg3) == 0x1DFC00
    assert len(seg4) == 0x000300

    swfl_bin = seg1 + seg2 + seg3 + seg4
    assert len(swfl_bin) == SWFL_PROG_SIZE

    seg_meta: Dict[str, Tuple[int, int, int, int, int]] = {
        # name: (src_start, src_end, tgt_start, tgt_end, crc16)
        "swfl_00001bc9_80020000": (0x000000, 0x15FBFF, 0x80020000, 0x8017FBFF, crc16_arc(seg1)),
        "swfl_00001bc9_8017FD00": (0x15FC00, 0x15FEFF, 0x8017FD00, 0x8017FFFF, crc16_arc(seg2)),
        "swfl_00001bc9_80220000": (0x15FF00, 0x33FAFF, 0x80220000, 0x803FFBFF, crc16_arc(seg3)),
        "swfl_00001bc9_803FFD00": (0x33FB00, 0x33FDFF, 0x803FFD00, 0x803FFFFF, crc16_arc(seg4)),
    }
    return swfl_bin, seg_meta, desc_end_addr


def build_rust_swfl_xml(
    seg_meta: Dict[str, Tuple[int, int, int, int, int]],
    desc_end_addr: int,
    carb9_cvn: int,
) -> str:
    """
    Clone stock `swfl_00001bc9.xml.029_150_001` and update:
      - Description & Tool metadata (`RUST-DME-TC1797-N20B20O0`, `SignatureStatus=UNSIGNED`)
      - `SWEDescriptionTableEndAddress`
      - `SignatureStatus` -> `UNSIGNED`
      - `CARB9CVN`
      - All 4 segment `<CHECKSUM>` tags using verified CRC-16/ARC
    """
    xml = STOCK_PROG_XML.read_text(encoding="utf-8")

    # Update <DESC>
    new_desc = (
        "<DESC>\n"
        "      <p>Ersteller: Open-Source Rust TC1797 DME Project\n"
        "        <br>Abteilung: RUST-DME-TC1797 (Drop-In MEVD17.2.9 Program SWE)</br>\n"
        "        <br>$DIF_Ref1: btld-000018ff-001.049.002</br>\n"
        "        <br>$DIF_Bordnetzteilnehmer: MEVD17.2.9</br>\n"
        "        <br>$DIF_Musterstand: C1</br>\n"
        "        <br>$DIF_SweArt: PST</br>\n"
        "        <br>$DIF_VARIANTE: RUST-DME-TC1797-N20B20O0</br>\n"
        "        <br>$DIF_Entwickler_Kommentar: RUST-DME-TC1797-N20B20O0 | SignatureStatus=UNSIGNED (requires TPROT/bench-unlock)</br>\n"
        "      </p>\n"
        "    </DESC>"
    )
    xml, n = re.subn(r"<DESC>.*?</DESC>", new_desc, xml, count=1, flags=re.DOTALL)
    assert n == 1, "Failed to replace <DESC>"

    # Update <TOOL>
    xml, n = re.subn(
        r"<TOOL>.*?</TOOL>",
        "<TOOL>SWE packaged by task_26_artifacts/package_rust_swe.py (RUST-DME-TC1797, CRC-16/ARC verified, UNSIGNED)\n</TOOL>",
        xml,
        count=1,
        flags=re.DOTALL,
    )
    assert n == 1, "Failed to replace <TOOL>"

    # Update SWEDescriptionTableEndAddress
    xml, n = re.subn(
        r"(<SHORT-NAME>SWEDescriptionTableEndAddress</SHORT-NAME>\s*</SDG-CAPTION>\s*<SD SI=\"TARGET-START-ADDRESS\">)[0-9A-Fa-f]+(</SD>)",
        rf"\g<1>{desc_end_addr:08X}\g<2>",
        xml,
        count=1,
    )
    assert n == 1, "Failed to update SWEDescriptionTableEndAddress"

    # Update SignatureStatus -> UNSIGNED
    xml, n = re.subn(
        r'<SD SI="SignatureStatus">SIGNED</SD>',
        '<SD SI="SignatureStatus">UNSIGNED</SD>',
        xml,
        count=1,
    )
    assert n == 1, "Failed to update SignatureStatus"

    # Update CARB9CVN
    xml, n = re.subn(
        r"(<SHORT-NAME>CARB9CVN</SHORT-NAME>\s*</SDG-CAPTION>\s*<SD>)[0-9A-Fa-f]+(</SD>)",
        rf"\g<1>{carb9_cvn:08X}\g<2>",
        xml,
        count=1,
    )
    assert n == 1, "Failed to update CARB9CVN"

    # Update each segment <CHECKSUM>
    for seg_name, (_ss, _se, _ts, _te, csum) in seg_meta.items():
        pattern = (
            rf"(<SHORT-NAME>{re.escape(seg_name)}</SHORT-NAME>.*?<CHECKSUM>)"
            r"[0-9A-Fa-f]+"
            r"(</CHECKSUM>)"
        )
        xml, n = re.subn(pattern, rf"\g<1>{csum:04X}\g<2>", xml, count=1, flags=re.DOTALL)
        assert n == 1, f"Failed to update checksum for {seg_name}"

    return xml


def build_bench_4mb_image(
    stock_btld: bytes,
    rust_swfl_prog: bytes,
    stock_cal: bytes,
) -> bytes:
    """
    Assemble the 4 MB (4,194,304 B) combined bench-flashable PFLASH image:
      - 0x80000000..0x8000FFFF : stock `btld_000018ff.bin.001_049_002` (untouched!)
      - 0x80020000..0x8017FFFF : Rust `swfl_00001bc9.bin.029_150_001` Seg 1 & Seg 2
      - 0x80180000..0x801FFFFF : stock `swfl_00001ce7.bin.029_150_007` (untouched!)
      - 0x80220000..0x803FFFFF : Rust `swfl_00001bc9.bin.029_150_001` Seg 3 & Seg 4
    All unmapped inter-segment gaps (e.g. 0x8000FC00..0x8000FCFF, 0x80010000..0x8001FFFF,
    0x8017FC00..0x8017FCFF, 0x801FFC00..0x801FFCFF, 0x80200000..0x8021FFFF,
    0x803FFC00..0x803FFCFF) stay 0xFF (erased TriCore PFLASH).
    """
    img = bytearray(b"\xFF" * PFLASH_SIZE)

    # 1. Stock BTLD (btld_000018ff.bin.001_049_002)
    img[0x000000:0x00FC00] = stock_btld[0x000000:0x00FC00]
    img[0x00FD00:0x010000] = stock_btld[0x00FC00:0x00FF00]

    # 2. Rust SWFL_PROG (swfl_00001bc9.bin.029_150_001)
    img[0x020000:0x17FC00] = rust_swfl_prog[0x000000:0x15FC00]
    img[0x17FD00:0x180000] = rust_swfl_prog[0x15FC00:0x15FF00]
    img[0x220000:0x3FFC00] = rust_swfl_prog[0x15FF00:0x33FB00]
    img[0x3FFD00:0x400000] = rust_swfl_prog[0x33FB00:0x33FE00]

    # 3. Stock SWFL_CAL (swfl_00001ce7.bin.029_150_007)
    img[0x180000:0x1FFC00] = stock_cal[0x000000:0x07FC00]
    img[0x1FFD00:0x200000] = stock_cal[0x07FC00:0x07FF00]

    # 4. Populate 0xDEADBEEF validity pages and fix ASW0/ASW1 chain links & Bosch checksums
    #    (stock CB 0x30 and CAL 0x60 remain 100% byte-for-byte untouched!)
    for voff in (0x00FC00, 0x17FC00, 0x3FFC00, 0x1FFC00):
        struct.pack_into("<I", img, voff, mevd_csum.VALIDITY_MAGIC)

    fixed_img = mevd_csum.fix_pflash(
        img, block_ids={0x40, 0x50}, fix_validity=True, fix_links=True
    )
    rep = mevd_csum.verify_pflash(fixed_img)
    if not rep.all_ok:
        raise AssertionError(
            f"Combined 4 MB bench image failed Bosch checksum verification:\n"
            f"{mevd_csum.format_report(rep)}"
        )

    assert len(fixed_img) == PFLASH_SIZE

    # Sanity-check SWE identity markers and SGBD index in combined image
    assert fixed_img[0x00FD00:0x00FD08] == bytes.fromhex("06000018FF013102"), "BTLD SGBMID mismatch"
    assert fixed_img[0x1CF949:0x1CF94C] == bytes.fromhex("0F1810"), "SGBD index mismatch"
    assert fixed_img[0x1FFD00:0x1FFD08] == bytes.fromhex("0800001CE71D9607"), "SWFL_CAL SGBMID mismatch"
    assert fixed_img[0x3FFD00:0x3FFD08] == bytes.fromhex("0800001BC91D9601"), "SWFL_PROG SGBMID mismatch"

    return fixed_img


def build_flash_readme(
    stock_checks: List[Tuple[str, int, int]],
    seg_meta: Dict[str, Tuple[int, int, int, int, int]],
    hashes: Dict[str, Tuple[int, str]],
    desc_end_addr: int,
) -> str:
    seg_rows = "\n".join(
        f"| `{name}` | `0x{ss:06X}..0x{se:06X}` | `0x{ts:08X}..0x{te:08X}` | `{se - ss + 1:,}` (`0x{se - ss + 1:X}`) | `0x{csum:04X}` |"
        for name, (ss, se, ts, te, csum) in seg_meta.items()
    )
    stock_rows = "\n".join(
        f"| {label} | `0x{got:04X}` | `0x{exp:04X}` | MATCH |"
        for label, got, exp in stock_checks
    )
    hash_rows = "\n".join(
        f"| `{fname}` | `{sz:,}` (`0x{sz:X}`) | `{h}` |"
        for fname, (sz, h) in hashes.items()
    )

    return f"""# Rust TC1797 DME Hardware Flash Package (`MEVD17.2.9` / N20B20O0)

> **CRITICAL SAFETY WARNING — BENCH / EMULATION ONLY**
>
> **DO NOT FLASH THIS FIRMWARE TO A REAL ROAD VEHICLE!**
> This package is an experimental open-source `no_std` Rust TC1797 drop-in DME program SWE
> validated in Unicorn TC1797 emulation and the 31-ECU N20 physics fleet. Real-hardware
> Infineon TriCore peripheral drivers (angle-synchronous crank/cam ISR, injector peak-and-hold
> staging, ignition coil dwell, knock windowing, ETC H-bridge dual-potentiometer plausibility,
> Level-2 torque/watchdog safety monitors, and Bosch TPROT/EWS immobilizer handshakes) are NOT
> yet dyno-validated. Do **NOT** install on a road-going vehicle until every item in
> `docs/rust_dme_vs_bosch_coverage.md` is implemented and dyno-validated!

---

## 1. File Disposition (What Stays Stock vs. What Changes)

This drop-in replacement modifies **ONLY ONE SWE** (`swfl_00001bc9`, the program/ASW flash block)
and leaves all 3 other DME software/coding units **100% untouched**:

| Unit | File / Identifier | Status | TC1797 PFLASH Range |
| :--- | :--- | :--- | :--- |
| **Bootloader (`BTLD`)** | `btld_000018ff` (`001_049_002`) | **100% UNTOUCHED (Stock)** | `0x80000000..0x8000FFFF` |
| **Calibration (`SWFL_CAL`)** | `swfl_00001ce7` (`029_150_007`) | **100% UNTOUCHED (Stock)** | `0x80180000..0x801FFFFF` |
| **Coding (`CAFD`)** | `cafd_*` (VO/FDL coding) | **100% UNTOUCHED (Stock)** | EEPROM / DFLASH |
| **Program (`SWFL_PROG`)** | `swfl_00001bc9` (`029_150_001`) | **REPLACED (100% Pure Rust TC1797)** | `0x80020000..0x8017FFFF`, `0x80220000..0x803FFFFF` |

* `swfl_00001bc9.bin.029_150_001` contains **ZERO Bosch proprietary code** — it is sliced
  exclusively from our `no_std` Rust build (`task_25_artifacts/rust_dme_tc1797/build/rust_dme_tc1797.bin`)
  plus our unsigned SWE description header and `0xC3` padding.
* `rust_dme_bench_4mb.bin` is a local 4 MB (`4,194,304 B`) combined bench-flashable PFLASH image
  (stock `btld_000018ff` + Rust `swfl_00001bc9` + stock `swfl_00001ce7`) generated on disk and
  **gitignored** so no stock Bosch `BTLD`/`CAL` bytes are committed to git.

---

## 2. Package Artifacts & SHA-256 Hashes

| File | Size (Bytes) | SHA-256 |
| :--- | :---: | :--- |
{hash_rows}

---

## 3. Verified `<CHECKSUM>` Algorithm (`CRC-16/ARC`)

Empirically verified against all 8 segments across stock `btld_000018ff`, `swfl_00001ce7`, and `swfl_00001bc9`:

* **Algorithm**: `CRC-16/ARC` (also known as `CRC-16/IBM` / `CRC-16/LHA`)
* **Parameters**: `poly = 0x8005` (reflected `0xA001`), `init = 0x0000`, `refin = True`, `refout = True`, `xorout = 0x0000`

| Stock Segment Verified | Computed | XML `<CHECKSUM>` | Status |
| :--- | :---: | :---: | :---: |
{stock_rows}

---

## 4. `swfl_00001bc9.bin.029_150_001` Segment Map

Total size: **`3,407,360 B` (`0x33FE00`)** — matches stock `swfl_00001bc9` byte-for-byte in layout.

| Segment Name | Source Offset | Target TC1797 PFLASH | Length (Bytes) | Verified `CRC-16/ARC` |
| :--- | :---: | :---: | :---: | :---: |
{seg_rows}

### Segment 4 (`0x803FFD00..0x803FFFFF`) SWE Description Table
* `0x803FFD00..0x803FFD07`: `SWFL` SGBMID = `08 00 00 1B C9 1D 96 01` (`swfl_00001bc9-029.150.001`)
* `0x803FFD08..0x803FFD8B`: 132-byte signature block = **all `0x00` (`UNSIGNED`)**
* `0x803FFD8C..0x{desc_end_addr:08X}`: Development info referencing `btld-000018ff-001.049.002` + ASCII `RUST-DME-TC1797-N20B20O0`
* Remainder to `0x803FFFFF`: `0xC3` padding (matching stock MEVD17.2.9 layout)

---

## 5. RSA-1024 Signature & Bosch TPROT Notice

* Stock `btld_000018ff` (`001_049_002`) enforces **RSA-1024 + MD5** cryptographic signature verification
  (`SignatureKeyLength=1024`, `SignatureHashMode=MD5`, `SignatureMode=rsa`, `SignatureByteOrder=INTEL`)
  over `SignatureSegment1` (`0x80020000..0x8017FBFF`) and `SignatureSegment2` (`0x80220000..0x803FFBFF`),
  combined with **Bosch TPROT (Tuning Protection)**.
* Because our Rust `swfl_00001bc9` is **UNSIGNED** (`SignatureStatus=UNSIGNED`, signature block zeroed),
  an **unmodified stock `BTLD` will reject it over OBD-II / E-Sys UDS flashing** (NRC during
  `RoutineControl 0x31 01 02 02` checkMemory / signature verification).
* Flashing onto physical bench TC1797 hardware therefore requires one of:
  1. **TriCore BSL / Service-Mode Bench Flash** (e.g., Infineon Boot Strap Loader / bench tool writing
     `rust_dme_bench_4mb.bin` directly to PFLASH with TPROT/signature check bypassed), **or**
  2. **Bench-unlocked `BTLD`** (with RSA-1024 signature check patched on the bench) before loading
     `swfl_00001bc9.bin.029_150_001` + `swfl_00001bc9.xml.029_150_001` via E-Sys/PSdZData.

---

## 6. Reproducing & Verifying in Unicorn / 31-ECU Fleet

```bash
# 1. Regenerate flash package
/media/stan/data/toopo.ai/vast_opencode/.venv/bin/python \\
    /media/stan/data/toopo.ai/vast_opencode/task_26_artifacts/package_rust_swe.py

# 2. Unicorn TC1797 self-test on combined 4 MB bench image (stock BTLD + Rust SWFL_PROG + stock SWFL_CAL)
/media/stan/data/toopo.ai/vast_opencode/.venv/bin/python \\
    /media/stan/data/toopo.ai/vast_opencode/task_25_artifacts/rust_dme_runner.py \\
    --firmware /media/stan/data/toopo.ai/vast_opencode/task_26_artifacts/flash_package/rust_dme_bench_4mb.bin \\
    --self-test

# 3. Full 31-ECU N20 fleet self-test with 0 DTCs
/media/stan/data/toopo.ai/vast_opencode/.venv/bin/python \\
    /media/stan/data/toopo.ai/vast_opencode/task_25_artifacts/launch_n20_rust_dme_fleet.py \\
    --self-test --dme-mode rust \\
    --rust-firmware /media/stan/data/toopo.ai/vast_opencode/task_26_artifacts/flash_package/rust_dme_bench_4mb.bin \\
    --engine-port 17907 --base-port 18300 --hsfz-port 16805 --udp-port 16815
```
"""


def main() -> int:
    print("=== [1] Verifying PSdZData <CHECKSUM> Algorithm (CRC-16/ARC) Against Stock SWEs ===")
    stock_checks = verify_stock_checksums()
    for label, got, exp in stock_checks:
        print(f"  [PASS] {label}: 0x{got:04X} == 0x{exp:04X}")

    print("\n=== [2] Building Pure-Rust swfl_00001bc9.bin.029_150_001 & XML Manifest ===")
    rust_pflash = RUST_BIN_PATH.read_bytes()
    swfl_bin, seg_meta, desc_end_addr = build_rust_swfl_prog(rust_pflash)
    carb9_cvn = zlib.crc32(swfl_bin[0x000000:0x15FC00] + swfl_bin[0x15FF00:0x33FB00]) & 0xFFFFFFFF
    swfl_xml = build_rust_swfl_xml(seg_meta, desc_end_addr, carb9_cvn)

    for seg_name, (ss, se, ts, te, csum) in seg_meta.items():
        print(
            f"  {seg_name}: src=0x{ss:06X}..0x{se:06X} -> tgt=0x{ts:08X}..0x{te:08X} "
            f"({se - ss + 1:,} B) CRC-16/ARC=0x{csum:04X}"
        )

    print("\n=== [3] Assembling Combined 4 MB Bench Image (Stock BTLD + Rust PROG + Stock CAL) ===")
    stock_btld = STOCK_BTLD_BIN.read_bytes()
    stock_cal = STOCK_CAL_BIN.read_bytes()
    bench_4mb = build_bench_4mb_image(stock_btld, swfl_bin, stock_cal)

    # Write outputs
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    out_swfl_bin = OUT_DIR / "swfl_00001bc9.bin.029_150_001"
    out_swfl_xml = OUT_DIR / "swfl_00001bc9.xml.029_150_001"
    out_bench_bin = OUT_DIR / "rust_dme_bench_4mb.bin"
    out_readme = OUT_DIR / "FLASH_README.md"

    out_swfl_bin.write_bytes(swfl_bin)
    out_swfl_xml.write_text(swfl_xml, encoding="utf-8")
    out_bench_bin.write_bytes(bench_4mb)

    hashes: Dict[str, Tuple[int, str]] = {
        out_swfl_bin.name: (len(swfl_bin), sha256_hex(swfl_bin)),
        out_swfl_xml.name: (len(swfl_xml.encode("utf-8")), sha256_hex(swfl_xml.encode("utf-8"))),
        out_bench_bin.name: (len(bench_4mb), sha256_hex(bench_4mb)),
    }
    readme_text = build_flash_readme(stock_checks, seg_meta, hashes, desc_end_addr)
    out_readme.write_text(readme_text, encoding="utf-8")
    hashes[out_readme.name] = (len(readme_text.encode("utf-8")), sha256_hex(readme_text.encode("utf-8")))

    print("\n=== [4] Output Files Written & Verified ===")
    for fname, (sz, h) in hashes.items():
        print(f"  {fname:32s}  {sz:10,d} B  SHA-256: {h}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
