#!/usr/bin/env python3
"""
Safe CG FC200 4 MB PFLASH Patcher for the Drop-In Rust TC1797 DME (Bosch MEVD17.2.9).

Replaces ONLY the 4 `swfl_00001bc9` target PFLASH segments inside a real 4 MB FC200
bench backup while guaranteeing 0 bytes modified in all preserved ECU-specific regions:
  - 0x80000000..0x8000FFFF : Stock `btld_000018ff` (Bootloader)
  - 0x80010000..0x8001FFFF : Factory OTP / TPROT / Bosch password sector (NEVER overwrite!)
  - 0x80180000..0x801FFFFF : Stock `swfl_00001ce7` (Calibration)
  - 0x80200000..0x8021FFFF : Customer / TPROT reserved area
  - Inter-segment 256-byte gaps (0x8017FC00..0x8017FCFF, 0x803FFC00..0x803FFCFF)

Usage:
    python3 task_26_artifacts/patch_fc200_pflash.py \\
        --backup my_fc200_pflash.bin \\
        --swfl task_26_artifacts/flash_package/swfl_00001bc9.bin.029_150_001 \\
        --out my_rust_pflash_4mb.bin

Self-test:
    python3 task_26_artifacts/patch_fc200_pflash.py --self-test
"""

from __future__ import annotations

import argparse
import hashlib
import struct
import sys
import tempfile
from pathlib import Path
from typing import List, Tuple

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "task_29_artifacts"))
import mevd1729_checksum as mevd_csum  # noqa: E402

PFLASH_BASE = 0x80000000
PFLASH_SIZE = 0x400000  # 4,194,304 B
SWFL_SIZE = 0x33FE00    # 3,407,360 B

# Exact 4 PSdZData <FLASH-SEGMENT> mappings for swfl_00001bc9 (029_150_001):
#   (name, swfl_src_start, swfl_src_end_excl, pflash_off_start, pflash_off_end_excl)
SWFL_SEGMENTS: List[Tuple[str, int, int, int, int]] = [
    ("swfl_00001bc9_80020000", 0x000000, 0x15FC00, 0x020000, 0x17FC00),
    ("swfl_00001bc9_8017FD00", 0x15FC00, 0x15FF00, 0x17FD00, 0x180000),
    ("swfl_00001bc9_80220000", 0x15FF00, 0x33FB00, 0x220000, 0x3FFC00),
    ("swfl_00001bc9_803FFD00", 0x33FB00, 0x33FE00, 0x3FFD00, 0x400000),
]

# Critical preserved regions that MUST have 0 bytes modified:
#   (label, pflash_off_start, pflash_off_end_excl)
PRESERVED_REGIONS: List[Tuple[str, int, int]] = [
    ("0x80000000..0x8001FFFF (BTLD + OTP/TPROT)", 0x000000, 0x020000),
    ("0x8017FC00..0x8017FCFF (Seg1/2 gap)", 0x17FC00, 0x17FD00),
    ("0x80180000..0x8021FFFF (SWFL_CAL + Customer/TPROT)", 0x180000, 0x220000),
    ("0x803FFC00..0x803FFCFF (Seg3/4 gap)", 0x3FFC00, 0x3FFD00),
]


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


def count_diff_bytes(a: bytes, b: bytes) -> int:
    if len(a) != len(b):
        raise ValueError(f"Length mismatch: {len(a)} vs {len(b)}")
    if a == b:
        return 0
    return sum(1 for x, y in zip(a, b) if x != y)


def _sync_donor_asw_link_ptrs(backup: bytes, out: bytearray) -> None:
    """
    Inspect the donor backup's original ASW0 (0x40) and ASW1 (0x50) headers and, if valid,
    ensure our Rust ASW0/ASW1 headers at 0x80020000 / 0x80220000 use the donor's exact
    chain-link pointers and next_block pointer so ANY MEVD17.2.9 donor variant links cleanly.
    """
    blocks, errs = mevd_csum.parse_block_chain(backup)
    if errs or not blocks:
        return
    by_id = {b.block_id: b for b in blocks}
    asw0_prev = 0x8000FB78
    asw0_curr = 0x8017FB74
    asw1_prev = 0x8017FB78
    asw1_curr = 0x803FFB74
    next_after_asw1 = 0x80180000

    if 0x40 in by_id and by_id[0x40].subblocks:
        sb0 = by_id[0x40].subblocks[0]
        if sb0.prev_link_ptr:
            asw0_prev = sb0.prev_link_ptr
        if sb0.curr_link_ptr:
            asw0_curr = sb0.curr_link_ptr
    if 0x50 in by_id and by_id[0x50].subblocks:
        sb1 = by_id[0x50].subblocks[0]
        if sb1.prev_link_ptr:
            asw1_prev = sb1.prev_link_ptr
        if sb1.curr_link_ptr:
            asw1_curr = sb1.curr_link_ptr
        if by_id[0x50].next_block:
            next_after_asw1 = by_id[0x50].next_block

    hdr0, hdr1 = mevd_csum.build_rust_asw_block_headers(
        asw0_entry_addr=0x800F7F3E,
        asw0_prev_link_ptr=asw0_prev,
        asw0_curr_link_ptr=asw0_curr,
        asw1_prev_link_ptr=asw1_prev,
        asw1_curr_link_ptr=asw1_curr,
        next_after_asw1=next_after_asw1,
    )
    out[0x020000:0x020200] = hdr0
    out[0x220000:0x220200] = hdr1


def patch_pflash_bytes(
    backup: bytes,
    swfl: bytes,
    fix_checksums: bool = True,
) -> bytes:
    """
    Validate exact sizes, patch ONLY the 4 `swfl_00001bc9` target ranges, optionally
    recompute offline Bosch MEVD17.2.9 ASW0/ASW1 checksums + chain links, and
    hard-verify 0 bytes modified in every preserved region.
    """
    if len(backup) != PFLASH_SIZE:
        raise ValueError(
            f"Invalid FC200 PFLASH backup size: got {len(backup):,} B, "
            f"expected exactly {PFLASH_SIZE:,} B (0x{PFLASH_SIZE:X})"
        )
    if len(swfl) != SWFL_SIZE:
        raise ValueError(
            f"Invalid swfl_00001bc9 size: got {len(swfl):,} B, "
            f"expected exactly {SWFL_SIZE:,} B (0x{SWFL_SIZE:X})"
        )

    out = bytearray(backup)
    total_patched = 0

    for _name, src_s, src_e, dst_s, dst_e in SWFL_SEGMENTS:
        seg_len = src_e - src_s
        if seg_len != (dst_e - dst_s):
            raise AssertionError(f"Segment length mismatch for {_name}")
        out[dst_s:dst_e] = swfl[src_s:src_e]
        total_patched += seg_len

    if total_patched != SWFL_SIZE:
        raise AssertionError(f"Patched total {total_patched} != {SWFL_SIZE}")

    if fix_checksums:
        _sync_donor_asw_link_ptrs(backup, out)
        # Fix ONLY ASW0 (0x40) and ASW1 (0x50) so CB (0x30), OTP, CAL (0x60), and
        # validity pages (already 0xDEADBEEF in real donor dumps) have 0 bytes modified!
        patched = mevd_csum.fix_pflash(
            out, block_ids={0x40, 0x50}, fix_validity=False, fix_links=True
        )
    else:
        patched = bytes(out)

    # Hard verification: 0 bytes modified in all preserved regions
    for label, start, end in PRESERVED_REGIONS:
        diff = count_diff_bytes(backup[start:end], patched[start:end])
        if diff != 0:
            raise AssertionError(
                f"SAFETY VIOLATION: {diff} bytes modified in preserved region {label}!"
            )

    if fix_checksums:
        rep = mevd_csum.verify_pflash(patched)
        if not rep.all_ok:
            raise AssertionError(
                f"Offline Bosch checksum verification FAILED after patching:\n"
                f"{mevd_csum.format_report(rep)}"
            )

    return patched


def patch_fc200_pflash(
    backup_path: Path,
    swfl_path: Path,
    out_path: Path,
    fix_checksums: bool = True,
) -> bytes:
    if backup_path.resolve() == out_path.resolve():
        raise ValueError("Refusing to overwrite --backup in place; choose a distinct --out path.")

    backup = backup_path.read_bytes()
    swfl = swfl_path.read_bytes()
    patched = patch_pflash_bytes(backup, swfl, fix_checksums=fix_checksums)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(patched)

    print("=== FC200 4 MB PFLASH Safe Patcher (swfl_00001bc9 ONLY) ===")
    print(f"  Backup : {backup_path} ({len(backup):,} B)")
    print(f"           SHA-256: {sha256_hex(backup)}")
    print(f"  SWFL   : {swfl_path} ({len(swfl):,} B)")
    print(f"           SHA-256: {sha256_hex(swfl)}")
    print(f"  Output : {out_path} ({len(patched):,} B)")
    print(f"           SHA-256: {sha256_hex(patched)}")

    print("\n--- Patched swfl_00001bc9 Segments ---")
    for name, src_s, src_e, dst_s, dst_e in SWFL_SEGMENTS:
        seg = patched[dst_s:dst_e]
        print(
            f"  [PATCHED]   {name}: 0x{PFLASH_BASE + dst_s:08X}..0x{PFLASH_BASE + dst_e - 1:08X} "
            f"({len(seg):>9,d} B) CRC-16/ARC=0x{crc16_arc(seg):04X}"
        )

    print("\n--- Preserved ECU-Specific Regions (MUST be 0 bytes modified) ---")
    for label, start, end in PRESERVED_REGIONS:
        diff = count_diff_bytes(backup[start:end], patched[start:end])
        print(f"  [PRESERVED] {label}: {diff} bytes modified [OK]")

    if fix_checksums:
        rep = mevd_csum.verify_pflash(patched)
        print("\n" + mevd_csum.format_report(rep, "Patched 4 MB Output"))

    sgbmid = patched[0x3FFD00:0x3FFD08].hex().upper()
    print(f"\n  SWFL SGBMID @ 0x803FFD00: {sgbmid}")
    if fix_checksums:
        print(
            "  NOTE: 100% Offline Bosch Checksums VERIFIED — ready to write in CG FC200 "
            "with Checksum Correction OFF; NEVER touch DFLASH."
        )
    else:
        print(
            "  NOTE: --no-fix-checksums used; enable Checksum Correction in CG FC200 "
            "when writing PFLASH; NEVER touch DFLASH."
        )
    return patched


def run_self_test() -> int:
    print("=== Running patch_fc200_pflash.py --self-test ===")

    # 1. Size validation checks
    try:
        patch_pflash_bytes(b"\x00" * 1024, b"\x00" * SWFL_SIZE, fix_checksums=False)
        raise AssertionError("Expected ValueError for bad backup size")
    except ValueError:
        print("  [PASS] Rejects invalid backup size (!= 4,194,304 B)")

    try:
        patch_pflash_bytes(b"\x00" * PFLASH_SIZE, b"\x00" * 1024, fix_checksums=False)
        raise AssertionError("Expected ValueError for bad SWFL size")
    except ValueError:
        print("  [PASS] Rejects invalid SWFL size (!= 3,407,360 B)")

    # 2. Construct a deterministic synthetic 4 MB FC200 backup with unique OTP/TPROT/CAL patterns
    backup = bytearray(PFLASH_SIZE)
    for i in range(0, PFLASH_SIZE, 4):
        v = (i ^ 0xA55A1234) & 0xFFFFFFFF
        backup[i : i + 4] = v.to_bytes(4, "little")
    backup_bytes = bytes(backup)

    # Use real packaged Rust SWFL if present in repo, otherwise synthetic SWFL
    default_swfl = Path(__file__).resolve().parent / "flash_package" / "swfl_00001bc9.bin.029_150_001"
    if default_swfl.is_file():
        swfl_bytes = default_swfl.read_bytes()
        swfl_source = str(default_swfl)
    else:
        swfl_buf = bytearray(b"\xC3" * SWFL_SIZE)
        swfl_buf[0x33FB00:0x33FB08] = bytes.fromhex("0800001BC91D9601")
        swfl_bytes = bytes(swfl_buf)
        swfl_source = "synthetic"

    with tempfile.TemporaryDirectory(prefix="fc200_patch_test_") as tmpdir:
        tmp = Path(tmpdir)
        b_path = tmp / "backup_4mb.bin"
        s_path = tmp / "swfl.bin"
        o_path = tmp / "patched_4mb.bin"
        b_path.write_bytes(backup_bytes)
        s_path.write_bytes(swfl_bytes)

        # 3. Refuse in-place overwrite
        try:
            patch_fc200_pflash(b_path, s_path, b_path, fix_checksums=False)
            raise AssertionError("Expected ValueError for in-place overwrite")
        except ValueError:
            print("  [PASS] Refuses in-place overwrite (--out == --backup)")

        # 4. Run raw CLI patcher (--no-fix-checksums) on synthetic backup
        patched = patch_fc200_pflash(b_path, s_path, o_path, fix_checksums=False)
        assert o_path.read_bytes() == patched
        assert len(patched) == PFLASH_SIZE

        # 5. Verify exact 0 bytes modified in 0x80000000..0x8001FFFF & 0x80180000..0x8021FFFF
        assert patched[0x000000:0x020000] == backup_bytes[0x000000:0x020000]
        assert patched[0x17FC00:0x17FD00] == backup_bytes[0x17FC00:0x17FD00]
        assert patched[0x180000:0x220000] == backup_bytes[0x180000:0x220000]
        assert patched[0x3FFC00:0x3FFD00] == backup_bytes[0x3FFC00:0x3FFD00]

        # 6. Verify all 4 target segments match SWFL byte-for-byte
        for _name, src_s, src_e, dst_s, dst_e in SWFL_SEGMENTS:
            assert patched[dst_s:dst_e] == swfl_bytes[src_s:src_e]

        # 7. Verify SWFL SGBMID header at 0x803FFD00
        assert patched[0x3FFD00:0x3FFD08] == bytes.fromhex("0800001BC91D9601")

        # 8. If stock Bosch MEVD17.2.9 firmware is present, test full --fix-checksums round-trip!
        stock = mevd_csum._assemble_stock_pflash()
        if stock is not None:
            sb_path = tmp / "stock_backup_4mb.bin"
            so_path = tmp / "stock_patched_rust_4mb.bin"
            sb_path.write_bytes(stock)
            fixed_patched = patch_fc200_pflash(sb_path, s_path, so_path, fix_checksums=True)
            assert fixed_patched[0x000000:0x020000] == stock[0x000000:0x020000]
            assert fixed_patched[0x17FC00:0x17FD00] == stock[0x17FC00:0x17FD00]
            assert fixed_patched[0x180000:0x220000] == stock[0x180000:0x220000]
            assert fixed_patched[0x3FFC00:0x3FFD00] == stock[0x3FFC00:0x3FFD00]
            rep = mevd_csum.verify_pflash(fixed_patched)
            assert rep.all_ok
            print("  [PASS] Full --fix-checksums round-trip on stock MEVD17.2.9 4 MB PFLASH (4/4 blocks OK)")

    print(f"\n[SELF-TEST PASS] Verified with SWFL source: {swfl_source}")
    return 0


def main(argv: List[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Safely patch ONLY swfl_00001bc9 into a 4 MB CG FC200 TC1797 PFLASH backup."
    )
    parser.add_argument("--backup", type=Path, help="Input 4 MB FC200 PFLASH backup (.bin)")
    parser.add_argument("--swfl", type=Path, help="Input 3,407,360 B swfl_00001bc9 (.bin)")
    parser.add_argument("--out", type=Path, help="Output patched 4 MB PFLASH (.bin)")
    parser.add_argument(
        "--fix-checksums",
        dest="fix_checksums",
        action="store_true",
        default=True,
        help="Recompute offline Bosch MEVD17.2.9 ASW0/ASW1 checksums + chain links (default: ON)",
    )
    parser.add_argument(
        "--no-fix-checksums",
        dest="fix_checksums",
        action="store_false",
        help="Skip offline Bosch checksum recomputation",
    )
    parser.add_argument("--self-test", action="store_true", help="Run built-in verification self-test")
    args = parser.parse_args(argv)

    if args.self_test:
        return run_self_test()

    if not (args.backup and args.swfl and args.out):
        parser.error("Provide --backup, --swfl, and --out (or run --self-test).")

    patch_fc200_pflash(args.backup, args.swfl, args.out, fix_checksums=args.fix_checksums)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
