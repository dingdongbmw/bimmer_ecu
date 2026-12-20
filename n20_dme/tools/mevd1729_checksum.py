#!/usr/bin/env python3
"""
100% Offline Bosch MEVD17.2.9 (TC1797) 4 MB PFLASH Checksum Engine.

Zero-external-dependency Python 3 module + CLI supporting:
  - `--verify <pflash.bin>`
  - `--fix <in.bin> --out <out.bin>`
  - `--self-test`

Implements all 4 Bosch MEVD17.2.9 integrity layers verified from stock firmware disassembly:
  1. Block Header CRC-32/IEEE (`base+0x00..0x33`, comp word at `base+0x30`):
       zlib.crc32(data, 0xFADECAFE ^ 0xFFFFFFFF) & 0xFFFFFFFF == 0xCAFEAFFE
  2. Sub-Block Table CRC-32/IEEE (`base+0x00..0x34 + nsub*0x20 + 3`, comp word at `base+0x34 + nsub*0x20`).
  3. All 3 Sub-Block Checksum Types (`type` at `sub+0x1C`, range `[start..end]`, comp word at `end-3..end`):
       - 0x1000: CRC-32/IEEE    (`init` -> `target`, solved algebraically in O(1))
       - 0x1010: SUM16+LAST32   (`(init + sum(u16_le[start..end-4]) + u32_le[end-3..end]) & 0xFFFFFFFF == target`)
       - 0x1001: SUM32-LE       (`(init + sum(u32_le[start..end])) & 0xFFFFFFFF == target`)
  4. Validity Pages (`*(u32*)(base+0x0C) == 0xDEADBEEF`) & Inter-Block Chain Links
     (`*(u32*)sub[+0x14] == *(u32*)sub[+0x18]`).

Usage:
    python3 task_29_artifacts/mevd1729_checksum.py --verify dump_4mb.bin
    python3 task_29_artifacts/mevd1729_checksum.py --fix in_4mb.bin --out fixed_4mb.bin
    python3 task_29_artifacts/mevd1729_checksum.py --self-test
"""

from __future__ import annotations

import argparse
import struct
import sys
import zlib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Set, Tuple

PFLASH_BASE = 0x80000000
PFLASH_SIZE = 0x400000  # 4,194,304 B
PFLASH_END = PFLASH_BASE + PFLASH_SIZE

DEFAULT_INIT = 0xFADECAFE
DEFAULT_TARGET = 0xCAFEAFFE
VALIDITY_MAGIC = 0xDEADBEEF

CRC32_POLY_REFLECTED = 0xEDB88320

BLOCK_NAMES: Dict[int, str] = {
    0x30: "CB",
    0x40: "ASW0",
    0x50: "ASW1",
    0x60: "CAL",
}

CSUM_TYPE_NAMES: Dict[int, str] = {
    0x1000: "CRC32-IEEE",
    0x1010: "SUM16+LAST32",
    0x1001: "SUM32-LE",
}


# ---------------------------------------------------------------------------
# Exact O(1) Algebraic Checksum & Compensation Solvers
# ---------------------------------------------------------------------------


def _crc32_inv32(r: int) -> int:
    """Invert 32 bit-steps of reflected IEEE 802.3 CRC-32 (poly 0xEDB88320) over GF(2)."""
    r &= 0xFFFFFFFF
    for _ in range(32):
        if r & 0x80000000:
            r = (((r ^ CRC32_POLY_REFLECTED) << 1) | 1) & 0xFFFFFFFF
        else:
            r = (r << 1) & 0xFFFFFFFF
    return r


def bosch_crc32(data: bytes | bytearray | memoryview, init: int = DEFAULT_INIT) -> int:
    """Bosch MEVD17.2.9 CRC-32/IEEE (`zlib.crc32(data, init ^ 0xFFFFFFFF) & 0xFFFFFFFF`)."""
    return zlib.crc32(data, (init ^ 0xFFFFFFFF) & 0xFFFFFFFF) & 0xFFFFFFFF


def solve_crc32_comp(
    prefix: bytes | bytearray | memoryview,
    target: int = DEFAULT_TARGET,
    init: int = DEFAULT_INIT,
) -> int:
    """
    Exact O(1) algebraic solver for the 4-byte little-endian compensation word `w` such that:
        bosch_crc32(bytes(prefix) + struct.pack('<I', w), init) == target
    """
    r_pre = bosch_crc32(prefix, init) ^ 0xFFFFFFFF
    r_tgt = (target ^ 0xFFFFFFFF) & 0xFFFFFFFF
    return (_crc32_inv32(r_tgt) ^ r_pre) & 0xFFFFFFFF


def bosch_sum16_last32(data: bytes | bytearray | memoryview, init: int = DEFAULT_INIT) -> int:
    """Bosch type 0x1010: `(init + sum(u16_le[0..len-4]) + u32_le[len-4..len]) & 0xFFFFFFFF`."""
    n = len(data)
    if n < 4 or (n - 4) % 2 != 0:
        raise ValueError(f"Invalid length {n} for SUM16+LAST32 (must be >= 4 and even)")
    n_u16 = (n - 4) // 2
    s16 = sum(struct.unpack_from(f"<{n_u16}H", data, 0)) if n_u16 else 0
    last32 = struct.unpack_from("<I", data, n - 4)[0]
    return (init + s16 + last32) & 0xFFFFFFFF


def solve_sum16_last32_comp(
    prefix: bytes | bytearray | memoryview,
    target: int = DEFAULT_TARGET,
    init: int = DEFAULT_INIT,
) -> int:
    """Exact O(1) compensation word for type 0x1010 (`prefix` excludes the trailing 4-byte comp word)."""
    n = len(prefix)
    if n % 2 != 0:
        raise ValueError(f"Invalid prefix length {n} for SUM16+LAST32 (must be even)")
    n_u16 = n // 2
    s16 = sum(struct.unpack_from(f"<{n_u16}H", prefix, 0)) if n_u16 else 0
    return (target - init - s16) & 0xFFFFFFFF


def bosch_sum32(data: bytes | bytearray | memoryview, init: int = DEFAULT_INIT) -> int:
    """Bosch type 0x1001: `(init + sum(u32_le[0..len])) & 0xFFFFFFFF`."""
    n = len(data)
    if n < 4 or n % 4 != 0:
        raise ValueError(f"Invalid length {n} for SUM32-LE (must be >= 4 and multiple of 4)")
    n_u32 = n // 4
    s32 = sum(struct.unpack_from(f"<{n_u32}I", data, 0))
    return (init + s32) & 0xFFFFFFFF


def solve_sum32_comp(
    prefix: bytes | bytearray | memoryview,
    target: int = DEFAULT_TARGET,
    init: int = DEFAULT_INIT,
) -> int:
    """Exact O(1) compensation word for type 0x1001 (`prefix` excludes the trailing 4-byte comp word)."""
    n = len(prefix)
    if n % 4 != 0:
        raise ValueError(f"Invalid prefix length {n} for SUM32-LE (must be multiple of 4)")
    n_u32 = n // 4
    s32 = sum(struct.unpack_from(f"<{n_u32}I", prefix, 0)) if n_u32 else 0
    return (target - init - s32) & 0xFFFFFFFF


def compute_subblock_checksum(
    data: bytes | bytearray | memoryview,
    csum_type: int,
    init: int = DEFAULT_INIT,
) -> int:
    if csum_type == 0x1000:
        return bosch_crc32(data, init)
    if csum_type == 0x1010:
        return bosch_sum16_last32(data, init)
    if csum_type == 0x1001:
        return bosch_sum32(data, init)
    raise ValueError(f"Unsupported Bosch sub-block checksum type: 0x{csum_type:04X}")


def solve_subblock_comp(
    prefix: bytes | bytearray | memoryview,
    csum_type: int,
    target: int = DEFAULT_TARGET,
    init: int = DEFAULT_INIT,
) -> int:
    if csum_type == 0x1000:
        return solve_crc32_comp(prefix, target, init)
    if csum_type == 0x1010:
        return solve_sum16_last32_comp(prefix, target, init)
    if csum_type == 0x1001:
        return solve_sum32_comp(prefix, target, init)
    raise ValueError(f"Unsupported Bosch sub-block checksum type: 0x{csum_type:04X}")


# ---------------------------------------------------------------------------
# Block Chain Data Structures & Parsing
# ---------------------------------------------------------------------------


@dataclass
class SubBlockInfo:
    index: int
    sub_id: int
    start_addr: int
    end_addr: int
    init_val: int
    target_val: int
    prev_link_ptr: int
    curr_link_ptr: int
    csum_type: int
    computed: int = 0
    checksum_ok: bool = False
    prev_link_val: Optional[int] = None
    curr_link_val: Optional[int] = None
    link_ok: bool = True
    error: Optional[str] = None


@dataclass
class BlockInfo:
    base_addr: int
    block_id: int
    block_name: str
    block_len: int
    next_block: int
    validity_ptr: int
    entry_ptr: int
    nsub: int
    hdr_crc: int
    hdr_crc_ok: bool
    tbl_crc: int
    tbl_crc_ok: bool
    validity_word: Optional[int]
    validity_ok: bool
    subblocks: List[SubBlockInfo] = field(default_factory=list)
    errors: List[str] = field(default_factory=list)

    @property
    def all_ok(self) -> bool:
        return (
            self.hdr_crc_ok
            and self.tbl_crc_ok
            and self.validity_ok
            and not self.errors
            and all(sb.checksum_ok and sb.link_ok and sb.error is None for sb in self.subblocks)
        )


@dataclass
class VerifyReport:
    blocks: List[BlockInfo] = field(default_factory=list)
    errors: List[str] = field(default_factory=list)

    @property
    def all_ok(self) -> bool:
        return bool(self.blocks) and not self.errors and all(b.all_ok for b in self.blocks)


def _in_pflash(addr: int, size: int = 4) -> bool:
    return PFLASH_BASE <= addr and (addr + size) <= PFLASH_END


def _read_u32(buf: bytes | bytearray | memoryview, addr: int) -> int:
    return struct.unpack_from("<I", buf, addr - PFLASH_BASE)[0]


def _write_u32(buf: bytearray, addr: int, val: int) -> None:
    struct.pack_into("<I", buf, addr - PFLASH_BASE, val & 0xFFFFFFFF)


def parse_block_chain(data: bytes | bytearray | memoryview) -> Tuple[List[BlockInfo], List[str]]:
    """Walk the Bosch MEVD17.2.9 block chain starting at 0x80000000."""
    if len(data) != PFLASH_SIZE:
        raise ValueError(
            f"Invalid PFLASH image size: got {len(data):,} B, expected {PFLASH_SIZE:,} B (0x{PFLASH_SIZE:X})"
        )

    blocks: List[BlockInfo] = []
    global_errors: List[str] = []
    seen: Set[int] = set()
    addr = PFLASH_BASE

    while addr not in (0, 0xFFFFFFFF):
        if addr in seen:
            global_errors.append(f"Cycle detected in block chain at 0x{addr:08X}")
            break
        if not _in_pflash(addr, 0x34):
            global_errors.append(f"Block address out of PFLASH bounds: 0x{addr:08X}")
            break
        seen.add(addr)

        off = addr - PFLASH_BASE
        bid, blen, nxt, vptr, eptr = struct.unpack_from("<5I", data, off)
        nsub = struct.unpack_from("<I", data, off + 0x2C)[0]
        bname = BLOCK_NAMES.get(bid, f"BLK_0x{bid:02X}")

        blk_errors: List[str] = []
        hdr_crc = bosch_crc32(data[off : off + 0x34], DEFAULT_INIT)
        hdr_crc_ok = hdr_crc == DEFAULT_TARGET

        if nsub > 32:
            blk_errors.append(f"Implausible nsub={nsub} at 0x{addr:08X}")
            tbl_crc = 0
            tbl_crc_ok = False
        else:
            tbl_end = off + 0x34 + nsub * 0x20 + 4
            if tbl_end > PFLASH_SIZE:
                blk_errors.append(f"Sub-block table extends past PFLASH at 0x{addr:08X}")
                tbl_crc = 0
                tbl_crc_ok = False
            else:
                tbl_crc = bosch_crc32(data[off:tbl_end], DEFAULT_INIT)
                tbl_crc_ok = tbl_crc == DEFAULT_TARGET

        if _in_pflash(vptr, 4):
            vword: Optional[int] = _read_u32(data, vptr)
            vok = vword == VALIDITY_MAGIC
        else:
            vword = None
            vok = False
            blk_errors.append(f"Validity pointer 0x{vptr:08X} out of PFLASH bounds")

        subblocks: List[SubBlockInfo] = []
        if nsub <= 32 and (off + 0x34 + nsub * 0x20 + 4) <= PFLASH_SIZE:
            for i in range(nsub):
                soff = off + 0x34 + i * 0x20
                sid, s, e, init, tgt, p14, p18, typ = struct.unpack_from("<8I", data, soff)
                sb = SubBlockInfo(
                    index=i,
                    sub_id=sid,
                    start_addr=s,
                    end_addr=e,
                    init_val=init,
                    target_val=tgt,
                    prev_link_ptr=p14,
                    curr_link_ptr=p18,
                    csum_type=typ,
                )
                if not (_in_pflash(s, 4) and _in_pflash(e, 1) and s <= e and (e - s + 1) >= 4):
                    sb.error = f"Invalid range [0x{s:08X}..0x{e:08X}]"
                else:
                    try:
                        sb.computed = compute_subblock_checksum(
                            data[s - PFLASH_BASE : e - PFLASH_BASE + 1], typ, init
                        )
                        sb.checksum_ok = sb.computed == tgt
                    except ValueError as exc:
                        sb.error = str(exc)

                if p14:
                    if _in_pflash(p14, 4):
                        sb.prev_link_val = _read_u32(data, p14)
                    else:
                        sb.link_ok = False
                        sb.error = (sb.error or "") + f" prev_link 0x{p14:08X} out of bounds"
                if p18:
                    if _in_pflash(p18, 4):
                        sb.curr_link_val = _read_u32(data, p18)
                    else:
                        sb.link_ok = False
                        sb.error = (sb.error or "") + f" curr_link 0x{p18:08X} out of bounds"
                if p14 and p18 and sb.prev_link_val is not None and sb.curr_link_val is not None:
                    sb.link_ok = sb.prev_link_val == sb.curr_link_val

                subblocks.append(sb)

        blocks.append(
            BlockInfo(
                base_addr=addr,
                block_id=bid,
                block_name=bname,
                block_len=blen,
                next_block=nxt,
                validity_ptr=vptr,
                entry_ptr=eptr,
                nsub=nsub,
                hdr_crc=hdr_crc,
                hdr_crc_ok=hdr_crc_ok,
                tbl_crc=tbl_crc,
                tbl_crc_ok=tbl_crc_ok,
                validity_word=vword,
                validity_ok=vok,
                subblocks=subblocks,
                errors=blk_errors,
            )
        )
        addr = nxt

    if not blocks:
        global_errors.append("No Bosch blocks found starting at 0x80000000")

    return blocks, global_errors


def verify_pflash(
    data: bytes | bytearray | memoryview,
    allow_erased_validity: bool = False,
) -> VerifyReport:
    """Verify all 4 Bosch MEVD17.2.9 PFLASH integrity layers."""
    blocks, errors = parse_block_chain(data)
    if allow_erased_validity:
        for blk in blocks:
            if blk.validity_word == 0xFFFFFFFF:
                blk.validity_ok = True
    return VerifyReport(blocks=blocks, errors=errors)


def format_report(report: VerifyReport, label: str = "") -> str:
    lines: List[str] = []
    hdr = f"=== Bosch MEVD17.2.9 Offline Checksum Verification{f' ({label})' if label else ''} ==="
    lines.append(hdr)
    for err in report.errors:
        lines.append(f"  [ERROR] {err}")
    for blk in report.blocks:
        vstr = f"0x{blk.validity_word:08X}" if blk.validity_word is not None else "OOB"
        lines.append(
            f"  BLOCK 0x{blk.block_id:02X} ({blk.block_name:4s}) @ 0x{blk.base_addr:08X} "
            f"next=0x{blk.next_block:08X} nsub={blk.nsub} | "
            f"hdrCRC={'OK' if blk.hdr_crc_ok else f'FAIL(0x{blk.hdr_crc:08X})'} "
            f"tblCRC={'OK' if blk.tbl_crc_ok else f'FAIL(0x{blk.tbl_crc:08X})'} "
            f"val@0x{blk.validity_ptr:08X}={vstr}({'OK' if blk.validity_ok else 'FAIL'})"
        )
        for berr in blk.errors:
            lines.append(f"    [BLK-ERR] {berr}")
        for sb in blk.subblocks:
            tname = CSUM_TYPE_NAMES.get(sb.csum_type, f"0x{sb.csum_type:04X}")
            link_info = ""
            if sb.prev_link_ptr or sb.curr_link_ptr:
                pv = f"0x{sb.prev_link_val:08X}" if sb.prev_link_val is not None else "None"
                cv = f"0x{sb.curr_link_val:08X}" if sb.curr_link_val is not None else "None"
                if sb.prev_link_ptr and sb.curr_link_ptr:
                    link_info = (
                        f" | link *(0x{sb.prev_link_ptr:08X})={pv} == "
                        f"*(0x{sb.curr_link_ptr:08X})={cv} "
                        f"[{'OK' if sb.link_ok else 'FAIL'}]"
                    )
                else:
                    link_info = f" | link_anchor *(0x{sb.curr_link_ptr:08X})={cv}"
            cstatus = "OK" if sb.checksum_ok else f"FAIL(got=0x{sb.computed:08X},exp=0x{sb.target_val:08X})"
            lines.append(
                f"    sub[{sb.index}] 0x{sb.sub_id:08X} [0x{sb.start_addr:08X}..0x{sb.end_addr:08X}] "
                f"type=0x{sb.csum_type:04X}({tname:12s}) csum={cstatus}{link_info}"
            )
            if sb.error:
                lines.append(f"      [SUB-ERR] {sb.error}")
    lines.append(f"  OVERALL: {'100% PASS' if report.all_ok else 'FAIL'}")
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# 4-Layer Offline Checksum Fixer
# ---------------------------------------------------------------------------


def _addr_in_block(addr: int, blk: BlockInfo) -> bool:
    if not blk.subblocks:
        return blk.base_addr <= addr < blk.base_addr + blk.block_len
    lo = min(sb.start_addr for sb in blk.subblocks)
    hi = max(sb.end_addr for sb in blk.subblocks)
    return lo <= addr <= hi


def fix_pflash(
    data: bytes | bytearray,
    block_ids: Optional[Set[int]] = None,
    fix_validity: bool = True,
    fix_links: bool = True,
) -> bytes:
    """
    Recompute and patch all 4 Bosch MEVD17.2.9 integrity layers in exact dependency order:
      1. Inter-block chain links (respecting immutable blocks when `block_ids` is restricted)
      2. Block Header CRC-32/IEEE (`base+0x30`)
      3. Sub-Block Table CRC-32/IEEE (`base+0x34 + nsub*0x20`)
      4. Sub-Block checksums sorted innermost-to-outermost (ascending range length)
      5. Validity page (`*(u32*)(base+0x0C) = 0xDEADBEEF`) if `fix_validity=True`
    """
    buf = bytearray(data)
    blocks, errors = parse_block_chain(buf)
    if errors:
        raise ValueError(f"Cannot fix PFLASH with broken block chain: {'; '.join(errors)}")

    mutable_ids = set(block_ids) if block_ids is not None else {b.block_id for b in blocks}

    def owner_block(addr: int) -> Optional[BlockInfo]:
        for b in blocks:
            if _addr_in_block(addr, b):
                return b
        return None

    # Step 1: Fix inter-block chain links
    if fix_links:
        for blk in blocks:
            for sb in blk.subblocks:
                if not (sb.prev_link_ptr and sb.curr_link_ptr):
                    continue
                if not (_in_pflash(sb.prev_link_ptr, 4) and _in_pflash(sb.curr_link_ptr, 4)):
                    continue
                v_prev = _read_u32(buf, sb.prev_link_ptr)
                v_curr = _read_u32(buf, sb.curr_link_ptr)
                if v_prev == v_curr:
                    continue
                b_prev = owner_block(sb.prev_link_ptr)
                b_curr = owner_block(sb.curr_link_ptr)
                prev_mut = b_prev is not None and b_prev.block_id in mutable_ids
                curr_mut = b_curr is not None and b_curr.block_id in mutable_ids
                if curr_mut and not prev_mut:
                    _write_u32(buf, sb.curr_link_ptr, v_prev)
                elif prev_mut and not curr_mut:
                    _write_u32(buf, sb.prev_link_ptr, v_curr)
                elif curr_mut and prev_mut:
                    _write_u32(buf, sb.curr_link_ptr, v_prev)
                else:
                    raise ValueError(
                        f"Chain link mismatch between two immutable blocks: "
                        f"*(0x{sb.prev_link_ptr:08X})=0x{v_prev:08X} != "
                        f"*(0x{sb.curr_link_ptr:08X})=0x{v_curr:08X}"
                    )

    # Steps 2-5: Fix each selected block
    for blk in blocks:
        if blk.block_id not in mutable_ids:
            continue

        off = blk.base_addr - PFLASH_BASE

        # Step 2: Block header CRC-32/IEEE (comp word at base+0x30)
        hdr_comp = solve_crc32_comp(buf[off : off + 0x30], DEFAULT_TARGET, DEFAULT_INIT)
        struct.pack_into("<I", buf, off + 0x30, hdr_comp)

        # Step 3: Sub-block table CRC-32/IEEE (comp word at base+0x34 + nsub*0x20)
        tbl_comp_off = off + 0x34 + blk.nsub * 0x20
        tbl_comp = solve_crc32_comp(buf[off:tbl_comp_off], DEFAULT_TARGET, DEFAULT_INIT)
        struct.pack_into("<I", buf, tbl_comp_off, tbl_comp)

        # Step 4: Sub-block checksums innermost-to-outermost (ascending range size)
        ordered_subs = sorted(blk.subblocks, key=lambda sb: sb.end_addr - sb.start_addr)
        for sb in ordered_subs:
            s_off = sb.start_addr - PFLASH_BASE
            e_off = sb.end_addr - PFLASH_BASE  # inclusive
            comp_off = e_off - 3
            comp_word = solve_subblock_comp(
                buf[s_off:comp_off], sb.csum_type, sb.target_val, sb.init_val
            )
            struct.pack_into("<I", buf, comp_off, comp_word)

        # Step 5: Validity word at *(u32*)(base+0x0C)
        if fix_validity and _in_pflash(blk.validity_ptr, 4):
            _write_u32(buf, blk.validity_ptr, VALIDITY_MAGIC)

    return bytes(buf)


# ---------------------------------------------------------------------------
# Rust ASW0 / ASW1 Native Bosch Block Header Builder
# ---------------------------------------------------------------------------


def build_rust_asw_block_headers(
    asw0_entry_addr: int = 0x800F7F3E,
    asw0_prev_link_ptr: int = 0x8000FB78,
    asw0_curr_link_ptr: int = 0x8017FB74,
    asw1_prev_link_ptr: int = 0x8017FB78,
    asw1_curr_link_ptr: int = 0x803FFB74,
    next_after_asw1: int = 0x80180000,
) -> Tuple[bytes, bytes]:
    """
    Construct 100% Bosch-compliant 512-byte headers for:
      - ASW0 (0x40) @ 0x80020000..0x800201FF (nsub=1, [0x80020000..0x8017FBFF], type 0x1010,
        entry_ptr=0x800200A0 -> `asw0_entry_addr`)
      - ASW1 (0x50) @ 0x80220000..0x802201FF (nsub=1, [0x80220000..0x803FFBFF], type 0x1010,
        next_block=`next_after_asw1`)
    Both headers have valid Header CRC-32 and Sub-Block Table CRC-32 (0xCAFEAFFE).
    """
    # ASW0 (0x40) header: 512 bytes (0x200)
    h0 = bytearray(b"\xC3" * 0x200)
    struct.pack_into(
        "<12I",
        h0,
        0x00,
        0x00000040,        # +0x00 block_id = ASW0
        0x0015FC04,        # +0x04 block_len (includes validity word at 0x8017FC00)
        0x80220000,        # +0x08 next_block = ASW1
        0x8017FC00,        # +0x0C validity_ptr
        0x800200A0,        # +0x10 entry_ptr -> holds cstart (0x800F7F3E)
        0x80020098,        # +0x14 aux_ptr (matches stock ASW0 layout)
        0x454D0204,        # +0x18 "MEVD1729__" prefix
        0x37314456,        # +0x1C
        0x5F5F3932,        # +0x20
        0x1B000008,        # +0x24 SGBMID swfl_00001bc9-029.150.001 (08 00 00 1B C9 1D 96 01)
        0x01961DC9,        # +0x28
        0x00000001,        # +0x2C nsub = 1
    )
    struct.pack_into("<I", h0, 0x30, solve_crc32_comp(h0[0x00:0x30]))
    # sub[0] @ +0x34..+0x53
    struct.pack_into(
        "<8I",
        h0,
        0x34,
        0x00020440,        # sub_id
        0x80020000,        # start
        0x8017FBFF,        # end (inclusive)
        DEFAULT_INIT,      # 0xFADECAFE
        DEFAULT_TARGET,    # 0xCAFEAFFE
        asw0_prev_link_ptr,
        asw0_curr_link_ptr,
        0x00001010,        # SUM16+LAST32
    )
    # Table CRC-32 comp word @ +0x54
    struct.pack_into("<I", h0, 0x54, solve_crc32_comp(h0[0x00:0x54]))
    # Entrypoint pointer table @ +0xA0 -> cstart (0x800F7F3E)
    struct.pack_into("<I", h0, 0xA0, asw0_entry_addr)

    # ASW1 (0x50) header: 512 bytes (0x200)
    h1 = bytearray(b"\xC3" * 0x200)
    struct.pack_into(
        "<12I",
        h1,
        0x00,
        0x00000050,        # +0x00 block_id = ASW1
        0x001DFC04,        # +0x04 block_len
        next_after_asw1,   # +0x08 next_block = CAL (0x80180000)
        0x803FFC00,        # +0x0C validity_ptr
        0x00000000,        # +0x10 entry_ptr
        0x00000000,        # +0x14 aux_ptr
        0x454D0000,        # +0x18 "MEVD1729__"
        0x37314456,        # +0x1C
        0x5F5F3932,        # +0x20
        0x1B000008,        # +0x24 SGBMID swfl_00001bc9-029.150.001
        0x01961DC9,        # +0x28
        0x00000001,        # +0x2C nsub = 1
    )
    struct.pack_into("<I", h1, 0x30, solve_crc32_comp(h1[0x00:0x30]))
    # sub[0] @ +0x34..+0x53
    struct.pack_into(
        "<8I",
        h1,
        0x34,
        0x00020450,        # sub_id
        0x80220000,        # start
        0x803FFBFF,        # end (inclusive)
        DEFAULT_INIT,      # 0xFADECAFE
        DEFAULT_TARGET,    # 0xCAFEAFFE
        asw1_prev_link_ptr,
        asw1_curr_link_ptr,
        0x00001010,        # SUM16+LAST32
    )
    # Table CRC-32 comp word @ +0x54
    struct.pack_into("<I", h1, 0x54, solve_crc32_comp(h1[0x00:0x54]))

    return bytes(h0), bytes(h1)


# ---------------------------------------------------------------------------
# Built-in Self-Test
# ---------------------------------------------------------------------------


def _assemble_stock_pflash() -> Optional[bytes]:
    fw = Path(__file__).resolve().parent.parent / "task_19_artifacts" / "firmware"
    btld_p = fw / "btld_000018ff.bin.001_049_002"
    prog_p = fw / "swfl_00001bc9.bin.029_150_001"
    cal_p = fw / "swfl_00001ce7.bin.029_150_007"
    if not (btld_p.is_file() and prog_p.is_file() and cal_p.is_file()):
        return None
    btld = btld_p.read_bytes()
    prog = prog_p.read_bytes()
    cal = cal_p.read_bytes()
    img = bytearray(b"\xFF" * PFLASH_SIZE)
    img[0x000000:0x00FC00] = btld[0x000000:0x00FC00]
    img[0x00FD00:0x010000] = btld[0x00FC00:0x00FF00]
    img[0x020000:0x17FC00] = prog[0x000000:0x15FC00]
    img[0x17FD00:0x180000] = prog[0x15FC00:0x15FF00]
    img[0x220000:0x3FFC00] = prog[0x15FF00:0x33FB00]
    img[0x3FFD00:0x400000] = prog[0x33FB00:0x33FE00]
    img[0x180000:0x1FFC00] = cal[0x000000:0x07FC00]
    img[0x1FFD00:0x200000] = cal[0x07FC00:0x07FF00]
    # Populate 0xDEADBEEF validity words as a real flashed ECU has
    for voff in (0x00FC00, 0x17FC00, 0x3FFC00, 0x1FFC00):
        struct.pack_into("<I", img, voff, VALIDITY_MAGIC)
    return bytes(img)


def run_self_test() -> int:
    print("=== Running mevd1729_checksum.py --self-test ===")

    # 1. O(1) algebraic solver tests across all 3 types
    for sample in (b"", b"MEVD17.2.9", bytes(range(256)), b"\x40\x00\x00\x00" * 16):
        c = solve_crc32_comp(sample)
        assert bosch_crc32(sample + struct.pack("<I", c)) == DEFAULT_TARGET

    for sample in (b"", b"\x12\x34", bytes(range(256))):
        c = solve_sum16_last32_comp(sample)
        assert bosch_sum16_last32(sample + struct.pack("<I", c)) == DEFAULT_TARGET

    for sample in (b"", b"\x12\x34\x56\x78", bytes(range(256))):
        c = solve_sum32_comp(sample)
        assert bosch_sum32(sample + struct.pack("<I", c)) == DEFAULT_TARGET
    print("  [PASS] Algebraic O(1) solvers: 0x1000 (CRC32), 0x1010 (SUM16+LAST32), 0x1001 (SUM32-LE)")

    # 2. Verify stock Bosch MEVD17.2.9 4 MB PFLASH
    stock = _assemble_stock_pflash()
    if stock is None:
        print("  [SKIP] Stock firmware not present in task_19_artifacts/firmware/")
        return 0

    rep = verify_pflash(stock)
    print(format_report(rep, "Stock Bosch MEVD17.2.9"))
    assert rep.all_ok, "Stock Bosch MEVD17.2.9 verification failed!"
    assert len(rep.blocks) == 4
    assert sum(len(b.subblocks) for b in rep.blocks) == 8
    print("  [PASS] Stock Bosch MEVD17.2.9 4/4 blocks, 8/8 sub-blocks, 4/4 validity, 3/3 links PASS")

    # 3. Corrupt bytes across ASW0 (including nested 0x1010 & 0x1001 sub-blocks) and ASW1, then fix
    mut = bytearray(stock)
    mut[0x024000] ^= 0x5A  # inside ASW0 sub[2] (0x1001) & sub[0] (0x1010)
    mut[0x060000] ^= 0xA5  # inside ASW0 sub[1] (0x1010) & sub[0] (0x1010)
    mut[0x250000] ^= 0x3C  # inside ASW1 sub[0] (0x1010)
    mut[0x17FB74] ^= 0xFF  # break ASW0 chain link
    bad_rep = verify_pflash(mut)
    assert not bad_rep.all_ok, "Corrupted image should have failed verification!"

    fixed = fix_pflash(mut, block_ids={0x40, 0x50}, fix_validity=False, fix_links=True)
    # Guarantee CB (0x80000000..0x8001FFFF) and CAL (0x80180000..0x8021FFFF) have 0 bytes modified
    assert fixed[0x000000:0x020000] == stock[0x000000:0x020000], "CB/OTP modified!"
    assert fixed[0x180000:0x220000] == stock[0x180000:0x220000], "CAL modified!"
    fixed_rep = verify_pflash(fixed)
    assert fixed_rep.all_ok, f"Fixed image failed verification:\n{format_report(fixed_rep)}"
    print("  [PASS] Corrupt -> fix_pflash({0x40, 0x50}) -> 100% PASS (0 B modified in CB/OTP/CAL)")

    print("[SELF-TEST PASS]")
    return 0


def _parse_block_ids(spec: Optional[str]) -> Optional[Set[int]]:
    if not spec:
        return None
    out: Set[int] = set()
    for tok in spec.split(","):
        tok = tok.strip()
        if not tok:
            continue
        out.add(int(tok, 0))
    return out


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="100% Offline Bosch MEVD17.2.9 4 MB PFLASH Checksum Engine"
    )
    parser.add_argument("--verify", type=Path, help="Verify a 4 MB MEVD17.2.9 PFLASH image")
    parser.add_argument("--fix", type=Path, help="Input 4 MB PFLASH image to fix")
    parser.add_argument("--out", type=Path, help="Output path for --fix")
    parser.add_argument(
        "--blocks",
        type=str,
        default=None,
        help="Comma-separated block IDs to fix (e.g. 0x40,0x50); default: all blocks",
    )
    parser.add_argument(
        "--no-validity",
        action="store_true",
        help="Do not modify validity words at *(u32*)(base+0x0C) during --fix",
    )
    parser.add_argument(
        "--allow-erased-validity",
        action="store_true",
        help="Allow 0xFFFFFFFF validity words during --verify (e.g. un-flashed PSdZData assembly)",
    )
    parser.add_argument("--self-test", action="store_true", help="Run built-in self-test")
    args = parser.parse_args(argv)

    if args.self_test:
        return run_self_test()

    if args.verify:
        data = args.verify.read_bytes()
        rep = verify_pflash(data, allow_erased_validity=args.allow_erased_validity)
        print(format_report(rep, str(args.verify)))
        return 0 if rep.all_ok else 1

    if args.fix:
        if not args.out:
            parser.error("--fix requires --out <out.bin>")
        if args.fix.resolve() == args.out.resolve():
            parser.error("Refusing to overwrite --fix input in place; choose a distinct --out path.")
        data = args.fix.read_bytes()
        block_ids = _parse_block_ids(args.blocks)
        fixed = fix_pflash(
            data,
            block_ids=block_ids,
            fix_validity=not args.no_validity,
            fix_links=True,
        )
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_bytes(fixed)
        rep = verify_pflash(fixed, allow_erased_validity=args.no_validity)
        print(format_report(rep, f"FIXED -> {args.out}"))
        return 0 if rep.all_ok else 1

    parser.error("Specify --verify <bin>, --fix <in> --out <out>, or --self-test.")
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
