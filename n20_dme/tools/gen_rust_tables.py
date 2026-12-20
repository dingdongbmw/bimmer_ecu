#!/usr/bin/env python3
"""
Generate complete `.rodata` C tables for the `no_std` Rust TC1797 DME firmware:

1. `RUST_DME_DFC_DTC24[1327]`:
   All 1,327 real Bosch MEVD17.2.9 DFC -> 3-byte BMW DTC mappings extracted
   directly by executing Bosch's real TriCore UDS 0x19 handler (`0x800EFF02`)
   on the loaded TC1797 flash image, then cross-checked against 10 DFCs.

2. `RUST_DME_DID_ENTRIES[N]` + `RUST_DME_DID_SEGS[M * 2]` + `RUST_DME_DID_COUNT`:
   All RAM-mapped UDS `0x22` DIDs (single-segment & multi-segment `h0`/`h1` from
   `task_21_artifacts/dme_did_ram_map.json`, including 21-segment `0x4000`, plus
   3-segment `0x402B`), sorted ascending by DID for O(log N) binary search in
   TriCore machine code.

Output:
   /media/stan/data/toopo.ai/vast_opencode/task_25_artifacts/rust_dme_tc1797/generated_tables.c
"""

from __future__ import annotations

import json
import logging
import random
import struct
import sys
import time
from pathlib import Path
from typing import Dict, List, Tuple

sys.path.insert(0, "/media/stan/data/toopo.ai/vast_opencode/task_19_artifacts")

from dme_tc1797_emu import (
    DEFAULT_DID_MAP_PATH,
    DEFAULT_FIRMWARE_DIR,
    DSPR_DFC_SLOT_IDS,
    DSPR_DFC_STATUS,
    DSPR_SELECTED_COUNT,
    DSPR_SELECTED_SLOTS,
    DSPR_SLOT_FLAGS_HI,
    DSPR_SLOT_FLAGS_LO,
    DmeTc1797Emulator,
)

OUTPUT_C_PATH = Path(
    "/media/stan/data/toopo.ai/vast_opencode/task_25_artifacts/rust_dme_tc1797/generated_tables.c"
)
NUM_DFCS = 1327

# Known anchor DFC -> 3-byte BMW DTC mappings verified on Bosch MEVD17.2.9
ANCHOR_DFCS: Dict[int, int] = {
    60: 0xCD9437,
    140: 0x194601,
    500: 0x215701,
    700: 0x021200,
    1000: 0x112404,
}

# Composite DID 0x402B (STATUS_MESSWERTE_IBS, 3 segments / 6 bytes)
COMPOSITE_402B_SEGS: List[Tuple[int, int]] = [
    (0xC00015A2, 2),  # RAM_TBATT_W
    (0xC00015A6, 2),  # RAM_UBATT_W
    (0xC0001550, 2),  # RAM_IBATT_W
]


def query_bosch_dfc_dtc24(emu: DmeTc1797Emulator, dfc_id: int) -> int:
    """Query real Bosch MEVD17.2.9 `0x800EFF02` in Unicorn for a single DFC."""
    emu._clear_dspr_faults_unlocked()
    emu.uc.mem_write(DSPR_DFC_SLOT_IDS, struct.pack("<H", dfc_id))
    emu.uc.mem_write(DSPR_SLOT_FLAGS_LO, b"\x08")
    emu.uc.mem_write(DSPR_SLOT_FLAGS_HI, b"\x00")
    emu.uc.mem_write(DSPR_SELECTED_SLOTS, b"\x00")
    emu.uc.mem_write(DSPR_SELECTED_COUNT, b"\x01")
    emu.uc.mem_write(DSPR_DFC_STATUS + dfc_id, b"\x2B")
    resp = emu._exec_report_dtc_by_status_mask_unlocked(0xFF)[0]
    if len(resp) == 7 and resp[:3] == b"\x59\x02\xFF":
        return (resp[3] << 16) | (resp[4] << 8) | resp[5]
    return 0


def extract_dfc_table() -> List[int]:
    """Extract all 1,327 DFC -> 24-bit BMW DTC mappings from Bosch MEVD17.2.9 flash."""
    logger = logging.getLogger("gen_rust_tables")
    logger.setLevel(logging.ERROR)
    emu = DmeTc1797Emulator(DEFAULT_FIRMWARE_DIR, initial_dtcs=[], logger=logger)

    t0 = time.perf_counter()
    table = [query_bosch_dfc_dtc24(emu, dfc_id) for dfc_id in range(NUM_DFCS)]
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    print(f"Extracted {len(table)} DFC -> DTC24 entries via Bosch 0x800EFF02 in {elapsed_ms:.1f} ms")

    # Cross-check anchors + 5 deterministic random DFCs directly against 0x800EFF02
    rng = random.Random(20261218)
    extra_dfcs = sorted(rng.sample([d for d in range(1, NUM_DFCS) if d not in ANCHOR_DFCS], 5))
    check_dfcs = sorted(ANCHOR_DFCS.keys()) + extra_dfcs
    for dfc_id in check_dfcs:
        live = query_bosch_dfc_dtc24(emu, dfc_id)
        assert table[dfc_id] == live, (
            f"DFC {dfc_id} table mismatch: 0x{table[dfc_id]:06X} != live 0x{live:06X}"
        )
        if dfc_id in ANCHOR_DFCS:
            assert live == ANCHOR_DFCS[dfc_id], (
                f"Anchor DFC {dfc_id} mismatch: 0x{live:06X} != expected 0x{ANCHOR_DFCS[dfc_id]:06X}"
            )
    print(f"Cross-checked {len(check_dfcs)} DFCs against Bosch 0x800EFF02: 100% EXACT")
    return table


def extract_did_tables() -> Tuple[List[Tuple[int, int, int]], List[Tuple[int, int]]]:
    """
    Parse `dme_did_ram_map.json` for all RAM-mapped DIDs (h0/h1, single & multi-segment)
    plus `0x402B`, sorted ascending by 16-bit DID.

    Returns:
        entries: list of (did, seg_offset, seg_count)
        segs:    list of (ram_addr, byte_len)
    """
    raw = json.loads(Path(DEFAULT_DID_MAP_PATH).read_text(encoding="utf-8"))
    dids_map = raw["dids"]

    parsed: Dict[int, List[Tuple[int, int]]] = {}
    for did_hex, info in dids_map.items():
        segs_raw = info.get("segments") or []
        if not segs_raw:
            continue
        did = int(did_hex, 16)
        segs: List[Tuple[int, int]] = []
        for s in segs_raw:
            ram_addr = int(s["ram_addr"], 16)
            byte_len = int(s["byte_len"])
            assert byte_len in (1, 2, 4), f"Unexpected byte_len={byte_len} for DID {did_hex}"
            segs.append((ram_addr, byte_len))
        parsed[did] = segs

    if 0x402B not in parsed:
        parsed[0x402B] = list(COMPOSITE_402B_SEGS)

    assert 0xFFFF not in parsed, "0xFFFF must remain unmapped (NRC 0x31)"

    entries: List[Tuple[int, int, int]] = []
    flat_segs: List[Tuple[int, int]] = []
    for did in sorted(parsed.keys()):
        segs = parsed[did]
        seg_offset = len(flat_segs)
        seg_count = len(segs)
        assert seg_offset < 2048, f"seg_offset overflow: {seg_offset}"
        assert 1 <= seg_count < 32, f"seg_count overflow: {seg_count}"
        entries.append((did, seg_offset, seg_count))
        flat_segs.extend(segs)

    print(
        f"Parsed {len(entries)} sorted RAM-mapped DIDs "
        f"({len(flat_segs)} total segments, incl. 0x4000 [{len(parsed[0x4000])} segs] "
        f"and 0x402B [{len(parsed[0x402B])} segs])"
    )
    return entries, flat_segs


def emit_c_tables(
    dfc_table: List[int],
    did_entries: List[Tuple[int, int, int]],
    did_segs: List[Tuple[int, int]],
    out_path: Path,
) -> None:
    lines: List[str] = [
        "/* Auto-generated by task_26_artifacts/gen_rust_tables.py — DO NOT EDIT MANUALLY. */",
        "/* Full Bosch MEVD17.2.9 DFC->DTC24 (1,327 entries) & UDS 0x22 DID RAM tables. */",
        "",
        "#include <stdint.h>",
        "",
        f"const uint32_t RUST_DME_DFC_DTC24[{len(dfc_table)}] = {{",
    ]

    for i in range(0, len(dfc_table), 8):
        chunk = ", ".join(f"0x{v:06X}u" for v in dfc_table[i : i + 8])
        lines.append(f"    {chunk},")
    lines.append("};")
    lines.append("")

    lines.append(f"const uint32_t RUST_DME_DID_COUNT = {len(did_entries)}u;")
    lines.append("")
    lines.append("/* Packed entry: [31:16] = did, [15:5] = seg_offset, [4:0] = seg_count */")
    lines.append(f"const uint32_t RUST_DME_DID_ENTRIES[{len(did_entries)}] = {{")
    packed = [
        ((did & 0xFFFF) << 16) | ((seg_off & 0x7FF) << 5) | (seg_cnt & 0x1F)
        for did, seg_off, seg_cnt in did_entries
    ]
    for i in range(0, len(packed), 6):
        chunk = ", ".join(f"0x{v:08X}u" for v in packed[i : i + 6])
        lines.append(f"    {chunk},")
    lines.append("};")
    lines.append("")

    lines.append("/* Flat segment pairs: [2*i] = ram_addr, [2*i + 1] = byte_len (1, 2, or 4) */")
    lines.append(f"const uint32_t RUST_DME_DID_SEGS[{len(did_segs) * 2}] = {{")
    for i in range(0, len(did_segs), 4):
        chunk = ", ".join(
            f"0x{addr:08X}u, {bl}u" for addr, bl in did_segs[i : i + 4]
        )
        lines.append(f"    {chunk},")
    lines.append("};")
    lines.append("")

    out_path.write_text("\n".join(lines), encoding="utf-8")
    rodata_bytes = len(dfc_table) * 4 + 4 + len(did_entries) * 4 + len(did_segs) * 8
    print(f"Wrote {out_path} (estimated .rodata = {rodata_bytes} bytes / {rodata_bytes / 1024:.2f} KB)")


def main() -> int:
    dfc_table = extract_dfc_table()
    did_entries, did_segs = extract_did_tables()
    emit_c_tables(dfc_table, did_entries, did_segs, OUTPUT_C_PATH)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
