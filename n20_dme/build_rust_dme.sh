#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD="$ROOT/build"
mkdir -p "$BUILD"

RUSTC="/home/stan/.cargo/bin/rustc"
PYTHON="/media/stan/data/toopo.ai/vast_opencode/.venv/bin/python"
TC_BIN="/tmp/opencode/tricore-gcc/tricore_940_linux/bin"
GCC="$TC_BIN/tricore-elf-gcc"
OBJCOPY="$TC_BIN/tricore-elf-objcopy"
SIZE="$TC_BIN/tricore-elf-size"
OBJDUMP="$TC_BIN/tricore-elf-objdump"

echo "=== [1/5] Compiling no_std Rust -> LLVM IR (riscv32i-unknown-none-elf, -C opt-level=2) ==="
"$RUSTC" \
    --edition 2021 \
    --target riscv32i-unknown-none-elf \
    --crate-type=lib \
    -C opt-level=2 \
    -C panic=abort \
    --emit=llvm-ir \
    -o "$BUILD/rust_dme.ll" \
    "$ROOT/src/lib.rs"

echo "=== [2/5] Transpiling LLVM IR -> freestanding C99 ==="
"$PYTHON" "$ROOT/llvm_ir_to_c.py" "$BUILD/rust_dme.ll" "$BUILD/rust_dme.c"

echo "=== [3/5] Compiling C99 + Generated Tables + Flash Stubs -> Infineon TriCore TC1797 ELF ==="
"$GCC" -mcpu=tc1797 -O2 -ffreestanding -nostdlib \
    -c "$BUILD/rust_dme.c" -o "$BUILD/rust_dme.o"
"$GCC" -mcpu=tc1797 -O2 -ffreestanding -nostdlib \
    -c "$ROOT/generated_tables.c" -o "$BUILD/generated_tables.o"
"$GCC" -mcpu=tc1797 -O2 -ffreestanding -nostdlib \
    -c "$ROOT/flash_stubs.c" -o "$BUILD/flash_stubs.o"
"$GCC" -mcpu=tc1797 -O2 -ffreestanding -nostdlib \
    -Wl,--no-relax,-T,"$ROOT/tc1797.ld" \
    "$BUILD/rust_dme.o" "$BUILD/generated_tables.o" "$BUILD/flash_stubs.o" \
    -o "$BUILD/rust_dme_tc1797.elf"

echo "=== [4/5] Extracting 4 MB PFLASH Binary Image (anchored at 0x80000000) ==="
"$OBJCOPY" -O binary --gap-fill=0xFF --pad-to=0x80400000 \
    "$BUILD/rust_dme_tc1797.elf" "$BUILD/rust_dme_tc1797.raw.bin"
"$PYTHON" - "$BUILD/rust_dme_tc1797.raw.bin" "$BUILD/rust_dme_tc1797.bin" <<'PY'
import sys
from pathlib import Path
raw = Path(sys.argv[1]).read_bytes()
pflash_size = 4 * 1024 * 1024
assert len(raw) <= pflash_size, f"raw image {len(raw)} > 4 MB"
# objcopy starts at the lowest LMA (e.g. 0x8000FD00) and pads to 0x80400000,
# so prepend (4 MB - len(raw)) bytes of erased flash (0xFF) to anchor at 0x80000000.
lead_pad = pflash_size - len(raw)
Path(sys.argv[2]).write_bytes(b"\xFF" * lead_pad + raw)
PY
rm -f "$BUILD/rust_dme_tc1797.raw.bin"

echo "=== [5/5] Binary Size & Entrypoint Verification ==="
"$SIZE" "$BUILD/rust_dme_tc1797.elf"
ls -lh "$BUILD/rust_dme_tc1797.bin"
"$OBJDUMP" -d -j .stub_dsm_report -j .stub_uds22 -j .stub_uds19 -j .stub_cyclic -j .stub_cstart \
    "$BUILD/rust_dme_tc1797.elf"
