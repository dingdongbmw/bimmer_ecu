# Chapter 9: Bosch MEVD17.2.9 Checksums, Bench Flashing & Donor Dyno Bring-Up Guide

This chapter closes the loop from `no_std` Rust source code to physical Infineon TriCore TC1797 silicon running on a bench or dynamometer. It documents the exact 4 MB PFLASH physical memory map of the BMW F-series N20B20O0 Bosch MEVD17.2.9 DME, the mathematical specification of our **100% offline 4-layer Bosch checksum engine** (`tools/mevd1729_checksum.py`), the safe **CG FC200** bench-flashing and donor-ECU cloning workflow (`tools/patch_fc200_pflash.py`), and the staged **loose-engine and on-car dyno bring-up safety checklist**.

![PFLASH Map & Offline Checksums](../images/07_pflash_4layer_checksum_and_flash_flow.svg)

---

## 9.1 Complete 4 MB TC1797 PFLASH Physical Memory Map

The Infineon TriCore TC1797 inside the Bosch MEVD17.2.9 houses exactly **4,194,304 bytes (`0x400000`)** of on-chip Program Flash (PFLASH) mapped at `0x80000000..0x803FFFFF`, alongside **64 KB (`0x10000`)** of Data Flash (DFLASH) storing the vehicle VIN, EWS4 immobilizer ISN, VO/FDL coding (`CAFD`), and learned adaptations.

Bosch partitions PFLASH into four linked logical blocks (`CB`, `ASW0`, `ASW1`, `CAL`) separated by 256-byte validity/gap pages and a hardware-locked OTP/TPROT sector. Our drop-in Rust DME replaces **only** `swfl_00001bc9` (`ASW0` + `ASW1`, total `3,407,360 B = 0x33FE00`), leaving `BTLD`, `OTP/SBOOT`, `CAL`, and `DFLASH` 100% byte-for-byte untouched.

### 9.1.1 Full 4 MB PFLASH Address Map (`0x80000000..0x803FFFFF`)

| TC1797 PFLASH Address Range | Size | Block ID / Region | Contents & Ownership | Flash Policy |
| :--- | :---: | :--- | :--- | :--- |
| `0x80000000..0x8000FBFF` | `64,512 B` (`0xFC00`) | `0x30` (`CB` / `BTLD`) | Stock `btld_000018ff` (`001_049_002`) Customer Bootloader; chain anchor at `0x8000FB78` | **NEVER TOUCH** |
| `0x8000FC00..0x8000FCFF` | `256 B` (`0x100`) | `CB` Validity Page | `*(u32*)0x8000FC00 == 0xDEADBEEF` | **NEVER TOUCH** |
| `0x8000FD00..0x8000FFFF` | `768 B` (`0x300`) | `BTLD` Description | SGBMID `06 00 00 18 FF 01 31 02` (`btld_000018ff`) | **NEVER TOUCH** |
| `0x80010000..0x8001FFFF` | `65,536 B` (`0x10000`) | **OTP / SBOOT / TPROT** | Factory one-time-programmable sector, Bosch TPROT tuning-protection passwords, chip-unique keys | **NEVER TOUCH! (PERMANENT BRICK RISK)** |
| `0x80020000..0x800201FF` | `512 B` (`0x200`) | `0x40` (`ASW0` Header) | Native Bosch MEVD17.2.9 `ASW0` block header + `sub[0]` table + `entry_ptr` (`0x800200A0 -> 0x800F7F3E`) | **REPLACED (Rust SWE)** |
| `0x80020200..0x80042307` | `~139.5 KB` | `ASW0` `.text` & `.rodata` | Compiled `no_std` Rust TC1797 application code & read-only constants (`tc1797.ld`) | **REPLACED (Rust SWE)** |
| `0x80042308..0x80042E8F` | `2,952 B` | `.multican_mo` | MultiCAN Message Object descriptor table (`tc1797.ld`) | **REPLACED (Rust SWE)** |
| `0x80042E90..0x80085E0D` | `~274 KB` | `.multican_ids` + pad | CAN ID array + erased/padded flash | **REPLACED (Rust SWE)** |
| `0x80085E0E..0x800F7F41` | Fixed Stubs | Bosch Entry Jump Stubs | 4-byte TriCore `ja` stubs: `dsm_report` (`0x80085E0E`), `uds22` (`0x800EF328`), `uds19` (`0x800EFF02`), `cyclic` (`0x800F0000`), `cstart` (`0x800F7F3E`) | **REPLACED (Rust SWE)** |
| `0x800F7F42..0x8017FBFF` | Remainder | `ASW0` Tail (`Seg 1`) | Chain links (`0x8017FB74`, `0x8017FB78`) & `sub[0]` comp word (`0x8017FBFC..0x8017FBFF`) | **REPLACED (Rust SWE)** |
| `0x8017FC00..0x8017FCFF` | `256 B` (`0x100`) | `ASW0` Validity Page | `*(u32*)0x8017FC00 == 0xDEADBEEF` (Seg 1/2 gap) | **PRESERVED** |
| `0x8017FD00..0x8017FFFF` | `768 B` (`0x300`) | `swfl_00001bc9` Seg 2 | `0xC3` filler matching stock MEVD17.2.9 layout | **REPLACED (Rust SWE)** |
| `0x80180000..0x801FFBFF` | `523,264 B` (`0x7FC00`) | `0x60` (`CAL` / `SWFL_CAL`) | Stock `swfl_00001ce7` (`029_150_007`) calibration maps; SGBD index `0F1810` at `0x801CF949` | **NEVER TOUCH (PRESERVED)** |
| `0x801FFC00..0x801FFCFF` | `256 B` (`0x100`) | `CAL` Validity Page | `*(u32*)0x801FFC00 == 0xDEADBEEF` | **NEVER TOUCH (PRESERVED)** |
| `0x801FFD00..0x801FFFFF` | `768 B` (`0x300`) | `CAL` Description | SGBMID `08 00 00 1C E7 1D 96 07` (`swfl_00001ce7`) | **NEVER TOUCH (PRESERVED)** |
| `0x80200000..0x8021FFFF` | `131,072 B` (`0x20000`) | Customer / TPROT Area | ECU-specific tuning protection / customer reserved region | **NEVER TOUCH (PRESERVED)** |
| `0x80220000..0x802201FF` | `512 B` (`0x200`) | `0x50` (`ASW1` Header) | Native Bosch `ASW1` block header (`next_block=0x80180000`) + `sub[0]` table | **REPLACED (Rust SWE)** |
| `0x80220200..0x803FFBFF` | `1,964,544 B` | `ASW1` Body (`Seg 3`) | Extended program space; chain link at `0x803FFB74`, `sub[0]` comp word at `0x803FFBFC..0x803FFBFF` | **REPLACED (Rust SWE)** |
| `0x803FFC00..0x803FFCFF` | `256 B` (`0x100`) | `ASW1` Validity Page | `*(u32*)0x803FFC00 == 0xDEADBEEF` (Seg 3/4 gap) | **PRESERVED** |
| `0x803FFD00..0x803FFFFF` | `768 B` (`0x300`) | `swfl_00001bc9` Seg 4 | SWE Description Table: SGBMID `08 00 00 1B C9 1D 96 01`, 132 B zeroed RSA-1024 slot, ASCII `RUST-DME-TC1797-N20B20O0` | **REPLACED (Rust SWE)** |

### 9.1.2 Why `0x80000000..0x8001FFFF` Must Never Be Modified

The first 128 KB of PFLASH contains two irreplaceable regions:
1. **`0x80000000..0x8000FFFF` (`BTLD` / `CB`)**: The stock Bosch Customer Bootloader (`btld_000018ff`). It initializes the TC1797 PLL, validates the 4-block integrity chain at power-on, and jumps to `ASW0`'s indirect entry pointer (`*(u32*)0x800200A0 = 0x800F7F3E`).
2. **`0x80010000..0x8001FFFF` (`OTP / SBOOT / TPROT`)**: Contains Bosch's factory one-time-programmable sector and per-ECU TriCore password / TPROT metadata. Attempting to erase or write a foreign ECU's `0x80010000..0x8001FFFF` sector into another TC1797 will either be rejected by hardware OTP protection or permanently brick the MCU's boot chain.

Our linker script (`n20_dme/tc1797.ld`) explicitly defines `PFLASH (rx) : ORIGIN = 0x80000000, LENGTH = 4M`, `PSPR (rwx) : ORIGIN = 0xC0000000, LENGTH = 64K`, and `DSPR (rw) : ORIGIN = 0xD0019000, LENGTH = 6K`, and places `.text` at **`0x80020200`** — leaving `0x80020000..0x800201FF` (512 bytes) completely free for the native Bosch `ASW0` block header.

Furthermore, `tools/patch_fc200_pflash.py` enforces a hard byte-comparison assertion proving **0 bytes modified** across all four preserved regions:
- `0x80000000..0x8001FFFF` (`BTLD + OTP/TPROT`)
- `0x8017FC00..0x8017FCFF` (`Seg 1/2` validity gap)
- `0x80180000..0x8021FFFF` (`SWFL_CAL + Customer/TPROT`)
- `0x803FFC00..0x803FFCFF` (`Seg 3/4` validity gap)

### 9.1.3 `swfl_00001bc9` Four-Segment Layout & Segment 4 SWE Description Table

The packaged pure-Rust program SWE (`swfl_00001bc9.bin.029_150_001`) is exactly **`3,407,360 B` (`0x33FE00`)** and maps onto PFLASH in four contiguous slices (`SWFL_SEGMENTS` in `tools/patch_fc200_pflash.py`):

| Segment Name | SWE File Offset | Target TC1797 PFLASH | Length (Bytes) | Contents |
| :--- | :---: | :---: | :---: | :--- |
| `swfl_00001bc9_80020000` | `0x000000..0x15FBFF` | `0x80020000..0x8017FBFF` | `1,440,768` (`0x15FC00`) | 512 B `ASW0` header + Rust `.text`/`.rodata`/stubs + `ASW0` comp word |
| `swfl_00001bc9_8017FD00` | `0x15FC00..0x15FEFF` | `0x8017FD00..0x8017FFFF` | `768` (`0x000300`) | `0xC3` filler (stock MEVD17.2.9 layout) |
| `swfl_00001bc9_80220000` | `0x15FF00..0x33FAFF` | `0x80220000..0x803FFBFF` | `1,965,056` (`0x1DFC00`) | 512 B `ASW1` header + extended program region + `ASW1` comp word |
| `swfl_00001bc9_803FFD00` | `0x33FB00..0x33FDFF` | `0x803FFD00..0x803FFFFF` | `768` (`0x000300`) | SWE Description Table (`SGBMID`, unsigned RSA slot, dev info) |

Inside **Segment 4 (`0x803FFD00..0x803FFFFF`)**, `tools/package_rust_swe.py` constructs the standard BMW SWE Description Table:
- `0x803FFD00..0x803FFD07`: 8-byte `SWFL` SGBMID = `08 00 00 1B C9 1D 96 01` (`swfl_00001bc9-029.150.001`)
- `0x803FFD08..0x803FFD8B`: 132-byte (`0x84`) signature slot (4 B header + 128 B RSA-1024 slot), zero-filled (`UNSIGNED`)
- `0x803FFD8C..`: Length-prefixed development info field referencing `btld-000018ff-001.049.002` (`06 00 00 18 FF 01 31 02`) + ASCII `#MEVD17.2.9#C1#PST##RUST-DME-TC1797-N20B20O0\0\0`
- Remainder to `0x803FFFFF`: `0xC3` padding bytes.

---

## 9.2 Mathematical Specification: 100% Offline 4-Layer Bosch Checksum Engine

Commercial tuning tools routinely lock Bosch MEVD17.2.9 checksum correction behind paid online cloud servers or per-flash credits. By disassembling the stock `btld_000018ff` power-on integrity walker, we extracted and re-implemented every mathematical check in `tools/mevd1729_checksum.py` — a **zero-external-dependency Python 3 module** that verifies and solves all four integrity layers locally in milliseconds.

### 9.2.1 Global Constants & Block Chain Topology

At power-on, `BTLD` begins walking a singly-linked list of Bosch block headers rooted at `PFLASH_BASE = 0x80000000`:

```text
CB   (0x30) @ 0x80000000  --next_block-->  ASW0 (0x40) @ 0x80020000
ASW0 (0x40) @ 0x80020000  --next_block-->  ASW1 (0x50) @ 0x80220000
ASW1 (0x50) @ 0x80220000  --next_block-->  CAL  (0x60) @ 0x80180000
CAL  (0x60) @ 0x80180000  --next_block-->  0x00000000 (or 0xFFFFFFFF) [END]
```

Every layer shares four fixed 32-bit constants (little-endian):

```python
PFLASH_BASE          = 0x80000000
PFLASH_SIZE          = 0x400000    # 4,194,304 B
DEFAULT_INIT         = 0xFADECAFE  # Initial seed for all CRC-32 & SUM checksums
DEFAULT_TARGET       = 0xCAFEAFFE  # Required final residual after compensation word
VALIDITY_MAGIC       = 0xDEADBEEF  # Required 32-bit word at *(u32*)(base + 0x0C)
CRC32_POLY_REFLECTED = 0xEDB88320  # IEEE 802.3 reflected polynomial
```

Each block begins with a **52-byte (`0x34`) header** followed immediately by `nsub` **32-byte (`0x20`) sub-block descriptors** and a 4-byte table compensation word:

| Offset from `base` | Size | Field | Rust `ASW0` (`0x40`) Value | Rust `ASW1` (`0x50`) Value |
| :--- | :---: | :--- | :---: | :---: |
| `+0x00` | `4 B` | `block_id` | `0x00000040` | `0x00000050` |
| `+0x04` | `4 B` | `block_len` | `0x0015FC04` | `0x001DFC04` |
| `+0x08` | `4 B` | `next_block` | `0x80220000` (`ASW1`) | `0x80180000` (`CAL`) |
| `+0x0C` | `4 B` | `validity_ptr` | `0x8017FC00` | `0x803FFC00` |
| `+0x10` | `4 B` | `entry_ptr` | `0x800200A0` (`-> 0x800F7F3E`) | `0x00000000` |
| `+0x14` | `4 B` | `aux_ptr` | `0x80020098` | `0x00000000` |
| `+0x18..+0x23` | `12 B` | ECU Tag | `"MEVD1729__"` (`0x454D0204`, `0x37314456`, `0x5F5F3932`) | `"MEVD1729__"` (`0x454D0000`, `0x37314456`, `0x5F5F3932`) |
| `+0x24..+0x2B` | `8 B` | SGBMID | `08 00 00 1B C9 1D 96 01` (`swfl_00001bc9`) | `08 00 00 1B C9 1D 96 01` (`swfl_00001bc9`) |
| `+0x2C` | `4 B` | `nsub` | `0x00000001` | `0x00000001` |
| `+0x30` | `4 B` | `hdr_crc_comp` | Solved so Header CRC == `0xCAFEAFFE` | Solved so Header CRC == `0xCAFEAFFE` |
| `+0x34..+0x34+nsub*0x20-1` | `32*nsub B` | `sub[0..nsub-1]` | 1 descriptor (`0x00020440`) | 1 descriptor (`0x00020450`) |
| `+0x34 + nsub*0x20` | `4 B` | `tbl_crc_comp` | Solved so Table CRC == `0xCAFEAFFE` | Solved so Table CRC == `0xCAFEAFFE` |
| `+0xA0` (`ASW0` only) | `4 B` | `*entry_ptr` | `0x800F7F3E` (`stub_cstart_entry`) | `0xC3C3C3C3` (unused) |

Each 32-byte sub-block descriptor (`struct.unpack_from("<8I", data, off + 0x34 + i * 0x20)`) contains:

| Sub-Block Offset | Field | Rust `ASW0` `sub[0]` | Rust `ASW1` `sub[0]` |
| :---: | :--- | :---: | :---: |
| `+0x00` | `sub_id` | `0x00020440` | `0x00020450` |
| `+0x04` | `start_addr` (inclusive) | `0x80020000` | `0x80220000` |
| `+0x08` | `end_addr` (inclusive; comp word at `end-3..end`) | `0x8017FBFF` | `0x803FFBFF` |
| `+0x0C` | `init_val` | `0xFADECAFE` | `0xFADECAFE` |
| `+0x10` | `target_val` | `0xCAFEAFFE` | `0xCAFEAFFE` |
| `+0x14` | `prev_link_ptr` | `0x8000FB78` (or donor's) | `0x8017FB78` (or donor's) |
| `+0x18` | `curr_link_ptr` | `0x8017FB74` (or donor's) | `0x803FFB74` (or donor's) |
| `+0x1C` | `csum_type` | `0x00001010` (`SUM16+LAST32`) | `0x00001010` (`SUM16+LAST32`) |

### 9.2.2 Layer 1 & Layer 2: Header CRC-32/IEEE and Sub-Block Table CRC-32/IEEE

Bosch MEVD17.2.9 defines its CRC-32/IEEE evaluation over any byte slice $D$ with initial seed $\text{init}$ as:

$$\text{BoschCRC32}(D, \text{init}) = \text{zlib.crc32}\bigl(D,\; \text{init} \oplus \texttt{0xFFFFFFFF}\bigr) \bmod 2^{32}$$

Because Python's `zlib.crc32` pre-XORs its input state with `0xFFFFFFFF` and post-XORs its output with `0xFFFFFFFF`, passing `init ^ 0xFFFFFFFF` loads `init` (`0xFADECAFE`) directly into the internal shift register, and a valid block must produce the exact residual `0xCAFEAFFE`:

- **Layer 1 (Block Header CRC-32)**: Evaluates `base + 0x00 .. base + 0x33` (52 bytes), with the 4-byte little-endian compensation word stored at `base + 0x30`:
  $$\text{BoschCRC32}(\text{buf}[\text{base} : \text{base} + \texttt{0x34}],\; \texttt{0xFADECAFE}) = \texttt{0xCAFEAFFE}$$
- **Layer 2 (Sub-Block Table CRC-32)**: Evaluates `base + 0x00 .. base + 0x34 + nsub * 0x20 + 3`, with its 4-byte compensation word immediately following the last descriptor at `base + 0x34 + nsub * 0x20`:
  $$\text{BoschCRC32}(\text{buf}[\text{base} : \text{base} + \texttt{0x34} + \text{nsub} \cdot \texttt{0x20} + 4],\; \texttt{0xFADECAFE}) = \texttt{0xCAFEAFFE}$$

### 9.2.3 Layer 3: All Three Sub-Block Checksum Types & O(1) Algebraic Solvers

Instead of brute-forcing compensation words, `tools/mevd1729_checksum.py` solves for the exact 32-bit little-endian compensation word $w$ in **$O(1)$ algebraic time** for all three Bosch MEVD17.2.9 sub-block checksum types.

#### Type `0x1000` — `CRC32-IEEE` (Exact GF(2) 32-Step Inverse)

Let $P = D[0 : L-4]$ be the prefix excluding the trailing 4-byte compensation word $w$. Define the un-finalized shift-register states:

$$r_{\text{pre}} = \text{BoschCRC32}(P, \text{init}) \oplus \texttt{0xFFFFFFFF}, \qquad r_{\text{tgt}} = \text{target} \oplus \texttt{0xFFFFFFFF}$$

Because reflected IEEE 802.3 CRC-32 (`poly = 0xEDB88320`) is a linear transformation over $\mathbb{F}_2^{32}$, feeding 32 bits of $w$ right-shifts the register 32 times with a conditional polynomial XOR whenever the LSB is 1. Inverting a single bit-step is a left shift: if bit 31 (MSB) of $r$ is 1, the forward step must have XORed `0xEDB88320` and shifted in a 1-bit, so we reverse it via `((r ^ 0xEDB88320) << 1) | 1`; otherwise `r << 1`. Repeating 32 times yields $\text{inv}_{32}(r_{\text{tgt}})$, and the unique exact compensation word is:

$$w = \bigl(\text{inv}_{32}(r_{\text{tgt}}) \oplus r_{\text{pre}}\bigr) \bmod 2^{32}$$

Exact implementation from `tools/mevd1729_checksum.py`:

```python
def _crc32_inv32(r: int) -> int:
    r &= 0xFFFFFFFF
    for _ in range(32):
        if r & 0x80000000:
            r = (((r ^ 0xEDB88320) << 1) | 1) & 0xFFFFFFFF
        else:
            r = (r << 1) & 0xFFFFFFFF
    return r

def solve_crc32_comp(prefix: bytes, target: int = 0xCAFEAFFE, init: int = 0xFADECAFE) -> int:
    r_pre = (zlib.crc32(prefix, (init ^ 0xFFFFFFFF) & 0xFFFFFFFF) & 0xFFFFFFFF) ^ 0xFFFFFFFF
    r_tgt = (target ^ 0xFFFFFFFF) & 0xFFFFFFFF
    return (_crc32_inv32(r_tgt) ^ r_pre) & 0xFFFFFFFF
```

This runs in 32 integer loop iterations (~2 microseconds in Python) and guarantees `bosch_crc32(prefix + pack('<I', w), init) == target` with mathematical exactness.

#### Type `0x1010` — `SUM16+LAST32`

Bosch sums every 16-bit little-endian halfword in $P = D[0 : L-4]$ (requiring $L \ge 4$ and $L$ even) and adds the final 32-bit little-endian compensation word $w = D[L-4 : L]$ modulo $2^{32}$:

$$\left(\text{init} + \sum_{k=0}^{(L-4)/2 - 1} \text{u16\_le}(P[2k : 2k+2]) + w\right) \bmod 2^{32} = \text{target}$$

Solving directly for $w$ in $O(1)$:

$$w = \left(\text{target} - \text{init} - \sum_{k=0}^{(L-4)/2 - 1} \text{u16\_le}(P[2k : 2k+2])\right) \bmod 2^{32}$$

#### Type `0x1001` — `SUM32-LE`

Bosch sums every 32-bit little-endian word across the entire range $D[0 : L]$ (requiring $L \ge 4$ and $L \equiv 0 \pmod 4$):

$$\left(\text{init} + \sum_{k=0}^{L/4 - 2} \text{u32\_le}(P[4k : 4k+4]) + w\right) \bmod 2^{32} = \text{target}$$

Solving directly for $w$ in $O(1)$:

$$w = \left(\text{target} - \text{init} - \sum_{k=0}^{L/4 - 2} \text{u32\_le}(P[4k : 4k+4])\right) \bmod 2^{32}$$

> **Nested Sub-Block Ordering**: Stock Bosch `ASW0` contains nested sub-blocks (for example, an inner `0x1001` `SUM32-LE` sub-block inside an outer `0x1010` `SUM16+LAST32` sub-block). Because writing an inner compensation word mutates 4 bytes inside the outer range, `fix_pflash()` sorts all sub-blocks in **ascending range length (`end_addr - start_addr`)** — innermost first, outermost last — so an outer compensation word is never invalidated by an inner write.

### 9.2.4 Layer 4: Validity Pages & Inter-Block Chain Links

1. **Validity Pages**: Every block header's `validity_ptr` (`*(u32*)(base + 0x0C)`) points to a dedicated 256-byte flash page whose first 32-bit word must equal `0xDEADBEEF`:
   - `CB` (`0x30`): `*(u32*)0x8000FC00 == 0xDEADBEEF`
   - `ASW0` (`0x40`): `*(u32*)0x8017FC00 == 0xDEADBEEF`
   - `ASW1` (`0x50`): `*(u32*)0x803FFC00 == 0xDEADBEEF`
   - `CAL` (`0x60`): `*(u32*)0x801FFC00 == 0xDEADBEEF`
   In any real ECU bench backup these pages already contain `0xDEADBEEF` (only un-flashed PSdZData assemblies leave them erased as `0xFFFFFFFF`, which `--allow-erased-validity` accommodates).
2. **Inter-Block Chain Links**: Each sub-block descriptor carries `prev_link_ptr` (`+0x14`) and `curr_link_ptr` (`+0x18`). When both are non-zero, `BTLD` asserts equality of the 32-bit words they point to:
   $$*(\texttt{u32*})\,\text{prev\_link\_ptr} \stackrel{?}{=} *(\texttt{u32*})\,\text{curr\_link\_ptr}$$
   On stock N20B20O0 MEVD17.2.9 firmware:
   - `CB -> ASW0`: `*(u32*)0x8000FB78 == *(u32*)0x8017FB74`
   - `ASW0 -> ASW1`: `*(u32*)0x8017FB78 == *(u32*)0x803FFB74`
   - `ASW1 -> CAL`: linked from `ASW1` into immutable `CAL` (`0x80180000`)

When `patch_fc200_pflash.py` patches any real donor backup, `_sync_donor_asw_link_ptrs()` inspects the donor's original `ASW0`/`ASW1` headers first and adopts its exact `prev_link_ptr`, `curr_link_ptr`, and `next_block` pointers so **any** MEVD17.2.9 donor variant links cleanly. Then `fix_pflash(..., block_ids={0x40, 0x50}, fix_validity=False, fix_links=True)` executes in exact dependency order:

1. **Sync inter-block chain links** — writes only into mutable blocks (`ASW0`/`ASW1`), refusing to touch immutable `CB` (`0x30`) or `CAL` (`0x60`).
2. **Solve Header CRC-32/IEEE** (`base + 0x30`).
3. **Solve Sub-Block Table CRC-32/IEEE** (`base + 0x34 + nsub * 0x20`).
4. **Solve Sub-Block Checksums** sorted innermost-to-outermost (`end_addr - start_addr` ascending).
5. **Write Validity Words** (`0xDEADBEEF`) if `fix_validity=True` (skipped when `fix_validity=False` on real donor dumps whose validity pages are already `0xDEADBEEF`).

### 9.2.5 PSdZData SWE `CRC-16/ARC` & Eliminating Online Server Subscriptions

For PSdZData XML manifest packaging (`tools/package_rust_swe.py`), each `<FLASH-SEGMENT>` `<CHECKSUM>` uses **`CRC-16/ARC`** (`poly = 0x8005`, reflected `0xA001`, `init = 0x0000`, `refin = True`, `refout = True`, `xorout = 0x0000`), empirically verified against all 8 segments across stock `btld_000018ff` (`0x70FE`, `0xA697`), `swfl_00001ce7` (`0xA36F`, `0x9B3B`), and `swfl_00001bc9` (`0xEEB6`, `0x201F`, `0x0B9F`, `0x10B5`).

Solving all four Bosch PFLASH integrity layers offline in `tools/mevd1729_checksum.py` eliminates external dependencies completely:
- **Zero online server subscription or per-flash credits** needed from commercial flasher portals.
- **Zero cloud upload** of vehicle-specific donor backups containing VIN/TPROT/ISN metadata.
- **Deterministic local CI & pre-flash auditing**: every image is mathematically proven `100% PASS` before it ever reaches the CG FC200 bench harness.

> **RSA-1024 Signature & TPROT Notice**: Stock `btld_000018ff` enforces **RSA-1024 + MD5** signature verification (`SignatureKeyLength=1024`, `SignatureHashMode=MD5`, `SignatureMode=rsa`, `SignatureByteOrder=INTEL`) over `SignatureSegment1` (`0x80020000..0x8017FBFF`) and `SignatureSegment2` (`0x80220000..0x803FFBFF`) during OBD-II UDS flashing (`RoutineControl 0x31 01 02 02`). Because our open-source Rust `swfl_00001bc9` has a zeroed 132-byte signature slot (`SignatureStatus=UNSIGNED`), OBD-II flashing against a locked stock `BTLD` will be rejected. **Bench-mode / TriCore BSL flashing (CG FC200 Bosch Service Mode)** bypasses the UDS RSA check and writes the offline-checksummed 4 MB PFLASH directly.

---

## 9.3 Step-by-Step CG FC200 Bench Flashing & Donor Cloning Guide

Never perform initial firmware bring-up on your vehicle's only factory DME. Always source a used **donor Bosch MEVD17.2.9** (matching N20B20O0 PCB hardware revision), store your original factory DME untouched in a drawer, and clone your car's 64 KB DFLASH onto the donor.

### 9.3.1 Bench Pinout & Power Supply Precautions

1. **Regulated Bench PSU**: Use a clean, current-limited laboratory power supply set to **13.5 V – 13.8 V**, current limit **5.0 A** (typical MEVD17.2.9 bench draw is 0.3–0.6 A idle, peaking ~1.2 A during flash erase/write). Never use an unregulated battery charger or weak wall adapter — a voltage sag during PFLASH erase can corrupt `BTLD`.
2. **Verify CG FC200 Bench Harness Pinout**: Using the CG FC200 **BMW -> MEVD17.2.9 (TC1797) -> Bench Mode (no-open)** wiring diagram, confirm every pin with a multimeter before powering on:
   - **`KL30` (+12 V permanent)** and **`KL15` (+12 V ignition)**
   - **`GND`** (power & signal ground pins)
   - **`CAN-H` / `CAN-L`** (PT-CAN 500 kbps)
   - **`GPT1` / `GPT2`** (Bosch Service Mode timing/unlock lines — enables password-free full PFLASH/DFLASH bench read/write without prying open the sealed aluminum housing)
3. **ESD & No Hot-Plugging**: Connect all harness pins to the DME **with PSU output OFF**. Verify no shorted pins, then turn PSU output ON. Never touch or bump `KL30`/`GND` while FC200 is reading or writing.

### 9.3.2 Step 1 — Full Bench Backup of the Donor DME

1. Open CG FC200 -> **BMW -> MEVD17.2.9 (TC1797) -> Bench Mode**.
2. Click **Identify** to confirm TriCore TC1797 silicon ID and Bosch hardware number.
3. Click **Read PFLASH** -> save as `donor_orig_pflash_4mb.bin`.
4. Click **Read DFLASH** -> save as `donor_orig_dflash_64kb.bin`.
5. Immediately verify exact byte sizes and archive SHA-256 hashes on two independent drives:

```bash
ls -l donor_orig_pflash_4mb.bin donor_orig_dflash_64kb.bin
# donor_orig_pflash_4mb.bin MUST be exactly 4,194,304 bytes (0x400000)
# donor_orig_dflash_64kb.bin MUST be exactly 65,536 bytes   (0x10000)

sha256sum donor_orig_pflash_4mb.bin donor_orig_dflash_64kb.bin > donor_orig.sha256
```

6. Verify that the donor's stock PFLASH passes all 4 Bosch integrity layers offline before patching:

```bash
python3 n20_dme/tools/mevd1729_checksum.py --verify donor_orig_pflash_4mb.bin
# Expected: 4/4 blocks (CB, ASW0, ASW1, CAL), hdrCRC=OK, tblCRC=OK, validity=0xDEADBEEF(OK), OVERALL: 100% PASS
```

### 9.3.3 Step 2 — Patch ONLY `swfl_00001bc9` with Offline Checksums

Run `tools/patch_fc200_pflash.py` against the donor's 4 MB PFLASH backup and your pure-Rust `swfl_00001bc9.bin.029_150_001` (`3,407,360 B`):

```bash
python3 n20_dme/tools/patch_fc200_pflash.py \
    --backup donor_orig_pflash_4mb.bin \
    --swfl path/to/swfl_00001bc9.bin.029_150_001 \
    --out donor_rust_pflash_4mb.bin
```

`--fix-checksums` is enabled by default. Inspect every line of the console output and verify:
- All 4 `swfl_00001bc9` segments are listed as `[PATCHED]` with their `CRC-16/ARC` values.
- All 4 preserved ECU-specific regions report **`0 bytes modified [OK]`**:
  - `0x80000000..0x8001FFFF (BTLD + OTP/TPROT): 0 bytes modified [OK]`
  - `0x8017FC00..0x8017FCFF (Seg1/2 gap): 0 bytes modified [OK]`
  - `0x80180000..0x8021FFFF (SWFL_CAL + Customer/TPROT): 0 bytes modified [OK]`
  - `0x803FFC00..0x803FFCFF (Seg3/4 gap): 0 bytes modified [OK]`
- `SWFL SGBMID @ 0x803FFD00: 0800001BC91D9601`
- `OVERALL: 100% PASS`

Run an independent verification pass on the generated file:

```bash
python3 n20_dme/tools/mevd1729_checksum.py --verify donor_rust_pflash_4mb.bin
```

### 9.3.4 Step 3 — Write PFLASH in CG FC200 with **Checksum Correction = OFF**

1. In CG FC200, click **Write PFLASH** and select `donor_rust_pflash_4mb.bin`.
2. **CRITICAL SETTING**: When CG FC200 asks **"Do you want to perform Checksum Correction?"** (or displays a Checksum checkbox), select **NO / Checksum = OFF**.
   - Our 4-layer offline engine has already solved Header CRC-32, Table CRC-32, all `SUM16+LAST32` compensation words, and inter-block chain links. Turning FC200 auto-checksum ON can either fail online-server lookups or misparse our clean 1-sub-block Rust `ASW0`/`ASW1` headers.
3. Wait for the write to finish uninterrupted (~2–4 minutes).
4. Click **Read PFLASH** into `donor_readback_4mb.bin` and verify a 100% byte-for-byte match:

```bash
cmp donor_rust_pflash_4mb.bin donor_readback_4mb.bin && echo "READBACK 100% IDENTICAL"
```

### 9.3.5 Step 4 — Cloning Your Original Car's 64 KB DFLASH/ISN onto the Donor DME

For a **loose-engine dyno stand** without a vehicle FEM/BDC module, the Rust DME's `ews4` module handles standalone bench/dyno start authorization. For **on-car dyno testing** inside an actual F-series BMW, the donor DME must carry your car's 128-bit **ISN (Individual Serial Number)** and VIN in DFLASH so FEM/BDC authorizes cranking and fuel:

1. Connect your **original car's factory DME** to the CG FC200 bench harness.
2. Click **Read DFLASH** and save as `orig_car_dflash_64kb.bin` (verify `65,536 B` + SHA-256). Optionally back up `orig_car_pflash_4mb.bin` for archival safety.
3. **Disconnect your original factory DME and store it safely** — never write to it.
4. Reconnect the **donor MEVD17.2.9**.
5. Click **Write DFLASH**, load `orig_car_dflash_64kb.bin`, and write it to the donor.
6. **NEVER cross-write `orig_car_pflash_4mb.bin` onto the donor!** Always patch the **donor's own** `donor_orig_pflash_4mb.bin` so the donor retains its native `0x80010000..0x8001FFFF` OTP sector.

### 9.3.6 CG FC200 Troubleshooting & Recovery Matrix

| Symptom | Root Cause | Recovery Action |
| :--- | :--- | :--- |
| FC200 fails `Identify` in Bench Mode | Swapped `GPT1`/`GPT2`, loose `KL30`/`KL15`, or PSU < 12.5 V | Power OFF PSU, re-verify pinout, set PSU to 13.8 V / 5 A, retry `Identify` |
| `patch_fc200_pflash.py` raises `SAFETY VIOLATION` | Corrupted input or mismatched SWFL size (`!= 3,407,360 B`) | Re-verify donor backup size (`4,194,304 B`) and re-run `package_rust_swe.py` |
| Donor ECU silent on PT-CAN after flash | Flashed with FC200 Checksum ON, or broken chain link | Re-enter FC200 Bench Mode, write original `donor_orig_pflash_4mb.bin` to restore stock, then re-verify offline with `mevd1729_checksum.py --verify` and re-flash with **Checksum = OFF** |
| Car cranks but no fuel/spark on donor | Missing or mismatched 64 KB DFLASH ISN (EWS4 tamper) | Confirm `orig_car_dflash_64kb.bin` was written cleanly to donor DFLASH and readback matches `cmp` |
| OBD-II UDS flasher rejects `swfl_00001bc9` | Stock `BTLD` RSA-1024 signature check (`UNSIGNED` SWE) | Expected behavior — use CG FC200 Bench Mode instead of OBD-II UDS flashing |

---

## 9.4 Loose-Engine Dyno Stand & On-Car Dyno Bring-Up Safety Checklist

Our Rust TC1797 DME enforces six hardware-level safety interlocks in `src/actuators.rs` (`rust_dyno_actuators_step`, live telemetry at DSPR `0xD001_C980`) plus ISO 26262 EGAS Level 2/3 torque monitoring and crank-acceleration misfire fuel-cut in `src/obd_safety.rs` (`ObdSafetyState` at DSPR `0xD001_CD00`). **Software interlocks are never a substitute for physical hardware cutoffs on a live engine.**

### 9.4.1 Mandatory Pre-Start Hardware & Firmware Interlock Table

| Safety Subsystem | Firmware Constant / Register | Hard Limit / Threshold | Required Physical Dyno Verification |
| :--- | :--- | :--- | :--- |
| **Emergency Stop (E-Stop)** | `SAFETY_ESTOP` (`1 << 0`), `MSC0_CMD_SAFE_DISABLE = 0xD800_0000` | Immediate fuel + spark + throttle cut | Big red mushroom switch wired to **physically interrupt KL15 + injector/coil +12 V relay**, independent of DME software |
| **Ignition Coil Dwell** | `MAX_COIL_DWELL_US = 4500` (`GPTA0_LTCXR00`) | **`<= 4.5 ms`** (nominal 2.2–3.2 ms @ 13.8 V) | Verify on oscilloscope before enabling fuel; dwell > 6 ms overheats Bosch pencil-coil IGBTs and blows fuses |
| **HDEV5 DI Injector PW** | `MIN_INJ_PW_US = 300`, `MAX_INJ_PW_US = 8000`, `MSC0_CMD_HDEV5_ENABLE_BASE = 0xD820_0000` | **`0.3 ms .. 8.0 ms`** (65 V peak-and-hold) | Confirm 65 V boost stage disables (`0xD800_0000`) immediately when crank sync is lost (`SAFETY_NO_SYNC_CUT`) |
| **HPFP / Rail Pressure** | `MAX_HPFP_MSV_DUTY_X1000 = 900` (`GPTA1_LTCXR00`) | MSV duty **`<= 90%`**; rail 50–200 bar (LPFP ~5 bar) | Verify mechanical pressure relief valve (~220 bar) and inspect all high-pressure stainless lines for leaks before cranking |
| **Electronic Throttle (DK)** | `SAFETY_TPS_MISMATCH` (`1 << 4`), `DK_LIMP_HOME_PWM_X1000 = 70` | `tps1_mv + tps2_mv` in **`4,400..5,600 mV`**; limp `7.0%` | Perform key-on pedal sweep with engine OFF; verify smooth return to mechanical spring limp position when power is cut |
| **Wide-Band O2 (LSU 4.9)** | External dyno wideband + DME LSU 4.9 channel | Idle **`λ = 0.98–1.02`**, WOT **`λ = 0.80–0.85`** | Always run an **independent calibrated dyno wideband** (Bosch LSU 4.9 controller) and cross-check against DME readings |
| **Thermal Limit (ECT)** | `SAFETY_OVERTEMP_CUT` (`1 << 2`) | **`ECT > 118.0 °C`** (`ect_c_x10 > 1180`) | Verify electric water pump (BSD bus) & radiator fan activate cleanly; abort test if coolant exceeds 105 °C on initial stand run |
| **Oil Pressure Limit** | `SAFETY_LOW_OIL_CUT` (`1 << 3`) | **`oil_kpa < 80 kPa`** above **`1,200 RPM`** | Prime oil gallery with spark plugs out until mechanical gauge reads `>= 150 kPa` before first fire |
| **Redline / Overspeed** | `SAFETY_REDLINE_CUT` (`1 << 1`) | **`> 7,200 RPM`** (`rpm_x4 > 28800`) | Confirm soft fuel/spark cut at reduced test ceiling (e.g., 4,000 RPM) before full-sweep dyno pulls |
| **Crank Sync Loss** | `SAFETY_NO_SYNC_CUT` (`1 << 5`) | `sync_state < 1` or **`RPM < 80`** | Verify zero coil dwell and zero injector pulses when 60-2 crank sensor is unplugged |
| **EGAS L2/L3 & Misfire** | `DFC_EGAS_L2` (`840`), `DFC_EGAS_L3` (`842`), `DFC_MISFIRE` (`1107/1116/1110/1113`) | 200-rev cat-damage cut (`>= 10` events) | Monitor UDS `0x19 02 FF` and `ObdSafetyState` (`0xD001_CD00`) continuously for `egas_level == 0` and `mil_state == 0` |

### 9.4.2 Live DSPR Telemetry Inspection Points (`0xD001_C980` & `0xD001_CD00`)

During bench emulation or live UDS/RAM monitoring, inspect the two fixed DSPR telemetry structures (both cleanly below `SAFE_CSA_BASE = 0xD001_D000`):

| Struct & Base Address | Offset | Field | Nominal Healthy Running Value |
| :--- | :---: | :--- | :--- |
| `DynoActuatorState` (`0xD001_C980`) | `+0x00..+0x0C` | `coil_dwell_us[0..3]` | `2200..3500` (`<= 4500 us` hard clamp) |
| `DynoActuatorState` (`0xD001_C980`) | `+0x10..+0x1C` | `inj_pw_us[0..3]` | `600..6500` (`300..8000 us` hard clamp) |
| `DynoActuatorState` (`0xD001_C980`) | `+0x20` | `hpfp_msv_duty_x1000` | `150..650` (`<= 900` hard clamp) |
| `DynoActuatorState` (`0xD001_C980`) | `+0x24` | `dk_pwm_x1000` | `70..1000` (`70` = 7.0% mechanical limp) |
| `DynoActuatorState` (`0xD001_C980`) | `+0x28` | `safety_flags` | `0x00000000` (any non-zero bit = active interlock) |
| `DynoActuatorState` (`0xD001_C980`) | `+0x2C` | `msc0_last_cmd` | `0xD820000x` running; `0xD8000000` safe-disabled |
| `ObdSafetyState` (`0xD001_CD00`) | `+0x20` | `misfire_fuel_cut_mask` | `0x00000000` (bits 0..3 = Cyl 1..4 fuel cut) |
| `ObdSafetyState` (`0xD001_CD00`) | `+0x30` | `mil_state` | `0` (`OFF`; `1` = steady, `2` = flashing cat-damage) |
| `ObdSafetyState` (`0xD001_CD00`) | `+0x34` | `egas_level` | `0` (`OK`; `1` = L2 torque limp, `2` = L3 hard cutoff) |

### 9.4.3 Staged Bring-Up Procedure

1. **Stage 0 — Key-On Engine-Off (KOEO) Dry Check (Fuel & Coils Disconnected)**:
   - Apply 13.5 V (`KL15` ON). Confirm PT-CAN 500 kbps heartbeat and UDS `0x22` / `0x19 02 FF` diagnostic communication.
   - Verify all ambient sensor plausibilities: MAP/TMAP `~101 kPa`, ECT/IAT `~20–25 °C`, battery `12.5–13.8 V`, dual-TPS sum `~5,000 mV`, LPFP `~500 kPa` when primed.
   - Press the physical E-stop switch and confirm `SAFETY_ESTOP` latches immediately and `msc0_last_cmd == 0xD800_0000`.
2. **Stage 1 — Cranking Sync & Timing Check (Injectors Unplugged, Spark Plugs Out)**:
   - Crank on starter (~220–280 RPM). Confirm 60-2 missing-tooth lock (`sync_state >= 1`), intake/exhaust VANOS cam phase lock, and oil pressure rise (`>= 150 kPa` on mechanical gauge).
   - Probe Cylinder 1 coil trigger on an oscilloscope: confirm firing order `1-3-4-2`, dwell `<= 4.5 ms`, and base timing mark alignment at TDC with a timing light.
3. **Stage 2 — First Fire & Idle Stabilization (No Load)**:
   - Reconnect injectors and spark plugs. Station a CO2/ABC fire extinguisher within arm's reach and an assistant on the E-stop.
   - Crank and verify clean catch, HPFP ramp to ~50–80 bar idle target, stable ~750–850 RPM idle, and independent wideband reading `λ ≈ 1.00`.
   - Hold idle through warm-up to 90 °C ECT; confirm electric thermostat, BSD water pump, VANOS cam targets, and Valvetronic eccentric shaft tracking with 0 DTCs (`UDS 0x19 02 FF`).
4. **Stage 3 — Light-Load & Steady-State Dyno Cell Mapping**:
   - Step up in 500 RPM / 20% load increments on an eddy-current or water-brake dyno.
   - Monitor knock FADC window telemetry (`src/knock.rs`), exhaust gas temperature (EGT), rail pressure tracking error, and independent wideband lambda at every cell before advancing boost or spark timing.

### 9.4.4 Legal & Off-Road Dyno-Only Disclaimer

> **CRITICAL LEGAL & SAFETY DISCLAIMER — OFF-ROAD / DYNO / RESEARCH USE ONLY**
>
> This open-source Rust TC1797 DME firmware, offline checksum engine, and flashing toolchain are provided strictly for **educational, bench-emulation, and closed-course / off-road dynamometer research**. They are **NOT** type-approved, emissions-certified, or ISO 26262 ASIL-certified for operation on public roads or highways. Modifying emissions-related engine control software on a road-going vehicle may violate federal, state, or local motor-vehicle regulations (e.g., U.S. Clean Air Act, EU Euro 5/6 homologation). You assume 100% of the risk of engine damage, ECU bricking, fire, personal injury, or legal liability. **Never install experimental firmware on a public-road vehicle.**

---

## 9.5 Rebuilding from Source & Running Offline Verification

### 9.5.1 Rebuilding the Rust TC1797 4 MB Binary (`./build_rust_dme.sh`)

The build script executes a 5-stage deterministic pipeline:
1. **Rust -> LLVM IR**: Invokes `rustc --edition 2021 --target riscv32i-unknown-none-elf --crate-type=lib -C opt-level=2 -C panic=abort --emit=llvm-ir` on `src/lib.rs` to produce `build/rust_dme.ll`.
2. **LLVM IR -> Freestanding C99**: Runs `llvm_ir_to_c.py` to emit `build/rust_dme.c` with zero standard library dependencies.
3. **TriCore TC1797 Compilation & Linking**: Compiles `rust_dme.c`, `generated_tables.c`, and `flash_stubs.c` with `tricore-elf-gcc -mcpu=tc1797 -O2 -ffreestanding -nostdlib` and links them using `-Wl,--no-relax,-T,tc1797.ld` into `build/rust_dme_tc1797.elf`.
4. **4 MB PFLASH Extraction**: Runs `tricore-elf-objcopy -O binary --gap-fill=0xFF --pad-to=0x80400000` and prepends erased `0xFF` lead padding so the final `build/rust_dme_tc1797.bin` is anchored at exactly `0x80000000` (`4,194,304 B`).
5. **Size & Entrypoint Verification**: Prints `tricore-elf-size` and disassembles all five Bosch flash jump stubs via `tricore-elf-objdump`.

```bash
cd n20_dme
./build_rust_dme.sh
```

| Linker Section (`tc1797.ld`) | Exact TC1797 Address | Memory Region | Purpose |
| :--- | :---: | :---: | :--- |
| `.swe_btld` | `0x8000FD00` | `PFLASH` | Compatibility `btld_000018ff` SGBMID marker (replaced by stock `BTLD` when patched) |
| `.text` / `.rodata` | `0x80020200` | `PFLASH` | Main `no_std` Rust/C99 code & constants (leaves `0x80020000..0x800201FF` free for `ASW0` header) |
| `.multican_mo` | `0x80042308` | `PFLASH` | MultiCAN Message Object descriptor table |
| `.multican_ids` | `0x80042E90` | `PFLASH` | PT-CAN / F-CAN message ID lookup array |
| `.stub_dsm_report` | `0x80085E0E` | `PFLASH` | 4-byte TriCore `ja` jump stub to `rust_dsm_report` |
| `.stub_uds22` | `0x800EF328` | `PFLASH` | 4-byte TriCore `ja` jump stub to UDS `0x22` ReadDataByIdentifier |
| `.stub_uds19` | `0x800EFF02` | `PFLASH` | 4-byte TriCore `ja` jump stub to UDS `0x19` ReadDTCInformation |
| `.stub_cyclic` | `0x800F0000` | `PFLASH` | 4-byte TriCore `ja` jump stub to 10 ms cyclic scheduler |
| `.stub_cstart` | `0x800F7F3E` | `PFLASH` | `ENTRY(stub_cstart_entry)` — target of `ASW0` `entry_ptr` at `0x800200A0` |
| `.sgbd_idx` | `0x801CF949` | `PFLASH` | SGBD index `0F1810` (inside `SWFL_CAL`; preserved from stock `CAL` on bench) |
| `.swe_swfl_cal` | `0x801FFD00` | `PFLASH` | `swfl_00001ce7` SGBMID marker (preserved from stock `CAL` on bench) |
| `.swe_swfl_prog` | `0x803FFD00` | `PFLASH` | `swfl_00001bc9` SGBMID marker (`08 00 00 1B C9 1D 96 01`) |
| `.data` / `.bss` (`NOLOAD`) | `0xD0019000` (`6 KB`) | `DSPR` | Runtime SRAM variables initialized by `rust_dme_cstart()` |

### 9.5.2 Offline Checksum & Safe Patcher CLI Reference

```bash
# 1. Run built-in self-test for O(1) algebraic solvers (0x1000, 0x1010, 0x1001) & 4-layer engine
python3 n20_dme/tools/mevd1729_checksum.py --self-test

# 2. Run built-in self-test for safe FC200 PFLASH patcher (0 B modified in BTLD+OTP/CAL)
python3 n20_dme/tools/patch_fc200_pflash.py --self-test

# 3. Verify any 4 MB MEVD17.2.9 PFLASH image offline
python3 n20_dme/tools/mevd1729_checksum.py --verify path/to/pflash_4mb.bin

# 4. Fix all 4 integrity layers offline on ASW0 (0x40) & ASW1 (0x50) only, preserving CB & CAL
python3 n20_dme/tools/mevd1729_checksum.py \
    --fix path/to/in_4mb.bin \
    --out path/to/fixed_4mb.bin \
    --blocks 0x40,0x50 \
    --no-validity
```

#### Expected `--verify` Output on a Healthy Patched 4 MB Donor PFLASH

```text
=== Bosch MEVD17.2.9 Offline Checksum Verification (donor_rust_pflash_4mb.bin) ===
  BLOCK 0x30 (CB  ) @ 0x80000000 next=0x80020000 nsub=1 | hdrCRC=OK tblCRC=OK val@0x8000FC00=0xDEADBEEF(OK)
    sub[0] 0x00010430 [0x80000000..0x8000FBFF] type=0x1010(SUM16+LAST32) csum=OK | link_anchor *(0x8000FB78)=0x........
  BLOCK 0x40 (ASW0) @ 0x80020000 next=0x80220000 nsub=1 | hdrCRC=OK tblCRC=OK val@0x8017FC00=0xDEADBEEF(OK)
    sub[0] 0x00020440 [0x80020000..0x8017FBFF] type=0x1010(SUM16+LAST32) csum=OK | link *(0x8000FB78)=0x........ == *(0x8017FB74)=0x........ [OK]
  BLOCK 0x50 (ASW1) @ 0x80220000 next=0x80180000 nsub=1 | hdrCRC=OK tblCRC=OK val@0x803FFC00=0xDEADBEEF(OK)
    sub[0] 0x00020450 [0x80220000..0x803FFBFF] type=0x1010(SUM16+LAST32) csum=OK | link *(0x8017FB78)=0x........ == *(0x803FFB74)=0x........ [OK]
  BLOCK 0x60 (CAL ) @ 0x80180000 next=0x00000000 nsub=2 | hdrCRC=OK tblCRC=OK val@0x801FFC00=0xDEADBEEF(OK)
    sub[0] ... csum=OK
    sub[1] ... csum=OK
  OVERALL: 100% PASS
```

If any line shows `FAIL` (header CRC, table CRC, sub-block checksum, validity word, or chain link), **do not flash the image** until the discrepancy is resolved and `--verify` prints `OVERALL: 100% PASS`.

### 9.5.3 Pre-Flash & Pre-Dyno Final Sign-Off Checklist

- [ ] Donor `donor_orig_pflash_4mb.bin` (`4,194,304 B`) and `donor_orig_dflash_64kb.bin` (`65,536 B`) archived with SHA-256 on two drives.
- [ ] `patch_fc200_pflash.py` reports **`0 bytes modified [OK]`** on `BTLD+OTP`, `CAL+Customer/TPROT`, and both 256-byte validity gaps.
- [ ] `mevd1729_checksum.py --verify` reports **`OVERALL: 100% PASS`** across all 4 blocks (`CB`, `ASW0`, `ASW1`, `CAL`).
- [ ] CG FC200 PFLASH write completed with **Checksum Correction = OFF** and post-write readback matched `cmp` byte-for-byte.
- [ ] Original car factory DME untouched in storage; 64 KB DFLASH/ISN cloned to donor (for on-car dyno testing only).
- [ ] Physical E-stop, oscilloscope coil dwell (`<= 4.5 ms`), fuel leak check, oil prime (`>= 150 kPa`), and independent wideband LSU 4.9 verified before first fire.

### 9.5.4 Complete End-to-End Flow Summary

```text
  src/*.rs (no_std Rust)
        │  ./build_rust_dme.sh (rustc -> llvm_ir_to_c.py -> tricore-elf-gcc + tc1797.ld)
        ▼
  build/rust_dme_tc1797.bin (4 MB, .text @ 0x80020200, cstart @ 0x800F7F3E)
        │  tools/package_rust_swe.py (embeds 512 B ASW0/ASW1 headers + SWE Seg 4 + CRC-16/ARC)
        ▼
  swfl_00001bc9.bin.029_150_001 (3,407,360 B pure-Rust program SWE)
        │  tools/patch_fc200_pflash.py --backup donor_orig_pflash_4mb.bin --swfl ... --out ...
        │    ├─ Copies ONLY 4 swfl_00001bc9 segments (0 B touched in BTLD+OTP & CAL)
        │    ├─ Syncs donor chain-link pointers & solves 4-layer Bosch checksums offline
        │    └─ Hard-verifies 100% PASS via tools/mevd1729_checksum.py
        ▼
  donor_rust_pflash_4mb.bin  ──►  CG FC200 Bench Write (Checksum = OFF)  ──►  Dyno Bring-Up
```

---

*End of Chapter 9 — Return to the [Master Table of Contents](00_README_TABLE_OF_CONTENTS.md).*
