# bimmer_ecu

Open-source, clean-room `no_std` Rust ECU firmware, silicon hardware documentation, and offline flashing/checksum toolchains for BMW F-series control units.

## Repository Structure

```text
bimmer_ecu/
├── n20_dme/            # BMW N20B20O0 Bosch MEVD17.2.9 (Infineon TriCore TC1797) DME
│   ├── src/            # no_std Rust bare-metal DME firmware (actuators, crank/cam, knock, CAN, UDS, OBD)
│   ├── tools/          # Offline 4-layer Bosch checksum engine, FC200 safe PFLASH patcher, SWE packager
│   ├── docs/
│   │   ├── book/       # 9-Chapter N20 DME Master Textbook
│   │   └── images/     # Technical SVG diagrams (memory maps, waveforms, checksum flow)
│   ├── tc1797.ld       # TriCore TC1797 4 MB PFLASH + DSPR linker script
│   └── build_rust_dme.sh
├── n55_dme/            # (Planned) BMW N55 Bosch MEVD17.2.6 / MEVD17.2.G DME
├── fem_body/           # (Planned) BMW F-series Front Electronic Module (FEM / BDC)
└── egs_8hp/            # (Planned) ZF 8HP Transmission Control Unit (EGS)
```

## Documentation

Start with the complete 9-chapter engineering textbook covering Infineon TriCore TC1797 architecture, N20B20O0 sensors/actuators, direct injection, Valvetronic/VANOS, CAN/FlexRay/UDS diagnostics, and offline Bosch flashing:

- **[N20 DME Master Textbook — Table of Contents](n20_dme/docs/book/00_README_TABLE_OF_CONTENTS.md)**
- **[Chapter 9: Bosch Checksums, Bench Flashing & Donor Dyno Guide](n20_dme/docs/book/09_bosch_checksums_flashing_and_donor_dyno_guide.md)**

## Quickstart (`n20_dme`)

### 1. Build the 4 MB TriCore TC1797 Firmware Binary

```bash
cd n20_dme
./build_rust_dme.sh
```

Compiles `no_std` Rust (`src/lib.rs`) via LLVM IR -> freestanding C99 -> `tricore-elf-gcc -mcpu=tc1797` linked with `tc1797.ld`, producing `build/rust_dme_tc1797.elf` and `build/rust_dme_tc1797.bin` (4 MB PFLASH anchored at `0x80000000`).

### 2. Run 100% Offline Bosch MEVD17.2.9 Checksum Verification

```bash
# Run built-in algebraic solver & 4-layer integrity self-test
python3 n20_dme/tools/mevd1729_checksum.py --self-test

# Verify any 4 MB MEVD17.2.9 PFLASH dump offline
python3 n20_dme/tools/mevd1729_checksum.py --verify path/to/pflash_4mb.bin
```

### 3. Safely Patch a Donor CG FC200 4 MB PFLASH Backup

```bash
# Run safe patcher self-test (verifies 0 bytes touched in BTLD+OTP & CAL)
python3 n20_dme/tools/patch_fc200_pflash.py --self-test

# Patch ONLY swfl_00001bc9 into a donor 4 MB backup with offline checksums enabled
python3 n20_dme/tools/patch_fc200_pflash.py \
    --backup donor_orig_pflash_4mb.bin \
    --swfl path/to/swfl_00001bc9.bin.029_150_001 \
    --out donor_rust_pflash_4mb.bin
```

Flash `donor_rust_pflash_4mb.bin` to a **donor MEVD17.2.9** on the bench with **CG FC200 Checksum Correction = OFF**.

## Safety & Legal Notice

This project is strictly for **educational, bench-emulation, and closed-course / off-road dynamometer research**. Do **NOT** flash experimental firmware onto a public-road vehicle. No proprietary OEM firmware binaries are included in this repository.
