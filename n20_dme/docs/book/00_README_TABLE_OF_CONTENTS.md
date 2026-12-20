# Mastering the BMW N20B20O0 DME: Writing a Complete Bosch MEVD17.2.9 Firmware from Scratch

**Target Audience:** Software engineers fluent in **Java or C++** who understand basic electronics (resistors, MOSFETs, voltage dividers, oscilloscopes) and how a four-stroke turbocharged gasoline engine works, and who want to understand—and rewrite from first principles—a deterministic, bare-metal **Infineon TriCore TC1797** Digital Motor Electronics (DME) firmware in `no_std` Rust.

**Hardware Platform:** Bosch **MEVD17.2.9** (Infineon TriCore TC1797, 180 MHz CPU / 90 MHz peripheral bus, 4 MB PFLASH, 64 KB DFLASH, 128 KB DSPR, 64 KB PSPR, `PCP2` coprocessor, 211-pin automotive connector) running the BMW F30 328i **N20B20O0** 2.0L TwinScroll Turbocharged Direct-Injection inline-4 engine (firing order `1-3-4-2`, 245 hp / 350 Nm).

**Companion Source Tree:** Every register address, bitmask, DSPR struct offset, and function name in this textbook maps 1-to-1 to `n20_dme/src/` (`lib.rs`, `regs.rs`, `scu.rs`, `ports.rs`, and the 21 subsystem drivers), `tc1797.ld`, `llvm_ir_to_c.py`, and `build_rust_dme.sh`.

---

## Table of Contents

| Ch. | File | Title & Core Topics |
| :-: | :--- | :--- |
| **00** | [`00_README_TABLE_OF_CONTENTS.md`](./00_README_TABLE_OF_CONTENTS.md) | **Master Index, Reading Roadmap & Glossary** — How to navigate this textbook, study plan by engineering background, and automotive/MCU terminology reference. |
| **01** | [`01_primer_from_cpp_and_wrenches_to_ecu.md`](./01_primer_from_cpp_and_wrenches_to_ecu.md) | **Primer: From Java/C++ and Wrenches to a Bare-Metal Automotive ECU** — `no_std` determinism, MMIO volatile pointers, fixed-point integer math vs IEEE-754 floats, 2 ms vs crank-synchronous interrupts, automotive power electronics (pull-ups, low-side MOSFETs, inductive flyback, Hall vs VR sensors, 12 V ISO 7637 transients), and the physical 211-pin MEVD17.2.9 hardware architecture. |
| **02** | [`02_tricore_tc1797_architecture_and_quirks.md`](./02_tricore_tc1797_architecture_and_quirks.md) | **Infineon TriCore TC1797 Architecture, Memory Map & Quirks** — TriCore 1.3.1 dual-pipeline ISA (`A0..A15`/`D0..D15`), Context Save Areas (`PCXI`/`FCX`/`LCX`, upper/lower context, `SAFE_CSA_BASE = 0xD001_D000`), `BIV = 0x8007_B000` / `BTV` traps, complete PFLASH/DSPR/DFLASH/SFR map, SCU 180 MHz PLL & `ENDINIT` password sequence, Port `P0..P16` muxing, and the `no_std` Rust → LLVM IR → `tricore-elf-gcc` build pipeline. |
| **03** | [`03_pcp2_coprocessor_and_gpta_microcode.md`](./03_pcp2_coprocessor_and_gpta_microcode.md) | **TC1797 PCP2 Coprocessor & GPTA0/1/LTCA2 Microcode** — Offloading microsecond-accurate 60-2 crank-angle events to the TC1797 `PCP2` RISC coprocessor (`CMEM` `0xF006_0000` 128-word microcode, `PRAM` `0xF005_0000` Ch0–Ch3 mailboxes, 9× `TOS=1` SRNs, `BIV=0x8007_B000`, and `1P`/`2P`/`3P` direct-injection scheduling). |
| **04** | [`04_inputs_sensors_adc_fadc_and_waveforms.md`](./04_inputs_sensors_adc_fadc_and_waveforms.md) | **All N20B20O0 Inputs: Crank/Cam Sync, SAR ADC, CJ125 & FADC Knock DSP** — 60-2 CKP & 4-window CMP 720° phase lock, every 12-bit `ADC0..2` sensor transfer curve (MAF, MAP, TMAP, Rail, TPS, Pedal, NTCs, Oil, Vbat), Bosch `CJ125` LSU 4.9 wideband O2, and TC1797 `FADC` (`0xF010_0400`) 6.5 kHz crank-window knock detection with embedded oscillograms. |
| **05** | [`05_outputs_power_stages_asics_and_waveforms.md`](./05_outputs_power_stages_asics_and_waveforms.md) | **All N20B20O0 Outputs: Power Stages, Companion ASICs & Waveforms** — Bosch `HDEV5` 65 V peak-and-hold DI injectors (`MSC0`), smart ignition coils (`<=4500 µs` dwell safety clamp), Valvetronic III 3-phase BLDC, Dual VANOS 300 Hz solenoids, EWG & DK H-bridges, HPFP MSV, BSD 1-wire EWP, and Bosch `CY320`/`R2S2` 16×4 SPI Q&A watchdog + OL/SCG/SCB/OT fault readback. |
| **06** | [`06_engine_control_physics_calmaps_and_adaptations.md`](./06_engine_control_physics_calmaps_and_adaptations.md) | **Engine Control Physics, 3D Calibration Maps, Transients & Adaptations** — Torque-based control, pure-integer bilinear 2D/3D interpolation over all 8 N20B20O0 maps (`VE`, `ZWGRU`, `LAMFA`, `PLSOL`, `HUBEV`, `WNWSE`/`WNWSA`, `WL_ECT`, `SZOUT`) + `"N20C"` CAL-flash override, wall-wetting & DFCO, EGT/cat thermal protection (`λ=0.78`), STFT/LTFT/octane learning, and `DFLASH` `"NVM1"` CRC-32 persistence. |
| **07** | [`07_vehicle_buses_flexray_can_ews4_and_variants.md`](./07_vehicle_buses_flexray_can_ews4_and_variants.md) | **Vehicle Buses (PT-CAN, FlexRay ERAY), EWS4 AES-128 & Variant Coding** — `MultiCAN` 500 kbps frames, FlexRay `ERAY` (`0xF001_0000`, 80 MHz, Slot 103), FIPS-197 AES-128 `EWS4` immobilizer & DFLASH ISN handshake, KL15/KL50 Start-Button state machine, and runtime BMW N20/N26 variant coding (`N26 PremAir`, `ZF8HP`/`6MT`, `RWD`/`xDrive`, `US/EU/CN GPF`). |
| **08** | [`08_diagnostics_dsm_plausibility_obd_and_uds.md`](./08_diagnostics_dsm_plausibility_obd_and_uds.md) | **Diagnostics: DSM/DFES, 24 Sensor Plausibility Monitors, OBD-II & UDS** — Bosch DSM/DFES (`1,327` DFC→DTC24 mappings & Freeze Frames), all 24 electrical/rationality sensor monitors (`M00..M23`) + FIM inhibition, crank-accel misfire & ISO 26262 EGAS L2/L3 safety, and complete UDS (`547` DIDs, `0x19`/`0x22`/`0x27`/`0x2F`/`0x31`) + OBD-II Modes `0x01`/`0x02`/`0x06`/`0x09`. |
| **09** | [`09_bosch_checksums_flashing_and_donor_dyno_guide.md`](./09_bosch_checksums_flashing_and_donor_dyno_guide.md) | **4-Layer Bosch Checksums, CG FC200 Bench Flashing & Donor Dyno Bring-Up** — 4 MB PFLASH map (`BTLD+OTP` vs `ASW0`/`ASW1`/`CAL`), 100% offline 4-layer checksum math (`0x1000`/`0x1010`/`0x1001`, `0xFADECAFE→0xCAFEAFFE`, `0xDEADBEEF`, chain links), CG FC200 Checksum-OFF bench flashing, donor DFLASH/ISN cloning, and loose-engine/on-car dyno safety checklist. |

---

## Reading Roadmap for Java / C++ Engineers

### Track A: Full From-Scratch Mastery (Recommended)
1. **Zero-to-Silicon Foundation (Chapters 01–02):** Read sequentially without skipping. Chapter 01 translates backend Java/C++ habits into bare-metal deterministic control and explains the physical 12 V power electronics on the MEVD17.2.9 PCB. Chapter 02 gives you complete mastery over the TriCore TC1797 CPU, its hardware Context Save Areas (CSAs), the exact byte-by-byte DSPR/PFLASH memory map, `ENDINIT` protection, and the `no_std` Rust build pipeline.
2. **Real-Time Engine Mechanics (Chapters 03–05):** Follow air, fuel, and spark through the N20B20O0—starting with knowing *where* the crankshaft is to `0.1°` (Ch. 03), firing HDEV5 injectors and IGBT coils on microsecond deadlines (Ch. 04), and regulating valve lift, cam phase, boost, and cooling (Ch. 05).
3. **Sensing, Intelligence & Safety (Chapters 06–08):** Learn how the DME reads sensors and detects wiring/rationality faults (Ch. 06), computes torque/fuel/spark targets via 3D maps and `DFLASH` NVM learning (Ch. 07), and integrates with the BMW F30 chassis networks, immobilizer, and diagnostic testers (Ch. 08).
4. **Deployment & Verification (Chapter 09):** Seal the 4 MB PFLASH binary with valid Bosch headers and 4-layer checksums, flash on the bench, and verify every subsystem in SIL/HIL before cranking an engine.

### Track B: Quick Reference by Subsystem
- **Bringing up a new TriCore board / debugging traps?** Jump straight to **Ch. 02** (`2.2` CSAs, `2.3` BIV/BTV traps, `2.5` `ENDINIT`, `2.6` Port mux).
- **Tuning fuel, spark, boost, or knock tables?** Read **Ch. 04** + **Ch. 07** (`src/calmaps.rs` & `0x801F_F000` CAL-flash override).
- **Building a bench tester or diagnostic tool?** Read **Ch. 08** + **Ch. 09** (PT-CAN IDs, EWS4 AES-128, UDS `0x22`/`0x19`/`0x2F`/`0x31`).

---

## Conventions & Source Module Cross-Reference

- **Addresses & Hex:** All 32-bit addresses use Rust underscore grouping (e.g., `0xD001_D000`, `0xF000_05F0`) matching `src/regs.rs`.
- **Fixed-Point Naming:** Suffixes `_x4`, `_x10`, `_x100`, `_x1000` denote integer scaling factors (`rpm_x4 = 3200` means `800.00 rpm`; `vvt_lift_mm_x100 = 990` means `9.90 mm`).
- **Bosch RAM Symbols:** Mixed-case names like `RAM_NMOT_W`, `RAM_TMOT`, `RAM_PRIST_W`, `RAM_HUBEV_IST` match Bosch MEVD17.2.9's factory DSPR/PSPR addresses for 100% diagnostic compatibility.

| Chapter | Companion Rust Modules (`src/`) & Tooling |
| :---: | :--- |
| **Ch. 01–02** | `lib.rs`, `regs.rs`, `scu.rs`, `ports.rs`, `tc1797.ld`, `llvm_ir_to_c.py`, `build_rust_dme.sh` |
| **Ch. 03** | `pcp2.rs` |
| **Ch. 04** | `crank.rs`, `sensors.rs`, `knock.rs` |
| **Ch. 05** | `actuators.rs`, `mechatronics.rs`, `asic.rs`, `cy320.rs` |
| **Ch. 06** | `control.rs`, `calmaps.rs`, `thermal_transient.rs`, `adaptations.rs` |
| **Ch. 07** | `can.rs`, `flexray.rs`, `ews4.rs`, `chassis.rs`, `variants.rs` |
| **Ch. 08** | `dsm.rs`, `plausibility.rs`, `obd_safety.rs`, `uds.rs`, `uds_services.rs` |
| **Ch. 09** | `tools/mevd1729_checksum.py`, `tools/package_rust_swe.py`, `tools/patch_fc200_pflash.py` |

---

## Glossary of Key Automotive & Microcontroller Terms

| Term | Meaning in This Textbook |
| :--- | :--- |
| **ABE** | *Actuator Bank Enable* — hardware safety line driven by the Bosch `CY320` ASIC; if the CPU misses its SPI Q&A watchdog window, `ABE` drops low and physically cuts power to coils and injectors. |
| **BDC / FEM_BODY** | *Front Electronic Module* — BMW F30 body gateway sending `KL15` wake, Start/Stop button state, brake switch, and EWS4 immobilizer challenges to the DME. |
| **BIV / BTV** | *Base Interrupt Vector* (`0x8007_B000`) / *Base Trap Vector* — TriCore Core Special Function Registers pointing to the hardware interrupt and exception tables in PFLASH. |
| **BSD** | *Bit-Serial Data* — BMW single-wire 1200-baud UART bus (`ASC0` @ `0xF000_0A00`) connecting the DME to the Electric Water Pump (EWP), alternator, IBS battery sensor, and oil condition sensor. |
| **CSA** | *Context Save Area* — TriCore hardware-managed linked list of 64-byte blocks in DSPR (`SAFE_CSA_BASE = 0xD001_D000`) where the CPU automatically saves 16 registers on every function call or interrupt. |
| **DFC / DFES / DSM** | *Diagnostic Fault Check / Fault Event Storage / Diagnostic System Manager* — Bosch's fault-debouncing engine and 20-slot DSPR fault memory mapping internal DFC indices (`0..1326`) to 24-bit BMW DTCs. |
| **DFLASH / PFLASH** | *Data Flash* (64 KB @ `0xAF00_0000`, EEPROM emulation for EWS4 ISN and NVM adaptations) / *Program Flash* (4 MB @ `0x8000_0000`, executable firmware and calibration maps). |
| **DK / EWG / HPFP** | *Drosselklappe* (electronic throttle) / *Electronic Wastegate* / *High-Pressure Fuel Pump* (up to 200 bar, metered by the cam-synchronized `MSV` solenoid valve). |
| **DME** | *Digital Motor Electronics* — BMW's name for the Engine Control Unit (ECU). |
| **DSPR / PSPR** | *Data Scratch-Pad RAM* (128 KB @ `0xD000_0000`, zero-wait-state data & CSA RAM) / *Program Scratch-Pad RAM* (64 KB @ `0xC000_0000`, fast code & Bosch live sensor/target RAM). |
| **EGAS (L1/L2/L3)** | Three-level ISO 26262 automotive safety architecture: Level 1 (normal engine control), Level 2 (independent torque plausibility monitoring), Level 3 (CPU/watchdog hardware self-check via `CY320`). |
| **ENDINIT** | *End-of-Initialization* hardware lock bit (`SCU_WDT_CON0` bit 0); prevents runaway software from accidentally modifying clocks, watchdogs, pin drive strengths, or memory protection registers. |
| **EWS4 / ISN** | *Elektronische Wegfahrsperre 4* — BMW FIPS-197 AES-128 immobilizer handshake using a 16-byte Individual Serial Number (`ISN`) stored in `DFLASH` (`0xAF00_0000`). |
| **FADC / SAR ADC** | *Fast ADC* (`0xF010_0400`, dedicated high-speed knock-sensor sampling) / *Successive-Approximation ADC* (`ADC0..2` @ `0xF010_1000..1800`, 12-bit general analog sensors). |
| **GPTA / LTCA** | *General Purpose Timer Array* (`GPTA0`/`GPTA1`) and *Local Timer Cell Array* (`LTCA2`) — TC1797 hardware timer fabric generating microsecond-accurate PWM, coil dwell, and injector pulses. |
| **HDEV5** | Bosch 5th-generation solenoid Direct Injection fuel injector driven with a ~65 V boost peak followed by a regulated hold current via `MSC0` bank control. |
| **KL15 / KL30 / KL50** | DIN 72552 automotive terminal names: `KL30` = permanent battery +12 V, `KL15` = ignition-switched +12 V, `KL50` = starter solenoid engage (`KL87` = DME main-relay switched +12 V). |
| **MMIO / SFR** | *Memory-Mapped I/O* / *Special Function Register* — hardware peripheral control registers accessed via volatile reads/writes at fixed addresses (`0xF000_0000..0xF030_FFFF`). |
| **PCP2** | *Peripheral Control Processor 2* — TC1797's built-in 32-bit RISC coprocessor (`PRAM` @ `0xF005_0000`, `CMEM` @ `0xF006_0000`) that services crank-tooth and actuator interrupts without stalling the main CPU. |
| **PT-CAN / FlexRay** | *Powertrain CAN* (500 kbps `MultiCAN`) and *FlexRay* (10 Mbps deterministic TDMA `ERAY`) — the two high-speed vehicle networks linking DME, transmission (`EGS`), DSC, and `FEM_BODY`. |
| **SWE / SGBMID** | *Software Entity* / *Steuergerätebeschreibungsmodul-ID* — BMW flash partition identity records (`btld`, `swfl`) placed at fixed PFLASH addresses (`0x8000_FD00`, `0x801F_FD00`, `0x803F_FD00`). |
| **UDS** | *Unified Diagnostic Services* (ISO 14229) — request/response diagnostic protocol over CAN (`0x22` ReadDataByIdentifier, `0x19` ReadDTCInformation, `0x27` SecurityAccess, `0x2F` IOControl, `0x31` RoutineControl). |
| **VANOS / VVT III** | BMW's variable camshaft timing (*Variable Nockenwellensteuerung*) and 3rd-generation *Valvetronic* continuous intake valve lift system (`0.30..9.90 mm`). |
