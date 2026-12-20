# Chapter 2: Infineon TriCore TC1797 Silicon Architecture, Memory Map & Quirks

To write a drop-in firmware for a Bosch MEVD17.2.9, you cannot treat the microcontroller as a generic 32-bit black box. The **Infineon TriCore TC1797** was engineered from day one for real-time powertrain control—fusing three traditionally separate architectures into a single 180 MHz die:
1. A **32-bit RISC microcontroller** (bit-field instructions, deterministic branching, rich peripheral fabric).
2. A **Digital Signal Processor (DSP)** (single-cycle multiply-accumulate and saturating arithmetic for knock filtering and PID loops).
3. A **Hardware Real-Time Context Switcher** (silicon-managed Context Save Areas for sub-50-nanosecond function calls and interrupts).

This chapter gives you an exhaustive, silicon-accurate reference to the TC1797 as used in `n20_dme`: its dual-pipeline ISA, its famous **Context Save Areas (CSAs)** and why `SAFE_CSA_BASE = 0xD001_D000` is sacred, its `BIV`/`BTV` interrupt & trap architecture, the complete byte-by-byte physical memory map (including every fixed DSPR telemetry struct), the `SCU` 180 MHz PLL & `ENDINIT` password protocol (`src/scu.rs`), the 17 GPIO ports `P0..P16` (`src/ports.rs`), and the `no_std` Rust → LLVM IR → `tricore-elf-gcc` build pipeline (`tc1797.ld`, `llvm_ir_to_c.py`, `build_rust_dme.sh`).

![TC1797 Architecture](../images/01_tc1797_architecture_and_memory_map.svg)

---

## 2.1 TriCore 1.3.1 Dual-Pipeline ISA & Register File (`A0..A15` / `D0..D15`)

The TC1797 implements the **TriCore 1.3.1** 32-bit **Little-Endian** Instruction Set Architecture. Unlike ARM Cortex-M (`R0..R15`) or RISC-V (`x0..x31`), which keep pointers and integers in one shared register bank, TriCore physically splits its 32 general-purpose registers into **two independent 16-register files**:

- **Data Registers (`D0..D15`, 32-bit each):** Exclusively hold numbers—integer arithmetic, bitwise operations, shifts, DSP multiply-accumulate, and comparisons. Adjacent even/odd pairs (`E0 = D0:D1`, `E2 = D2:D3`, ..., `E14 = D14:D15`) act as 64-bit extended registers for `i64`/`u64` math and 32×32→64 multiplies.
- **Address Registers (`A0..A15`, 32-bit each):** Exclusively hold memory addresses—pointers, struct bases, stack pointer, return address, and global small-data pointers.

### Superscalar Dual-Issue Without Out-of-Order Unpredictability
Why separate `A` and `D` registers? Because the TC1797 contains **two parallel execution pipelines** (plus a third zero-overhead hardware loop pipeline):
1. **Integer / MAC Pipeline (IP):** Executes ALU, shift, bit-field, and DSP instructions on `D0..D15`.
2. **Load / Store Pipeline (LS):** Computes effective addresses on `A0..A15` and fetches/stores DSPR/PSPR/SFR words simultaneously.

In a single 180 MHz clock cycle (**5.56 ns**), the TC1797 can dual-issue one IP instruction and one LS instruction in lockstep—achieving up to 2 instructions per cycle while remaining **strictly in-order** so Worst-Case Execution Time (WCET) stays 100% deterministic.

### TriCore EABI Register Roles & Calling Convention

| Registers | CSA Context | EABI / Hardware Role |
| :--- | :---: | :--- |
| `D0..D1` | Lower | Scratch / 64-bit return high word |
| `D2..D3` | Lower | Integer return value (`D2`, or `E2 = D2:D3` for 64-bit) |
| `D4..D7` | Lower | First 4 integer function arguments (`arg0..arg3`) |
| `D8..D14` | **Upper** | Callee-saved data registers (automatically saved by hardware `CALL`!) |
| `D15` | **Upper** | Callee-saved + implicit register for compact 16-bit instructions & Trap ID (`TIN`) |
| `A0`, `A1` | Global | Small-data / literal-pool base pointers (fixed at boot, **never** saved in CSAs) |
| `A2..A3` | Lower | Pointer return value (`A2`) & scratch pointer |
| `A4..A7` | Lower | First 4 pointer function arguments |
| `A8`, `A9` | Global | OS / system global pointers (fixed at boot, **never** saved in CSAs) |
| `A10` | **Upper** | **Stack Pointer (`SP`)** — grows downward toward lower addresses |
| `A11` | **Upper** | **Return Address (`RA`)** — hardware link register updated by `CALL` |
| `A12..A14` | **Upper** | Callee-saved address registers |
| `A15` | **Upper** | Callee-saved + implicit base pointer for compact 16-bit load/store ops |

> **Mixed 16-bit & 32-bit Opcodes:** TriCore freely interleaves 16-bit and 32-bit instructions in the same instruction stream with zero mode-switching penalty (unlike ARM/Thumb), keeping `.text` compact inside `swfl_00001bc9` (`0x8002_0200..0x8004_2307`).

---

## 2.2 Context Save Areas (CSAs): TriCore's Hardware Linked List

If you come from x86, ARM, or RISC-V, **this is the single most important architectural difference on the TC1797**.

On ARM or x86, calling a function (`BL` / `CALL`) or taking an interrupt pushes registers onto the software stack pointed to by `SP`. **TriCore does NOT save registers on the stack.** Instead, the TC1797 silicon manages a **hardware singly linked list of 64-byte blocks in DSPR** called **Context Save Areas (CSAs)**.

### Upper Context vs. Lower Context (64 Bytes Each, 64-Byte Aligned)

```
  UPPER CONTEXT (Automatic on CALL / ISR / Trap)      LOWER CONTEXT (Explicit SVLCX / RSLCX)
  +0x00: PCXI  (Previous Context Link Word)           +0x00: PCXI  (Previous Context Link Word)
  +0x04: PSW   (Program Status Word)                  +0x04: A11   (Return Address)
  +0x08: A10   (Stack Pointer SP)                     +0x08: A2
  +0x0C: A11   (Return Address RA)                    +0x0C: A3
  +0x10: D8                                           +0x10: D0
  +0x14: D9                                           +0x14: D1
  +0x18: D10                                          +0x18: D2
  +0x1C: D11                                          +0x1C: D3
  +0x20: A12                                          +0x20: A4
  +0x24: A13                                          +0x24: A5
  +0x28: A14                                          +0x28: A6
  +0x2C: A15                                          +0x2C: A7
  +0x30: D12                                          +0x30: D4
  +0x34: D13                                          +0x34: D5
  +0x38: D14                                          +0x38: D6
  +0x3C: D15                                          +0x3C: D7
```

- **On every `CALL`, Interrupt, or Trap:** The CPU hardware atomically pops one 64-byte CSA off the free list and burst-writes all 16 Upper Context words in **~4 clock cycles** (22 ns at 180 MHz!). On `RET` or `RFE`, hardware restores all 16 words and pushes the CSA back onto the free list automatically.
- **When Lower Context Is Used:** Interrupt handlers (or functions that need extra scratch registers) execute `SVLCX` (*Save Lower Context*) on entry and `RSLCX` (*Restore Lower Context*) before `RFE`, popping a second 64-byte CSA.

### How `PCXI`, `FCX`, and `LCX` Link Words Work
Three Core Special Function Registers (CSFRs, accessed via `MFCR`/`MTCR`) govern the CSA pool:
1. **`PCXI` (Previous Context Information):** Points to the head of the *active* (saved) context chain. Also stores bit 22 `UL` (`1` = Upper, `0` = Lower), bit 23 `PIE` (Previous Interrupt Enable), and bits `[31:24]` `PCPN` (Previous CPU Priority Number).
2. **`FCX` (Free Context List Head):** Points to the next available 64-byte CSA. Inside each free CSA, word `+0x00` holds the link word to the *next* free CSA.
3. **`LCX` (Free Context List Limit):** Safety watermark. If `FCX == LCX` during a `CALL` or interrupt, hardware immediately raises a **Class 3 Context Management Trap (`FCU` — Free Context List Depletion)** before overflowing into adjacent RAM!

#### Worked Link-Word Encoding Example
A 20-bit CSA link word packs a 4-bit segment (`bits[19:16]`) and a 16-bit 64-byte block index (`bits[15:0]`):

$$\text{Physical Address} = (\text{PCXS} \ll 28) \mid (\text{PCXO} \ll 6)$$

For our CSA pool base **`SAFE_CSA_BASE = 0xD001_D000`**:
- Segment `PCXS` = `0xD`
- Offset `PCXO` = `0x1D000 >> 6` = `0x0740`
- Link word = **`0x000D_0740`**!
- The next 64-byte CSA at `0xD001_D040` has link word `0x000D_0741`, continuing up to `0xD001_FFC0` (`0x000D_07FF`) — exactly **192 CSAs** (`12,288 bytes = 12 KB`).

### Why `SAFE_CSA_BASE = 0xD001_D000` Is Critical (Preventing Silent Corruption)
On the Bosch MEVD17.2.9, DSPR (`0xD000_0000..0xD001_FFFF`, 128 KB) is densely populated with:
- Bosch live RAM & BMW-ASW mirrors (`0xD000_0000..0xD000_6FFF`)
- Bosch DSM/DFES fault tables (`0xD001_2ABF..0xD001_AF99`)
- Our linker `.data`/`.bss` (`0xD001_9000..0xD001_A7FF`)
- All 19 fixed DSPR telemetry structs (`0xD001_B800..0xD001_CF7F`)

If boot code placed `FCX` lower (e.g. `0xD001_A000` or `0xD001_C800`), the very first nested `CALL` would silently stamp 64 bytes of CPU registers straight across `DSPR_DFC_STATUS`, `RustActuatorOut`, or `CrankSyncState`! Conversely, placing any struct at or above `0xD001_D000` guarantees it will be clobbered on the next interrupt.

Therefore, every module in `n20_dme` obeys the hard architectural invariant:
- **All static RAM & fixed telemetry structs end at `0xD001_CF7F`** (leaving a 128-byte guard gap `0xD001_CF80..0xD001_CFFF`).
- **`0xD001_D000..0xD001_FFFF` (`SAFE_CSA_BASE`, 12 KB)** belongs exclusively to the hardware CSA linked list and downward call stack.

---

## 2.3 Interrupt (`BIV = 0x8007_B000`) & Trap (`BTV`) Dispatch

TriCore cleanly separates **asynchronous hardware interrupts** from **synchronous CPU exceptions (traps)**.

### Hardware Interrupt Vector Table (`BIV = 0x8007_B000`)
The `BIV` CSFR holds the base address of the interrupt vector table. On Bosch MEVD17.2.9 (captured in Phase 1A and codified in `src/pcp2.rs` as `pub const TC1797_BIV_BASE: u32 = 0x8007_B000`), every priority level `SRPN` (`1..255`) owns a **32-byte code slot** at:

$$\text{ISR Entry Address} = \text{BIV} + (\text{SRPN} \times 32) = \texttt{0x8007\_B000} + (\text{SRPN} \ll 5)$$

Notice how clean this is: there is no single IRQ dispatcher that has to poll 20 peripheral status registers! Each peripheral exposes a **Service Request Control Register (`SRC`)** whose low 16 bits route the interrupt directly:
- `SRPN` (`bits[7:0]`): Priority (`1..255`; higher wins, `0` = never arbitrated).
- `TOS` (`bits[11:10]`): Type of Service — **`0`** routes to the main TriCore CPU (`BIV`), while **`1`** routes to the **`PCP2` coprocessor**!
- `SRE` (`bit 12`): Service Request Enable (`1` = armed).

Examples directly from `src/scu.rs` and `src/pcp2.rs`:
- `STM_SRC0` (`0xF000_02FC`) = `0x0000_5007` $\implies$ `SRE=1`, `TOS=0` (CPU), `SRPN=0x07` $\to$ jumps to `0x8007_B0E0`.
- `STM_SRC1` (`0xF000_02F8`) = `0x0000_5008` $\implies$ `SRE=1`, `TOS=0` (CPU), `SRPN=0x08` $\to$ jumps to `0x8007_B100`.
- `PCP_SRC0..3` (`src/pcp2.rs`) = `0x0000_1030..0x0000_1033` $\implies$ `SRE=1`, `TOS=0` (CPU), `SRPN=0x30..0x33` (Ch0 crank, Ch1 DI, Ch2 coil, Ch3 HPFP completion notifications to CPU `BIV`).

### Trap Vector Table (`BTV`) — The 8 Hardware Trap Classes
Synchronous CPU exceptions jump to `BTV + (Class * 32)` with the specific **Trap Identification Number (`TIN`)** loaded into `D15`:

| Class | Name | Common Causes When Developing TC1797 DME Firmware |
| :---: | :--- | :--- |
| **0** | MMU | Virtual memory / TLB miss (unused in flat physical MEVD17.2.9 mode) |
| **1** | Internal Protection | Writing an `ENDINIT`-protected SFR while `SCU_WDT_CON0.ENDINIT == 1` |
| **2** | Instruction Errors | Illegal opcode, unaligned 32-bit/16-bit memory access (`rd32` on odd address) |
| **3** | Context Management | `FCX == LCX` (CSA pool exhausted), or corrupted `PCXI` link word |
| **4** | System Bus / Peripheral | Accessing a peripheral SFR whose clock is still disabled (`*_CLC.DISR == 1`)! |
| **5** | Assertion | Integer overflow trap (`TRAPV`) |
| **6** | System Call | Explicit `SYSCALL` instruction |
| **7** | Non-Maskable Interrupt | External NMI pin or Watchdog pre-warning |

> **TC1797 Gotcha #1 (Class 4 Bus Trap on Disabled Peripherals):** Every TC1797 peripheral (`STM`, `FADC`, `ADC0..2`, `GPTA0/1`, `MultiCAN`, `PCP2`, `ASC0`) boots with its module clock **gated OFF** (`*_CLC = 1`). Reading or writing any register in that module before unlocking `ENDINIT` and writing `*_CLC = 0x0000_0000` causes an instant **Class 4 System Bus Trap**. Always enable `CLC` first!

---

## 2.4 Complete TC1797 & MEVD17.2.9 Physical Memory Map

The TC1797 divides its 4 GB address space into 16 segments (`0x0..0xF`). One critical TriCore rule: **Segment `0x8` (`0x8000_0000`) and Segment `0xA` (`0xA000_0000`) map to the exact same 4 MB PFLASH silicon**:
- **`0x8000_0000..0x803F_FFFF` (Cached):** Used for code execution and `.rodata` (accelerated by the 16 KB Instruction Cache).
- **`0xA000_0000..0xA03F_FFFF` (Non-Cached):** Used by flash programming drivers and checksum scanners that must read physical flash directly without stale cache lines.

### Top-Level Silicon Address Map

| Address Range | Size | Memory Region | Role in Bosch MEVD17.2.9 `n20_dme` |
| :--- | :---: | :--- | :--- |
| `0x8000_0000..0x803F_FFFF` | 4 MB | **PFLASH (Cached)** | Executable firmware, SWE SGBMID headers, MultiCAN tables, flash stubs, 3D calibration maps |
| `0xA000_0000..0xA03F_FFFF` | 4 MB | **PFLASH (Uncached)** | Uncached physical mirror of 4 MB PFLASH |
| `0xAF00_0000..0xAF00_FFFF` | 64 KB | **DFLASH** | EEPROM emulation: 16-byte EWS4 `ISN` @ `0xAF00_0000`; 128-byte NVM Adaptation block @ `0xAF00_E000` |
| `0xC000_0000..0xC000_FFFF` | 64 KB | **PSPR** | Program Scratch-Pad RAM; holds Bosch live sensor/target variables (`RAM_NSOL_W`, `RAM_TMOT`, `RAM_PRIST_W`, `RAM_HUBEV_IST`, `RAM_WNWSE_W`, etc.) |
| `0xD000_0000..0xD001_FFFF` | 128 KB | **DSPR** | Zero-wait-state Data Scratch-Pad RAM: Bosch RAM, DSM/DFES fault memory, linker `.data`/`.bss`, all 19 fixed telemetry structs, and CSA pool |
| `0xF000_0000..0xF030_FFFF` | ~3.1 MB | **Peripheral SFRs** | `STM`, `SCU`, `ASC0`, `P0..P11`, `GPTA0/1`, `LTCA2`, `MultiCAN`, `PCP2`, `FADC`, `SSC0/1`, `ADC0..2`, `ERAY`, `P12..P16` |

### Exact 4 MB PFLASH Partition Map (`tc1797.ld`)

| PFLASH Address | Linker Section / Symbol | Purpose |
| :--- | :--- | :--- |
| `0x8000_FD00` | `.swe_btld` | Bootloader SWE SGBMID (`btld_000018ff` compat identity) |
| `0x8002_0000..0x8002_01FF` | *(Reserved 512 B)* | Native Bosch MEVD17.2.9 ASW0 (`0x40`) block header + sub-block table + `entry_ptr` (`0x800200A0 -> 0x800F7F3E`) |
| `0x8002_0200..0x8004_2307` | `.text` + `.rodata` | Main compiled Rust/C firmware & constant tables strictly inside `swfl_00001bc9` |
| `0x8004_2308` | `.multican_mo` | MultiCAN Message Object descriptor table (`generated_tables.c`) |
| `0x8004_2E90` | `.multican_ids` | MultiCAN CAN ID array (`generated_tables.c`) |
| `0x8007_B000` | `TC1797_BIV_BASE` | Hardware Interrupt Vector Table (`BIV`) |
| `0x8008_5E0E` | `.stub_dsm_report` | 4-byte TriCore `ja` jump stub $\to$ `rust_dme_dsm_report_check` |
| `0x800E_F328` | `.stub_uds22` | 4-byte `ja` jump stub $\to$ `rust_dme_uds22_handler` |
| `0x800E_FF02` | `.stub_uds19` | 4-byte `ja` jump stub $\to$ `rust_dme_uds19_handler` |
| `0x800F_0000` | `.stub_cyclic` | 4-byte `ja` jump stub $\to$ `rust_dme_cyclic_step` |
| `0x800F_7F3E` | `.stub_cstart` | 4-byte `ja` jump stub $\to$ `rust_dme_cstart` (`ENTRY(stub_cstart_entry)`) |
| `0x801C_F949` | `.sgbd_idx` | BMW SGBD index (`0xF150`) |
| `0x801F_F000` | `ADDR_CAL_FLASH_HDR` | Live CAL-flash override header (`"N20C"` = `0x4E32_3043` inside `swfl_00001ce7`) |
| `0x801F_FD00` | `.swe_swfl_cal` | Calibration SWE SGBMID |
| `0x803F_FD00` | `.swe_swfl_prog` | Program SWE SGBMID |

### Complete Byte-by-Byte DSPR Map (`0xD000_0000..0xD001_FFFF`)

Below is the **exhaustive map of all 128 KB of DSPR**, documenting every Bosch region, linker section, and **every single fixed telemetry struct strictly below `SAFE_CSA_BASE = 0xD001_D000`**:

| Start Address | End Address | Size | Constant (`src/regs.rs`) | Struct / Module & Contents |
| :--- | :--- | :---: | :--- | :--- |
| `0xD000_0000` | `0xD000_6FFF` | 28 KB | Bosch Live RAM & BMW-ASW | `RAM_NMOT_W` (`0x2A92`), `RAM_PS_W` (`0x2D36`), `RAM_LAMSONI_W` (`0x2B92`), `RAM_MKHS_CYL1..4` (`0x2D8C..2D9E`), `DSPR_ACCESS_MASK` (`0x23B0`), `DSPR_SELECTED_COUNT` (`0x3FCC`), `RAM_BMW_*` (`0x5F6A..6E20`) |
| `0xD001_2ABF` | `0xD001_2AD2` | 20 B | `DSPR_SELECTED_SLOTS` | `u8[20]` Bosch DFES selected fault slot indices |
| `0xD001_2AE7` | `0xD001_2AFA` | 20 B | `DSPR_SLOT_FLAGS_HI` | `u8[20]` Bosch DFES slot status flags (high byte) |
| `0xD001_2AFB` | `0xD001_2B0E` | 20 B | `DSPR_SLOT_FLAGS_LO` | `u8[20]` Bosch DFES slot status flags (low byte) |
| `0xD001_9000` | `0xD001_A7FF` | 6 KB | Linker `.data` / `.bss` | `NOLOAD` DSPR static variables (`tc1797.ld`), initialized by `rust_dme_cstart()` |
| `0xD001_AA3A` | `0xD001_AF68` | 1327 B | `DSPR_DFC_STATUS` | `u8[1327]` Bosch per-DFC diagnostic status byte array |
| `0xD001_AF72` | `0xD001_AF99` | 40 B | `DSPR_DFC_SLOT_IDS` | `u16[20]` active DFC indices across `MAX_FAULT_SLOTS = 20` |
| `0xD001_B800` | `0xD001_B87F` | **128 B** | `ADDR_ADAPTATION_STATE` | `AdaptationState` (`src/adaptations.rs`): STFT, idle/part-load LTFT, octane trim, VVT/DK endpoints, 4× IMA trims, NVM save count & CRC32 |
| `0xD001_B900` | `0xD001_B97F` | **128 B** | `ADDR_THERMAL_TRANSIENT_STATE` | `ThermalTransientState` (`src/thermal_transient.rs`): wall-film mass, tip-in enrich, DFCO, modeled EGT/cat temp, comp-prot lambda, KFK/fan PWM, BOV & turbo overspeed |
| `0xD001_BA00` | `0xD001_BA7F` | **128 B** | `ADDR_VARIANT_STATE` | `VariantState` (`src/variants.rs`): N20/N26, 8HP/6MT, RWD/xDrive, US/EU/CN, Eco/Comfort/Sport flags, crank interlock, shaped pedal, torque cap |
| `0xD001_BA80` | `0xD001_BABF` | **64 B** | `ADDR_VARIANT_STEP_INPUT` | `VariantStepInput` (`src/variants.rs`): runtime chassis/EGS/VTG inputs for variant evaluation |
| `0xD001_C800` | `0xD001_C83F` | **64 B** | `ADDR_RUST_ACTUATOR_OUT` | `RustActuatorOut` (`src/control.rs`): 16 × `u32` packed actuator command words |
| `0xD001_C900` | `0xD001_C927` | **40 B** | `ADDR_CRANK_SYNC_STATE` | `CrankSyncState` (`src/crank.rs`): sync state (`0=NONE`/`1=360`/`2=720`), tooth `0..57`, rev phase, angle `0..7199`, `rpm_x4`, next firing cyl (`1-3-4-2`), gap/tooth counts |
| `0xD001_C980` | `0xD001_C9B3` | **52 B** | `ADDR_DYNO_ACTUATOR_STATE` | `DynoActuatorState` (`src/actuators.rs`): IGBT coil dwell, HDEV5 DI pulse width, HPFP MSV duty, DK throttle PWM, hard safety cutoff flags |
| `0xD001_CA00` | `0xD001_CA3F` | **64 B** | `ADDR_CHASSIS_STATE` | `ChassisState` (`src/chassis.rs`): `OFF/WAKE_KL15/CRANKING/RUNNING/STOPPING`, EWS4 auth, `KL50` starter state & 8000 ms crank protection |
| `0xD001_CA40` | `0xD001_CA4F` | **16 B** | `ADDR_DFLASH_ISN_MIRROR` | 16-byte BMW vehicle `ISN` mirrored from `DFLASH` `0xAF00_0000` on boot (`src/ews4.rs`) |
| `0xD001_CA80` | `0xD001_CA9B` | **28 B** | `ADDR_MECHATRONICS_STATE` | `MechatronicsState` (`src/mechatronics.rs`): VVT lift (`30..990`), intake/exhaust VANOS deg, EWG duty, CJ125 heater PWM, BSD EWP speed, overboost cut |
| `0xD001_CB00` | `0xD001_CB5B` | **92 B** | `ADDR_KNOCK_STATE` | `KnockState` (`src/knock.rs`): per-cyl FADC knock energy, noise floor, individual spark retard, sensor fault flags, boost cut |
| `0xD001_CB80` | `0xD001_CBAF` | **48 B** | `ADDR_PCP2_STATE` | `Pcp2State` (`src/pcp2.rs`): PCP2 status, `biv_base = 0x8007_B000`, channel counts, safety-clamped DI/dwell/HPFP schedules |
| `0xD001_CC00` | `0xD001_CC2B` | **44 B** | `ADDR_CALMAP_SNAPSHOT` | `CalMapSnapshot` (`src/calmaps.rs`): live 3D interpolated fuel/spark/boost/VVT/VANOS targets & CAL-flash override status |
| `0xD001_CC80` | `0xD001_CCB3` | **52 B** | `ADDR_CY320_STATE` | `Cy320State` (`src/cy320.rs`): last Q&A question (`0..15`), 4 answers `[A3..A0]`, err counter (`0..7`), `abe_enabled`, coil/injector fault masks |
| `0xD001_CD00` | `0xD001_CD4F` | **80 B** | `ADDR_OBD_SAFETY_STATE` | `ObdSafetyState` (`src/obd_safety.rs`): 200-rev & 1000-rev per-cyl misfire counts, fuel-cut mask, cat OSC ratio, EVAP, EGAS L2/L3 torque monitor, MIL/readiness |
| `0xD001_CD80` | `0xD001_CDBF` | **64 B** | `ADDR_PLAUSIBILITY_STATE` | `PlausibilityState` (`src/plausibility.rs`): 24-sensor fault bitmask (`M00..M23`), active fault count, KOEO check status |
| `0xD001_CDC0` | `0xD001_CDFF` | **64 B** | `ADDR_PLAUS_SENSOR_INPUT` | `PlausSensorInput` (`src/plausibility.rs`): live/HIL/SIL sensor snapshot inputs for plausibility checks |
| `0xD001_CE00` | `0xD001_CE7F` | **128 B** | `ADDR_UDS_SERVICES_STATE` | `UdsServicesState` (`src/uds_services.rs`): UDS `0x27` SecurityAccess state, `0x2F` IO overrides, `0x31` routine status |
| `0xD001_CE80` | `0xD001_CF7F` | **256 B** | `ADDR_FREEZE_FRAME_TABLE` | `FreezeFrameTable` (`src/uds_services.rs`): 8-slot × 32 B DTC freeze-frame ring buffer |
| `0xD001_CF80` | `0xD001_CFFF` | 128 B | *(Guard Buffer)* | Unused safety margin separating telemetry structs from CSAs |
| **`0xD001_D000`** | **`0xD001_FFFF`** | **12 KB** | **`SAFE_CSA_BASE`** | **192 Hardware 64-byte CSAs + downward call stack — STRICTLY RESERVED!** |

### Key TC1797 Peripheral SFR Base Addresses (`0xF000_0000..0xF030_FFFF`)

| Base Address | Peripheral | Key Registers Used in `n20_dme` |
| :--- | :--- | :--- |
| `0xF000_0200` | `STM` | `STM_CLC` (`+0x00`), `STM_TIM0` (`+0x10`, 90 MHz), `STM_CMP1` (`+0x34`), `STM_CMCON` (`+0x38`), `STM_ICR` (`+0x3C`), `STM_SRC0/1` (`+0xFC`/`+0xF8`) |
| `0xF000_0500` | `SCU` | `SCU_FDR` (`+0x38`), `SCU_EXTCON` (`+0x3C`), `SCU_ESRCFG1` (`+0x74`), `SCU_WDT_CON0` (`+0xF0`), `SCU_WDT_CON1` (`+0xF4`) |
| `0xF000_0A00` | `ASC0` | `ASC0_CLC` (`+0x00`), `ASC0_TBUF` (`+0x20`, 1200-baud BSD EWP TX) |
| `0xF000_0C00..0xF000_17FF` | `P0..P11` | GPIO Ports 0–11 (`0x100` stride: `OMR` `+0x04`, `IOCR0..12` `+0x10..1C`, `IN` `+0x24`, `PDR0` `+0x40`, `ESR` `+0x50`) |
| `0xF000_1800` / `0xF000_2000` | `GPTA0` / `GPTA1` | General Purpose Timer Arrays (`FDR`, `PDLCTR`, `CKBCTR`, `LTCXR00`, `GTCXR00`) |
| `0xF000_2800` | `LTCA2` | Local Timer Cell Array 2 |
| `0xF000_5000` | `MultiCAN` | `ADDR_MULTICAN_MO_BASE` (PT-CAN 500 kbps Message Objects) |
| `0xF004_3F00` | `PCP2` SFRs | `PCP_CLC` (`+0x00`), `PCP_CS` (`+0x10`), `PCP_ES` (`+0x14`), `PCP_ICR` (`+0x20`), `PCP_SRC0..3` |
| `0xF005_0000` / `0xF006_0000` | `PCP_PRAM` / `PCP_CMEM` | PCP2 Parameter RAM (mailboxes/contexts) & 16-bit Microcode RAM |
| `0xF010_0100` | `SSC0` | Synchronous Serial Channel 0 (SPI to Bosch `CY320` PMIC/Watchdog) |
| `0xF010_0400` | `FADC` | Fast ADC for knock DSP (`FADC_CLC`, `FADC_RCH0` `+0x94`, `FADC_RCH1` `+0xD4`) |
| `0xF010_1000..0xF010_1BFF` | `ADC0..ADC2` | 3× 12-bit SAR ADC kernels (`GLOBCTR` `+0x10`, `GLOBCFG` `+0x14`, `GLOBSTR` `+0x38`, `CHCTR0` `+0x100`, `RESR0` `+0x180`) |
| `0xF030_0000..0xF030_04FF` | `P12..P16` | Extended GPIO Ports 12–16 (`0x100` stride) |

---

## 2.5 SCU 180 MHz PLL, 90 MHz System Timer & `ENDINIT` Watchdog (`src/scu.rs`)

The **System Control Unit (`SCU`)** at `0xF000_0500` is the nerve center of the TC1797: it generates all internal clocks and enforces the hardware `ENDINIT` safety lock.

### 180 MHz CPU / 90 MHz Peripheral Clock Tree
On the MEVD17.2.9 PCB, a **20 MHz quartz oscillator** feeds the TC1797's on-chip PLL (`f_VCO` divided down by `K2`) to produce:
- **$f_{\text{CPU}} = 180\text{ MHz}$** (5.56 ns per clock cycle)
- **$f_{\text{SYS}} = f_{\text{STM}} = 90\text{ MHz}$** (11.11 ns per peripheral & System Timer tick)

Because the free-running 64-bit System Timer (`STM_TIM0` @ `0xF000_0210`) increments at exactly **90 ticks per microsecond**, `stm_read_us()` in `src/scu.rs` gives monotonic microsecond timestamps in one instruction:

```rust
#[no_mangle]
pub extern "C" fn stm_read_us() -> u32 {
    rd32(ADDR_STM_TIM0) / 90
}
```

### The `ENDINIT` Hardware Lock & `SCU_WDT_CON0` Password Protocol
In a safety-critical DME, a stray pointer write must never be able to disable the watchdog, corrupt the PLL clock, or change pin pad-driver strength. Infineon enforces this in silicon with the **`ENDINIT`** bit (bit 0 of `SCU_WDT_CON0` @ `0xF000_05F0`). When `ENDINIT == 1`, any write to an `ENDINIT`-protected register (such as `SCU_FDR`, `STM_CLC`, `Px_PDR0`, `Px_ESR`, `FADC_CLC`, `PCP_CLC`) immediately raises a **Class 1 Protection Trap**.

Modifying `ENDINIT` or reloading the Watchdog Timer requires a strict **two-write sequence** (Password Access followed immediately by Modify Access), matching the exact Bosch MEVD17.2.9 routine at `0x800F8066`:

```rust
const WDT_DEFAULT_REL: u32 = 0xD6CE_0000;

#[inline(always)]
fn wdt_password_access() -> u32 {
    let con0 = rd32(ADDR_SCU_WDT_CON0);
    let con1 = rd32(ADDR_SCU_WDT_CON1);
    let pw = ((con0 & 0xFFFF_FF00) | 0x00F0 | (con1 & 0x000C)) ^ 0x0002;
    wr32(ADDR_SCU_WDT_CON0, pw);
    pw
}
```

Let's trace the exact bit-level mechanics of `wdt_password_access()`:
1. **Read current state:** `con0` contains the upper 16-bit reload value (`bits[31:16]`) and the 14-bit password (`bits[15:2]`). However, TC1797 silicon returns bits `[7:2]` inverted/masked on read!
2. **Reconstruct the exact Password Access word:**
   - `con0 & 0xFFFF_FF00` preserves the reload value and password bits `[15:8]`.
   - `| 0x00F0` sets the hardware-required upper password nibble (`bits[7:4]`).
   - `| (con1 & 0x000C)` copies `SCU_WDT_CON1`'s `IR` and `DR` bits into bits `[3:2]`.
   - `^ 0x0002` flips bit 1 (`WDTLCK`) to **`0`**, unlocking `SCU_WDT_CON0` for the single Modify Access write that must follow!
3. **Modify Access (three operations in `src/scu.rs`):**
   - **`wdt_unlock_endinit()`:** Writes `(pw & 0xFFFF_FFF0) | 0x0002` (`WDTLCK=1`, `ENDINIT=0`), then polls `rd32(ADDR_SCU_WDT_CON0) & 0x0001 == 0` (up to 16 tries) so the CPU pipeline cannot execute an `ENDINIT`-protected write before the silicon latch clears.
   - **`wdt_lock_endinit()`:** Writes `(pw & 0xFFFF_FFF0) | 0x0003` (`WDTLCK=1`, `ENDINIT=1`), then polls until bit 0 reads `1`.
   - **`wdt_service()`:** Called at the end of every `rust_dme_cyclic_step()`. Computes `rel = (pw & 0xFFFF_0000)` (falling back to `WDT_DEFAULT_REL = 0xD6CE_0000` if zero) and writes `rel | (pw & 0x0000_FFF0) | 0x0003`—reloading the hardware watchdog counter while keeping `ENDINIT = 1` safely locked!

### Walkthrough of `scu_stm_init()` (`src/scu.rs`)
```rust
pub fn scu_stm_init() {
    wdt_unlock_endinit();
    wr32(ADDR_SCU_FDR,     0x0000_80B6); // Fractional clock divider
    wr32(ADDR_SCU_EXTCON,  0x0000_0001); // External clock control
    wr32(ADDR_SCU_ESRCFG1, 0x0000_0110); // ESR1 reset/trap pin config
    wr32(ADDR_SCU_EIFR,    0x0000_0000); // Clear external interrupt flags
    wr32(ADDR_SCU_FMR,     0x0000_0000);
    wr32(ADDR_SCU_IOCR,    0x0000_0000);
    wr32(ADDR_SCU_OUT,     0x0000_0000);
    wr32(ADDR_STM_CLC,     0x0000_0000); // Enable 90 MHz STM clock (ENDINIT!)
    wdt_lock_endinit();

    // Non-Endinit STM compare match & interrupt routing
    wr32(ADDR_STM_CMCON,   0x001F_001F); // 32-bit compare width for CMP0 & CMP1
    wr32(ADDR_STM_ICR,     0x0000_0070); // Compare interrupt enable
    wr32(ADDR_STM_ISRR,    0x0000_0005); // Clear pending STM flags
    wr32(ADDR_STM_SRC0,    0x0000_5007); // CPU BIV SRPN 0x07
    wr32(ADDR_STM_SRC1,    0x0000_5008); // CPU BIV SRPN 0x08
}
```
Notice the discipline: `ENDINIT` is unlocked for the **shortest possible window** (just 8 register writes) and immediately relocked before configuring non-protected registers.

#### Worked Hex Trace of `wdt_unlock_endinit()`
Suppose at runtime `SCU_WDT_CON0` reads `0xD6CE_0003` (`REL = 0xD6CE`, `WDTLCK = 1`, `ENDINIT = 1`) and `SCU_WDT_CON1` reads `0x0000_0008` (`DR = 1`, `IR = 0`):
1. `con0 & 0xFFFF_FF00` $\to$ `0xD6CE_0000`
2. `| 0x00F0 | (con1 & 0x000C)` $\to$ `0xD6CE_00F8`
3. `^ 0x0002` $\to$ **`pw = 0xD6CE_00FA`** (Password Access written to `0xF000_05F0` — hardware validates the password and opens the Modify window!)
4. `mod_val = (pw & 0xFFFF_FFF0) | 0x0002` $\to$ **`0xD6CE_00F2`** (Modify Access written to `0xF000_05F0` — sets `WDTLCK = 1`, clears `ENDINIT = 0`!)
5. Polling loop reads `SCU_WDT_CON0 & 0x0001 == 0` $\to$ breaks out immediately; `ENDINIT` is now unlocked.

---

## 2.6 GPIO Port Pin-Muxing (`P0..P16`, `src/ports.rs`)

The TC1797 provides **17 GPIO ports** split across two peripheral address blocks:
- **`P0..P11`:** `0xF000_0C00..0xF000_17FF` (`0x100` stride: `P0 = 0xF000_0C00`, `P1 = 0xF000_0D00`, ..., `P11 = 0xF000_1700`)
- **`P12..P16`:** `0xF030_0000..0xF030_04FF` (`0x100` stride: `P12 = 0xF030_0000`, ..., `P16 = 0xF030_0400`)

Every port shares the exact same internal register layout:

| Offset | Register | Endinit? | Purpose |
| :---: | :--- | :---: | :--- |
| `+0x00` | `Px_OUT` | No | 16-bit output latch (avoid read-modify-write here—use `OMR` instead!) |
| `+0x04` | `Px_OMR` | No | **Output Modification Register** — atomic single-write Set/Reset/Toggle! Low 16 bits `PSn` set pin `n`; high 16 bits `PRn` clear pin `n`; `PSn=1 & PRn=1` toggles pin `n`. Immune to ISR race conditions! |
| `+0x10` | `Px_IOCR0` | No | Input/Output Control for pins `0..3` (1 byte per pin) |
| `+0x14` | `Px_IOCR4` | No | Input/Output Control for pins `4..7` |
| `+0x18` | `Px_IOCR8` | No | Input/Output Control for pins `8..11` |
| `+0x1C` | `Px_IOCR12` | No | Input/Output Control for pins `12..15` |
| `+0x24` | `Px_IN` | No | Read-only live electrical pin states (`bit n` = Pin `n` voltage level) |
| `+0x40` | `Px_PDR0` | **Yes** | Pad Driver Mode (slew rate & drive strength for automotive EMC compliance) |
| `+0x50` | `Px_ESR` | **Yes** | Emergency Stop Register (hardware instant-cutoff of output pads on fault) |

### Decoding `PORT_INIT_TABLE` (`src/ports.rs`)
`PORT_INIT_TABLE` contains all **100 exact Bosch MEVD17.2.9 port register writes** extracted directly from `mevd1729_hardware_map.json`. Look at Port 0:

```rust
(0xF0000C04, 0x00004400), // P0_OMR   -> Pre-load P0.10 and P0.14 HIGH before enabling outputs
(0xF0000C10, 0xA0208080), // P0_IOCR0 -> P0.0=0x80, P0.1=0x80, P0.2=0x20, P0.3=0xA0
(0xF0000C14, 0x20202020), // P0_IOCR4 -> P0.4..P0.7 = 0x20 (input w/ pull-up)
(0xF0000C18, 0x20900020), // P0_IOCR8 -> P0.8=0x20, P0.9=0x00, P0.10=0x90, P0.11=0x20
(0xF0000C1C, 0x80902020), // P0_IOCR12-> P0.12=0x20, P0.13=0x20, P0.14=0x90, P0.15=0x80
(0xF0000C40, 0x00000110), // P0_PDR0  -> Pad drive strength (ENDINIT-protected)
(0xF0000C50, 0x00000000), // P0_ESR   -> Emergency stop config (ENDINIT-protected)
```

Each byte in `Px_IOCR*` encodes the pin's electrical mode in `bits[7:4]`:
- **`0x00`** — Input, no pull (high-Z, used for driven external signals)
- **`0x10`** — Input with internal pull-down
- **`0x20`** — Input with internal pull-up (notice `P11..P16` set unused pins to `0x20202020` so floating pins never oscillate from 40 kV ignition coil EMI!)
- **`0x80`** — General-purpose push-pull output (software-driven via `Px_OMR`)
- **`0x90`** — Alternate Output Function 1 (e.g., `GPTA` PWM, `SSC` SPI, `MultiCAN` TX)
- **`0xA0`** — Alternate Output Function 2 (e.g., `GPTA` secondary mux, `ERAY` FlexRay)
- **`0xB0`** — Alternate Output Function 3

**Why `Px_OMR` Is Always Written Before `Px_IOCR*`:** If you switched a pin to output (`0x80`) *before* setting its safe idle level in `Px_OMR`, the pin could glitch LOW for 50 nanoseconds—enough to false-trigger a power-stage latch or corrupt an SPI chip-select line! And `ports_init()` wraps the entire 100-entry loop in `wdt_unlock_endinit()` / `wdt_lock_endinit()` because `Px_PDR0` and `Px_ESR` require `ENDINIT = 0`.

---

## 2.7 The `no_std` Rust → LLVM IR → `tricore-elf-gcc` Build Pipeline

Upstream `rustc` / LLVM does not include a production-grade Infineon TriCore TC1797 backend, whereas HighTec/Infineon's **`tricore-elf-gcc` (GCC 9.4.0)** emits rock-solid, cycle-accurate TC1797 machine code—including 16-bit compressed opcodes and exact TriCore EABI CSA handling.

To combine **Rust's compile-time type safety and `no_std` ergonomics** with **native TC1797 silicon codegen**, `build_rust_dme.sh` runs a deterministic 5-stage pipeline:

```
  Stage 1: Rust Frontend -> 32-bit Little-Endian LLVM IR
    rustc --edition 2021 --target riscv32i-unknown-none-elf --crate-type=lib \
          -C opt-level=2 -C panic=abort --emit=llvm-ir -o build/rust_dme.ll src/lib.rs
                              |
                              v
  Stage 2: SSA LLVM IR -> Freestanding C99 Transpiler (llvm_ir_to_c.py)
    python3 llvm_ir_to_c.py build/rust_dme.ll build/rust_dme.c
                              |
                              v
  Stage 3: Native TC1797 Compilation & Exact Bosch Linking (tc1797.ld)
    tricore-elf-gcc -mcpu=tc1797 -O2 -ffreestanding -nostdlib \
      -Wl,--no-relax,-T,tc1797.ld rust_dme.o generated_tables.o flash_stubs.o \
      -o build/rust_dme_tc1797.elf
                              |
                              v
  Stage 4: 4 MB PFLASH Binary Extraction Anchored at 0x8000_0000
    tricore-elf-objcopy -O binary --gap-fill=0xFF --pad-to=0x80400000 ...
    + prepend (4 MB - len(raw)) bytes of 0xFF -> build/rust_dme_tc1797.bin
                              |
                              v
  Stage 5: Verification (tricore-elf-size + objdump of all 5 .stub_* sections)
```

### Why Every Stage Is Engineered This Way

1. **Why `--target riscv32i-unknown-none-elf` in Stage 1?**
   Both `riscv32i` and TriCore TC1797 are **32-bit, Little-Endian, bare-metal, integer-only** targets with 4-byte pointers and identical natural struct alignment. Targeting `riscv32i-unknown-none-elf` guarantees `rustc` emits clean 32-bit integer LLVM IR with zero x86/ARM intrinsics, zero 64-bit pointer arithmetic, and zero hardware-float assumptions.
2. **How `llvm_ir_to_c.py` Preserves Exact Silicon Semantics (Stage 2):**
   - Maps LLVM integer & pointer types (`i1`/`i8`/`i16`/`i32`/`i64`/`ptr`) cleanly to `<stdint.h>` (`uint8_t`..`uint64_t`, `uintptr_t`).
   - Preserves **`volatile`** on every `load volatile` / `store volatile` generated by `src/regs.rs`, guaranteeing `tricore-elf-gcc -O2` emits every single MMIO transaction in exact program order.
   - Lowers SSA `phi` nodes using simultaneous edge-copy temporaries (preventing cyclic-swap bugs when two variables exchange values across a loop back-edge).
   - Lowers `alloca`, `getelementptr`, multi-line `switch`, `select`, and LLVM intrinsics (`smin`, `smax`, `umin`, `umax`, `abs`, `bswap`, `memset`, `memcpy`) into clean C99 that `tricore-elf-gcc -mcpu=tc1797 -O2` compiles into native TriCore `min`/`max`/`abs` instructions.
3. **Why `tc1797.ld` Uses `ja` Flash Stubs, `--no-relax`, and `NOLOAD` (Stage 3):**
   - **Fixed Bosch Entrypoints:** The five `.stub_*` sections (`0x80085E0E`, `0x800EF328`, `0x800EFF02`, `0x800F0000`, `0x800F7F3E`) each contain a 4-byte TriCore `ja` (*jump absolute*) instruction pointing into our Rust functions inside `.text` (`0x80020200`). External Bosch bootloaders and diagnostic callers jump to the exact factory addresses without needing to know where the linker placed our `.text` symbols.
   - **`-Wl,--no-relax`:** Prevents linker code-size relaxation from shifting fixed section addresses.
   - **`.data (NOLOAD)` & `.bss (NOLOAD)` in `DSPR` (`0xD0019000`, `LENGTH = 6K`):** Marks RAM sections `NOLOAD` so `objcopy` never tries to include `0xD001_9000` inside the PFLASH `.bin` file; `rust_dme_cstart()` initializes all runtime state explicitly.
4. **Why Stage 4 Prepends `0xFF` Erased-Flash Padding:**
   `objcopy -O binary` begins outputting bytes at the *lowest* Load Memory Address in the ELF (`.swe_btld` at `0x8000_FD00`) and pads up to `0x8040_0000`. The inline Python step in `build_rust_dme.sh` prepends `4 MB - len(raw)` (`0xFD00` = 64,768) bytes of `0xFF` (the erased state of NOR Flash), producing an exact **4,194,304-byte (4 MB)** image anchored at `0x8000_0000`. Stage 5 then runs `tricore-elf-size` and disassembles all five `.stub_*` sections with `tricore-elf-objdump` to verify every `ja` target before flashing.

### Reading `tc1797.ld` Like a Systems Engineer
If you have never written a GNU `ld` linker script before, here are the four directives inside `tc1797.ld` that make a drop-in Bosch MEVD17.2.9 image work:
- **`ENTRY(stub_cstart_entry)`:** Tells the ELF header and debugger that execution starts at `.stub_cstart` (`0x800F_7F3E`).
- **`MEMORY { PFLASH (rx) ...; PSPR (rwx) ...; DSPR (rw) ...; }`:** Declares the exact silicon bounds (`PFLASH` = 4 MB @ `0x80000000`, `PSPR` = 64 KB @ `0xC0000000`, `DSPR` = 6 KB safe window @ `0xD0019000`) so the linker fails loudly if `.text` or `.bss` overflows.
- **`KEEP(*(.stub_*))` & `KEEP(*(.swe_*))`:** Prevents garbage-collection (`--gc-sections`) from stripping unreferenced flash stubs or BMW SGBMID headers that are only read by the external bootloader or diagnostic tester.
- **Explicit VMA/LMA Anchors (`.text 0x80020200`, `.multican_mo 0x80042308`):** Pins every Bosch-expected table and entrypoint to the exact byte offset where the MEVD17.2.9 ROM/bootloader looks for it.

---

## 2.8 TC1797 Silicon Quirks & Debugging Cheat Sheet

Bookmark this table—it summarizes every TriCore-specific trap and emulator quirk encountered while bringing up `n20_dme`:

| Quirk / Symptom | Root Cause on TC1797 | Exact Prevention / Fix in `n20_dme` |
| :--- | :--- | :--- |
| **Instant Class 1 Trap on register write** | Forgot to unlock `ENDINIT` before writing `SCU_*`, `*_CLC`, `Px_PDR0`, `Px_ESR`, or `BIV`/`BTV`. | Wrap protected writes in `wdt_unlock_endinit()` / `wdt_lock_endinit()` (`src/scu.rs`). |
| **Instant Class 4 Trap on first peripheral access** | Peripheral module clock is disabled at reset (`*_CLC.DISR = 1`). | Unlock `ENDINIT`, write `0x0000_0000` to `*_CLC`, relock `ENDINIT` *before* touching any other register in that module. |
| **Class 3 (`FCU`) Trap or silent DSPR struct corruption** | `FCX` CSA linked list ran out of blocks or overlapped Bosch DSPR tables / telemetry structs. | Keep all telemetry structs strictly below `0xD001_CF80` and anchor CSA pool at `SAFE_CSA_BASE = 0xD001_D000` (`192` CSAs). |
| **Stale Flash reads during checksum / calibration verify** | Reading `0x8000_0000` hits the cached Segment `0x8` view instead of freshly flashed cells. | Use uncached Segment `0xA` (`0xA000_0000..0xA03F_FFFF`) when verifying freshly programmed flash. |
| **Bit-shift bug in Unicorn 2.1.4 TriCore SIL emulator** | GCC sometimes emits TriCore `insert` (`0xD7`) for variable shifts `1u32 << i`, which Unicorn 2.1.4 mis-emulates. | Use constant lookup tables (like `MON_BIT_MASK` in `src/plausibility.rs`) instead of variable shifts in hot bitmask loops. |
| **Lost GPIO pin update under interrupt load** | Non-atomic `rd32(Px_OUT) \| mask; wr32(Px_OUT, ...)` interrupted mid-read-modify-write. | Always write single-cycle atomic Set/Reset masks to `Px_OMR` (`+0x04`). |
| **Unaligned Word Access (Class 2 Trap)** | Calling `rd32`/`wr32` on a 2-byte-aligned address (e.g., `0xD000_2A92`!). | Match access width to alignment: use `rd16`/`wr16` for 2-byte-aligned Bosch `u16`/`i16` variables (`RAM_NMOT_W`, `RAM_PS_W`). |

---

With the TriCore TC1797 CPU, CSA safety boundary, full physical memory map, `ENDINIT` protocol, GPIO muxing, and Rust-to-TC1797 build pipeline completely mastered, we are ready to make the engine rotate. In **Chapter 3**, we decode the N20B20O0's 60-2 crankshaft and 4-window camshaft Hall waveforms, program `GPTA0`/`GPTA1`/`LTCA2`, and upload real 16-bit microcode into the TC1797's `PCP2` coprocessor.
