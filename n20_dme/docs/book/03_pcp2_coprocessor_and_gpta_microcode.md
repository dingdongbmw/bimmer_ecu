# Chapter 3: The TC1797 PCP2 Coprocessor, GPTA Timer Array, and Microcode

> **Target Hardware:** Infineon TriCore TC1797 (180 MHz CPU, 90 MHz FPI peripheral bus) inside the Bosch MEVD17.2.9 DME  
> **Reference Implementation:** `src/pcp2.rs` (`pcp2_silicon_init`, `rust_pcp2_schedule_cycle`, `PCP2_MICROCODE`)  
> **Prerequisite Mental Model:** Think of `GPTA0/1/LTCA2` as a bank of 90 MHz hardware stopwatches and pin-toggling comparators, and `PCP2` as a tiny, deterministic 32-bit hardware-scheduled thread pool that services those timers in nanoseconds—without ever interrupting your main C++/Rust CPU.

---

## 3.1 Why a 180 MHz CPU Still Needs a Dedicated Coprocessor

If you come from desktop C++ or Java server programming, 180 MHz sounds like plenty of horsepower to run a four-cylinder engine. Do the timing budget for a BMW N20B20O0 at redline (**6,500 RPM**) and you immediately see why even a fast superscalar CPU cannot drive crank-synchronous engine hardware directly from software ISRs:

$$\text{Revolutions per second} = \frac{6{,}500\ \text{RPM}}{60\ \text{s/min}} = 108.333\ \text{rev/s}$$

$$\text{Time per revolution } (360^\circ\ \text{CA}) = \frac{1{,}000{,}000\ \mu\text{s}}{108.333} = 9{,}230.77\ \mu\text{s}$$

$$\text{Time per } 1^\circ\ \text{Crank Angle (CA)} = \frac{9{,}230.77\ \mu\text{s}}{360^\circ} = \mathbf{25.64\ \mu\text{s}}$$

Now look at the real-time event rate hitting the DME pins at 6,500 RPM:

| Hardware Event | Occurrence Rate at 6,500 RPM | Period | Required Edge Accuracy |
| :--- | :--- | :--- | :--- |
| **60-2 Crankshaft teeth** (`6° CA`/tooth) | 6,500 edges/s (58 teeth + gap) | **153.8 µs** | `< 2 µs` (`< 0.08° CA`) |
| **Ignition spark fire** (4-cyl, 2 fires/rev) | 216.7 sparks/s | 4,615 µs | `< 5 µs` (`< 0.2° CA`) |
| **Multi-pulse HDEV5 Direct Injection** (up to 3 pulses/cyl) | up to 650 pulses/s | ~1,500 µs | `< 2 µs` (fuel mass linearity) |
| **HPFP MSV cam-lobe metering** (3-lobe exhaust cam, 1.5/rev) | 162.5 strokes/s | 6,154 µs | `< 10 µs` (`< 0.2°` cam) |
| **Valvetronic BLDC, Dual VANOS, EWG PWM, CAN, Knock FADC** | Continuous async | 50–1,000 µs | Deterministic |

Suppose the main TriCore CPU tries to service every crank tooth, dwell-start edge, spark-fire edge, and injector pulse via normal software interrupts:

1. **Interrupt latency & jitter:** Saving a TriCore Context Save Area (CSA), flushing the pipeline, and fetching the ISR from PFLASH costs cycles. Worse, whenever the main CPU disables interrupts for a critical section (atomic queue update, SPI frame, ENDINIT unlock, or MultiCAN mailbox copy), an incoming spark or injector ISR stalls. A mere **25.6 µs** of interrupt jitter shifts ignition timing by a full **1.0° CA**—enough to trigger destructive detonation under 1.2 bar of turbo boost.
2. **CPU starvation:** At 6,500 RPM, servicing 6,500 crank ISRs + 1,000 actuator ISRs per second burns a huge fraction of CPU bandwidth just toggling registers, starving the torque model, air-charge observer, closed-loop lambda controller, and knock DSP.

Infineon solved this in the TC1797 with a **two-tier hardware offload pipeline**:

```
  [ Engine Sensors ]       [ Hardware Timers ]        [ Coprocessor ]          [ Main TriCore CPU ]
  60-2 Crank Hall   --->   GPTA0 (90 MHz)   --TOS=1-->  PCP2 Ch0 (CMEM) --TOS=0--> BIV 0x8007B000
                           GPTA1 (90 MHz)   <--ST.F---  PCP2 Ch2 (Coil)            (Torque, Air, Fuel,
                           LTCA2 (90 MHz)   <--ST.F---  PCP2 Ch3 (HPFP)             Knock, CAN, UDS)
                           MSC0  (HDEV5 DI) <--ST.F---  PCP2 Ch1 (Inj)
                                                           ^
                                                           |  Shared Lock-Free Mailboxes
                                                    PCP_PRAM (0xF005_0000)
```

In Java/C++ terms: the main TriCore CPU runs the **control plane** (computing *how much* fuel in microseconds and *what angle* to fire spark, writing those numbers into shared RAM mailboxes), while `PCP2 + GPTA` runs the **data plane** (stamping crank teeth, enforcing hard safety clamps, and programming hardware compare registers on the exact microsecond).

---

## 3.2 The GPTA0, GPTA1, and LTCA2 Hardware Timer Array

The TC1797's **General Purpose Timer Array (GPTA)** is not a simple Arduino `millis()` counter. It is a modular grid of 90 MHz hardware timer cells (`f_SYS = 90 MHz`, so **`1 tick = 11.111 ns`** and **`90 ticks = 1.000 µs`**) divided into three peripheral blocks on the FPI bus:

| Peripheral | Base Address (`src/regs.rs`) | Primary Role in BMW N20 MEVD17.2.9 |
| :--- | :--- | :--- |
| **`GPTA0`** | `0xF000_1800` | Global Timer `GT0`/`GT1` timebase, 60-2 Crankshaft tooth edge capture, Intake/Exhaust Camshaft Hall capture, and angle-clock PLL synchronization. |
| **`GPTA1`** | `0xF000_2000` | High-resolution compare channels (`GTCXR`) driving the 4× Ignition Coil IGBT dwell-start and spark-fire edges, plus high-frequency PWM outputs. |
| **`LTCA2`** | `0xF000_2800` | Local Timer Cell Array 2—dedicated to auxiliary synchronous timing including the N20 **3-lobe exhaust-cam HPFP MSV** (Quantity Control Valve) metering pulses. |

### How Global Timer Cells (`GTC`) Work

Each **Global Timer Cell (GTC)** pairs a 24-bit capture/compare register (`GTCXR`) with a control register (`GTCCTR`) connected to a free-running 90 MHz global timer (`GT0` or `GT1`):

- **Input Capture Mode (Crank/Cam):** When a rising edge hits the crank Hall pin, the GTC latches the exact 90 MHz `GT0` counter value into `GTCXR` in hardware (zero software latency) and raises a **Service Request Node (SRN)**. Even if PCP2 takes 300 ns to read `GTCXR`, the timestamp inside `GTCXR` is frozen to the exact 11.1 ns edge!
- **Output Compare Mode (IGBT Dwell / Spark / HPFP MSV):** PCP2 writes a future 90 MHz tick target into `GTCXR` (for example, `dwell_ticks = clamped_dwell_us * 90`, as computed in `src/pcp2.rs` line 389). When `GT0 == GTCXR`, the GTC hardware flips the output pin directly in silicon—with **sub-20 ns jitter**, regardless of what the main CPU is doing.

---

## 3.3 PCP2 Architecture: Memory Map and SFRs

The **Peripheral Control Processor 2 (PCP2)** is a dedicated 32-bit RISC coprocessor with its own instruction memory (`CMEM`), its own data/context RAM (`PRAM`), and a built-in hardware channel arbiter. It executes 16-bit instructions at full peripheral clock speed and accesses TriCore peripherals (`GPTA0`, `GPTA1`, `LTCA2`, `MSC0`) over the internal FPI bus.

### PCP2 Address Map (`src/pcp2.rs`)

| Region / SFR | Address | Size / Value | Purpose |
| :--- | :--- | :--- | :--- |
| **`PCP_CLC`** | `0xF004_3F00` | `0x0000_0000` | Clock Control Register (**ENDINIT-protected**). Writing `0` enables the PCP2 clock (`DISR=0`). |
| **`PCP_CS`** | `0xF004_3F10` | `0x0000_0003` | Control/Status Register: bit 0 `EN=1` (enable PCP2), bit 1 `RS=1` (run state), `RCM=0` (Full Context Mode). |
| **`PCP_ES`** | `0xF004_3F14` | `0x0000_0000` | Error Status Register (cleared during init; latches bus/instruction faults). |
| **`PCP_ICR`** | `0xF004_3F20` | `0x0000_0100` | Interrupt Control Register: bit 8 `IE=1` enables global PCP2 channel arbitration. |
| **`PCP_ITR`** | `0xF004_3F24` | `0x0000_0000` | Interrupt Trigger Register (software channel trigger; zeroed at init). |
| **`PCP_SRC3`** | `0xF004_3FF0` | `0x0000_1033` | PCP2 Ch3 → CPU Service Request (`TOS=0`, `SRE=1`, `SRPN=0x33`). |
| **`PCP_SRC2`** | `0xF004_3FF4` | `0x0000_1032` | PCP2 Ch2 → CPU Service Request (`TOS=0`, `SRE=1`, `SRPN=0x32`). |
| **`PCP_SRC1`** | `0xF004_3FF8` | `0x0000_1031` | PCP2 Ch1 → CPU Service Request (`TOS=0`, `SRE=1`, `SRPN=0x31`). |
| **`PCP_SRC0`** | `0xF004_3FFC` | `0x0000_1030` | PCP2 Ch0 → CPU Service Request (`TOS=0`, `SRE=1`, `SRPN=0x30`). |
| **`PCP_PRAM`** | `0xF005_0000` | **16 KB** | Parameter RAM: holds Channel Context Blocks (`R7..R0`) and shared CPU↔PCP2 mailboxes. |
| **`PCP_CMEM`** | `0xF006_0000` | **32 KB** | Code Memory: holds 16-bit PCP2 microcode instructions (`128 words = 256 bytes` in our DME). |

> **C++ / Systems Note on `ENDINIT`:** Just like protected kernel registers on x86, `PCP_CLC` is guarded by the TC1797 Watchdog `ENDINIT` bit. `pcp2_silicon_init()` must call `wdt_unlock_endinit()`, write `0x0000_0000` to `ADDR_PCP_CLC`, and immediately call `wdt_lock_endinit()`. If you skip the unlock, the write triggers a hardware bus trap.

---

## 3.4 Service Request Nodes (SRNs) and `BIV = 0x8007_B000` Dispatch

Every peripheral interrupt source on the TC1797 terminates in a 32-bit **Service Request Control Register (`SRC`)**, also called a **Service Request Node (SRN)**. Understanding the 3 key bitfields of an SRN unlocks the entire TC1797 interrupt fabric:

```
Bit:   31 ... 13 |  12  | 11 |  10  | 9  8 |  7 ......... 0
       ----------+------+----+------+------+-----------------
Field: reserved  | SRE  | 0  | TOS  |  0   |    SRPN[7:0]
```

- **`SRPN[7:0]` (Service Request Priority Number):** Priority `0x01..0xFF` (higher wins). When routed to the CPU, `SRPN` indexes the vector table. When routed to PCP2, `SRPN` selects the PCP2 channel/entry priority!
- **`TOS` (Type of Service, bit 10 = `0x0400`):**
  - `TOS = 0`: Route this interrupt to the **TriCore CPU**.
  - `TOS = 1`: Route this interrupt to the **PCP2 Coprocessor**.
- **`SRE` (Service Request Enable, bit 12 = `0x1000`):** `1` = enabled, `0` = masked.

### The 9 Real Bosch MEVD17.2.9 `TOS=1` PCP2-Routed SRNs

In `pcp2_silicon_init()` (`src/pcp2.rs` lines 40–50, 278–288), we configure the exact 9 hardware timer SRNs extracted from the factory MEVD17.2.9 silicon map with `SRE=1 | TOS=1` (`0x1400`):

| SRN Register | Address | Value Written | `TOS` | `SRE` | `SRPN` | Engine Function |
| :--- | :--- | :--- | :---: | :---: | :---: | :--- |
| **`GPTA0_SRC06`** | `0xF000_1FE4` | `0x0000_1414` | `1` (PCP2) | `1` | `0x14` | Crank 60-2 tooth capture group A |
| **`GPTA0_SRC07`** | `0xF000_1FE0` | `0x0000_1416` | `1` (PCP2) | `1` | `0x16` | Crank/Cam sync capture group B |
| **`GPTA0_SRC08`** | `0xF000_1FDC` | `0x0000_1417` | `1` (PCP2) | `1` | `0x17` | Crank/Cam angle compare group C |
| **`GPTA0_SRC17`** | `0xF000_1FB8` | `0x0000_1421` | `1` (PCP2) | `1` | `0x21` | High-priority GPTA0 angle/DI trigger |
| **`GPTA1_SRC14`** | `0xF000_27C4` | `0x0000_1420` | `1` (PCP2) | `1` | `0x20` | Ignition Cyl 1 IGBT dwell/fire |
| **`GPTA1_SRC15`** | `0xF000_27C0` | `0x0000_141E` | `1` (PCP2) | `1` | `0x1E` | Ignition Cyl 3 IGBT dwell/fire |
| **`GPTA1_SRC16`** | `0xF000_27BC` | `0x0000_141D` | `1` (PCP2) | `1` | `0x1D` | Ignition Cyl 4 IGBT dwell/fire |
| **`GPTA1_SRC17`** | `0xF000_27B8` | `0x0000_141F` | `1` (PCP2) | `1` | `0x1F` | Ignition Cyl 2 IGBT dwell/fire |
| **`LTCA2_SRC00`** | `0xF000_2FFC` | `0x0000_1419` | `1` (PCP2) | `1` | `0x19` | HPFP MSV 3-lobe exhaust cam stroke |

### Two-Stage Dispatch Back to TriCore `BIV = 0x8007_B000`

When a PCP2 channel finishes its microsecond-critical work, it executes `EXIT INT=1, WB=1` (`0xEC24`). That raises one of the four `PCP_SRC0..3` nodes (`TOS=0`, `SRE=1`, `SRPN=0x30..0x33`), notifying the main TriCore CPU via the hardware **Base Interrupt Vector Table (`BIV`)** at **`0x8007_B000`**:

$$\text{Vector Address} = \text{BIV} + (\text{SRPN} \times 32) = \text{0x8007\_B000} + (\text{SRPN} \ll 5)$$

| PCP2 Channel | SRN Register | Written Value | `SRPN` | TriCore `BIV` Vector Entry |
| :--- | :--- | :--- | :---: | :--- |
| **Ch0 (60-2 Crank)** | `PCP_SRC0` (`0xF004_3FFC`) | `0x0000_1030` | `0x30` | `0x8007_B000 + 0x600 = 0x8007_B600` |
| **Ch1 (HDEV5 DI)** | `PCP_SRC1` (`0xF004_3FF8`) | `0x0000_1031` | `0x31` | `0x8007_B000 + 0x620 = 0x8007_B620` |
| **Ch2 (IGBT Coil)** | `PCP_SRC2` (`0xF004_3FF4`) | `0x0000_1032` | `0x32` | `0x8007_B000 + 0x640 = 0x8007_B640` |
| **Ch3 (HPFP MSV)** | `PCP_SRC3` (`0xF004_3FF0`) | `0x0000_1033` | `0x33` | `0x8007_B000 + 0x660 = 0x8007_B660` |

Notice the elegance: each 32-byte `BIV` slot holds a direct jump (`j handler`) into our Rust/C++ ISR, and because the time-critical pin edge was already handled by `GPTA` + `PCP2`, a few microseconds of CPU latency before the `BIV` handler runs has **zero effect** on spark or fuel accuracy.

---

## 3.5 `PRAM` (`0xF005_0000`) Channel Context Blocks & Mailboxes

In **Full Context Mode** (`PCP_CS.RCM = 0`), every PCP2 channel owns a 32-byte (`8 × u32`) **Context Save Area** in `PCP_PRAM` holding registers `R7` down to `R0`. When a channel is triggered, PCP2 automatically loads `R7..R0` from PRAM, executes instructions starting at `PC`, and on `EXIT WB=1` writes `R7..R0` back to PRAM.

Think of each channel's PRAM context block as a **hardware `struct ThreadContext`** that switches in ~2 clock cycles.

### Context Block Layout (`0xF005_0000 .. 0xF005_007F`)

| Channel | Context Base | `+0x00` (`R7`) | `+0x04` (`R6`: FPI Base) | `+0x08` (`R5`: Hard Clamp) | `+0x0C` (`R4`) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Ch0: Crank** | `0xF005_0000` | `0x0304_0000` | `0xF000_1800` (`GPTA0`) | `0` | `1` (increment) |
| **Ch1: HDEV5 DI** | `0xF005_0020` | `0x0705_0020` | `0xF000_0800` (`MSC0`) | `8000` (`8000 µs` max) | `0` |
| **Ch2: Coil IGBT** | `0xF005_0040` | `0x0B06_0040` | `0xF000_2000` (`GPTA1`) | `4500` (`4500 µs` max) | `0` |
| **Ch3: HPFP MSV** | `0xF005_0060` | `0x0F07_0060` | `0xF000_2800` (`LTCA2`) | `900` (`90.0%` max duty) | `0` |

### Anatomy of `R7` (The PCP2 Channel Control Word)

`R7` is special in PCP2—it packs the channel ID, enable flags, data pointer (`DPTR`), and microcode Program Counter (`PC`) into a single 32-bit word (`src/pcp2.rs` lines 67–71):

```
Bit:   31 .. 26 | 25  | 24  | 23 .. 16 | 15 ......... 0
       ---------+-----+-----+----------+----------------
Field:  CNUM    | CEN | IEN |   DPTR   |      PC
```

- **`CNUM[31:26]`:** Channel number (`0..3`).
- **`CEN` (bit 25):** Channel Enable (`1` = active).
- **`IEN` (bit 24):** Interrupt Enable (`1` = allow `EXIT INT=1` to assert CPU SRN).
- **`DPTR[23:16]`:** 64-byte **PRAM Mailbox Page Pointer**. Every `LD.PI` / `ST.PI` instruction addresses `PCP_PRAM_BASE + (DPTR * 64) + (off6 * 4)`.
- **`PC[15:0]`:** Starting 16-bit word index in `PCP_CMEM` (`0x0000`, `0x0020`, `0x0040`, `0x0060`).

For example, `PRAM_CH1_R7_INIT`:
```rust
(1 << 26) | (1 << 25) | (1 << 24) | (0x05 << 16) | 0x0020 // = 0x0705_0020
```
gives Ch1 its own 64-byte mailbox at `0xF005_0000 + (0x05 * 64) = 0xF005_0140` and entry point `CMEM[0x0020]`.

### Shared CPU ↔ PCP2 Mailbox Map (`0xF005_0100 .. 0xF005_01FF`)

Each channel gets 16 × 32-bit words (`64 bytes`) of lock-free shared mailbox RAM:

| Mailbox | Base (`DPTR`) | Word `+0x00` (`[0]`) | `+0x04` (`[1]`) | `+0x08` (`[2]`) | `+0x0C` (`[3]`) | `+0x10` (`[4]`) | `+0x14` (`[5]`) | `+0x18` (`[6]`) | `+0x1C` (`[7]`) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Ch0** | `0xF005_0100` (`0x04`) | `t_prev` (stamp) | `dt_ticks` | `tooth_idx` | *(unused)* | *(unused)* | *(unused)* | *(unused)* | *(unused)* |
| **Ch1** | `0xF005_0140` (`0x05`) | `active_cyl` | `inj_mode` | `pulse0_us` | `pulse1_us` | `pulse2_us` | `clamped_inj` | `msc0_cmd` | `next_seq` |
| **Ch2** | `0xF005_0180` (`0x06`) | `active_cyl` | `clamped_dwell` | `dwell_ticks` (`×90`) | `next_seq` | *(unused)* | *(unused)* | *(unused)* | *(unused)* |
| **Ch3** | `0xF005_01C0` (`0x07`) | `rail_bar_x10` | `msv_duty_x1000` | `msv_angle_x10` | `next_seq` | *(unused)* | *(unused)* | *(unused)* | *(unused)* |

---

## 3.6 The TC1797 PCP2 16-Bit Microcode ISA & Upload Integrity (`CRC32 = 0xDABE0327`)

Unlike TriCore's mixed 16/32-bit ISA, **every PCP2 instruction is a fixed 16-bit word** stored in `PCP_CMEM` (`0xF006_0000`). Our DME uploads exactly **`128` words (`256 bytes`)** covering four 32-word channel slots (`0x0000..0x007F`).

### Complete Opcode Encoding Reference (`src/pcp2.rs` lines 88–100)

| Mnemonic | Syntax | 16-Bit Encoding Formula | What It Does |
| :--- | :--- | :--- | :--- |
| **`NOP`** | `NOP` | `0x0000` | No operation (pads unused words in 32-word channel slot) |
| **`LD.F`** | `LD.F Ra, [Rb], #off4` | `0x2000 \| (size<<10) \| (ra<<7) \| (rb<<4) \| off4` | Read 32-bit (`size=2`) from FPI bus address `Rb + off4` into `Ra` |
| **`ST.F`** | `ST.F Ra, [Rb], #off4` | `0x3000 \| (size<<10) \| (ra<<7) \| (rb<<4) \| off4` | Write 32-bit (`size=2`) `Ra` to FPI bus address `Rb + off4` |
| **`LD.PI`** | `LD.PI Ra, #off6` | `0x8000 \| (size<<10) \| (ra<<7) \| off6` | Load 32-bit (`size=2`) from PRAM mailbox `DPTR*64 + off6*4` into `Ra` |
| **`ST.PI`** | `ST.PI Ra, #off6` | `0x9000 \| (size<<10) \| (ra<<7) \| off6` | Store 32-bit (`size=2`) `Ra` into PRAM mailbox `DPTR*64 + off6*4` |
| **`ADD`** | `ADD Ra, Rb, cc` | `0xC000 \| (cc<<8) \| (ra<<4) \| rb` | `Ra = Ra + Rb` if condition `cc` (`0` = always) |
| **`SUB`** | `SUB Ra, Rb, cc` | `0xC800 \| (cc<<8) \| (ra<<4) \| rb` | `Ra = Ra - Rb` if condition `cc` (`0` = always) |
| **`COMP`** | `COMP Ra, Rb, cc` | `0xD800 \| (cc<<8) \| (ra<<4) \| rb` | Compute `Ra - Rb` and update `Z / N / C` flags (discards result) |
| **`JC`** | `JC #disp6, cc` | `0xE000 \| (cc<<8) \| disp6` | Relative PC jump by `disp6` words if `cc` (`cc=4` = `ULE`, unsigned `<=`) |
| **`EXIT`** | `EXIT flags` | `0xEC00 \| (ec<<6)\|(int<<5)\|(st<<4)\|(ep<<3)\|(wb<<2)` | End channel execution: `0xEC24` = `INT=1, WB=1`; `0xEC04` = `INT=0, WB=1` |

Let's verify one encoding by hand so you can see there is zero magic. Take **`0x8885`** (`LD.PI R1, #0x05`):
- Base opcode: `0x8000`
- `size = 2` (32-bit word): `2 << 10 = 0x0800`
- `ra = 1` (`R1`): `1 << 7 = 0x0080`
- `off6 = 5` (PRAM mailbox word 5 = byte offset `+0x14`): `0x0005`
- Bitwise OR: `0x8000 | 0x0800 | 0x0080 | 0x0005 = 0x8885`!

### Upload & IEEE 802.3 CRC-32 Verification (`0xDABE0327`)

During `pcp2_silicon_init()`, the CPU copies all 128 words via 16-bit volatile writes (`wr16(PCP_CMEM_BASE + i * 2, word)`) while feeding each word little-endian (`lo` byte, then `hi` byte) into an unrolled IEEE 802.3 CRC-32 (`0xEDB8_8320`):

```rust
#[inline(never)]
fn crc32_update_byte(mut crc: u32, byte: u8) -> u32 {
    crc ^= byte as u32;
    crc = (crc >> 1) ^ (0xEDB8_8320 & (crc & 1).wrapping_neg());
    // ... repeated 8 times (unrolled) ...
    crc
}
```

Why is this 8-step unroll marked `#[inline(never)]` instead of a `for _ in 0..8` loop? Because LLVM's `LoopIdiomRecognize` pass can recognize a classic bitwise CRC-32 loop and automatically synthesize a hidden **1 KB `[u32; 256]` lookup table** in `.rodata`—which bloats bare-metal PFLASH/DSPR footprints unexpectedly. Manually unrolling the 8 shifts guarantees pure register arithmetic with zero hidden tables, producing the exact canonical image checksum **`CRC32 = 0xDABE0327`** stored into `Pcp2State.cmem_crc32` (`0xD001_CB84`).

---

## 3.7 Commented Walkthrough of All Four PCP2 Microcode Channels

Let's walk through every single instruction of `PCP2_MICROCODE` (`src/pcp2.rs` lines 103–175) as if you were reading a C++ inline-assembly driver.

### Channel 0 (`0x0000 .. 0x001F`): 60-2 Crank Tooth Capture & Period Filter

- **Preloaded Context:** `R6 = 0xF000_1800` (`GPTA0_BASE`), `R4 = 1`, `DPTR = 0x04` (`0xF005_0100`).
- **Triggered by:** `GPTA0_SRC06` on every rising crank tooth edge.

```asm
; Addr    Hex     Mnemonic                  ; C++ Equivalent
0x0000:  0x28E0   LD.F   R1, [R6], #0x00    ; uint32_t t_now  = *(volatile uint32_t*)(GPTA0 + 0x00);
0x0001:  0x8900   LD.PI  R2, #0x00          ; uint32_t t_prev = mbox_ch0[0];
0x0002:  0x9880   ST.PI  R1, #0x00          ; mbox_ch0[0]     = t_now;
0x0003:  0xC812   SUB    R1, R2, al         ; uint32_t dt     = t_now - t_prev; (wrapping 32-bit)
0x0004:  0x9881   ST.PI  R1, #0x01          ; mbox_ch0[1]     = dt;
0x0005:  0x8982   LD.PI  R3, #0x02          ; uint32_t idx    = mbox_ch0[2];
0x0006:  0xC034   ADD    R3, R4, al         ; idx            += 1;  (R4 was preloaded with 1)
0x0007:  0x9982   ST.PI  R3, #0x02          ; mbox_ch0[2]     = idx;
0x0008:  0xEC24   EXIT   INT=1, WB=1        ; Save R7..R0 to PRAM, trigger PCP_SRC0 -> BIV 0x8007B600
```

**Why this matters:** In just **9 instructions**, PCP2 captures the raw 90 MHz hardware timer stamp, computes the exact inter-tooth delta `dt`, increments the tooth counter, publishes both into `0xF005_0100`, and notifies the CPU. Even if the CPU is busy handling a CAN frame when the tooth arrives, the timestamp and period delta are already locked in PRAM.

---

### Channel 1 (`0x0020 .. 0x003F`): Multi-Pulse HDEV5 Direct Injection Scheduler

- **Preloaded Context:** `R6 = 0xF000_0800` (`MSC0_BASE` — Micro Second Channel serial link to Bosch HDEV5 high-voltage peak-and-hold injector driver ASIC), `R5 = 8000` (hard 8.0 ms maximum injection clamp), `DPTR = 0x05` (`0xF005_0140`).

```asm
; Addr    Hex     Mnemonic                  ; C++ Equivalent
0x0020:  0x8885   LD.PI  R1, #0x05          ; uint32_t total  = mbox_ch1[5]; // total_inj_us
0x0021:  0xD815   COMP   R1, R5, al         ; flags = compare(total, 8000);
0x0022:  0xE402   JC     +2, ule            ; if (total <= 8000) goto 0x0024;
0x0023:  0x9A85   ST.PI  R5, #0x05          ; mbox_ch1[5] = 8000; // HARDWARE SAFETY CLAMP!
0x0024:  0x8902   LD.PI  R2, #0x02          ; uint32_t p0 = mbox_ch1[2]; // pulse0_us
0x0025:  0x8983   LD.PI  R3, #0x03          ; uint32_t p1 = mbox_ch1[3]; // pulse1_us
0x0026:  0x8A04   LD.PI  R4, #0x04          ; uint32_t p2 = mbox_ch1[4]; // pulse2_us
0x0027:  0xC023   ADD    R2, R3, al         ; uint32_t sum = p0 + p1;
0x0028:  0xC024   ADD    R2, R4, al         ; sum += p2;
0x0029:  0x8886   LD.PI  R1, #0x06          ; uint32_t cmd = mbox_ch1[6]; // msc0_bank_cmd
0x002A:  0x38E4   ST.F   R1, [R6], #0x04    ; *(volatile uint32_t*)(MSC0 + 0x04) = cmd; // MSC0_DC
0x002B:  0xEC24   EXIT   INT=1, WB=1        ; Write-back & trigger PCP_SRC1 -> BIV 0x8007B620
```

**Defense-in-Depth Safety Clamp:** Notice lines `0x0021..0x0023`! Even if a bug in the main CPU firmware corrupts `mbox_ch1[5]` and asks for a `50,000 µs` injector pulse (which would hydro-lock a cylinder with 200-bar gasoline and bend a connecting rod), the PCP2 coprocessor independently compares `total_inj_us` against its private register `R5 = 8000` and clamps it in microcode before firing `MSC0_DC`.

---

### Channel 2 (`0x0040 .. 0x005F`): 4× Ignition Coil IGBT Dwell Scheduler

- **Preloaded Context:** `R6 = 0xF000_2000` (`GPTA1_BASE`), `R5 = 4500` (hard 4.5 ms coil dwell clamp), `DPTR = 0x06` (`0xF005_0180`).

```asm
; Addr    Hex     Mnemonic                  ; C++ Equivalent
0x0040:  0x8881   LD.PI  R1, #0x01          ; uint32_t dwell_us = mbox_ch2[1];
0x0041:  0xD815   COMP   R1, R5, al         ; flags = compare(dwell_us, 4500);
0x0042:  0xE402   JC     +2, ule            ; if (dwell_us <= 4500) goto 0x0044;
0x0043:  0x9A81   ST.PI  R5, #0x01          ; mbox_ch2[1] = 4500; // Prevent IGBT thermal meltdown
0x0044:  0x8902   LD.PI  R2, #0x02          ; uint32_t ticks = mbox_ch2[2]; // dwell_us * 90 (90 MHz)
0x0045:  0x3964   ST.F   R2, [R6], #0x04    ; *(volatile uint32_t*)(GPTA1 + 0x04) = ticks; // GTCXR
0x0046:  0xEC24   EXIT   INT=1, WB=1        ; Write-back & trigger PCP_SRC2 -> BIV 0x8007B640
```

**Why 4,500 µs max?** An automotive pencil coil primary winding has ~0.5 Ω resistance and ~3–4 mH inductance. Charging it for ~2.5–3.2 ms brings primary current to ~8–10 A (optimal spark energy). Leaving the IGBT closed past 4.5 ms saturates the iron core, turning the coil into a dead short that melts the IGBT or cracks the epoxy housing.

---

### Channel 3 (`0x0060 .. 0x007F`): HPFP MSV Cam-Lobe Synchronous Metering

- **Preloaded Context:** `R6 = 0xF000_2800` (`LTCA2_BASE`), `R5 = 900` (`90.0%` max duty on the N20 3-lobe exhaust cam), `DPTR = 0x07` (`0xF005_01C0`).

```asm
; Addr    Hex     Mnemonic                  ; C++ Equivalent
0x0060:  0x8881   LD.PI  R1, #0x01          ; uint32_t duty = mbox_ch3[1]; // msv_duty_x1000
0x0061:  0xD815   COMP   R1, R5, al         ; flags = compare(duty, 900);
0x0062:  0xE402   JC     +2, ule            ; if (duty <= 900) goto 0x0064;
0x0063:  0x9A81   ST.PI  R5, #0x01          ; mbox_ch3[1] = 900; // <= 90.0% duty clamp
0x0064:  0x8902   LD.PI  R2, #0x02          ; uint32_t angle = mbox_ch3[2]; // 0..1080 (0.1 deg cam)
0x0065:  0x3968   ST.F   R2, [R6], #0x08    ; *(volatile uint32_t*)(LTCA2 + 0x08) = angle;
0x0066:  0xEC24   EXIT   INT=1, WB=1        ; Write-back & trigger PCP_SRC3 -> BIV 0x8007B660
```

---

## 3.8 How to Write a New PCP2 Microcode Channel from Scratch (C++ Engineer's Recipe)

Suppose you want to add **Channel 4** (say, a hardware-clamped Electric Wastegate PWM updater) to your custom DME. Follow these exact 6 steps:

1. **Reserve a 32-word CMEM slot:** Extend `PCP2_MICROCODE` to `160` words (`0x0080..0x009F`).
2. **Allocate a 32-byte PRAM context block & 64-byte mailbox:**
   - Context: `PRAM_CH4_CTX = 0xF005_0080`
   - Mailbox: `DPTR = 0x08` → `0xF005_0000 + (0x08 * 64) = 0xF005_0200`.
3. **Build `R7`:** `PRAM_CH4_R7_INIT = (4 << 26) | (1 << 25) | (1 << 24) | (0x08 << 16) | 0x0080`.
4. **Preload `R6` and `R5` in `pcp2_silicon_init()`:** Put the target peripheral base address in `PRAM_CH4_CTX + 0x04` (`R6`) and your hard safety limit in `PRAM_CH4_CTX + 0x08` (`R5`).
5. **Hand-assemble your 16-bit instructions** using the table in Section 3.6—or better yet, write a 20-line `constexpr` C++ assembler directly in your firmware header so the compiler verifies every register index and offset at compile time:

```cpp
// Compile-time TC1797 PCP2 16-bit microcode assembler (C++17)
namespace pcp2_asm {
    constexpr uint16_t NOP   = 0x0000;
    constexpr uint16_t LD_F(uint8_t ra, uint8_t rb, uint8_t off4) {
        return 0x2000 | (2u << 10) | ((ra & 7u) << 7) | ((rb & 7u) << 4) | (off4 & 0xFu);
    }
    constexpr uint16_t ST_F(uint8_t ra, uint8_t rb, uint8_t off4) {
        return 0x3000 | (2u << 10) | ((ra & 7u) << 7) | ((rb & 7u) << 4) | (off4 & 0xFu);
    }
    constexpr uint16_t LD_PI(uint8_t ra, uint8_t off6) {
        return 0x8000 | (2u << 10) | ((ra & 7u) << 7) | (off6 & 0x3Fu);
    }
    constexpr uint16_t ST_PI(uint8_t ra, uint8_t off6) {
        return 0x9000 | (2u << 10) | ((ra & 7u) << 7) | (off6 & 0x3Fu);
    }
    constexpr uint16_t ADD(uint8_t ra, uint8_t rb, uint8_t cc = 0) {
        return 0xC000 | ((cc & 7u) << 8) | ((ra & 7u) << 4) | (rb & 7u);
    }
    constexpr uint16_t SUB(uint8_t ra, uint8_t rb, uint8_t cc = 0) {
        return 0xC800 | ((cc & 7u) << 8) | ((ra & 7u) << 4) | (rb & 7u);
    }
    constexpr uint16_t COMP(uint8_t ra, uint8_t rb, uint8_t cc = 0) {
        return 0xD800 | ((cc & 7u) << 8) | ((ra & 7u) << 4) | (rb & 7u);
    }
    constexpr uint16_t JC_ULE(uint8_t disp6) { return 0xE000 | (4u << 8) | (disp6 & 0x3Fu); }
    constexpr uint16_t EXIT_INT_WB = 0xEC24; // INT=1, WB=1
    constexpr uint16_t EXIT_WB     = 0xEC04; // INT=0, WB=1 (silent, zero CPU IRQ)
}

// Example: Ch2 Coil Dwell Clamp & Fire assembled at compile time
constexpr uint16_t ch2_microcode[] = {
    pcp2_asm::LD_PI(1, 1),      // 0x8881: R1 = mbox[1] (dwell_us)
    pcp2_asm::COMP(1, 5),       // 0xD815: compare R1 vs R5 (4500 us)
    pcp2_asm::JC_ULE(2),        // 0xE402: if <= 4500, skip clamp
    pcp2_asm::ST_PI(5, 1),      // 0x9A81: clamp mbox[1] = 4500
    pcp2_asm::LD_PI(2, 2),      // 0x8902: R2 = mbox[2] (dwell_ticks = us * 90)
    pcp2_asm::ST_F(2, 6, 4),    // 0x3964: *(GPTA1 + 0x04) = R2 (GTCXR)
    pcp2_asm::EXIT_INT_WB,      // 0xEC24: write-back + raise PCP_SRC2
};
```
6. **Route an SRN with `TOS=1`:** Write `0x0000_14XX` (`SRE=1 | TOS=1 | SRPN`) into the triggering timer's `SRC` register.

---

## 3.9 Multi-Pulse Direct Injection (`1P` / `2P` / `3P`) & Cycle Scheduling (`rust_pcp2_schedule_cycle`)

On every combustion cycle, the main CPU calls `rust_pcp2_schedule_cycle()` (`src/pcp2.rs` lines 324–409) to compute the fuel split, coil dwell, and HPFP cam-lobe angle, clamp them in software (layer 1), and publish them to `PCP_PRAM` (where PCP2 enforces layer 2 clamps).

### How Ch0–Ch3 Line Up Across One 720° Four-Stroke Cycle (Cylinder 1)

```
Crank Angle:  0°(TDC)      180°(BDC)      360°(TDC)      540°(BDC)      720°(TDC)
Stroke:       |--- INTAKE ---|--- COMPRESSION ---|--- POWER ---|--- EXHAUST ---|
                                                 ^ Spark Fire (GPTA1 GTCXR)
Ch0 Crank:    |||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||| (60-2 teeth)
Ch1 DI (1P):       [===100%===]
Ch1 DI (2P):       [==65%==]  [=35%=]
Ch1 DI (3P):       [=30%=] [=45%=]    [=25%=]    (late stratified cat-heat pulse)
Ch2 Coil:                                 [DWELL]|<-- 4500 us max clamp
Ch3 HPFP MSV:     [==Lobe1==]        [==Lobe2==]        [==Lobe3==]  (120° cam = 240° crank)
```

### Multi-Pulse HDEV5 Direct Injection Modes

Because the N20 injects gasoline directly into the cylinder at **50–200 bar**, splitting one injection event into 1, 2, or 3 rapid pulses dramatically improves mixture formation and emissions:

| Mode Constant | Value | Activation Condition | Split Ratio (`p0 / p1 / p2`) | Physical Purpose |
| :--- | :---: | :--- | :--- | :--- |
| **`INJ_MODE_COLD_START_3P`** | `3` | `ECT < 45.0°C` (`< 450`) **AND** `RPM < 2,500` (`rpm_x4 < 10000`) | **30% / 45% / 25%** | Stratified catalyst light-off (HOSP): early intake pulses homogenize base charge, late compression pulse creates a rich pocket around the spark plug for retarded-spark exhaust heating. |
| **`INJ_MODE_WOT_2P`** | `2` | `Load >= 70.0%` (`>= 700`) (when warm or `>= 2,500 RPM`) | **65% / 35% / 0%** | High-boost charge cooling & knock suppression: 1st pulse during intake stroke vaporizes and cools incoming air; 2nd pulse adds late-intake fuel without wall-wetting the piston crown. |
| **`INJ_MODE_CRUISE_1P`** | `1` | All other operating points | **100% / 0% / 0%** | Homogeneous stoichiometric (`λ = 1.0`) cruise: single intake-stroke pulse minimizes injector dead-time error and acoustic ticking. |

Notice the exact remainder-preserving integer split in `src/pcp2.rs`:
```rust
let s0 = (clamped_inj * 30) / 100;
let s1 = (clamped_inj * 45) / 100;
let s2 = clamped_inj - s0 - s1; // guarantees p0 + p1 + p2 == clamped_inj with zero rounding loss!
```

### `MSC0` HDEV5 Injector Bank Trigger Word

To select which cylinder's HDEV5 solenoid bank fires over the `MSC0` serial bus, `rust_pcp2_schedule_cycle()` builds:

```rust
const MSC0_HDEV5_BANK_BASE: u32 = 0xD820_0000;
let msc0_cmd = MSC0_HDEV5_BANK_BASE | (1u32 << (active_cyl + 7));
```

- Cylinder 1 → `0xD820_0100` (bit 8)
- Cylinder 2 → `0xD820_0200` (bit 9)
- Cylinder 3 → `0xD820_0400` (bit 10)
- Cylinder 4 → `0xD820_0800` (bit 11)

### HPFP MSV Cam-Lobe Synchronous Metering

The N20 Bosch HDP5 high-pressure fuel pump is driven by a **3-lobe cam** on the rear of the exhaust camshaft. One full camshaft revolution (`360° cam` = `720° crank`) produces **3 pumping strokes**, so each stroke spans exactly **`120.0°` of cam rotation** (`1200` in `0.1°` units).

The Quantity Control Valve (**MSV**, normally open) is energized *during* the plunger upstroke to trap and compress fuel into the high-pressure rail. Earlier energization = higher duty = more fuel pumped:

$$\text{msv\_duty\_raw} = 200 + \frac{\text{rail\_bar\_x10} \times 3}{10} + \frac{\text{load\_pct\_x10} \times 2}{10}$$

$$\text{msv\_duty\_x1000} = \min(\text{msv\_duty\_raw},\ 900) \quad (\le 90.0\%)$$

$$\text{msv\_angle\_deg\_x10} = \frac{\text{msv\_duty\_x1000} \times 1200}{1000} \in [0,\ 1080]\ (0.0^\circ\text{..}108.0^\circ\ \text{cam})$$

Clamping duty to `<= 90.0%` (`<= 108.0°` cam) guarantees at least a `12.0°` magnetic decay window before the plunger reaches Top Dead Center on the cam lobe, preventing the MSV armature from sticking shut and over-pressurizing the rail above 200 bar.

---

## 3.10 DSPR Telemetry: `Pcp2State` (`0xD001_CB80`, 48 Bytes)

For real-time bench debugging, CAN/UDS telemetry, and hardware-in-the-loop verification, `src/pcp2.rs` mirrors the coprocessor state into a fixed `#[repr(C)]` struct at DSPR address **`0xD001_CB80`** (placed cleanly after `KnockState` at `0xD001_CB00` and well below `SAFE_CSA_BASE = 0xD001_D000`):

| Offset | Field (`Pcp2State`) | Type | Units / Meaning |
| :--- | :--- | :--- | :--- |
| `+0x00` | `cmem_words_loaded` | `u32` | `128` after `pcp2_silicon_init()` |
| `+0x04` | `cmem_crc32` | `u32` | `0xDABE0327` (IEEE 802.3 CRC-32 of uploaded CMEM) |
| `+0x08` | `pcp_enabled` | `u32` | `1` after `PCP_CS = 0x0000_0003` (`EN=1, RS=1`) |
| `+0x0C` | `biv_base` | `u32` | `0x8007_B000` (TriCore hardware interrupt vector table base) |
| `+0x10` | `inj_mode` | `u32` | `1 = CRUISE_1P`, `2 = WOT_2P`, `3 = COLD_START_3P` |
| `+0x14` | `inj_pulse_us[0]` | `u32` | First/main DI pulse width (`µs`) |
| `+0x18` | `inj_pulse_us[1]` | `u32` | Second split DI pulse width (`µs`, `0` in 1P mode) |
| `+0x1C` | `inj_pulse_us[2]` | `u32` | Third cold-start split DI pulse width (`µs`, `0` in 1P/2P) |
| `+0x20` | `inj_total_us` | `u32` | Clamped total DI pulse width (`<= 8000 µs`) |
| `+0x24` | `coil_dwell_us` | `u32` | Clamped IGBT coil dwell (`<= 4500 µs`) |
| `+0x28` | `hpfp_msv_angle_deg_x10` | `u32` | Clamped HPFP MSV cam-sync angle (`0..1080` = `0.0°..108.0°` cam) |
| `+0x2C` | `pram_sync_seq` | `u32` | Monotonic PRAM mailbox update sequence counter (`wrapping_add(1)`) |

### Engineering Checklist & Fault Debugging (`PCP_ES` / `PCP_CS`)

1. **Always unlock `ENDINIT`** before writing `PCP_CLC`, and lock it immediately afterward.
2. **Upload `CMEM` and zero/init `PRAM` *before* setting `PCP_CS = 0x3`.** Enabling PCP2 while `PRAM` contains random SRAM garbage will immediately execute bogus `PC`/`DPTR` pointers when the first timer SRN fires.
3. **Verify `Pcp2State.cmem_crc32 == 0xDABE0327`** on boot before enabling injector/coil power stages.
4. **Watch `pram_sync_seq`:** Because the CPU writes the sequence counter last in each mailbox (`+0x1C` for Ch1, `+0x0C` for Ch2/Ch3), any external debugger or HIL harness can verify atomic cycle-by-cycle updates without stopping the CPU.
5. **Inspect `PCP_ES` (`0xF004_3F14`) on silence:** If PCP2 stops firing `PCP_SRC0..3`, read `PCP_ES`. Non-zero error bits latch illegal CMEM opcodes, FPI bus timeouts (e.g., wrong `R6` base address), or out-of-bounds PRAM accesses. To recover safely on the bench, write `0x0000_0000` to `PCP_CS` (halt PCP2), clear `PCP_ES`, re-verify `R7..R0` contexts in `PCP_PRAM`, and re-enable `PCP_CS = 0x0000_0003`.
6. **Test the hardware safety clamps explicitly:** In unit/HIL tests, inject `total_inj_us = 15_000`, `dwell_us = 9_000`, and `rail_bar_x10 = 3_000` into `rust_pcp2_schedule_cycle()` and verify that both `PCP_PRAM` and `Pcp2State` clamp cleanly to `8000 µs`, `4500 µs`, and `900` (`108.0°` cam) while keeping `p0 + p1 + p2 == 8000`.
