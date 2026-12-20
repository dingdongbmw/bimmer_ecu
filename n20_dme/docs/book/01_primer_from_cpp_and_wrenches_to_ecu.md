# Chapter 1: Primer — From Java/C++ and Wrenches to a Bare-Metal Automotive ECU

If you have spent your career writing Java microservices, C++ backend engines, or Linux daemons—and you also know how to change spark plugs, read a wiring diagram, and explain the four strokes of an internal combustion engine—you already have 80% of what it takes to write a complete automotive Engine Control Unit (ECU). What separates a cloud server from a **BMW N20B20O0 Bosch MEVD17.2.9 DME** is not mysterious black magic; it is a small, rigid set of physical, electrical, and real-time constraints.

When a JVM pauses for 120 milliseconds to run a Stop-the-World Garbage Collection cycle, a web user barely notices a stutter. When a turbocharged 2.0-liter inline-4 engine spinning at **7,000 RPM** pauses for 120 milliseconds:

$$\text{Revolutions in } 120\text{ ms} = \frac{7000\text{ rev/min}}{60\text{ s/min}} \times 0.120\text{ s} = 14\text{ crankshaft revolutions} = 5{,}040^\circ$$

In 120 milliseconds at 7,000 RPM, the engine completes **28 combustion events**. Even a **1-millisecond** scheduling jitter at 7,000 RPM equals:

$$\Delta \theta = \frac{7000 \times 360^\circ}{60{,}000\text{ ms}} = 42.0^\circ\text{ of crankshaft rotation}$$

Forty-two degrees of spark error is the difference between smooth peak cylinder pressure at $14^\circ$ ATDC and violent detonation that shatters a piston ringland in two revolutions.

This chapter translates your Java/C++ software instincts and weekend-mechanic intuition into the exact mental model used throughout the `n20_dme` firmware.

---

## 1.1 Why Bare-Metal `no_std`? (No OS, No Heap, No GC, No Exceptions)

Open `/tmp/opencode/bimmer_ecu/n20_dme/src/lib.rs` and look at the very top:

```rust
#![no_std]

use core::panic::PanicInfo;

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    loop {}
}
```

To a Java or C++ engineer, `#![no_std]` feels startlingly austere: there is no `std::vector`, no `ArrayList`, no `new`/`malloc`/`free`, no `std::thread`, no `println!`, no filesystem, no virtual memory (`mmap`), and no Linux or Windows kernel underneath you. Your compiled machine code *is* the entire software universe running directly on the Infineon TriCore TC1797 silicon.

### Four Hard Engineering Reasons Automotive ECUs Ban OSes, Heaps, and GC

1. **Worst-Case Execution Time (WCET) Is Everything:**
   In server engineering, you optimize *throughput* and *p99 latency*. In hard real-time engine control, *average* speed is irrelevant—only the **absolute worst-case execution time** matters. A `malloc()`/`free()` heap fragments over hours of stop-and-go traffic, causing unpredictable allocator search times—or worse, returning `NULL` (Out-Of-Memory) at 130 km/h in the passing lane. By banning dynamic allocation entirely, every single byte of state lives at a fixed, statically known address in **DSPR** (`0xD000_0000`) or **PSPR** (`0xC000_0000`), or inside a bounded call stack / hardware CSA pool. Memory exhaustion is mathematically impossible.
2. **Zero Stop-the-World Pauses & Zero Exception Unwinding:**
   Java's garbage collector and C++'s zero-cost exception unwinding (`try`/`catch` `.eh_frame` tables) introduce non-deterministic pauses and large metadata footprints. In `build_rust_dme.sh`, we compile with `-C panic=abort`. In safety-critical firmware, normal code **never panics**: every array access is bounds-checked or statically sized, every divisor is guarded against zero, and every actuator command is clamped with `clamp_i32()`.
3. **Fail-Safe Watchdog Semantics:**
   Look at `#[panic_handler]` above: why does it just spin in `loop {}`? On a desktop OS, crashing prints a stack trace and exits. On a car, if an impossible software bug ever traps into `panic()`, spinning in `loop {}` immediately stops `rust_dme_cyclic_step()` from servicing the internal **TC1797 Watchdog (`SCU_WDT`)** and the external **Bosch `CY320` SPI Q&A Watchdog**. Within milliseconds, the `CY320` ASIC pulls the hardware **Actuator Bank Enable (`ABE`)** line LOW—physically disconnecting power from all 4 ignition coils and 4 direct injectors—and resets the MCU cleanly.
4. **Zero Syscall or Context-Switch Overhead:**
   Reading an intake manifold pressure sensor or updating a PWM duty cycle cannot wait for a kernel syscall trap. On bare metal, reading a hardware register is a single 32-bit CPU load instruction—roughly **11 nanoseconds** at 180 MHz.

### Mental Translation Table: Desktop Java/C++ vs. `n20_dme` Bare-Metal Rust

| Software Concept | Desktop Java / C++ | Bare-Metal `no_std` DME (`n20_dme`) |
| :--- | :--- | :--- |
| Memory allocation | `new`, `malloc`, GC heap | Fixed compile-time addresses in DSPR/PSPR (`src/regs.rs`) |
| Collections | `ArrayList`, `std::vector`, `HashMap` | Fixed-size arrays (`[u32; 4]`, `u16[20]`, 8-slot ring buffers) |
| Concurrency | OS threads, `synchronized`, `std::mutex` | Hardware interrupts (`BIV`), `PCP2` coprocessor, 2 ms cyclic step |
| Error handling | Exceptions (`throw`/`catch`) | Clamping (`clamp_i32`), plausibility masks, Bosch DSM/DFES DTCs |
| Hardware I/O | Kernel drivers, `/dev/*`, sockets | Memory-Mapped I/O (MMIO) volatile reads/writes (`rd32`/`wr32`) |
| Numeric math | IEEE-754 `float` / `double` | Scaled fixed-point integers (`i8`/`u8`/`i16`/`u16`/`i32`/`u32`) |
| Crash recovery | Process exits, OS reclaims RAM | Watchdog starvation → `CY320` cuts `ABE` → controlled MCU reset |

---

## 1.2 Memory-Mapped I/O (MMIO): Talking to Silicon with Volatile Pointers

In user-space Java or C++, a memory address always points to RAM holding bytes of data. On a microcontroller like the TC1797, the 32-bit physical address bus (`0x0000_0000` to `0xFFFF_FFFF`) is wired like a giant telephone switchboard:
- `0x8000_0000..0x803F_FFFF` connects to **4 MB NOR Flash** (code & calibration maps).
- `0xD000_0000..0xD001_FFFF` connects to **128 KB fast SRAM** (DSPR).
- `0xF000_0000..0xF030_FFFF` connects directly to **hardware flip-flops inside peripheral silicon blocks**—timers, ADCs, CAN controllers, SPI shift registers, and GPIO pin drivers. These are called **Special Function Registers (SFRs)**.

When your code executes:

```rust
wr32(0xF000_0F04, 0x0000_0002); // P3_OMR: Set Port 3, Pin 1 HIGH
```

you are not storing the integer `2` in RAM. You are routing electrical signals on the TC1797's internal peripheral bus to flip a transistor latch that drives physical package ball `P3.1` to `+3.3 V` / `+5 V` on the MEVD17.2.9 circuit board!

### Why `volatile` Is Non-Negotiable (and How Optimizers Break Drivers Without It)

Imagine writing a C++ function to unlock the TC1797's `ENDINIT` hardware protection (`src/scu.rs`) **without** `volatile`:

```cpp
// BROKEN C++ WITHOUT VOLATILE!
uint32_t *wdt_con0 = (uint32_t *)0xF00005F0;
*wdt_con0 = password_word;            // Step 1: Password Access
*wdt_con0 = (password_word & ~0xF) | 2; // Step 2: Modify Access (ENDINIT=0)
while ((*wdt_con0 & 0x0001) != 0) {}  // Step 3: Wait for silicon to clear bit 0
```

At `-O2`, GCC or LLVM looks at that code and applies standard RAM assumptions:
1. **Dead-Store Elimination:** *"You wrote `password_word` to `*wdt_con0` and immediately overwrote `*wdt_con0` without reading it—so I will delete Step 1!"* Result: Hardware never receives the password and throws a Class 1 Protection Trap on Step 2.
2. **Loop-Invariant Code Motion:** *"Nothing inside the `while` loop writes to `*wdt_con0`, so I will read it once before the loop and turn it into `while (true) {}`!"* Result: The ECU hangs forever on boot.

To forbid the compiler from making RAM assumptions about hardware registers, `src/regs.rs` defines ten thin `#[inline(always)]` wrappers around `core::ptr::read_volatile` and `core::ptr::write_volatile`:

```rust
#[inline(always)]
pub fn rd8(addr: u32) -> u8   { unsafe { read_volatile(addr as *const u8) } }
#[inline(always)]
pub fn wr8(addr: u32, val: u8) { unsafe { write_volatile(addr as *mut u8, val) } }

#[inline(always)]
pub fn rd16(addr: u32) -> u16   { unsafe { read_volatile(addr as *const u16) } }
#[inline(always)]
pub fn wr16(addr: u32, val: u16) { unsafe { write_volatile(addr as *mut u16, val) } }

#[inline(always)]
pub fn rd16_i(addr: u32) -> i16   { unsafe { read_volatile(addr as *const i16) } }
#[inline(always)]
pub fn wr16_i(addr: u32, val: i16) { unsafe { write_volatile(addr as *mut i16, val) } }

#[inline(always)]
pub fn rd32(addr: u32) -> u32   { unsafe { read_volatile(addr as *const u32) } }
#[inline(always)]
pub fn wr32(addr: u32, val: u32) { unsafe { write_volatile(addr as *mut u32, val) } }

#[inline(always)]
pub fn rd32_i(addr: u32) -> i32   { unsafe { read_volatile(addr as *const i32) } }
#[inline(always)]
pub fn wr32_i(addr: u32, val: i32) { unsafe { write_volatile(addr as *mut i32, val) } }
```

In C++, `rd32(addr)` is literally `*(volatile uint32_t *)addr`. Using `volatile` guarantees three things:
1. Every read/write emits an actual TriCore load/store machine instruction.
2. The exact width (8-bit, 16-bit, or 32-bit) is respected—critical because many TC1797 SFRs *only* allow 32-bit aligned bus transactions!
3. Volatile operations are never reordered relative to one another by the compiler.

---

## 1.3 Fixed-Point Integer Math vs. IEEE-754 Floating Point

Browse `src/regs.rs` lines 35–137 and you will notice something immediately striking—there is not a single `f32` or `f64` anywhere in the entire 25-module firmware. Every physical quantity is represented as a **scaled integer**:

| Bosch Variable (`src/regs.rs`) | Address | Type | Physical Scaling (LSB) | Example Physical Value → Raw Int |
| :--- | :--- | :---: | :--- | :--- |
| `RAM_NMOT_W` (Engine RPM) | `0xD000_2A92` | `u16` | `0.25 rpm/LSB` | `3000.0 rpm` $\to$ `12000` |
| `RAM_TMOT` (Coolant Temp) | `0xC000_1C4E` | `u8` | `0.75 °C/LSB - 48 °C` | `90.0 °C` $\to$ `184` |
| `RAM_PS_W` (Intake MAP) | `0xD000_2D36` | `u16` | `0.0390625 hPa/LSB` | `1000.0 hPa` $\to$ `25600` |
| `RAM_PRIST_W` (Rail Pressure) | `0xC000_1204` | `u16` | `0.0005 MPa/LSB` | `15.0 MPa` (150 bar) $\to$ `30000` |
| `RAM_HUBEV_IST` (VVT Lift) | `0xC000_1386` | `u16` | `0.001 mm/LSB` | `9.900 mm` $\to$ `9900` |
| `RAM_WNWE_W` (Intake VANOS) | `0xD000_2AA2` | `i16` | `0.0078125 deg/LSB` | `+25.0 deg` $\to$ `3200` |
| `RAM_LAMSONI_W` (Lambda) | `0xD000_2B92` | `u16` | `1/4096` | `λ = 0.850` $\to$ `3482` |
| `RAM_ZWIST` (Spark Advance) | `0xD000_12C3` | `i8` | `0.75 deg/LSB` | `+18.0 deg BTDC` $\to$ `24` |

### Why Those Seemingly Bizarre Scales Are Actually Genius

Look closely at the fractions behind Bosch's scaling constants:
- **`0.0390625 hPa` (`RAM_PS_W`):** $\frac{10}{256} = \frac{10}{2^8}$. Converting raw MAP counts to kPa is literally `(raw * 10) >> 8` (or `raw / 256` in deca-hPa)!
- **`0.0078125 deg` (`RAM_WNWE_W`, `RAM_VFZG_W`):** $\frac{1}{128} = 2^{-7}$. Pure `Q8.7` signed fixed-point—7 fractional bits!
- **`1/4096` (`RAM_LAMSONI_W`):** $2^{-12}$. Stoichiometric $\lambda = 1.000$ is exact integer `4096`. Multiplying a base fuel mass `fuel_mg` by `lambda` is `(fuel_mg * raw_lambda) >> 12`—**one integer multiply and one 1-cycle bit shift**.
- **`0.75 °C - 48 °C` (`RAM_TMOT`, `RAM_TANS`, `RAM_TUMG`):** Packs the entire physical automotive range (`-48.0 °C` to `+143.25 °C`) into a single **1-byte `u8`** with $0.75^\circ\text{C}$ precision.

### Four Reasons Fixed-Point Beats IEEE-754 Floats in a DME
1. **Zero `NaN` / `Inf` Poisoning:** In IEEE-754, a single `0.0 / 0.0` produces `NaN`, which silently propagates through every downstream PID filter and map lookup, permanently latching an actuator until reboot. Integers cannot become `NaN`.
2. **Uniform Precision Across the Physical Range:** Floats waste precision near `0.0` and lose precision at large magnitudes. Fixed-point `u16` gives identical `0.0005 MPa` (`0.005 bar`) resolution whether rail pressure is `5 bar` at idle or `200 bar` at full boost.
3. **No Software Float Emulation Overhead:** Our Stage 1 Rust target (`riscv32i-unknown-none-elf`, Chapter 2.7) has no hardware FPU, keeping the LLVM IR 100% pure 32-bit integer arithmetic with zero `soft-fp` library bloat.
4. **Bit-Exact Determinism Across SIL, HIL, and Silicon:** Integer math produces bit-for-bit identical outputs whether running inside x86 unit tests, Unicorn emulation, or a real TC1797 bolted to a BMW N20 intake manifold.

### Worked Fixed-Point Example: Converting `RAM_TMOT` & Avoiding Overflow
Suppose we want to compute a temperature-compensated fuel enrichment factor `enrich_x1000` (`1000` = `1.000x`, `1250` = `1.250x`) from `RAM_TMOT`:

```rust
// Read raw u8 coolant byte from Bosch PSPR (0xC000_1C4E)
let raw_tmot: i32 = rd8(RAM_TMOT) as i32;      // Promote u8 -> i32 IMMEDIATELY
let ect_c: i32 = (raw_tmot * 3) / 4 - 48;      // Multiply before divide!
// Cold enrichment: +2.5% per 10 C below 80 C, clamped to [1000, 1400]
let delta_c: i32 = clamp_i32(80 - ect_c, 0, 160);
let enrich_x1000: i32 = clamp_i32(1000 + (delta_c * 25) / 10, 1000, 1400);
```

Notice the three **Fixed-Point Golden Rules** in action:
1. **Promote early** (`u8`/`u16` $\to$ `i32`/`u32`) so intermediate products never wrap at 255 or 65,535.
2. **Multiply before dividing** (`(raw * 3) / 4`, never `(raw / 4) * 3`) so you don't throw away the low bits before scaling.
3. **Clamp every output** with `clamp_i32(v, lo, hi)` (`src/regs.rs`) so a shorted sensor can never wrap an unsigned actuator register into a dangerous command.

---

## 1.4 Two Worlds of Time: 2 ms Cyclic Loops vs. Crank-Synchronous Interrupts

A beginner writing their first ECU often asks: *"Why can't I just write one `while (true)` loop that reads the sensors and fires the injectors?"* Because an internal combustion engine operates in **two incompatible domains of time**:

### Domain 1: Wall-Clock Time (Milliseconds — Thermal, Air, Network, Diagnostics)
Coolant temperature changes over seconds. Accelerator pedal position changes over tens of milliseconds. PT-CAN and FlexRay messages transmit every 10 ms or 20 ms. Watchdogs expect a heartbeat every few milliseconds.

In `src/lib.rs`, this domain is driven by `rust_dme_cyclic_step()` (anchored at Bosch flash entrypoint `0x800F0000`):

```rust
#[no_mangle]
pub extern "C" fn rust_dme_cyclic_step() {
    let s = sensors::acquire_sensors();
    let step_cnt = control::run_control_step(&s);
    scu::wdt_service();
    let _ = asic::ssc0_cy320_service_watchdog(step_cnt);
}
```

Every cyclic tick (2 ms / 10 ms cadence), the main CPU:
1. Samples `ADC0..2` and reads live sensor RAM (`sensors::acquire_sensors()`).
2. Runs the closed-loop torque, air, fuel, spark, mechatronics, transient, adaptation, plausibility, OBD safety, and variant state machines (`control::run_control_step(&s)`).
3. Feeds both watchdogs: the internal TC1797 `SCU_WDT` (`scu::wdt_service()`) and the external Bosch `CY320` SPI Q&A watchdog (`asic::ssc0_cy320_service_watchdog(step_cnt)`).

### Domain 2: Crank-Angle Time (Degrees — Ignition, Direct Injection, HPFP, Knock)
Combustion events do **not** happen every $N$ milliseconds—they happen at exact **crankshaft degrees** across the $720^\circ$ four-stroke cycle (`1-3-4-2` firing order, one combustion every $180^\circ$):

| Engine Speed | $720^\circ$ Cycle Time | $180^\circ$ Firing Interval | $6^\circ$ Tooth Period (60-2 Wheel) | Time per $0.1^\circ$ |
| :---: | :---: | :---: | :---: | :---: |
| **200 RPM** (Cranking) | `600.0 ms` | `150.0 ms` | `5,000.0 µs` | `83.3 µs` |
| **700 RPM** (Warm Idle) | `171.4 ms` | `42.86 ms` | `1,428.6 µs` | `23.8 µs` |
| **3,000 RPM** (Highway) | `40.0 ms` | `10.00 ms` | `333.3 µs` | `5.56 µs` |
| **7,000 RPM** (Redline) | `17.14 ms` | `4.29 ms` | `142.8 µs` | `2.38 µs` |

Look at the bottom row: at 7,000 RPM, a 60-2 crankshaft tooth arrives every **142.8 microseconds**, and achieving $0.1^\circ$ spark accuracy requires **2.38-microsecond** edge precision! A 2 ms (`2,000 µs`) cyclic loop would miss **14 crank teeth per tick** and have an $84^\circ$ spark timing error.

### The Three-Tier Real-Time Hierarchy on TC1797

```
+-----------------------------------------------------------------------------+
| TIER 1: Hardware Timers (GPTA0 / GPTA1 / LTCA2) — 90 MHz (11.1 ns ticks)    |
|   Compare registers drive physical pins directly in silicon with ZERO CPU   |
|   jitter once armed (e.g., exact 2.85 ms coil dwell or 1.42 ms DI pulse).   |
+--------------------------------------^--------------------------------------+
                                       | arms compare registers per tooth
+--------------------------------------+--------------------------------------+
| TIER 2: PCP2 Coprocessor + Crank ISRs (BIV @ 0x8007_B000) — < 2 us latency  |
|   Services every 60-2 crank tooth, tracks tooth_idx (0..57), rev_phase,     |
|   computes exact RPM & 0.1 deg angle, schedules next cyl DI/coil/HPFP.      |
+--------------------------------------^--------------------------------------+
                                       | writes targets into shared mailboxes
+--------------------------------------+--------------------------------------+
| TIER 3: Main TriCore CPU Cyclic Task (rust_dme_cyclic_step, 2 ms / 10 ms)   |
|   Reads ADCs, interpolates 3D maps, runs PIDs, plausibility, CAN/FlexRay,   |
|   UDS diagnostics, and services SCU_WDT + CY320 SPI watchdog.               |
+-----------------------------------------------------------------------------+
```

**Analogy for Java/C++ Engineers:** Think of **Tier 1 (`GPTA`)** as a hardware DMA engine for *time*. Software doesn't sit in a loop watching a clock to turn off Injector 1; it writes `T_start` and `T_end` into `GPTA` compare registers, and the silicon flips the MOSFET gate at the exact 11-nanosecond tick even while the CPU is busy handling a UDS `0x22` CAN request. **Tier 2 (`PCP2` & ISRs)** is a dedicated real-time event loop that reacts to every crank tooth. **Tier 3 (Main CPU)** computes *what* the engine should do (fuel mass, spark angle, boost target), while Tiers 1 and 2 execute *when* to fire it.

---

## 1.5 Automotive Electronics Essentials for Software Engineers

You do not need an electrical engineering degree to write DME drivers, but you *do* need to understand the five physical circuit patterns sitting between a TC1797 pin and the engine bay.

### 1. Pull-Up Resistors, Voltage Dividers & NTC Thermistors
Temperature sensors like Engine Coolant Temperature (**ECT**, `RAM_TMOT`) and Intake Air Temperature (**IAT**, `RAM_TANS`) are passive **NTC (Negative Temperature Coefficient) thermistors** whose resistance drops as temperature rises (roughly $2.5\text{ k}\Omega$ at $20^\circ\text{C}$, falling to $\sim 200\text{ }\Omega$ at $100^\circ\text{C}$).

Because the TC1797's `ADC0..2` kernels only measure **voltage** ($0.0\text{ V}$ to $5.0\text{ V}$), the MEVD17.2.9 PCB connects a precision pull-up resistor $R_{\text{pull}}$ (typically $1\text{ k}\Omega$–$2.49\text{ k}\Omega$) to the regulated $+5.0\text{ V}$ sensor supply:

```
   +5.0 V (CY320 Regulated Sensor Rail)
      |
     [R_pull]  (Precision PCB resistor, e.g. 2.0 kOhm)
      |
      +-------------> TC1797 ADC Input Pin (0..4095 counts, 12-bit)
      |
     [R_NTC(T)] (Engine Coolant / Intake Air Sensor in harness)
      |
     GND (Sensor Ground)
```

By the voltage divider equation:

$$V_{\text{ADC}} = 5.0\text{ V} \times \frac{R_{\text{NTC}}(T)}{R_{\text{pull}} + R_{\text{NTC}}(T)}$$

This topology gives us **automatic wiring-fault detection** (`src/plausibility.rs`, Chapter 6):
- **Unplugged connector / broken wire** ($R_{\text{NTC}} \to \infty$): $V_{\text{ADC}} \approx 5.00\text{ V}$ (**Open Circuit / Short-to-Battery**).
- **Chafed wire shorted to engine block** ($R_{\text{NTC}} \to 0$): $V_{\text{ADC}} \approx 0.00\text{ V}$ (**Short-to-Ground**).
- **Healthy sensor:** Always stays inside the **ratiometric valid window** ($0.25\text{ V} \le V_{\text{ADC}} \le 4.75\text{ V}$). Because the same $+5.0\text{ V}$ rail powers both $R_{\text{pull}}$ and the ADC reference ($V_{\text{AREF}}$), small supply drifts cancel out mathematically!

### 2. Low-Side vs. High-Side MOSFET Drivers & PWM
A TC1797 GPIO pin can only source/sink ~5–10 mA at 3.3 V/5 V—nowhere near the 2 A–15 A needed to open a solenoid or saturate an ignition coil. Every actuator is therefore driven through a power **MOSFET** or **IGBT**:

```
   LOW-SIDE DRIVER (VANOS, EVAP, KFK, Relays)        HIGH-SIDE + LOW-SIDE (HDEV5 Direct Injector)
   +12 V (KL87 Main Relay)                           +65 V Boost Rail (or +12 V)
      |                                                 |
    [Solenoid Coil]  <-- Flyback diode across coil    [High-Side MOSFET] <-- MSC0 Bank Enable
      |                                                 |
      +--- MEVD17.2.9 Pin                             [HDEV5 Injector]
      |                                                 |
    [N-Ch MOSFET] <--- TC1797 GPTA PWM                [Low-Side MOSFET]  <-- Cyl 1..4 GPTA Gate
      |                                                 |
     GND                                             [Shunt R] -> Current Sense -> GND
```

- **Why Low-Side Drivers Dominate:** N-channel MOSFETs have lower on-resistance ($R_{DS(\text{on})}$), dissipate less heat inside the sealed aluminum DME housing, and switch directly from a 5 V logic gate without a charge pump.
- **Why HDEV5 Direct Injectors Use *Both* High-Side and Low-Side Switches:** Safety and energy recovery. A single shorted wire to chassis ground cannot hold a 200-bar fuel injector stuck open (which would hydro-lock and destroy the engine in one stroke) because the high-side bank switch (`MSC0`) remains open until the exact injection window.
- **Pulse-Width Modulation (PWM):** Actuators like VANOS oil valves, EVAP purge, and the map-controlled thermostat (`KFK`) are switched rapidly ON/OFF at a fixed carrier frequency (e.g., 100 Hz–1 kHz). Varying the **duty cycle** ($0\%$–$100\%$) controls average coil current smoothly while keeping the MOSFET either fully OFF ($I=0 \implies P=0$) or fully ON ($V_{DS} \approx 0 \implies P \approx 0$), minimizing heat.

### 3. Inductive Flyback: Taming—and Exploiting—$V = L \frac{dI}{dt}$
Every solenoid and ignition coil is an **inductor** storing magnetic energy $E = \frac{1}{2} L I^2$. When a MOSFET abruptly turns OFF, current tries to drop to zero instantaneously, making $\frac{dI}{dt}$ huge and negative. Faraday's Law ($V = L \frac{dI}{dt}$) forces the coil's voltage to spike violently in reverse to keep current flowing:
- **Ordinary solenoids (VANOS, EVAP, relays):** An internal flyback diode or active Zener clamp (~45 V) safely absorbs the spike so the MOSFET survives millions of cycles.
- **HDEV5 Direct Injectors:** The driver allows the flyback spike to reach **~65 V** and routes it back into the **65 V boost capacitor bank**. That high reverse voltage collapses the magnetic field rapidly (snapping the needle shut in microseconds) *and* recycles the energy for the next cylinder's opening peak!
- **Ignition Coils:** Here, inductive flyback *is* the whole point. During **dwell** (2–4 ms), the IGBT pulls the coil primary to ground, ramping current to 8–12 A. At the exact spark angle, the IGBT snaps OFF; the primary spikes to **350–400 V**, and the 1:100 secondary winding steps that up to **30,000–40,000 V**, jumping the spark plug gap under 15+ bar of compressed air-fuel charge.

### 4. Hall-Effect vs. Variable Reluctance (VR) Crank & Cam Sensors
- **VR (Inductive) Sensors (Legacy):** Passive permanent magnet + wire coil. Produces an AC sine wave whose voltage scales with RPM (tiny ~0.3 V during cold cranking, huge 50+ V at redline). Cannot detect 0 RPM or rotation direction.
- **Hall-Effect Sensors (BMW N20B20O0 Crank & Dual Cam):** Active 3-wire semiconductor sensors (`+5 V`, `GND`, `Signal`) with an internal Schmitt trigger and open-collector output pulled up inside the DME. They output a crisp **0 V / 5 V digital square wave all the way down to 0 RPM**. On the N20, the crank Hall sensor even encodes pulse-width direction bits, allowing **Auto Start-Stop (`MSA`)** to track exact crankshaft resting angle and detect engine kick-back at shutdown.

### 5. Surviving the 12 V Automotive Electrical Battlefield (ISO 7637-2)
Never assume "car battery = steady 12.0 V":
- **Cold-Crank Sag:** Drops to **6.0 V** (sometimes 5.5 V in sub-zero winters) while the starter draws 200+ A. The DME's boost-buck regulators must keep the TC1797 alive and extend ignition dwell / injector dead-time automatically!
- **Normal Alternator Charging:** **13.8 V – 14.8 V** (actively commanded by the DME over the 1200-baud BSD bus based on IBS battery temperature and state-of-charge).
- **Alternator Load Dump:** If a corroded battery clamp pops off while charging, the bus can surge to **+40 V – +60 V** for up to 400 ms.
- **Reverse Polarity:** Someone connects jumper cables backward (**-14 V**).

Inside the MEVD17.2.9, heavy TVS clamp diodes, reverse-polarity FETs, and the Bosch **CY320** system-basis PMIC filter this hostile input into tightly supervised **`+5.0 V`** (sensor & ADC rail), **`+3.3 V`** (I/O & Flash), and **`+1.3 V`** (TC1797 CPU core) rails.

---

## 1.6 Physical Hardware Architecture of the Bosch MEVD17.2.9 (211-Pin DME)

Let's decode the Bosch model name **MEVD17.2.9**:
- **M** — *Motronic* (unified fuel injection + ignition management)
- **E** — *Elektronische Drosselklappe* (drive-by-wire electronic throttle)
- **V** — *Valvetronic* (integrated 3-phase BLDC eccentric-shaft intake valve lift control)
- **D** — *Direkteinspritzung* (high-pressure gasoline direct injection, up to 200 bar)
- **17.2.9** — TriCore TC1797 generation 17, BMW N20/N26 hardware revision 2.9

### Inside the Die-Cast Aluminum Housing: Major Silicon Blocks

```
                     +-------------------------------------------+
   +12 V (KL30/KL15) |  Bosch CY320 / R2S2 PMIC & Safety ASIC    | <-- SPI (SSC0 @ 0xF010_0100)
   ----------------->|  • +5V/+3.3V/+1.3V rails                  |<--------+
                     |  • 4-bit Q&A Watchdog -> ABE cutoff line  |         |
                     |  • Power-stage OL/SCG/SCB fault readback  |         |
                     +-------------------------------------------+         |
                                                                           |
   +-----------------------------------------------------------------------+-----+
   |               Infineon TriCore TC1797 (180 MHz, BGA-416)                    |
   |  4 MB PFLASH | 64 KB DFLASH | 128 KB DSPR | 64 KB PSPR | PCP2 Coprocessor   |
   |  GPTA0/1/LTCA2 | ADC0..2 | FADC (Knock) | MultiCAN | ERAY | SSC0/1 | MSC0   |
   +------+---------------+-----------------+----------------+-------------------+
          |               |                 |                |
          v               v                 v                v
   +-------------+ +--------------+ +---------------+ +-------------------+
   | Bosch CJ125 | | 65 V Boost & | | 4x Smart IGBT | | H-Bridges, BLDC & |
   | (SPI SSC1)  | | MSC0 HDEV5   | | Coil Drivers  | | Transceivers      |
   | LSU 4.9 O2  | | 4x DI + HPFP | | (400 V clamp) | | VVT/DK/EWG/CAN/FR |
   +-------------+ +--------------+ +---------------+ +-------------------+
```

1. **Main MCU — Infineon TriCore TC1797 (180 MHz, BGA-416):** Executes every module in `src/`. Houses 4 MB PFLASH, 64 KB DFLASH, 128 KB DSPR, 64 KB PSPR, `PCP2` coprocessor, `GPTA0`/`GPTA1`/`LTCA2`, `ADC0..2`, `FADC`, `MultiCAN`, `ERAY` FlexRay, `SSC0`/`SSC1`, `MSC0`, and `ASC0`.
2. **System-Basis & Safety PMIC — Bosch CY320 / R2S2 (`SSC0` @ `0xF010_0100`, `src/cy320.rs`):** Generates regulated rails, challenges the TC1797 with a 4-bit Question-and-Answer watchdog every cycle (7 consecutive errors drop `ABE = 0` and kill fuel/spark), and reports Open-Load (`OL`), Short-to-Ground (`SCG`), and Short-to-Battery (`SCB`) diagnostics on coils and injectors.
3. **Wideband Lambda ASIC — Bosch CJ125 (`SSC1`, `src/asic.rs`):** Drives the Bosch LSU 4.9 upstream oxygen sensor's Nernst cell and pump current, plus ceramic heater PWM (`src/mechatronics.rs`).
4. **65 V Direct Injection Power Stage (`MSC0`, `src/actuators.rs`):** Boosts 12 V to ~65 V in a capacitor bank and drives the 4 **HDEV5** injectors (fast peak-and-hold) plus the **HPFP MSV** metering valve.
5. **Ignition Power Stage (4× Smart IGBTs):** Clamps 350–400 V primary flyback for Cylinders 1–4 pencil coils with per-cylinder current limiting and fault feedback.
6. **Mechatronics Drivers & Network Transceivers:**
   - **3-Phase BLDC Stage:** Drives the Valvetronic III eccentric-shaft motor (`0.30..9.90 mm` lift).
   - **Dual Full H-Bridges:** Drive the Electronic Throttle (`DK`) and Electronic Wastegate (`EWG`) DC motors bidirectionally.
   - **Low-Side PWM Array:** Intake/Exhaust VANOS solenoids, EVAP purge, `KFK` thermostat heater, oil pressure valve (`OPV`), radiator fan.
   - **Vehicle Bus PHYs:** 500 kbps `PT-CAN` (`MultiCAN`), 10 Mbps `FlexRay` (`ERAY`), and 1200-baud single-wire `BSD` (`ASC0`).

### The 211-Pin External Harness (6 Modular Connectors)
Externally, the MEVD17.2.9 splits its 211 pins across **6 keyed plugs** (`A46*1B` through `A46*6B`) to keep noisy 65 V injector / 40 A BLDC currents isolated from millivolt knock and O2 sensor signals:

| Connector | Pins | Primary Signals on BMW F30 N20B20O0 |
| :--- | :---: | :--- |
| **Plug 1 (Chassis / Vehicle)** | 58 | `KL30`/`KL15`/`KL87` power & grounds, `PT-CAN`, `FlexRay`, dual pedal sensors (`PWG1/2`), brake/clutch switches, starter `KL50` relay, radiator fan PWM |
| **Plug 2 (Engine Sensors)** | 53 | 60-2 Crank Hall, Intake & Exhaust Cam Hall, `MAP` & pre-throttle `T-MAP`, `MAF` (HFM), `ECT`, `IAT`, oil pressure/temp, 200-bar rail pressure (`PRIST`), dual knock sensors |
| **Plug 3 (Ignition & Aux)** | 44 | 4× Ignition coil primary drives, Intake/Exhaust VANOS solenoids, EVAP purge, `KFK` thermostat heater, `OPV`, `BSD` bus (EWP, alternator, IBS) |
| **Plug 4 (Direct Injection)** | 24 | High-current 65 V high-side/low-side pairs for 4× HDEV5 injectors + HPFP `MSV` metering solenoid |
| **Plug 5 (Lambda, DK, EWG)** | 20 | LSU 4.9 upstream wideband O2 (6-wire), downstream narrowband O2, `DK` throttle motor + dual TPS, `EWG` wastegate motor + Hall sensor |
| **Plug 6 (Valvetronic III)** | 12 | Heavy-gauge 3-phase BLDC motor windings (`U/V/W`) + eccentric-shaft Hall position sensors |

---

## 1.7 Blueprint of the `n20_dme` Firmware (`src/lib.rs`)

Before we dive into the TriCore TC1797 CPU internals in Chapter 2, hold this 6-entrypoint map of `src/lib.rs` in your head. Every single feature of the entire 25-module firmware enters through one of these exact Bosch MEVD17.2.9 flash addresses:

| Flash Address | Rust Entrypoint (`src/lib.rs`) | Trigger / Caller |
| :--- | :--- | :--- |
| `0x800F7F3E` | `rust_dme_cstart()` | Power-on reset (`KL15`/`KL30` wake): calls `rust_hw_init()`, `sensors::adc_hw_init()`, `dsm::dsm_init()`, `adaptations::rust_nvm_load()`, and `control::control_init()`. |
| `0x800F0000` | `rust_dme_cyclic_step()` | Periodic cyclic scheduler: acquires sensors, runs closed-loop engine/mechatronics/safety control, services `SCU_WDT` and `CY320` SPI watchdog. |
| `0x800EF328` | `rust_dme_uds22_handler(cfg_ptr, msg_ptr)` | Incoming UDS `0x22` (*ReadDataByIdentifier*) diagnostic frame over PT-CAN. |
| `0x800EFF02` | `rust_dme_uds19_handler(cfg_ptr, msg_ptr)` | Incoming UDS `0x19 02 <mask>` (*ReadDTCInformation*) diagnostic frame over PT-CAN. |
| `0x80085E0E` | `rust_dme_dsm_report_check(dfc_id, status, fault_active, debounce)` | Bosch DSM monitor entry updating `DSPR_DFC_STATUS` and 20-slot DFES fault memory. |
| *(Called by `cstart`)* | `rust_hw_init()` | Deterministic silicon bring-up: SCU/WDT/STM → Ports `P0..P16` → MultiCAN → FlexRay → `SSC0`/`SSC1`/`MSC0` ASICs → `GPTA0/1` → Crank → Chassis → EWS4 → Mechatronics → `FADC` Knock → `PCP2` → `CY320` → OBD Safety → Plausibility → UDS → Adaptations → Thermal → Variants. |

Notice how transparent the control flow is: no hidden dependency injection, no background threads, no dynamic dispatch. Every line of code is traceable from reset to pin toggle.

---

## 1.8 Worked End-to-End Trace: One 2 ms Tick When You Press the Gas Pedal

To see how software, fixed-point math, electronics, and engine physics snap together, trace what happens inside `n20_dme` during a single 2 ms tick when the driver floors the accelerator pedal on an F30 328i cruising at 2,500 RPM:

1. **Physical Voltage to ADC Counts (`sensors::acquire_sensors()`):**
   The dual Hall-effect pedal sensors (`PWG1` and `PWG2` on Plug 1) output complementary voltages—say `PWG1 = 3.80 V` and `PWG2 = 1.90 V` (exact 2:1 ratio for ISO 26262 safety). `ADC0` converts them to 12-bit counts (`0..4095`) and `src/plausibility.rs` verifies `|V_PWG1 - 2 * V_PWG2| < threshold`. If valid, `RAM_WPED_W` (`0xC000_1160`) updates to `100%` (`65535`).
2. **Drive-Mode Shaping & Torque Cap (`src/variants.rs`):**
   `VariantState` shapes the pedal curve (Eco-Pro `75%`, Comfort `100%`, Sport `125%` clamped to `100%`) and arbitrates the effective torque ceiling (`effective_tq_cap_nm`) between the N20B20O0's `350 Nm` base limit, ZF 8HP transmission shift requests (`EGS`), and xDrive transfer-case limits (`VTG`).
3. **3D Map Interpolation & Transients (`src/calmaps.rs`, `src/thermal_transient.rs`):**
   Pure-integer bilinear interpolation looks up target boost (`220 kPa`), Valvetronic lift (`9.90 mm`), intake/exhaust VANOS phase, base fuel mass, and spark advance from `(RPM = 2500, Load)`. Because `d(Pedal)/dt` is sharply positive, `ThermalTransientState` applies `tip_in_enrich_x1000` (wall-wetting compensation) so the mixture doesn't momentarily go lean.
4. **Actuator Commands & Safety Clamps (`src/mechatronics.rs`, `src/actuators.rs`, `src/pcp2.rs`):**
   - `EWG` H-bridge closes the wastegate to spool the TwinScroll turbo (monitored against the `>240 kPa` overboost failsafe).
   - `VVT III` BLDC motor opens intake valve lift toward `9.90 mm`.
   - `PCP2` mailboxes receive the updated HDEV5 DI pulse width (clamped `<= 8000 µs`), IGBT coil dwell (`<= 4500 µs`, battery-voltage compensated), and HPFP MSV duty (`<= 90%`).
   - On the very next 60-2 crank tooth (240 µs later at 2,500 RPM), `GPTA0/1` fires the physical MOSFET/IGBT gates with 11-nanosecond silicon precision!
5. **Dual Watchdog Heartbeat (`src/scu.rs`, `src/cy320.rs`):**
   Finally, `rust_dme_cyclic_step()` reloads `SCU_WDT_CON0` (`scu::wdt_service()`) and answers the Bosch `CY320` 4-bit SPI Q&A challenge over `SSC0`, proving to the external safety PMIC that the CPU is healthy and keeping `ABE = 1`.

---

## 1.9 Five Classic Pitfalls for Java / C++ Engineers Entering Bare-Metal ECUs

Keep this checklist taped next to your monitor as you read Chapters 2–9:

| Pitfall | What Goes Wrong in Java/C++ Mental Model | Bare-Metal DME Fix in `n20_dme` |
| :--- | :--- | :--- |
| **1. Unsigned Underflow** | Subtracting two `u16` values (`target - actual`) when `actual > target` wraps to `65535`—commanding 100% boost or max fuel! | Always cast to `i32` before subtracting, then `clamp_i32(v, lo, hi)`. |
| **2. Missing `volatile`** | Reading a status register in a `while` loop gets hoisted out by `-O2`, hanging the ECU forever. | Exclusively use `rd8`/`wr8`/`rd16`/`wr16`/`rd32`/`wr32` (`src/regs.rs`). |
| **3. Read-Modify-Write Race on GPIO** | `P0_OUT |= (1 << 3)` in main loop gets interrupted by an ISR modifying `P0.5`, silently losing the ISR's bit flip. | Always use atomic `Px_OMR` (`+0x04`) Set/Reset bits (Chapter 2.6). |
| **4. Ignoring Battery Voltage (`RAM_UBT`)** | Assuming a coil always charges in `2.5 ms` causes misfires during 8 V cold cranking and melted coils at 15 V. | Scale ignition dwell and HDEV5 injector dead-time inversely with `RAM_UBT`. |
| **5. Unclamped Sensor Math** | A shorted 0 V rail-pressure sensor causes `divide-by-zero` or infinite injector pulse width. | Check electrical bounds (`src/plausibility.rs`), guard divisors, and enforce hard physical clamps in `src/pcp2.rs` & `src/actuators.rs`. |

In **Chapter 2**, we open the Infineon TriCore TC1797 silicon itself—mastering its dual-pipeline `A0..A15`/`D0..D15` register file, its hardware Context Save Areas (`SAFE_CSA_BASE = 0xD001_D000`), its complete 4 MB PFLASH / 128 KB DSPR / 64 KB DFLASH memory map, its `ENDINIT` watchdog password sequence, its 100-write Port `P0..P16` table, and our `no_std` Rust → LLVM IR → `tricore-elf-gcc` build pipeline.
