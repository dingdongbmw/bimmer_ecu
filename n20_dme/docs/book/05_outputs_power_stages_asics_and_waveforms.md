# Chapter 5: Outputs, Power Stages, Companion ASICs, and Waveforms

In Chapters 3 and 4 we turned physical engine phenomena—crankshaft teeth, manifold pressure, knock acoustics, and exhaust oxygen—into clean fixed-point integers inside the Infineon TriCore TC1797's Data Scratchpad RAM (DSPR). Now we cross the boundary in the opposite direction: turning 32-bit integers into 65-volt direct-injection pulses, 15-ampere ignition-coil ramps, 35-ampere three-phase brushless motor currents, and hardware-enforced safety cutoffs.

If you come from Java or C++ server software, this is the point where a bug stops throwing an exception and starts melting copper windings or bending connecting rods. A single stuck-high GPIO bit on an ignition coil turns a 12-volt primary winding into a 200-watt soldering iron in less than 15 milliseconds. A stuck-open direct injector floods a combustion chamber with 200-bar gasoline and hydrolocks the piston on the next compression stroke. Because the TC1797 microcontroller itself only outputs 3.3 V / 5 V logic at a few milliamperes, Bosch surrounds it on the MEVD17.2.9 PCB with dedicated high-power smart driver ASICs, high-voltage boost converters, H-bridges, and an independent SPI-watched safety supervisor (**CY320 / R2S2**).

This chapter is a complete hardware-and-software reference for every actuator output on the BMW N20B20O0 MEVD17.2.9, grounded directly in `src/actuators.rs`, `src/mechatronics.rs`, `src/asic.rs`, and `src/cy320.rs`.

---

## 5.1 PCB Power Architecture and the TC1797-to-Actuator Pipeline

A software engineer writing a DME from scratch must first shed the mental model of POSIX threads and `std::this_thread::sleep_for()`. At 7,000 RPM, a 4-cylinder engine fires a spark plug every **4.28 milliseconds** (`60 / (7000 * 2)`), and **1 degree of crankshaft rotation lasts just 23.8 microseconds**. If a software timer slips by even 100 µs because of a CAN interrupt, ignition timing shifts by more than 4 degrees—enough to push a turbocharged engine straight into destructive detonation.

To achieve sub-microsecond determinism with fail-safe power handling, the MEVD17.2.9 implements a **three-tier electrical hierarchy** between TriCore instructions and physical actuators:

1. **Tier 1 — Deterministic Silicon Timers (`GPTA0`, `GPTA1`, `LTCA2`, `MSC0`, `SSC0/1`, `ASC0`):** The TriCore CPU never bit-bangs injectors or ignition coils in a `while` loop. Instead, firmware writes target tick counts into hardware compare registers (e.g., `GPTA0_LTCXR00` at `0xF000_1A04` or `GPTA1_GTCXR00` at `0xF000_2104`) and streams control words over dedicated serial buses (`MSC0` at 30 MHz, `SSC0`/`SSC1` SPI, `ASC0` 1200-baud single-wire BSD). Hardware flip-flops toggle the output pins with nanosecond precision regardless of CPU interrupt load.
2. **Tier 2 — Companion Power-Stage & Safety ASICs:**
   - **HDEV5 Direct-Injection Power Stage** (controlled via `MSC0` @ `0xF000_0800` + `GPTA0` timing triggers): Contains the 65 V DC-DC boost converter, high-side bank switches, low-side current-regulated MOSFETs, and energy-recovery flyback diodes.
   - **Bosch CY320 / R2S2 System Basis & Safety ASIC** (controlled via `SSC0` @ `0xF010_0100`): Supplies regulated 5 V / 3.3 V / 1.5 V rails, drives the hardware **ABE (Actuator Bank Enable)** cutoff line, runs an independent 4-byte Question-and-Answer (Q&A) SPI watchdog, and aggregates Open-Load (OL), Short-to-Ground (SCG), Short-to-Battery (SCB), and Over-Temperature (OT) fault bits from power stages.
   - **Bosch CJ125 Wideband Lambda ASIC** (controlled via `SSC1` @ `0xF010_0200`): Drives the LSU 4.9 Nernst/pump cell and coordinates with the ceramic heater PWM driver.
   - **Dedicated Smart H-Bridges & 3-Phase MOSFET Bridges:** Drive the Electronic Throttle (`DK`), Electronic Wastegate (`EWG`), High-Pressure Fuel Pump Quantity Control Valve (`HPFP MSV`), Dual `VANOS` solenoids, and the 3-phase `Valvetronic III` BLDC motor.
3. **Tier 3 — Hard Safety Interlocks:** Every actuator path has *both* a firmware interlock (`rust_dyno_actuators_step` and `rust_mechatronics_step`) and a hardware cutoff path (`MSC0_CMD_SAFE_DISABLE = 0xD800_0000` and CY320 `ABE = 0`). If the TC1797 crashes, enters an infinite loop, or suffers a clock failure, the CY320 drops `ABE` within milliseconds, physically removing gate drive from injectors, coils, and throttle H-bridges.

### GPTA0 / GPTA1 Silicon Timer Initialization (`src/actuators.rs`)

Before any output can fire, `gpta_silicon_init()` configures the exact TC1797 timer dividers and phase discriminators captured from stock MEVD17.2.9 silicon (Phase 1A):

| Peripheral Register | Address | Init Value | Purpose |
|---|---|---|---|
| `GPTA0_FDR` | `0xF000_180C` | `0x0000_80E4` | Fractional Divider Register (normal divider mode, system clock prescale for microsecond injection/spark resolution) |
| `GPTA0_PDLCTR` | `0xF000_1870` | `0x0028_0000` | Phase Discriminator / Digital Filter control for crank/cam input capture |
| `GPTA0_CKBCTR` | `0xF000_18B8` | `0x0000_0000` | Clock Bus Control (routes base timer clocks to LTC/GTC cells) |
| `GPTA1_FPCCTR2` | `0xF000_2048` | `0x0000_07D0` | Filter & Prescaler Cell 2 (`0x07D0` = 2000 ticks) |
| `GPTA1_FPCCTR4` | `0xF000_2050` | `0x0010_00C8` | Filter & Prescaler Cell 4 (`0x00C8` = 200 ticks, mode bits `0x10`) |
| `GPTA1_PDLCTR` | `0xF000_2070` | `0x0008_0014` | GPTA1 Phase Discriminator control |
| `GPTA0_LTCXR00..03` | `0xF000_1A04` (stride 8) | `inj_pw_us * 90` | 4-cylinder HDEV5 DI injector pulse-width compare registers (90 MHz tick scaling) |
| `GPTA1_GTCXR00..03` | `0xF000_2104` (stride 8) | `dwell_us * 90` | 4-cylinder IGBT ignition coil dwell compare registers (90 MHz tick scaling) |
| `GPTA1_LTCXR00` | `0xF000_2204` | `msv_duty` | HPFP MSV quantity control valve PWM duty (`0..900` = `0..90.0%`) |
| `GPTA1_LTCXR01` | `0xF000_220C` | `dk_pwm` | Electronic throttle (`DK`) H-bridge PWM duty (`0..1000` = `0..100.0%`) |

Notice two critical details for C++/Rust hardware engineers:
- **Stride-8 Register Addressing:** In the TC1797 GPTA, each Local Timer Cell (`LTC`) and Global Timer Cell (`GTC`) occupies two 32-bit registers: `CTR` (control) at `+0x00` and `XR` (compare/capture value) at `+0x04`. Therefore, cylinder `cyl_idx` (`0..=3`) lives at `BASE + cyl_idx * 8`, e.g., Cyl 1 ignition = `0xF000_2104`, Cyl 2 = `0xF000_210C`, Cyl 3 = `0xF000_2114`, Cyl 4 = `0xF000_211C`.
- **90 MHz Tick Scaling:** With `f_SYS = 180 MHz` divided by 2, the timer base clock runs at **90 MHz**, so 1 microsecond equals exactly `90` ticks (`11.11 ns` per tick). Writing `dwell_us * 90` or `inj_pw_us * 90` gives sub-microsecond edge placement without floating-point division.

---

## 5.2 Bosch HDEV5 Direct Injectors (65 V Peak-and-Hold & MSC0)

Port-fuel-injected (PFI) engines spray gasoline at 3–4 bar into the intake port, so a simple 12 V low-side MOSFET switch can open an injector in ~1.2 ms. The BMW N20B20O0 uses **Bosch HDEV5 solenoid direct injectors** spraying directly into the combustion chamber at **50 to 200 bar (5.0–20.0 MPa)**. Fighting 200 bar of fuel pressure and cylinder compression pressure requires huge electromagnetic force in under 300 microseconds—physically impossible with 12 V across an inductive solenoid coil ($di/dt = V/L$).

![HDEV5 DI Injector](../images/03_hdev5_di_injector_peak_and_hold.svg)

### The Four-Phase Peak-and-Hold Waveform

To slam the pintle open in ~200 µs without overheating the ~1.2 Ω solenoid coil, the MEVD17.2.9 PCB contains an onboard **65 V DC-DC boost converter** (storing energy in bulk electrolytic capacitors) and drives each HDEV5 injector through a four-phase current profile:

1. **Boost / Peak Phase (~65 V, 0 → 12 A in ~200–350 µs):** Both the 65 V high-side boost switch and the cylinder's low-side MOSFET close. Because $V = 65\text{ V}$ is more than $5\times$ battery voltage, current shoots linearly up at $di/dt = 65\text{ V} / 1.5\text{ mH} \approx 43\text{ A/ms}$, reaching the **12 A peak** threshold in ~280 µs. That high ampere-turn pulse overcomes 200-bar hydraulic seat force and snaps the needle off its seat.
2. **Peak-to-Hold Decay / Fast Flyback (-45 V):** Once the low-side current-sense shunt hits 12 A, the 65 V boost switch opens. The solenoid's stored magnetic energy ($\frac{1}{2} L I^2 \approx \frac{1}{2}(1.5\text{ mH})(12\text{ A})^2 \approx 108\text{ mJ}$) is routed through a recovery diode back into the 65 V boost capacitor, imposing **-45 V** across the coil and collapsing current rapidly down to the hold band without wasting it as PCB heat.
3. **Hold Phase (12 V PWM chopping at ~4.5 A):** Once the needle is physically open, the magnetic air gap is small, so **4.5 A** easily holds the pintle open against the return spring. The ASIC chops battery voltage (`+12 V`) at ~20–30 kHz between upper/lower hysteresis thresholds centered on 4.5 A for the remainder of `inj_pw_us`.
4. **Fast Closing Flyback (-45 V to 0 A):** At the exact falling edge of `inj_pw_us`, both high-side and low-side switches open. Inductive kickback is clamped at **-45 V** (regenerating energy back into the 65 V boost rail), extinguishing coil current in <150 µs so the pintle snaps shut cleanly with zero post-injection fuel dribble.

### Microsecond Channel (`MSC0`) Configuration & Bank Enable (`src/asic.rs`)

Instead of routing dozens of parallel control wires between the TC1797 and the HDEV5 power-stage ASIC, Infineon provides the **Microsecond Channel (`MSC0`)** at `0xF000_0800`—a 30 MHz differential synchronous serial link built specifically for automotive smart power stages.

In `src/asic.rs`, `msc0_hdev5_init()` unlocks `ENDINIT` to configure clock and divider registers, maps GPTA0 timer outputs onto the downstream shift frame, and transmits the initial bank-enable command:

| Register | Address | Value | Meaning |
|---|---|---|---|
| `MSC0_CLC` | `0xF000_0800` | `0x0000_0000` | Enable `MSC0` module clock (`ENDINIT`-protected) |
| `MSC0_FDR` | `0xF000_080C` | `0x0000_43FD` | Fractional divider for 30 MHz serial shift clock (`ENDINIT`-protected) |
| `MSC0_USR` | `0xF000_0810` | `0x0000_000A` | Upstream status/baud config (power-stage diagnostic return channel) |
| `MSC0_DSC` | `0xF000_0814` | `0x0210_5001` | Downstream control: command frame format, passive-high chip select |
| `MSC0_DSS` | `0xF000_0818` | `0x0000_0000` | Downstream status (`bit 16` = `DFA`, Downstream Frame Active) |
| `MSC0_DD` | `0xF000_081C` | `cmd` | Downstream Data register—writing here launches the 32-bit serial frame |
| `MSC0_DSDSL` | `0xF000_0824` | `0x0000_0000` | Downstream Data Source Low (CPU data vs. ALTIN timer lines) |
| `MSC0_DSDSH` | `0xF000_0828` | `0x082A_A22A` | Downstream Data Source High (maps GPTA0 timer outputs onto MSC0 bits) |
| `MSC0_ICR` | `0xF000_0840` | `0x0000_0007` | Interrupt Control Register |
| `MSC0_OCR` | `0xF000_084C` | `0x0000_0804` → `0x0000_0904` | Output Control Register (enables FCLP/FCLN differential clock & SOP/SON outputs) |

Notice how `msc0_hdev5_send(cmd)` avoids an infinite spin-lock (a classic bare-metal pitfall if a peripheral clock is gated or hardware is absent on a bench simulator):

```rust
pub fn msc0_hdev5_send(cmd: u32) {
    let mut tries: u32 = 0;
    while tries < 32 {
        if (rd32(ADDR_MSC0_DSS) & MSC_DSS_DFA_MASK) == 0 {
            break;
        }
        tries += 1;
    }
    wr32(ADDR_MSC0_DD, cmd);
}
```

Two command words govern HDEV5 safety in `src/actuators.rs`:
- **Safe Disable:** `MSC0_CMD_SAFE_DISABLE = 0xD800_0000` — immediately opens all high-side bank switches on any hard safety cutoff.
- **Per-Cylinder Bank Enable:** `MSC0_CMD_HDEV5_ENABLE_BASE | (1u32 << (active_cyl + 7))` where `MSC0_CMD_HDEV5_ENABLE_BASE = 0xD820_0000` and `active_cyl` is `1..=4`:
  - Cyl 1 (`active_cyl = 1`): `0xD820_0100` (bit 8)
  - Cyl 2 (`active_cyl = 2`): `0xD820_0200` (bit 9)
  - Cyl 3 (`active_cyl = 3`): `0xD820_0400` (bit 10)
  - Cyl 4 (`active_cyl = 4`): `0xD820_0800` (bit 11)

### Pulse-Width Calculation, Ballistic Limits, and Timing Budget (`src/actuators.rs`)

On every control step, `rust_dyno_actuators_step()` computes the injector pulse width from Bosch RAM `RAM_MKHS_MAIN1` (`0xD000_2D90`, main injection fuel mass) or falls back to throttle demand (`throttle_x100` from `RustActuatorOut` @ `0xD001_C800`):

```rust
let inj_raw = if mkhs_raw > 0 {
    800 + mkhs_raw * 2
} else {
    1200 + (thr_u32 * 6) / 10
};
let inj_pw_us = clamp_u32(inj_raw, MIN_INJ_PW_US, MAX_INJ_PW_US); // 300..8000 us
```

Why the **`300 µs` floor** and **`8000 µs` ceiling**?
- **Below 300 µs (Ballistic Region):** The boost phase itself takes ~200–280 µs. Commanding a 150 µs pulse starts closing the needle before it ever reaches full mechanical lift, making delivered fuel mass violently non-linear with pulse width and causing cylinder-to-cylinder misfires at idle.
- **Above 8000 µs (Stroke-Time & Thermal Ceiling):** At 6,000 RPM, a full 720° four-stroke cycle lasts `20.0 ms`, and the intake stroke (180° CA) lasts just `5.0 ms`. Spraying longer than `8.0 ms` forces fuel well past intake valve closure into late compression (creating soot, piston-crown wetting, and knocking hot spots) while overheating the HDEV5 solenoid coil and draining the 65 V boost capacitor faster than the DC-DC converter can recharge it.

---

## 5.3 Smart Ignition Coils, IGBT Primary Dwell, and Coil Meltdown Protection

The N20B20O0 uses four **coil-on-plug (COP) pencil coils** (firing order `1-3-4-2`), each driven by a dedicated insulated-gate bipolar transistor (IGBT) primary stage. Unlike a fuel injector, an ignition coil does *not* fire when you turn it on—it fires the instant you **turn it off**.

![Ignition Coil & Knock](../images/04_ignition_coil_dwell_and_knock_fadc.svg)

### Physics of Primary Charging (Dwell) and Spark Discharge

When the TC1797 asserts the ignition trigger via `GPTA1_GTCXR00 + cyl_idx * 8`, the IGBT connects the coil's primary winding ($L_p \approx 3.5\text{ mH}$, $R_p \approx 0.6\text{ }\Omega$) to ground. Battery voltage $V_{\text{bat}}$ drives primary current upward according to the classic RL step response:

$$I_p(t) = \frac{V_{\text{bat}}}{R_p}\left(1 - e^{-\frac{R_p}{L_p} t}\right) \approx \frac{V_{\text{bat}}}{L_p}\, t \quad \text{(for } t \ll L_p/R_p \approx 5.8\text{ ms)}$$

Stored magnetic energy is $E = \frac{1}{2} L_p I_p^2$. Under 2.15 bar absolute boost, dense compressed air-fuel mixture acts as a strong dielectric, raising spark-plug breakdown voltage from ~8 kV at idle to **18–25 kV** at WOT. To bridge that gap reliably without spark blowout, the coil needs **60–90 mJ** of stored energy, requiring a primary current of **8–12 A**.

At the exact crank angle `eff_spark_deg_x10` BTDC, the IGBT snaps **OFF**. Because inductor current cannot stop instantaneously, the collapsing magnetic field induces a ~350–400 V primary flyback spike (clamped by the IGBT's integrated Zener collector-gate clamp), stepped up by the ~100:1 secondary turns ratio to **25–40 kV** across the spark plug gap. Once the gap ionizes, secondary voltage drops to a ~1–2 kV sustaining plasma arc for 1.0–1.5 ms while the stored magnetic energy dissipates into the flame kernel.

### Worked Calculation: Why Missing the `4500 µs` Clamp Melts Coils

Consider what happens if a bug holds an IGBT ON at `V_bat = 14.2 V`:
- At `t = 3.0 ms` (nominal dwell): $I_p \approx \frac{14.2}{0.6}(1 - e^{-3.0/5.83}) \approx 9.5\text{ A}$, $E \approx \frac{1}{2}(0.0035)(9.5)^2 \approx 158\text{ mJ}$ (minus core losses → ~85 mJ spark). Instantaneous $I^2 R$ heat is brief and safe.
- At `t = 15.0 ms` (stuck-high bug): the ferrite core saturates, inductance $L_p$ collapses to near zero, and current climbs to the DC Ohm's-law limit $I_p = 14.2\text{ V} / 0.6\text{ }\Omega = \mathbf{23.7\text{ A}}$, dissipating $P = I^2 R_p = \mathbf{336\text{ W}}$ inside a tiny epoxy-potted pencil coil! Within seconds the primary enamel shorts and the IGBT die fails closed.

Therefore, the N20 DME computes voltage-compensated dwell in two layers—both enforcing the **non-negotiable `MAX_COIL_DWELL_US = 4500` µs (4.5 ms) hardware safety clamp**:

1. **Calibration Map Lookup (`MAP_SZOUT_8` in `src/calmaps.rs`):** 8-point 2D linear interpolation against `vbat_mv` (`8000..16000 mV` → `4400..2700 µs`):
   - At `9.5 V` cold cranking: `4100 µs` (extra time compensates slow $di/dt$).
   - At `13.8 V` normal alternator output: `3200 µs`.
   - At `14.8 V` cold-weather charging: `2950 µs`.
   - Hard clamp: `if dwell_raw > MAX_COIL_DWELL_US { MAX_COIL_DWELL_US } else { dwell_raw }`.
   In `src/control.rs`, the fast closed-loop approximation uses `2700 + ((14000 - vbat_mv) * 150) / 1000` clamped to `1800..4500 µs` and writes Bosch RAM `RAM_SZOUT_W` (`0xC000_1B16`, scaling `0.0032 ms/LSB = 3.2 µs/LSB` via `(dwell_us * 10) / 32`).
2. **RPM-Trimmed Actuator Driver (`src/actuators.rs`):** At high RPM, the inter-spark period shrinks, so `rust_dyno_actuators_step()` tapers dwell linearly from `3200 µs` (`<= 1000 RPM`) down to `2400 µs` (`>= 6500 RPM`), clamped to `1500..4500 µs`, before programming `GPTA1_GTCXR00 + cyl_idx * 8 = dwell_us * 90`.

### The 6 Loose-Engine Safety Interlocks & `DynoActuatorState` (`0xD001_C980`)

Before writing a single non-zero pulse width or dwell tick, `rust_dyno_actuators_step(estop_pin, tps1_mv, tps2_mv, ect_c_x10, oil_kpa)` reads live crank sync from `0xD001_C900` (`CrankSyncState`), chassis state from `0xD001_CA00`, and controller demands from `0xD001_C800` (`RustActuatorOut`), then evaluates six safety interlocks:

| Bit | Constant | Trigger Condition | Hard Cutoff? | Action |
|---|---|---|---|---|
| `0` | `SAFETY_ESTOP` | `estop_pin != 0` OR `chassis_state == 4` (`STOPPING`) | **YES** | Zero all 4 coils, 4 injectors, HPFP MSV, DK PWM; send `MSC0_CMD_SAFE_DISABLE` (`0xD800_0000`) |
| `1` | `SAFETY_REDLINE_CUT` | `rpm_x4 > 7200 * 4` (`> 7200 RPM`) | **YES** | Hard fuel + spark + MSV cutoff |
| `2` | `SAFETY_OVERTEMP_CUT` | `ect_c_x10 > 1180` (`> 118.0 °C`) | **YES** | Hard cutoff to prevent cylinder-head warpage / head-gasket failure |
| `3` | `SAFETY_LOW_OIL_CUT` | `rpm_x4 > 1200 * 4 && oil_kpa < 80` (`< 0.8 bar` above 1200 RPM) | **YES** | Hard cutoff to protect rod and main journal bearings |
| `4` | `SAFETY_TPS_MISMATCH` | `tps1_mv + tps2_mv < 4400` OR `> 5600` (nominal sum `5000 mV`) | No (Limp) | Forces `dk_pwm = 70` (7.0% limp-home opening) |
| `5` | `SAFETY_NO_SYNC_CUT` | `sync_state < 1` OR `rpm_x4 < 80 * 4` (`< 80 RPM`) | **YES** | Prevents firing coils/injectors without valid 60-2 crank sync |

Notice the `HARD_CUTOFF_MASK` bitmask (`ESTOP | REDLINE | OVERTEMP | LOW_OIL | NO_SYNC`): when *any* of those five bits is set, the function enters an immediate early-return cutoff path that zeroes all 4 `GPTA1_GTCXR00..03` ignition registers, all 4 `GPTA0_LTCXR00..03` injection registers, `GPTA1_LTCXR00` (HPFP MSV), transmits `MSC0_CMD_SAFE_DISABLE`, and updates telemetry.

All live actuator commands are mirrored into the 52-byte (`13 × u32`) `DynoActuatorState` struct at fixed DSPR address **`0xD001_C980`** (cleanly below `SAFE_CSA_BASE = 0xD001_D000`):

```
0xD001_C980 (+0x00..+0x0C): coil_dwell_us[4]    // <= 4500 us (0 on hard cutoff)
0xD001_C990 (+0x10..+0x1C): inj_pw_us[4]        // 300..8000 us (0 on hard cutoff)
0xD001_C9A0 (+0x20):        hpfp_msv_duty_x1000 // 100..900 (0 on hard cutoff)
0xD001_C9A4 (+0x24):        dk_pwm_x1000        // 0..1000 (70 on TPS mismatch)
0xD001_C9A8 (+0x28):        safety_flags        // bit0..5 interlock mask
0xD001_C9AC (+0x2C):        msc0_last_cmd       // 0xD800_0000 or 0xD820_0X00
0xD001_C9B0 (+0x30):        active_cyl          // 1..4
```

### Annotated Walkthrough: `rust_dyno_actuators_step()` Cutoff vs. Run Path

For Java/C++ engineers used to exception handling, notice how `src/actuators.rs` structures safety as a **flat, deterministic early-return gate** with zero heap allocations and zero dynamic dispatch:

```rust
// 1. Gather live sync, chassis state, and controller targets from fixed DSPR structs
let sync_state    = rd32(ADDR_CRANK_SYNC_STATE + 0x00); // 0xD001_C900
let rpm_x4        = rd32(ADDR_CRANK_SYNC_STATE + 0x10);
let next_fire_cyl = rd32(ADDR_CRANK_SYNC_STATE + 0x14);
let throttle_x100 = rd32_i(ADDR_RUST_ACTUATOR_OUT + 0x00); // 0xD001_C800
let rail_kpa      = rd32_i(ADDR_RUST_ACTUATOR_OUT + 0x18);
let chassis_state = rd32(ADDR_CHASSIS_STATE + 0x00);       // 0xD001_CA00

// 2. Evaluate all 6 safety interlocks into a single 32-bit bitmask
let mut safety_flags: u32 = 0;
if estop_pin != 0 || chassis_state == 4 { safety_flags |= SAFETY_ESTOP; }
if rpm_x4 > 7200 * 4                    { safety_flags |= SAFETY_REDLINE_CUT; }
if ect_c_x10 > 1180                     { safety_flags |= SAFETY_OVERTEMP_CUT; }
if rpm_x4 > 1200 * 4 && oil_kpa < 80    { safety_flags |= SAFETY_LOW_OIL_CUT; }
let tps_sum = tps1_mv.wrapping_add(tps2_mv);
if tps_sum < 4400 || tps_sum > 5600     { safety_flags |= SAFETY_TPS_MISMATCH; }
if sync_state < 1 || rpm_x4 < 80 * 4    { safety_flags |= SAFETY_NO_SYNC_CUT; }

// 3. Hard cutoff gate: zero every GPTA compare register and disable HDEV5 via MSC0
if (safety_flags & HARD_CUTOFF_MASK) != 0 {
    for c in 0..4 {
        wr32(ADDR_GPTA1_GTCXR00 + c * 8, 0); // Kill all 4 IGBT coils
        wr32(ADDR_GPTA0_LTCXR00 + c * 8, 0); // Kill all 4 HDEV5 injectors
    }
    let dk_pwm = if (safety_flags & SAFETY_TPS_MISMATCH) != 0 { 70 } else { 0 };
    wr32(ADDR_GPTA1_LTCXR00, 0);             // Kill HPFP MSV
    wr32(ADDR_GPTA1_LTCXR01, dk_pwm);        // Close or limp-home DK throttle
    asic::msc0_hdev5_send(MSC0_CMD_SAFE_DISABLE); // 0xD800_0000
    // ...mirror zeros + safety_flags to DynoActuatorState (0xD001_C980)...
    return safety_flags;
}

// 4. Normal firing path: write 90 MHz compare ticks for active_cyl & arm MSC0 bank
let cyl_idx = active_cyl - 1;
wr32(ADDR_GPTA1_GTCXR00 + cyl_idx * 8, dwell_us * 90);
wr32(ADDR_GPTA0_LTCXR00 + cyl_idx * 8, inj_pw_us * 90);
wr32(ADDR_GPTA1_LTCXR00, msv_duty);
wr32(ADDR_GPTA1_LTCXR01, dk_pwm);
let msc_cmd = MSC0_CMD_HDEV5_ENABLE_BASE | (1u32 << (active_cyl + 7));
asic::msc0_hdev5_send(msc_cmd);
```

Notice that `tps1_mv.wrapping_add(tps2_mv)` uses wrapping addition so even corrupt ADC inputs cannot trigger a panic in debug builds, and `HARD_CUTOFF_MASK` deliberately excludes `SAFETY_TPS_MISMATCH` so a dual-TPS fault gracefully degrades to 7% limp-home rather than stalling the engine in traffic.

---

## 5.4 Mechatronics: Valvetronic III, Dual VANOS, EWG, DK, HPFP MSV, CJ125, and BSD EWP

Beyond fuel and spark, the N20B20O0's defining efficiency and torque response come from six high-current electromechanical actuators managed by `src/mechatronics.rs` and `src/control.rs`.

![Valvetronic, VANOS & EWG](../images/05_valvetronic_bldc_and_vanos_ewg_pwm.svg)

### 1. Valvetronic III 3-Phase BLDC Motor (±35 A U/V/W, 5-Hall Feedback, 0.30–9.90 mm Lift)

Traditional gasoline engines throttle airflow with a butterfly plate (`DK`), creating deep intake vacuum (~30 kPa abs) at idle and light cruise and wasting ~10% of fuel energy fighting pumping losses. BMW's **Valvetronic III** eliminates intake throttling during normal driving by continuously varying intake valve lift from **0.30 mm** (closed/idle) to **9.90 mm** (full WOT) via an eccentric shaft (`0°..64°`) rotated by a worm gear and a **3-phase brushless DC (BLDC) servomotor**.

- **Power Stage:** Integrated 6-MOSFET three-phase inverter (`U`, `V`, `W` half-bridges) rated for **±35 A peak** burst current so the shaft can slew full travel (0.3 → 9.9 mm) in under 300 ms during a rapid throttle stab.
- **5-Hall Sensor Feedback:** Five integrated Hall-effect elements inside the servomotor housing provide both 6-sector rotor commutation angles (for U/V/W phase switching) and fine eccentric-shaft position tracking (`RAM_EXWNKI_W` @ `0xD000_2BC2`, `0.1°/LSB`; actual lift `RAM_HUBEV_IST` @ `0xC000_1386`, `0.001 mm/LSB`).
- **Stiction Deadband Compensation (`src/control.rs`):** Because the eccentric shaft presses against eight stiff intake valve springs via intermediate levers, small PWM duties cannot overcome static Coulomb friction (`0.218`, or `2180/10000`). Our controller applies a `0.15°` error deadband (preventing buzzing/heating at rest) plus a `22.2%` minimum breakaway feedforward:
  ```rust
  let ecc_err = ecc_target_x100 - s.ecc_act_x100;
  let abs_ecc_err = abs_i32(ecc_err);
  let vvt_duty_x10000 = if abs_ecc_err < 15 {
      0
  } else {
      let mag = clamp_i32(2220 + (abs_ecc_err * 7) / 10, 2220, 4500);
      if ecc_err < 0 { -mag } else { mag }
  };
  ```
- **Mechatronics Lift Schedule (`src/mechatronics.rs`):**
  - `STATE_CRANKING_KL50`: fixed **4.00 mm** (`400`) for brisk cold-start airflow and high intake velocity.
  - `STATE_RUNNING`: `clamp_u32(45 + (load_clamped * 945) / 1000, 30, 990)` (`0.45..9.90 mm`).
  - `STATE_OFF` / `WAKE_KL15` / `STOPPING`: parks at **0.30 mm** (`30`).
  - Writes Bosch RAM `RAM_HUBEV_SOLL` (`0xC000_1388`, `0.001 mm/LSB`) as `(vvt_lift * 10) as u16`.

### 2. Dual VANOS Hydraulic Cam Phasers (300 Hz Solenoids)

Both the intake and exhaust camshafts are mounted on oil-pressure vane phasers controlled by **300 Hz PWM proportional spool valves** (`LTCA2` registers `0xF000_2A00` and `0xF000_2A04`). Why 300 Hz? It is high enough to dither the hydraulic spool valve continuously (eliminating static spool friction) while low enough to minimize MOSFET switching losses.
- **~50% Duty (Neutral Land):** Locks pressurized engine oil in both advance and retard vane chambers, holding cam angle rock-steady.
- **>50% Duty:** Routes gallery oil pressure to the advance chamber and vents the retard chamber, rotating the cam forward.
- **<50% Duty:** Routes oil to the retard chamber (assisted by valve-train drag torque), rotating the cam backward.

In `src/mechatronics.rs`:
- **Intake VANOS Range:** `-70.0°` to `+55.0°` crank angle (`-700..+550` in `0.1°` units), scheduled as `clamp_i32(-100 + (load_i * 45) / 100 + (rpm_i * 2) / 100, -700, 550)`.
- **Exhaust VANOS Range:** `-50.0°` to `+50.0°` crank angle (`-500..+500` in `0.1°` units), scheduled as `clamp_i32((load_i * 25) / 100 - rpm_i / 100, -500, 500)`.
- **Bosch RAM Scaling:** Both `RAM_WNWSE_W` (`0xC000_1816`, intake target) and `RAM_WNWSA_W` (`0xC000_1804`, exhaust target) use **1/128 deg/LSB** (`0.0078125°`), written as `((vanos_deg_x10 * 128) / 10) as i16`. For example, `+25.0°` (`250`) encodes to `(250 * 128) / 10 = 3200` (`0x0C80`).

### 3. Electronic Wastegate (EWG) & Electronic Throttle (DK) — 1 kHz H-Bridges

Unlike older vacuum-diaphragm wastegates, the N20 TwinScroll turbocharger uses a **DC-motor Electronic Wastegate (`EWG`)** driven by a 1 kHz bidirectional H-bridge (`GPTA1` @ `0xF000_2110`). Closing the wastegate flapper forces exhaust gas through the turbine wheel to build boost (`2 mm` stroke = closed/WOT, `18 mm` = wide open/idle, written to `RAM_ELWGPOSRI_W` @ `0xC000_1134` as `18000 - (wg_duty_x10000 * 16000) / 10000`).

In `rust_mechatronics_step()`, EWG carries **two independent hard failsafes**:
1. **Overboost Failsafe (`boost_kpa > 240` kPa abs / ~2.40 bar abs):** Sets `overboost_cut = 1` and immediately forces `ewg_duty = 0` (snaps wastegate wide open to dump exhaust pressure).
2. **Severe Knock / Knock-Sensor Fault Failsafe:** Reads `KnockState.boost_cut_active` (`ADDR_KNOCK_STATE + OFF_BOOST_CUT_ACTIVE`); if non-zero, forces `ewg_duty = 0` to slash cylinder pressure before detonation cracks a piston ring land.
3. **Normal Running:** `clamp_u32((load_clamped * 950) / 1000, 0, 950)` (capped at 95.0% duty so the H-bridge high-side bootstrap capacitors always recharge on every 1 ms PWM cycle).

The **Electronic Throttle (`DK`)** uses an identical 1 kHz H-bridge (`GPTA1_LTCXR01` @ `0xF000_220C`, Bosch RAM `RAM_WDKS_W` @ `0xC000_1376`). During normal Valvetronic operation, DK stays nearly wide open (holding a gentle ~50 mbar vacuum for crankcase ventilation and EVAP purge), tracking `(thr_u32 * 1000) / 9000`. If the dual complementary throttle potentiometers (`TPS1 + TPS2`, which rise and fall inversely so their sum is always `5000 mV`) drift outside `4400..5600 mV`, `SAFETY_TPS_MISMATCH` forces `DK_LIMP_HOME_PWM_X1000 = 70` (7.0% limp-home), matching the mechanical return-spring equilibrium so the engine idles safely around ~1200 RPM.

### 4. High-Pressure Fuel Pump Quantity Control Valve (`HPFP MSV`)

The cam-driven Bosch HDP5 high-pressure fuel pump pressurizes rail fuel from 5 bar (in-tank LPFP) up to **200 bar (20.0 MPa)**. Its **MSV (Mengensteuerventil / Quantity Control Valve)** is a crank-synchronous solenoid driven via `GPTA1_LTCXR00` (`0xF000_2204`). Closing the MSV earlier during the pump plunger's upward stroke traps more fuel in the pumping chamber and raises rail pressure (`RAM_PRSOLL_W` @ `0xC000_14EE`, `0.0005 MPa/LSB`). In `src/actuators.rs`:

```rust
let rail_u32 = if rail_kpa > 0 { rail_kpa as u32 } else { 5000 };
let msv_duty = clamp_u32(250 + (rail_u32 * 30) / 1000, 100, MAX_HPFP_MSV_DUTY_X1000); // 100..900
```

At `5000 kPa` idle, `msv_duty = 400` (40.0%); at `20000 kPa` WOT, `msv_duty = 850` (85.0%). Capping duty at `900` (90.0%) guarantees the solenoid always has a de-energization window to cool and prevents hydraulic over-pressurization against the mechanical 240-bar rail relief valve.

### 5. Bosch CJ125 Wideband Lambda ASIC (`SSC1` @ `0xF010_0200`) & Heater PWM

The Bosch **CJ125** ASIC interfaces with the LSU 4.9 five-wire wideband oxygen sensor over `SSC1` (`0xF010_0200`, configured identically to `SSC0` with `CLC = 0`, `FDR = 0x80E4`, `BR = 9`, `SSOC = 0x0200`, `CON = 0xC01F`, `ESRC = 0x0026`). During boot, `ssc1_cj125_init()` clocks out the exact **14-word stock init sequence**:

```
CJ125_INIT_SEQ[14] = [
    0x7800, 0x9A08, 0xAAF7, 0x8200,   // Identify & configure INIT_REG1/2
    0x9A00, 0xAAFF, 0x8200, 0x7800,   // Clear calibration mode & verify status
    0x5689, 0x5A00, 0x6C00, 0x7E00,   // Read diag/status & enter normal pump-cell control
    0x8200, 0x8200,                   // Confirm operating mode
]
```

Because a hot ceramic zirconia element shatters if hit by condensed exhaust water droplets (thermal shock), `rust_mechatronics_step()` schedules the **CJ125 heater PWM (`0..1000`)** by coolant temperature:
- `STATE_OFF` / `STATE_STOPPING`: `0` (heater off).
- `ect_c_x10 < 400` (`< 40.0 °C`): `200` (20% dew-point condensation bake-off duty).
- `ect_c_x10 >= 400` (`>= 40.0 °C`): `850` (85% closed-loop operating heater duty to hold the zirconia cell at 780 °C).

### 6. BSD 1-Wire Bus: Electric Water Pump (EWP) & Intelligent Alternator (`ASC0`)

BMW's **BSD (Bit-Serial Data)** bus is a **1200-baud, single-wire, half-duplex UART** (`ASC0` @ `0xF000_0A00`) using 0–12 V open-drain signaling (like LIN, but with BMW's proprietary bit-timing and polling schedule). The DME is the sole bus master, polling four smart slaves in round-robin slots:
1. **Electric Water Pump (EWP):** Receives an 8-bit speed setpoint (`0..255`), returns actual pump RPM, motor current, and dry-run/overtemp status.
2. **Intelligent Alternator (Generator):** Receives target charging voltage (`12.8–14.8 V`, raised during overrun braking for EfficientDynamics brake-energy regeneration and dropped to `12.8 V` at WOT to unload the crankshaft), returns field excitation duty and mechanical torque load.
3. **Oil Condition Sensor (QLLT):** Returns oil level, temperature, and dielectric quality.
4. **Intelligent Battery Sensor (IBS):** Returns battery voltage (`RAM_UBATT_W`), current (`RAM_IBATT_W`), and temperature (`RAM_TBATT_W`).

In `mechatronics_init()`, `ASC0_CLC` (`0xF000_0A00`) is enabled with `0x0000_0100` (under `ENDINIT` unlock). Every step, `rust_mechatronics_step()` computes the 8-bit EWP speed command (`0..255`), writes Bosch RAM `RAM_NEWPSOLL` (`0xC000_2205`), and transmits it directly to `ASC0_TBUF` (`0xF000_0A20`):

- **Post-Shutdown After-Run Cooling (`STATE_OFF` / `STOPPING`):** If `ect_c_x10 > 950` (`> 95.0 °C`), commands `140` (~55% flow) even with the engine off, preventing coolant boil-over and oil coking inside the TwinScroll turbocharger center cartridge! Otherwise `0`.
- **Running (`STATE_RUNNING`):**
  - `ect < 80.0 °C`: `51` (20% minimum circulation for fast warm-up).
  - `80.0 °C <= ect < 95.0 °C`: linear ramp `51 + ((ect - 800) * 153) / 150` (`51..204`, 20%–80%).
  - `ect >= 95.0 °C`: `255` (100% full cooling flow).
- **Wake / Cranking (`WAKE_KL15` / `CRANKING_KL50`):** `64` (25% priming/bleed flow).

All 7 mechatronics outputs are stored in `MechatronicsState` at **`0xD001_CA80`** (`28 bytes = 7 × u32`):

| Offset | Field | Units / Range |
|---|---|---|
| `+0x00` | `vvt_lift_mm_x100` | `30..990` (`0.30..9.90 mm`) |
| `+0x04` | `vanos_in_deg_x10` | `-700..+550` (`-70.0..+55.0°`) |
| `+0x08` | `vanos_ex_deg_x10` | `-500..+500` (`-50.0..+50.0°`) |
| `+0x0C` | `ewg_duty_x1000` | `0..950` (`0` on overboost `>240 kPa` or knock boost cut) |
| `+0x10` | `cj125_heater_pwm` | `0..1000` (`0`, `200`, or `850`) |
| `+0x14` | `ewp_bsd_speed` | `0..255` → `RAM_NEWPSOLL` & `ASC0_TBUF` |
| `+0x18` | `overboost_cut` | `0` or `1` |

---

## 5.5 Bosch CY320 / R2S2 Power-Supply & Safety Watchdog ASIC (`SSC0`)

A single microcontroller cannot certify its own sanity—if a cosmic ray flips a bit in the program counter or a stack overflow corrupts the main scheduler, the CPU could freeze while holding the throttle at 100%. Automotive functional safety (ISO 26262 / EGAS Level 3) therefore demands an **independent silicon watchdog** with a physical kill switch. On the MEVD17.2.9, that chip is the **Bosch CY320** (and its sister revision **R2S2**), wired to **`SSC0` (`0xF010_0100`)**.

### `SSC0` Hardware Initialization & 24-Word `cstart` Sequence (`src/asic.rs`)

At boot, `ssc0_cy320_init()` brings up the 16-bit full-duplex SPI master:

| Register | Address | Value | Purpose |
|---|---|---|---|
| `SSC0_CLC` | `0xF010_0100` | `0x0000_0000` | Enable `SSC0` clock (`ENDINIT`-protected) |
| `SSC0_FDR` | `0xF010_010C` | `0x0000_80E4` | Fractional divider (`ENDINIT`-protected) |
| `SSC0_PISEL` | `0xF010_0104` | `0x0000_0000` | Port Input Select (routes MISO/SCLK pins) |
| `SSC0_BR` | `0xF010_0114` | `0x0000_0009` | Baud Rate reload (`9` → ~4–5 MHz SPI clock) |
| `SSC0_SSOC` | `0xF010_0118` | `0x0000_4000` | Slave Select Output Control (asserts CY320 chip select) |
| `SSC0_SSOTC` | `0xF010_011C` | `0x0000_0011` | Slave Select Timing Control (leading/trailing CS delay) |
| `SSC0_CON` | `0xF010_0110` | `0x0000_C01F` | Master mode, 16-bit width, CPOL/CPHA, `EN=1`; `bit 12` = `BSY` |
| `SSC0_TB` | `0xF010_0120` | `u16` | Transmit Buffer — every SPI command/answer is written here |
| `SSC0_RB` | `0xF010_0124` | `u16` | Receive Buffer — returns CY320 status & diagnostic flags |
| `SSC0_TSRC/RSRC/ESRC` | `0xF010_01F4..FC` | `0x4000 / 0x4000 / 0x0025` | TX, RX, and Error Service Request interrupt nodes |

Every 16-bit transfer goes through `ssc_xfer16(base, word)`, which uses the same bounded 32-iteration `BSY` (`SSC_CON_BSY_MASK = 0x1000`) poll before writing `SSCx_TB` and before reading `SSCx_RB`. Immediately after enabling `SSC0`, `ssc0_cy320_init()` clocks out the exact **24-word `CY320_INIT_SEQ`** captured from stock MEVD17.2.9 `cstart`:

```
CY320_INIT_SEQ[24] = [
    0xC000, 0xC200, 0xE400, 0xCE00,   // Status readback & reset latch clear
    0xC800, 0xCA00, 0xF600, 0xE400,   // Regulator & voltage monitor config
    0xFC00, 0xE400, 0xFC00, 0xDC55,   // Watchdog window arm & initial trigger (0xDC55)
    0xD010, 0xD215, 0xF490, 0xE220,   // ABE safety path & fault threshold setup
    0xDEAA, 0xC800, 0xCA00, 0xF600,   // Second trigger (0xDEAA) & confirm rails
    0xE400, 0xFC00, 0xE400, 0xFC00,   // Release ABE & enter normal run mode
]
```

During simple periodic keepalive, `ssc0_cy320_service_watchdog(step_counter)` alternates between `0xDC55` (trigger) and `0xC000` (status read). For full EGAS Level 3 monitoring, `src/cy320.rs` runs the complete 16×4 Q&A protocol.

### The 16×4 SPI Question-and-Answer (Q&A) Seed-Key Watchdog (`src/cy320.rs`)

A naive watchdog only asks "did you kick me every 10 ms?"—which a runaway timer ISR can accidentally satisfy even while the main application loop is deadlocked. The CY320 instead runs a **4-bit Question / 4-byte Answer (Q&A) challenge-response protocol**:

1. The CY320 presents a 4-bit question token `Q` (`0..15`).
2. The TC1797 must look up the exact 4-byte answer tuple **`[A3, A2, A1, A0]`** from `CY320_QA_TABLE[Q]` and transmit all four frames **`0xDC00 | answer_byte`** sequentially to **`SSC0_TB` (`0xF010_0120`)**.

Here is the complete, verified **16×4 Bosch CY320 / R2S2 Q&A Answer Table** from `src/cy320.rs`:

| `Q` | `A3` | `A2` | `A1` | `A0` | `Q` | `A3` | `A2` | `A1` | `A0` |
|---|---|---|---|---|---|---|---|---|---|
| **0** | `0xFF` | `0x0F` | `0xF0` | `0x00` | **8** | `0xD2` | `0x22` | `0xDD` | `0x2D` |
| **1** | `0xB0` | `0x40` | `0xBF` | `0x4F` | **9** | `0x9D` | `0x6D` | `0x92` | `0x62` |
| **2** | `0xE9` | `0x19` | `0xE6` | `0x16` | **10** | `0xC4` | `0x34` | `0xCB` | `0x3B` |
| **3** | `0xA6` | `0x56` | `0xA9` | `0x59` | **11** | `0x8B` | `0x7B` | `0x84` | `0x74` |
| **4** | `0x75` | `0x85` | `0x7A` | `0x8A` | **12** | `0x58` | `0xA8` | `0x57` | `0xA7` |
| **5** | `0x3A` | `0xCA` | `0x35` | `0xC5` | **13** | `0x17` | `0xE7` | `0x18` | `0xE8` |
| **6** | `0x63` | `0x93` | `0x6C` | `0x9C` | **14** | `0x4E` | `0xBE` | `0x41` | `0xB1` |
| **7** | `0x2C` | `0xDC` | `0x23` | `0xD3` | **15** | `0x01` | `0xF1` | `0x0E` | `0xFE` |

Notice the mathematical symmetry built into the Bosch silicon: for every row `Q`, **`A2 = A3 ^ 0xF0`**, **`A1 = A3 ^ 0x0F`**, and **`A0 = A3 ^ 0xFF`**! That lets the CY320 verify all 4 bytes with minimal gate count while still catching stuck-at-0, stuck-at-1, or byte-swapped SPI failures.

### ABE Hardware Safety Cutoff State Machine (`qa_err_counter >= 7`)

Inside `rust_cy320_qa_exchange(question_4bit, force_bad_resp)`:
1. Mask `q = (question_4bit & 0x0F)` and record `qa_last_question = q`.
2. For `k` in `0..4`, load `ans = CY320_QA_TABLE[q][k]`, store into `qa_answers[k]`, invert `ans ^ 0xFF` if `force_bad_resp != 0`, transmit `(0xDC00 | wire_byte)` via `ssc_xfer16(ADDR_SSC0_BASE, frame)` to `SSC0_TB` (`0xF010_0120`), and increment `qa_tx_count`.
3. **Fault Escalation:** On `force_bad_resp != 0`, increment `qa_err_counter` (saturating at `7`). The instant `next_err >= 7`, the CY320 **drops `abe_enabled = 0`** (cutting physical power to all actuator banks) and firmware reports **`DFC_CY320_WDG_ABE = 167`**, which maps to real BMW 24-bit DTC **`0x1F0532`** (*DME internal monitoring / safety watchdog cutoff*).
4. **Recovery:** On a valid exchange (`force_bad_resp == 0`), `qa_err_counter` decrements by `1` toward `0` and `abe_enabled` restores to `1`.

#### Worked SPI Frame & State-Machine Trace

Suppose the CY320 issues `Q = 0` (`0b0000`) on a healthy tick (`force_bad_resp = 0`), followed by 7 corrupted ticks (`force_bad_resp = 1`) and 1 recovery tick:

| Tick | Input `(Q, bad)` | 4× SPI Frames Written to `SSC0_TB` (`0xF010_0120`) | `qa_tx_count` | `qa_err_counter` | `abe_enabled` | Action |
|---|---|---|---|---|---|---|
| 1 | `(0, 0)` | `0xDCFF`, `0xDC0F`, `0xDCF0`, `0xDC00` | `4` | `0` | `1` | Healthy keepalive |
| 2 | `(1, 1)` | `0xDC4F`, `0xDCBF`, `0xDC40`, `0xDCB0` (inverted) | `8` | `1` | `1` | Error #1 (grace window) |
| 3–7 | `(2..6, 1)` | Inverted `[A3..A0]` for `Q = 2..6` | `12..28` | `2..6` | `1` | Escalating error counter |
| 8 | `(7, 1)` | `0xDCD3`, `0xDC23`, `0xDCDC`, `0xDC2C` (inverted) | `32` | **`7`** | **`0`** | **ABE DROPPED! Log DFC `167` (`0x1F0532`)** |
| 9 | `(8, 0)` | `0xDCD2`, `0xDC22`, `0xDCDD`, `0xDC2D` (valid) | `36` | `6` | `1` | Counter heals; ABE re-enabled |

Why allow 6 consecutive errors before dropping `ABE` on the 7th? Automotive engine bays experience violent EMI bursts (starter-motor brush arcs, ignition secondary misfires, alternator load dumps). A single-strike cutoff would stall the car on the highway from one corrupted SPI bit; a 7-strike saturating up/down counter filters transient EMI while still cutting actuator power in under ~70 ms on a genuine CPU hang.

### Annotated Power-Stage Fault Decoding (`rust_cy320_poll_power_stages`)

```rust
// Unpack 4 x 2-bit cylinder fault codes (bits [1:0]=Cyl1, [3:2]=Cyl2, [5:4]=Cyl3, [7:6]=Cyl4)
for cyl in 0..4 {
    let code = (c_mask >> (cyl * 2)) & 0x03; // 0=OK, 1=OL, 2=SCG, 3=SCB
    if code != 0 {
        isolated |= 1u32 << cyl;             // Isolate cylinder (cut fuel to protect catalyst)
        fault_cnt += 1;
        let dfc = match code {
            1 => COIL_DFC_OL[cyl],           // 1227, 1230, 1228, 1229 -> 0x152108..0x152408
            2 => COIL_DFC_SCG[cyl],          //  901,  904,  902,  903 -> 0x150102..0x150402
            _ => COIL_DFC_SCB[cyl],          //  897,  900,  898,  899 -> 0x150C11..0x150C14
        };
        rust_dsm_report(dfc as u32, 1);
    }
}
// Identical 4 x 2-bit decode for HDEV5 injectors (INJ_DFC_OL/SCG/SCB)
// Followed by 5 x 1-bit H-bridge/solenoid decode (DK, EWG, MSV, VANOS, VVT)
```

### Power-Stage Open/Short/Overtemp Fault Readback & Cylinder Isolation

Beyond the watchdog, the smart power stages continuously monitor their drain-source voltages during both ON and OFF states to distinguish three electrical fault classes per channel:
- **`0` (`OK`):** Nominal load impedance and switching edges.
- **`1` (`OL` — Open Load):** Unplugged connector or broken wire (pull-up/pull-down diagnostic bias detects floating drain).
- **`2` (`SCG` — Short Circuit to Ground):** Pin shorted to chassis ground (overcurrent trip on high-side or stuck-low drain during OFF).
- **`3` (`SCB` — Short Circuit to Battery B+):** Pin shorted to +12 V (overcurrent trip on low-side MOSFET).

`rust_cy320_poll_power_stages(coil_diag, inj_diag, hbridge_diag)` decodes 2-bit fault codes for all 4 ignition coils (`coil_diag & 0xFF`), 2-bit fault codes for all 4 HDEV5 injectors (`inj_diag & 0xFF`), and 5 single-bit H-bridge/solenoid fault flags (`hbridge_diag & 0x1F`). Any faulted coil or injector immediately sets its bit in **`isolated_cyl_mask`** (`bit 0..3 = Cyl 1..4`) so the DME cuts fuel to a dead-coil cylinder (preventing raw gasoline from melting the catalytic converter) and reports the exact stock Bosch DFC index via `dsm::rust_dsm_report`:

| Actuator / Channel | Fault Type | Bosch DFC Index | BMW 24-bit DTC |
|---|---|---|---|
| CY320 Q&A Watchdog | `ABE = 0` Cutoff (`err >= 7`) | `167` | `0x1F0532` |
| Ignition Coil Cyl 1..4 | Open Load (`OL`) | `1227, 1230, 1228, 1229` | `0x152108`, `0x152208`, `0x152308`, `0x152408` |
| Ignition Coil Cyl 1..4 | Short to Ground (`SCG`) | `901, 904, 902, 903` | `0x150102`, `0x150202`, `0x150302`, `0x150402` |
| Ignition Coil Cyl 1..4 | Short to B+ (`SCB`) | `897, 900, 898, 899` | `0x150C11`, `0x150C12`, `0x150C13`, `0x150C14` |
| HDEV5 Injector Cyl 1..4 | Open Load (`OL`) | `990, 993, 991, 992` | `0x110104`, `0x110204`, `0x110304`, `0x110404` |
| HDEV5 Injector Cyl 1..4 | Short to Ground (`SCG`) | `1002, 1005, 1003, 1004` | `0x110102`, `0x110202`, `0x110302`, `0x110402` |
| HDEV5 Injector Cyl 1..4 | Short to B+ (`SCB`) | `994, 997, 995, 996` | `0x110101`, `0x110201`, `0x110301`, `0x110401` |
| Electronic Throttle (`DK`, bit 0) | Overtemp / Short (`OT/SC`) | `879` | `0x101408` |
| Electronic Wastegate (`EWG`, bit 1) | Overtemp / Short (`OT/SC`) | `674` | `0x123401` |
| HPFP Quantity Valve (`MSV`, bit 2) | Open / Short (`OL/SC`) | `1022` | `0x11A001` |
| Dual VANOS Solenoids (bit 3) | Open / Short (`OL/SC`) | `911` | `0x130001` |
| Valvetronic III Bridge (`VVT`, bit 4) | Overtemp / Short (`OT/SC`) | `873` | `0x133208` |

Notice the non-sequential DFC ordering for Cyl 1..4 (e.g., `1227, 1230, 1228, 1229`)—this reflects the original Bosch firing-order (`1-3-4-2`) table layout inside the MEVD17.2.9 firmware. Preserving this exact mapping guarantees that UDS `0x19 02 FF` points a technician directly to the true faulted cylinder.

### `Cy320State` DSPR Telemetry Layout (`0xD001_CC80`, 52 bytes)

```
0xD001_CC80 (+0x00):        qa_last_question   // 0..15 4-bit question token
0xD001_CC84 (+0x04..+0x10): qa_answers[4]      // [A3, A2, A1, A0]
0xD001_CC94 (+0x14):        qa_err_counter     // 0..7 (>= 7 trips ABE = 0)
0xD001_CC98 (+0x18):        abe_enabled        // 1 = enabled, 0 = cutoff
0xD001_CC9C (+0x1C):        coil_fault_mask    // 4 cyls x 2 bits (0=OK,1=OL,2=SCG,3=SCB)
0xD001_CCA0 (+0x20):        inj_fault_mask     // 4 cyls x 2 bits
0xD001_CCA4 (+0x24):        hbridge_fault_mask // bit0=DK, 1=EWG, 2=MSV, 3=VANOS, 4=VVT
0xD001_CCA8 (+0x28):        isolated_cyl_mask  // bit0..3 = Cyl 1..4 disabled
0xD001_CCAC (+0x2C):        active_fault_count // total active faults
0xD001_CCB0 (+0x30):        qa_tx_count        // cumulative SPI answer frames sent to SSC0_TB
```

---

## 5.6 Bench Verification Checklist for Chapter 5

When bringing up these drivers on a fresh TC1797 board or hardware-in-the-loop (HIL) rig, verify these six invariants in order before connecting live coils or injectors:

1. **Zero-Power Safety First:** Call `gpta_silicon_init()`, `rust_cy320_reset()`, and `rust_dyno_actuators_step(1, ...)` (`estop_pin = 1`). Verify all 4 `GPTA1_GTCXR00..03` and `GPTA0_LTCXR00..03` registers read `0`, `msc0_last_cmd == 0xD800_0000`, and `safety_flags & SAFETY_ESTOP != 0`.
2. **Dwell Clamp Invariant:** Feed `vbat_mv = 6000` (extreme brownout) into `rust_calmaps_eval()` and `run_control_step()`. Confirm `dwell_vbat_us <= 4500` everywhere—never allow underflow to wrap `u32` dwell to a multi-second pulse.
3. **TPS Plausibility Limp-Home:** Feed `tps1_mv = 2500, tps2_mv = 1000` (sum `3500 < 4400`). Confirm `SAFETY_TPS_MISMATCH` sets and `dk_pwm_x1000 == 70`.
4. **Overboost & Knock Cut:** Call `rust_mechatronics_step(800, 12000, 900, 250, 3)` (`boost_kpa = 250 > 240`). Confirm `overboost_cut == 1` and `ewg_duty_x1000 == 0`.
5. **CY320 Q&A Watchdog Cutoff:** Call `rust_cy320_qa_exchange(q, 1)` seven times consecutively. Confirm `qa_err_counter == 7`, `abe_enabled == 0`, `qa_tx_count == 28`, and `DFC 167` (`0x1F0532`) appears in DFES.
6. **Power-Stage Fault Isolation:** Call `rust_cy320_poll_power_stages(0b00_00_01_00, 0b10_00_00_00, 0b00011)` (Cyl 2 Coil OL → `0x152208`, Cyl 4 Inj SCG → `0x110402`, DK OT/SC → `0x101408`, EWG OT/SC → `0x123401`). Confirm `isolated_cyl_mask == 0b1010` (Cyl 2 & 4 isolated) and `active_fault_count == 4`.

With every output driver, companion ASIC, and hardware safety interlock locked down, we are ready in Chapter 6 to build the mathematical brain that tells these actuators *what* to do: Bosch torque-based engine control, 3D calibration maps, transient/thermal physics, and persistent adaptations.
