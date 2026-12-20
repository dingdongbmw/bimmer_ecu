# Chapter 8: Diagnostics (DSM/DFES), Sensor Plausibility, OBD-II Safety & UDS Stack

Writing code that makes an engine run on a sunny day is only half of an automotive ECU. In a production Bosch MEVD17.2.9, **more than 50% of the firmware** exists to answer three questions:
1. *Is every sensor telling the truth?* (Electrical & physical cross-checks)
2. *Is the engine currently destroying the catalytic converter, violating federal emissions law, or producing unintended torque?* (OBD-II & ISO 26262 functional safety)
3. *How does a technician or emissions inspector query faults, read live RAM, command actuators, and run calibration procedures?* (ISO-14229 UDS & SAE J1979 OBD-II)

If you come from Java or C++ enterprise systems, think of this layer as the DME's **observability, circuit-breaker, and admin-RPC stack**:
- **DSM / DFES (`src/dsm.rs`)** is a structured fault database with fixed-size ring buffers, debouncing, and automatic crash-context snapshots (**Freeze Frames**).
- **Sensor Plausibility (`src/plausibility.rs`)** is a 24-rule invariant checker with dependency-aware alert suppression (**FIM**).
- **OBD-II & EGAS (`src/obd_safety.rs`)** is the regulatory compliance engine and dual-level safety watchdog that can cut individual injectors or kill torque completely if software misbehaves.
- **UDS & OBD-II (`src/uds.rs`, `src/uds_services.rs`)** is a binary RPC protocol over ISO-TP CAN exposing 547 live RAM telemetry variables, Seed-Key authentication, bidirectional actuator overrides, and workshop calibration routines.

---

## 8.1 Bosch DSM / DFES Fault Memory Manager (`src/dsm.rs`)

### 8.1.1 DFC vs. DTC: Why Bosch Uses Two Fault ID Systems

In Bosch MED17/MEVD17 architecture, every internal software monitor has a compact, dense 16-bit integer index called a **DFC (Diagnostic Fault Check)** (`0..1326`, **1,327 total checks** on the F30 N20B20O0). Internally, using dense indices lets the firmware store per-fault status in a flat 1,327-byte array (`DSPR_DFC_STATUS`) with `O(1)` indexing—no hash maps, no heap allocation, deterministic worst-case execution time.

Externally, BMW workshop tools and ISO-14229 UDS expect a **24-bit BMW DTC** (e.g., `0x101F01` for MAF air-mass plausibility, `0x140101` for Cylinder 1 misfire). The bridge between the two is the `.rodata` lookup table `RUST_DME_DFC_DTC24: [u32; 1327]` generated from the factory calibration (`generated_tables.c`):

```rust
pub fn dfc_to_dtc24(dfc_id: u16) -> u32 {
    let idx = dfc_id as usize;
    if idx < 1327 {
        unsafe { *RUST_DME_DFC_DTC24.as_ptr().add(idx) }
    } else {
        0
    }
}
```

### 8.1.2 Exact DSPR Fault-Memory Layout (`MAX_FAULT_SLOTS = 20`)

Because a 20-slot active fault table must survive across diagnostic queries without dynamic memory allocation (`no_std`), Bosch splits the **DFES (Diagnostic Fault Error Storage)** across parallel flat arrays in TC1797 DSPR SRAM (`src/regs.rs`):

| Symbol | DSPR Address | Type | Purpose |
| :--- | :--- | :--- | :--- |
| `DSPR_DFC_SLOT_IDS` | `0xD001_AF72` | `u16[20]` | Active DFC index stored in each of the 20 DFES slots (`0` = empty) |
| `DSPR_SLOT_FLAGS_LO` | `0xD001_2AFB` | `u8[20]` | Slot visibility flags (`bit 3 = 0x08` -> visible to UDS `0x19`) |
| `DSPR_SLOT_FLAGS_HI` | `0xD001_2AE7` | `u8[20]` | Extended slot attributes (cleared on allocation) |
| `DSPR_SELECTED_SLOTS` | `0xD001_2ABF` | `u8[20]` | Compacted list of occupied, visible slot indices (`0..sel_count`) |
| `DSPR_SELECTED_COUNT` | `0xD000_3FCC` | `u8` | Number of active visible faults (`0..20`) |
| `DSPR_DFC_STATUS` | `0xD001_AA3A` | `u8[1327]` | Per-DFC ISO-14229 UDS DTC status byte (indexed directly by `dfc_id`) |
| `DSPR_ACCESS_MASK` | `0xD000_23B0` | `u32` | Diagnostic read visibility mask (`0xFFFF_FFFF` = all classes visible) |

```
Monitor fires: rust_dsm_report(dfc_id, 1)
       |
       v
+----------------------------------------------------------------------+
| dsm_report_check_impl(dfc_id, 0x0F, 1, 0x0F)                         |
|  1. DSPR_DFC_STATUS[dfc_id] = 0x2B (confirmed + failed this cycle)   |
|  2. Find existing slot or first free slot in DSPR_DFC_SLOT_IDS[0..20]|
|  3. Set DSPR_SLOT_FLAGS_LO[slot] = 0x08 (visible)                    |
|  4. Rebuild DSPR_SELECTED_SLOTS[0..count] & DSPR_SELECTED_COUNT      |
|  5. capture_freeze_frame(dfc_to_dtc24(dfc_id)) -> 0xD001_CE80 ring   |
+----------------------------------------------------------------------+
```

### 8.1.3 Fault Lifecycle: Debouncing, Status Byte `0x2B`, and Healing Counters

When any monitor detects a fault, it calls `rust_dsm_report(dfc_id, 1)` -> `dsm_report_check_impl()` (mirroring Bosch's `DSM_ReportCheck` entrypoint at `0x80085E0E`):

1. **Debouncing (Why Glitches Don't Trip the MIL):** On a real engine, a single noisy ADC sample from a starter current spike must never immediately illuminate the Check Engine light. Production Bosch DSM debouncers use an **up/down fault counter** (incrementing by `step_up` on failed checks, decrementing by `step_down` on passed checks) and only promote a DFC to `confirmed` once it crosses the defect threshold. Our `dsm_report_check_impl` preserves the Bosch `(dfc_id, status, fault_active, debounce)` signature and immediately commits faults reported by debounced upstream monitors (such as `misfire_cnt_200 >= 10` or `egas_viol_cnt >= 3`).
2. **ISO-14229 UDS Status Byte (`0x2B`):** Written to `DSPR_DFC_STATUS[dfc_id]`:
   - `bit 0 (0x01)` = `testFailed` (failing right now)
   - `bit 1 (0x02)` = `testFailedThisOperationCycle`
   - `bit 3 (0x08)` = `confirmedDTC` (stored in fault memory)
   - `bit 5 (0x20)` = `testFailedSinceLastClear`
3. **Healing Counters & Clear (`0x14 FF FF FF`):** Under OBD-II regulations, once a confirmed fault stops failing for **3 consecutive warm-up driving cycles**, the MIL turns off, and after **40 clean warm-up cycles**, the healing counter expires and evicts the DFES slot. Executing `dsm_init()` (called at boot and by UDS `0x14 FF FF FF` ClearDiagnosticInformation) zeroes all 20 slots, all 1,327 status bytes, `DSPR_SELECTED_COUNT`, and the 8-slot freeze-frame ring.

### 8.1.4 Automatic Freeze Frames (`0x19 04`) & Extended Data (`0x19 06`)

Whenever `dsm_report_check_impl()` logs a fault, `capture_freeze_frame(dtc24)` automatically snapshots live engine operating conditions into **`FreezeFrameTable @ 0xD001_CE80`** (**8 slots × 32 bytes = 256 bytes**, circular ring buffer). If the same `dtc24` already occupies a slot, `capture_freeze_frame()` preserves the original first-occurrence snapshot and increments `occurrence_cnt` (saturating at `255`):

| Slot Offset | Field | Units & Telemetry Precedence |
| :--- | :--- | :--- |
| `+0x00` | `dtc24` | 24-bit BMW DTC (`0` = empty slot) |
| `+0x04` | `rpm_x4` | `0.25 rpm/LSB` (`PlausSensorInput` if populated, else `RAM_NMOT_W`) |
| `+0x08` | `load_pct_x10` | `0.1 %/LSB`, clamped `0..1000` (`RAM_RL * 75 / 10` or `map_kpa * 5`) |
| `+0x0C` | `ect_c_x10` | `0.1 °C/LSB`, clamped `>= 0` (`PlausSensorInput` or `RAM_TMOT * 7.5 - 480`) |
| `+0x10` | `boost_kpa` | `kPa` absolute (`PlausSensorInput` or `(RAM_PVD_W * 5) / 640`) |
| `+0x14` | `vbat_mv` | `mV` (`PlausSensorInput` or `RAM_UBT * 15`) |
| `+0x18` | `odometer_km` | 24-bit km (`UdsServicesState.odometer_km`, default `84,250 km`) |
| `+0x1C` | `occurrence_cnt` | `1..255` saturating fault occurrence counter |

- **UDS `0x19 04 <DTC24> <rec>` (18-byte positive response):**
  `59 04 <DTC24_3B> 2B 01 05 <RPM_u16> <LOAD_u16> <ECT_u16> <BOOST_u16> <VBAT_u16>`
- **UDS `0x19 06 <DTC24> <rec>` (11-byte positive response):**
  `59 06 <DTC24_3B> 2B 01 <occurrence_u8> <odometer_u24>`

---

## 8.2 All 24 N20B20O0 Sensor Plausibility & Electrical Monitors (`src/plausibility.rs`)

A broken sensor fails in two fundamentally different ways:
1. **Electrical Fault (Out-of-Range):** A broken wire or short circuit pins the 5 V ratiometric ADC input below `200 mV` or above `4800–4850 mV`. Easy to catch.
2. **Plausibility / Rationality Fault (In-Range Lie):** A boost-leak hose pops off, a thermostat sticks open, or a sensor drifts by 40% while still outputting a perfectly legal `2.1 V`. Catching these requires **physics cross-checks** comparing independent sensors against each other.

`rust_plausibility_eval()` reads a 64-byte sensor snapshot from **`PlausSensorInput @ 0xD001_CDC0`**, evaluates all **24 monitors (`M00..M23`)**, writes live diagnostics to **`PlausibilityState @ 0xD001_CD80`**, and reports every triggered monitor's real Bosch DFC via `rust_dsm_report()`.

### 8.2.1 `PlausibilityState` (`0xD001_CD80`) & `PlausSensorInput` (`0xD001_CDC0`) Layout

| `PlausibilityState` | Field | `PlausSensorInput` | Input Field & Scaling |
| :--- | :--- | :--- | :--- |
| `+0x00` | `active_mask_lo` (`bits 0..23`) | `+0x00` / `+0x04` | `rpm_x4` (`0.25 rpm/LSB`), `maf_mg_s` (`mg/s`) |
| `+0x04` | `active_count` (`0..24`) | `+0x08` / `+0x0C` | `maf_mv` (`mV`), `map_kpa` (`kPa`) |
| `+0x08` | `koeo_checked` (`1` once `rpm==0` ran) | `+0x10` / `+0x14` | `map_mv` (`mV`), `boost_kpa` (`kPa`) |
| `+0x0C` | `last_dfc_triggered` | `+0x18` / `+0x1C` | `boost_target_kpa`, `baro_kpa` (`kPa`) |
| `+0x10` | `last_dtc24_triggered` | `+0x20` / `+0x24` | `rail_bar`, `rail_target_bar` (`bar`) |
| `+0x14` | `maf_expected_mg_s` (Speed-Density) | `+0x28` / `+0x2C` | `lpfp_kpa`, `ect_c_x10_bias` (`0.1°C + 1000`) |
| `+0x18` | `boost_err_kpa` (`i32`) | `+0x30` / `+0x34` | `iat_c_x10_bias` (`0.1°C + 1000`), `oil_kpa` |
| `+0x1C` | `rail_err_bar` (`i32`) | `+0x38` | `(app1_mv << 16) \| (app2_mv & 0xFFFF)` |
| `+0x20` | `eval_count` | `+0x3C` | `vbat_mv \| (cam_err << 16) \| (vvt_err << 24)` |

### 8.2.2 Complete M00–M23 Monitor Matrix

| Mon | Bit | Bosch DFC | BMW DTC | Subsystem | Exact Trigger Condition & Preconditions |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **M00** | `0` | `1054` | `0x102A32` | MAF Elec Low | `maf_mv < 200 mV` (short to GND / open) |
| **M01** | `1` | `1053` | `0x102A22` | MAF Elec High | `maf_mv > 4800 mV` (short to B+) |
| **M02** | `2` | `464` | `0x101F01` | MAF vs MAP Plaus | `rpm >= 1000`, `!maf/map/iat_elec_bad`, `\|maf - expected\| > 35%` |
| **M03** | `3` | `582` | `0x104302` | MAP Elec Low | `map_mv < 200 mV` |
| **M04** | `4` | `581` | `0x104301` | MAP Elec High | `map_mv > 4850 mV` |
| **M05** | `5` | `1182` | `0x104B01` | KOEO Baro vs MAP | `rpm == 0`, `!map_elec_bad`, `\|map_kpa - baro_kpa\| > 15 kPa` |
| **M06** | `6` | `1196` | `0x121002` | Boost TMAP Low | `boost_kpa < 20 kPa` |
| **M07** | `7` | `1195` | `0x121001` | Boost TMAP High | `boost_kpa > 320 kPa` |
| **M08** | `8` | `1197` | `0x12152F` | KOEO Baro vs Boost | `rpm == 0`, `!boost_elec_bad`, `\|boost_kpa - baro_kpa\| > 15 kPa` |
| **M09** | `9` | `558` | `0x120308` | Underboost Dev | `rpm >= 2000`, `!boost_elec_bad`, `target >= 150`, `boost + 35 < target` |
| **M10** | `10` | `559` | `0x120208` | Overboost Dev | `rpm >= 1500`, `!boost_elec_bad`, `boost > target + 35 kPa` |
| **M11** | `11` | `848` | `0x119302` | HDP Rail Elec Low | `rpm > 0 && rail_bar < 10 bar` |
| **M12** | `12` | `847` | `0x119301` | HDP Rail Elec High | `rail_bar > 250 bar` |
| **M13** | `13` | `1023` | `0x11A002` | HDP Rail Low vs Tgt | `rpm >= 800`, `!rail_elec_bad`, `rail + 30 < target` |
| **M14** | `14` | `1022` | `0x11A001` | HDP Rail High vs Tgt | `rpm >= 800`, `!rail_elec_bad`, `rail > target + 35 bar` |
| **M15** | `15` | `551` | `0x11A201` | EKPS LPFP Low | `rpm >= 600 && lpfp_kpa < 300 kPa` (3.0 bar) |
| **M16** | `16` | `1273` | `0x10A001` | ECT Elec Range | `ect < -45.0 °C \|\| ect > 145.0 °C` |
| **M17** | `17` | `1278` | `0x10AA20` | Cold-Soak ECT/IAT | `rpm == 0`, `!ect/iat_elec_bad`, `\|ect - iat\| > 25.0 °C` |
| **M18** | `18` | `1285` | `0x1D2008` | Thermostat Open | `rpm >= 1000`, `!ect_elec_bad`, `map >= 50 kPa`, `ect < 60.0 °C` |
| **M19** | `19` | `1252` | `0x108A01` | IAT Elec Range | `iat < -45.0 °C \|\| iat > 125.0 °C` |
| **M20** | `20` | `568` | `0x1C2001` | Oil Pressure Low | `rpm >= 1500 && oil_kpa < 120 kPa` (1.2 bar) |
| **M21** | `21` | `831` | `0x100C08` | APP1/APP2 2:1 Ratio | `\|app1_mv - 2 * app2_mv\| > 300 mV` |
| **M22** | `22` | `936` | `0x130E20` | Crank/Cam Phase | `cam_phase_err_deg > 18°` (jumped timing chain / VANOS stuck) |
| **M23** | `23` | `1322` | `0x133010` | VVT Lift / BSD Volt | `vvt_err > 2.0 mm` OR (`rpm > 0 && (vbat < 10.5V \|\| vbat > 15.8V)`) |

### 8.2.3 Physics Deep-Dive: Speed-Density MAF Cross-Check (`M02`, `0x101F01`)

How does the DME detect a torn charge-pipe coupler or a contaminated hot-film MAF sensor? It computes the **expected air mass flow** from the ideal gas law (`PV = mRT`) using manifold pressure (`MAP`), intake air temperature (`IAT`), and engine speed (`RPM`) for a 4-stroke `Vd = 2.0 L` N20B20O0 with volumetric efficiency `VE = 0.85` and specific gas constant `R = 0.28705 kJ/(kg·K)`:

$$\dot{m}_{\text{exp}}\;[\text{mg/s}] = \frac{\text{MAP}_{\text{kPa}} \cdot V_d \cdot \text{VE} \cdot \text{RPM}}{120 \cdot R \cdot T_K} \times 10^3 \approx \frac{(\text{MAP}_{\text{kPa}} \cdot \text{RPM}) / 100 \times 4935}{T_K}$$

In integer fixed-point Rust (`src/plausibility.rs`):
```rust
let t_k_raw: i32 = (iat_c_x10 / 10) + 273;
let t_k: u32 = clamp_i32(t_k_raw, 220, 420) as u32;
let map_rpm_scaled: u32 = (map_kpa.wrapping_mul(rpm)) / 100;
let maf_expected_mg_s: u32 = map_rpm_scaled.wrapping_mul(4935) / t_k;
```
At `rpm >= 1000`, if `|maf_mg_s - maf_expected_mg_s| * 100 > maf_expected_mg_s * 35` (> 35% mismatch), `M02` logs `DFC 464 -> 0x101F01`. Similarly, `M05` and `M08` exploit **KOEO (Key-On Engine-Off, `rpm == 0`)** physics: with the engine stopped, ambient barometric pressure (`baro_kpa`), intake `map_kpa`, and charge-pipe `boost_kpa` must all agree within `±15 kPa`.

### 8.2.4 FIM (Function Inhibition Manager) Electrical Dependency Suppression

```
  [Stage 1: Electrical Checks]           [Stage 2: FIM Gate]          [Stage 3: Plausibility]
   maf_elec_bad  (M00/M01)   ---\
   map_elec_bad  (M03/M04)   ----+--->  if !maf && !map && !iat  --->  M02 (MAF vs Speed-Density)
   iat_elec_bad  (M19)       ---/        if !map                 --->  M05 (KOEO Baro vs MAP)
   boost_elec_bad(M06/M07)   --------->  if !boost               --->  M08/M09/M10 (Boost checks)
   rail_elec_bad (M11/M12)   --------->  if !rail                --->  M13/M14 (HDP rail target)
   ect_elec_bad  (M16)       --------->  if !ect (&& !iat)       --->  M17 (Cold-soak) / M18 (T-stat)
```

If the MAP sensor wire breaks (`map_mv = 0 mV`), FIM blocks `M02` and `M05` so the fault memory records **only the true root cause (`M03`, `0x104302`)** instead of cascading secondary alerts.

> **TriCore Toolchain Note:** `plausibility.rs` uses a static `MON_BIT_MASK: [u32; 24]` table instead of `1u32 << i` so the compiled TriCore machine code avoids variable-shift `insert` (`0xD7`) instructions that trigger known edge-case bugs in older Unicorn 2.1.4 CPU emulators during SIL/HIL testing.

---

## 8.3 OBD-II Emissions, Misfire & ISO 26262 EGAS Safety (`src/obd_safety.rs`)

Live emissions and functional-safety state resides in **`ObdSafetyState @ 0xD001_CD00`** (`80 bytes = 20 x u32`):

| Offset | Field | Meaning |
| :--- | :--- | :--- |
| `+0x00..+0x0C` | `misfire_cnt_200[4]` | 200-rev catalyst-damaging misfire counters (Cyl 1..4) |
| `+0x10..+0x1C` | `misfire_cnt_1000[4]` | 1000-rev emissions misfire counters (Cyl 1..4) |
| `+0x20` | `misfire_fuel_cut_mask` | `bit 0..3` = Cyl 1..4 DI injector fuel-cut active |
| `+0x24` / `+0x28` | `osc_ratio_x1000` / `evap_leak_pa` | Rear/front O2 ratio (`> 750` bad) / tank pressure decay (`> 120 Pa` leak) |
| `+0x2C` / `+0x30` | `obd_readiness_mask` / `mil_state` | 7-bit readiness (`0x7F`) / `0=OFF, 1=STEADY, 2=FLASHING_CAT_DAMAGE` |
| `+0x34` / `+0x38` | `egas_level` / `egas_viol_cnt` | `0=OK, 1=L2_TORQUE_LIMP, 2=L3_HARD_CUTOFF` / consecutive violations |
| `+0x3C` | `brake_override_active` | `1` when brake pressed AND accelerator pedal `> 15.0%` |
| `+0x40` / `+0x44` | `msa_state` / `msa_inhibit_mask` | Auto Start-Stop state (`0..3`) & 5-bit inhibit mask |
| `+0x48` / `+0x4C` | `cruise_lim_active` / `cruise_tq_cap_nm` | Speed limiter active (`0/1`) & torque ceiling (`0` or `400 Nm`) |

### 8.3.1 Crank-Acceleration Misfire Detection & Catalyst Protection

When a cylinder fails to ignite its air-fuel mixture, raw gasoline enters the 700 °C three-way catalytic converter, where it oxidizes violently and can melt the ceramic monolith in under a minute. Because the N20 has no in-cylinder pressure sensors, the DME detects misfires by measuring **crankshaft angular deceleration** across each 180° firing segment (`seg_dt_us` vs `prev_seg_dt_us`):

```
Healthy firing:   |--- 180 deg = 10,000 us ---|--- 180 deg = 10,000 us ---|
Cyl 2 misfire:    |--- 180 deg = 10,000 us ---|----- 180 deg = 11,100 us -----|
                                                 delta_dt = +1,100 us (> 833 us threshold!)
```

In `rust_misfire_eval(cyl, seg_dt_us, prev_seg_dt_us, rpm_x4)`:
- Computes `delta_dt = seg_dt_us - prev_seg_dt_us` (clamped at 0).
- Speed-scaled threshold: `thresh_us = prev_seg_dt_us / 12` (**~8.3% segment slowdown**).
- If `delta_dt > thresh_us`, increments both `misfire_cnt_200[idx]` and `misfire_cnt_1000[idx]`.
- **Catalyst-Damaging Cutoff:** When `misfire_cnt_200[idx] >= 10` (**5% misfire rate**), the DME immediately:
  1. Sets `misfire_fuel_cut_mask |= CYL_BIT_MASK[idx]` (shutting off that cylinder's DI injector so unburned fuel cannot reach the catalyst).
  2. Sets `mil_state = 2` (**`FLASHING_CAT_DAMAGE`**—blinking Check Engine light).
  3. Reports the exact cylinder's Bosch DFC:
     - **Cyl 1:** `DFC 1107` -> **`0x140101`**
     - **Cyl 2:** `DFC 1116` -> **`0x140201`**
     - **Cyl 3:** `DFC 1110` -> **`0x140301`**
     - **Cyl 4:** `DFC 1113` -> **`0x140401`**
- Marks continuous monitors ready: `obd_readiness_mask |= 0x07` (`READY_MISFIRE | READY_FUEL | READY_COMP`).

### 8.3.2 Catalyst OSC, EVAP Leak & Full `0x7F` OBD-II Readiness

Once the engine is warmed up (`ect_c_x10 >= 750`, i.e., `>= 75.0 °C`), `rust_emissions_eval(front_o2_amp_mv, rear_o2_amp_mv, evap_decay_pa, ect_c_x10)` runs the non-continuous OBD-II monitors:

1. **Catalyst Oxygen Storage Capacity (OSC):** A healthy three-way catalyst acts as an oxygen sponge, damping the oscillating upstream LSU 4.9 signal into a flat downstream O2 voltage. As the catalyst ages, the rear O2 begins mimicking the front O2:
   $$\text{osc\_ratio\_x1000} = \frac{\text{rear\_o2\_amp\_mv} \times 1000}{\max(\text{front\_o2\_amp\_mv}, 1)}$$
   If `osc_ratio > 750` (or `600` on `N26_SULEV`), it logs **`DFC 1296 -> 0x180001`** (SAE `P0420`), sets `mil_state = max(mil, 1)` (steady MIL), and marks `READY_CAT | READY_O2 | READY_O2_HTR` (`0x38`).
2. **EVAP Tank Leak Monitor:** Measures pressure/vacuum decay (`evap_decay_pa`) across the sealed fuel tank & DMTL/NVLD canister system. If `evap_decay_pa > 120 Pa` (or `80 Pa` on `N26_SULEV`), it logs **`DFC 1155 -> 0x190302`**, sets `mil_state >= 1`, and marks `READY_EVAP` (`0x40`).

Together, all 7 bits form the full **`0x7F` OBD-II readiness mask** (`bit0=MIS, bit1=FUEL, bit2=COMP, bit3=CAT, bit4=O2, bit5=O2_HTR, bit6=EVAP`) required to pass emissions inspection.

### 8.3.3 ISO 26262 EGAS Level 2 / Level 3 Torque Monitoring & Brake-Override

Drive-by-wire throttles remove the mechanical cable between the driver's foot and the engine. Under **ISO 26262 (ASIL-C/D)** and the German **EGAS** 3-level safety architecture:

```
+-------------------------------------------------------------------------+
| Level 1 (Function Layer): Normal pedal -> torque -> Valvetronic/EWG/DI  |
+------------------------------------+------------------------------------+
                                     | actual_tq_nm vs allowed_tq_nm
                                     v
+-------------------------------------------------------------------------+
| Level 2 (Function Monitoring - rust_egas_monitor):                      |
|  - Brake Override: brake && pedal > 15% -> L2_TORQUE_LIMP               |
|  - Torque Plausibility: actual > allowed + 25 Nm (viol >= 3)            |
|    -> L2_TORQUE_LIMP + DFC 840 (0x1F0513)                               |
+------------------------------------+------------------------------------+
                                     | persistent violation (viol >= 6)
                                     v
+-------------------------------------------------------------------------+
| Level 3 (Controller Monitoring / Hard Cutoff):                          |
|  - L3_HARD_CUTOFF + DFC 842 (0x1F0515) -> cut fuel & throttle H-bridge  |
+-------------------------------------------------------------------------+
```

When torque returns within `allowed_tq_nm + 25 Nm`, `egas_viol_cnt` decays by `1` per step so isolated transient spikes cannot falsely latch a hard cutoff.

### 8.3.4 Auto Start-Stop (`MSA`) & Cruise / Speed Limiter (`LIM`)

`rust_msa_cruise_step(ect_c_x10, soc_pct, brake_pressed, vss_kph, ac_req, hood_open, lim_kph)` coordinates BMW's **MSA** (Motor-Start-Stopp-Automatik) and **LIM** speed limiter:
- **5 MSA Inhibit Bits (`msa_inhibit_mask`):**
  - `bit 0`: `COLD_ECT` (`ect < 60.0 °C`)
  - `bit 1`: `LOW_SOC` (battery state-of-charge `< 70%`)
  - `bit 2`: `AC_REQ` (cabin climate compressor demand)
  - `bit 3`: `HOOD_OPEN` (safety interlock so the engine never auto-restarts while a mechanic's hands are near the serpentine belt!)
  - `bit 4`: `NO_BRAKE` (`brake_pressed == 0`)
- **4 MSA States:** `0=INHIBITED`, `1=READY` (non-brake bits `0x0F` clear), `2=AUTO_STOPPED` (`inhib == 0 && vss_kph == 0`), `3=AUTO_RESTARTING` (previously `AUTO_STOPPED` and driver releases brake).
- **Speed Limiter (`LIM`):** When `lim_kph > 0 && vss_kph >= lim_kph`, sets `cruise_lim_active = 1` and clamps `cruise_tq_cap_nm = 0 Nm`; otherwise restores `CRUISE_TQ_UNCAPPED_NM = 400 Nm`.

---

## 8.4 Complete ISO-14229 UDS & SAE J1979 OBD-II Stack (`src/uds.rs`, `src/uds_services.rs`)

### 8.4.1 Dispatcher Architecture, Message Descriptor & Negative Response Codes

Every diagnostic request enters `rust_uds_dispatch(req_ptr, req_len, resp_ptr, max_len)` with a 1-byte **Service ID (`SID`)**:
- **Positive response:** `SID + 0x40` (`0x14 -> 0x54`, `0x19 -> 0x59`, `0x22 -> 0x62`, `0x27 -> 0x67`, `0x2E -> 0x6E`, `0x2F -> 0x6F`, `0x31 -> 0x71`, `0x01 -> 0x41`, `0x02 -> 0x42`, `0x06 -> 0x46`, `0x09 -> 0x49`).
- **Negative response:** `7F <SID> <NRC>` (3 bytes), using standard ISO-14229-1 NRCs:
  - `0x11` `serviceNotSupported`
  - `0x12` `subFunctionNotSupported`
  - `0x13` `incorrectMessageLength`
  - `0x14` `responseTooLong`
  - `0x24` `requestSequenceError`
  - `0x31` `requestOutOfRange`
  - `0x35` `invalidKey`

For drop-in compatibility with Bosch's native TriCore UDS stack, `uds22_handler_impl` (`0x800EF328`) and `uds19_handler_impl` (`0x800EFF02`) also implement Bosch's in-place **message descriptor struct (`msg_ptr`)**:
- `+0x00`: `buf_ptr (u32)` — shared request/response buffer
- `+0x04`: `max_len (u16)` — buffer capacity
- `+0x06`: `req_len (u16)` — incoming payload bytes
- `+0x08`: `resp_len (u16)` — outgoing payload bytes written
- `+0x0A`: `status (u8)` — `1 = positive response`, `2 = negative response (buf[0] = NRC)`

Persistent diagnostic state lives in **`UdsServicesState @ 0xD001_CE00`** (`128 bytes = 32 x u32`):

| Offset | Constant | Meaning |
| :--- | :--- | :--- |
| `+0x00` | `OFF_UDS_SECURITY_LEVEL` | `0` = locked, `1` = Level 1 unlocked (`0x27 02` passed) |
| `+0x04` | `OFF_UDS_LAST_SEED` | Last 32-bit seed issued by `0x27 01` |
| `+0x08` | `OFF_UDS_SEED_COUNTER` | Monotonic seed counter (`cnt * 0x0101_0101 + 0x5EED_0000`) |
| `+0x0C` | `OFF_UDS_IO_OVERRIDE_MASK` | Active `0x2F` bitmask (`bit0=EWP, 1=FAN, 2=EWG, 3=EKPS, 4=CYL`) |
| `+0x10` | `OFF_UDS_IO_EWP_PCT` | Electric Water Pump override (`0..100%`) |
| `+0x14` | `OFF_UDS_IO_FAN_PCT` | Radiator cooling fan PWM override (`0..100%`) |
| `+0x18` | `OFF_UDS_IO_EWG_PCT` | Electric Wastegate duty override (`0..100%`) |
| `+0x1C` | `OFF_UDS_IO_EKPS_PRIME` | Low-pressure fuel pump prime (`0/1`) |
| `+0x20` | `OFF_UDS_IO_CYL_CUTOUT` | Cylinder cutout mask (`bit 0..3` = Cyl `1..4`) |
| `+0x24` | `OFF_UDS_LAST_ROUTINE_ID` | Most recent `0x31` Routine ID (`0xF001..0xF007`) |
| `+0x28` | `OFF_UDS_LAST_ROUTINE_ST` | Status (`0 = IDLE`, `1 = PASS`) |
| `+0x2C` | `OFF_UDS_ROUTINES_DONE_MASK` | Completion bitmask (`bit 0..6` for `0xF001..0xF007`) |
| `+0x30` | `OFF_UDS_VVT_MIN_UM` | Learned Valvetronic min lift (`300 µm`) |
| `+0x34` | `OFF_UDS_VVT_MAX_UM` | Learned Valvetronic max lift (`9900 µm`) |
| `+0x38` | `OFF_UDS_VANOS_IN_X10` | Learned intake VANOS phase (`420` = `42.0°`) |
| `+0x3C` | `OFF_UDS_VANOS_EX_X10` | Learned exhaust VANOS phase (`380` = `38.0°`) |
| `+0x40` | `OFF_UDS_EWG_OPEN_MV` | Learned EWG open mechanical stop (`750 mV`) |
| `+0x44` | `OFF_UDS_EWG_CLOSED_MV` | Learned EWG closed mechanical stop (`4150 mV`) |
| `+0x48` | `OFF_UDS_FUEL_PRIME_BAR` | Primed HDP rail pressure (`50 bar`) |
| `+0x4C` | `OFF_UDS_ADAPT_RESET_CNT` | Cumulative `0xF007` adaptation-reset counter |
| `+0x50` | `OFF_UDS_ODOMETER_KM` | Vehicle odometer stamped into freeze frames (default `84,250 km`) |
| `+0x54` | `OFF_UDS_FF_COUNT` | Number of populated freeze-frame slots (`0..8`) |
| `+0x58` | `OFF_UDS_FF_WRITE_IDX` | Next circular-buffer write index (`0..7`) |
| `+0x5C` | `OFF_UDS_CYL_SMOOTH_PACKED` | Packed 4-byte smoothness scores from `0xF003` |

### 8.4.2 547 RAM-Mapped `0x22` ReadDataByIdentifier DIDs (`src/uds.rs`)

Rather than writing 547 `if/else` branches, `lookup_did_entry(did)` performs an **`O(log N)` binary search** (at most 10 iterations) over two flat `.rodata` tables:
1. **`RUST_DME_DID_ENTRIES: [u32; 547]`** (sorted ascending by 16-bit DID):
   - `bits [31:16]`: 16-bit DID (e.g., `0x4807` RPM, `0x4205` Boost, `0x4000` composite telemetry, `0x402B` IBS battery)
   - `bits [15:5]`: `seg_offset` into `RUST_DME_DID_SEGS` (`0..2047`)
   - `bits [4:0]`: `seg_count` (`1..31` RAM segments stitched into a single composite DID!)
2. **`RUST_DME_DID_SEGS: [u32; 1138]`**: Flat `(ram_addr, byte_len)` pairs.

```rust
fn lookup_did_entry(did: u16) -> (u32, u32) {
    let mut lo: u32 = 0;
    let mut hi: u32 = unsafe { RUST_DME_DID_COUNT };
    while lo < hi {
        let mid = lo + ((hi - lo) >> 1);
        let entry = unsafe { *RUST_DME_DID_ENTRIES.as_ptr().add(mid as usize) };
        let entry_did = (entry >> 16) as u16;
        if entry_did == did {
            return ((entry >> 5) & 0x7FF, entry & 0x1F);
        } else if entry_did < did {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    (0, 0)
}
```

For each segment, `copy_le_to_be()` reads the little-endian TriCore RAM variable (`1`, `2`, or `4` bytes) and serializes it in **big-endian** network byte order onto the UDS wire. Composite DIDs like `0x402B` (IBS battery) stitch three non-contiguous RAM variables (`RAM_TBATT_W @ 0xC000_15A2`, `RAM_UBATT_W @ 0xC000_15A6`, `RAM_IBATT_W @ 0xC000_1550`) into a single UDS reply with zero extra code. In addition, DID **`0xF1A0`** is handled specially for both `0x22` (read) and `0x2E` (write) of the 32-bit runtime `variant_flags`.

**Wire example (`0x4807` Engine RPM at `RAM_NMOT_W = 0xD000_2A92` = `3200` = `800.0 rpm`):**
- Request: `22 48 07`
- Response: `62 48 07 0C 80` (`0x0C80 = 3200`, `3200 * 0.25 = 800.0 rpm`)

### 8.4.3 UDS `0x27` SecurityAccess (Level 1 Seed-Key)

Before a diagnostic tool performs privileged operations, it unlocks Level 1 security via a two-step Seed-Key handshake (`handle_uds27`):
1. **RequestSeed (`27 01`):** Increments `OFF_UDS_SEED_COUNTER`, computes `seed = 0x5EED_0000u32.wrapping_add(cnt.wrapping_mul(0x0101_0101))`, stores `OFF_UDS_LAST_SEED`, and replies `67 01 <seed_be32>`.
2. **SendKey (`27 02 <key_be32>`):** Rejects with `NRC 0x24` (`requestSequenceError`) if `last_seed == 0`. Computes:
   ```rust
   let expected = (seed ^ 0xA55A_1797).wrapping_add(0x1357_9BDF);
   ```
   If `key == expected`, sets `OFF_UDS_SECURITY_LEVEL = 1` and replies `67 02`; otherwise resets `OFF_UDS_SECURITY_LEVEL = 0` and returns `NRC 0x35` (`invalidKey`).

**Worked example (first seed request, `cnt = 1`):**
- `27 01` -> `67 01 5F EE 01 01` (`seed = 0x5FEE_0101`)
- `expected = (0x5FEE_0101 ^ 0xA55A_1797).wrapping_add(0x1357_9BDF) = 0x0D0B_B275`
- `27 02 0D 0B B2 75` -> `67 02` (Level 1 unlocked!)

### 8.4.4 UDS `0x2F` Bidirectional Actuator Overrides (`0xF101..0xF105`)

UDS `0x2F <DID_HI> <DID_LO> <ctrl> [val]` lets a technician override live engine actuators (`ctrl = 0x03` `ShortTermAdjustment`) and hand them back to the ECU (`ctrl = 0x00` `ReturnControlToECU`), replying `6F <DID> <ctrl> <applied_val>`:

| DID | Override Bit | Actuator | Control Range & Live RAM / Hardware Effect |
| :--- | :--- | :--- | :--- |
| **`0xF101`** | `0x01` | Electric Water Pump (`EWP`) | `0..100%` -> scales to `0..255` BSD speed in `RAM_NEWPSOLL` & `MechatronicsState+0x14` |
| **`0xF102`** | `0x02` | Radiator Cooling Fan PWM | `0..100%` -> writes `OFF_UDS_IO_FAN_PCT` |
| **`0xF103`** | `0x04` | Electric Wastegate (`EWG`) | `0..100%` -> writes `v * 10` (`0..1000`) to `MechatronicsState+0x0C` |
| **`0xF104`** | `0x08` | `EKPS` Fuel Pump Prime | `0` or `1` -> energizes low-pressure tank fuel pump |
| **`0xF105`** | `0x10` | Individual Cylinder Cutout | `bit 0..3` = Cyl `1..4` injector/coil disable mask |

**Wire example (override EWP to 80%, then return control):**
- `2F F1 01 03 50` -> `6F F1 01 03 50` (`RAM_NEWPSOLL = (80 * 255) / 100 = 204`)
- `2F F1 01 00` -> `6F F1 01 00 00` (clears `IO_BIT_EWP`, hands pump back to thermal controller)

### 8.4.5 UDS `0x31` Workshop Service Routines (`0xF001..0xF007`)

UDS `0x31 <subfn> <RID_HI> <RID_LO>` supports `subfn = 0x01` (`StartRoutine`) and `subfn = 0x03` (`RequestRoutineResults`), tracking completion bits in `OFF_UDS_ROUTINES_DONE_MASK` and returning `71 <subfn> <RID> <status> <results...>`:

| RID | Done Bit | Workshop Procedure | Action & Returned Telemetry |
| :--- | :--- | :--- | :--- |
| **`0xF001`** | `0x01` | **Valvetronic III End-Stop Learn** | Learns `300 µm` (`0.30 mm`) min to `9900 µm` (`9.90 mm`) max lift; updates `RAM_HUBEV_SOLL/IST`; returns `(min_um, max_um)` (9 B) |
| **`0xF002`** | `0x02` | **Dual VANOS Phase Test** | Sweeps intake (`42.0°` = `420`) & exhaust (`38.0°` = `380`) phasers; returns `(in_x10, ex_x10)` (9 B) |
| **`0xF003`** | `0x04` | **Cylinder Roughness / Smoothness** | Evaluates per-cylinder smoothness (`98/97/99/98` healthy, `25` if cut out via `0x2F F105` or misfire fuel-cut); returns packed 4-byte scores (9 B) |
| **`0xF004`** | `0x08` | **EWP Coolant Bleed Routine** | Commands `100%` EWP (`RAM_NEWPSOLL = 255`, `MechatronicsState+0x14 = 255`) to purge air pockets after water-pump replacement (7 B) |
| **`0xF005`** | `0x10` | **HP/LP Fuel System Prime** | Primes `EKPS` + HDP rail to `50 bar` (`RAM_PRSOLL_W = RAM_PRIST_W = 10,000` @ `0.0005 MPa/LSB`); returns `50` (7 B) |
| **`0xF006`** | `0x20` | **EWG End-Stop Calibration** | Learns open (`750 mV`) & closed (`4150 mV`) wastegate Hall stops; returns `(open_mv, closed_mv)` (9 B) |
| **`0xF007`** | `0x40` | **Reset All Engine Adaptations** | Calls `adaptations::rust_adapt_reset()`, zeroes learned VVT/VANOS/EWG stops, increments `OFF_UDS_ADAPT_RESET_CNT` (7 B) |

### 8.4.6 SAE J1979 OBD-II Modes (`0x01`, `0x02`, `0x06`, `0x09`)

In addition to BMW UDS, federal emissions scanners use standardized **SAE J1979 OBD-II** modes routed through the exact same `rust_uds_dispatch()` entrypoint:

| Request | Positive Response | Exact Wire Payload & Semantics |
| :--- | :--- | :--- |
| **`01 01`** | `41 01 <mil\|cnt> 7F <ready>` | `bit 7` of byte 2 = MIL ON (`mil_state != 0`), `bits [6:0]` = active DTC count; `0x7F` = 7 supported monitors; byte 4 = live readiness bitmask. |
| **`02 02 00`** | `42 02 00 <dtc16_hi> <lo>` | Upper 16 bits of the first DTC stored in `FreezeFrameTable[0]`. |
| **`06 01`** | `46 01 <osc> <evap> <mf_sum>` | Live Mode 06 test results: `osc_ratio_x1000` (`u16`), `evap_leak_pa` (`u16`), and 4-cylinder sum of `misfire_cnt_200` (`u16`). |
| **`09 02`** | `49 02 01 <17-byte ASCII>` | 17-byte F30 328i N20B20O0 VIN: **`"WBA3A5C57EF600001"`** (20 bytes total). |
| **`09 06`** | `49 06 01 CA B9 17 97` | 4-byte **CARB9 CVN** (Calibration Verification Number) **`0xCAB9_1797`** proving unmodified emissions calibration. |

---

## 8.5 Complete Diagnostic DSPR Memory Map (Below `SAFE_CSA_BASE = 0xD001_D000`)

Every diagnostic module occupies a fixed, non-overlapping DSPR region strictly below the TriCore Context Save Area (`0xD001_D000`) so real-time interrupts never corrupt telemetry:

```
0xD001_BA00..0xD001_BABF  VariantState (128 B) + VariantStepInput (64 B)        [Ch. 7]
0xD001_CA00..0xD001_CA4F  ChassisState (64 B)  + DFLASH_ISN_MIRROR (16 B)       [Ch. 7]
0xD001_CD00..0xD001_CD4F  ObdSafetyState (80 B: misfire, OSC, EVAP, EGAS, MSA)  [Ch. 8]
0xD001_CD80..0xD001_CDFF  PlausibilityState (64 B) + PlausSensorInput (64 B)    [Ch. 8]
0xD001_CE00..0xD001_CE7F  UdsServicesState (128 B: 0x27/0x2F/0x31/odometer)     [Ch. 8]
0xD001_CE80..0xD001_CF7F  FreezeFrameTable (256 B: 8 slots x 32 B ring)         [Ch. 8]
0xD001_D000               SAFE_CSA_BASE (TriCore hardware Context Save Areas)
```

---

## 8.6 End-to-End Diagnostic Fault Trace

To see all four layers working together as one pipeline, trace a charge-pipe boost leak during a 3,000 rpm pull (`target = 180 kPa`, `boost = 120 kPa`):
1. **`plausibility.rs` (`M09`):** `boost_kpa + 35 (155) < boost_target_kpa (180)` with `!boost_elec_bad` -> triggers `DFC 558` (`0x120308`).
2. **`dsm.rs`:** Writes `0x2B` to `DSPR_DFC_STATUS[558]`, allocates DFES slot 0 (`DSPR_DFC_SLOT_IDS[0] = 558`, `DSPR_SLOT_FLAGS_LO[0] = 0x08`), updates `DSPR_SELECTED_COUNT = 1`.
3. **`uds_services.rs`:** `capture_freeze_frame(0x120308)` writes RPM, load, ECT, boost (`120 kPa`), Vbat, odometer (`84,250 km`), and `occurrence_cnt = 1` into `FreezeFrameTable[0] @ 0xD001_CE80`.
4. **Workshop Scan Tool Session:**
   - `19 02 FF` -> `59 02 FF 12 03 08 2B` (reads active BMW DTC `0x120308`)
   - `19 04 12 03 08 01` -> 18-byte freeze frame confirming exact RPM and `120 kPa` boost at failure
   - `19 06 12 03 08 01` -> 11-byte extended data showing `occurrence = 1` at `84,250 km`
   - `2F F1 03 03 50` -> technician commands EWG to 80% (`0x50`) to inspect linkage movement
   - `31 01 F0 06` -> after clamping the coupler, technician runs EWG end-stop calibration (`750 mV / 4150 mV`)
   - `14 FF FF FF` -> `54` (clears DFES slots, status array, and freeze-frame ring)

---

## 8.7 Chapter 8 Engineering Verification Checklist

Before trusting a newly built DME firmware on a live engine or emissions dyno, run these six automated SIL/HIL checks:

1. **DSM / DFES & Freeze Frames:** Report any DFC via `rust_dsm_report()`, confirm `rust_dfes_read()` returns `59 02 FF <dtc24> 2B`, confirm `19 04` (18 B) and `19 06` (11 B) match live telemetry, and verify `14 FF FF FF` resets `DSPR_SELECTED_COUNT = 0` and `OFF_UDS_FF_COUNT = 0`.
2. **24 Sensor Monitors & FIM Inhibition:** Inject each `M00..M23` fault individually into `PlausSensorInput @ 0xD001_CDC0` and verify all 24 distinct BMW DTCs; then inject `map_mv = 0` (`M03`) and confirm FIM suppresses secondary `M02` and `M05` triggers.
3. **Misfire, OSC, EVAP & Readiness:** Inject 10 consecutive >8.3% segment slowdowns on Cyl 2 and verify `misfire_fuel_cut_mask == 0x02`, `mil_state == 2`, and `0x140201`; run `rust_emissions_eval()` at `ect >= 75.0 °C` and verify `0x7F` readiness and `0x180001` / `0x190302`.
4. **EGAS L2/L3 & MSA/LIM:** Verify `brake && pedal > 15%` asserts `L2_TORQUE_LIMP`, verify 3 and 6 consecutive `actual > allowed + 25 Nm` ticks log `0x1F0513` (L2) and `0x1F0515` (L3), and confirm `hood_open = 1` inhibits MSA auto-stop.
5. **UDS `0x22` / `0x27` / `0x2F` / `0x31`:** Confirm binary search over all 547 DIDs, verify `27 01 -> 27 02` rejects wrong keys with `NRC 0x35` and unlocks Level 1 on the exact formula, verify all 5 `0x2F` actuators (`0xF101..0xF105`) override and release cleanly, and verify all 7 `0x31` routines (`0xF001..0xF007`) set `OFF_UDS_ROUTINES_DONE_MASK == 0x7F`.
6. **SAE J1979 OBD-II:** Confirm `01 01` reflects live MIL + DTC count + readiness, `02 02 00` returns the first freeze-frame DTC, `06 01` returns live OSC/EVAP/misfire sums, `09 02` returns `"WBA3A5C57EF600001"`, and `09 06` returns `0xCAB9_1797`.

With Chapters 7 and 8 complete, our TC1797 N20B20O0 DME speaks fluent BMW vehicle networking, enforces cryptographic immobilizer and ISO 26262 torque safety, adapts dynamically across N20/N26 vehicle variants, and exposes a complete factory-grade UDS and OBD-II diagnostic stack.
