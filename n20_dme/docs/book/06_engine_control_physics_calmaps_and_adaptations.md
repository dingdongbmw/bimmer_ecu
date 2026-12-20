# Chapter 6: Engine Control Physics, Calibration Maps, and Adaptations

In Chapter 5 we built the muscles and reflexes of the MEVD17.2.9: peak-and-hold direct injectors, IGBT coils, Valvetronic III, Dual VANOS, EWG, and the CY320 safety supervisor. Now we write the **brain**—the closed-loop control laws, 3D calibration maps, transient air/fuel/thermal physics models, and long-term self-learning adaptations that transform a driver's right-foot pedal angle into 245 hp (180 kW) and 350 Nm of smooth, knock-free, emissions-compliant torque.

Everything in this chapter is **100% pure-integer, `no_std`, zero-float** code running on the TC1797, documented directly from `src/control.rs`, `src/calmaps.rs`, `src/thermal_transient.rs`, and `src/adaptations.rs`.

---

## 6.1 Bosch Torque-Based Control Architecture & The 7-Loop Pipeline

Older 1990s ECUs were "throttle-cable" computers: the driver's foot mechanically opened the throttle plate, a MAF sensor measured the resulting airflow, and the ECU simply chased it with fuel and spark. Modern Bosch MEVD17 systems invert that paradigm into a **Torque-Based Architecture**:

```
  Accelerator Pedal (wped_w)
  + Cruise Control / Idle PI / DSC Traction / ZF 8HP Shift-Cut
                │
                ▼
      ┌───────────────────┐
      │ Torque Coordinator│  ──► Target Indicated Torque (trq_req_x10, mkist_nm_x10)
      └─────────┬─────────┘      (clamped by Thermal Derate 60%, Knock, Overspeed)
                │
       ┌────────┴─────────────────────────┐
       ▼                                  ▼
  [Slow Air Path]                    [Fast Torque Path]
  • Valvetronic III Lift (HUBEV)     • MBT Ignition Advance (ZWGRU)
  • Electronic Throttle (DK)         • Per-Cyl Knock Retard (FADC)
  • Dual VANOS Phasing (WNWSE/A)     • Fuel Cut (DFCO / Redline)
  • TwinScroll EWG Boost (PLSOL)
       │
       ▼
  Cylinder Air Charge (VE, rl, MAP) ──► Direct Injection Fuel Mass (LAMFA, WL_ECT, STFT/LTFT, Wall-Wetting)
```

Why separate the **Slow Air Path** from the **Fast Torque Path**? Because changing intake manifold pressure or spooling a turbocharger takes 100–400 ms, whereas retarding spark timing by 15° or cutting one injector takes **one combustion event (~10 ms at 3000 RPM)**. When the ZF 8HP automatic transmission requests a 100 Nm torque reduction for a 60 ms upshift, the DME keeps the turbo spooled on the air path and briefly pulls ignition timing on the fast path—giving instant, crisp shifts with zero turbo lag afterward.

### The 7 Closed-Loop Control Laws (`src/control.rs`)

`run_control_step(s: &SensorState)` executes all seven N20B20O0 control loops in deterministic fixed-point integer math every tick, maintaining three persistent DSPR BSS integrators (`IDLE_ECC_INT_X1000 = 1500`, `BOOST_INT_X10000 = 0`, `LAMBDA_STFT_X10000 = 10000`):

1. **Loop 1 — Idle Speed Target (`nsol_w`) & Valvetronic III Idle PI:**
   - Warm target is `760.0 RPM` (`7600`). Below `60.0 °C` ECT (`ect_c_x10 < 600`), cold-idle target ramps linearly up to `1100.0 RPM`: `7600 + ((600 - ect_c_x10) * 3400) / 600`.
   - At idle (`pedal_x100 < 200`, i.e., `< 2.00%`), the throttle plate closes (`throttle_x100 = 0`) and **Valvetronic III governs idle airflow** via a PI controller on `err_rpm_x10 = idle_rpm_x10 - s.rpm_x10`:
     - Integrator (`0..18.0°`): `IDLE_ECC_INT_X1000 = clamp_i32(IDLE_ECC_INT_X1000 + (err_rpm_x10 * 6) / 100, 0, 18000)`
     - Proportional (`±3.0°`): `ecc_p = clamp_i32((err_rpm_x10 * 3) / 10, -3000, 3000)`
     - Target eccentric angle (`0..20.0°`): `ecc_target_x100 = clamp_i32((new_int + ecc_p) / 10, 0, 2000)`
2. **Loop 2 — Torque Coordinator, Load Throttle & Valvetronic Lift:**
   - Above 2% pedal, throttle opens `20°..90°` (`2000 + (7000 * ped) / 10000`), and Valvetronic eccentric shaft tracks a piecewise curve (`4.5°..14.0°` part-load for `ped < 65%`, `12.0°..64.0°` WOT), mapping linearly to `0.30..9.90 mm` valve lift (`hubev_soll_um = 300 + (ecc_target_x100 * 9600) / 6400`).
   - Indicated torque spans `~25 Nm` idle → `~140 Nm` part-load → `~350 Nm` WOT (`RAM_MKIST_W` @ `0xC000_15EC`, `0.5 Nm/LSB`), while relative air load `rel_load_x10 = clamp_i32((s.map_hpa_x10 * 100) / 1150, 100, 2000)` spans `~18%` idle to `~175%` WOT.
3. **Loop 3 — Dual VANOS (Intake & Exhaust Phasing):**
   - Idle: Intake `-15.0°`, Exhaust `+12.0°` (minimal overlap for stable idle combustion).
   - Load: Intake advances up to `+25.0°`, Exhaust retards to `-8.0°`, driven by neutral-centered feedforward plus `0.4×` proportional position error trim (`vanos_in_ff + ((tgt - act) * 4) / 10`).
4. **Loop 4 — TwinScroll Turbo EWG Boost PI:**
   - Idle: `BOOST_INT_X10000 = 0`, `wg_duty = 0` (wastegate wide open, target `1015.0 hPa`).
   - Load: `boost_target_hpa_x10 = 10132 + (14500 * ped) / 10000` (`~1520 hPa` part-load → `~2463 hPa` WOT). PI loop integrates `(berr_x10 * 8) / 100` clamped to `4000..9200` and adds `(berr_x10 * 3) / 100`, clamping final EWG duty to `0..9500` (`0..95.0%`).
5. **Loop 5 — 200-Bar HPFP Rail Pressure Target:**
   - `5.0 MPa` (`5000 kPa`) at idle → `14.0–16.0 MPa` part-load → `20.0 MPa` (`20000 kPa`) at WOT, written to `RAM_PRSOLL_W` (`0xC000_14EE`, `0.0005 MPa/LSB` = `rail_kpa * 2`).
6. **Loop 6 — Closed-Loop Wideband Lambda & STFT PI:**
   - Targets `λ = 1.0000` (`10000`) at idle/cruise and enriches to `λ = 0.8500` (`8500`) at WOT (`ped >= 85%`).
   - Integrates `LAMBDA_STFT_X10000 += (lambda_act - lambda_tgt) / 20` clamped to `0.8000..1.2500` (`RAM_FR_W` @ `0xC000_16AE`, `1/32768` scaling).
   - Computes per-cylinder fuel mass `fuel_mg_x100 = ((1200 + (6300 * ped) / 10000) * stft) / lambda` (`~12 mg/str` idle, `~38 mg/str` part-load, `~75 mg/str` WOT) and mirrors it to `RAM_MKHS_CYL1..4` and `RAM_MKHS_MAIN1..4` (`0.02119478 mg/str/LSB` via `(fuel_mg_x100 * 4718) / 10000`).
7. **Loop 7 — Ignition Timing, Coil Dwell, and Auxiliaries (EWP, OPV, EVAP):**
   - Schedules spark (`18.0°` idle → `12.0°` WOT), voltage-compensated dwell (`2700 + ((14000 - vbat_mv) * 150) / 1000`, `1800..4500 µs`), fuel-enable (`kl15 && 30 < rpm <= 6800`), electric water pump (`RAM_NEWPSOLL`), variable oil-pump pressure valve (`RAM_TVPOEL_W`), and EVAP purge valve (`RAM_TATEOUT_W`).

### Bosch MEVD17.2.9 Output RAM Mirror & 30 Hardware Timer SFR Writes

Every step of `run_control_step()` updates both the Bosch RAM telemetry mirror (for UDS/OBD scan tools) and **30 real TC1797 timer SFRs**, then packs the 64-byte `RustActuatorOut` struct at **`0xD001_C800`**:

| Hardware Block / DSPR | Address Range | Count | Contents |
|---|---|---|---|
| `GPTA0` Fuel/Ign/MSV | `0xF000_1908..1928` | 9 writes | 4× `inj_ticks` (`fuel_mg_x100 * 12`), 4× `ign_ticks` (`dwell_us * 90`), 1× HPFP MSV (`rail_kpa * 4`) |
| `GPTA1` Mechatronics | `0xF000_2108..2110` | 3 writes | `throttle_x100`, `abs(vvt_duty_x10000)`, `wg_duty_x10000` |
| `LTCA2` Aux PWM | `0xF000_2A00..2A18` | 7 writes | VANOS IN/EX, EWP, OPV, EVAP purge, rad fan (`ewp / 2`), LPFP (`6500` or `0`) |
| `GPTA0` Crank-Sync Inj | `0xF000_1AA0..1AB0` | 5 writes | 4× staggered crank-angle injection timers (`+180/+360/+540/+720`), `spark_x100` |
| `GPTA0` Crank-Sync Ign | `0xF000_1B60..1B74` | 6 writes | 4× staggered dwell/spark compare timers, `inj_ticks + 5`, `hubev_soll_um` |
| `RustActuatorOut` | `0xD001_C800..C83F` | 16× `i32` | `throttle`, `vvt_duty`, `wg_duty`, `vanos_in/ex`, `lambda`, `rail_kpa`, `spark`, `fuel_on`, `ewp`, `opv`, `purge`, `idle_rpm`, `ecc_tgt`, `boost_tgt`, `step_num` |

#### Bosch MEVD17.2.9 Live Output RAM Scaling Reference (`src/control.rs` & `src/regs.rs`)

When a diagnostic scan tool reads UDS `0x22` Data Identifiers (DIDs), it reads these exact Bosch PSPR/DSPR addresses. Every scaling factor below is exact to the LSB:

| Bosch Symbol | Address | Type | Physical Scaling / LSB | Exact Encoding in `run_control_step()` |
|---|---|---|---|---|
| `RAM_NSOL_W` | `0xC000_1438` | `u16` | `0.25 rpm/LSB` | `(idle_rpm_x10 * 4) / 10` |
| `RAM_WDKS_W` | `0xC000_1376` | `u16` | `0.00152588 %/LSB` | `(wdks_pct_x100 * 65535) / 10000` |
| `RAM_HUBEV_SOLL` | `0xC000_1388` | `u16` | `0.001 mm/LSB` | `hubev_soll_um` (`300..9900`) |
| `RAM_EXWINKS_W` | `0xD000_2D4E` | `u16` | `0.1 deg/LSB` | `ecc_target_x100 / 10` |
| `RAM_WNWSE_W` / `WNWSA_W` | `0xC000_1816` / `1804` | `i16` | `1/128 deg/LSB` | `(vanos_tgt_x100 * 128) / 100` |
| `RAM_PSOLLDR_W` | `0xC000_1360` | `u16` | `0.0390625 hPa/LSB` | `(boost_target_hpa_x10 * 256) / 100` |
| `RAM_ELWGPOSRI_W` | `0xC000_1134` | `u16` | `0.001 mm/LSB` | `18000 - (wg_duty_x10000 * 16000) / 10000` |
| `RAM_PRSOLL_W` | `0xC000_14EE` | `u16` | `0.0005 MPa/LSB` | `rail_kpa * 2` |
| `RAM_MKHS_CYL1..4` | `0xD000_2D8C..2D9E` | `u16` | `0.02119478 mg/str/LSB` | `(fuel_mg_x100 * 4718) / 10000` |
| `RAM_LAMSONS_W` | `0xC000_0ACC` | `u16` | `1/4096 λ/LSB` | `(lambda_x10000 * 4096) / 10000` |
| `RAM_FR_W` | `0xC000_16AE` | `u16` | `1/32768 factor/LSB` | `(stft_x10000 * 32768) / 10000` |
| `RAM_ZWOUT` / `ZWIST` | `0xD000_12CA` / `12C3` | `i8` | `0.75 deg/LSB` | `(spark_x100 * 4 + 150) / 300` |
| `RAM_SZOUT_W` | `0xC000_1B16` | `u16` | `0.0032 ms/LSB` | `(dwell_us * 10) / 32` |
| `RAM_MKIST_W` | `0xC000_15EC` | `i16` | `0.5 Nm/LSB` | `(mkist_nm_x10 * 2) / 10` |
| `RAM_RL` / `RAM_RML` | `0xD000_12A6` / `C000_2415` | `u8` | `0.75%` / `0.390625%` | `(rel_load_x10 * 4) / 30`, `(rel_load_x10 * 256) / 1000` |
| `RAM_NEWPSOLL` | `0xC000_2205` | `u8` | `0..255` duty | `(ewp_x10000 * 255) / 10000` |
| `RAM_TVPOEL_W` / `TATEOUT_W` | `0xC000_15DA` / `1956` | `u16` | `1/65535` duty | `(duty_x10000 * 65535) / 10000` |

---

## 6.2 Pure-Integer Bilinear 2D/3D Map Interpolation (`src/calmaps.rs`)

Closed-form algebraic equations are ideal for control-loop scaffolding, but real engines have nonlinear volumetric resonances, knock islands, and turbo compressor efficiency maps. Bosch stores engine physics as **2D curves (`KL` / Kennlinie)** and **3D surface maps (`KF` / Kennfeld)** evaluated via pure-integer fixed-point interpolation—zero IEEE-754 FPU stalls, zero NaN/Inf traps, and bit-exact determinism.

### Q8 Axis Bracketing (`axis_bracket_q8_ptr`)

Given an unsigned coordinate `x` and a monotonically increasing `u16` axis of length `n`:
1. **End-Clamping:** If `x <= axis[0]`, return `(0, 0)`. If `x >= axis[n - 1]`, return `(n - 2, 256)`. Never extrapolate outside a calibration table!
2. **Bracket Search:** Find `i` such that `axis[i] <= x < axis[i + 1]`.
3. **Q8 Fractional Position (`0..256`):** Compute the normalized distance inside the cell with round-to-nearest bias:
   $$f = \left\lfloor \frac{(x - x_0) \cdot 256 + \lfloor (x_1 - x_0) / 2 \rfloor}{x_1 - x_0} \right\rfloor \in [0, 256]$$

### 2D Linear & 3D Bilinear Primitives (`interp_2d_u16`, `interp_3d_u16`, `interp_3d_i16`)

- **2D Linear (`interp_2d_u16`):**
  $$z = \big((256 - f_x)\, z_0 + f_x\, z_1 + 128\big) \gg 8$$
- **3D 4-Corner Bilinear (`interp_3d_u16` & `interp_3d_i16`):** For row-major table `table[iy * nx + ix]`, fetch the four surrounding cell corners `z00`, `z10`, `z01`, `z11` and compute the four Q16 area weights:
  $$w_{00} = (256 - f_x)(256 - f_y), \quad w_{10} = f_x(256 - f_y), \quad w_{01} = (256 - f_x)f_y, \quad w_{11} = f_x f_y$$
  Since $w_{00} + w_{10} + w_{01} + w_{11} = 256^2 = 65536$:
  - **Unsigned (`u16`):** `acc = w00*z00 + w10*z10 + w01*z01 + w11*z11`, result = `(acc + 32768) >> 16`.
  - **Signed (`i16`):** Same `acc` in `i32`, with symmetric rounding `round = if acc >= 0 { 32768 } else { -32768 }`, result = `(acc + round) / 65536`.

**Overflow-Free 32-Bit Proof:** For `u16`, the maximum possible weighted sum is $65536 \times 65535 = 4{,}294{,}901{,}760$. Adding the rounding bias `32768` gives $4{,}294{,}934{,}528 < 2^{32} - 1 = 4{,}294{,}967{,}295$. Overflow in 32-bit unsigned arithmetic is **mathematically impossible** for any `u16` map! For signed `i16` maps (spark `-40..+380`, VANOS `-700..+550`), $|acc| < 5 \times 10^7 \ll 2^{31}-1$, leaving >40× headroom in `i32`.

### Worked Hand-Calculation (`MAP_ZWGRU_12X10` at 2250 RPM, 125.0% Load)

Let's trace `interp_3d_i16(2250, 1250, AXIS_RPM_12, AXIS_LOAD_10, MAP_ZWGRU_12X10, 12, 10)` by hand:
1. **X-axis (`RPM = 2250`):** Brackets `AXIS_RPM_12[4] = 2000` and `AXIS_RPM_12[5] = 2500` → `ix = 4`, `dx = 500`, `fx = ((250 * 256) + 250) / 500 = 128` (exact midpoint `0.50`).
2. **Y-axis (`Load = 1250`):** Brackets `AXIS_LOAD_10[6] = 1150` and `AXIS_LOAD_10[7] = 1350` → `iy = 6`, `dy = 200`, `fy = ((100 * 256) + 100) / 200 = 128` (exact midpoint `0.50`).
3. **4 Corners from `MAP_ZWGRU_12X10`:**
   - `z00` (2000 rpm, 115%): `145` (`14.5°`) &nbsp;|&nbsp; `z10` (2500 rpm, 115%): `165` (`16.5°`)
   - `z01` (2000 rpm, 135%): `110` (`11.0°`) &nbsp;|&nbsp; `z11` (2500 rpm, 135%): `130` (`13.0°`)
4. **Weights & Sum:** `w00 = w10 = w01 = w11 = 128 * 128 = 16384`.
   `acc = 16384 * (145 + 165 + 110 + 130) = 16384 * 550 = 9_011_200`.
5. **Rounded Output:** `(9_011_200 + 32768) / 65536 = 138` → **`13.8° BTDC`** (exact average `13.75°` rounded to nearest `0.1°`).

---

## 6.3 All 8 Complete N20B20O0 Calibration Maps & `"N20C"` CAL-Flash Override

`src/calmaps.rs` embeds all **8 complete BMW N20B20O0 (245 hp TwinScroll Turbo, 98 RON)** calibration tables in `.rodata`, sharing 8 monotonic axes:

| Axis Constant | Length | Breakpoints & Units |
|---|---|---|
| `AXIS_RPM_12` | 12 | `600, 900, 1200, 1600, 2000, 2500, 3000, 3500, 4200, 5000, 6000, 7000` (rpm) |
| `AXIS_MAP_10` | 10 | `30, 50, 70, 90, 110, 130, 155, 180, 205, 230` (kPa abs) |
| `AXIS_LOAD_10` | 10 | `100, 250, 400, 550, 750, 950, 1150, 1350, 1550, 1800` (`10.0..180.0%` ×10) |
| `AXIS_PEDAL_10` | 10 | `0, 100, 200, 300, 400, 550, 700, 800, 900, 1000` (`0.0..100.0%` ×10) |
| `AXIS_RPM_10` | 10 | `600, 1000, 1500, 2000, 2500, 3200, 4000, 5000, 6000, 7000` (rpm) |
| `AXIS_LOAD_8` | 8 | `100, 250, 400, 600, 850, 1100, 1400, 1800` (`10.0..180.0%` ×10) |
| `AXIS_ECT_8` | 8 | `200, 300, 400, 600, 800, 1000, 1150, 1500` (`ect_c_x10 + 400` → `-20..+110 °C`) |
| `AXIS_VBAT_8` | 8 | `8000, 9500, 10500, 11500, 12500, 13800, 14800, 16000` (mV = `8.0..16.0 V`) |

### Engineering Reference for All 8 N20B20O0 Calibration Maps

| # | Map Name | Symbol & Shape | Axes (`X × Y`) | Type & Scaling | Physical Range & Key Operating Points |
|---|---|---|---|---|---|
| 1 | **Volumetric Efficiency** | `MAP_VE_12X10` (12×10) | `RPM × MAP` | `u16` (×1000) | `550..1120` (`55.0%..112.0%`). Idle 30 kPa/600 rpm = `550`; peaks at **`1120` (`112.0%`)** at `3500 rpm / 230 kPa` where TwinScroll scavenging + VANOS overlap supercharge cylinder filling. |
| 2 | **Base MBT Spark Advance** | `MAP_ZWGRU_12X10` (12×10) | `RPM × Load` | `i16` (`0.1°` BTDC) | `-40..+380` (`-4.0°..+38.0°`). Light-load cruise (10–25% load, 3000–6000 rpm) runs `36.0–38.0°` BTDC; WOT (180% load) drops to `6.0–16.0°` BTDC (and `-4.0°` ATDC at 600 rpm/180% lugging). |
| 3 | **Target Lambda** | `MAP_LAMFA_12X10` (12×10) | `RPM × Load` | `u16` (×1000) | `820..1000` (`λ = 0.820..1.000`). Holds stoichiometric `1.000` through 75% load for 3-way catalyst conversion, transitions at 95–135% load, and enriches to **`0.820`** at 180% load / 6000–7000 rpm for charge cooling. |
| 4 | **Target Boost Pressure** | `MAP_PLSOL_12X10` (12×10) | `RPM × Pedal` | `u16` (`kPa` abs) | `100..215 kPa`. Flat `100 kPa` through 20% pedal; peaks at **`215 kPa` (~16.7 psi gauge)** across the `2000..4200 rpm` midrange torque plateau at 100% pedal, tapering to `185 kPa` at `7000 rpm`. |
| 5 | **Valvetronic III Lift** | `MAP_HUBEV_10X8` (10×8) | `RPM × Load` | `u16` (`0.01 mm`) | `45..990` (`0.45..9.90 mm`). Starts at `0.45 mm` at 600 rpm / 10% load, ramps smoothly through cruise (`3.0–6.7 mm`), and saturates at full **`9.90 mm`** lift above 110% load. |
| 6a | **Intake VANOS Phasing** | `MAP_WNWSE_10X8` (10×8) | `RPM × Load` | `i16` (`0.1°`) | `-150..+450` (`-15.0°..+45.0°`). Retarded `-15.0°` at idle; advances to **`+45.0°`** at 2000–2500 rpm / 180% WOT for maximum TwinScroll low-end torque and scavenging. |
| 6b | **Exhaust VANOS Phasing** | `MAP_WNWSA_10X8` (10×8) | `RPM × Load` | `i16` (`0.1°`) | `-240..+285` (`-24.0°..+28.5°`). Pulls `-24.0°` at 40% cruise load for internal EGR (cutting pumping loss & NOx); swings positive to **`+28.5°`** at 3200 rpm WOT for optimal turbine blowdown energy. |
| 7 | **Cold-Start Enrichment** | `MAP_WL_ECT_8` (8×1) | `ECT + 400` | `u16` (×1000) | Exact table: `[1650, 1480, 1340, 1180, 1080, 1030, 1000, 1000]` across `-20, -10, 0, +20, +40, +60, +75, +110 °C`. |
| 8 | **Coil Dwell vs. Vbat** | `MAP_SZOUT_8` (8×1) | `Vbat (mV)` | `u16` (`µs`) | Exact table: `[4400, 4100, 3850, 3600, 3400, 3200, 2950, 2700]` across `8.0, 9.5, 10.5, 11.5, 12.5, 13.8, 14.8, 16.0 V`, hard-clamped `<= 4500 µs`. |

#### Complete N20B20O0 3D Calibration Surfaces (Selected Key Maps from `src/calmaps.rs`)

**1. `MAP_ZWGRU_12X10` — Base MBT Ignition Advance (`0.1°` BTDC, `RPM × Load`):**

| Load \ RPM | 600 | 900 | 1200 | 1600 | 2000 | 2500 | 3000 | 3500 | 4200 | 5000 | 6000 | 7000 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **10%** | `100` | `140` | `200` | `260` | `310` | `340` | `360` | `370` | `375` | `380` | `380` | `375` |
| **40%** | `85` | `125` | `185` | `250` | `310` | `340` | `350` | `355` | `355` | `360` | `360` | `355` |
| **75%** | `50` | `85` | `135` | `185` | `230` | `255` | `265` | `270` | `275` | `280` | `285` | `285` |
| **115%** | `10` | `35` | `70` | `105` | `145` | `165` | `180` | `190` | `200` | `210` | `220` | `225` |
| **155%** | `-25` | `-5` | `20` | `50` | `80` | `105` | `120` | `130` | `140` | `155` | `170` | `180` |
| **180%** | `-40` | `-20` | `5` | `30` | `60` | `85` | `100` | `110` | `120` | `135` | `150` | `160` |

**2. `MAP_LAMFA_12X10` — Target Lambda (`×1000`, `RPM × Load`; rows 10%..75% are all `1000`):**

| Load \ RPM | 600 | 900 | 1200 | 1600 | 2000 | 2500 | 3000 | 3500 | 4200 | 5000 | 6000 | 7000 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **95%** | `1000` | `1000` | `1000` | `1000` | `1000` | `1000` | `1000` | `1000` | `990` | `980` | `970` | `960` |
| **115%** | `960` | `960` | `955` | `950` | `945` | `940` | `935` | `930` | `920` | `910` | `900` | `890` |
| **135%** | `910` | `905` | `900` | `895` | `890` | `885` | `880` | `875` | `870` | `865` | `855` | `850` |
| **155%** | `870` | `865` | `860` | `855` | `850` | `848` | `845` | `842` | `838` | `835` | `830` | `825` |
| **180%** | `850` | `845` | `840` | `838` | `835` | `832` | `830` | `828` | `825` | `822` | `820` | `820` |

**3. `MAP_PLSOL_12X10` — Target Boost Pressure (`kPa` abs, `RPM × Pedal`; rows 0%..20% are all `100`):**

| Pedal \ RPM | 600 | 900 | 1200 | 1600 | 2000 | 2500 | 3000 | 3500 | 4200 | 5000 | 6000 | 7000 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **40%** | `100` | `100` | `104` | `112` | `118` | `122` | `125` | `125` | `122` | `118` | `112` | `105` |
| **55%** | `100` | `105` | `115` | `130` | `142` | `148` | `150` | `150` | `148` | `142` | `132` | `122` |
| **70%** | `100` | `110` | `128` | `152` | `168` | `175` | `178` | `178` | `175` | `168` | `155` | `142` |
| **80%** | `100` | `115` | `138` | `170` | `188` | `195` | `198` | `198` | `195` | `188` | `172` | `158` |
| **90%** | `100` | `120` | `148` | `185` | `205` | `208` | `210` | `210` | `208` | `202` | `186` | `172` |
| **100%** | `100` | `125` | `155` | `198` | `215` | `215` | `215` | `215` | `215` | `212` | `195` | `185` |

**4. `MAP_VE_12X10` — Volumetric Efficiency (`×1000`, `RPM × MAP`, selected pressure rows):**

| MAP \ RPM | 600 | 900 | 1200 | 1600 | 2000 | 2500 | 3000 | 3500 | 4200 | 5000 | 6000 | 7000 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **30 kPa** | `550` | `580` | `610` | `640` | `660` | `680` | `690` | `700` | `695` | `680` | `660` | `630` |
| **90 kPa** | `755` | `790` | `825` | `860` | `885` | `905` | `920` | `925` | `920` | `905` | `880` | `845` |
| **155 kPa** | `820` | `870` | `925` | `975` | `1015` | `1045` | `1060` | `1065` | `1055` | `1030` | `990` | `945` |
| **230 kPa** | `830` | `890` | `955` | `1015` | `1065` | `1100` | `1115` | `1120` | `1110` | `1080` | `1030` | `975` |

**5. `MAP_HUBEV_10X8` — Valvetronic III Lift (`0.01 mm`, `RPM × Load`, selected load rows):**

| Load \ RPM | 600 | 1000 | 1500 | 2000 | 2500 | 3200 | 4000 | 5000 | 6000 | 7000 |
|---|---|---|---|---|---|---|---|---|---|---|
| **10%** | `45` | `50` | `55` | `65` | `80` | `95` | `115` | `135` | `160` | `185` |
| **40%** | `140` | `175` | `215` | `255` | `300` | `355` | `410` | `470` | `530` | `580` |
| **85%** | `520` | `590` | `665` | `740` | `810` | `875` | `930` | `965` | `990` | `990` |
| **140%** | `950` | `980` | `990` | `990` | `990` | `990` | `990` | `990` | `990` | `990` |

**6. `MAP_WNWSE_10X8` (Intake) & `MAP_WNWSA_10X8` (Exhaust) — Dual VANOS (`0.1°`, selected load rows):**

| Map / Load | 600 | 1000 | 1500 | 2000 | 2500 | 3200 | 4000 | 5000 | 6000 | 7000 |
|---|---|---|---|---|---|---|---|---|---|---|
| **IN 10%** | `-150` | `-140` | `-120` | `-100` | `-80` | `-60` | `-40` | `-20` | `0` | `0` |
| **IN 85%** | `100` | `180` | `260` | `320` | `350` | `360` | `340` | `290` | `230` | `170` |
| **IN 180%** | `220` | `320` | `410` | `450` | `450` | `430` | `380` | `300` | `220` | `140` |
| **EX 40%** | `-60` | `-120` | `-180` | `-220` | `-240` | `-230` | `-200` | `-150` | `-100` | `-50` |
| **EX 180%** | `100` | `160` | `220` | `260` | `280` | `285` | `275` | `255` | `225` | `195` |

### Knock Retard Subtraction, `CalMapSnapshot` (`0xD001_CC00`), and `"N20C"` Override

After looking up `base_spark_deg_x10` from `MAP_ZWGRU_12X10`, `rust_calmaps_eval()` reads the active cylinder's `FADC` knock retard from `KnockState` (`0xD001_CB00 + OFF_RETARD0 + (cyl - 1) * 4`) and checks `OFF_SENSOR_FAULT_FLAGS`. If a knock sensor is open/shorted (`fault_flags != 0`), firmware enforces a minimum **`KNOCK_FAULT_FAILSAFE_X10 = 60` (`6.0°` retard)** before computing `eff_spark_deg_x10 = base_spark_deg_x10 - knock_retard_x10`.

All 11 evaluated outputs are published to **`CalMapSnapshot` at DSPR `0xD001_CC00`** (44 bytes):

```
0xD001_CC00 (+0x00): ve_x1000             // 550..1120
0xD001_CC04 (+0x04): base_spark_deg_x10   // i32 (-40..+380)
0xD001_CC08 (+0x08): eff_spark_deg_x10    // i32 (base - knock_retard)
0xD001_CC0C (+0x0C): lambda_target_x1000  // 820..1000
0xD001_CC10 (+0x10): boost_target_kpa     // 100..215
0xD001_CC14 (+0x14): vvt_lift_mm_x100     // 45..990
0xD001_CC18 (+0x18): vanos_in_deg_x10     // i32 (-150..+450)
0xD001_CC1C (+0x1C): vanos_ex_deg_x10     // i32 (-240..+285)
0xD001_CC20 (+0x20): warmup_mult_x1000    // 1000..1650
0xD001_CC24 (+0x24): dwell_vbat_us        // <= 4500 us
0xD001_CC28 (+0x28): cal_override_active  // 1 if "N20C" flash override active
```

In production tuning, calibrators reflash *only* the calibration sector (`swfl_00001ce7`) without recompiling application code. `rust_calmaps_eval()` checks **`ADDR_CAL_FLASH_HDR = 0x801F_F000`** on every call:

| Offset | Field | Validation Rule |
|---|---|---|
| `+0x00` | `magic` | Must equal `0x4E32_3043` (`"N20C"`) |
| `+0x04` | `version` | Descriptor format version |
| `+0x08` | `map_mask` | Bitmask: `bit0=VE, 1=ZWGRU, 2=LAMFA, 3=PLSOL, 4=HUBEV, 5=WNWSE, 6=WNWSA, 7=WL_ECT, 8=SZOUT` |
| `+0x0C..+0x2C` | 9× `u32` table pointers | Each pointer must satisfy `0x8018_0000 <= ptr <= 0x801F_FE00` (`valid_cal_ptr`) |

If the flash header is blank (`0xFFFF_FFFF`) or any pointer is out of bounds, `select_u16_ptr()` / `select_i16_ptr()` transparently falls back to the compiled-in `.rodata` map—making partial or corrupted tune flashes non-bricking by construction.

---

## 6.4 Transient Air-Charge, Wall-Wetting, DFCO, and Thermal/Turbo Protection (`src/thermal_transient.rs`)

Steady-state maps only describe an engine held at constant RPM and load. Mash the throttle from 10% to 90% in 80 ms, or lift off at 5,500 RPM under 1.9 bar boost, and transient fluid and thermal dynamics dominate. `rust_transient_step(rpm_x4, load_pct_x10, pedal_pct_x10, ect_c_x10, boost_kpa)` models eight dynamic physics phenomena every tick and publishes them to **`ThermalTransientState` at DSPR `0xD001_B900`** (128 bytes).

### First-Order Integer Lag Filter (`lag_step_u32`)

Thermal masses (exhaust manifold, turbine housing, ceramic catalyst) and fuel puddles obey first-order differential equations $\tau \frac{dy}{dt} + y = y_{\text{target}}$. In integer math, naive `(tgt - cur) / div` stalls permanently when `|tgt - cur| < div`. Our ceiling-rounded `lag_step_u32(cur, tgt, div)` guarantees **at least 1 LSB of movement** whenever `cur != tgt`:

```rust
let step = (diff + div - 1) / div; // ceiling division -> zero steady-state quantization stall
```

### 1. Deceleration Fuel Cut-Off (`DFCO`) with 1500/1200 RPM Hysteresis

When the driver lifts completely off the pedal (`pedal_pct_x10 == 0`) on a warm engine (`ect_c_x10 >= 550`, i.e., `>= 55.0 °C`), cutting fuel saves gas, increases engine braking, and cools the turbine housing. To prevent chattering near idle, `DFCO` uses a 300 RPM hysteresis band:
- **Engage:** `rpm >= 1500` (`DFCO_ENGAGE_RPM`) → `dfco = 1` (`FLAG_DFCO`, bit 0).
- **Resume fuel:** `rpm <= 1200` (`DFCO_RESUME_RPM`) OR `pedal_pct_x10 > 0` OR `ect < 55.0 °C` → `dfco = 0`.

### 2. Intake Wall-Wetting Puddle Model & Tip-In Enrichment (`1.00–1.35×`)

Even in direct-injected engines, a fraction of sprayed fuel coats the cylinder walls, piston crown, and intake valves as a thin liquid **wall-film puddle** (`wall_film_mg_x100`).
- **Equilibrium Puddle:** Scales with load (`wall_film_eq = load_pct_x10 * 3`) and tracks via `lag_step_u32(wall_film, wall_film_eq, 3)`.
- **DFCO Evaporation:** During fuel cut (`dfco != 0`), hot airflow rapidly strips the puddle: `wall_film = (wall_film * 3) / 4` per step.
- **Tip-In Transient Enrichment:** When load jumps faster than `+2.0%` per step (`d_load = load_pct_x10 - prev_load > 20`), liquid fuel is stolen to rebuild the thicker high-load puddle, causing a dangerous lean stumble unless we inject extra fuel:
  ```rust
  tip_in_enrich = clamp_u32(1000 + (d_load * 3) / 8, 1000, 1350); // 1.000x .. 1.350x
  ```
  *Worked example:* A sharp tip-in from `30.0%` (`300`) to `110.0%` (`1100`) gives `d_load = 800`, `enrich_add = (800 * 3) / 8 = 300`, yielding `tip_in_enrich = 1300` (**`1.30×` transient fuel multiplier**).

### 3. Compressor Surge Diverter / BOV

When the driver slams the throttle shut (`prev_pedal >= pedal_pct_x10 + 300`, a `>= 30.0%` pedal drop) while the turbo is pressurized (`boost_kpa > 135` kPa abs), high-pressure charge air rebounds violently backward through the compressor wheel (**compressor surge**), stressing the turbo shaft thrust bearing. `rust_transient_step()` immediately asserts `diverter_valve_open = 1` (`FLAG_SURGE_DIVERTER`, bit 3) to recirculate boost back to the compressor inlet.

### 4. Modeled EGT, Catalyst Core Temp, Component Protection & Thermal Derate

Production N20 engines do not carry an expensive K-type thermocouple in the turbine inlet; instead, the DME runs a real-time **virtual EGT & catalyst thermal observer**:

- **Steady-State EGT Target (`250..1050 °C`):**
  - During DFCO: `250 °C` (`EGT_MIN_C`).
  - Under fire: `clamp_u32(260 + (rpm / 16) + (load_pct_x10 / 2) + ((rpm * load_pct_x10) / 80_000), 250, 1050)`.
  - Filtered via `lag_step_u32(cur_egt, egt_target, 8)` (`250..1080 °C`).
- **Catalyst Core Temperature (`200..1050 °C`):** Trails `egt_est - 40 °C` with a slower thermal mass (`lag_step_u32(cur_cat, cat_target, 12)`).
- **Component-Protection Enrichment (`EGT > 920 °C`):** Above `920 °C` (`EGT_COMP_PROT_C`), firmware forces **`comp_prot_lam = 780` (`λ = 0.78`)** (`FLAG_COMP_PROT_ENRICH`, bit 1) so latent heat of fuel vaporization cools the exhaust gas before it melts the TwinScroll turbine blades or catalyst monolith.
- **Thermal Torque Derate (`EGT > 980 °C` OR `ECT > 112.0 °C`):** Sets **`thermal_tq_lim = 60` (60% max torque)** (`FLAG_THERMAL_DERATE`, bit 2) and logs **Bosch `DFC 1274` → BMW DTC `0x10A108`** (*Engine Over-Temperature / Cooling Component Protection*).

### 5. `KFK` Map Thermostat, Radiator Fan PWM, and Turbo Overspeed Cut

- **Map Thermostat (`KFK`) Heater PWM (`0..1000`):** The N20 thermostat combines a 105 °C wax element with an embedded electric heater so the DME can run hot (`105–108 °C`) at light cruise for low friction, then snap open to `80–85 °C` before full-load heat soak hits:
  - Cold (`ect < 75.0 °C` and no derate): `0` (0%).
  - Cruise: `200` (20%).
  - High load (`>= 100.0%`), hot exhaust (`egt > 900 °C`), or `ect >= 102.0 °C`: `900` (90%).
  - Thermal derate or `ect >= 108.0 °C`: `950` (95%).
- **Closed-Loop Radiator Fan PWM (`0..1000`):** `0%` below `88.0 °C`, linear ramp `((ect - 880) * 1000) / 170` across `88.0..105.0 °C`, and `1000` (`100%`) at `>= 105.0 °C` or during thermal derate.
- **Turbocharger Overspeed Cutoff:** When `rpm >= 5500` AND `boost_kpa >= 225`, turbine shaft speed approaches its ~200,000 RPM burst limit. `rust_transient_step()` sets `turbo_overspeed_cut = 1` (`FLAG_TURBO_OVERSPEED`, bit 4), snaps the wastegate open, and logs **Bosch `DFC 361` → BMW DTC `0x120408`** (*Charging Pressure Control: Switch-off as consequence / Turbo Overspeed*).

### `ThermalTransientState` DSPR Layout (`0xD001_B900`, 128 bytes)

| Offset | Field | Units / Range |
|---|---|---|
| `+0x00` | `wall_film_mg_x100` | Intake/cylinder wall-film fuel puddle mass ×100 |
| `+0x04` | `tip_in_enrich_x1000` | `1000..1350` (`1.00..1.35×` transient enrichment) |
| `+0x08` | `dfco_active` | `0` or `1` (`FLAG_DFCO` = bit 0) |
| `+0x0C` / `+0x10` | `egt_est_c`, `cat_temp_c` | `250..1080 °C`, `200..1050 °C` |
| `+0x14` / `+0x18` | `comp_prot_lambda_x1000`, `thermal_tq_limit_pct` | `1000` → `780` (`>920 °C`); `100%` → `60%` (`>980 °C` / `>112 °C`) |
| `+0x1C` / `+0x20` | `kfk_thermostat_pwm`, `rad_fan_pwm` | `0..1000` |
| `+0x24` / `+0x28` | `diverter_valve_open`, `turbo_overspeed_cut` | `0` or `1` (`bit 3`, `bit 4`) |
| `+0x2C` / `+0x30` | `prev_load_x10`, `prev_pedal_x10` | Previous-step state for derivative detection |

#### Worked Thermal & Protection Scenario Trace (`rust_transient_step`)

Suppose the N20 pulls hard up an Autobahn grade at **6,000 RPM (`rpm_x4 = 24000`), `160.0%` load (`1600`), `100%` pedal (`1000`), `106.0 °C` ECT (`1060`), and `225 kPa` boost** starting from `cur_egt = 910 °C`:

1. **Steady-State EGT Target:** `260 + (6000/16) + (1600/2) + (6000*1600/80000) = 260 + 375 + 800 + 120 = 1555` → clamped to **`1050 °C`**.
2. **Lag Step (`div = 8`):** `step = (1050 - 910 + 7) / 8 = 18 °C` → `egt_est = 928 °C`.
3. **Component Protection Fires:** Because `928 > 920 °C`, `comp_prot_lam` switches immediately from `1000` to **`780` (`λ = 0.78`)** (`FLAG_COMP_PROT_ENRICH`, bit 1).
4. **KFK Thermostat & Rad Fan:** `ect >= 102.0 °C` and `egt > 900 °C` → `kfk_pwm = 900` (90% heater); `ect >= 105.0 °C` → `rad_fan_pwm = 1000` (100% fan).
5. **Turbo Overspeed Fires:** Because `rpm (6000) >= 5500` AND `boost_kpa (225) >= 225`, `turbo_overspeed = 1` (`FLAG_TURBO_OVERSPEED`, bit 4), snapping the EWG open and reporting **`DFC 361` → BMW DTC `0x120408`**.
6. **Three Steps Later (`egt_est > 980 °C`):** `thermal_derate` trips → `thermal_tq_lim = 60` (60% max torque), `kfk_pwm` steps to `950`, and firmware logs **`DFC 1274` → BMW DTC `0x10A108`**.

If the driver then lifts completely off the throttle (`pedal = 0`, `prev_pedal = 1000`, `boost_kpa = 225`):
- `boost_kpa > 135` AND `1000 >= 0 + 300` → **`diverter_valve_open = 1`** (`FLAG_SURGE_DIVERTER`, bit 3) immediately vents boost to stop compressor surge.
- `pedal == 0 && ect >= 55.0 °C && rpm >= 1500` → **`dfco_active = 1`** (`FLAG_DFCO`, bit 0), cutting fuel, dropping `egt_target` to `250 °C`, and evaporating `wall_film` by `25%` per step (`wall_film * 3 / 4`).

---

## 6.5 Long-Term Adaptations & `DFLASH` `"NVM1"` Persistence (`src/adaptations.rs`)

No two N20 engines leave the factory identically—injector flow rates vary ±3%, vacuum hoses age, throttle springs settle, and drivers switch between 91 AKI and 98 RON gasoline. Without **long-term adaptations**, the closed-loop controllers would have to re-discover the same steady-state error after every key cycle.

### `AdaptationState` DSPR Layout (`0xD001_B800`, 128 bytes)

| Offset | Field | Range / Default | Role |
|---|---|---|---|
| `+0x00` | `stft_x1000: i32` | `-250..+250` (`±25.0%`) | Fast short-term lambda fuel trim |
| `+0x04` | `ltft_add_x1000: i32` | `-250..+250` (`±25.0%`) | Idle **additive** LTFT (`rpm < 1100 && load < 30.0%`) |
| `+0x08` | `ltft_mult_x1000: i32` | `-250..+250` (`±25.0%`) | Part-load **multiplicative** LTFT (`rpm >= 1100 && load >= 30.0%`) |
| `+0x0C` | `octane_trim_deg_x10: i32` | `-60..+20` (`-6.0..+2.0°`) | Global knock-learned octane timing offset |
| `+0x10..+0x14` | `vvt_min_mv`, `vvt_max_mv` | `450 mV`, `4550 mV` | Learned Valvetronic III mechanical end-stops |
| `+0x18..+0x1C` | `dk_min_mv`, `dk_max_mv` | `520 mV`, `4480 mV` | Learned Electronic Throttle (`DK`) mechanical end-stops |
| `+0x20..+0x2C` | `ima_trim_x1000[4]: [i32; 4]` | `-50..+50` (`±5.0%`) | Per-cylinder HDEV5 injector IMA flow compensation |
| `+0x30..+0x38` | `nvm_save_count`, `nvm_valid`, `nvm_crc32` | `u32` | DFLASH persistence metadata & IEEE CRC-32 |
| `+0x3C..+0x40` | `lean_fault_active`, `rich_fault_active` | `0` or `1` | Mixture limit diagnostic latches |

### Fuel Trim Learning (`STFT` → `LTFT_add` / `LTFT_mult`) & Lean/Rich DTCs

Why split long-term fuel trim into **additive (idle)** and **multiplicative (part-load)** buckets? Physics! A cracked PCV vacuum hose admits a constant grams-per-second unmetered air leak—huge at idle (additive offset), negligible at WOT. A drifting MAF sensor or weak fuel pump causes a percentage scaling error across all airflows (multiplicative factor).

In `rust_adapt_fuel_step(lambda_meas_x1000, lambda_tgt_x1000, rpm_x4, load_pct_x10)`:
1. Compute `err = lambda_meas - lambda_tgt` (positive = lean → add fuel; negative = rich → subtract fuel).
2. Update `stft = clamp_i32(stft + err / 4, -250, 250)`.
3. Whenever `|stft| >= 20` (`±2.0%`), bleed `stft / 20` into `ltft_add` (idle zone: `rpm_x4 < 4400 && load_pct_x10 < 300`) or `ltft_mult` (part-load zone: `rpm_x4 >= 4400 && load_pct_x10 >= 300`).
4. **Mixture Limit Faults (`LTFT_FAULT_THRESH = 200` = `±20.0%`):**
   - `ltft_add >= 200 || ltft_mult >= 200` → sets `lean_fault_active = 1` and logs **Bosch `DFC 947` → BMW DTC `0x118001`** (*Mixture too lean / OBD P0171*).
   - `ltft_add <= -200 || ltft_mult <= -200` → sets `rich_fault_active = 1` and logs **Bosch `DFC 948` → BMW DTC `0x118002`** (*Mixture too rich / OBD P0172*).
5. Returns total active fuel trim `stft + active_ltft`.

#### Worked Idle Vacuum-Leak Learning Trace

Suppose a cracked PCV hose at idle (`rpm = 800`, `rpm_x4 = 3200 < 4400`, `load = 18.0%` = `180 < 300`) pulls measured lambda lean to **`1.160`** (`1160`) against target **`1.000`** (`1000`):
- **Step 1:** `err = +160`, `stft_delta = 160 / 4 = +40` → `stft = +40` (`+4.0%`). Since `|stft| >= 20`, `ltft_step = 40 / 20 = +2` → `ltft_add = +2` (`+0.2%`).
- **Sustained Leak:** As `stft` saturates toward `+250` (`+25.0%`), `ltft_add` climbs by `+12` (`+1.2%`) per adaptation tick. Once `ltft_add >= 200` (`+20.0%`), `lean_fault_active` latches to `1` and `dsm::rust_dsm_report(947, 1)` records BMW DTC **`0x118001`**.
- **Key-Off / Key-On Persistence:** Calling `rust_nvm_save()` writes `ltft_add`, `lean_fault_active`, and `dfc_ids[0] = 947` to `DFLASH` `0xAF00_E000` with a fresh IEEE CRC-32. After power loss, `rust_nvm_load()` verifies `"NVM1"` and CRC-32, restores `ltft_add` so the next cold start does not stall from the leak, and replays `DFC 947` into DFES so `0x118001` remains readable over UDS `0x19 02 FF`.

### Knock-Learned Octane Adaptation, IMA Codes, and UDS Reset

- **Octane Trim (`rust_adapt_octane_step`, `-6.0°..+2.0°`):** If `max_knock_retard_deg_x10 >= 30` (`>= 3.0°`), the DME concludes low-octane fuel is in the tank and steps `octane_trim_deg_x10` down by **`-5` (`-0.5°`)** per event (clamped to `-60` = `-6.0°`). When knock vanishes (`max_knock_retard == 0`), it slowly recovers **`+1` (`+0.1°`)** toward `+1.0°` (`OCTANE_RECOVER_TARGET = 10`).
- **HDEV5 Injector IMA Coding (`rust_adapt_set_ima`):** Every Bosch HDEV5 injector is flow-tested at the factory and laser-etched with a calibration code. Storing `ima_trim_x1000[cyl - 1]` (clamped `-50..+50`, i.e., `±5.0%`) compensates cylinder-to-cylinder flow tolerances immediately on first fire.
- **Adaptation Reset (`rust_adapt_reset`):** Zeroes all trims/IMA/fault latches and restores factory default VVT (`450 / 4550 mV`) and DK (`520 / 4480 mV`) end-stops. Triggered over diagnostics by **UDS RoutineControl `0x31 01 F0 07`**.

### `DFLASH` `"NVM1"` Non-Volatile Persistence & Unrolled IEEE CRC-32 (`0xAF00_E000`)

The TC1797 provides **64 KB of Data Flash (`DFLASH`)** starting at `0xAF00_0000` (with the EWS4 immobilizer ISN at `0xAF00_0000` and our **128-byte NVM adaptation block at `0xAF00_E000..0xAF00_E07F`**). Because DSPR RAM loses power when KL15/KL30R sleeps, `rust_nvm_save()` serializes all learned adaptations **plus up to 8 active DFES DFC IDs** into `0xAF00_E000` on key-off:

| Offset | Field | Size | Description |
|---|---|---|---|
| `+0x00` | `magic` | 4 B | `0x4E56_4D31` (`"NVM1"`) |
| `+0x04` | `version` | 4 B | `1` |
| `+0x08` | `save_count` | 4 B | Monotonic key-off write counter |
| `+0x0C..+0x40` | Serialized `AdaptationState` | 56 B | `stft`, `ltft_add`, `ltft_mult`, `octane_trim`, `vvt_min/max`, `dk_min/max`, `ima[0..3]`, `lean_fault`, `rich_fault` |
| `+0x44` | `dtc_count` | 4 B | Number of persisted active faults (`0..8`) |
| `+0x48..+0x67` | `dfc_ids[8]` | 32 B | Active DFES slot IDs (`DSPR_SLOT_FLAGS_LO & 0x08 != 0`), zero-padded |
| `+0x68..+0x7B` | `reserved` | 20 B | Zeroed prior to CRC calculation |
| `+0x7C` | `crc32` | 4 B | IEEE 802.3 CRC-32 (`0xEDB8_8320`) over bytes `0x00..0x7B` (124 B) |

Notice a subtle bare-metal compiler detail in `crc32_update_byte()` (`src/adaptations.rs`): all 8 bit-shifts of the IEEE 802.3 polynomial (`0xEDB8_8320`) are **manually unrolled** using branchless mask arithmetic:

```rust
crc = (crc >> 1) ^ (0xEDB8_8320 & (crc & 1).wrapping_neg()); // repeated 8x
```

Because `(crc & 1).wrapping_neg()` evaluates to `0xFFFF_FFFF` when LSB is `1` and `0x0000_0000` when LSB is `0`, the TriCore pipeline executes all 8 rounds with zero branch mispredictions and prevents LLVM from emitting a 1 KB `.crctable` lookup array in flash.

On the next key-on boot, `rust_nvm_load()` verifies three invariants:
1. `magic == 0x4E56_4D31` (`"NVM1"`) AND `version == 1`.
2. `crc32_mem(0xAF00_E000, 0x7C) == stored_crc` (catches battery disconnect mid-write or flash bit rot).
3. If valid, restores every `AdaptationState` field into `0xD001_B800` and **replays all persisted `dfc_ids[0..dtc_count]`** (`1..1326`) back into DFES via `dsm::rust_dsm_report(dfc_id, 1)` so stored DTCs survive key-off/key-on cycles. If blank or corrupt, returns `0` and leaves `nvm_valid = 0` so the DME cleanly boots with factory defaults.

---

## 6.6 End-to-End Integration Walkthrough (One 10 ms Tick)

To see how Chapters 5 and 6 lock together in a real DME main loop, trace a single 10 ms tick at **3000 RPM, 80% pedal, 195 kPa boost, 92 °C ECT, 13.8 V battery, Cyl 1 firing**:

1. **`rust_calmaps_eval(3000, 1400, 800, 195, 920, 13800, 1)`** interpolates `VE ≈ 1105` (`110.5%`), `ZWGRU ≈ 138` (`13.8°`), `LAMFA ≈ 862` (`λ = 0.862`), `PLSOL = 198 kPa`, `HUBEV = 990` (`9.90 mm`), `WNWSE ≈ +425` (`+42.5°`), `WNWSA ≈ +248` (`+24.8°`), `WL_ECT = 1000`, `SZOUT = 3200 µs`, and subtracts Cyl 1's `FADC` knock retard.
2. **`rust_transient_step(12000, 1400, 800, 920, 195)`** updates wall-wetting puddle, checks for tip-in enrichment (`1.00..1.35×`), advances modeled `EGT` and `cat_temp`, sets `KFK` thermostat to `900` (90% high-load pre-cooling), and confirms no DFCO, surge, thermal derate, or turbo overspeed.
3. **`rust_adapt_fuel_step(...)`** & **`rust_adapt_octane_step(...)`** refine `STFT`/`LTFT_mult` and global octane trim, logging `0x118001`/`0x118002` if long-term trims exceed `±20.0%`.
4. **`run_control_step(&sensors)`** executes all 7 closed-loop PI laws, updates Bosch RAM variables, and writes all 30 `GPTA0/1/LTCA2` hardware compare registers.
5. **`rust_mechatronics_step(...)`** & **`rust_dyno_actuators_step(...)`** enforce hard interlocks (redline, overboost `>240 kPa`, low oil, E-Stop, `<= 4500 µs` dwell) and arm `MSC0` (`0xD820_0100`) for Cyl 1's HDEV5 65 V injection pulse.
6. **`rust_cy320_qa_exchange(...)`** & **`rust_cy320_poll_power_stages(...)`** prove CPU liveness to the CY320 over `SSC0_TB` and isolate any open/shorted cylinder before the next combustion event.

---

## 6.7 Bench Verification Checklist for Chapter 6

Before deploying a custom N20B20O0 control build to a live engine or dyno cell, verify these six deterministic invariants on a bench simulator or HIL rig:

1. **Bilinear Boundary Clamping:** Evaluate `rust_calmaps_eval()` at extreme out-of-range inputs (`rpm = 0`, `rpm = 9000`, `map = 10`, `map = 350`, `vbat = 6000`). Confirm zero panics, zero integer wrap, clean clamping to table edges, and `dwell_vbat_us <= 4500`.
2. **CAL-Flash Override & Safe Fallback:** Write `"N20C"` (`0x4E32_3043`) + valid pointer inside `0x8018_0000..0x801F_FE00` at `0x801F_F000`, verify `cal_override_active == 1` and custom cell value returned; then corrupt the pointer to `0x0000_0000` and verify seamless fallback to `.rodata`.
3. **DFCO Hysteresis:** At `ect = 800`, `pedal = 0`: confirm `dfco_active == 1` at `1500 rpm`, stays `1` at `1350 rpm`, and clears to `0` at `1200 rpm`.
4. **Thermal & Turbo Protection:** Drive `rust_transient_step()` at `6000 rpm`, `160%` load, `225 kPa` boost until `egt_est_c > 980 °C`. Confirm `comp_prot_lambda_x1000 == 780`, `thermal_tq_limit_pct == 60`, `turbo_overspeed_cut == 1`, and both `DFC 1274` (`0x10A108`) and `DFC 361` (`0x120408`) are logged in DFES.
5. **Lean/Rich LTFT Faults:** Feed sustained lean lambda (`1200` vs `1000`) at idle (`800 rpm`, `18%` load) into `rust_adapt_fuel_step()`. Confirm `ltft_add` crosses `+200` and logs `DFC 947` (`0x118001`). Repeat rich (`800` vs `1000`) at part-load (`2500 rpm`, `60%` load) and confirm `ltft_mult <= -200` logs `DFC 948` (`0x118002`).
6. **`DFLASH` `"NVM1"` CRC-32 Round-Trip:** Call `rust_nvm_save()`, zero DSPR `0xD001_B800`, call `rust_nvm_load()`, and verify exact restoration of all trims, IMA codes, and active DFCs; then flip 1 bit in `0xAF00_E010` and confirm `rust_nvm_load()` returns `0` (`nvm_valid == 0`).

In Chapter 7, we connect this self-contained engine brain to the rest of the BMW F-series vehicle: PT-CAN / PT-CAN2 bus arbitration, EWS4 immobilizer handshakes, UDS (`ISO 14229`) diagnostics, and OBD-II emissions monitors.
