# Chapter 4: Engine Inputs — Crank/Cam Sync, 12-Bit ADC0/1/2, CJ125 Wideband O₂, and FADC Knock DSP

> **Target Hardware:** Infineon TriCore TC1797 (`GPTA0`, `ADC0/1/2`, `FADC`, `MultiCAN`, `SSC/SPI` → Bosch `CJ125`)  
> **Reference Implementation:** `src/crank.rs`, `src/sensors.rs`, `src/knock.rs`, `src/regs.rs`  
> **Prerequisite Mental Model:** An engine ECU is a high-speed feedback control loop. Every actuator command (fuel mass, spark advance, boost target, Valvetronic lift) is only as good as the physical sensor signals entering the silicon. In this chapter we trace every signal from the physical transducer on the N20B20O0 engine block through its pull-up/divider electronics, into TC1797 hardware registers, and finally into pure-integer fixed-point Rust/C++ state variables.

---

## 4.1 60-2 Crankshaft Hall/VR Input & Dual 4-Window Camshaft Sync (`src/crank.rs`)

Before the DME can fire a single spark plug or squirt a single microgram of fuel, it must answer two questions with sub-degree precision:
1. **Where is the crankshaft right now?** (`0°..360° CA` — knows which *pair* of pistons is at Top Dead Center: `{Cyl 1, Cyl 4}` or `{Cyl 2, Cyl 3}`.)
2. **Which stroke of the 720° four-stroke cycle is each cylinder on?** (`0°..720° CA` — distinguishes Cyl 1 Compression TDC from Cyl 1 Exhaust TDC.)

![Crank & Cam Waveforms](../images/02_crank_60_2_and_cam_waveforms.svg)

### Mechanical & Electrical Physics: 60-2 Reluctor Wheel + Hall vs. VR Sensors

The BMW N20 crankshaft carries a stamped steel **60-2 trigger wheel**: 60 equally spaced tooth positions around `360°`, giving **`6.0° CA` per tooth**, with **2 consecutive teeth machined away** (`58` physical teeth + `1` missing-tooth gap). Across the missing-tooth gap, the time between consecutive rising edges spans **3 tooth periods (`18.0° CA`)** instead of 1 (`6.0° CA`).

| Sensor Technology | Signal Waveform | Low-RPM Behavior | Circuit Interface on MEVD17.2.9 |
| :--- | :--- | :--- | :--- |
| **Variable Reluctance (VR)** (older BMW M54/S54) | Bipolar AC sine wave (`±0.5 V` at cranking to `±40 V` at 6,500 RPM) | Weak amplitude near 0 RPM; requires zero-crossing hysteresis IC (e.g. MAX9926) | Differential twisted pair + adaptive threshold slicer |
| **Digital Hall-Effect** (**BMW N20B20O0**) | Clean **0 V / 5 V** digital square wave (open-collector transistor pulled up to 5 V via `~1–4.7 kΩ` inside DME) | Full 5 V amplitude down to **0 RPM** (enables Start/Stop direction sensing & instant crank sync) | Single signal wire + 5 V supply + sensor GND → RC EMI filter → Schmitt trigger → `GPTA0` input capture |

### Missing-Tooth Gap Detection Math (`> 1.5×` to `> 1.75×` Threshold)

When the engine is cranking on the starter motor at 200 RPM, compression strokes slow the crankshaft down by 15–30% between teeth, while expansion strokes speed it up. If you set the missing-tooth threshold too low (e.g. `> 1.2×`), a compression slowdown triggers a false gap. If you set it too high (e.g. `> 2.5×`), a fast acceleration across the gap could miss the real `3.0×` gap.

- **Production Noise-Margin Threshold (`> 1.75×`):** Many Bosch/automotive decoders use `dt > 1.75 * prev_dt` (integer form: `dt * 4 > prev_dt * 7`), which sits neatly centered between worst-case starter compression deceleration (`~1.35×`) and the nominal `3.0×` missing-tooth gap (`~2.4×` under rapid acceleration).
- **Pure-Integer Decoder in `src/crank.rs` (`> 1.5×`):** Our reference ISR (`rust_crank_tooth_isr`, line 89) uses zero floating-point math via cross-multiplication:

```rust
// 60-2 missing-tooth detector: dt > 1.5 * prev_dt  <=>  dt * 2 > prev_dt * 3
// (For 1.75x production noise margin, simply change to: dt * 4 > prev_dt * 7)
let is_gap = prev_dt_us > 0 && (tooth_dt_us.wrapping_mul(2) > prev_dt_us.wrapping_mul(3));
```

### Exact RPM Calculation (Normal Tooth vs. Missing Gap)

Because 1 full revolution = 60 tooth periods (`dt_us` each), the revolution period is `60 * dt_us` microseconds:

$$\text{RPM} = \frac{60\ \text{s/min} \times 1{,}000{,}000\ \mu\text{s/s}}{60 \times \Delta t_{\mu\text{s}}} = \frac{1{,}000{,}000}{\Delta t_{\mu\text{s}}}$$

In Bosch fixed-point `0.25 rpm/LSB` (`rpm_x4`), the `60` cancels cleanly:

$$\text{rpm\_x4} = \frac{4{,}000{,}000}{\Delta t_{\mu\text{s}}}$$

Across the missing-tooth gap, `tooth_dt_us` spans **3 tooth periods**, so `src/crank.rs` normalizes `norm_dt = tooth_dt_us / 3` before computing `rpm_x4 = 4_000_000 / norm_dt` and saving `prev_dt_us = norm_dt` (crucial! If you forgot to divide `prev_dt_us` by 3 on the gap tooth, the next normal tooth would compare against `3× dt`!).

### 0..720° CA Phase Decode & Firing Order `1-3-4-2`

A four-stroke engine rotates the crankshaft **twice (`720° CA`)** for every **one (`360°`)** rotation of the intake and exhaust camshafts. The N20 fits **two 4-window Hall-effect camshaft sensors** (one on the intake cam, one on the exhaust cam—also used for Dual VANOS closed-loop phase feedback). Each cam target wheel has asymmetric wide/narrow metal windows so that at the crankshaft missing-tooth gap, the intake cam Hall level is **HIGH** on revolution 0 (`0°..360°`, Cyl 1 Compression TDC) and **LOW** on revolution 1 (`360°..720°`, Cyl 4 Compression TDC).

In `rust_crank_tooth_isr(tooth_dt_us, cam_high)`:
1. **Sync State Machine:**
   - Power-on: `SYNC_NONE` (`0`).
   - First missing-tooth gap detected (`gap_count == 1`): `SYNC_CRANK_360` (`1`) — crank angle is known modulo 360°, cam phase sampled.
   - Second missing-tooth gap confirmed (`gap_count >= 2`): `SYNC_FULL_720` (`2`) — full 720° sequential fuel injection and coil-on-plug ignition enabled (`RAM_EPM_STSYNC = 8`).
2. **Crank Angle & Next Firing Cylinder (`1-3-4-2`):**

```rust
let rev_phase = if cam_high != 0 { 0 } else { 1 }; // sampled at missing-tooth gap
let angle_deg_x10 = (rev_phase * 3600) + (tooth_idx * 60); // 0..7199 (0.0..719.9 deg CA)

// BMW N20 inline-4 firing order: 1 - 3 - 4 - 2 (180 deg CA apart)
fn fire_cyl_for_angle(angle_deg_x10: u32) -> u32 {
    if angle_deg_x10 < 1800      { 1 } //   0.0 .. 179.9 deg CA
    else if angle_deg_x10 < 3600 { 3 } // 180.0 .. 359.9 deg CA
    else if angle_deg_x10 < 5400 { 4 } // 360.0 .. 539.9 deg CA
    else                         { 2 } // 540.0 .. 719.9 deg CA
}
```

### DSPR Telemetry: `CrankSyncState` (`0xD001_C900`, 40 Bytes)

| Offset | Field | Type | Range / Units |
| :--- | :--- | :--- | :--- |
| `+0x00` | `sync_state` | `u32` | `0 = SYNC_NONE`, `1 = SYNC_CRANK_360`, `2 = SYNC_FULL_720` |
| `+0x04` | `tooth_idx` | `u32` | `0..57` (`0` immediately after missing-tooth gap) |
| `+0x08` | `rev_phase` | `u32` | `0` (`0..360°`, Cyl 1 TDC) or `1` (`360..720°`, Cyl 4 TDC) |
| `+0x0C` | `angle_deg_x10` | `u32` | `0..7199` (`0.1° CA` resolution) |
| `+0x10` | `rpm_x4` | `u32` | `0.25 rpm/LSB` (`3200 = 800 RPM`, `26000 = 6500 RPM`) |
| `+0x14` | `next_fire_cyl` | `u32` | `1, 3, 4, 2` |
| `+0x18` | `gap_count` | `u32` | Cumulative missing-tooth gaps observed |
| `+0x1C` | `tooth_count` | `u32` | Cumulative crank tooth edges observed |
| `+0x20` | `prev_dt_us` | `u32` | Normalized previous single-tooth period (`µs`) |
| `+0x24` | `last_cam_high` | `u32` | Raw intake cam Hall logic level sampled at last edge |

### Worked Numerical Trace: 800 RPM Idle vs. 6,500 RPM Redline

To verify your integer arithmetic before flashing silicon, trace `rust_crank_tooth_isr()` across one normal tooth and one missing-tooth gap:

| Operating Point | Normal Tooth `dt_us` | Gap `dt_us` (`3×`) | `dt * 2 > prev * 3`? | `norm_dt = gap / 3` | `rpm_x4 = 4_000_000 / dt` | Decoded RPM |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **200 RPM Cranking** | `5,000 µs` | `15,000 µs` | `30,000 > 15,000` (**true**) | `5,000 µs` | `800` | `200.00 RPM` |
| **800 RPM Hot Idle** | `1,250 µs` | `3,750 µs` | `7,500 > 3,750` (**true**) | `1,250 µs` | `3,200` | `800.00 RPM` |
| **6,500 RPM Redline** | `154 µs` | `462 µs` | `924 > 462` (**true**) | `154 µs` | `25,974` | `6,493.5 RPM` |

### Common Crank/Cam Fault Waveforms (What You See on an Oscilloscope)

- **Dropout / Missing Pulse:** One random normal tooth fails to pull low (cracked reluctor tooth or metallic debris on Hall tip). `dt` jumps to `2.0× prev_dt`, falsely triggering `is_gap` mid-revolution and causing instant sync loss / violent misfire cut. This is why production decoders prefer the **`> 1.75×` (`dt * 4 > prev * 7`)** threshold combined with a tooth-count window guard (`tooth_idx == 57` expected).
- **Stretched Timing Chain (Cam/Crank Correlation Fault):** The 4-window intake/exhaust cam edges drift `> ±8° CA` late relative to crank `tooth_idx = 0` when VANOS is at `0°` home. The DME logs a cam/crank correlation DTC and disables VANOS advance.
- **Open-Circuit Hall Sensor:** Signal line sits permanently pinned at `+5.0 V` via the DME's internal pull-up resistor (`tooth_count` freezes).

### Limp-Home Cam-Only Synchronization (Dead Crank Sensor Survival)

What happens if the crankshaft Hall sensor fails open-circuit on the highway? The DME detects **cam edges arriving with zero crank edges** for `> 180°` of cam rotation and enters **Cam-Only Limp-Home Sync**:
- The DME promotes the **4-window Intake Camshaft Hall sensor** (4 rising + 4 falling edges per `720° CA` = `90° CA` average spacing) to primary timebase, interpolating angle between cam edges using the last measured cam angular velocity.
- Because the timing chain has slight torsional lash and VANOS shifts the cam up to `70° CA`, the DME **locks both VANOS phasers to their mechanical home pins (`0°` duty)**, caps engine speed at **`~3,500–4,000 RPM`**, cuts turbo boost (wastegate open), and retards ignition timing by a conservative safety margin so the driver can safely limp off the freeway.
- Starting from a dead stop in cam-only mode takes **3–5 seconds of extended cranking** while the decoder identifies the unique asymmetric cam window pattern.

---

## 4.2 12-Bit `ADC0/1/2` Analog Inputs & Signal Conditioning (`src/sensors.rs`)

The TC1797 integrates **three independent 12-bit Successive Approximation Register (SAR) ADC kernels** (`ADC0`, `ADC1`, `ADC2`) sharing a precision **`V_AREF = 5.000 V`** reference rail generated by the Bosch `CY320` PMIC.

![Analog Sensors & CY320](../images/06_analog_sensors_and_cy320_spi.svg)

### TC1797 `ADC0/1/2` Silicon Init & Triple-Bank Averaging

In `adc_hw_init()` (`src/sensors.rs` lines 88–102), all three ADC banks are configured identically for 12-bit resolution (`0..4095` counts) with hardware startup calibration:

| Bank | Base Address | `GLOBCTR` (`+0x10`) | `GLOBCFG` (`+0x14`) | `CHCTR0..15` (`+0x100`) | `RESR0..15` (`+0x180`) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **`ADC0`** | `0xF010_1000` | `0x0000_030F` (`ANON=3`, 12-bit) | `0x0000_0001` (cal enable) | `ch & 0xF` (16 channels) | 12-bit result `& 0xFFF` |
| **`ADC1`** | `0xF010_1400` | `0x0000_030F` (`ANON=3`, 12-bit) | `0x0000_0001` (cal enable) | `ch & 0xF` (16 channels) | 12-bit result `& 0xFFF` |
| **`ADC2`** | `0xF010_1800` | `0x0000_030F` (`ANON=3`, 12-bit) | `0x0000_0001` (cal enable) | `ch & 0xF` (16 channels) | 12-bit result `& 0xFFF` |

In `acquire_sensors()`, reading each channel across all three banks and averaging `adc0[ch] = (r0 + r1 + r2) / 3` suppresses single-sample switching noise from the nearby HDEV5 65 V injector boost converter and provides built-in bank-to-bank cross-check redundancy.

### Ratiometric Linear Conversion (`adc12_to_linear`)

Most automotive pressure and position sensors are **ratiometric**: they are powered from the same `5.000 V` `V_AREF` that supplies the TC1797 ADC. If `V_AREF` drifts by `+1%` (`5.05 V`), both the sensor output voltage and the ADC full-scale reference rise by `+1%`, so the 12-bit count **cancels the power-supply error completely**:

$$V_{\text{mV}} = \frac{\text{ADC}_{12} \times 5000}{4095}, \qquad y = y_{\min} + \frac{\text{clamp}(V_{\text{mV}},\ V_{\min},\ V_{\max}) - V_{\min}}{V_{\max} - V_{\min}} \times (y_{\max} - y_{\min})$$

Notice the universal automotive **`0.5 V .. 4.5 V` active band**! Sensors intentionally never use `0.00–0.25 V` or `4.75–5.00 V` during normal operation so that **short-to-GND (`< 0.25 V`, ADC `< 205`)** and **open-circuit / short-to-5V (`> 4.75 V`, ADC `> 3890`)** are instantaneously detectable in one integer comparison.

---

### Complete N20B20O0 Analog Sensor Reference

#### 1. Hot-Film Mass Air Flow Sensor (`MAF` / `HFM`)
- **Physics & Circuit:** Heated platinum film resistor bridge held at constant `ΔT` above intake air temperature (`TANS`). Higher air mass flow cools the film faster, requiring more bridge current. Modern Bosch HFM7 sensors on the N20 output either a **digital frequency signal (`1.5 kHz` at 0 kg/h to `~11 kHz` at 650 kg/h)** captured by `GPTA0` or a conditioned `0–5 V` analog voltage (`1.0 V` at 0 kg/h → `~4.6 V` at WOT).
- **Bosch RAM:** `RAM_MSHFM_W` (`0xD000_2B14`, `u16`, `0.1 kg/h/LSB`), `RAM_4000_SEG2_MAF` (`0xC000_1A8A`).
- **Normal vs. Fault:** Idle `~8–12 kg/h` (`80–120` raw), WOT at 6,000 RPM `~550–650 kg/h`. Fault: `0 Hz` / `< 0.2 V` (open/short) → DME falls back to Speed-Density (`MAP + IAT + RPM + Valvetronic lift`).

#### 2. Intake Manifold Absolute Pressure (`MAP` — `adc0[2]`)
- **Circuit:** Piezoresistive Wheatstone bridge + internal ASIC, 3-pin (`5 V`, `GND`, `SIG`), `10 kΩ` pull-down / RC filter (`1 kΩ + 10 nF`) at DME input.
- **Transfer Equation (`src/sensors.rs` line 147):** `0.50 V → 100.0 hPa` (`10 kPa`), `4.50 V → 2500.0 hPa` (`250 kPa` abs = `~1.5 bar` boost):
  $$P_{\text{MAP}}\ [\text{hPa}] = 100 + \frac{V_{\text{mV}} - 500}{4000} \times 2400$$
- **Bosch RAM:** `RAM_PS_W` (`0xD000_2D36`, `0.0390625 hPa/LSB` → `raw = map_hpa_x10 * 256 / 100`).
- **Normal vs. Fault:** Key-On Engine-Off (KOEO) = `~1013 hPa` (`~2.02 V`); Valvetronic idle = `~950–980 hPa` (near atmospheric—unlike a throttled engine at 350 hPa, because Valvetronic throttles with the intake valves!); WOT = `~2100–2250 hPa` (`~3.8–4.1 V`). Fault: `< 0.25 V` or `> 4.75 V`, or KOEO mismatch vs. Baro `> 150 hPa`.

#### 3. Charge-Pipe Boost / Temperature Sensor (`TMAP` — `adc0[3]`) & Barometric Sensor (`adc0[13]`)
- **TMAP (`adc0[3]`):** Mounted in the charge pipe *upstream* of the throttle body (after the intercooler). Shares the exact `0.50–4.50 V → 100–2500 hPa` transfer curve as `MAP` (`RAM_PVD_W` `0xC000_0B74`, `0.078125 hPa/LSB` → `raw = boost_hpa_x10 * 128 / 100`), plus an integrated NTC thermistor (`IAT` on `adc0[1]`).
- **Barometric (`adc0[13]`):** Soldered directly onto the MEVD17.2.9 PCB inside the sealed DME housing (vented via Gore-Tex membrane). `0.50–4.50 V → 500.0–1150.0 hPa` (`RAM_PU_W` `0xC000_0B6A`). Sea level `1013 hPa ≈ 3.66 V`; 2,500 m mountain pass `750 hPa ≈ 2.04 V`.

#### 4. High-Pressure Fuel Rail Sensor (`HPFP Rail` — `adc0[4]`)
- **Circuit:** Stainless-steel diaphragm strain-gauge sensor threaded into the aluminum GDI fuel rail (`5 V`, `GND`, `SIG`). Rated to **250 bar** (`25,000 kPa`), operating range **50–200 bar** (`5.0–20.0 MPa`).
- **Transfer Equation (`src/sensors.rs` line 149):** `0.50 V → 0 kPa` (`0 bar`), `4.50 V → 25,000 kPa` (`250 bar`):
  $$P_{\text{rail}}\ [\text{kPa}] = \frac{V_{\text{mV}} - 500}{4000} \times 25{,}000 \qquad \left(1\ \text{bar} = 100\ \text{kPa} = 16\ \text{mV}\right)$$
- **Bosch RAM:** `RAM_PRIST_W` (`0xC000_1204`, `0.0005 MPa/LSB` = `0.5 kPa/LSB` → `raw = rail_kpa * 2`).
- **Normal vs. Fault:** KOEO (LPFP primed) `~5 bar` (`0.58 V`); hot idle `50 bar` (`1.30 V`); WOT `180–200 bar` (`3.38–3.70 V`). Fault: `< 0.30 V` or `> 4.70 V` → DME de-energizes HPFP MSV (drops rail to 5 bar LPFP pressure) and limits torque.

#### 5. Dual Accelerator Pedal Position (`Pedal1 / Pedal2` — `adc0[5]`)
- **Circuit (ASIL-D Redundancy):** Two independent contactless Hall sensors inside the pedal module, powered by **separate 5 V rails** from the `CY320` PMIC so a single regulator failure cannot command Unintended Acceleration:
  - **Pedal1 (`APP1`, `adc0[5]`):** `0.75 V` (released, `0%`) → `4.20 V` (floor, `100%`) (`src/sensors.rs` line 150).
  - **Pedal2 (`APP2`):** Exact **half-slope** `0.375 V` (`0%`) → `2.10 V` (`100%`), so at every valid pedal angle:
    $$V_{\text{APP1}} \approx 2.0 \times V_{\text{APP2}} \quad (\text{tolerance } \pm 150\ \text{mV})$$
- **Bosch RAM:** `RAM_WPED_W` (`0xC000_1160`, `100 / 65535 %/LSB`), `RAM_UPWG1_W` (`0xD000_2BE0`, `5 V / 4096` per LSB).
- **Fault:** If `|V_APP1 - 2 * V_APP2| > 150 mV`, DME immediately forces **Safe Idle / Limp Mode** (`~1,200 RPM` ceiling) and sets a dual-pedal plausibility DTC.

#### 6. Dual Electronic Throttle Body (`TPS1 / TPS2` — `adc0[7]`)
- **Circuit (Complementary Redundancy):** Two opposing-slope Hall/potentiometer tracks on the throttle shaft:
  - **TPS1 (`adc0[7]`):** `0.50 V` (`0%` closed) → `4.50 V` (`100%` WOT) (`src/sensors.rs` line 151).
  - **TPS2:** `4.50 V` (`0%` closed) → `0.50 V` (`100%` WOT).
  - **Plausibility Invariant:** $V_{\text{TPS1}} + V_{\text{TPS2}} = 5.00\ \text{V} \pm 0.20\ \text{V}$.
- **Bosch RAM:** `RAM_WDKBA_W` (`0xD000_2B02`, `i16`, `100 / 4096 %/LSB`).
- **Normal vs. Fault:** Mechanical limp-home spring rests at `~6–8%` (`~0.78 V` TPS1, `~4.22 V` TPS2). During normal Valvetronic operation, the throttle stays nearly wide open (`~85–95%`) to minimize pumping losses, closing only during Valvetronic fault or crankcase vacuum regeneration.

#### 7. NTC Thermistors: Coolant (`ECT` `adc0[0]`), Intake Air (`IAT` `adc0[1]`), Oil (`Oil` `adc0[10]`)
- **Circuit:** Every Bosch NTC thermistor (`R_{25} = 2500\ \Omega`, $\beta = 3450\ \text{K}$) forms a simple **voltage divider** with a precision **`R_{\text{pullup}} = 1000\ \Omega` (`±0.1%`)** resistor tied to `5.000 V` inside the DME:

```
  +5.000 V (V_AREF)
       |
     [ R_pullup = 1000 Ohm ]
       |
       +---------> V_ADC (to TC1797 ADC0/1/2 + 100 nF anti-alias cap)
       |
     [ R_NTC(T) ]   (Resistance drops exponentially as temperature rises!)
       |
      GND (Sensor Ground)
```

- **Steinhart-Hart / Beta Physics Equation:**
  $$R_{\text{NTC}}(T) = R_{25} \cdot \exp\!\left(\beta \left(\frac{1}{T_{\text{K}}} - \frac{1}{298.15}\right)\right), \qquad V_{\text{ADC}} = 5.000 \cdot \frac{R_{\text{NTC}}(T)}{R_{\text{pullup}} + R_{\text{NTC}}(T)}, \qquad \text{ADC}_{12} = 4095 \cdot \frac{R_{\text{NTC}}}{1000 + R_{\text{NTC}}}$$
- **Zero-Float Piecewise-Linear LUT (`NTC_TABLE` in `src/sensors.rs` lines 34–74):** Computing `ln()` in a bare-metal ISR is slow and unnecessary. Instead, `adc12_to_ntc_c_x10()` interpolates linearly between 13 exact precomputed points (error `< 0.3°C` across `-40°C..+140°C`):

| `ADC12` Count | `V_ADC` (V) | `R_NTC` (Ω) | Temp (`°C`) | `temp_c_x10` | `RAM_TMOT` (`u8`) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| `4031` | `4.922 V` | `62,980 Ω` | `-40.0 °C` | `-400` | `11` |
| `3596` | `4.391 V` | `7,206 Ω` | `0.0 °C` | `0` | `64` |
| `3083` | `3.764 V` | `3,046 Ω` | `+20.0 °C` | `200` | `91` |
| `2414` | `2.948 V` | `1,436 Ω` | `+40.0 °C` | `400` | `117` |
| `1196` | `1.460 V` | `413 Ω` | `+80.0 °C` | `800` | `171` |
| `981` | `1.198 V` | `315 Ω` | `+90.0 °C` | `900` | `184` |
| `659` | `0.805 V` | `192 Ω` | `+110.0 °C` | `1100` | `211` |
| `372` | `0.454 V` | `100 Ω` | `+140.0 °C` | `1400` | `251` |

- **Bosch RAM Scaling:** `RAM_TMOT` (`0xC000_1C4E`), `RAM_TANS` (`0xC000_1D26`), `RAM_TOEL_W` (`0xC000_15D6`) use `0.75 °C/LSB - 48 °C` (`raw = ((temp_c_x10 + 480) * 4 + 15) / 30`).
- **Worked Integer LUT Example (`ADC = 1400`):**
  1. Scan `NTC_TABLE`: `1400` falls between `(a_hi = 1743, t_lo = 600)` (`60.0°C`) and `(a_lo = 1196, t_hi = 800)` (`80.0°C`).
  2. `span = 1743 - 1196 = 547`.
  3. `temp_c_x10 = 600 + ((1743 - 1400) * (800 - 600)) / 547 = 600 + (343 * 200) / 547 = 600 + 125 = 725` (**`72.5 °C`**).
  4. Compare with exact floating-point Beta equation: `R_NTC = 1000 * 1400 / (4095 - 1400) = 519.5 Ω` → `T = 72.4 °C` (**0.1 °C error**, zero floats!).
- **Fault Waveforms:** Unplugged connector (open circuit) pulls `V_ADC` to **`5.00 V` (`ADC = 4095` → `-40°C`)**; pinched wire to chassis pulls `V_ADC` to **`0.00 V` (`ADC = 0` → `+140°C`)**. In either fault, DME substitutes a modeled default (`90°C` ECT, `40°C` IAT) and commands the electric radiator fan to 100%.

### Normal vs. Fault Waveform Diagnostics (Dual Pedal, Dual TPS, HPFP Rail)

```
Dual Pedal (APP1 / APP2):                 Dual Throttle (TPS1 / TPS2):
5.0V |                                    5.0V |
4.2V |          / APP1 (2x slope)         4.5V | \ TPS2          / TPS1
     |        /                                |   \           /
2.1V |      /   / APP2 (1x slope)         2.5V |-----\-------/-----  V1 + V2 == 5.0V
0.75 |    /   /                           0.5V |       \   /
0.0V +-----------------------> Pedal%     0.0V +-----------------------> Throttle%
     0%                     100%               0%                     100%
  Fault: |V_APP1 - 2*V_APP2| > 150 mV       Fault: |V_TPS1 + V_TPS2 - 5.0V| > 200 mV
```

- **HPFP Rail Pressure Ripple Waveform:** On a healthy N20 at hot idle (`50 bar = 1.30 V`), scoping `adc0[4]` reveals a clean **3-lobe sinusoidal ripple (`±2–3 bar`, `±32–48 mV`)** synchronized to the exhaust cam lobes (20 Hz at 800 RPM). A flat 0.58 V (`5 bar`) line while cranking/idling indicates either an unenergized MSV solenoid, stuck-open pressure relief valve, or failed mechanical pump plunger.

### Monotonic `STM` Timestamp & MultiCAN RX Activity in `acquire_sensors()`

Beyond the 12-bit analog channels, `acquire_sensors()` (`src/sensors.rs` lines 105–143) captures two critical non-ADC system inputs on every control tick:

1. **90 MHz System Timer (`STM_TIM0` @ `0xF000_0210`):** Read into `SensorState.stm_ticks` and converted to milliseconds via `stm_ticks / 90_000` (`RAM_4000_SEG0_MS` @ `0xC000_0928`) for deterministic PID `dt` and OBD diagnostic frame timestamps.
2. **MultiCAN RX Message Object Scan (`0xF000_5000`, MOs `0..15`):** Scans `MOSTAT` (`+0x08`) for `RXPND | NEWDAT` (`mostat & 0x09 != 0`), reads `MODATAL` (`+0x10`) and `MODATAH` (`+0x14`), and increments `can_rx_active` to verify live PT-CAN bus heartbeats (CAS/FEM EWS4, DSC wheel speed, EGS8 transmission torque requests).
3. **Ignition Switch (`KL15`):** Sampled via `RAM_B_KL15` (`0xC000_23BF`) to distinguish Key-On wake state from after-run sleep (`KL30` permanent battery).

#### 8. Engine Oil Pressure Sensor
- **Circuit & Transfer:** Piezoresistive `0.50–4.50 V` → `0.0–10.0 bar` (`1000 kPa`) absolute/gauge pressure mounted on the oil filter housing. Works in closed loop with the map-controlled **Oil Pressure Control Valve (`OPV`, `RAM_TVPOEL_W` `0xC000_15DA`)**.
- **Normal vs. Fault:** Hot idle `1.5–2.2 bar` (`1.10–1.38 V`); high-load 4,000+ RPM `4.0–5.5 bar` (`2.10–2.70 V`). Fault (`< 0.25 V` / `> 4.75 V`): DME de-energizes the OPV solenoid (failsafe = mechanical full-pressure spring mode, ~4.5+ bar) to protect main bearings.

#### 9. Battery Voltage (`Vbat` / `KL30` — `adc0[9]`)
- **Circuit:** Protected by a series reverse-polarity diode + TVS surge clamp, stepped down by a **4:1 precision resistor divider** (`R_1 = 30\ \text{k}\Omega` top, `R_2 = 10\ \text{k}\Omega` bottom) so `0–20.0 V` battery voltage maps cleanly onto `0–5.000 V` at the ADC pin:
  $$V_{\text{bat}}\ [\text{mV}] = \text{clamp}\!\left(\frac{\text{ADC}_{12} \times 20{,}000}{4095},\ 6000,\ 18000\right)$$
- **Bosch RAM:** `RAM_UBT` (`0xC000_1924`, `0.015 V/LSB`), `RAM_UB` (`0xD000_0AA3`, `0.0942 V/LSB`), and IBS mirror `RAM_UBATT_W` (`0xC000_15A6`, `0.00025 V + 6.0 V`).
- **Normal vs. Fault:** Engine off `12.2–12.7 V` (`ADC ≈ 2500–2600`); cranking dip `9.5–10.5 V` (`ADC ≈ 1950–2150`, requires injector dead-time and coil dwell compensation!); alternator charging `14.0–14.8 V` (`ADC ≈ 2866–3030`). Overvoltage `> 16.0 V` triggers load-dump protection.

### Summary Table: All Analog Channels at a Glance

| Sensor | ADC Ch | Normal Voltage | Fault Low / High | Physical Range | Bosch RAM |
| :--- | :---: | :---: | :---: | :--- | :--- |
| **ECT** | `adc0[0]` | `0.45–4.92 V` | `< 0.15 V` / `> 4.96 V` | `-40..+140 °C` (NTC) | `RAM_TMOT` (`0xC000_1C4E`) |
| **IAT** | `adc0[1]` | `0.45–4.92 V` | `< 0.15 V` / `> 4.96 V` | `-40..+140 °C` (NTC) | `RAM_TANS` (`0xC000_1D26`) |
| **MAP** | `adc0[2]` | `0.50–4.50 V` | `< 0.25 V` / `> 4.75 V` | `100..2500 hPa` | `RAM_PS_W` (`0xD000_2D36`) |
| **TMAP (Boost)** | `adc0[3]` | `0.50–4.50 V` | `< 0.25 V` / `> 4.75 V` | `100..2500 hPa` | `RAM_PVD_W` (`0xC000_0B74`) |
| **HPFP Rail** | `adc0[4]` | `0.50–4.50 V` | `< 0.30 V` / `> 4.70 V` | `0..250 bar` (`50–200` op) | `RAM_PRIST_W` (`0xC000_1204`) |
| **Pedal 1 / 2** | `adc0[5]` | `0.75–4.20 V` (`÷2`) | `\|V1-2V2\| > 150 mV` | `0..100 %` | `RAM_WPED_W` (`0xC000_1160`) |
| **TPS 1 / 2** | `adc0[7]` | `0.50–4.50 V` (`5-V`) | `\|V1+V2-5V\| > 200 mV` | `0..100 %` | `RAM_WDKBA_W` (`0xD000_2B02`) |
| **Battery Vbat** | `adc0[9]` | `1.50–4.50 V` (`÷4`) | `< 6.0 V` / `> 16.0 V` | `6.0..18.0 V` | `RAM_UBT` (`0xC000_1924`) |
| **Oil Temp** | `adc0[10]` | `0.45–4.92 V` | `< 0.15 V` / `> 4.96 V` | `-40..+140 °C` (NTC) | `RAM_TOEL_W` (`0xC000_15D6`) |
| **Barometric** | `adc0[13]` | `0.50–4.50 V` | `< 0.25 V` / `> 4.75 V` | `500..1150 hPa` | `RAM_PU_W` (`0xC000_0B6A`) |

### Complete Fixed-Point Snapshot: `SensorState` (`src/sensors.rs`)

Every control-loop iteration calls `acquire_sensors()`, which fuses hardware `ADC0/1/2`, `FADC`, `STM_TIM0`, `MultiCAN`, and crank/cam/VVT Bosch RAM mirrors into one immutable value-type struct (`#[derive(Copy, Clone)]` — zero heap allocations, zero floats):

| Field (`SensorState`) | Type | Fixed-Point Scale | Source Peripheral / RAM Mirror |
| :--- | :---: | :--- | :--- |
| `stm_ticks` | `u32` | `11.11 ns/LSB` (`90 MHz`) | `ADDR_STM_TIM0` (`0xF000_0210`) |
| `rpm_x10` | `i32` | `0.1 rpm/LSB` | `RAM_NMOT_W` (`0xD000_2A92`, `0.25 rpm/LSB × 25 / 10`) |
| `ect_c_x10` | `i32` | `0.1 °C/LSB` | `adc0[0]` via `NTC_TABLE` → `RAM_TMOT` (`0xC000_1C4E`) |
| `iat_c_x10` | `i32` | `0.1 °C/LSB` | `adc0[1]` via `NTC_TABLE` → `RAM_TANS` (`0xC000_1D26`) |
| `oil_c_x10` | `i32` | `0.1 °C/LSB` | `adc0[10]` via `NTC_TABLE` → `RAM_TOEL_W` (`0xC000_15D6`) |
| `map_hpa_x10` | `i32` | `0.1 hPa/LSB` | `adc0[2]` (`0.5–4.5 V`) → `RAM_PS_W` (`0xD000_2D36`) |
| `boost_hpa_x10` | `i32` | `0.1 hPa/LSB` | `adc0[3]` (`0.5–4.5 V`) → `RAM_PVD_W` (`0xC000_0B74`) |
| `baro_hpa_x10` | `i32` | `0.1 hPa/LSB` | `adc0[13]` (`0.5–4.5 V`) → `RAM_PU_W` (`0xC000_0B6A`) |
| `rail_kpa` | `i32` | `1 kPa/LSB` (`0.01 bar`) | `adc0[4]` (`0.5–4.5 V`) → `RAM_PRIST_W` (`0xC000_1204`) |
| `pedal_x100` | `i32` | `0.01 %/LSB` (`0..10000`) | `adc0[5]` (`0.75–4.20 V`) → `RAM_WPED_W` (`0xC000_1160`) |
| `throttle_x100` | `i32` | `0.01 %/LSB` (`0..10000`) | `adc0[7]` (`0.5–4.5 V`) → `RAM_WDKBA_W` (`0xD000_2B02`) |
| `vbat_mv` | `i32` | `1 mV/LSB` (`6000..18000`) | `adc0[9]` (`÷4` divider) → `RAM_UBT` (`0xC000_1924`) |
| `lambda_act_x10000` | `i32` | `0.0001 λ/LSB` (`10000=1.0`) | `RAM_LAMSONI_W` (`0xD000_2B92`, `1/4096`) via `CJ125` |
| `ecc_act_x100` | `i32` | `0.01 °/LSB` | `RAM_EXWNKI_W` (`0xD000_2BC2`, Valvetronic eccentric shaft) |
| `vanos_in_act_x100` | `i32` | `0.01 °/LSB` | `RAM_WNWE_W` (`0xD000_2AA2`, `1/128 °/LSB`) |
| `vanos_ex_act_x100` | `i32` | `0.01 °/LSB` | `RAM_WNWA_W` (`0xD000_2AA0`, `1/128 °/LSB`) |
| `knock_0`, `knock_1` | `i32` | `12-bit FADC count` | `ADDR_FADC_RCH0/1` (`0xF010_0494` / `0xD4`) |
| `kl15` | `bool` | `true` = ignition on | `RAM_B_KL15` (`0xC000_23BF`) |
| `can_rx_active` | `u32` | active MOs (`0..16`) | `ADDR_MULTICAN_MO_BASE` (`0xF000_5000`) |

---

## 4.3 Bosch `CJ125` Wideband LSU 4.9 Oxygen Sensor Interface

A classic narrowband oxygen sensor acts like a 1-bit comparator: `0.1 V` if lean (`λ > 1.0`), `0.9 V` if rich (`λ < 1.0`), with a cliff at `λ = 1.0`. That is useless on a turbocharged N20 running `λ = 0.80` at full boost for piston cooling or `λ = 1.05` during stratified catalyst light-off.

The BMW N20 uses a **Bosch LSU 4.9 planar wideband sensor** driven by the dedicated **Bosch `CJ125` controller ASIC** on the MEVD17.2.9 PCB.

### Dual-Cell Electrochemical Physics (Nernst `450 mV` + Pump Current `I_p`)

Inside the LSU 4.9 ceramic element sit two yttria-stabilized zirconia ($\text{ZrO}_2$) cells separated by a tiny **diffusion chamber** exposed to exhaust gas:

1. **Nernst Concentration Cell (`V_Nernst`):** Generates an electrochemical voltage proportional to the log ratio of oxygen inside the diffusion chamber vs. an internal pumped reference. At exact stoichiometry (`λ = 1.000`), **`V_Nernst = 450 mV`**.
2. **Oxygen Pump Cell (`I_p`):** The `CJ125` runs an ultra-fast analog closed-loop controller whose sole goal is to **keep `V_Nernst` pinned at exactly `450 mV`**:
   - **Rich exhaust (`λ < 1.0`, oxygen deficit):** `V_Nernst` tries to rise above `450 mV`. The `CJ125` drives a **negative pump current `I_p < 0 mA`** (pumping $O^{2-}$ ions *into* the diffusion chamber until `V_Nernst == 450 mV`).
   - **Stoichiometric (`λ = 1.000`):** **`I_p = 0.00 mA`**.
   - **Lean exhaust (`λ > 1.0`, excess oxygen):** `V_Nernst` tries to drop below `450 mV`. The `CJ125` drives a **positive pump current `I_p > 0 mA`** (pumping $O^{2-}$ ions *out* of the chamber).

Because the diffusion barrier limits how fast exhaust gas enters, the required pump current **`I_p` is strictly monotonic with Oxygen concentration (and hence `λ`)** from `λ = 0.65` (`I_p ≈ -2.2 mA`) all the way to free air `λ = ∞` (`I_p ≈ +2.55 mA`).

### TC1797 ↔ `CJ125` Hardware Interface (SPI + Analog `UA`/`UR` + Heater PWM)

| Interface Pin | Direction | Function & Software Handling |
| :--- | :---: | :--- |
| **SPI (`SSC`)** | Bidir | 16-bit commands: `RD_IDENT` (`0x4800`, returns `0x62`/`0x63`), `RD_DIAG` (`0x7800`, `0xFF` = all OK; detects open/short on `VM`, `UN`, `IA`, `IP`), `WR_INIT1` (`0x5688` normal `8×` gain or `0x5689` `17×` gain; `0x569D` calibration mode). |
| **`UA` (Analog Out)** | `CJ125 → ADC` | Amplified voltage across the precision `61.9 Ω` shunt resistor measuring `I_p`: $V_{\text{UA}} = 1.50\ \text{V} + (I_p \cdot 61.9\ \Omega \cdot \text{Gain})$. At `λ = 1.000` (`I_p = 0`), **`V_UA = 1.500 V`**. Decoded into `RAM_LAMSONI_W` (`0xD000_2B92`, `1/4096` per LSB, so `4096 = λ 1.0000` → `lambda_act_x10000 = (lam_raw * 10000) / 4096` in `src/sensors.rs` line 168). |
| **`UR` (Analog Out)** | `CJ125 → ADC` | Measures the AC internal impedance **`R_i`** of the Nernst cell (`~300 Ω` at nominal **780 °C** operating temperature; rises to `> 10 kΩ` when cold). This gives the DME an exact ceramic thermometer without an extra thermocouple! |
| **Heater PWM** | `GPTA → FET` | Low-side `100–250 Hz` PWM driving the 12 V ceramic heater. **Critical condensation rule:** On cold start, the DME holds heater voltage at `~2 V` RMS (dew-point phase) until exhaust pipe condensation evaporates—firing full 12 V onto a wet zirconia tip causes thermal shock that cracks the ceramic! Once dry, a PI loop ramps at `0.4 V/s` to hold `R_i ≈ 300 Ω` (`780 °C`). |

### `CJ125` Startup State Machine & Pump Current (`I_p`) → Lambda (`λ`) Curve

A C++/Rust driver for the `CJ125` runs a clean 4-state startup sequencer before trusting `UA` for closed-loop fuel trims:

1. **`STATE_CALIBRATE`:** Send SPI `WR_INIT1 = 0x569D` (calibration mode). Read `UA_cal` (`~1.500 V` zero-current offset) and `UR_cal` (optimal `780 °C` target resistance reference, typically `~1.0–1.1 V`). Switch back to normal operation (`0x5688` for `8×` gain).
2. **`STATE_DEW_POINT`:** Hold heater PWM at `~2.0 V` RMS (`~15%` duty at 13.5 V) until modeled exhaust pipe temperature exceeds `100 °C` (typically 5–15 s after cold start) so liquid water droplets boil off safely.
3. **`STATE_HEATER_RAMP`:** Ramp heater RMS voltage at `+0.4 V/s` up to `8.5–12.0 V` while monitoring `UR`. As the zirconia heats past `650 °C`, `UR` drops rapidly toward `UR_cal`.
4. **`STATE_CLOSED_LOOP`:** Once `|UR - UR_cal| < 50 mV` (`R_i ≈ 300 Ω`, ceramic at `~780 °C`), switch heater to PI control (`Kp`, `Ki` holding `UR == UR_cal`) and enable closed-loop lambda fuel trimming using `UA`:

| Exhaust State | Pump Current `I_p` (mA) | `V_UA` (`8×` Gain, `61.9 Ω`) | Air-Fuel Ratio (Gasoline) | Lambda (`λ`) | `RAM_LAMSONI_W` (`×4096`) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **WOT Rich (Cooling)** | `-1.08 mA` | `0.965 V` | `11.8 : 1` | `0.80` | `3,277` |
| **Moderate Rich** | `-0.47 mA` | `1.267 V` | `13.2 : 1` | `0.90` | `3,686` |
| **Stoichiometric** | **`0.00 mA`** | **`1.500 V`** | **`14.7 : 1`** | **`1.000`** | **`4,096`** |
| **Lean Cruise** | `+0.33 mA` | `1.663 V` | `16.2 : 1` | `1.10` | `4,506` |
| **Decel Fuel Cut (Air)** | `+2.55 mA` | `2.763 V` | `∞` (Free Air) | `> 2.50` | `> 10,240` |

### `CJ125` `DIAG_REG` (`0x7800`) Fault Bit Decoding

Every 10–20 ms, the DME polls SPI `RD_DIAG (0x7800)`. A healthy sensor returns **`0xFF`** (all four 2-bit channels = `11b` OK). Each 2-bit pair reports one sensor wire (`VM` virtual ground, `UN` Nernst voltage, `IA`/`IP` pump current, `DIAHG` heater FET): `00b` = short-to-GND, `01b` = low/open-load, `11b` = normal. Any non-`0xFF` byte immediately freezes short-term and long-term fuel trims (`λ_trim = 1.000`) so a shorted O₂ wire cannot drive the engine dangerously lean.

---

## 4.4 TC1797 `FADC` (`0xF010_0400`) Crank-Window Knock DSP (`src/knock.rs`)

Engine **knock** (detonation) is not normal flame propagation—it is the violent, supersonic auto-ignition of unburned end-gas pockets under high cylinder pressure and temperature. Left unchecked on a 10:1 compression ratio, 1.2-bar turbocharged N20, severe knock will shatter ring lands or melt a piston crown in less than 3 seconds.

### Cylinder Bore Acoustic Physics: Why `6.5 kHz`?

When end-gas detonates, it excites standing acoustic pressure waves bouncing back and forth across the cylindrical combustion chamber, ringing the engine block like a struck bell. The fundamental radial `(1,0)` cavity resonance frequency follows Draper's equation:

$$f_{1,0} = \frac{\alpha_{1,0} \cdot c}{\pi \cdot B}$$

where $\alpha_{1,0} = 1.841$ (first root of the Bessel function derivative $J_1'$), $B = 84.0\ \text{mm} = 0.084\ \text{m}$ is the BMW N20 cylinder bore, and $c \approx 930\text{–}960\ \text{m/s}$ is the speed of sound in `~2,200 K` burned combustion gas:

$$f_{1,0} = \frac{1.841 \times 940\ \text{m/s}}{\pi \times 0.084\ \text{m}} \approx \mathbf{6{,}556\ \text{Hz} \approx 6.5\ \text{kHz}}$$

Two broadband **piezoelectric knock sensors** bolted to the N20 block (between Cyl 1–2 and Cyl 3–4) convert block vibration into a differential AC millivolt signal routed over shielded twisted pair directly into the TC1797 **Fast ADC (`FADC` @ `0xF010_0400`)**.

### TC1797 `FADC` Silicon Initialization (`fadc_silicon_init` in `src/knock.rs`)

Unlike the general-purpose `ADC0/1/2` (which sample slowly at ~1–10 kHz), the TC1797 **`FADC`** features integrated **differential Programmable Gain Amplifiers (PGA)**, hardware anti-aliasing, high-speed sampling (> 100 kSPS), and hardware **FIR/IIR decimation filter channels** (`CFGR2`) so the CPU receives clean bandpass-filtered energy instead of raw megabyte sample streams.

`fadc_silicon_init()` (`src/knock.rs` lines 70–79) writes the exact factory Bosch MEVD17.2.9 silicon configuration:

| Register | Address | Value Written | `ENDINIT`? | Purpose |
| :--- | :--- | :--- | :---: | :--- |
| **`FADC_CLC`** | `0xF010_0400` | `0x0000_0000` | **Yes** | Enable FADC module clock (`DISR = 0`) |
| **`FADC_FDR`** | `0xF010_040C` | `0x0000_43FF` | **Yes** | Fractional Divider Register (`DM=1` normal divider, `STEP=0x3FF` → max FADC clock) |
| **`FADC_GCR`** | `0xF010_0430` | `0x0000_1800` | No | Global Control Register: enable differential input channels & trigger gating |
| **`FADC_CFGR2`** | `0xF010_0458` | `0x0036_1885` | No | Filter Channel 2 Config: hardware bandpass/decimation tuned to **`6.5 kHz`** knock band |
| **`FADC_ACR2`** | `0xF010_041C` | `0x0000_0005` | No | Analog Control Register Ch2: differential PGA gain & input mux enable |
| **`FADC_RCH0/1`** | `0xF010_0494` / `0xD4` | *(read-only)* | No | 12-bit filtered knock result words (also mirrored to `RAM_RKRNV6_1..4`) |

### Crank-Angle Measurement Window

An engine block is mechanically noisy: valve closing, timing chain slap, and 200-bar HDEV5 injector solenoids all generate sharp spikes. To isolate real combustion knock, the DME opens the FADC integration window **only during the combustion stroke of the currently firing cylinder** (typically **`5° ATDC` to `55° ATDC`**), rejecting 85% of mechanical noise before DSP even runs.

### Per-Cylinder Knock DSP Algorithm (`rust_knock_window_process`, `src/knock.rs`)

At the end of each cylinder's crank window, the CPU calls `rust_knock_window_process(cyl, rpm_x4, raw_energy)`:

```
                 +-----------------------------------------------+
                 |  rpm_x4 < 4000 (1000 RPM)?  --Yes--> Inactive |
                 +-----------------------+-----------------------+
                                         | No
                                         v
   [ Sensor Diagnostics ]
   - rpm >= 1500 (6000) && raw_energy < 20  --> KNOCK_FAULT_OPEN_CIRCUIT (0x01)
   - raw_energy > 60000                     --> KNOCK_FAULT_SHORT_SATURATED (0x02)
   - On any fault: force >= 6.0 deg failsafe retard + BOOST CUT ACTIVE!
                                         |
                                         v (sensor OK)
   [ Adaptive Per-Cylinder EMA Noise Floor: bg_noise[cyl] ] (init 500, min 100)
   - Moderate threshold = 2.5 * bg_noise
   - Severe threshold   = 4.0 * bg_noise
       |
       +--> raw_energy >= 4.0 * bg  : SEVERE KNOCK   -> retard += 3.0 deg (max 12.0 deg), quiet=0
       +--> raw_energy >= 2.5 * bg  : MODERATE KNOCK -> retard += 1.5 deg (max 12.0 deg), quiet=0
       +--> raw_energy <  2.5 * bg  : QUIET CYCLE    -> bg = max(100, (7*bg + raw_energy) / 8)
                                                        quiet += 1
                                                        if quiet >= 8 && retard > 0:
                                                            retard -= 0.3 deg; quiet = 0
```

Look closely at three critical engineering details in `src/knock.rs`:

1. **Why per-cylinder `bg_noise[4]` instead of one global floor?** Because Cylinder 1 sits closer to the front timing chain and Cylinder 4 sits closer to the rear HPFP 3-lobe cam. Giving each cylinder its own Exponential Moving Average (`7/8 old + 1/8 new`, updated *only* on quiet cycles so knock spikes never pollute the baseline!) keeps detection sensitivity uniform across all four cylinders.
2. **Asymmetric Attack vs. Recovery:** Knock retard attacks fast (**`+1.5°`** moderate, **`+3.0°`** severe, up to **`12.0°` max**) to save the piston on the very next combustion event, but recovers slowly (**`-0.3°`** every **`8` consecutive quiet cycles**) so the engine doesn't oscillate in and out of detonation.
3. **The `>= 9.0°` EWG Boost-Cut Interlock (with Hysteresis):** If a driver puts low-octane fuel in a hot N20 and any cylinder reaches **`>= 9.0°` retard** (`BOOST_CUT_TRIGGER_X10 = 90`)—or if a knock sensor faults—retarding spark further drives Exhaust Gas Temperature (EGT) past 980 °C and melts the twin-scroll turbocharger turbine. Therefore, `rust_knock_window_process()` latches **`boost_cut_active = 1`**, commanding the Electric Wastegate (EWG) wide open to dump turbo boost. To prevent rapid chatter, hysteresis keeps `boost_cut_active = 1` until `max_retard` recovers below **`6.0°`** (`BOOST_CUT_CLEAR_X10 = 60`) and all sensor faults clear.

### Worked Multi-Cycle Trace of `rust_knock_window_process()` (Cylinder 2 at 3,500 RPM)

Trace how the DSP responds to a sudden burst of detonation on Cylinder 2 (`rpm_x4 = 14000`, initial `bg_noise[1] = 500`, `thresh_mod = 1250`, `thresh_sev = 2000`):

| Cycle | `raw_energy` | Classification | `bg_noise[1]` | `retard[1]` | `quiet[1]` | `boost_cut_active` | Action Taken |
| :---: | :---: | :--- | :---: | :---: | :---: | :---: | :--- |
| **1** | `480` | Quiet (`< 1250`) | `497` | `0.0°` | `1` | `0` | EMA `(500*7 + 480)/8 = 497` |
| **2** | `1,400` | **Moderate** (`>= 1242`) | `497` *(frozen)* | **`1.5°`** | `0` | `0` | `+1.5°` retard; `knock_count++` |
| **3** | `2,400` | **Severe** (`>= 1988`) | `497` *(frozen)* | **`4.5°`** | `0` | `0` | `+3.0°` retard (`1.5 + 3.0`) |
| **4** | `2,600` | **Severe** (`>= 1988`) | `497` *(frozen)* | **`7.5°`** | `0` | `0` | `+3.0°` retard (`4.5 + 3.0`) |
| **5** | `2,300` | **Severe** (`>= 1988`) | `497` *(frozen)* | **`10.5°`** | `0` | **`1`** | `>= 9.0°` → **EWG BOOST CUT LATCHED!** |
| **6–13** | `450` (×8) | 8× Quiet Cycles | `~466` | **`10.2°`** | `0` | **`1`** | `-0.3°` recovery; boost cut stays latched (`>= 6.0°`) |
| **…** | Quiet | After 120 quiet cycles | `~450` | **`5.7°`** | `0` | **`0`** | `< 6.0°` hysteresis cleared → boost restored! |

### DSPR Telemetry: `KnockState` (`0xD001_CB00`, 92 Bytes)

| Offset | Field (`KnockState`) | Type | Meaning / Calibration |
| :--- | :--- | :--- | :--- |
| `+0x00..+0x0C` | `bg_noise[4]` | `[u32; 4]` | Per-cylinder EMA background noise floor (init `500`, clamp `>= 100`) |
| `+0x10..+0x1C` | `last_energy[4]` | `[u32; 4]` | Most recent crank-window integrated FADC energy |
| `+0x20..+0x2C` | `retard_deg_x10[4]` | `[u32; 4]` | Individual cylinder spark retard `0..120` (`0.0°..12.0°`) |
| `+0x30..+0x3C` | `quiet_cycles[4]` | `[u32; 4]` | Consecutive knock-free cycles (`0..8`) |
| `+0x40..+0x4C` | `knock_count[4]` | `[u32; 4]` | Cumulative knock events per cylinder |
| `+0x50` | `sensor_fault_flags` | `u32` | `bit 0 = OPEN_CIRCUIT (0x01)`, `bit 1 = SHORT_SATURATED (0x02)` |
| `+0x54` | `boost_cut_active` | `u32` | `1` when `max_retard >= 9.0°` or fault; clears `< 6.0°` |
| `+0x58` | `global_retard_deg_x10` | `u32` | Max retard across cylinders (forced `>= 60` = `6.0°` on sensor fault) |

---

## 4.5 Practical Bench Simulation & Input Bring-Up Checklist

Before you ever bolt your custom DME into a real BMW N20, verify every input channel on a desk bench with a 13.8 V current-limited (`3 A`) power supply:

1. **60-2 Crank + 4-Window Cam Simulator:** Use a `$5` microcontroller (Arduino/STM32) running a timer ISR to emit a `0–5 V` 60-2 square wave (`58` pulses + `2`-pulse gap) plus an intake cam signal that alternates `HIGH`/`LOW` on each missing-tooth gap. Sweep from `200 RPM` to `6,500 RPM` and confirm `CrankSyncState` (`0xD001_C900`) transitions `0 → 1 → 2` (`SYNC_FULL_720`), `angle_deg_x10` cycles `0..7199`, and `next_fire_cyl` steps `1 → 3 → 4 → 2`.
2. **Ratiometric & NTC Potentiometer Bank:** Wire `10 kΩ` potentiometers across the DME's own `5.000 V` `V_AREF` and `Sensor GND` pins to sweep `MAP`, `TMAP`, `Rail`, `Pedal1/2`, and `TPS1/2`. Verify fault flags trigger cleanly when a wiper is turned below `0.25 V` or above `4.75 V`.
3. **NTC Thermistor Check:** Substitute a `1.0 kΩ` resistor on `ECT` (`adc0[0]`): `V_ADC` should read exactly `2.500 V` (`ADC ≈ 2048`), which interpolates inside `NTC_TABLE` between `2414` (`40°C`) and `1743` (`60°C`) to **`50.9 °C` (`509`)**.
4. **`CJ125` Dry Bench Test:** Verify SPI `RD_IDENT (0x4800)` returns `0x62`/`0x63` and `V_UA ≈ 1.500 V` in calibration mode (`0x569D`). Never power an LSU 4.9 heater at full 12 V if it is sitting in a damp exhaust or on a flammable workbench—the ceramic tip reaches **780 °C** in 15 seconds!
5. **`FADC` 6.5 kHz Knock Injection:** Feed a `6.5 kHz` `50 mVpp` sine burst (AC-coupled through `100 nF`) into the knock differential input during Cyl 2's crank window and verify `KnockState.retard_deg_x10[1]` steps `+1.5°` / `+3.0°` and latches `boost_cut_active = 1` at `>= 9.0°`.

### Reference C++17 Input Plausibility Helper (Drop-In for Custom DME)

```cpp
// Zero-float ratiometric sensor & ASIL-D dual-channel plausibility validator
struct AdcPlausibility {
    static constexpr int32_t adc_to_mv(int32_t adc12) {
        return (adc12 * 5000) / 4095;
    }

    static constexpr bool in_valid_band(int32_t mv, int32_t lo_mv = 250, int32_t hi_mv = 4750) {
        return (mv >= lo_mv) && (mv <= hi_mv);
    }

    // Dual Pedal (APP1 = 2 * APP2, +/-150 mV tolerance)
    static constexpr bool pedal_plausible(int32_t app1_adc, int32_t app2_adc) {
        const int32_t v1 = adc_to_mv(app1_adc);
        const int32_t v2 = adc_to_mv(app2_adc);
        if (!in_valid_band(v1, 400, 4600) || !in_valid_band(v2, 200, 2400)) return false;
        const int32_t diff = v1 - (2 * v2);
        return (diff >= -150) && (diff <= 150);
    }

    // Dual Throttle (TPS1 + TPS2 == 5000 mV, +/-200 mV tolerance)
    static constexpr bool tps_plausible(int32_t tps1_adc, int32_t tps2_adc) {
        const int32_t v1 = adc_to_mv(tps1_adc);
        const int32_t v2 = adc_to_mv(tps2_adc);
        if (!in_valid_band(v1) || !in_valid_band(v2)) return false;
        const int32_t sum_err = (v1 + v2) - 5000;
        return (sum_err >= -200) && (sum_err <= 200);
    }
};
```

With every engine input—crank/cam phase, 12-bit analog sensors, wideband `λ`, and 6.5 kHz knock energy—now decoded into deterministic fixed-point integer state in DSPR, we are ready in Chapter 5 to drive the high-energy actuators that turn these numbers into torque.
