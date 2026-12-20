# Chapter 7: Vehicle Buses, FlexRay, CAN, EWS4 Immobilizer & Runtime Variant Coding

An engine control unit never operates in isolation. On a BMW F30 328i (`N20B20O0`, Bosch MEVD17.2.9 on Infineon TriCore TC1797), the DME sits at the center of a distributed real-time cluster of roughly 25–40 microcontrollers. Before the DME fires a single injector or ignition coil, it must wake up on a coordinated power-management bus, prove its cryptographic identity to the body gateway (`FEM_BODY`) over a deterministic 10 Mbps FlexRay link, verify brake/gear or clutch interlocks, negotiate shift torque cuts with the ZF 8HP45 transmission (`EGS`), listen to wheel-speed and traction limits from `DSC`, feed live telemetry to the instrument cluster (`KOMBI`), and adapt its own emissions and drivetrain rules to the exact vehicle build sheet.

If you come from Java or C++ backend development, think of the car's wiring harness as a **two-tier microservices network**:
- **MultiCAN (`PT-CAN` / `PT-CAN2`, 500 kbps)** is an event-driven pub/sub message bus with hardware priority arbitration—like a tiny, wire-level Kafka topic where message IDs double as priorities and every node subscribes via silicon filters.
- **FlexRay (`ERAY`, 10 Mbps)** is a hard-real-time, time-division multiplexed (TDMA) deterministic schedule—closer to a synchronized audio/video DMA ring buffer where every ECU gets a guaranteed microsecond slot on a 5.000 ms clock.

This chapter walks through the exact TC1797 silicon drivers, bus schedules, AES-128 immobilizer protocol, start-button state machine, and runtime variant-coding engine implemented in `src/can.rs`, `src/flexray.rs`, `src/ews4.rs`, `src/chassis.rs`, and `src/variants.rs`.

---

## 7.1 BMW F30 Powertrain Network Topology

```
                          +-------------------------+
                          |        FEM_BODY         |
                          | (Front Electronic Mod.) |
                          |  Gateway / KL15 / EWS4  |
                          +-----+-------------+-----+
                                |             |
               FlexRay (10 Mbps)|             | PT-CAN (500 kbps)
               5.000 ms cycle   |             | (Node 0, MO[0..100])
               Slot 103 EWS4    |             |
                                v             v
+-------------+           +-------------------------+           +--------------+
|  DSC / ICM  |<--------->|     DME MEVD17.2.9      |<--------->|  EGS (8HP45) |
| Wheel Speed |  FlexRay  |    Infineon TC1797      |  PT-CAN   | Shift Torque |
| & Traction  |  + PT-CAN |  MultiCAN + ERAY + AES  |  / PT-CAN2| & Gear P/N   |
+-------------+           +-----+-------------+-----+           +--------------+
                                |             |
                  PT-CAN2 (500k)|             | XCP (1 Mbps, Node 2)
                  (Node 1)      |             | (Engineering Calib.)
                                v             v
                          +-----------+  +-----------+
                          | EKPS/VTG  |  |  KOMBI    |
                          | Fuel/AWD  |  |  Cluster  |
                          +-----------+  +-----------+
```

Every powertrain ECU participates in **AUTOSAR Network Management (NM)** (`0x512` from the DME, logical ECU address `0x12`) so the entire car can fall asleep cleanly (~20 mA quiescent draw) after `KL15` ignition-off and wake up in under 100 ms when the driver opens the door or presses the Start/Stop button. If a single ECU fails to stop transmitting its NM heartbeat, the car will suffer overnight battery drain; conversely, if the DME never transmits `0x512`, `FEM_BODY` assumes the DME is dead and logs gateway communication faults.

---

## 7.2 TC1797 MultiCAN Silicon Driver (`src/can.rs`)

### 7.2.1 How CAN Works (for Java/C++ Software Engineers)

Controller Area Network (ISO 11898) is a two-wire differential serial bus (`CAN_H`, `CAN_L`, terminated with 120 Ω resistors at each end). Unlike Ethernet or TCP/IP:

1. **No source or destination IP addresses.** Every frame carries an **11-bit standard identifier** (`0x000..0x7FF`) that names the *data payload* (e.g., `0x0A5` = engine RPM/state), not the recipient. Every node receives every frame and uses hardware acceptance filters to keep only the IDs it cares about.
2. **Non-destructive bitwise arbitration.** The transceiver uses an open-collector wired-AND physical layer where `0` (dominant) beats `1` (recessive). If two ECUs start transmitting at the same microsecond, both monitor the wire bit-by-bit as they send their 11-bit ID. The first node that transmits a `1` while reading back a `0` immediately backs off to receive mode, while the lower-ID frame continues uninterrupted with zero lost clock cycles. That is why safety-critical powertrain frames (`0x0A5`, `0x0DC`, `0x0F3`) have low hex IDs, while cluster temperatures (`0x3F9`) and network management (`0x512`) have higher hex IDs.
3. **Hardware Message Objects (MOs).** In C++ terms, do not think of MultiCAN as a `std::queue<CanFrame>` drained by software on every byte. Instead, the TC1797 **MultiCAN** peripheral (`0xF000_4000`) provides a shared pool of dedicated hardware mailboxes—**Message Objects (`MO[0..100]`)** mapped at `ADDR_MULTICAN_MO_BASE = 0xF000_5000` with a 32-byte (`0x20`) stride per object. On the F30 MEVD17.2.9, `Can_Init` (`0x800CFB24`) configures **101 message objects** across three CAN nodes. Writing a new payload to `MO[2]` atomically overwrites the latest engine RPM snapshot without software FIFO overflow.

### 7.2.2 MultiCAN Register Map & ENDINIT-Protected Clocking

The TC1797 MultiCAN peripheral sits at base address `0xF000_4000`. Its clock control (`CAN_CLC`) and fractional divider (`CAN_FDR`) are protected by the TriCore **ENDINIT** watchdog lock (a hardware mutex that prevents runaway pointers from corrupting system clocks), so `can_silicon_init()` wraps them in `wdt_unlock_endinit()` / `wdt_lock_endinit()`:

| Register | Address | Value Written | Purpose |
| :--- | :--- | :--- | :--- |
| `CAN_CLC` | `0xF000_4000` | `0x0000_0000` | Enable MultiCAN module clock (`DISR = 0`) |
| `CAN_FDR` | `0xF000_400C` | `0x0000_81C7` | Fractional divider -> exact **40 MHz** `f_CAN` |
| `CAN_MCR` | `0xF000_40D0` | `0x0000_0004` | Global MultiCAN control |
| `CAN_MITR` | `0xF000_40D4` | `0x0000_141C` | Module interrupt trigger routing |
| `CAN_SRC5` | `0xF000_40E8` | `0x0000_0020` | Service Request Node 5 priority/enable |
| `CAN_SRC2` | `0xF000_40F4` | `0x0000_001F` | Service Request Node 2 priority/enable |
| `CAN_SRC1` | `0xF000_40F8` | `0x0000_001E` | Service Request Node 1 priority/enable |
| `CAN_NCR0` / `NBTR0` | `0xF000_4200` / `0x20C` | `0x41 -> 0x1607 -> 0x0` | **Node 0 (`PT-CAN`, 500 kbps)** -> Bus-Active |
| `CAN_NCR1` / `NBTR1` | `0xF000_4300` / `0x30C` | `0x41 -> 0x1607 -> 0x0` | **Node 1 (`PT-CAN2`, 500 kbps)** -> Bus-Active |
| `CAN_NCR2` / `NBTR2` | `0xF000_4400` / `0x40C` | `0x41 -> 0x1603 -> 0x1` | **Node 2 (`XCP`, 1 Mbps)** -> `INIT` retained |

### 7.2.3 Bit-Timing Math (`NBTR = 0x1607` and `0x1603`)

To modify a node's bit-timing register (`NBTRx`), the silicon requires `CAN_NCR_INIT_CCE = 0x0000_0041` (`CCE` bit 6 = Configuration Change Enable, `INIT` bit 0 = Node Initialization) in `NCRx`. Writing `CAN_NCR_BUS_ACTIVE = 0x0000_0000` clears both bits and brings the node online.

Let's decode `CAN_NBTR_500KBPS = 0x0000_1607` at `f_CAN = 40 MHz`:
- `BRP` (bits `[5:0]`) = `7` -> prescaler = `BRP + 1 = 8` -> `f_TQ = 40 MHz / 8 = 5 MHz` (`1 TQ = 200 ns`).
- `SJW` (bits `[7:6]`) = `0` -> Synchronization Jump Width = `SJW + 1 = 1 TQ`.
- `TSEG1` (bits `[11:8]`) = `6` -> Propagation + Phase Segment 1 = `TSEG1 + 1 = 7 TQ`.
- `TSEG2` (bits `[14:12]`) = `1` -> Phase Segment 2 = `TSEG2 + 1 = 2 TQ`.
- Total bit time = `1 (Sync) + 7 (TSEG1) + 2 (TSEG2) = 10 TQ = 2.0 µs` -> **`500 kbps`**, with sample point at `(1 + 7) / 10 = 80%`.

```
|<-------------------- 1 CAN Bit = 10 TQ = 2.00 us (500 kbps) -------------------->|
+------+-------------------------------------------------+------------+------------+
| Sync |                  TSEG1 (7 TQ)                   |  TSEG2 (2 TQ)           |
| 1 TQ |  Prop_Seg + Phase_Seg1 (bits [11:8] = 6 -> +1)  |  (bits [14:12] = 1 ->+1)|
+------+-------------------------------------------------+^-----------+------------+
                                                          |
                                               Sample Point = 80%
```

For Node 2 (`XCP` calibration bus, `CAN_NBTR_1MBPS = 0x0000_1603`), `BRP = 3` (prescaler 4) halves `1 TQ` to `100 ns` and doubles the bit rate to **`1.0 Mbps`** while preserving the exact 80% sample point. Node 2 retains `CAN_NCR_INIT_ONLY = 0x0000_0001` so it stays silent until an engineering calibration tool explicitly activates XCP.

### 7.2.4 Transmitting Frames via Message Objects (`src/chassis.rs`)

Each MultiCAN Message Object `MO[n]` occupies 32 bytes at `0xF000_5000 + n * 0x20`:
- `+0x10`: `MODATAL` (bytes `0..3` of the CAN payload, little-endian)
- `+0x14`: `MODATAH` (bytes `4..7` of the CAN payload, little-endian)
- `+0x18`: `MOAR` (Arbitration Register: bits `[31:30] = 10b` = priority class, bits `[28:18]` = 11-bit standard CAN ID `std_id << 18`)
- `+0x1C`: `MOCTR` (Control Register: **split SET/RESET design**—writing `1` to upper bits `[31:16]` atomically SETS status flags, writing `1` to lower bits `[15:0]` atomically CLEARS them, avoiding read-modify-write race conditions with the CAN hardware!)

To transmit a frame, `can_tx_mo()` writes payload + arbitration ID and sets five bits in `MOCTR` atomically (`MOCTR_SET_TX_SEND = (1<<21) | (1<<24) | (1<<25) | (1<<26) | (1<<19)` = `MSGVAL | TXRQ | TXEN0 | TXEN1 | NEWDAT`):

```rust
const MOCTR_SET_TX_SEND: u32 = (1 << 21) | (1 << 24) | (1 << 25) | (1 << 26) | (1 << 19);

#[inline(always)]
fn can_tx_mo(mo_idx: u32, std_id: u32, data_lo: u32, data_hi: u32) {
    let mo_base = ADDR_MULTICAN_MO_BASE + mo_idx * 0x20;
    wr32(mo_base + 0x10, data_lo);
    wr32(mo_base + 0x14, data_hi);
    wr32(mo_base + 0x18, 0x8000_0000 | ((std_id & 0x7FF) << 18));
    wr32(mo_base + 0x1C, MOCTR_SET_TX_SEND);
}
```

### 7.2.5 Exact F30 Powertrain CAN Frame Map

The DME publishes six primary live status frames on `PT-CAN` using the exact Message Object indices captured from MEVD17.2.9 `Can_Init` (`0x800CFB24`), while consuming gearbox (`EGS`), traction/wheel speed (`DSC`), and transfer-case (`VTG`) messages:

| CAN ID | Dir | `MO[idx]` | Consumers / Producers | Payload Layout & Engineering Purpose |
| :--- | :--- | :--- | :--- | :--- |
| **`0x0A5`** | TX | `MO[2]` | `EGS`, `DSC`, `KOMBI` | `lo = (rpm_x4 << 16) \| (state & 0xFF)`, `hi = run_flag`. Primary engine RPM (`0.25 rpm/LSB`), chassis state & running status for tach and stability control. |
| **`0x0DC`** | TX | `MO[15]` | `FEM_BODY` | `lo = (starter_fb & 0xFF) \| ((starter_on & 1) << 8)`, `hi = crank_timer_ms`. Live KL50 starter engagement feedback and crank-duration telemetry. |
| **`0x0F3`** | TX | `MO[16]` | `EGS` (ZF 8HP45) | `lo = rpm_u16`, `hi = (state & 0xFF) \| ((run_flag & 1) << 8)`. Fast engine speed and running-state handshake for 8HP45 shift scheduling and torque-converter lockup. |
| **`0x137`** | TX | `MO[9]` | `FEM_BODY` | `lo = (run_flag & 0xFF) \| ((ews4_auth & 1) << 8)`, `hi = state`. **Automatic starter release** (`run_flag = 1` once `rpm >= 450`) and EWS4 authorization flag. |
| **`0x3F9`** | TX | `MO[51]` | `KOMBI`, `IHKA` | `lo = tmot \| (toel << 8) \| ((run_flag & 1) << 16)`, `hi = state`. Coolant temp (`RAM_TMOT`), oil temp (`RAM_TOEL`), and running status for cluster gauges & HVAC. |
| **`0x512`** | TX | `MO[74]` | All PT-CAN ECUs | `lo = 0x12 \| ((nm_active & 1) << 8)`, `hi = state`. BMW AUTOSAR Network Management heartbeat (DME logical ECU address = `0x12`). |
| **EGS RX** | RX | PT-CAN | `EGS` -> DME | Gear `P/N` crank interlock (`gear_pn_ok`), `EGS` heartbeat (`egs_hb_ok`), and shift torque-cut request (`egs_tq_req_nm`, e.g., 120–180 Nm during upshifts). |
| **DSC RX** | RX | FlexRay/CAN | `DSC` -> DME | Four-wheel vehicle speed (`vss_kph` -> `RAM_VFZG_W`), brake-pedal switch (`brake_pressed`), and traction-control torque reduction. |
| **VTG RX** | RX | PT-CAN2 | `VTG` -> DME | xDrive transfer-case heartbeat (`vtg_hb_ok`) and AWD clutch thermal torque limit (`vtg_tq_limit_nm`). |

---

## 7.3 TC1797 FlexRay `ERAY` Explained from Scratch (`src/flexray.rs`)

### 7.3.1 Why BMW Added FlexRay Alongside CAN

If you only know CAN and Ethernet, FlexRay can look intimidating at first—its specification is hundreds of pages long. The underlying idea, however, is straightforward: **CAN is non-deterministic under heavy load.** When `DSC` (stability control), `EPS` (electric steering), `EGS` (transmission), `FEM_BODY`, and `DME` all burst simultaneously during an emergency maneuver, lower-priority CAN frames experience unbounded jitter, and 500 kbps saturates quickly.

**FlexRay** solves both problems:
- **20x the bandwidth:** **10 Mbps** per channel (BMW F30 uses single-channel **Channel A**).
- **Zero-jitter TDMA (Time-Division Multiple Access):** Time is divided into repeating **Communication Cycles** of **5.000 ms** (`200 Hz`), counted modulo 64 (`cycle 0..63`). Each cycle is sliced into numbered **Slots**:
  - **Static Segment (Slots 1..91 on F30):** Fixed-length slots assigned at compile time. Slot `N` belongs to one ECU (or a cycle-multiplexed schedule `Slot.BaseCycle.Repetition`). Nobody can collide with it; jitter is measured in nanoseconds.
  - **Dynamic Segment (Slots 92+, 289 minislots):** Event-driven slots for variable traffic—including **Slot `103`**, which carries the **EWS4 immobilizer challenge-response** between `FEM_BODY` and the DME. If an ECU has nothing to send in its dynamic slot, the bus advances after just one short minislot (`5 MT`) so bandwidth isn't wasted.
  - **Symbol Window & Network Idle Time (NIT):** Used at the end of every 5 ms cycle for hardware clock-drift compensation (rate and offset correction) across all ECUs so their quartz crystals stay synchronized to within ~1 µs.

```
|<-------------------------- 1 FlexRay Cycle = 5.000 ms (200,000 uT) -------------------------->|
+-----------------------------------------+------------------------------+---------+------------+
|         STATIC SEGMENT (91 slots)       |    DYNAMIC SEGMENT (289 MS)  | Symbol  |    NIT     |
| Slot 1 | Slot 2 | ... | Slot 91         | ... | Slot 103 (EWS4) | ...  | Window  | Clock Sync |
+-----------------------------------------+------------------------------+---------+------------+
                                                    ^
                                     103.0.4 (MB[29]): DME -> FEM_BODY (Response, cycles 0,4,8...)
                                     103.1.4 (MB[49]): FEM_BODY -> DME (Challenge, cycles 1,5,9...)
```

Notice the BMW FlexRay slot notation **`103.0.4`** and **`103.1.4`**:
- `103` (`0x67`) = Frame / Slot ID.
- `0` or `1` = **Base Cycle** (which cycle offset in the 64-cycle counter `0..63` the slot fires on).
- `4` = **Cycle Repetition** (fires every 4 cycles = every `4 * 5 ms = 20 ms`).
  - `103.0.4` fires on cycles `0, 4, 8, 12, ...` -> **DME TX** (`MB[29]`).
  - `103.1.4` fires on cycles `1, 5, 9, 13, ...` -> **DME RX** (`MB[49]`, transmitted by `FEM_BODY`).

Think of FlexRay time units like a nested clock hierarchy:
- **Sample clock (`80 MHz`, `12.5 ns`):** Oversamples the 10 Mbps wire 8× per bit.
- **Microtick (`µT`, `40 MHz`, `25 ns`):** Local ECU timer resolution (`200,000 µT = 5.000 ms`).
- **Macrotick (`MT`, `~1.375 µs`):** Globally synchronized cluster tick (`3,636 MT = 5.000 ms`).

### 7.3.2 TC1797 `ERAY` Clocking & Complete Register Schedule

The TC1797 integrates Bosch's **E-Ray** FlexRay IP core at `ADDR_ERAY_BASE = 0xF001_0000`. It requires a dedicated **80 MHz** sample clock generated by its own PLL inside the System Control Unit (`SCU_PLLERAYCON0` at `0xF000_0520`). Every single register value below is captured verbatim from the F30 MEVD17.2.9 and written by `flexray_silicon_init()`:

| Register | Address | Exact F30 Value | Meaning / Decoded Fields |
| :--- | :--- | :--- | :--- |
| `SCU_PLLERAYCON0` | `0xF000_0520` | `0x0080_BA05` | ENDINIT-protected: locks ERAY PLL to **80 MHz** |
| `ERAY_CLC` | `0xF001_0000` | `0x0000_0200` | ENDINIT-protected: enables ERAY module clock |
| `ERAY_EIR` / `SIR` | `+0x020` / `+0x024` | `0xFFFF_FFFF` | Clear all pending error and status interrupt flags |
| `ERAY_SIES` / `ILE` | `+0x038` / `+0x040` | `0x0004` / `0x0001` | Enable Cycle Start status IRQ (`CYCS`) on interrupt line 0 |
| `ERAY_TINT0SRC` | `+0x3EC` | `0x0000_0003` | Route ERAY Timer 0 interrupt service request |
| `ERAY_SUCC1` | `+0x080` | `0x0780_4301` | Channel A connected (`CCHA`), coldstart/sync config |
| `ERAY_SUCC2` | `+0x084` | `0x0106_1B72` | Listen timeout `LT = 0x061B72`, noise factor `LTN = 1` |
| `ERAY_SUCC3` | `+0x088` | `0x0000_0022` | Clock correction passive/halt limits (`WCP=2, WCF=2`) |
| `ERAY_PRTC1` | `+0x090` | `0x852D_04F9` | 10 Mbps bit timing, CAS/wakeup symbol lengths |
| `ERAY_PRTC2` | `+0x094` | `0x3CB4_323B` | Wakeup RX/TX idle & low durations |
| `ERAY_MHDC` | `+0x098` | `0x0119_0008` | Static payload = **8 half-words (16 B)**, `SLT = 0x119` (`281`) |
| `ERAY_GTUC01` | `+0x0A0` | `0x0003_0D40` | **`200,000 µT`** per cycle (`200,000 * 25 ns = 5.000 ms`) |
| `ERAY_GTUC02` | `+0x0A4` | `0x000F_0E34` | **`3,636 MT`** per cycle (`0x0E34`), max sync nodes = `15` |
| `ERAY_GTUC03` | `+0x0A8` | `0x0003_0606` | Microtick/macrotick offset & rate correction init |
| `ERAY_GTUC04` | `+0x0AC` | `0x0E2F_0E2C` | NIT start (`0x0E2C`) and offset correction start (`0x0E2F`) |
| `ERAY_GTUC05` | `+0x0B0` | `0x3002_0101` | Delay compensation & cluster drift damping |
| `ERAY_GTUC06` | `+0x0B4` | `0x0079_00D4` | Accepted startup range & max drift |
| `ERAY_GTUC07` | `+0x0B8` | `0x005B_0018` | **`91` static slots** (`0x5B`), **`24 MT`** per static slot (`0x18`) |
| `ERAY_GTUC08` | `+0x0BC` | `0x0121_0005` | **`289` minislots** (`0x121`), **`5 MT`** per minislot |
| `ERAY_GTUC09` | `+0x0C0` | `0x0001_0202` | Action point offsets (static `2 MT`, dynamic `2 MT`) |
| `ERAY_GTUC10` | `+0x0C4` | `0x0079_007E` | Max offset correction (`0x7E`) & max rate correction (`0x79`) |
| `ERAY_GTUC11` | `+0x0C8` | `0x0000_0000` | External clock correction disabled (`0`) |
| `ERAY_MRC` | `+0x300` | `0x003D_FF00` | **62 Message Buffers** (`LCB = 0x3D = 61`, `FFB = 0xFF`, `FDB = 0`) |

### 7.3.3 Programming Message Buffers via the Input Buffer (`IBF`)

Unlike MultiCAN—where you write directly to `MO[n]` in memory—the E-Ray core protects its internal Message RAM behind an atomic **Input Buffer (`IBF`)** staging bank so the CPU never tears a frame while the 10 Mbps transceiver is serializing it:

1. Write the 3 header words (`WRHS1`, `WRHS2`, `WRHS3` at `0xF001_0500..0508`) and/or data words (`WRDS1`, `WRDS2` at `0xF001_0400..0404`).
2. Write the **Input Buffer Command Mask (`IBCM`, `0xF001_0510`)**:
   - `0x0000_0001` (`LHSH`, bit 0) = commit Header Section to Message RAM.
   - `0x0000_0006` (`LDSH` bit 1 | `STXRH` bit 2) = commit Data Section + arm hardware TX request.
3. Write the target buffer number into **Input Buffer Command Request (`IBCR`, `0xF001_0514`)**—this triggers the hardware DMA copy into `MB[n]`.

In `flexray_silicon_init()`, the DME programs both EWS4 buffers:
- **`MB[29]` (`ERAY_MB_EWS4_TX`, Slot `103.0.4`):** `WRHS1 = 0x1504_0067` (Frame ID `0x067 = 103`, Channel A, TX, Cycle Code `0x04` = base 0 / rep 4), `WRHS2 = 0x0004_01E6` (4 half-words = 8 bytes, header CRC `0x1E6`), `WRHS3 = 0x0000_0161` (Message RAM data pointer).
- **`MB[49]` (`ERAY_MB_EWS4_RX`, Slot `103.1.4`):** `WRHS1 = 0x0105_0067` (Frame ID `103`, Channel A, RX, Cycle Code `0x05` = base 1 / rep 4), `WRHS2 = 0x0004_0000` (8 bytes), `WRHS3 = 0x0000_01E3`.

Sending the 8-byte EWS4 cryptographic response is then just four register writes in `flexray_tx_slot103(resp_lo, resp_hi)`:

```rust
pub fn flexray_tx_slot103(resp_lo: u32, resp_hi: u32) {
    wr32(ADDR_ERAY_WRDS1, resp_lo);
    wr32(ADDR_ERAY_WRDS2, resp_hi);
    // IBCM: LDSH (bit 1) | STXRH (bit 2) = load data section + request TX
    wr32(ADDR_ERAY_IBCM, 0x0000_0006);
    wr32(ADDR_ERAY_IBCR, ERAY_MB_EWS4_TX); // MB[29] -> Slot 103.0.4
}
```

---

## 7.4 EWS4 Immobilizer: AES-128 Challenge-Response (`src/ews4.rs`)

### 7.4.1 The Security Problem & Shared Secret (`ISN`)

Every BMW F-series vehicle uses **EWS4 (Elektronische Wegfahrsperre, Generation 4)** to prevent a thief from plugging in an unlocked DME and driving away. Both `FEM_BODY` (which authenticates the physical transponder key fob) and the DME store a factory-paired, 128-bit (16-byte) symmetric key called the **ISN (Individual Serial Number / Secret Key)**.

On the TC1797 MEVD17.2.9, that 16-byte `ISN` lives inside the microcontroller's **64 KB Data Flash (`DFLASH`)** EEPROM emulation bank starting at **`0xAF00_0000`** (`ADDR_DFLASH_BASE`).

```
   +-----------------------+                              +-----------------------+
   |       FEM_BODY        |                              |     DME (TC1797)      |
   |  (Holds 16-byte ISN)  |                              | DFLASH @ 0xAF00_0000  |
   +-----------+-----------+                              | Mirror @ 0xD001_CA40  |
               |                                          +-----------+-----------+
               |  1. FlexRay Slot 103.1.4 (MB[49])                    |
               |     8-byte Random Challenge (chal_lo, chal_hi)       |
               +----------------------------------------------------->|
               |                                                      | 2. Build 16-byte block:
               |                                                      |    [chal_lo, chal_hi,
               |                                                      |     chal_lo ^ 0xA55A_5AA5,
               |                                                      |     chal_hi ^ 0x5AA5_A55A]
               |                                                      | 3. FIPS-197 AES-128(ISN, block)
               |                                                      | 4. Take bytes [0..8] -> resp_lo/hi
               |  5. FlexRay Slot 103.0.4 (MB[29])                    |
               |     8-byte Response (resp_lo, resp_hi)               |
               |<-----------------------------------------------------+
               |                                                      | 6. Set ChassisState.ews4_authorized = 1
   7. FEM_BODY verifies AES-128 locally -> releases KL50 starter relay!
```

### 7.4.2 Boot Mirroring & Blank-ISN Fail-Safe

At startup, `ews4_init()` reads the 16 bytes at `0xAF00_0000..0xAF00_000F` and checks for two invalid states:
- **All `0x00`** (uninitialized RAM or zeroed flash)
- **All `0xFF`** (erased NOR flash)

If valid, `ews4_init()` copies the 16-byte ISN into fast DSPR SRAM at **`ADDR_DFLASH_ISN_MIRROR = 0xD001_CA40`**. If blank, it zeroes the mirror. When `rust_ews4_process_challenge(chal_lo, chal_hi)` executes later, it re-validates the mirror; if all-zero or all-`0xFF`, it calls `chassis::set_ews4_result(0, 0, 0)` and returns `0`—permanently blocking cranking even if the Start button and brake are pressed.

### 7.4.3 Zero-Dependency `no_std` FIPS-197 AES-128

Because our DME runs bare-metal `no_std` Rust with zero external crates and tight stack budgets, `src/ews4.rs` implements complete **FIPS-197 AES-128** in ~130 lines:

1. **S-Box & Galois Field Arithmetic:** A 256-byte `.rodata` `SBOX` table (`0x63, 0x7C, ...`) plus `xtime(x)` for `GF(2^8)` multiplication by `x` modulo `0x11B` (`(x << 1) ^ 0x1B` when MSB is set).
2. **Key Schedule (`rk: [u8; 176]`):** Copies the 16-byte `ISN` into round key 0 and expands words `4..43` (bytes `16..175`) using `RotWord`, `SubWord`, and `rcon = xtime(rcon)` starting from `0x01`.
3. **10 Encryption Rounds:**
   - Initial `AddRoundKey` (round 0).
   - Rounds `1..=10`: `SubBytes` (S-box lookup) -> `ShiftRows` (column-major 4×4 state: row 1 left by 1, row 2 left by 2, row 3 right by 1) -> `MixColumns` (rounds `1..=9` only, using `t = a0^a1^a2^a3` and `xtime`) -> `AddRoundKey`.

When `FEM_BODY` sends an 8-byte challenge `(chal_lo, chal_hi)`, `rust_ews4_process_challenge()` expands it deterministically into a 16-byte plaintext block, encrypts it in-place, stores the result in `ChassisState`, and transmits it on FlexRay Slot `103.0.4`:

```rust
let mut block = [0u8; 16];
put_le32(&mut block, 0, chal_lo);
put_le32(&mut block, 4, chal_hi);
put_le32(&mut block, 8, chal_lo ^ 0xA55A_5AA5);
put_le32(&mut block, 12, chal_hi ^ 0x5AA5_A55A);

aes128_encrypt_block(&isn, &mut block);

let resp_lo = get_le32(&block, 0);
let resp_hi = get_le32(&block, 4);

chassis::set_ews4_result(1, resp_lo, resp_hi);
flexray::flexray_tx_slot103(resp_lo, resp_hi);
```

### 7.4.4 Why Cloning `DFLASH` Is Mandatory for Donor ECUs

```
TC1797 Non-Volatile Flash Banks:
+----------------------------------------+   +----------------------------------------+
|  PFLASH (4 MB @ 0x8000_0000..803F_FFFF)|   |  DFLASH (64 KB @ 0xAF00_0000..AF00_FFFF)|
|  - Bootloader, OS, Control Firmware    |   |  - 0xAF00_0000: 16-byte EWS4 ISN       |
|  - Calibration Maps (Fuel/Spark/Boost) |   |  - Vehicle VIN, Working Hours, Coding  |
|  (Identical across same-SW N20 cars)   |   |  - 0xAF00_E000: NVM Adaptation Block   |
+----------------------------------------+   +----------------------------------------+
```

A classic pitfall when replacing a water-damaged MEVD17.2.9 with a salvage donor ECU is flashing only the 4 MB **PFLASH**. On the TC1797, **PFLASH and DFLASH (`0xAF00_0000`, 64 KB) are physically separate flash banks**:
- Flashing only PFLASH leaves the donor car's `ISN` sitting in `DFLASH`.
- When installed in the target car, `FEM_BODY` sends its Slot `103.1.4` challenge, the donor DME encrypts it with the *wrong* `ISN`, and `FEM_BODY` rejects the mismatch. The car wakes up (`KL15`), powers the dashboard, and shows no obvious wiring fault—yet refuses to crank or fire injectors.
- Therefore, swapping a MEVD17.2.9 requires either **full TC1797 bench cloning of both PFLASH and the 64 KB DFLASH** (preserving the original `ISN`, VIN, and NVM adaptations at `0xAF00_E000`) or extracting the 16-byte ISN from `FEM_BODY` and programming it into the donor's `DFLASH`.

---

## 7.5 Start-Button, KL15 & KL50 Chassis State Machine (`src/chassis.rs`)

Modern BMWs do not wire the ignition switch directly to the starter solenoid. Instead, pressing the **Start/Stop button** is a software request coordinated between `FEM_BODY` and the DME. Our state machine lives in fixed DSPR telemetry at **`ADDR_CHASSIS_STATE = 0xD001_CA00`** (`64 bytes`, `16 x u32`) and executes via `rust_chassis_step(kl15, start_btn, brake_pressed, dt_ms)`.

### 7.5.1 `ChassisState` Memory Layout (`0xD001_CA00..0xD001_CA3F`)

| Offset | Field | Meaning |
| :--- | :--- | :--- |
| `+0x00` | `state` | `0=OFF`, `1=WAKE_KL15`, `2=CRANKING_KL50`, `3=RUNNING`, `4=STOPPING` |
| `+0x04` | `ews4_authorized` | `1` once `rust_ews4_process_challenge()` succeeds with valid ISN |
| `+0x08` | `starter_kl50_on` | `1` while starter solenoid (`KL50`) is energized |
| `+0x0C` | `crank_timer_ms` | Cumulative crank duration; hard thermal cutoff at **`8000 ms`** |
| `+0x10` | `can_0x137_running_flag` | Published on CAN `0x137`; commands `FEM_BODY` to release starter |
| `+0x14` | `can_0x0dc_starter_fb` | Published on CAN `0x0DC` starter feedback |
| `+0x18` | `can_0x512_nm_active` | Published on CAN `0x512` AUTOSAR NM heartbeat |
| `+0x1C` / `+0x20` | `ews4_resp_lo` / `hi` | Last AES-128 response transmitted on FlexRay Slot `103.0.4` |
| `+0x24` | `estop_latched` | Emergency-stop latch (blocks wake/crank and forces immediate stop) |

### 7.5.2 State Transition Diagram

```
                     kl15=1 && !estop
   +-----------+ -------------------------> +---------------+
   | 0: OFF    | <------------------------- | 1: WAKE_KL15  |
   +-----------+          kl15=0            +-------+-------+
         ^                                     ^    |
         |                          timeout    |    | start_btn=1
         | kl15=0 &&               >= 8000ms   |    | && interlock (brake/clutch)
         | rpm==0                  (thermal    |    | && ews4_auth=1
         |                          cutoff)    |    | && !estop
   +-----+-------+                             |    v
   | 4: STOPPING | <---- kl15=0 || estop --- +------+------------+
   +-------------+                           | 2: CRANKING_KL50  |
         ^                                   | starter_kl50_on=1 |
         |                                   +------+------------+
         | kl15=0 || start_btn=1 || estop           |
         |                                          | rpm_x4 >= 1800 (>= 450 rpm)
         |                                          | -> starter_kl50_on=0
   +-----+-------+                                  | -> can_0x137_running_flag=1
   | 3: RUNNING  | <--------------------------------+
   +-------------+
```

### 7.5.3 Key Safety Interlocks Explained

1. **Ignition Wake (`STATE_OFF -> STATE_WAKE_KL15`):** Requires `kl15 != 0` and `estop_latched == 0`. Sets `RAM_B_KL15 = 1` (`0xC000_23BF`) and asserts `can_0x512_nm_active = 1` so the powertrain bus stays awake.
2. **Crank Authorization (`STATE_WAKE_KL15 -> STATE_CRANKING_KL50`):** Requires *all four* conditions simultaneously:
   - `start_btn != 0`
   - `brake_pressed != 0` (on `ZF8HP`, combined with `gear_pn_ok` in `variants.rs`; on `6MT`, `clutch_pressed`)
   - `ews4_authorized != 0` (cryptographic proof from `FEM_BODY`)
   - `estop_latched == 0`
3. **8-Second Starter Thermal Protection (`CRANK_TIMEOUT_MS = 8000`):** A 1.4 kW starter motor draws 200–350 A and can overheat its armature windings or weld solenoid contacts if cranked indefinitely (e.g., empty fuel tank or failed crank sensor). On every step in `STATE_CRANKING_KL50`, `crank_timer` accumulates `dt_ms`. At `>= 8000 ms`, the DME drops back to `STATE_WAKE_KL15`, de-energizes `starter_kl50_on`, and resets `crank_timer = 0`.
4. **Automatic Starter Release (`RUNNING_RPM_X4_THRESH = 450 * 4 = 1800`):** The DME reads live crank speed from `CrankSyncState` (`0xD001_C900 + 0x10`). The instant engine speed reaches **`450 rpm`**, the state machine transitions to `STATE_RUNNING`, clears `starter_kl50_on = 0`, and asserts `can_0x137_running_flag = 1`. `FEM_BODY` receives CAN `0x137` (`MO[9]`) and immediately opens the KL50 relay—so the driver only taps the button once ("tip-start") and never grinds the flywheel ring gear.
5. **Clean Shutdown (`STATE_RUNNING -> STATE_STOPPING -> STATE_OFF`):** Triggered by `kl15 == 0`, a second press of `start_btn != 0`, or `estop_latched != 0`. Clears `run_flag = 0` (cutting fuel/spark) and waits in `STATE_STOPPING` until `kl15 == 0 && rpm_x4 == 0` before clearing `nm_active = 0` and returning to `STATE_OFF`.

---

## 7.6 Runtime BMW N20/N26 Variant Coding Engine (`src/variants.rs`)

### 7.6.1 One Binary, Dozens of Vehicle Configurations

BMW does not compile separate DME binaries for an `N20` vs `N26 SULEV`, a `ZF 8HP45` automatic vs `Getrag 6MT` manual, a rear-wheel-drive `sDrive` vs `xDrive` AWD, or `US` vs `EU` vs `China GB6` emissions markets. Instead, a single firmware image reads a **variant coding bitfield** at runtime—much like feature flags in a Java/C++ service, except flipping the wrong flag on a car can disable starter interlocks or trigger false Check Engine lights.

In our Rust DME, runtime variant coding lives in **`VariantState @ 0xD001_BA00`** (`128 bytes`) with a zero-arg ABI input block **`VariantStepInput @ 0xD001_BA80`** (`64 bytes`), and can be read or written live over UDS using **DID `0xF1A0`**:
- **Read:** `22 F1 A0` -> `62 F1 A0 <4-byte variant_flags BE>` (7 bytes)
- **Write:** `2E F1 A0 <4-byte variant_flags BE>` -> `6E F1 A0` (3 bytes; calls `rust_variant_set(flags)`, recalculates emissions/readiness calibration, and clears variant-specific fault latches)

### 7.6.2 `variant_flags` Bitfield Specification

| Bits | Mask / Shift | Values | Hardware & Software Impact |
| :--- | :--- | :--- | :--- |
| `bit 0` | `BIT_N26_SULEV` (`1<<0`) | `0 = N20_ULEV`, `1 = N26_SULEV` | Enables PremAir radiator sensor monitor; tightens Cat OSC (`600` vs `750`) and EVAP (`80` vs `120 Pa`) thresholds. |
| `bit 1` | `BIT_MANUAL_6MT` (`1<<1`) | `0 = AUTO_ZF8HP`, `1 = MANUAL_6MT` | Switches crank interlock (`brake && P/N` vs `clutch`), switches `EGS` CAN monitor to clutch-switch voltage monitor. |
| `bit 2` | `BIT_AWD_XDRIVE` (`1<<2`) | `0 = RWD_SDRIVE`, `1 = AWD_XDRIVE` | Enables `VTG` transfer-case heartbeat monitor and AWD torque-ceiling arbitration. |
| `bits [4:3]` | `(flags >> 3) & 0x3` | `0 = US_EPA_CARB`, `1 = EU_ECE`, `2 = CN_GB6` | Controls EVAP monitor enable (`0` on EU), readiness mask (`0x3F` EU vs `0x7F` US/CN), and China GB6 GPF differential-pressure monitor. |
| `bits [6:5]` | `(flags >> 5) & 0x3` | `0 = COMFORT`, `1 = ECO_PRO`, `2 = SPORT` | Shapes driver accelerator pedal map (`75%`, `100%`, `125%`, clamped to `1000`). |

Default boot configuration (`rust_variant_reset()` -> `flags = 0x0000_0000`): **F30 328i N20 ULEV / US EPA-CARB / ZF 8HP Automatic / RWD sDrive / Comfort Mode**.

### 7.6.3 `VariantState` (`0xD001_BA00`) & `VariantStepInput` (`0xD001_BA80`) DSPR Layout

| `VariantState` Offset | Field | `VariantStepInput` Offset | Input Signal |
| :--- | :--- | :--- | :--- |
| `+0x00` | `variant_flags` | `+0x00` | `raw_pedal_x10` (`0..1000` = `0.0..100.0%`) |
| `+0x04` | `crank_interlock_ok` (`0/1`) | `+0x04` | `brake_pressed` (`0/1`) |
| `+0x08` | `shaped_pedal_pct_x10` (`0..1000`) | `+0x08` | `gear_pn_ok` (`1` = Park/Neutral on 8HP) |
| `+0x0C` | `effective_tq_cap_nm` (`<= 350 Nm`) | `+0x0C` | `clutch_pressed` (`0/1` on 6MT) |
| `+0x10` | `premair_fault` | `+0x10` | `clutch_sw_mv` (`< 200` or `> 4800` = fault) |
| `+0x14` | `egs_timeout_fault` | `+0x14` | `egs_hb_ok` (`1` = EGS CAN alive) |
| `+0x18` | `clutch_fault` | `+0x18` | `egs_tq_req_nm` (8HP shift torque cap) |
| `+0x1C` | `vtg_timeout_fault` | `+0x1C` | `vtg_hb_ok` (`1` = VTG CAN alive) |
| `+0x20` | `gpf_fault` | `+0x20` | `vtg_tq_limit_nm` (xDrive clutch cap) |
| `+0x24` | `evap_monitor_enabled` (`0/1`) | `+0x24` | `premair_mv` (healthy `500..4500 mV`) |
| `+0x28` | `osc_thresh_x1000` (`600` or `750`) | `+0x28` | `gpf_dp_kpa` (`> 35 kPa` clogged on GB6) |
| `+0x2C` | `evap_thresh_pa` (`80` or `120`) | `+0x2C..+0x3C` | reserved (`0`) |
| `+0x30` | `readiness_supported_mask` (`0x3F`/`0x7F`) | — | — |

### 7.6.4 Variant-Specific Diagnostics & Exact Bosch DFC/DTC Mapping

Every variant subsystem reports a real, distinct Bosch MEVD17.2.9 DFC via `dsm::rust_dsm_report()`—and crucially **suppresses** faults for hardware not fitted to the car:

| Subsystem | Active When | Condition for Fault | Bosch DFC | BMW 24-bit DTC | Packed Return Bit |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **N26 SULEV PremAir (DOR)** | `BIT_N26_SULEV = 1` | `premair_mv < 200 \|\| premair_mv > 4800` (torn wire / aftermarket non-PremAir radiator) | `928` | **`0x1D2401`** | `bit 0` (`FAULT_BIT_PREMAIR`) |
| **ZF 8HP45 `EGS` Timeout** | `BIT_MANUAL_6MT = 0` | `egs_hb_ok == 0` (missing EGS CAN heartbeat) | `174` | **`0xCD9404`** | `bit 1` (`FAULT_BIT_EGS`) |
| **6MT Clutch Switch** | `BIT_MANUAL_6MT = 1` | `clutch_sw_mv < 200 \|\| clutch_sw_mv > 4800` (open/shorted Hall switch) | `356` | **`0x1B5202`** | `bit 2` (`FAULT_BIT_CLUTCH`) |
| **xDrive `VTG` Timeout** | `BIT_AWD_XDRIVE = 1` | `vtg_hb_ok == 0` (transfer case CAN/FlexRay loss) | `179` | **`0xCDA004`** | `bit 3` (`FAULT_BIT_VTG`) |
| **China GB6 GPF Clogged** | `region == CN_GB6 (2)` | `gpf_dp_kpa > 35` (Gasoline Particulate Filter differential pressure > 35 kPa) | `554` | **`0x180110`** | `bit 4` (`FAULT_BIT_GPF`) |

### 7.6.5 Torque Cap Arbitration, Emissions Scaling & Drive Modes

During every `rust_variant_step()`, the variant engine computes three live control outputs consumed by the torque and emissions managers:

1. **Multi-ECU Torque Cap Arbitration (`effective_tq_cap_nm`):**
   Starts from `BASE_N20_TORQUE_CAP_NM = 350 Nm` (factory N20B20O0 peak torque).
   - If `AUTO_ZF8HP` and `egs_tq_req_nm != 0 && egs_tq_req_nm < tq_cap`, clamps `tq_cap = egs_tq_req_nm` (executing millisecond-accurate ignition-retard shift torque cuts so the 8HP45 wet clutches shift smoothly without burning).
   - If `AWD_XDRIVE` and `vtg_tq_limit_nm != 0 && vtg_tq_limit_nm < tq_cap`, clamps `tq_cap = vtg_tq_limit_nm` (protecting the xDrive multi-plate transfer-case clutch from thermal overload during snow/track slip).
2. **Regional Emissions & SULEV Calibration Scaling:**
   - **Catalyst OSC threshold (`osc_thresh_x1000`):** `600` on `N26_SULEV` (stricter California SULEV PZEV cat aging limit) vs `750` on `N20_ULEV`.
   - **EVAP Leak threshold (`evap_thresh_pa`):** `80 Pa` on `N26_SULEV` (0.020-inch pinhole sensitivity) vs `120 Pa` on `N20_ULEV`.
   - **EVAP Monitor & Readiness Mask:** `EU_ECE` disables pressurized EVAP leak checks (`evap_monitor_enabled = 0`) and exposes `readiness_supported_mask = 0x3F` (6 monitors), whereas `US_EPA_CARB` and `CN_GB6` enable EVAP (`1`) and expose `0x7F` (all 7 monitors).
3. **Driving Experience Control (`Eco-Pro` / `Comfort` / `Sport`):**
   Maps `raw_pedal_x10` (`0..1000` = `0.0%..100.0%`) to `shaped_pedal_pct_x10`:
   - **`MODE_ECO_PRO (1)`:** `(raw_clamped * 75) / 100` — softens tip-in response for fuel economy.
   - **`MODE_COMFORT (0)`:** `raw_clamped` (`100%`) — linear daily mapping.
   - **`MODE_SPORT (2)`:** `min((raw_clamped * 125) / 100, 1000)` — sharpens low/mid-throttle response, reaching 100% torque request at 80% physical pedal travel.

### 7.6.6 End-to-End Variant Switching Example (UDS `0x2E F1 A0`)

Suppose a developer bench-tests a **2014 F30 328i xDrive 6MT N26 SULEV in Sport Mode** (`US_EPA_CARB`):
- `bit 0 = 1` (`N26_SULEV`), `bit 1 = 1` (`MANUAL_6MT`), `bit 2 = 1` (`AWD_XDRIVE`), `bits[4:3] = 00` (`US`), `bits[6:5] = 10` (`SPORT`).
- `flags = (2 << 5) | (0 << 3) | 0x07 = 0x0000_0047`.
- Tester sends: `2E F1 A0 00 00 00 47` -> DME replies `6E F1 A0`.
- Immediately: `EGS` timeout (`0xCD9404`) is suppressed, clutch-switch interlock + `0x1B5202` activate, PremAir (`0x1D2401`) and `VTG` (`0xCDA004`) activate, OSC/EVAP tighten to `600 / 80 Pa`, and a 50% pedal input (`500`) outputs `625` (62.5% shaped request).

---

## 7.7 Chapter 7 Engineering Bring-Up Checklist

When bringing up a custom TC1797 DME on a real F30 chassis or bench harness, verify these five milestones in order:

1. **MultiCAN Alive:** `CAN_FDR = 0x81C7` (40 MHz), Nodes 0 & 1 at `NBTR = 0x1607` (500 kbps, 80% sample point), `0x512` NM heartbeat and `0x0A5`/`0x3F9` visible on a CAN analyzer.
2. **FlexRay Locked:** `SCU_PLLERAYCON0 = 0x0080_BA05` (80 MHz), `GTUC01 = 0x0003_0D40` (5.000 ms), `GTUC07 = 0x005B_0018` (91 static slots), `MRC = 0x003D_FF00` (62 MBs), `MB[49]` receiving Slot `103.1.4` from `FEM_BODY`.
3. **EWS4 Authorized:** Non-blank 16-byte `ISN` cloned into `DFLASH @ 0xAF00_0000` (mirrored at `0xD001_CA40`), AES-128 response transmitted on `MB[29]` (`103.0.4`), `ChassisState.ews4_authorized == 1`.
4. **Crank & Auto-Release:** `KL15 -> brake/clutch + Start -> KL50` engages starter, cuts off cleanly at `8000 ms` if no RPM, and releases via CAN `0x137` (`MO[9]`) the instant `rpm >= 450`.
5. **Variant Coded:** `22 F1 A0` matches the car's engine (`N20`/`N26`), transmission (`8HP`/`6MT`), drivetrain (`RWD`/`xDrive`), and region (`US`/`EU`/`CN`), preventing phantom bus-timeout or emissions DTCs.

With the vehicle buses, immobilizer, starter choreography, and variant coding in place, the DME is ready to monitor itself and talk to diagnostic tools. Chapter 8 dives into the complete Bosch **DSM/DFES** fault manager, all **24 sensor plausibility monitors**, **OBD-II emissions & ISO 26262 EGAS Level 2/3 safety**, and the **ISO-14229 UDS / SAE J1979 OBD-II** protocol stack.
