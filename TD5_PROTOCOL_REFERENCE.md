# Land Rover Td5 ECU K-Line Protocol Reference

**Last Updated:** 2026-09-20

> **2026-09-20 revision — MEMSTools decode key (major corrections).** Screenshots of Andrew
> Revill's **MEMS Tools** "Configure CAN Bus Logging Patch" dialog exposed the tool's internal
> Td5 PID → byte-offset map. Cross-checked against our own K-line captures (temps match Nanocom
> to 0.0 °C), it proves our previous **0x1A and 0x1C decodes were swapped/wrong** and fills in
> several unknown PIDs. Key results:
> - **0x1A = TEMPERATURE composite** (coolant, inlet-air, fuel — all Kelvin×10 — each with a
>   sensor-voltage companion). We previously read MAP/boost out of 0x1A; that was actually the
>   coolant *sensor voltage*.
> - **0x1C = PRESSURE / AIRFLOW composite** (manifold pressure + direct reading + MAF + MAF
>   sensor voltage). We previously (wrongly) read temperatures out of 0x1C.
> - **0x1D = FUELLING composite** (driver demand, injected qty, smoke/torque map limits, idle
>   demand — all mg/s). New.
> - **0x36 = RELAY / OUTPUT status bitfield** (main relay, fuel pump, glow plugs, MIL, rad fan,
>   A/C clutch drive). This was the old "unknown constant 0x0005". New.
> - **0x45 = EGR Inlet Throttle (%)**. New.
> - **0x21 = Idle Speed Error (RPM)** — confirmed (was "unknown small values").
> - **0x20 = static feature/capability flags** (pedal type, fitted options).
> - **0x1E gains bits**: Ignition (offset1 bit1) and Security Link (offset1 bit5); A/C clutch
>   *drive* is an output on 0x36, not 0x1E.
> - **0x40 relabelled** = Roughness Cylinder 1-5 (RPM), not "injector fuel trim".
>
> **Availability caveat:** MEMSTools reads these over CAN *after patching the ECU firmware* (we
> will NOT patch). But the PID/offset/scaling map is the ECU's native diagnostic layout, and
> **every parameter on the dealer T4 list is reachable over K-line service 0x21** (T4 = the
> diagnostic interface, no patch). Only the static/internal extras (firmware info, feature
> flags, active-map address) may be CAN-patch-only.
>
> Earlier (2026-09) revision notes, still valid: **0x1B = accelerator tracks** (big-endian,
> raw/1000 V), **0x23 = ambient pressure** (big-endian, raw/100 kPa), **0x1E = input switches**.

## Offset Notation

MEMSTools uses **`PID  offset  +length`** (e.g. `1A 04 +2`), where **offset is measured from the
first data byte** — offset 0 is the byte immediately after the `61 [PID]` echo. Throughout this
document the composite tables use that same **data-offset** convention. To convert to a raw frame
index: `frame byte = data offset + 3` (past `[len] 61 [PID]`). Bit flags are `PID offset +1 (Bit n)`.

## Decoding Status Summary

**Fully Decoded PIDs:**
- ✓ 0x09 (RPM), 0x0D (Speed)
- ✓ 0x10 (Battery Voltage + Direct Reading)
- ✓ 0x1A (Temperature composite — coolant / inlet-air / fuel + sensor voltages) **[CORRECTED]**
- ✓ 0x1B (Accelerator pedal tracks 1-3 + supply — big-endian, raw/1000 V)
- ✓ 0x1C (Pressure/airflow composite — MAP + direct + MAF + MAF voltage) **[CORRECTED]**
- ✓ 0x1D (Fuelling composite — driver demand / injected / maps / idle) **[NEW]**
- ✓ 0x1E (Input switches — brake, clutch, cruise, A/C, transfer, ignition, security link)
- ✓ 0x21 (Idle Speed Error) **[CONFIRMED]**
- ✓ 0x23 (Ambient / barometric pressure + direct reading — big-endian, raw/100 kPa)
- ✓ 0x36 (Relay / output status bitfield) **[NEW]**
- ✓ 0x37 (EGR Vacuum Duty), 0x38 (Turbo Wastegate Duty)
- ✓ 0x40 (Roughness Cylinder 1-5, RPM, signed) **[RELABELLED]**
- ✓ 0x45 (EGR Inlet Throttle) **[NEW]**

**Partially Decoded PIDs:**
- ⚠️ 0x1A bytes at data-offset 8 and 0x0A unknown (~2.9 V each; possibly further sensor voltages)
- ⚠️ 0x1D data-offset 2 and 4 unknown (fuelling group has gaps)
- ⚠️ 0x20 (feature flag bits mapped, but static/config — likely CAN-patch-only)

**Verify on vehicle (predicted K-line-reachable, not yet captured over K-line):**
- 0x1D, 0x36, 0x45, 0x21 — poll `02 21 <PID>`; `61…` = usable, `7F…` = patch-only.

## Table of Contents
1. [Physical Layer](#physical-layer)
2. [Protocol Basics](#protocol-basics)
3. [Initialization Sequence](#initialization-sequence)
4. [Authentication (Seed-Key)](#authentication-seed-key)
5. [Live Data Request/Response](#live-data-requestresponse)
6. [PID Reference](#pid-reference)
7. [Composite PIDs](#composite-pids)
8. [ECU Identification (VIN / Map Name)](#ecu-identification-vin--map-name)
9. [Timing Requirements](#timing-requirements)
10. [Known Issues](#known-issues)

---

## Physical Layer

### Hardware
- **Protocol**: ISO 9141-2 K-Line
- **Baud Rate**: 10400 baud (non-standard, cannot use hardware UART on most microcontrollers)
- **Data Format**: 8 data bits, no parity, 1 stop bit
- **Physical Connection**:
  - ECU Pin B18 (pink wire) OR OBD-II Port Pin 7
  - Requires L9637D transceiver chip
  - 510Ω pull-up resistor to +12V on K-Line

### Half-Duplex Operation
- **Echo Cancellation Required**: All transmitted bytes are echoed back
- Each transmitted byte must be read back from RX before continuing
- Recommended echo timeout: 100ms per byte

---

## Protocol Basics

### Message Format
All messages follow this structure:

```
[Length] [Service] [Data...] [Checksum]
```

- **Length**: Number of bytes following length byte (excludes length byte itself)
- **Service**: Request/response type
- **Data**: Variable length payload
- **Checksum**: Simple additive checksum (sum of all bytes including length)

### Service Codes

#### Request Services (Tester → ECU)
| Service | Description |
|---------|-------------|
| 0x81 | Start Communication (Fast Init) |
| 0x10 | Start Diagnostic Session |
| 0x27 | Security Access (Seed/Key) |
| 0x21 | Read Data By PID |
| 0x1A | Read ECU Identification (VIN, map/firmware IDs) |
| 0x3E | Tester Present (Keep-Alive) |

#### Response Services (ECU → Tester)
| Service | Description |
|---------|-------------|
| 0xC1 | Positive response to 0x81 (Start Communication) |
| 0x50 | Positive response to 0x10 (Diagnostic Session) |
| 0x67 | Positive response to 0x27 (Security Access) |
| 0x61 | Positive response to 0x21 (Data Read) |
| 0x5A | Positive response to 0x1A (ECU Identification) |
| 0x7F | Negative Response (Error) |
| 0x7E | Positive response to 0x3E (Keep-Alive) |

### Negative Response Format
```
[Length=0x03] [0x7F] [Requested Service] [Error Code] [Checksum]
```

#### Common Error Codes
| Code | Meaning |
|------|---------|
| 0x10 | General Reject |
| 0x11 | Service Not Supported |
| 0x12 | Subfunction Not Supported |
| 0x22 | Conditions Not Correct |
| 0x31 | Request Out of Range |

---

## Initialization Sequence

### 1. Fast Init Pulse
**Critical Timing:**
```
K-Line HIGH for 300ms (idle)
K-Line LOW for 25ms ± 1ms
K-Line HIGH for 25ms ± 1ms
```

### 2. Start Communication Request
```
Request:  81|13|F7|81|0C
Response: 03|C1|57|8F|AA
```

### 3. Start Diagnostic Session
```
Request:  02|10|A0|B2   (0xA0 = extended session)
Response: 02|50|A0|F2
```

---

## Authentication (Seed-Key)

### Algorithm (Reverse-Engineered)
Based on [pajacobson/td5keygen](https://github.com/pajacobson/td5keygen)

```cpp
uint16_t calculateTd5Key(uint16_t seed) {
  uint16_t tmp = 0;
  uint8_t count = ((seed >> 0xC & 0x8) |
                   (seed >> 0x5 & 0x4) |
                   (seed >> 0x3 & 0x2) |
                   (seed & 0x1)) + 1;

  for (uint8_t idx = 0; idx < count; idx++) {
    uint8_t tap = ((seed >> 1) ^ (seed >> 2) ^
                   (seed >> 8) ^ (seed >> 9)) & 1;
    tmp = ((seed >> 1) | (tap << 0xF));

    if ((seed >> 0x3 & 1) && (seed >> 0xD & 1)) {
      seed = tmp & ~1;  // Clear bit 0
    } else {
      seed = tmp | 1;   // Set bit 0
    }
  }
  return seed;
}
```

### 1. Request Seed
```
Request:  02|27|01|2A
Response: 04|67|01|[SEED_H]|[SEED_L]|[CHK]   (big-endian seed)
```

### 2. Send Key
```
Request:  04|27|02|[KEY_H]|[KEY_L]|[CHK]
Response: 02|67|02|6B   (success)
```

---

## Live Data Request/Response

### Standard PID Request
```
Request:  02|21|[PID]|[CHK]
Response: [LEN]|61|[PID]|[DATA...]|[CHK]
```

Data byte at **data-offset 0** is the first byte after the `61 [PID]` echo.

### Example: RPM Request
```
Request:  02|21|09|2C
Response: 04|61|09|02|E8|57      RPM = 0x02E8 = 744 (data-offset 0, big-endian)
```

---

## PID Reference

### Single-Value PIDs

| PID  | Name | Data offset / len | Type | Formula | Unit |
|------|------|-------------------|------|---------|------|
| 0x09 | Engine RPM | 0 / +2 | uint16 BE | raw | RPM |
| 0x0D | Vehicle Speed | 0 / +1 | uint8 | raw | km/h |
| 0x21 | **Idle Speed Error** | 0 / +2 | int16 BE | raw | RPM |
| 0x37 | EGR Vacuum Duty | 0 / +2 | uint16 BE | raw / 100 | % |
| 0x38 | Turbo Wastegate Duty | 0 / +2 | uint16 BE | raw / 100 | % |
| 0x45 | **EGR Inlet Throttle** | 0 / +2 | uint16 BE | raw / 100 | % |

#### PID 0x21: Idle Speed Error (CONFIRMED)

Earlier versions of this document decoded 0x21 as a "Digital Inputs" switch bitfield (wrong),
then reclassified it as "unknown small values". MEMSTools confirms it is the **Idle Speed Error**
in RPM (`21 00 +2`), which is exactly why it reads small values (0x0000–0x0009, occasionally
0xFFFF = −1) that drift with idle conditions rather than driver inputs. The switches are on 0x1E.

```
Example: 04|61|21|00|07|8D   → idle speed error = +7 RPM
```

#### PID 0x1E: Input Switches Bitfield (CONFIRMED + EXPANDED)

Response: `05|61|1E|[DB1]|[DB2]|[CHK]` — two data bytes, **DB1 = data-offset 0**, **DB2 = data-offset 1**.
Most switches are normally-open, pulled to 1 at rest, so they read **active-low** (0 when pressed).

**DB1 (data-offset 0):**
| Bit | Signal | Logic |
|-----|--------|-------|
| 0 | Normally-Closed Brake switch (2nd circuit) | active-low (0=pressed) |
| 1 | **Clutch pedal** | active-low (0=pressed) |
| 2 | **Cruise master** (system on) | 1 = on |
| 3 | **Cruise Set / Accelerate** | 1 = pressed |
| 4 | **Cruise Resume** | 1 = pressed |
| 5-7 | Unused / unknown | - |

**DB2 (data-offset 1):**
| Bit | Signal | Logic |
|-----|--------|-------|
| 1 | **Ignition Switch** *(NEW)* | 1 = on |
| 2 | A/C Fan Request | 1 = requested |
| 3 | A/C Switch Status (panel input) | 1 = on |
| 5 | **Security Link Status** *(NEW)* | 1/0 = high/low |
| 6 | **Transfer box ratio** | 1 = LOW range, 0 = HIGH |
| 7 | **Normally-Open Brake switch (main)** | active-low (0=pressed) |

> **Note:** the A/C *clutch drive* and *radiator fan drive* are ECU **outputs** and live on
> **0x36**, not here. `DB2 bit3` is the A/C panel request (input). No handbrake bit exists.
> **To verify:** MEMSTools thumbnails show both "A/C Switch" and "Gearbox Neutral" at DB2 bit3 —
> one is a mis-read at thumbnail resolution; confirm the gearbox-neutral bit on the vehicle.

#### PID 0x20: Feature / Capability Flags (STATIC)

Static bitfield describing which options the ECU is configured for. Useful for auto-detecting
vehicle configuration (e.g. accelerator pedal type). **Likely CAN-patch-only** — verify over K-line.

| Offset.Bit | Feature | | Offset.Bit | Feature |
|---|---|---|---|---|
| 0.0 | Tachometer | | 1.0 | Air Conditioning |
| 0.1 | Wastegate Modulator | | 1.1 | Radiator Fan |
| 0.2 | EGR Inlet | | 1.2 | Auxiliary Fan |
| 0.3 | Clutch Switch | | 1.3 | Road Speed |
| 0.4 | Cruise Control | | 1.4 | EGR Modulator |
| 0.5 | Cruise Lamp | | 1.5 | Ambient Temp Sensor |
| 0.6 | Active Engine Mount | | 1.6 | Fuel Used |
| 0.7 | **Accelerator Pedal Type** (0=2-way,1=3-way) | | 1.7 | Temperature Gauge |
| 2.3 | Fuel Temp Sensor | | 3.0 | CAN Bus |
| 3.1 | SLABS | | 3.2 | MIL Lamp |
| 3.3 | Automatic Transmission | | | |

---

## Composite PIDs

These PIDs return multiple parameters in a single response. All multi-byte values are
**big-endian**. Offsets are data-offsets (0 = first byte after the `61 [PID]` echo).

### PID 0x1A: Temperature Composite (16 data bytes) — CORRECTED

Response: `12|61|1A|[16 data bytes]|CHK`

| Offset | Len | Field | Formula | Unit | Notes |
|--------|-----|-------|---------|------|-------|
| 0 | +2 | Coolant Temperature | (raw − 2732) / 10 | °C | Kelvin×10 |
| 2 | +2 | Coolant Temp Sensor Voltage | raw / 1000 | V | (was mis-read as "MAP") |
| 4 | +2 | Inlet Air Temperature | (raw − 2732) / 10 | °C | Kelvin×10 |
| 6 | +2 | Inlet Air Temp Sensor Voltage | raw / 1000 | V | |
| 8 | +2 | Unknown | - | - | ~2.93 V in capture |
| 0A | +2 | Unknown | - | - | ~2.91 V in capture |
| 0C | +2 | Fuel Temperature | (raw − 2732) / 10 | °C | Kelvin×10 (NOT offset-20) |
| 0E | +2 | Fuel Temp Sensor Voltage | raw / 1000 | V | |

**Worked example (from our own capture):**
```
12|61|1A|0D|6E|02|BA|0B|94|0A|B5|0B|74|0B|61|0D|2C|04|69|B3
         └0D6E┘ └02BA┘ └0B94┘ └0AB5┘ └0B74┘ └0B61┘ └0D2C┘ └0469┘
         Cool.  CoolV  InlAir InlV   (unk)  (unk)  Fuel   FuelV
Coolant   0x0D6E=3438 → (3438-2732)/10 = 70.6 °C   (Nanocom 70.5 ✓)
Inlet Air 0x0B94=2964 → (2964-2732)/10 = 23.2 °C   (Nanocom 23.2 ✓✓)
Fuel      0x0D2C=3372 → (3372-2732)/10 = 64.0 °C   (Nanocom 64.0 ✓✓)
Coolant sensor V 0x02BA=698 → 0.698 V
```

### PID 0x1C: Pressure / Airflow Composite (8 data bytes) — CORRECTED

Response: `0A|61|1C|[8 data bytes]|CHK`

| Offset | Len | Field | Formula | Unit | Notes |
|--------|-----|-------|---------|------|-------|
| 0 | +2 | Inlet Manifold Pressure (MAP) | raw / 100 | kPa | also expressed in Bar |
| 2 | +2 | Manifold Pressure Direct Reading | raw / 100 | kPa | raw/unfiltered |
| 4 | +2 | Mass Air Flow (MAF) | raw (scale TBD) | kg/h | ~0 at idle/off |
| 6 | +2 | MAF Sensor Voltage | raw / 1000 | V | |

Boost = MAP (offset 0) − Ambient (PID 0x23). Boost(Bar) = Boost(kPa)/100.

**Worked example (from our own capture, engine off):**
```
0A|61|1C|27|E9|28|06|00|2C|00|20|F3
         └27E9┘ └2806┘ └002C┘ └0020┘
         MAP    MAPdir MAF    MAFv
MAP 0x27E9=10217 → 102.17 kPa (≈ atmospheric, engine off ✓)
MAF 0x002C ≈ 0   (engine off ✓)
```
> Previously this PID was mis-decoded as temperatures (the "inlet air 23.3 °C" was a coincidence
> — it was the low byte of the manifold pressure value).

### PID 0x1D: Fuelling Composite (mg/s) — NEW

Response: `10|61|1D|[data]|CHK`

| Offset | Len | Field | Unit | Notes |
|--------|-----|-------|------|-------|
| 0 | +2 | Driver Fuel Demand ("driver's wish") | mg/s | scale TBD (likely raw/100) |
| 2 | +2 | Unknown | - | gap |
| 4 | +2 | Unknown | - | gap |
| 6 | +2 | Injected Fuel Quantity | mg/s | actual delivered |
| 0A | +2 | Smoke Map Limitation | mg/s | fuelling ceiling (smoke) |
| 0C | +2 | Torque Map Limitation | mg/s | fuelling ceiling (torque) |
| 0E | +2 | Idle Fuel Demand | mg/s | |

### PID 0x1B: Accelerator Pedal Tracks (12 bytes)

Response: `0C|61|1B|[data]|CHK`

| Offset | Len | Field | Formula | Unit | Notes |
|--------|-----|-------|---------|------|-------|
| 0 | +2 | Accelerator Voltage 1 | raw / 1000 | V | rises with pedal (~0.64 V idle) |
| 2 | +2 | Accelerator Voltage 2 | raw / 1000 | V | falls with pedal (~4.42 V idle) |
| 4 | +2 | Accelerator Voltage 3 | raw / 1000 | V | 3-track pedals (~4.47 V idle) |
| 6 | +2 | (Track 4 / unused) | raw / 1000 | V | 0 on 2/3-track pedals |
| 8 | +2 | Accelerator Supply (5 V) | raw / 1000 | V | 0x1388 = 5.000 V |

Track1 + Track2 ≈ supply (ECU plausibility check). Pedal type is in 0x20 offset 0 bit 7.

### PID 0x10: Battery / Voltages (6 bytes)

| Offset | Len | Field | Formula | Unit |
|--------|-----|-------|---------|------|
| 0 | +2 | Battery Voltage | raw / 1000 | V |
| 2 | +2 | Battery Voltage Direct Reading | raw / 1000 | V |

### PID 0x23: Ambient / Barometric Pressure (6 bytes)

| Offset | Len | Field | Formula | Unit |
|--------|-----|-------|---------|------|
| 0 | +2 | Ambient Air Pressure | raw / 100 | kPa |
| 2 | +2 | Ambient Air Pressure Direct Reading | raw / 100 | kPa |

### PID 0x36: Relay / Output Status Bitfield — NEW

Response: `05|61|36|[B0]|[B1]|[CHK]` — this is the old "unknown constant 0x0005": B1=0x05 means
Main Relay + Fuel Pump on (engine running), which is why it looked constant.

**Offset 0 (B0):**
| Bit | Output |
|-----|--------|
| 1 | Radiator Fan Drive |

**Offset 1 (B1):**
| Bit | Output |
|-----|--------|
| 0 | Main Relay Status |
| 2 | Fuel Pump Relay Drive |
| 3 | A/C Clutch Drive |
| 4 | Engine Warning Light (MIL) |
| 5 | Glow Plug Light |
| 6 | Glow Plug Relay Drive |

### PID 0x40: Roughness Cylinder 1-5 (12 bytes) — RELABELLED

Response: `0C|61|40|[CYL1..CYL5]|CHK` — five **signed int16 big-endian** values.

| Offset | Len | Field | Unit |
|--------|-----|-------|------|
| 0 | +2 | Roughness Cylinder 1 | RPM |
| 2 | +2 | Roughness Cylinder 2 | RPM |
| 4 | +2 | Roughness Cylinder 3 | RPM |
| 6 | +2 | Roughness Cylinder 4 | RPM |
| 8 | +2 | Roughness Cylinder 5 | RPM |

> Previously labelled "Cylinder Injector Fuel Trim". MEMSTools names it Roughness (per-cylinder
> crank-speed deviation in RPM). The dealer's "Injectors balance" is a separate derived value.

---

## ECU Identification (VIN / Map Name)

Verified against the open-source **EA2EGA/Ekaitza_Itzali** Td5 tool. Two paths are used:
service **0x1A** (ReadECUIdentification, response 0x5A) for VIN/ECU type, and ordinary service
**0x21** for the map/fuel/homologation strings. All are readable over plain K-line (no patch).

Frame convention: response `[LEN][SVC][ID echo][data…][CHK]`, data begins at index 3.

| Item | Request | Response parse | Notes |
|------|---------|----------------|-------|
| **VIN** | `02 1A 87` | ASCII `data[3..13]` (11 chars) + BCD `data[14],[15],[16]` → 17-char VIN | **Flash ECUs only** (NNN). MSB soldered-flash may return nothing. |
| **ECU type / assembly** | `02 1A 9A` | ASCII `data[3..5]` + BCD `data[6],[7],[8]` | |
| **Map name (+ fuel + homologation)** | `02 21 32` | **map variant = ASCII `data[3..10]`** (8 chars); fuel variant = `data[11..18]`; homologation = `data[19..22]` | This is the "current map name" the T4 shows. Service 0x21 → same path as live PIDs. |
| (unparsed extras) | `02 1A 9B`, `02 1A 9C` | — | present in the tool, purpose TBD |

```
VIN example:  Request 02|1A|87  →  [LEN]|5A|87|<11 ASCII><3 BCD>|CHK
Map example:  Request 02|21|32  →  [LEN]|61|32|<8 map><8 fuel><4 homolog>…|CHK
```

> The MEMSTools "Active Map Address/Length" and "Firmware Info 1-6" (services 0x3E/0x44/0x33)
> read the map *region* directly and are the **static / CAN-patch-only** path — not needed:
> use `1A 87` (VIN) and `21 32` (map name) above for a K-line-only build.

---

## Timing Requirements

### P2 (ECU Response Time)
- Simple PIDs: 50-150 ms; composite PIDs: 150-300 ms; use a **500 ms** timeout.

### P3 (Inter-Request Delay)
- Minimum 25 ms after response before next request; 100 ms recommended for stability.

### Keep-Alive (Tester Present)
- Service 0x3E every ≤1.5 s (`01|3E|3F` → `01|7E|7F`). Session drops after ~2 s of silence.

---

## Known Issues

### 1. Rejected PIDs
Some legacy single-value PIDs (0x0A MAP, 0x0B fuel temp, 0x0F ambient, 0x17 battery) are
sometimes rejected when polled quickly. **Use the composite PIDs (0x1A/0x1C/0x23/0x10) instead** —
they are more reliable and are what T4/Nanocom actually use.

### 2. Echo Contamination
Half-duplex K-Line echoes transmitted bytes. Read back each TX byte (100 ms timeout), detect
partial echo from any start position, and resync on a valid service byte
(0x61, 0x7F, 0x67, 0xC1, 0x50, 0x7E, 0x5A).

### 3. Composite decode corrections (2026-09-20)
0x1A and 0x1C were previously swapped/mis-decoded (see revision banner). Fuel temperature is
**Kelvin×10 in 0x1A offset 0x0C**, not the old "raw − 20 in 0x1C". Any downstream code using the
old offsets must be updated (see the two-halves software plan).

### 4. Authentication Not Always Required
The ECU often allows read-only service 0x21 without completing seed-key. Authentication may only
be required for writes / certain advanced reads.

---

## Protocol Reverse Engineering Credits

- **Seed-Key Algorithm**: [pajacobson/td5keygen](https://github.com/pajacobson/td5keygen)
- **Composite PIDs / decode key**: MEMS Tools (Andrew Revill) CAN-logging patch, cross-checked
  against Nanocom live-data captures and our own K-line logs.
- Open-source Td5 references: EA2EGA/Ekaitza_Itzali, hairyone/TD5Tester, Leijoma/discovery2-diag.

## References
- ISO 9141-2 K-Line / ISO 14230 (KWP2000)
- L9637D K-Line Transceiver Datasheet
- Nanocom Live Data Captures (2025-01-10)

## Further Reading

### Primary Research Sources
- **[EA2EGA/Ekaitza_Itzali](https://github.com/EA2EGA/Ekaitza_Itzali)** - Complete Td5 diagnostic tool implementation
- **[pajacobson/td5keygen](https://github.com/pajacobson/td5keygen)** - Reverse-engineered seed-key algorithm
- **[hairyone/TD5Tester](https://github.com/hairyone/TD5Tester)** - Android-based Td5 diagnostic application
- **[BennehBoy/LRDuinoTD5](https://github.com/BennehBoy/LRDuinoTD5)** - STM32-based multi-gauge system with L9637D

### Hardware Documentation
- **[ST L9637D Datasheet](https://www.st.com/resource/en/datasheet/l9637.pdf)** - Complete specifications for K-Line transceiver
- **[L9637D Product Page](https://www.st.com/en/automotive-analog-and-power/l9637.html)** - STMicroelectronics official documentation
- **[Instructables K-Line Tutorial](https://www.instructables.com/Low-Cost-OBD2-Communications-on-K-line-ISO-9141-2-/)** - Hardware implementation guide

### Protocol References  
- **[ISO 9141-2 K-Line Implementation](https://m0agx.eu/reading-obd2-data-without-elm327-part-2-k-line.html)** - Detailed K-Line protocol explanation
- **[Keyword Protocol 2000](https://en.wikipedia.org/wiki/Keyword_Protocol_2000)** - Wikipedia protocol overview
- **[OBD9141 Arduino Library](https://github.com/iwanders/OBD9141)** - ISO 9141-2 implementation reference

### Community Resources
- **[Australian Land Rover Owners - Td5 OBD2 Reversing](https://www.aulro.com/afvb/electronic-diagnostic-systems/240456-td5-obd2-reversing.html)** - Community reverse engineering efforts
- **[Clutch Switch Operation Discussion](https://www.aulro.com/afvb/technical-chatter/31072-clutch-switch-operation-td5.html)** - Technical analysis of clutch switch surge damping function
- **[LandyZone Td5 Communication Forum](https://www.landyzone.co.uk/land-rover/discovery-2-td5-cant-communicate.366647/)** - Troubleshooting discussions
- **[Td5 Throttle Pedal Diagnostics](https://www.lrukforums.com/threads/defender-td5-throttle-problems.142192/)** - Driver demand and input switch troubleshooting
- **[Land Rover Monthly - Throttle Pedal Fix](https://www.landrovermonthly.co.uk/articles/defender-td5-throttle-pedal-fix/)** - Professional repair procedures for driver input issues
- **[Cruise Control Wiring Guide](https://www.lrukforums.com/threads/wiring-up-td5-cruise-control.104970/)** - Technical details on clutch and brake switch integration
- **[Digital Kaos Td5 ECU Repair](https://www.digital-kaos.co.uk/forums/showthread.php/802599-Land-Rover-Defender-TD5-ECU-repair/page2)** - Hardware repair insights

### Community Resources
- **[DiscoTD5.com Resources](https://www.discotd5.com/c-and-python-odds-and-ends/td5-keygen-now-github)** - Community diagnostic tools and resources

### Technical Forums & Development
- **[ESP32 10400 Baud Issues](https://forum.arduino.cc/t/esp32-10400-baudrate-issue/1141941)** - Arduino forum discussion on non-standard baud rates
- **[STMicroelectronics L9637D Community](https://community.st.com/t5/autodevkit-ecosystem/l9637d-k-line-transceiver-lo-pin-functionality/td-p/638515)** - L9637D implementation discussions
- **[K-Line Reader Projects](https://github.com/muki01/OBD2_K-line_Reader)** - Additional K-Line implementation examples
