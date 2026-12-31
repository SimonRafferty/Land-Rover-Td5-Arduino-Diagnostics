# Land Rover Td5 Diagnostics for ESP32

An open-source diagnostic dongle for Land Rover vehicles with the Td5 engine. It plugs into the diagnostic socket, talks to the engine ECU over its K-Line connection, and shows live data and fault codes on a phone, tablet or PC over **WiFi** or **Bluetooth (BLE)**.

> **The firmware, apps and hardware files are in [Td5-Diagnostic-App](https://github.com/SimonRafferty/Td5-Diagnostic-App).** That repository holds the one definitive copy. This one covers how the dongle works and how to talk to the Td5 ECU.

## What It Does

- Reads and clears Td5 fault codes, with plain-English descriptions
- Shows live data, including values unique to the Td5 such as cylinder balance, accelerator tracks, and EGR and wastegate positions
- Calculates turbo boost and fuel economy
- Hosts its own web app over WiFi, so there is nothing to install
- Emulates an ELM327 adapter over BLE, for the Td5 Diagnostics Android app and compatible OBD apps
- Sleeps when the engine is off, so it can be left plugged in

## Using the Dongle

**WiFi (iPhone, iPad, Android or PC):** join the open network **`OBDII`**, then browse to **http://11.1.1.1**.

**Bluetooth (Android):** install the [Td5 Diagnostics app](https://github.com/SimonRafferty/Td5-Diagnostic-App#installing-the-android-app), tap **Connect** and choose **OBDII**. Your phone keeps its internet connection.

The dongle serves one connection at a time. Whichever connects first, WiFi or Bluetooth, is used until the dongle restarts.

**Updating:** use the [web flasher](https://simonrafferty.github.io/Td5-Diagnostic-App/flash/) in Chrome or Edge on a computer, with the dongle connected by USB-C.

## Hardware (V3)

The current board is a single PCB that fits an OBD plug housing. The gerbers, parts list, placement file, schematic and 3D-printable case are in [Hardware V3](https://github.com/SimonRafferty/Td5-Diagnostic-App/tree/main/Hardware%20V3).

| Function | Part |
|---|---|
| Processor, WiFi and BLE | ESP32-S3-MINI-1-N8 module, 8MB flash |
| K-Line transceiver | L9637D, with 510Ω pull-up to +12V and 27V Zener clamp |
| Power supply | AP63200 switching regulator, 12V to 3.3V |
| Engine-running detection | TLV3691 comparator, switching at about 13.5V |
| Battery voltage sensing | 47k / 10k divider |
| USB | USB-C, for power, updates and debug output |

The 12V and USB supplies are separated by diodes.

### Pin Assignments

| GPIO | Function |
|---|---|
| 1 | K-Line receive, from L9637D pin 1 (RX) |
| 2 | K-Line transmit, through 1kΩ to L9637D pin 4 (TX) |
| 4 | Battery voltage sense |
| 5 | Comparator output, high when the alternator is charging |
| 19, 20 | USB |
| 0 | BOOT button |

### Vehicle Connections

- **OBD port**: pin 7 (K-Line), pins 4 and 5 (ground), pin 16 (+12V)
- The K-Line is also available at the ECU: pin B18 (pink wire) on the black connector, C0658

### Sleep and Wake

The dongle goes to sleep after about 5 minutes with no ECU communication and a battery voltage below 13.0V. It wakes when the engine starts and the alternator raises the voltage above about 13.5V. Switching on the ignition alone does not wake it.

On USB power alone it also sleeps after about 5 minutes, and the WiFi network and COM port disappear. Unplug it and plug it back in to wake it.

## Building the Firmware

1. Download [Td5-Diagnostic-App](https://github.com/SimonRafferty/Td5-Diagnostic-App) and open `Firmware/Td5_Diagnostic/Td5_Diagnostic.ino` in the Arduino IDE.
2. In Boards Manager, install **esp32 by Espressif Systems**. The current release is built with version 3.0.5.
3. In Library Manager, install **NimBLE-Arduino**.
4. Select the **XIAO_ESP32S3** board, leave its other settings at their defaults, and upload. This setting is also correct for the V3 board.
5. Open the Serial Monitor at **115200 baud**. A healthy start reports the `OBDII` WiFi network and BLE advertising.

If you select "ESP32S3 Dev Module" instead, set USB CDC On Boot to **Enabled**, Flash Size to **8MB** and PSRAM to **Disabled**. With that board's default settings the firmware runs but prints nothing over USB.

Build options are in `config.h`. For bench work, set `ENABLE_DEEP_SLEEP` to 0 to keep the dongle awake.

## App Interfaces

- **BLE**: device name `OBDII`, service `FFF0`, notify characteristic `FFF1`, write characteristic `FFF2`
- **WiFi**: the web app sends ELM327 commands to the dongle as HTTP `POST` requests to `/elm`
- **Standard OBD data** is available through the usual OBD service 01 requests, and Td5-specific values through service 22. The service 22 list is in [`Td5_Diagnostic_PIDs.csv`](https://github.com/SimonRafferty/Td5-Diagnostic-App/blob/main/Firmware/Td5_Diagnostic/Td5_Diagnostic_PIDs.csv)

## ECU Protocol

### Communication
- **Baud rate**: 10400, 8N1
- **Fast init**: 300ms idle, then K-Line LOW for 25ms and HIGH for 25ms
- **Init frame**: `81 13 F7 81 0C`, expected response `03 C1 57 8F AA`
- **Start diagnostics**: `02 10 A0 B2`
- **Checksum**: sum of all bytes, modulo 256
- **Keep-alive**: service 0x3E every 1.5 seconds
- **Minimum gap** between an ECU response and the next request: 25ms

### Seed-Key Authentication

The ECU sends a seed and expects a matching key before it will provide data. The algorithm is from [pajacobson/td5keygen](https://github.com/pajacobson/td5keygen):

```cpp
uint16_t calculateTd5Key(uint16_t seed) {
  uint16_t tmp = 0;
  uint8_t count = ((seed >> 0xC & 0x8) | (seed >> 0x5 & 0x4) |
                   (seed >> 0x3 & 0x2) | (seed & 0x1)) + 1;

  for (uint8_t idx = 0; idx < count; idx++) {
    uint8_t tap = ((seed >> 1) ^ (seed >> 2) ^ (seed >> 8) ^ (seed >> 9)) & 1;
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

### Live Data PIDs

More detail is in `TD5_PROTOCOL_REFERENCE.md` and `Td5_PID_List.txt`. This table is more recent, so use it where they differ.

Live data is read with service 0x21. All multi-byte values are big-endian. Offsets count from the first data byte after the `61 [PID]` echo.

| PID | Contents |
|---|---|
| 0x09 | Engine speed, rpm |
| 0x0D | Vehicle speed, km/h (1 byte) |
| 0x10 | Battery voltage, mV (offset 0) |
| 0x1A | Coolant (offset 0), inlet air (offset 4) and fuel (offset 12) temperatures: (raw − 2732) / 10 °C |
| 0x1B | Accelerator pedal tracks 1, 2 and 3 (offsets 0, 2, 4) and 5V sensor supply (offset 8): raw / 1000 V |
| 0x1C | Manifold pressure (offset 0): raw / 100 kPa. Air flow (offset 4): scale not confirmed |
| 0x1D | Fuelling: driver demand (offset 0) and injected quantity (offset 6) |
| 0x1E | Input switches, see below |
| 0x21 | Idle speed error, rpm (signed) |
| 0x23 | Ambient pressure (offset 0): raw / 100 kPa |
| 0x36 | Relay and output status bits |
| 0x37 | EGR position: raw / 100 % |
| 0x38 | Wastegate position: raw / 100 % |
| 0x40 | Per-cylinder balance, 5 signed values |

Boost pressure is manifold pressure minus ambient pressure.

**Input switches (PID 0x1E):**

| Switch | Byte offset | Bit | Active when |
|---|---|---|---|
| Brake pedal | 1 | 7 | 0 |
| Second brake switch | 0 | 0 | 0 |
| Clutch pedal | 0 | 1 | 0 |
| Cruise control master | 0 | 2 | 1 |
| Cruise set | 0 | 3 | 1 |
| Cruise resume | 0 | 4 | 1 |
| A/C request | 1 | 3 | 1 |

## Vehicle Compatibility

- **Land Rover Defender**, Td5 engine (1998-2006)
- **Land Rover Discovery 2**, Td5 engine (1998-2004)

MSB series (fixed programming) and NNN series (flash programmable) ECUs use the same protocol. Not every value is available on every vehicle.

## Troubleshooting

- **No serial output**: check the board selection and USB CDC On Boot, see Building the Firmware.
- **WiFi network disappears**: the dongle has gone to sleep. Start the engine, or replug the USB cable.
- **No ECU response**: turn the ignition on, then check the K-Line, ground and 12V connections. The K-Line should sit near 12V when idle.
- **ECU still in a diagnostic session**: another tool was connected recently. Wait 10 seconds, or turn the ignition off and on.
- **Authentication failure**: check for electrical noise and poor connections. The algorithm itself should not need changing.

## Technical References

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

## Safety and Disclaimer

- Do not rely on this project for safety-critical functions or diagnostics.
- The protocol was worked out by reverse engineering, and readings may be inaccurate on some vehicles.
- You use this software and hardware at your own risk. Incorrect wiring can damage the ECU or vehicle.
- You are responsible for complying with local laws and regulations.
- This project is not affiliated with Land Rover or any diagnostic tool manufacturer. Trademarks belong to their respective owners.

Released under the MIT License, see `LICENSE`.

## Contributing and Support

Issues and pull requests are welcome. When reporting a problem, please include the serial log, your ECU part number and details of your hardware.

**Acknowledgments**: this project builds on community reverse-engineering work, including the projects and forum discussions listed above.
