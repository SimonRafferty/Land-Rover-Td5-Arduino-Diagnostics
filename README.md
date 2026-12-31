# Td5-Diagnostic-App

> This project is published in two places with the same contents: [Td5-Diagnostic-App](https://github.com/SimonRafferty/Td5-Diagnostic-App) and [Land-Rover-Td5-Arduino-Diagnostics](https://github.com/SimonRafferty/Land-Rover-Td5-Arduino-Diagnostics). You can use either. Please report problems on the [Td5-Diagnostic-App issues page](https://github.com/SimonRafferty/Td5-Diagnostic-App/issues).

An open-source OBD2 scanner for Land Rover Td5 vehicles - live data, fault codes, and the parameters unique to the Td5, at a fraction of the cost of a NanoCom. Compatible with ELM327 apps, with its own built-in web app and an Android app.

An OBD2 scanner has become an essential part of most vehicle owners' toolkit. However, if you own a Land Rover Td5, your options are limited and expensive.

NanoCom from BlackBox Solutions is the go-to for most people, but it's pricey. If you want to re-map your engine it's good value - but most people just want to read live data and read/clear Diagnostic Trouble Codes (DTCs). On any other vehicle a simple ELM327 scanner and a phone app cost next to nothing; Td5 owners have had to fork out £600+ for a NanoCom. This project is a low-cost alternative - one you can leave in the Land Rover without worrying that it'll get wet, damaged or stolen.

Along with the matching hardware (a K-Line interface + ESP32-S3), it plugs into the Td5 diagnostic socket and emulates an ELM327 scanner. Unlike generic OBD2 apps, the app here also shows the information unique to the Td5, and reads and clears DTCs - completely free and open source.

**From January 2027, Td5-Now Dongles will be available to buy here: [PSI Design Limited](https://psi-design.co.uk/product/td5-now-diagnostic-dongle/)**

## Updating your dongle

**[Click here to update your dongle to the latest firmware](https://simonrafferty.github.io/Td5-Diagnostic-App/flash/)**

Open the link in **Google Chrome** or **Microsoft Edge** on a computer, plug the dongle into the computer with a USB-C cable, and click **Install** - the page walks you through it in four simple steps. Updating keeps your stored fuel-economy history. (The version your dongle is running is shown at the bottom of the app.)

## Connecting to the Dongle

The dongle hosts the whole app itself, so the main way to use it is to open a web page it serves over its own WiFi - there's nothing to install.

### The main way - web page over WiFi (works on everything)

1. Connect your phone, tablet or PC to the open WiFi network **`OBDII`** (no password).
2. Open a browser and go to **http://11.1.1.1**.

That's it - the app loads straight from the dongle and connects itself. No app to install, no Bluetooth pairing. This works the same on **iPhone, iPad, Android and PC**.

> While you're on the dongle's WiFi your device has no internet, so online fault-code look-ups won't work. On Android you can connect over Bluetooth instead (see below) to keep your internet.

### iPhone and iPad

The WiFi web page above is the **only** way to connect on an iPhone or iPad - just join **`OBDII`** and open **http://11.1.1.1**; Safari handles it perfectly.

### Android - WiFi or the app

On Android you have two options:

- **Web page over WiFi** - exactly as above: join **`OBDII`** and open **http://11.1.1.1**. Nothing to install.
- **The Android app over Bluetooth** - install the [APK](Td5-Diagnostics-debug.apk) (see *Installing the Android App* below), open it, tap **Connect** and choose **OBDII**. Because this connects over Bluetooth, your phone stays on its normal mobile data, so online DTC look-ups keep working.

> The dongle serves **one connection at a time** - whichever you connect with first (WiFi or Bluetooth) is used for that session, and the other is disabled until the dongle restarts (which it does each time the engine starts).

## Installing the Android App

The app isn't on the Google Play Store yet - I'll upload it there in due course to make installing and updating easy. In the meantime you can "side-load" it directly, which only takes a minute:

1. On your Android phone or tablet, download [**Td5-Diagnostics-debug.apk**](Td5-Diagnostics-debug.apk) from this repository (open the link, then tap the download button).
2. Open it from your Downloads. Android will warn you it's from an "unknown source" - this is normal for any app installed outside the Play Store.
3. Follow the prompt to Settings and allow "Install unknown apps" for your browser (or Files app), then go back and tap Install.
4. Open Td5 Diagnostics, tap **Connect**, and choose **OBDII** from the list.

Because this is a debug build it isn't signed for the Play Store, so that "unknown source" warning is expected and safe to accept. Once the Play Store version is live I'll link to it from here (Google can take a while to approve an app).

## What the App Does

There are four simple tabs - swipe left and right to move between them:

- **Fault Codes** - read and clear DTCs, each with a plain-English description of the Td5 fault and a link to look it up online. Once connected it also shows the vehicle's VIN and current fuel-map name (where the ECU provides them).
- **Available Data** - every parameter the ECU will give you, including the extras unique to the Td5 - injector balance, accelerator tracks, EGR and wastegate, glow-plug and relay states, sensor voltages, idle-speed error and more - plus calculated values like turbo boost and live fuel economy (instantaneous, a rolling 50-mile average (paused while stationary), and trip fuel used). Tick what you'd like to see and/or graph, and pick your units.
- **Live Data** - your chosen parameters, updating live.
- **Graphs** - up to four auto-scaling charts so you can watch how things move (boost, temperatures, injector balance and so on).

### Logging

On the **Available Data** tab there's a single **Log displayed items to CSV** tick box. Tick it and everything you've chosen to display is written to a timestamped CSV file, in your selected units - handy for looking at a fault after a drive, or comparing readings over time.

- **In the Android app**, the file is saved straight to the phone's **Documents** folder as `Td5_Log_<date>_<time>.csv` (open it with the Files app, or copy it off over USB).
- **In the web page**, tick to start, then use **Download log now** - or simply untick - to save the file to your browser's Downloads.

## Screenshots

| Fault Codes | Available Data |
|:-----------:|:--------------:|
| ![Fault Codes screen](DTC.jpg) | ![Available Data screen](Available_Data.jpg) |
| **Live Data** | **Graphs** |
| ![Live Data screen](Live_Data.jpg) | ![Graphs screen](Graph.jpg) |

## What's in this Repository

| Item | Contents |
|--------|----------|
| `Firmware/` | The ESP32-S3 dongle firmware (Arduino). It turns the K-Line interface into an ELM327 that apps can talk to over **Bluetooth**, and also hosts the web app over **WiFi** (open `OBDII` network, http://11.1.1.1). |
| `App/` | The Android app project (built with Capacitor) used to produce the APK. |
| `Hardware V3/` | The complete dongle design: schematic, PCB gerbers, BOM, pick-and-place, and 3D-printable case halves. |
| [`Td5-Diagnostics-debug.apk`](Td5-Diagnostics-debug.apk) | The ready-to-install Android app. |
| `flash/` | The web flasher page and the firmware images it installs. |
| [`TD5_PROTOCOL_REFERENCE.md`](TD5_PROTOCOL_REFERENCE.md) | How to talk to the Td5 ECU: start-up, authentication and PID decoding. |

## The Hardware

The current version is V3: a single board carrying an ESP32-S3-MINI-1-N8 module, an L9637D K-Line transceiver, a 12V to 3.3V switching regulator and a USB-C socket for updates. It connects to the Td5 diagnostic line - OBD pin 7, or pin B18 on the ECU.

The dongle can be left plugged in. It goes to sleep about 5 minutes after the engine stops, and wakes when the engine starts and the alternator begins charging. Switching on the ignition alone doesn't wake it. On USB power alone it also sleeps after about 5 minutes - unplug it and plug it back in to wake it.

Everything needed to build one - schematic, PCB gerbers, BOM, pick-and-place file and 3D-printable case - is in the [Hardware V3](Hardware%20V3) folder.

### Main Parts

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

## Building From Source

**Firmware:** open `Firmware/Td5_Diagnostic/Td5_Diagnostic.ino` in the Arduino IDE, select the **XIAO_ESP32S3** board and upload. That board setting is right for the V3 hardware too. (With "ESP32S3 Dev Module" you must also set USB CDC On Boot to Enabled, or there is no serial output.) You'll need the *NimBLE-Arduino* library; everything else is built into the ESP32 core. The web app the dongle serves over WiFi is embedded as `webapp_html.h`, already in the repo, so it builds as-is. If you change the app, regenerate that header with `python Firmware/tools/embed_webapp.py` before rebuilding.

**Publishing a firmware update** to the web flasher: run `python Firmware/tools/publish_firmware.py`. It stamps a date-based version into `config.h`, re-embeds the app, compiles against the Arduino IDE's sketchbook libraries and copies the four flash images plus `manifest.json` into `flash/`. Commit and push, and the update page serves the new version about a minute later.

**Android app:** the app is `App/www/index.html` plus a small Bluetooth bridge that lets the native APK reach the phone's Bluetooth stack (an Android WebView has no Web Bluetooth). To rebuild the APK, run `npm install` in the `App` folder, then `npm run sync`, and build with Android Studio (or `gradlew assembleDebug`).

## App Interfaces

- **BLE**: device name `OBDII`, service `FFF0`, notify characteristic `FFF1`, write characteristic `FFF2`
- **WiFi**: the web app sends ELM327 commands to the dongle as HTTP `POST` requests to `/elm`
- **Standard OBD data** is available through the usual OBD service 01 requests, and Td5-specific values through service 22. The service 22 list is in [`Td5_Diagnostic_PIDs.csv`](Firmware/Td5_Diagnostic/Td5_Diagnostic_PIDs.csv)

## Vehicle Compatibility

- **Land Rover Defender**, Td5 engine (1998-2006)
- **Land Rover Discovery 2**, Td5 engine (1998-2004)

MSB series (fixed programming) and NNN series (flash programmable) ECUs use the same protocol. Not every value is available on every vehicle.

## Troubleshooting

- **No serial output**: check the board selection and USB CDC On Boot, see Building From Source.
- **WiFi network disappears**: the dongle has gone to sleep. Start the engine, or replug the USB cable.
- **No ECU response**: turn the ignition on, then check the K-Line, ground and 12V connections. The K-Line should sit near 12V when idle.
- **ECU still in a diagnostic session**: another tool was connected recently. Wait 10 seconds, or turn the ignition off and on.
- **Authentication failure**: check for electrical noise and poor connections. The algorithm itself should not need changing.

## Safety and Disclaimer

- Do not rely on this project for safety-critical functions or diagnostics.
- The protocol was worked out by reverse engineering, and readings may be inaccurate on some vehicles.
- You use this software and hardware at your own risk. Incorrect wiring can damage the ECU or vehicle.
- You are responsible for complying with local laws and regulations.
- This project is not affiliated with Land Rover or any diagnostic tool manufacturer. Trademarks belong to their respective owners.

Released under the MIT License, see `LICENSE`.

## Contributing and Support

Issues and pull requests are welcome. When reporting a problem, please include the serial log, your ECU part number and details of your hardware.

**Acknowledgments**: this project builds on community reverse-engineering work, including the projects and forum discussions listed in the protocol reference.
