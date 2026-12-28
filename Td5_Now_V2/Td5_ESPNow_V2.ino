/*
 * ============================================================
 *  Td5_ESPNow_V2  -  DIFFERENCES FROM V1 (Td5_ESPNow.ino) - keep in sync!
 * ============================================================
 *  The ESP-NOW / ECU data interface is BYTE-IDENTICAL to V1. All packet
 *  structs, message types, broadcast functions, the Td5State machine,
 *  pollECUData(), and the td5comm/keygen/parameters files are UNCHANGED.
 *  Any future protocol change MUST be applied to BOTH sketches.
 *
 *  New V2 hardware (PCB rev):
 *    D3 (GPIO4) = battery divider tap (47k/10k, x5.7). Read via
 *                 analogReadMilliVolts, Serial-debug only (not broadcast).
 *    D4 (GPIO5) = TLV3691 comparator (push-pull), HIGH when Vbat > ~13.5V
 *                 (alternator charging). EXT0 deep-sleep wake + sleep gate.
 *    Regulator  = 7805 -> K7805-500 switcher (lower Iq, no firmware impact).
 *
 *  Power-management changes vs V1:
 *    - Wake source : timer poll (10s)      -> ext0 on D4 rising HIGH.
 *    - Sleep entry : 10 min no-ECU         -> 5 min no valid ECU comms
 *                                             AND D4 == LOW.
 *    - Activity ts : lastSuccessfulECUComm + everConnectedToECU
 *                    -> lastActivityMs (also reset while D4 HIGH).
 *    - Removed     : tryECUConnectionMinimal(), wasInSleepMode,
 *                    sleepCycleCount, SLEEP_TIMEOUT_MS, SLEEP_DURATION_US.
 *    - setup()     : single FULL-init path (power-up and EXT0 wake);
 *                    gauge sweep skipped on EXT0 wake.
 *    - Added       : bootCount (RTC), readBatteryVoltage(),
 *                    checkSleepCondition().
 * ============================================================
 */

/*
 * Land Rover Td5 ECU Interface with ESP-NOW Broadcasting
 * Extended version with wireless data transmission capabilities
 *
 * ESP-NOW Data Broadcasting Features:
 * - Broadcast mode for multiple recipients (no MAC address pairing required)
 * - Structured message schema with 5 data packet types
 * - Configurable transmission intervals
 * - Message sequencing and error detection
 * - Maintains all original ECU interface functionality
 *
 * Message Schema:
 * - FUELLING (0x01): Speed, RPM, injection, MAF, throttle
 * - INPUTS (0x02): Brake switches, clutch, handbrake, gear position
 * - TEMPERATURES (0x03): Coolant, fuel, inlet, ambient temps, battery
 * - PRESSURES (0x04): MAP, AAP, boost, reference voltage
 * - ACTUATORS (0x05): EGR, wastegate positions
 *
 * Packet Structure (max 250 bytes ESP-NOW limit):
 * [Header: 8 bytes] [Data Payload: variable] [Checksum: 1 byte]
 *
 * Recipients can filter by message type and implement their own
 * processing logic for adaptive cruise control, data logging, etc.
 */

#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>          // For esp_wifi_set_channel - more reliable than WiFi.setChannel
#include <esp_sleep.h>         // For deep sleep functionality
#include "driver/rtc_io.h"     // For rtc_gpio_* (ext0 wake pin pull config)
#include "td5comm.h"           // LRDuinoTD5 library for ECU communication
#include "td5_parameters.h"    // Structured PID definitions with scaling

// Forward declaration for Arduino IDE prototype generation (must be before any functions)
typedef struct PidEntry PidEntry;

#define DEBUG_LED_PIN LED_BUILTIN

// =====================================================
// V2 POWER MANAGEMENT (comparator-gated deep sleep)
// =====================================================
// Reduces battery drain from ~150-190mA to deep-sleep levels.
//
// Behaviour:
// - Wake from deep sleep on D4 (GPIO5) rising HIGH: the TLV3691 comparator
//   trips when Vbat > ~13.5V (engine started / alternator charging).
// - Enter deep sleep after 5 min of no valid ECU comms AND D4 == LOW
//   (engine off / not charging).
// - The inactivity timer resets on valid ECU comms OR while D4 is HIGH,
//   so a full 5-minute window is required only after the engine stops.
// NOTE: the dongle wakes on ENGINE START, not on ignition-on alone
//       (~12.4V keeps D4 LOW), which matches the comparator design.
// =====================================================

// --- V2 pin assignments (XIAO ESP32-S3; Arduino D-pin -> GPIO) ---
#define PIN_VBAT_SENSE  GPIO_NUM_4   // D3 - ADC1_CH3, battery divider tap (47k/10k)
#define PIN_CHG_SENSE   GPIO_NUM_5   // D4 - RTC-capable, TLV3691 out / EXT0 wake

// --- Sleep timing ---
#define INACTIVITY_TIMEOUT_MS   (5UL * 60UL * 1000UL)  // 5 min no-ECU + D4 low => sleep

// --- D3 battery-sense scaling & debug (Serial ONLY - never broadcast) ---
#define ENABLE_VBAT_DEBUG       1      // set 0 to drop the Serial print entirely
#define VBAT_DIVIDER_RATIO      5.7f   // Vbat = Vadc * (47+10)/10
#define VBAT_READ_INTERVAL_MS   2000
#define VBAT_ADC_SAMPLES        8

// RTC memory survives deep sleep but is reset on power cycle.
RTC_DATA_ATTR uint32_t bootCount = 0;  // increments on every boot (power-up or EXT0 wake)

// Track ESP-NOW initialization state
bool espNowInitialized = false;

// Single activity timestamp driving the sleep decision (replaces V1's
// lastSuccessfulECUComm + everConnectedToECU). Reset on valid ECU comm or D4 HIGH.
unsigned long lastActivityMs = 0;

// Create Td5Comm instance for ECU communication
Td5Comm td5;

// Protocol constants (used by library)
#define DATA_TIMEOUT 5000            // Connection lost if no ECU data for 5 seconds

// ESP-NOW Configuration
#define ESPNOW_CHANNEL 1  // Valid channels are 1-13 (channel 0 = auto, unreliable for ESP-NOW)
// Event-driven broadcasting: ESP-NOW now broadcasts immediately when data changes (no timer)
uint8_t broadcastAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};  // Broadcast to all

// ESP-NOW Message Types
enum Td5MessageType {
  TD5_MSG_NONE = 0x00,          // No data needed
  TD5_MSG_FUELLING = 0x01,
  TD5_MSG_INPUTS = 0x02,
  TD5_MSG_TEMPERATURES = 0x03,  // Also used by climate control (10s minimum interval)
  TD5_MSG_PRESSURES = 0x04,
  TD5_MSG_ACTUATORS = 0x05,
  TD5_MSG_STATUS = 0x06
};

// Display Priority Message (received from gauge)
struct __attribute__((packed)) DisplayPriorityMessage {
  uint8_t messageType;        // 0x10 = Display Priority Update
  uint8_t currentMsgType;     // Current screen (0x00-0x06)
  uint8_t prevMsgType;        // Previous screen (swipe right)
  uint8_t nextMsgType;        // Next screen (swipe left)
};

// ESP-NOW Packet Header Structure (8 bytes)
struct __attribute__((packed)) Td5PacketHeader {
  uint32_t timestamp;      // 4 bytes: millis() when packet created
  uint16_t sequence;       // 2 bytes: incrementing sequence number
  uint8_t messageType;     // 1 byte: Td5MessageType enum
  uint8_t dataLength;      // 1 byte: length of data payload
};

// Data Payload Structures - RAW ECU VALUES, display does conversion
struct __attribute__((packed)) Td5FuellingData {
  uint16_t vehicleSpeed;      // km/h (raw ECU value)
  uint16_t engineRPM;         // RPM (raw ECU value)
  uint16_t injectionQuantity; // raw ECU value (÷100 = mg/stroke)
  uint16_t manifoldAirFlow;   // raw ECU value (÷1000 = g/s, ÷278 = kg/h)
  uint16_t driverDemand;      // raw ECU value (÷100 = %)
};

struct __attribute__((packed)) Td5InputsData {
  uint8_t switchStates;       // Bit field: brake, cruise brake, clutch, handbrake, A/C, cruise, neutral
  uint8_t gearPosition;       // 0=Park, 1=Reverse, 2=Neutral, 3=Drive, etc.
  uint8_t reserved[2];        // For future expansion
};

struct __attribute__((packed)) Td5TemperaturesData {
  int8_t coolantTemp;         // °C (must match gauge: int8_t)
  int8_t fuelTemp;            // °C (must match gauge: int8_t)
  int8_t inletAirTemp;        // °C (must match gauge: int8_t)
  int8_t ambientTemp;         // °C (must match gauge: int8_t)
  uint16_t batteryVoltage;    // mV
};

struct __attribute__((packed)) Td5PressuresData {
  uint16_t manifoldPressure;  // kPa
  uint16_t ambientPressure;   // kPa
  int16_t boostPressure;      // kPa (calculated) - negative = vacuum
  uint16_t referenceVoltage;  // mV
};

struct __attribute__((packed)) Td5ActuatorsData {
  uint16_t egrPosition;       // % * 100
  uint16_t wastegatePosition; // % * 100
  uint8_t reserved[4];        // For future actuators
};

struct __attribute__((packed)) Td5StatusData {
  uint8_t connectionState;    // TD5_DISCONNECTED, TD5_CONNECTED, etc.
  uint8_t errorCode;          // Last ECU error code received (must match gauge field name)
  uint32_t uptime;            // Seconds since successful connection (must match gauge: uint32_t)
};

// Complete ESP-NOW packet structure (NO CHECKSUM - gauge doesn't expect it)
struct __attribute__((packed)) Td5EspNowPacket {
  Td5PacketHeader header;
  union {
    Td5FuellingData fuelling;
    Td5InputsData inputs;
    Td5TemperaturesData temperatures;
    Td5PressuresData pressures;
    Td5ActuatorsData actuators;
    Td5StatusData status;
    uint8_t rawData[240];     // Maximum payload size
  } payload;
};

// Communication state
enum Td5State {
  TD5_DISCONNECTED,
  TD5_INITIALIZING,
  TD5_AUTHENTICATING,
  TD5_CONNECTED,
  TD5_CONNECTION_LOST,  // NEW: Timeout detected, clearing stale data
  TD5_ERROR
};

// State tracking with timeout management
struct StateInfo {
  Td5State state;
  unsigned long stateEnterTime;
  unsigned long lastECUResponse;
  uint8_t retryCount;
};

// Global variables
Td5State currentState = TD5_DISCONNECTED;
unsigned long lastDataRequest = 0;

// State tracking
StateInfo stateInfo = {TD5_DISCONNECTED, 0, 0, 0};

// ESP-NOW statistics
uint16_t espNowSequence = 0;
uint32_t totalPacketsSent = 0;
uint32_t totalPacketErrors = 0;
unsigned long connectionStartTime = 0;

// Live data variables (same as original)
uint16_t vehicleSpeed = 0;
bool brakePedalPressed = false;
bool cruiseBrakePressed = false;
bool clutchPedalPressed = false;
bool handbrakeEngaged = false;
bool airConRequest = false;
bool cruiseControlOn = false;
bool neutralSelected = false;
uint8_t gearPosition = 0;
uint16_t engineRPM = 0;
int16_t coolantTemp = 0;
int16_t fuelTemp = 0;
int16_t inletAirTemp = 0;
int16_t ambientTemp = 0;
uint16_t batteryVoltage = 0;
uint16_t referenceVoltage = 0;
uint16_t manifoldPressure = 0;
uint16_t ambientPressure = 0;
int16_t boostPressure = 0;  // Can be negative (vacuum) at idle
uint16_t manifoldAirFlow = 0;
uint16_t injectionQuantity = 0;
uint16_t driverDemand = 0;
uint16_t egrPosition = 0;
uint16_t wastegatePosition = 0;

// Previous values for change detection
uint16_t prev_vehicleSpeed = 0;
uint16_t prev_engineRPM = 0;
uint16_t prev_injectionQuantity = 0;
uint16_t prev_manifoldAirFlow = 0;
uint16_t prev_driverDemand = 0;
uint8_t prev_switchStates = 0;
int16_t prev_coolantTemp = 0;
int16_t prev_fuelTemp = 0;
int16_t prev_inletAirTemp = 0;
int16_t prev_ambientTemp = 0;
uint16_t prev_batteryVoltage = 0;
uint16_t prev_manifoldPressure = 0;
uint16_t prev_ambientPressure = 0;
int16_t prev_boostPressure = 0;
uint16_t prev_referenceVoltage = 0;
uint16_t prev_egrPosition = 0;
uint16_t prev_wastegatePosition = 0;

// Data validity flags - only broadcast when we have received valid data from ECU
bool validFuellingData = false;
bool validInputsData = false;
bool validTemperaturesData = false;
bool validPressuresData = false;
bool validActuatorsData = false;

// Clear all validity flags (called on connection loss/timeout)
void clearAllValidityFlags() {
  validFuellingData = false;
  validInputsData = false;
  validTemperaturesData = false;
  validPressuresData = false;
  validActuatorsData = false;
  Serial.println("All validity flags cleared - stale data will not be broadcast");
}

// ECU data tracking
unsigned long lastECUDataReceived = 0;  // Track last successful ECU response (for info only)

// Display-driven priority system (for ESP-NOW feedback from gauge)
uint8_t currentDisplayMsgType = TD5_MSG_NONE;  // Current screen on display
uint8_t prevDisplayMsgType = TD5_MSG_NONE;     // Previous screen (swipe right)
uint8_t nextDisplayMsgType = TD5_MSG_NONE;     // Next screen (swipe left)
unsigned long lastDisplayPriorityUpdate = 0;   // Last time we received priority update
#define DISPLAY_PRIORITY_TIMEOUT 5000          // Revert to default after 5s no updates

// Climate control minimum update interval
// Ensures TD5_MSG_TEMPERATURES is broadcast at least every 10 seconds
// for climate control systems listening on the ESP-NOW broadcast
#define CLIMATE_MIN_INTERVAL 10000             // 10 seconds minimum
unsigned long lastClimateUpdate = 0;           // Last time temperatures were broadcast for climate

// MPG calculation minimum update interval
// Core PIDs (RPM, Speed, Injection) must be polled frequently for accurate MPG
// regardless of which screen is displayed
#define MPG_MIN_INTERVAL 2000                  // 2 seconds minimum for core MPG PIDs

// =====================================================
// TIME-BASED PRIORITY POLLING SYSTEM (struct definitions)
// =====================================================
// Must be defined before any functions that use them (Arduino IDE quirk)

// Polling interval constants
#define POLL_FAST        0      // As fast as possible (~55ms library limit)
#define POLL_1_SECOND    1000   // Once per second
#define POLL_2_SECONDS   2000   // Once every 2 seconds
#define POLL_DISABLED    0xFFFFFFFF  // Don't poll

// PID entry with timing info (forward declaration is at top of file for Arduino IDE)
struct PidEntry {
  Td5Pid* pid;
  uint8_t msgTypes;       // Bit mask of message types this PID contributes to
  unsigned long lastPoll; // Last time this PID was polled
};

// Bit masks for message types
#define MSG_MASK_FUELLING     (1 << TD5_MSG_FUELLING)
#define MSG_MASK_INPUTS       (1 << TD5_MSG_INPUTS)
#define MSG_MASK_TEMPERATURES (1 << TD5_MSG_TEMPERATURES)
#define MSG_MASK_PRESSURES    (1 << TD5_MSG_PRESSURES)
#define MSG_MASK_ACTUATORS    (1 << TD5_MSG_ACTUATORS)

// All PIDs with their message type associations
// NOTE: pidFuelling (PID 0x1D) provides LIVE injection quantity - CRITICAL for MPG calculation
// pidStartFuelling (PID 0x20) only returns static values and should NOT be used for real-time fuel data
PidEntry pidEntries[] = {
  {&pidRPM,              MSG_MASK_FUELLING,                           0},
  {&pidVehicleSpeed,     MSG_MASK_FUELLING,                           0},
  {&pidFuelling,         MSG_MASK_FUELLING,                           0},  // PID 0x1D: LIVE injection quantity + driver demand (22 bytes)
  {&pidDigitalInputs,    MSG_MASK_INPUTS,                             0},
  {&pidTemperatures,     MSG_MASK_TEMPERATURES | MSG_MASK_PRESSURES,  0},  // Coolant + MAP
  {&pidTurboPressureMaf, MSG_MASK_TEMPERATURES,                       0},  // Inlet + Fuel temps
  {&pidThrottlePosition, MSG_MASK_FUELLING | MSG_MASK_PRESSURES,      0},  // MAF + AAP
  {&pidBatteryVoltage,   MSG_MASK_TEMPERATURES | MSG_MASK_PRESSURES,  0},  // Battery + Reference
  {&pidEGR,              MSG_MASK_ACTUATORS,                          0},
  {&pidILT,              MSG_MASK_ACTUATORS,                          0},
};
#define NUM_PID_ENTRIES (sizeof(pidEntries) / sizeof(pidEntries[0]))

// =====================================================
// SLEEP MODE FUNCTIONS
// =====================================================

void enterSleepMode() {
  Serial.println("\n╔════════════════════════════════════════════════════╗");
  Serial.println("║   ENTERING DEEP SLEEP MODE                        ║");
  Serial.println("╚════════════════════════════════════════════════════╝");
  Serial.print("Boot #");
  Serial.println(bootCount);
  Serial.println("Will wake when engine starts (D4 goes HIGH, Vbat > ~13.5V)...");
  Serial.flush();  // Ensure all serial data is sent before sleep

  // Turn off LED to indicate sleep
  digitalWrite(DEBUG_LED_PIN, LOW);

  // Shutdown ESP-NOW and WiFi to minimize power consumption
  if (espNowInitialized) {
    esp_now_deinit();
    espNowInitialized = false;
  }
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);

  // Disconnect from ECU cleanly
  td5.disconnectFromEcu();

  // Wake when D4 (GPIO5) goes HIGH: engine start / alternator charging
  // (Vbat > ~13.5V). ext0 is a level trigger; arg 1 = wake on HIGH.
  esp_sleep_enable_ext0_wakeup(PIN_CHG_SENSE, 1);

  // TLV3691 comparator drives D4 push-pull, so DISABLE internal RTC pulls on
  // the wake pin (an internal pull would fight the driver and waste current).
  rtc_gpio_pullup_dis(PIN_CHG_SENSE);
  rtc_gpio_pulldown_dis(PIN_CHG_SENSE);

  // Enter deep sleep - ESP32 will reset on wake
  // Current draw should drop from ~150-190mA to ~10µA
  esp_deep_sleep_start();

  // Code never reaches here - ESP32 resets on wake
}

// Read battery voltage on D3 (GPIO4) via the 47k/10k divider.
// Returns estimated battery voltage in millivolts. Diagnostic only - this
// value is NEVER written into an ESP-NOW packet (keeps the interface identical).
uint16_t readBatteryVoltage() {
  uint32_t acc = 0;
  for (uint8_t i = 0; i < VBAT_ADC_SAMPLES; i++) {
    acc += analogReadMilliVolts(PIN_VBAT_SENSE);  // eFuse-calibrated mV at the ADC pin
  }
  float adc_mV = (float)acc / VBAT_ADC_SAMPLES;
  return (uint16_t)(adc_mV * VBAT_DIVIDER_RATIO);  // scale up by 5.7 to battery volts
}

// Decide whether to enter deep sleep (called from loop).
// Sleep only after INACTIVITY_TIMEOUT_MS of no valid ECU comms AND D4 == LOW.
void checkSleepCondition() {
  // While charging (D4 HIGH) never sleep, and keep the inactivity window fresh
  // so a full 5 minutes is required only AFTER the engine actually stops.
  if (digitalRead(PIN_CHG_SENSE) == HIGH) {
    lastActivityMs = millis();
    return;
  }

  // D4 is LOW: sleep after 5 minutes of no valid ECU communication.
  if (millis() - lastActivityMs > INACTIVITY_TIMEOUT_MS) {
    Serial.println("\n*** 5 MIN INACTIVITY + D4 LOW - SLEEPING ***");
    enterSleepMode();  // does not return
  }
}

void runESPNowGaugeSweepTest() {
  Serial.println("\n╔════════════════════════════════════════════════════╗");
  Serial.println("║   ESP-NOW GAUGE SWEEP TEST                        ║");
  Serial.println("║   Fast sweep: 0 → 5000 → 0 (~2 seconds)           ║");
  Serial.println("╚════════════════════════════════════════════════════╝\n");

  // TEMPORARILY enable broadcasting for test - will be cleared after
  validFuellingData = true;

  const int sweepSteps = 40;        // Number of steps (smoother sweep)
  const int stepDelayMs = 20;       // Fast: 20ms between steps

  Serial.print("Sweeping UP");

  // Sweep UP: 0 → 5000 RPM
  for (int step = 0; step <= sweepSteps; step++) {
    float progress = (float)step / sweepSteps;
    engineRPM = progress * 5000;  // 0 → 5000 RPM

    broadcastFuellingData();  // Only send fuelling data (contains RPM)
    delay(stepDelayMs);

    if (step % 8 == 0) {
      Serial.print(".");
    }
  }
  Serial.println(" [5000 RPM]");

  delay(100);  // Brief pause at max RPM

  Serial.print("Sweeping DOWN");

  // Sweep DOWN: 5000 → 0 RPM
  for (int step = sweepSteps; step >= 0; step--) {
    float progress = (float)step / sweepSteps;
    engineRPM = progress * 5000;

    broadcastFuellingData();
    delay(stepDelayMs);

    if (step % 8 == 0) {
      Serial.print(".");
    }
  }
  Serial.println(" [0 RPM]");

  // Reset RPM to zero and CLEAR validity flags
  engineRPM = 0;
  broadcastFuellingData();

  // CRITICAL FIX: Clear all validity flags after sweep test
  // They will be set again when real ECU data arrives
  clearAllValidityFlags();

  Serial.println("\n✓ Gauge Sweep Complete (~1.8 seconds)");
  Serial.println("Proceeding to ECU connection...\n");
}

void setup() {
  Serial.begin(115200);
  delay(500);

  // Configure LED for status indication
  pinMode(DEBUG_LED_PIN, OUTPUT);

  // ---- V2 power-management pin setup ----
  pinMode(PIN_CHG_SENSE, INPUT);                     // D4: comparator out, external push-pull (no pulls)
  pinMode(PIN_VBAT_SENSE, INPUT);                    // D3: battery divider tap
  analogSetPinAttenuation(PIN_VBAT_SENSE, ADC_11db); // full-scale ~0..3.3V
  analogReadResolution(12);

  bootCount++;

  // Check wake reason: EXT0 (D4 HIGH / engine start) vs fresh power-on/reset
  esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();

  // =========================================================
  // V2: single FULL-init path for BOTH fresh power-up and EXT0 wake.
  // Wake now only happens on engine start (D4 HIGH), so there's no need
  // for the old timer-poll "try ECU without WiFi then re-sleep" dance.
  // =========================================================
  bool wokeOnEngineStart = (wakeup_reason == ESP_SLEEP_WAKEUP_EXT0);

  Serial.println("\n=== Land Rover Td5 ECU Interface with ESP-NOW (V2) ===");
  Serial.print("Boot #");
  Serial.print(bootCount);
  Serial.print(" - wake cause: ");
  Serial.println(wokeOnEngineStart ? "EXT0 (D4 HIGH / engine start)"
                                    : "power-on / reset");
  Serial.println("Using LRDuinoTD5 library for K-Line communication");

  // LED startup blink (short on EXT0 wake so we reconnect faster)
  digitalWrite(DEBUG_LED_PIN, HIGH);
  delay(wokeOnEngineStart ? 150 : 1000);
  digitalWrite(DEBUG_LED_PIN, LOW);

  // Initialize ESP-NOW (interface identical to V1)
  initializeESPNow();
  espNowInitialized = true;
  delay(wokeOnEngineStart ? 100 : 1000);

  // Gauge sweep test is a power-up nicety; skip it on EXT0 wake so we
  // reconnect to the (running) engine's ECU as quickly as possible.
  if (!wokeOnEngineStart) {
    runESPNowGaugeSweepTest();
    delay(1000);
  }

  // Initialize K-Line communication using td5comm library
  Serial.println("Initializing K-Line interface...");
  td5.init();
  Serial.println("K-Line interface initialized");

  // Start the 5-minute inactivity window; loop() connects to the ECU on its own.
  lastActivityMs = millis();
}

void loop() {
  static unsigned long lastConnectionAttempt = 0;

  // V2: sleep after 5 min of no valid ECU comms AND D4 LOW (engine off).
  checkSleepCondition();

  // V2: periodic battery-voltage diagnostic (Serial only; NEVER broadcast).
#if ENABLE_VBAT_DEBUG
  static unsigned long lastVbatMs = 0;
  if (millis() - lastVbatMs >= VBAT_READ_INTERVAL_MS) {
    lastVbatMs = millis();
    uint16_t vbat_mV = readBatteryVoltage();
    Serial.printf("[VBAT] D3 sense: %u mV (%.2f V)  |  D4 charge: %s\n",
                  vbat_mV, vbat_mV / 1000.0f,
                  digitalRead(PIN_CHG_SENSE) ? "HIGH (charging)" : "low");
  }
#endif

  switch (currentState) {
    case TD5_DISCONNECTED:
      if (millis() - lastConnectionAttempt > 5000) {
        Serial.println("Attempting ECU connection using td5comm library...");

        // Use the library's connectToEcu() - handles fast init + authentication
        if (td5.connectToEcu(false)) {
          currentState = TD5_CONNECTED;
          stateInfo.state = TD5_CONNECTED;
          stateInfo.stateEnterTime = millis();
          stateInfo.lastECUResponse = millis();
          stateInfo.retryCount = 0;
          connectionStartTime = millis();
          lastECUDataReceived = millis();

          // V2: reset the 5-min inactivity window on successful connect
          lastActivityMs = millis();

          digitalWrite(DEBUG_LED_PIN, HIGH);
          Serial.println("ECU connected and authenticated!");
          Serial.println("ESP-NOW broadcasting enabled");
        } else {
          Serial.println("ECU connection failed, retrying in 5s");
          lastConnectionAttempt = millis();

          // V2: do NOT reset lastActivityMs on a failed attempt - let the
          // inactivity timer keep counting toward sleep when no ECU is present.
        }
      }
      break;

    case TD5_CONNECTED:
      {
        // Check if ECU connection is still valid
        if (!td5.ecuIsConnected()) {
          Serial.println("*** ECU CONNECTION LOST ***");
          currentState = TD5_CONNECTION_LOST;
          stateInfo.state = TD5_CONNECTION_LOST;
          stateInfo.stateEnterTime = millis();
          digitalWrite(DEBUG_LED_PIN, LOW);
          clearAllValidityFlags();
          break;
        }

        // Check for connection timeout (no data for 5 seconds)
        if (millis() - stateInfo.lastECUResponse > DATA_TIMEOUT) {
          Serial.println("*** ECU CONNECTION TIMEOUT - No data for 5 seconds ***");
          currentState = TD5_CONNECTION_LOST;
          stateInfo.state = TD5_CONNECTION_LOST;
          stateInfo.stateEnterTime = millis();
          digitalWrite(DEBUG_LED_PIN, LOW);
          clearAllValidityFlags();
          break;
        }

        // Poll PIDs using the library - it handles keep-alive internally
        pollECUData();

        // Broadcast ESP-NOW data immediately when it changes (event-driven)
        broadcastCurrentData();

        // Climate control: ensure temperatures are broadcast at least every 10 seconds
        if (validTemperaturesData && (millis() - lastClimateUpdate >= CLIMATE_MIN_INTERVAL)) {
          broadcastTemperaturesData();
          lastClimateUpdate = millis();
        }
      }
      break;

    case TD5_CONNECTION_LOST:
      {
        Serial.println("Connection lost - attempting reconnection...");
        digitalWrite(DEBUG_LED_PIN, LOW);

        // Disconnect properly
        td5.disconnectFromEcu();
        clearAllValidityFlags();

        // Attempt reconnection
        delay(1000);
        currentState = TD5_DISCONNECTED;
        stateInfo.state = TD5_DISCONNECTED;
        stateInfo.stateEnterTime = millis();
        stateInfo.retryCount++;
      }
      break;

    case TD5_AUTHENTICATING:
      // Not used with library - connectToEcu handles authentication
      currentState = TD5_DISCONNECTED;
      break;

    case TD5_ERROR:
      digitalWrite(DEBUG_LED_PIN, LOW);
      td5.disconnectFromEcu();
      delay(2000);
      currentState = TD5_DISCONNECTED;
      break;
  }

  delay(1);  // Ultra-minimal delay
}

void initializeESPNow() {
  Serial.println("\n=== Initializing ESP-NOW (ESP32-S3) ===");

  // Set device as a Wi-Fi Station (must be done BEFORE esp_now_init)
  Serial.println("Setting WiFi mode to STA...");
  WiFi.mode(WIFI_STA);
  delay(100);  // Give WiFi time to initialize

  // Disconnect from any WiFi network (call AFTER WiFi.mode)
  Serial.println("Disconnecting from WiFi networks...");
  WiFi.disconnect();
  delay(100);

  // ESP32S3 CRITICAL: Set WiFi channel BEFORE esp_now_init
  Serial.print("Setting WiFi channel to ");
  Serial.print(ESPNOW_CHANNEL);
  Serial.println("...");
  WiFi.setChannel(ESPNOW_CHANNEL);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);  // More reliable
  delay(100);

  // Disable WiFi sleep to prevent ESP-NOW from being de-initialized
  Serial.println("Disabling WiFi sleep...");
  WiFi.setSleep(false);

  // Verify channel was set correctly
  uint8_t primaryChan;
  wifi_second_chan_t secondChan;
  esp_wifi_get_channel(&primaryChan, &secondChan);
  Serial.print("Actual channel: ");
  Serial.println(primaryChan);

  Serial.print("ESP32 MAC Address: ");
  Serial.println(WiFi.macAddress());

  // Check if MAC is valid
  String mac = WiFi.macAddress();
  if (mac == "00:00:00:00:00:00") {
    Serial.println("ERROR: Invalid MAC address - WiFi not initialized!");
    Serial.println("ESP-NOW CANNOT be initialized without valid WiFi");
    return;
  }

  // Initialize ESP-NOW
  Serial.println("Calling esp_now_init()...");
  esp_err_t initResult = esp_now_init();
  if (initResult != ESP_OK) {
    Serial.print("ERROR: esp_now_init() failed with code: ");
    Serial.println(initResult);
    return;
  }
  Serial.println("esp_now_init() SUCCESS");

  // Register for Send CB to get the status of transmitted packet
  Serial.println("Registering send callback...");
  esp_err_t cbResult = esp_now_register_send_cb(onDataSent);
  if (cbResult != ESP_OK) {
    Serial.print("ERROR: register_send_cb failed: ");
    Serial.println(cbResult);
    return;
  }

  // Register for Receive CB to get display priority updates
  Serial.println("Registering receive callback...");
  esp_err_t recvResult = esp_now_register_recv_cb(onDataReceive);
  if (recvResult != ESP_OK) {
    Serial.print("ERROR: register_recv_cb failed: ");
    Serial.println(recvResult);
    return;
  }

  // Register broadcast peer
  Serial.println("Adding broadcast peer...");
  esp_now_peer_info_t peerInfo;
  memset(&peerInfo, 0, sizeof(peerInfo));
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;  // Use current WiFi channel (matches display configuration)
  peerInfo.encrypt = false;

  // Add peer
  esp_err_t peerResult = esp_now_add_peer(&peerInfo);
  if (peerResult != ESP_OK) {
    Serial.print("ERROR: Failed to add broadcast peer, code: ");
    Serial.println(peerResult);
    return;
  }

  Serial.println("*** ESP-NOW INITIALIZED SUCCESSFULLY ***");
  Serial.print("Broadcasting on channel: ");
  Serial.println(ESPNOW_CHANNEL);
  Serial.println("================================\n");
}

void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  if (status == ESP_NOW_SEND_SUCCESS) {
    totalPacketsSent++;
    // Debug: show occasional send confirmation
    if (totalPacketsSent % 50 == 1) {
//      Serial.print("[ESP-NOW] Sent ");
//      Serial.print(totalPacketsSent);
//      Serial.println(" packets successfully");
    }
  } else {
    totalPacketErrors++;
    Serial.println("ESP-NOW transmission failed");
  }
}

void onDataReceive(const esp_now_recv_info_t* recv_info, const uint8_t* data, int len) {
  if (len < 1) return;

  uint8_t messageType = data[0];

  // Check for Display Priority Update (0x10)
  if (messageType == 0x10 && len == sizeof(DisplayPriorityMessage)) {
    DisplayPriorityMessage* msg = (DisplayPriorityMessage*)data;

    // Update transmission priorities
    currentDisplayMsgType = msg->currentMsgType;
    prevDisplayMsgType = msg->prevMsgType;
    nextDisplayMsgType = msg->nextMsgType;
    lastDisplayPriorityUpdate = millis();

    Serial.print("[DISPLAY PRIORITY] Current: 0x");
    Serial.print(msg->currentMsgType, HEX);
    Serial.print(", Prev: 0x");
    Serial.print(msg->prevMsgType, HEX);
    Serial.print(", Next: 0x");
    Serial.println(msg->nextMsgType, HEX);
  }
}

// No timeout function - if data doesn't arrive, we just keep requesting
// Values stay at their last known state, validity flags remain set

bool fuellingDataChanged() {
  return (vehicleSpeed != prev_vehicleSpeed ||
          engineRPM != prev_engineRPM ||
          injectionQuantity != prev_injectionQuantity ||
          manifoldAirFlow != prev_manifoldAirFlow ||
          driverDemand != prev_driverDemand);
}

bool inputsDataChanged() {
  uint8_t switches = 0;
  if (brakePedalPressed) switches |= 0x01;
  if (cruiseBrakePressed) switches |= 0x02;
  if (clutchPedalPressed) switches |= 0x04;
  if (handbrakeEngaged) switches |= 0x08;
  if (airConRequest) switches |= 0x10;
  if (cruiseControlOn) switches |= 0x20;
  if (neutralSelected) switches |= 0x40;
  return (switches != prev_switchStates);
}

bool temperaturesDataChanged() {
  return (coolantTemp != prev_coolantTemp ||
          fuelTemp != prev_fuelTemp ||
          inletAirTemp != prev_inletAirTemp ||
          ambientTemp != prev_ambientTemp ||
          batteryVoltage != prev_batteryVoltage);
}

bool pressuresDataChanged() {
  return (manifoldPressure != prev_manifoldPressure ||
          ambientPressure != prev_ambientPressure ||
          boostPressure != prev_boostPressure ||
          referenceVoltage != prev_referenceVoltage);
}

bool actuatorsDataChanged() {
  return (egrPosition != prev_egrPosition ||
          wastegatePosition != prev_wastegatePosition);
}

void broadcastCurrentData() {
  static uint8_t currentMessageType = TD5_MSG_FUELLING;
  bool dataSent = false;

  // Only broadcast if data is VALID and has changed
  switch (currentMessageType) {
    case TD5_MSG_FUELLING:
      if (validFuellingData && fuellingDataChanged()) {
        broadcastFuellingData();
        prev_vehicleSpeed = vehicleSpeed;
        prev_engineRPM = engineRPM;
        prev_injectionQuantity = injectionQuantity;
        prev_manifoldAirFlow = manifoldAirFlow;
        prev_driverDemand = driverDemand;
        dataSent = true;
      }
      break;
    case TD5_MSG_INPUTS:
      if (validInputsData && inputsDataChanged()) {
        broadcastInputsData();
        uint8_t switches = 0;
        if (brakePedalPressed) switches |= 0x01;
        if (cruiseBrakePressed) switches |= 0x02;
        if (clutchPedalPressed) switches |= 0x04;
        if (handbrakeEngaged) switches |= 0x08;
        if (airConRequest) switches |= 0x10;
        if (cruiseControlOn) switches |= 0x20;
        if (neutralSelected) switches |= 0x40;
        prev_switchStates = switches;
        dataSent = true;
      }
      break;
    case TD5_MSG_TEMPERATURES:
      if (validTemperaturesData && temperaturesDataChanged()) {
        broadcastTemperaturesData();
        prev_coolantTemp = coolantTemp;
        prev_fuelTemp = fuelTemp;
        prev_inletAirTemp = inletAirTemp;
        prev_ambientTemp = ambientTemp;
        prev_batteryVoltage = batteryVoltage;
        dataSent = true;
      }
      break;
    case TD5_MSG_PRESSURES:
      if (validPressuresData && pressuresDataChanged()) {
        broadcastPressuresData();
        prev_manifoldPressure = manifoldPressure;
        prev_ambientPressure = ambientPressure;
        prev_boostPressure = boostPressure;
        prev_referenceVoltage = referenceVoltage;
        dataSent = true;
      }
      break;
    case TD5_MSG_ACTUATORS:
      if (validActuatorsData && actuatorsDataChanged()) {
        broadcastActuatorsData();
        prev_egrPosition = egrPosition;
        prev_wastegatePosition = wastegatePosition;
        dataSent = true;
      }
      break;
    case TD5_MSG_STATUS:
      // Always send status updates (less frequent, important for connection state)
      broadcastStatusData();
      dataSent = true;
      break;
  }

  // Move to next message type
  currentMessageType++;
  if (currentMessageType > TD5_MSG_STATUS) {
    currentMessageType = TD5_MSG_FUELLING;
  }
}

void broadcastFuellingData() {
  Td5EspNowPacket packet;

  packet.header.timestamp = millis();
  packet.header.sequence = espNowSequence++;
  packet.header.messageType = TD5_MSG_FUELLING;
  packet.header.dataLength = sizeof(Td5FuellingData);

  packet.payload.fuelling.vehicleSpeed = vehicleSpeed;
  packet.payload.fuelling.engineRPM = engineRPM;
  packet.payload.fuelling.injectionQuantity = injectionQuantity;
  packet.payload.fuelling.manifoldAirFlow = manifoldAirFlow;
  packet.payload.fuelling.driverDemand = driverDemand;

  sendESPNowPacket(&packet, sizeof(Td5PacketHeader) + packet.header.dataLength);
}

void broadcastInputsData() {
  Td5EspNowPacket packet;

  packet.header.timestamp = millis();
  packet.header.sequence = espNowSequence++;
  packet.header.messageType = TD5_MSG_INPUTS;
  packet.header.dataLength = sizeof(Td5InputsData);

  // Pack switch states into bit field
  uint8_t switches = 0;
  if (brakePedalPressed) switches |= 0x01;
  if (cruiseBrakePressed) switches |= 0x02;
  if (clutchPedalPressed) switches |= 0x04;
  if (handbrakeEngaged) switches |= 0x08;
  if (airConRequest) switches |= 0x10;
  if (cruiseControlOn) switches |= 0x20;
  if (neutralSelected) switches |= 0x40;

  packet.payload.inputs.switchStates = switches;
  packet.payload.inputs.gearPosition = gearPosition;
  packet.payload.inputs.reserved[0] = 0;
  packet.payload.inputs.reserved[1] = 0;

  sendESPNowPacket(&packet, sizeof(Td5PacketHeader) + packet.header.dataLength);
}

void broadcastTemperaturesData() {
  Td5EspNowPacket packet;

  packet.header.timestamp = millis();
  packet.header.sequence = espNowSequence++;
  packet.header.messageType = TD5_MSG_TEMPERATURES;
  packet.header.dataLength = sizeof(Td5TemperaturesData);

  packet.payload.temperatures.coolantTemp = coolantTemp;
  packet.payload.temperatures.fuelTemp = fuelTemp;
  packet.payload.temperatures.inletAirTemp = inletAirTemp;
  packet.payload.temperatures.ambientTemp = ambientTemp;
  packet.payload.temperatures.batteryVoltage = batteryVoltage;

  sendESPNowPacket(&packet, sizeof(Td5PacketHeader) + packet.header.dataLength);
}

void broadcastPressuresData() {
  Td5EspNowPacket packet;

  packet.header.timestamp = millis();
  packet.header.sequence = espNowSequence++;
  packet.header.messageType = TD5_MSG_PRESSURES;
  packet.header.dataLength = sizeof(Td5PressuresData);

  packet.payload.pressures.manifoldPressure = manifoldPressure;
  packet.payload.pressures.ambientPressure = ambientPressure;
  packet.payload.pressures.boostPressure = boostPressure;
  packet.payload.pressures.referenceVoltage = referenceVoltage;

  sendESPNowPacket(&packet, sizeof(Td5PacketHeader) + packet.header.dataLength);
}

void broadcastActuatorsData() {
  Td5EspNowPacket packet;

  packet.header.timestamp = millis();
  packet.header.sequence = espNowSequence++;
  packet.header.messageType = TD5_MSG_ACTUATORS;
  packet.header.dataLength = sizeof(Td5ActuatorsData);

  packet.payload.actuators.egrPosition = egrPosition;
  packet.payload.actuators.wastegatePosition = wastegatePosition;
  packet.payload.actuators.reserved[0] = 0;
  packet.payload.actuators.reserved[1] = 0;
  packet.payload.actuators.reserved[2] = 0;
  packet.payload.actuators.reserved[3] = 0;

  sendESPNowPacket(&packet, sizeof(Td5PacketHeader) + packet.header.dataLength);
}

void broadcastStatusData() {
  Td5EspNowPacket packet;

  packet.header.timestamp = millis();
  packet.header.sequence = espNowSequence++;
  packet.header.messageType = TD5_MSG_STATUS;
  packet.header.dataLength = sizeof(Td5StatusData);

  packet.payload.status.connectionState = currentState;
  packet.payload.status.errorCode = 0; // Would need to track this from ECU responses
  packet.payload.status.uptime = (millis() - connectionStartTime) / 1000;

  sendESPNowPacket(&packet, sizeof(Td5PacketHeader) + packet.header.dataLength);
}

void sendESPNowPacket(Td5EspNowPacket* packet, size_t length) {
  esp_err_t result = esp_now_send(broadcastAddress, (uint8_t*)packet, length);

  if (result != ESP_OK) {
    totalPacketErrors++;
    // Print ESP-NOW errors occasionally to avoid cluttering output
    static uint32_t lastErrorPrint = 0;
    if (millis() - lastErrorPrint > 5000) {  // Print max once per 5 seconds
      Serial.print("ESP-NOW ERROR: ");
      Serial.print(totalPacketErrors);
      Serial.print(" failures (code: ");
      Serial.print(result);
      Serial.print(" = ");

      // Decode common ESP-NOW error codes
      switch (result) {
        case 12396: Serial.print("ESP_ERR_ESPNOW_NOT_INIT"); break;
        case 12397: Serial.print("ESP_ERR_ESPNOW_ARG"); break;
        case 12398: Serial.print("ESP_ERR_ESPNOW_NO_MEM"); break;
        case 12399: Serial.print("ESP_ERR_ESPNOW_FULL"); break;
        case 12400: Serial.print("ESP_ERR_ESPNOW_NOT_FOUND"); break;
        case 12401: Serial.print("ESP_ERR_ESPNOW_INTERNAL"); break;
        case 12402: Serial.print("ESP_ERR_ESPNOW_EXIST"); break;
        case 12403: Serial.print("ESP_ERR_ESPNOW_IF"); break;
        default: Serial.print("UNKNOWN");
      }
      Serial.println(")");

      if (result == 12396) {
        Serial.println("  -> ESP-NOW not initialized! Check WiFi mode and initialization sequence");
      }

      lastErrorPrint = millis();
    }
  }
}

uint8_t calculatePacketChecksum(uint8_t* data, size_t length) {
  uint8_t checksum = 0;
  for (size_t i = 0; i < length; i++) {
    checksum ^= data[i];  // XOR checksum for packet validation
  }
  return checksum;
}

// Get the polling interval for a message type based on current display priority
unsigned long getIntervalForMsgType(uint8_t msgType) {
  // If no priority set (display not connected or timed out), poll everything fast
  if (millis() - lastDisplayPriorityUpdate > DISPLAY_PRIORITY_TIMEOUT) {
    return POLL_FAST;
  }

  // Check if this message type is in the active list
  bool isCurrent = (msgType == currentDisplayMsgType);
  bool isAdjacent = (msgType == prevDisplayMsgType || msgType == nextDisplayMsgType);

  if (!isCurrent && !isAdjacent) {
    return POLL_DISABLED;  // Not visible, don't poll
  }

  if (isCurrent) {
    // Current screen - FUELLING and INPUTS need fast updates
    if (msgType == TD5_MSG_FUELLING || msgType == TD5_MSG_INPUTS) {
      return POLL_FAST;
    }
    // Other screens update once per second when current
    return POLL_1_SECOND;
  }

  // Adjacent screens (prev/next) - update every 2 seconds for swipe pre-loading
  return POLL_2_SECONDS;
}

// Get the shortest interval needed for a PID (based on all message types it serves)
unsigned long getIntervalForPid(PidEntry* entry) {
  unsigned long shortestInterval = POLL_DISABLED;

  // Check each message type this PID contributes to
  for (uint8_t mt = TD5_MSG_FUELLING; mt <= TD5_MSG_ACTUATORS; mt++) {
    if (entry->msgTypes & (1 << mt)) {
      unsigned long interval = getIntervalForMsgType(mt);
      if (interval < shortestInterval) {
        shortestInterval = interval;
      }
    }
  }

  // Climate control: temperature PIDs must be polled at least every 10 seconds
  if (entry->msgTypes & MSG_MASK_TEMPERATURES) {
    if (shortestInterval > CLIMATE_MIN_INTERVAL) {
      shortestInterval = CLIMATE_MIN_INTERVAL;
    }
  }

  // MPG calculation: core PIDs must be polled at least every 2 seconds
  // RPM, Speed, and Injection are CRITICAL for MPG - never disable them completely
  Td5Pid* pid = entry->pid;
  if (pid == &pidRPM || pid == &pidVehicleSpeed || pid == &pidFuelling) {
    if (shortestInterval > MPG_MIN_INTERVAL) {
      shortestInterval = MPG_MIN_INTERVAL;
    }
  }

  return shortestInterval;
}

void pollECUData() {
  // Poll ONE PID per call - the library enforces 55ms delay between requests
  // Uses time-based intervals based on display priority feedback
  static unsigned long lastPollDebug = 0;

  // Track success/fail per PID type
  static uint8_t rpmOK = 0, rpmFail = 0;
  static uint8_t spdOK = 0, spdFail = 0;
  static uint8_t fuelOK = 0, fuelFail = 0;   // 0x1D - FUELLING (LIVE injection, driver demand, MAF)
  static uint8_t inpOK = 0, inpFail = 0;
  static uint8_t tempOK = 0, tempFail = 0;   // 0x1A - coolant/MAP
  static uint8_t mafOK = 0, mafFail = 0;     // 0x1C - inlet/fuel temps
  static uint8_t airOK = 0, airFail = 0;     // 0x1B - airflow/ambient (pidThrottlePosition)
  static uint8_t battOK = 0, battFail = 0;
  static uint8_t egrOK = 0, egrFail = 0;
  static uint8_t wgOK = 0, wgFail = 0;

  int8_t result;
  byte* resp;

  // Find the most overdue PID that needs polling
  PidEntry* pidToPoll = nullptr;
  unsigned long now = millis();
  unsigned long mostOverdue = 0;

  // PRIORITY BOOST: Poll pidFuelling (0x1D) at least every 1.5s for accurate MPG
  // This ensures fuel data is captured regularly without affecting RPM display
  static unsigned long lastFuellingPoll = 0;
  for (uint8_t i = 0; i < NUM_PID_ENTRIES; i++) {
    if (pidEntries[i].pid == &pidFuelling && (now - lastFuellingPoll >= 1500)) {
      pidToPoll = &pidEntries[i];
      lastFuellingPoll = now;
      break;  // Force this PID to be polled
    }
  }

  // If not forcing fuelling PID, use normal round-robin
  if (pidToPoll == nullptr) {
    for (uint8_t i = 0; i < NUM_PID_ENTRIES; i++) {
      unsigned long interval = getIntervalForPid(&pidEntries[i]);

      // Skip disabled PIDs (not in current/prev/next screens)
      if (interval == POLL_DISABLED) continue;

      // Calculate how overdue this PID is
      unsigned long elapsed = now - pidEntries[i].lastPoll;

      if (elapsed >= interval) {
        // This PID needs polling - pick the most overdue one
        unsigned long overdue = elapsed - interval;
        if (pidToPoll == nullptr || overdue > mostOverdue) {
          pidToPoll = &pidEntries[i];
          mostOverdue = overdue;
        }
      }
    }
  }

  // If no PID is due, poll the fast ones if any exist (FUELLING/INPUTS when current)
  if (pidToPoll == nullptr) {
    for (uint8_t i = 0; i < NUM_PID_ENTRIES; i++) {
      unsigned long interval = getIntervalForPid(&pidEntries[i]);
      if (interval == POLL_FAST) {
        pidToPoll = &pidEntries[i];
        break;  // Just pick the first fast PID
      }
    }
  }

  // If still nothing, we have no PIDs to poll (no priority set)
  if (pidToPoll == nullptr) {
    return;
  }

  Td5Pid* currentPid = pidToPoll->pid;

  // Try to poll this PID
  result = td5.getPid(currentPid);

  // Update last poll time regardless of success (to avoid hammering failed PIDs)
  pidToPoll->lastPoll = now;

  // Track results for debugging (by PID type)
  if (result > 0) {
    if (currentPid == &pidRPM) rpmOK++;
    else if (currentPid == &pidVehicleSpeed) spdOK++;
    else if (currentPid == &pidFuelling) fuelOK++;
    else if (currentPid == &pidDigitalInputs) inpOK++;
    else if (currentPid == &pidTemperatures) tempOK++;
    else if (currentPid == &pidTurboPressureMaf) mafOK++;
    else if (currentPid == &pidThrottlePosition) airOK++;
    else if (currentPid == &pidBatteryVoltage) battOK++;
    else if (currentPid == &pidEGR) egrOK++;
    else if (currentPid == &pidILT) wgOK++;
  } else if (result < 0) {
    if (currentPid == &pidRPM) rpmFail++;
    else if (currentPid == &pidVehicleSpeed) spdFail++;
    else if (currentPid == &pidFuelling) fuelFail++;
    else if (currentPid == &pidDigitalInputs) inpFail++;
    else if (currentPid == &pidTemperatures) tempFail++;
    else if (currentPid == &pidTurboPressureMaf) mafFail++;
    else if (currentPid == &pidThrottlePosition) airFail++;
    else if (currentPid == &pidBatteryVoltage) battFail++;
    else if (currentPid == &pidEGR) egrFail++;
    else if (currentPid == &pidILT) wgFail++;
  }

  // If we got data (result > 0), extract it based on which PID it was
  if (result > 0) {
    resp = currentPid->responseFrame;

    // Extract data based on which PID we polled
    if (currentPid == &pidRPM) {
      // PID 0x09 - RPM: [04][61][09][RPM_H][RPM_L][CHK]
      engineRPM = (resp[3] << 8) | resp[4];
      validFuellingData = true;
    }
    else if (currentPid == &pidVehicleSpeed) {
      // PID 0x0D - Speed: [03][61][0D][SPEED][CHK]
      vehicleSpeed = resp[3];
      validFuellingData = true;
    }
    else if (currentPid == &pidFuelling) {
      // PID 0x1D - FUELLING composite (22 bytes)
      // Show ALL values to determine which one is live injection

      // Extract all 8 possible 2-byte values from the response
      uint16_t val0 = (resp[3] << 8) | resp[4];   // Index 0: bytes 3-4
      uint16_t val1 = (resp[5] << 8) | resp[6];   // Index 2: bytes 5-6
      uint16_t val2 = (resp[7] << 8) | resp[8];   // Index 4: bytes 7-8
      uint16_t val3 = (resp[9] << 8) | resp[10];  // Index 6: bytes 9-10
      uint16_t val4 = (resp[11] << 8) | resp[12]; // Index 8: bytes 11-12
      uint16_t val5 = (resp[13] << 8) | resp[14]; // Index 10: bytes 13-14
      uint16_t val6 = (resp[15] << 8) | resp[16]; // Index 12: bytes 15-16
      uint16_t val7 = (resp[17] << 8) | resp[18]; // Index 14: bytes 17-18

      // Per LRDuinoTD5 documentation:
      // val0 = Driver Demand (÷100 = %)
      // val1 = MafAirmass (÷100 = g/s)
      // val2 = MapAirMass (÷10)
      // val3 = Injection Quantity (÷100 = mg) <-- supposedly
      // val4 = AfRatio (÷100)
      // val5 = TorqueLimit (÷100)
      // val6 = SmokeLimit (÷100)
      // val7 = IdleDemand (÷100)

      driverDemand = val0;
      injectionQuantity = val3;  // Supposedly injection - but let's verify

      validFuellingData = true;

      // ALWAYS log all values on every poll so we can see what changes with throttle
      static unsigned long lastFuelDebug = 0;
      if (millis() - lastFuelDebug > 500) {  // Log every 500ms when data arrives
        Serial.printf("[0x1D] v0=%d v1=%d v2=%d v3=%d v4=%d v5=%d v6=%d v7=%d\n",
                      val0, val1, val2, val3, val4, val5, val6, val7);
        Serial.printf("       DD=%.1f%% MAF=%.1fg/s MAP=%.0f INJ?=%.1fmg AF=%.1f TQ=%.1f SM=%.1f ID=%.1f\n",
                      val0/100.0, val1/100.0, val2/10.0, val3/100.0,
                      val4/100.0, val5/100.0, val6/100.0, val7/100.0);
        lastFuelDebug = millis();
      }
    }
    else if (currentPid == &pidDigitalInputs) {
      // PID 0x21 - Digital Inputs: [04][61][21][BYTE1][BYTE2][CHK]
      uint8_t inputByte1 = resp[3];
      uint8_t inputByte2 = resp[4];
      brakePedalPressed = (inputByte1 & 0x01) == 0;    // INVERTED
      cruiseBrakePressed = (inputByte1 & 0x02) == 0;   // INVERTED
      clutchPedalPressed = (inputByte1 & 0x04) == 0;   // INVERTED
      handbrakeEngaged = (inputByte1 & 0x08) != 0;
      airConRequest = (inputByte1 & 0x10) != 0;
      cruiseControlOn = (inputByte1 & 0x20) != 0;
      neutralSelected = (inputByte1 & 0x40) != 0;
      gearPosition = inputByte2 & 0x0F;
      validInputsData = true;
    }
    else if (currentPid == &pidTemperatures) {
      // PID 0x1A - Coolant/MAP: [12][61][1A][COOL_H][COOL_L][MAP_H][MAP_L]...[CHK]
      uint16_t coolantRaw = (resp[3] << 8) | resp[4];
      coolantTemp = ((int16_t)coolantRaw - 2732) / 10;
      uint16_t mapRaw = (resp[5] << 8) | resp[6];
      manifoldPressure = mapRaw / 100;
      boostPressure = (int16_t)manifoldPressure - 100;  // Approximate if ambient not yet read
      validTemperaturesData = true;
      validPressuresData = true;
    }
    else if (currentPid == &pidTurboPressureMaf) {
      // PID 0x1C - Inlet/Fuel temps: [0A][61][1C][UNK][INLET]...[FUEL_H][FUEL_L]...[CHK]
      inletAirTemp = resp[4] / 10;
      uint16_t fuelRaw = (resp[7] << 8) | resp[8];
      fuelTemp = (int16_t)fuelRaw - 20;
      validTemperaturesData = true;
    }
    else if (currentPid == &pidThrottlePosition) {
      // PID 0x1B - Airflow/Ambient Pressure composite
      // Response: [0C][61][1B][??][??][AIR_H][AIR_L][AAP_H][AAP_L]...[CHK]
      // Airflow: raw / 1000 = g/s (display does conversion)
      // Ambient: raw / 46.94 = kPa (display does conversion)
      uint16_t airflowRaw = (resp[5] << 8) | resp[6];
      manifoldAirFlow = airflowRaw;  // Send RAW ECU value - display converts
      uint16_t ambientRaw = (resp[7] << 8) | resp[8];
      ambientPressure = ambientRaw / 47;  // Convert to kPa here (fits uint16_t)
      boostPressure = (int16_t)manifoldPressure - (int16_t)ambientPressure;
      validFuellingData = true;
      validPressuresData = true;
    }
    else if (currentPid == &pidBatteryVoltage) {
      // PID 0x10 - Battery: [06][61][10][BATT_H][BATT_L][REF_H][REF_L][CHK]
      batteryVoltage = (resp[3] << 8) | resp[4];
      referenceVoltage = (resp[5] << 8) | resp[6];
      validTemperaturesData = true;
      validPressuresData = true;
    }
    else if (currentPid == &pidEGR) {
      // PID 0x37 - EGR: [04][61][37][EGR_H][EGR_L][CHK]
      egrPosition = (resp[3] << 8) | resp[4];
      validActuatorsData = true;
    }
    else if (currentPid == &pidILT) {
      // PID 0x38 - Wastegate: [04][61][38][WG_H][WG_L][CHK]
      wastegatePosition = (resp[3] << 8) | resp[4];
      validActuatorsData = true;
    }

    stateInfo.lastECUResponse = millis();
    lastECUDataReceived = millis();
    lastActivityMs = millis();  // V2: reset the 5-min inactivity window on valid ECU data
  }

  // Also try keep-alive periodically (has its own cycleTime of 1500ms)
  td5.getPid(&pidKeepAlive);

  // ===== DEBUG OUTPUT =====

  // Debug output every 2 seconds
  if (millis() - lastPollDebug > 2000) {
    Serial.print("[ECU] RPM:");
    Serial.print(engineRPM);
    Serial.print(" Spd:");
    Serial.print(vehicleSpeed);
    Serial.print(" Inj:");
    Serial.print(injectionQuantity / 100.0, 1);
    Serial.print("mg Cool:");
    Serial.print(coolantTemp);
    Serial.print("C Fuel:");
    Serial.print(fuelTemp);
    Serial.print("C Inlet:");
    Serial.print(inletAirTemp);
    Serial.print("C Batt:");
    Serial.print(batteryVoltage / 1000.0, 1);
    Serial.print("V MAP:");
    Serial.print(manifoldPressure);
    Serial.print("kPa Boost:");
    Serial.print(boostPressure);
    Serial.println("kPa");

    Serial.print("[ECU] Brake:");
    Serial.print(brakePedalPressed ? "Y" : "N");
    Serial.print(" Clutch:");
    Serial.print(clutchPedalPressed ? "Y" : "N");
    Serial.print(" Hbrake:");
    Serial.print(handbrakeEngaged ? "Y" : "N");
    Serial.print(" Cruise:");
    Serial.print(cruiseControlOn ? "Y" : "N");
    Serial.print(" EGR:");
    Serial.print(egrPosition / 100.0, 1);
    Serial.print("% WG:");
    Serial.print(wastegatePosition / 100.0, 1);
    Serial.print("% Lost:");
    Serial.println(td5.getLostFrames());

    // Show PID success counts per type (priority affects how often each is polled)
    Serial.print("[PID] RPM:");
    Serial.print(rpmOK);
    if (rpmFail) { Serial.print("!"); Serial.print(rpmFail); }
    Serial.print(" Spd:");
    Serial.print(spdOK);
    if (spdFail) { Serial.print("!"); Serial.print(spdFail); }
    Serial.print(" 1D:");  // Fuelling PID (0x1D) - LIVE injection data
    Serial.print(fuelOK);
    if (fuelFail) { Serial.print("!"); Serial.print(fuelFail); }
    Serial.print(" Inp:");
    Serial.print(inpOK);
    if (inpFail) { Serial.print("!"); Serial.print(inpFail); }
    Serial.print(" 1A:");
    Serial.print(tempOK);
    if (tempFail) { Serial.print("!"); Serial.print(tempFail); }
    Serial.print(" 1C:");
    Serial.print(mafOK);
    if (mafFail) { Serial.print("!"); Serial.print(mafFail); }
    Serial.print(" 1B:");
    Serial.print(airOK);
    if (airFail) { Serial.print("!"); Serial.print(airFail); }
    Serial.print(" Bat:");
    Serial.print(battOK);
    if (battFail) { Serial.print("!"); Serial.print(battFail); }
    Serial.print(" EGR:");
    Serial.print(egrOK);
    if (egrFail) { Serial.print("!"); Serial.print(egrFail); }
    Serial.print(" WG:");
    Serial.print(wgOK);
    if (wgFail) { Serial.print("!"); Serial.print(wgFail); }

    // Show current priority settings
    if (millis() - lastDisplayPriorityUpdate <= DISPLAY_PRIORITY_TIMEOUT) {
      Serial.print(" Cur:0x");
      Serial.print(currentDisplayMsgType, HEX);
      Serial.print(" Prv:0x");
      Serial.print(prevDisplayMsgType, HEX);
      Serial.print(" Nxt:0x");
      Serial.println(nextDisplayMsgType, HEX);
    } else {
      Serial.println(" Pri:none");
    }

    // Show sleep mode status (V2: gated on D4 LOW; timer resets while charging)
    {
      bool charging = (digitalRead(PIN_CHG_SENSE) == HIGH);
      unsigned long timeSinceActivity = millis() - lastActivityMs;
      unsigned long timeUntilSleep = (INACTIVITY_TIMEOUT_MS > timeSinceActivity) ?
                                     (INACTIVITY_TIMEOUT_MS - timeSinceActivity) / 1000 : 0;
      if (charging) {
        Serial.println("[SLEEP] D4 HIGH (charging) - will not sleep");
      } else {
        Serial.print("[SLEEP] D4 low - time until sleep: ");
        Serial.print(timeUntilSleep / 60);
        Serial.print("m ");
        Serial.print(timeUntilSleep % 60);
        Serial.println("s");
      }
    }

    // Reset counts for next period
    rpmOK = rpmFail = spdOK = spdFail = fuelOK = fuelFail = inpOK = inpFail = 0;
    tempOK = tempFail = mafOK = mafFail = airOK = airFail = battOK = battFail = 0;
    egrOK = egrFail = wgOK = wgFail = 0;
    lastPollDebug = millis();
  }

  // Check for too many consecutive lost frames
  if (td5.getConsecutiveLostFrames() > 10) {
    Serial.println("*** Too many consecutive lost frames - connection unstable ***");
  }
}

// Old K-Line functions removed - now using td5comm library
// The library handles: fast init, authentication, echo cancellation, keep-alive, PID requests