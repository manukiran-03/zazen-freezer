#include <Arduino.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <math.h>
#include "config.h"

// ============================================================
// Peripherals & Drivers
// ============================================================
OneWire owSuction(PIN_SUCTION_TEMP);
DallasTemperature dsSuction(&owSuction);

OneWire owProbe2(PIN_PROBE2_TEMP);
DallasTemperature dsProbe2(&owProbe2);

HardwareSerial ecFanSerial(1); // UART1 TX-only on GPIO 18

// ============================================================
// EEV Unipolar Stepper State (Full-Step 2-Phase-On Sequence)
// ============================================================
const uint8_t EEV_SEQ[4][4] = {
  {1, 1, 0, 0},
  {0, 1, 1, 0},
  {0, 0, 1, 1},
  {1, 0, 0, 1}
};

int32_t eevCurrentStep = 0;
int32_t eevTargetStep = 0;
uint8_t eevPhaseIdx = 0;
bool eevManualMode = false;
float shIntegral = 0.0f;

// ============================================================
// Compressor & Fan State
// ============================================================
float cabinetSetpointC = CABINET_SETPOINT_C;
bool compRunning = false;
bool compManualOverride = false;
bool compManualState = false;
unsigned long compLastChangeMs = 0;
unsigned long compStartMs = 0;
uint8_t currentFanSpeed = EC_FAN_IDLE_SPEED;

// ============================================================
// Sensor Readings & Status
// ============================================================
float cabinetTempC = 25.0f;
bool ntcFault = false;
bool ntcEmaInit = false;

float suctionTempC = NAN;
bool suctionTempFault = true;

float probe2TempC = NAN;
bool probe2Fault = true;

float pressureBar = 0.0f;
float pressureMa = 0.0f;
bool pressureFault = true;
bool pressureEmaInit = false;

float r290SatTempC = NAN;
float superheatC = NAN;

// ============================================================
// Helpers: Relay & EC Fan
// ============================================================
void setCompressorRelay(bool on) {
  if (RELAY_ACTIVE_LOW) {
    if (on) {
      pinMode(PIN_COMP_RELAY, OUTPUT);
      digitalWrite(PIN_COMP_RELAY, LOW);
    } else {
      // Tri-state (Hi-Z) so 5V VCC cannot leak current into 3.3V GPIO
      pinMode(PIN_COMP_RELAY, INPUT);
    }
  } else {
    pinMode(PIN_COMP_RELAY, OUTPUT);
    digitalWrite(PIN_COMP_RELAY, on ? HIGH : LOW);
  }
  if (compRunning != on) {
    compRunning = on;
    compLastChangeMs = millis();
    if (on) {
      compStartMs = millis();
      shIntegral = 0.0f;
    }
    Serial.printf("[COMP] State -> %s\n", on ? "ON" : "OFF");
  }
}

void sendEcFanSpeed(uint8_t speed) {
  if (speed < 1) speed = 1;
  if (speed > 4) speed = 4;
  currentFanSpeed = speed;
  uint8_t pkt[10] = {0xCE, 0x00, 0x00, 0x01, 0x00, speed, 0x00, 0x00, 0x00, 0x00};
  ecFanSerial.write(pkt, sizeof(pkt));
}

// ============================================================
// Helpers: EEV Stepper (ULN2003)
// ============================================================
void eevReleaseCoils() {
  digitalWrite(PIN_EEV_IN1, LOW);
  digitalWrite(PIN_EEV_IN2, LOW);
  digitalWrite(PIN_EEV_IN3, LOW);
  digitalWrite(PIN_EEV_IN4, LOW);
}

void eevWritePhase(uint8_t idx) {
  digitalWrite(PIN_EEV_IN1, EEV_SEQ[idx][0]);
  digitalWrite(PIN_EEV_IN2, EEV_SEQ[idx][1]);
  digitalWrite(PIN_EEV_IN3, EEV_SEQ[idx][2]);
  digitalWrite(PIN_EEV_IN4, EEV_SEQ[idx][3]);
}

void eevStepBlocking(int32_t delta) {
  if (delta == 0) return;
  int dir = (delta > 0) ? 1 : -1;
  int32_t count = abs(delta);
  for (int32_t i = 0; i < count; i++) {
    eevPhaseIdx = (uint8_t)((eevPhaseIdx + (dir > 0 ? 1 : 3)) & 0x03);
    eevWritePhase(eevPhaseIdx);
    delay(EEV_STEP_DELAY_MS);
  }
  eevReleaseCoils();
}

void eevHome() {
  Serial.println("[EEV] Homing (closing valve to 0)...");
  eevStepBlocking(-(EEV_MAX_STEPS + EEV_HOME_EXTRA_STEPS));
  eevCurrentStep = 0;
  eevTargetStep = 0;
  Serial.println("[EEV] Homing complete.");
}

void eevMoveTo(int32_t target) {
  target = constrain(target, (int32_t)0, (int32_t)EEV_MAX_STEPS);
  eevTargetStep = target;
  int32_t diff = eevTargetStep - eevCurrentStep;
  if (diff != 0) {
    eevStepBlocking(diff);
    eevCurrentStep = eevTargetStep;
  }
}

// ============================================================
// Sensor Reading Functions
// ============================================================
void readCabinetNTC() {
  uint32_t sumMv = 0;
  for (int i = 0; i < 16; i++) {
    sumMv += analogReadMilliVolts(PIN_NTC_CABINET);
    delay(2);
  }
  float vMv = sumMv / 16.0f;

  if (vMv <= 50.0f || vMv >= 3250.0f) {
    ntcFault = true;
    return;
  }
  ntcFault = false;

  // Divider: 3.3V --[NTC_R_SERIES]-- ADC --[NTC]-- GND
  float rNtc = NTC_R_SERIES * (vMv / (3300.0f - vMv));
  float steinhart = logf(rNtc / NTC_R_NOMINAL) / NTC_BETA;
  steinhart += 1.0f / (NTC_T_NOMINAL_C + 273.15f);
  float tempC = (1.0f / steinhart) - 273.15f;

  if (!ntcEmaInit) {
    cabinetTempC = tempC;
    ntcEmaInit = true;
  } else {
    cabinetTempC = (NTC_EMA_ALPHA * tempC) + ((1.0f - NTC_EMA_ALPHA) * cabinetTempC);
  }
}

void readSuctionPressure() {
  uint32_t sumMv = 0;
  for (int i = 0; i < 32; i++) {
    sumMv += analogReadMilliVolts(PIN_PRESSURE_ADC);
    delayMicroseconds(300);
  }
  float vMv = sumMv / 32.0f;
  float ma = vMv / SEN0262_SHUNT_OHM;
  pressureMa = ma;

  if (ma < 3.5f || ma > 20.5f) {
    pressureFault = true;
    r290SatTempC = NAN;
    return;
  }
  pressureFault = false;

  float pBar = PRESSURE_MIN_BAR + ((ma - 4.0f) / 16.0f) * (PRESSURE_MAX_BAR - PRESSURE_MIN_BAR);
  pBar = constrain(pBar, PRESSURE_MIN_BAR, PRESSURE_MAX_BAR);

  if (!pressureEmaInit) {
    pressureBar = pBar;
    pressureEmaInit = true;
  } else {
    pressureBar = (PRESSURE_EMA_ALPHA * pBar) + ((1.0f - PRESSURE_EMA_ALPHA) * pressureBar);
  }

  // R290 Saturation Temperature (deg C)
  float pAbs = fmaxf(0.15f, pressureBar + 1.01325f);
  r290SatTempC = (1965.0f / (9.48f - logf(pAbs))) - (-23.0f) - 273.15f;
}

void requestDS18B20() {
  dsSuction.requestTemperatures();
  dsProbe2.requestTemperatures();
}

void readDS18B20() {
  float t1 = dsSuction.getTempCByIndex(0);
  if (t1 == DEVICE_DISCONNECTED_C || t1 < -55.0f || t1 > 125.0f) {
    suctionTempFault = true;
    suctionTempC = NAN;
  } else {
    suctionTempFault = false;
    suctionTempC = t1;
  }

  float t2 = dsProbe2.getTempCByIndex(0);
  if (t2 == DEVICE_DISCONNECTED_C || t2 < -55.0f || t2 > 125.0f) {
    probe2Fault = true;
    probe2TempC = NAN;
  } else {
    probe2Fault = false;
    probe2TempC = t2;
  }

  if (!suctionTempFault && !pressureFault && !isnan(r290SatTempC)) {
    superheatC = suctionTempC - r290SatTempC;
  } else {
    superheatC = NAN;
  }
}

// ============================================================
// Control Logic
// ============================================================
void updateCompressorAndFan() {
  unsigned long now = millis();

  if (compManualOverride) {
    setCompressorRelay(compManualState);
    sendEcFanSpeed(compRunning ? EC_FAN_FIXED_SPEED : EC_FAN_IDLE_SPEED);
    return;
  }

  if (ntcFault) {
    if (compRunning) {
      Serial.println("[SAFETY] NTC fault -> forcing compressor OFF");
    }
    setCompressorRelay(false);
    sendEcFanSpeed(EC_FAN_IDLE_SPEED);
    return;
  }

  if (now < COMP_BOOT_DELAY_MS) {
    setCompressorRelay(false);
    sendEcFanSpeed(EC_FAN_IDLE_SPEED);
    return;
  }

  unsigned long elapsed = now - compLastChangeMs;
  if (!compRunning) {
    bool wantOn = (cabinetTempC >= (cabinetSetpointC + CABINET_HYSTERESIS_C));
    if (wantOn && (compLastChangeMs == 0 || elapsed >= COMP_MIN_OFF_MS)) {
      setCompressorRelay(true);
    }
  } else {
    bool wantOff = (cabinetTempC <= cabinetSetpointC);
    if (wantOff && (elapsed >= COMP_MIN_ON_MS)) {
      setCompressorRelay(false);
    }
  }

  sendEcFanSpeed(compRunning ? EC_FAN_FIXED_SPEED : EC_FAN_IDLE_SPEED);
}

void updateEEVControl() {
  if (eevManualMode) return;

  if (!compRunning) {
    eevMoveTo(0);
    return;
  }

  // Hold pre-open position during compressor startup
  if ((millis() - compStartMs) < EEV_START_HOLD_MS) {
    eevMoveTo(EEV_START_STEPS);
    return;
  }

  // Sensor fault fallback
  if (isnan(superheatC)) {
    eevMoveTo(EEV_SAFE_STEPS);
    return;
  }

  // PI Superheat Control: positive error (too warm / high SH) -> open valve more
  float error = superheatC - SH_SETPOINT_C;
  if (fabsf(error) < SH_DEADBAND_C) {
    error = 0.0f;
  }

  shIntegral += error;
  shIntegral = constrain(shIntegral, -100.0f, 100.0f);

  float deltaSteps = (SH_KP * error) + (SH_KI * shIntegral * 0.1f);
  int32_t nextSteps = eevCurrentStep + (int32_t)lroundf(deltaSteps);
  nextSteps = constrain(nextSteps, (int32_t)EEV_MIN_STEPS, (int32_t)EEV_MAX_STEPS);

  eevMoveTo(nextSteps);
}

// ============================================================
// Serial Console & Telemetry
// ============================================================
void handleSerialCommands() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toLowerCase();

  if (cmd == "help") {
    Serial.println(F("Commands: mode <auto|manual> | eev <0..480|auto> | comp <on|off|auto> | set <tempC>"));
  } else if (cmd == "mode auto") {
    compManualOverride = false;
    eevManualMode = false;
    Serial.println(F("[CMD] MASTER -> AUTO (Comp + EEV)"));
  } else if (cmd == "mode manual") {
    compManualOverride = true;
    compManualState = compRunning;
    eevManualMode = true;
    Serial.println(F("[CMD] MASTER -> MANUAL (Comp + EEV)"));
  } else if (cmd.startsWith("eev ")) {
    String arg = cmd.substring(4);
    arg.trim();
    if (arg == "auto") {
      eevManualMode = false;
      Serial.println(F("[CMD] EEV -> AUTO"));
    } else {
      eevManualMode = true;
      int32_t steps = arg.toInt();
      Serial.printf("[CMD] EEV -> MANUAL %ld steps\n", (long)steps);
      eevMoveTo(steps);
    }
  } else if (cmd == "comp on") {
    compManualOverride = true;
    compManualState = true;
    setCompressorRelay(true);
    Serial.println(F("[CMD] Compressor -> MANUAL ON"));
  } else if (cmd == "comp off") {
    compManualOverride = true;
    compManualState = false;
    setCompressorRelay(false);
    Serial.println(F("[CMD] Compressor -> MANUAL OFF"));
  } else if (cmd == "comp auto") {
    compManualOverride = false;
    Serial.println(F("[CMD] Compressor -> AUTO"));
  } else if (cmd.startsWith("set ")) {
    cabinetSetpointC = cmd.substring(4).toFloat();
    Serial.printf("[CMD] Cabinet Setpoint -> %.1f C\n", cabinetSetpointC);
  }
}

void printStatus() {
  Serial.printf(
    "CAB: %s (SP %.1f) | T_suc: %s | T_p2: %s | P: %s (%.2f mA) | Tsat: %s | SH: %s | COMP: %s | FAN: %u | EEV: %ld/%d (%s)\n",
    ntcFault ? "FAULT" : String(cabinetTempC, 1).c_str(),
    cabinetSetpointC,
    suctionTempFault ? "FAULT" : String(suctionTempC, 1).c_str(),
    probe2Fault ? "FAULT" : String(probe2TempC, 1).c_str(),
    pressureFault ? "FAULT" : String(pressureBar, 2).c_str(),
    pressureMa,
    isnan(r290SatTempC) ? "N/A" : String(r290SatTempC, 1).c_str(),
    isnan(superheatC) ? "N/A" : String(superheatC, 1).c_str(),
    compRunning ? "ON" : "OFF",
    currentFanSpeed,
    (long)eevCurrentStep,
    EEV_MAX_STEPS,
    eevManualMode ? "MAN" : "AUTO"
  );
}

// ============================================================
// Setup & Loop
// ============================================================
unsigned long lastSampleMs = 0;
unsigned long lastEevMs = 0;
bool dsConversionPending = false;
unsigned long dsRequestMs = 0;

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println(F("=== ZaZen Freezer - EVD-Free Controller ==="));

  // Relay (start OFF)
  pinMode(PIN_COMP_RELAY, OUTPUT);
  setCompressorRelay(false);

  // ULN2003 EEV pins
  pinMode(PIN_EEV_IN1, OUTPUT);
  pinMode(PIN_EEV_IN2, OUTPUT);
  pinMode(PIN_EEV_IN3, OUTPUT);
  pinMode(PIN_EEV_IN4, OUTPUT);
  eevReleaseCoils();

  // ADC setup
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  // DS18B20 setup (non-blocking)
  dsSuction.begin();
  dsSuction.setWaitForConversion(false);
  dsProbe2.begin();
  dsProbe2.setWaitForConversion(false);

  // Condenser EC Fan UART1 TX
  ecFanSerial.begin(9600, SERIAL_8N1, -1, PIN_EC_FAN_TX);
  sendEcFanSpeed(EC_FAN_IDLE_SPEED);

  // Home EEV to 0
  eevHome();

  Serial.println(F("Ready. Type 'help' for serial commands."));
}

void loop() {
  unsigned long now = millis();

  handleSerialCommands();

  // Start a DS18B20 conversion every 2 seconds
  if (!dsConversionPending && (now - lastSampleMs >= 2000UL)) {
    lastSampleMs = now;
    requestDS18B20();
    dsRequestMs = now;
    dsConversionPending = true;
  }

  // Read all sensors ~800ms after DS18B20 conversion started
  if (dsConversionPending && (now - dsRequestMs >= 800UL)) {
    dsConversionPending = false;
    readCabinetNTC();
    readSuctionPressure();
    readDS18B20();
    updateCompressorAndFan();
    printStatus();
  }

  // Run EEV superheat control loop every 5 seconds
  if (now - lastEevMs >= SH_CONTROL_INTERVAL_MS) {
    lastEevMs = now;
    updateEEVControl();
  }
}
