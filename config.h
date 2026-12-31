#pragma once

// ============================================================
// ZaZen Freezer - EVD-Free Controller Configuration
// ============================================================

// --- GPIO Pinout (matches breadboard wiring) ---
#define PIN_SUCTION_TEMP   26   // DS18B20 #1 (4.7k pull-up to 3.3V)
#define PIN_PROBE2_TEMP    25   // DS18B20 #2 (4.7k pull-up to 3.3V)
#define PIN_NTC_CABINET    34   // 100k NTC + 100k series resistor (ADC1_CH6)
#define PIN_PRESSURE_ADC   35   // SEN0262 VOUT (ADC1_CH7)

#define PIN_COMP_RELAY     23   // JQC-3FF-S-Z 5V relay module
#define PIN_EC_FAN_TX      18   // Condenser EC fan 9600 8N1 TX

#define PIN_EEV_IN1        13   // ULN2003 IN1
#define PIN_EEV_IN2        14   // ULN2003 IN2
#define PIN_EEV_IN3        27   // ULN2003 IN3
#define PIN_EEV_IN4        19   // ULN2003 IN4

// --- Relay Polarity ---
// Most blue 5V relay modules are active-LOW (LOW = energized).
// Change to false if your relay turns ON when IN is HIGH.
#define RELAY_ACTIVE_LOW   true

// --- 100k NTC Thermistor (Cabinet Temp) ---
#define NTC_R_SERIES       100000.0f  // 100k pull-up resistor to 3.3V
#define NTC_R_NOMINAL      100000.0f  // 100k NTC @ 25 C
#define NTC_T_NOMINAL_C    25.0f
#define NTC_BETA           3950.0f
#define NTC_EMA_ALPHA      0.30f

// --- Suction 4-20 mA Pressure Transducer (SEN0262) ---
// Huba Control 520.930S0A5101: 0..10 bar gauge, 4..20 mA, 7..33 V DC
#define PRESSURE_MIN_BAR   0.0f       // Pressure at 4.0 mA (bar gauge)
#define PRESSURE_MAX_BAR   10.0f      // Pressure at 20.0 mA (bar gauge)
#define SEN0262_SHUNT_OHM  120.0f     // SEN0262 V1.0 shunt resistor
#define PRESSURE_EMA_ALPHA 0.25f

// --- Cabinet Thermostat & Compressor Protection ---
#define CABINET_SETPOINT_C     -18.0f
#define CABINET_HYSTERESIS_C   2.0f    // ON >= -16.0 C, OFF <= -18.0 C
#define COMP_MIN_ON_MS         180000UL // 3 minutes minimum run
#define COMP_MIN_OFF_MS        180000UL // 3 minutes minimum off
#define COMP_BOOT_DELAY_MS     5000UL   // Wait 5s after boot before starting

// --- Condenser EC Fan (9600 8N1) ---
#define EC_FAN_FIXED_SPEED     4       // Fixed speed 1..4 when running
#define EC_FAN_IDLE_SPEED      1       // Speed 1..4 when compressor is OFF

// --- 5-Wire Unipolar EEV (ULN2003) ---
#define EEV_MAX_STEPS          480     // Full open steps (Carel E2V standard)
#define EEV_MIN_STEPS          40      // Minimum open steps while running
#define EEV_START_STEPS        180     // Pre-open position when compressor starts
#define EEV_SAFE_STEPS         200     // Fallback position if sensor faulted
#define EEV_HOME_EXTRA_STEPS   60      // Extra closing steps on boot homing
#define EEV_STEP_DELAY_MS      12      // ~83 steps/sec (safe torque for EEV)
#define EEV_START_HOLD_MS      15000UL // Hold start position for 15s

// --- R290 Superheat PI Control ---
#define SH_SETPOINT_C          6.0f    // Target superheat (K / C)
#define SH_CONTROL_INTERVAL_MS 5000UL  // Run EEV loop every 5s
#define SH_KP                  6.0f    // Steps per deg C error
#define SH_KI                  0.8f    // Integral steps per deg C * interval
#define SH_DEADBAND_C          0.5f    // Ignore tiny +/- 0.5 C noise
