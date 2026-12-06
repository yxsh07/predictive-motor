#pragma once

// ============================================================================
// Hardware Pin Allocation (ESP32 DevKit v1 - 30-pin)
// Matches "Motor Predictive Maintenance Prototype" Brief (Pages 10-12)
// ============================================================================

// I2C Bus (400 kHz)
constexpr int PIN_I2C_SDA = 21;
constexpr int PIN_I2C_SCL = 22;

constexpr uint8_t I2C_ADDR_OLED    = 0x3C; // E-273A 0.96" OLED (SSD1315/SSD1306)
constexpr uint8_t I2C_ADDR_ADS1115 = 0x48; // E-458 ADS1115 (PENDING - not wired yet)
constexpr uint8_t I2C_ADDR_MPU6050 = 0x68; // E-14 MPU6050 (AD0 = LOW)

// SPI MicroSD Breakout (E-182)
constexpr int PIN_SD_SCK  = 18;
constexpr int PIN_SD_MISO = 19;
constexpr int PIN_SD_MOSI = 23;
constexpr int PIN_SD_CS   = 5;

// Thermal Sensors
constexpr int PIN_DS18B20 = 4;  // E-446 Waterproof probe (5k pull-up via RNW-52 #2)
constexpr int PIN_DHT22   = 13; // E-1036 Ambient Temp & RH (onboard pull-up)

// Optical Tachometer & Acoustic Sensor
constexpr int PIN_IR_TACH = 34; // E-478 KY-033 (input-only, hardware ISR)
constexpr int PIN_MIC_ADC = 32; // E-543 MAX9814 OUT (ADC1_CH4, Wi-Fi safe)

// Common-Cathode RGB LED (LED-40, 1 kOhm on each anode)
constexpr int PIN_LED_R = 14;
constexpr int PIN_LED_G = 16;
constexpr int PIN_LED_B = 17;

// Tactile Push Buttons (TC-6, active-LOW to GND)
constexpr int PIN_BTN_LEARN = 33; // Internal INPUT_PULLUP
constexpr int PIN_BTN_RESET = 36; // Input-only, external 10k pull-up via RNW-52 #2

// Remaining / Unconnected Actuators & Optional Pins (kept safe LOW)
constexpr int PIN_RELAY_CH1 = 25; // Pending: BC547 Q1 -> Relay IN1
constexpr int PIN_RELAY_CH2 = 26; // Pending: BC547 Q2 -> Relay IN2
constexpr int PIN_BUZZER    = 27; // Pending: BC547 Q3 -> Active Buzzer
constexpr int PIN_ADS_ALERT = 35; // Pending: ADS1115 ALERT/RDY
