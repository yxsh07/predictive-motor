/**
 * @file main.cpp
 * @brief Stage-1 Hardware Verification Suite for ESP32 Motor Predictive Maintenance Node
 *
 * Tests all currently wired low-voltage peripherals:
 *   - I2C Bus (GPIO21/22): MPU6050 (0x68), OLED SSD1315/1306 (0x3C), optional ADS1115 check (0x48)
 *   - DS18B20 1-Wire Probe (GPIO4 with 5k RNW-52 pull-up)
 *   - DHT22 Temp/Humidity (GPIO13)
 *   - KY-033 IR Tachometer (GPIO34 hardware RISING ISR + 15 ms debounce)
 *   - MAX9814 Acoustic Mic (GPIO32 ADC1_CH4, 256 samples @ ~8 kHz AC-coupled RMS)
 *   - MicroSD SPI Breakout (SCK=18, MISO=19, MOSI=23, CS=5) write/read verification
 *   - Common-Cathode RGB LED (R=14, G=16, B=17)
 *   - Push Buttons: BTN1 Learn (GPIO33 INPUT_PULLUP) & BTN2 Reset (GPIO36 ext 10k pull-up)
 *
 * Keeps pending BC547 driver pins (GPIO25, 26, 27) safely LOW.
 */

#include <Arduino.h>
#include <Wire.h>   
#include <SPI.h>
#include <SD.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <DHT.h>
#include <math.h>

#include "pins.h"

// ============================================================================
// Constants & Objects
// ============================================================================
#define OLED_WIDTH   128
#define OLED_HEIGHT  64
#define OLED_RESET   -1

#define MPU_REG_SMPLRT_DIV   0x19
#define MPU_REG_CONFIG       0x1A
#define MPU_REG_ACCEL_CONFIG 0x1C
#define MPU_REG_ACCEL_XOUT_H 0x3B
#define MPU_REG_PWR_MGMT_1   0x6B
#define MPU_REG_WHO_AM_I     0x75

constexpr uint32_t I2C_FREQ_HZ          = 400000;
constexpr uint32_t TACH_DEBOUNCE_US     = 15000;   // 15 ms software debounce
constexpr int      MIC_SAMPLES          = 256;
constexpr uint32_t MIC_SAMPLE_PERIOD_US = 125;     // ~8 kHz burst
constexpr uint32_t REPORT_INTERVAL_MS   = 1000;
constexpr uint32_t DHT_INTERVAL_MS      = 2200;    // DHT22 needs >= 2s between reads
constexpr uint32_t BTN_DEBOUNCE_MS      = 40;

Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, OLED_RESET);
OneWire oneWire(PIN_DS18B20);
DallasTemperature ds18b20(&oneWire);
DHT dht(PIN_DHT22, DHT22);

// ============================================================================
// Shared Hardware Status & Telemetry Struct
// ============================================================================
struct HardwareStatus {
    bool oledOk      = false;
    bool mpuOk       = false;
    uint8_t mpuWho   = 0;
    bool adsDetected = false; // Expected false until wired
    bool dsOk        = false;
    int  dsCount     = 0;
    bool dhtOk       = false;
    bool sdOk        = false;
    uint64_t sdSizeMB = 0;
    bool btn1IdleHigh = false;
    bool btn2IdleHigh = false;
};

struct SensorData {
    // MPU6050
    float ax_g = 0.0f;
    float ay_g = 0.0f;
    float az_g = 0.0f;
    float amag_g = 0.0f;

    // Thermal
    float t_casing_c = NAN;
    float t_amb_c    = NAN;
    float rh_pct     = NAN;
    float delta_t_c  = NAN;

    // KY-033 Tachometer
    uint32_t tachPulsesWindow = 0;
    uint32_t tachPulsesTotal  = 0;
    float    rpm              = 0.0f;
    int      tachRawState     = 0;

    // MAX9814 Mic
    float micDcMv   = 0.0f;
    float micRmsMv  = 0.0f;
    int   micPpCnt  = 0;

    // Buttons
    bool     btn1Pressed = false;
    bool     btn2Pressed = false;
    uint32_t btn1Count   = 0;
    uint32_t btn2Count   = 0;
};

HardwareStatus hw;
SensorData     sensorData;

// Tachometer ISR state
volatile uint32_t g_tachWindowPulses = 0;
volatile uint32_t g_tachTotalPulses  = 0;
volatile uint32_t g_lastTachUs       = 0;

void IRAM_ATTR onTachRising() {
    uint32_t now = micros();
    if ((uint32_t)(now - g_lastTachUs) >= TACH_DEBOUNCE_US) {
        g_tachWindowPulses++;
        g_tachTotalPulses++;
        g_lastTachUs = now;
    }
}

// UI & LED modes
enum LedMode {
    LED_AUTO = 0,
    LED_RED,
    LED_GREEN,
    LED_BLUE,
    LED_AMBER,
    LED_OFF
};

LedMode ledMode = LED_AUTO;
int oledPage = 0;
constexpr int NUM_OLED_PAGES = 4;

// ============================================================================
// RGB LED Helpers (Common Cathode: HIGH = ON)
// ============================================================================
void setRgb(bool r, bool g, bool b) {
    digitalWrite(PIN_LED_R, r ? HIGH : LOW);
    digitalWrite(PIN_LED_G, g ? HIGH : LOW);
    digitalWrite(PIN_LED_B, b ? HIGH : LOW);
}

void runRgbSweep() {
    Serial.println(F("[LED] Sweeping RGB: RED -> GREEN -> BLUE -> AMBER -> OFF"));
    setRgb(true, false, false);  delay(280);
    setRgb(false, true, false);  delay(280);
    setRgb(false, false, true);  delay(280);
    setRgb(true, true, false);   delay(280);
    setRgb(false, false, false);
}

void updateStatusLed() {
    switch (ledMode) {
        case LED_RED:   setRgb(true, false, false); break;
        case LED_GREEN: setRgb(false, true, false); break;
        case LED_BLUE:  setRgb(false, false, true); break;
        case LED_AMBER: setRgb(true, true, false);  break;
        case LED_OFF:   setRgb(false, false, false); break;
        case LED_AUTO:
        default: {
            bool coreSensorsOk = hw.oledOk && hw.mpuOk && hw.dsOk && hw.dhtOk && hw.sdOk;
            if (coreSensorsOk) {
                setRgb(false, true, false); // Solid Green: all wired checks pass
            } else if (hw.mpuOk || hw.oledOk) {
                setRgb(true, true, false);  // Amber: partial pass / check warnings
            } else {
                setRgb(true, false, false); // Red: major bus failure
            }
            break;
        }
    }
}

// ============================================================================
// I2C & MPU6050 Low-Level Helpers
// ============================================================================
bool i2cWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val);
    return (Wire.endTransmission() == 0);
}

bool i2cReadBytes(uint8_t addr, uint8_t reg, uint8_t count, uint8_t* dest) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    uint8_t received = Wire.requestFrom((int)addr, (int)count);
    if (received != count) {
        return false;
    }
    for (uint8_t i = 0; i < count; i++) {
        dest[i] = Wire.read();
    }
    return true;
}

void scanI2CBus() {
    Serial.println(F("\n--- I2C Bus Scan (GPIO21=SDA, GPIO22=SCL @ 400 kHz) ---"));
    hw.oledOk = false;
    hw.mpuOk = false;
    hw.adsDetected = false;

    int found = 0;
    for (uint8_t addr = 1; addr < 127; addr++) {
        Wire.beginTransmission(addr);
        uint8_t err = Wire.endTransmission();
        if (err == 0) {
            found++;
            Serial.printf("  [FOUND] 0x%02X", addr);
            if (addr == I2C_ADDR_OLED) {
                Serial.print(F(" -> OLED Display (SSD1315/SSD1306)"));
                hw.oledOk = true;
            } else if (addr == I2C_ADDR_MPU6050) {
                Serial.print(F(" -> MPU6050 Accelerometer"));
                hw.mpuOk = true;
            } else if (addr == I2C_ADDR_ADS1115) {
                Serial.print(F(" -> ADS1115 16-bit ADC"));
                hw.adsDetected = true;
            } else {
                Serial.print(F(" -> Unknown I2C Device"));
            }
            Serial.println();
        }
    }
    if (found == 0) {
        Serial.println(F("  [FAIL] No I2C devices found! Check 3.3V, GND, SDA(21), SCL(22)."));
    }

    Serial.printf("  Summary: OLED(0x3C)=%s | MPU6050(0x68)=%s | ADS1115(0x48)=%s\n",
                  hw.oledOk ? "OK" : "MISSING",
                  hw.mpuOk ? "OK" : "MISSING",
                  hw.adsDetected ? "DETECTED" : "NOT WIRED YET (Expected)");
}

bool initMpu6050() {
    if (!hw.mpuOk) return false;

    uint8_t who = 0;
    if (!i2cReadBytes(I2C_ADDR_MPU6050, MPU_REG_WHO_AM_I, 1, &who)) {
        Serial.println(F("[MPU6050] Failed to read WHO_AM_I"));
        hw.mpuOk = false;
        return false;
    }
    hw.mpuWho = who;

    // Wake up MPU6050 (clear SLEEP bit), set PLL with X-axis gyro ref
    if (!i2cWriteReg(I2C_ADDR_MPU6050, MPU_REG_PWR_MGMT_1, 0x01)) {
        hw.mpuOk = false;
        return false;
    }
    delay(20);

    // DLPF_CFG = 1 (Accel BW = 184 Hz, Fs = 1 kHz) per brief
    i2cWriteReg(I2C_ADDR_MPU6050, MPU_REG_CONFIG, 0x01);
    // SMPLRT_DIV = 1 -> 1 kHz / (1 + 1) = 500 Hz (512 Hz target in full DSP)
    i2cWriteReg(I2C_ADDR_MPU6050, MPU_REG_SMPLRT_DIV, 0x01);
    // AFS_SEL = 0 -> +/-2g (16384 LSB/g)
    i2cWriteReg(I2C_ADDR_MPU6050, MPU_REG_ACCEL_CONFIG, 0x00);

    Serial.printf("[MPU6050] Init OK (WHO_AM_I=0x%02X, Range=+/-2g, DLPF=184Hz)\n", who);
    return true;
}

bool readMpu6050() {
    if (!hw.mpuOk) return false;
    uint8_t raw[6];
    if (!i2cReadBytes(I2C_ADDR_MPU6050, MPU_REG_ACCEL_XOUT_H, 6, raw)) {
        return false;
    }
    int16_t axRaw = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ayRaw = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t azRaw = (int16_t)((raw[4] << 8) | raw[5]);

    constexpr float LSB_PER_G = 16384.0f;
    sensorData.ax_g = axRaw / LSB_PER_G;
    sensorData.ay_g = ayRaw / LSB_PER_G;
    sensorData.az_g = azRaw / LSB_PER_G;
    sensorData.amag_g = sqrtf(sensorData.ax_g * sensorData.ax_g +
                              sensorData.ay_g * sensorData.ay_g +
                              sensorData.az_g * sensorData.az_g);
    return true;
}

// ============================================================================
// MicroSD Test
// ============================================================================
void testMicroSD() {
    Serial.println(F("\n--- MicroSD SPI Test (SCK=18, MISO=19, MOSI=23, CS=5) ---"));
    SD.end();
    SPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);

    if (!SD.begin(PIN_SD_CS, SPI, 4000000)) {
        Serial.println(F("  [FAIL] SD.begin() failed (check card inserted, 3.3V, CS=5, MISO/MOSI/SCK)."));
        hw.sdOk = false;
        hw.sdSizeMB = 0;
        return;
    }

    uint8_t cardType = SD.cardType();
    if (cardType == CARD_NONE) {
        Serial.println(F("  [FAIL] No SD card detected in slot."));
        hw.sdOk = false;
        hw.sdSizeMB = 0;
        return;
    }

    const char* typeStr = (cardType == CARD_MMC)  ? "MMC" :
                          (cardType == CARD_SD)   ? "SDSC" :
                          (cardType == CARD_SDHC) ? "SDHC" : "UNKNOWN";
    hw.sdSizeMB = SD.cardSize() / (1024ULL * 1024ULL);
    Serial.printf("  [OK] Card Type: %s | Size: %llu MB\n", typeStr, hw.sdSizeMB);

    const char* testPath = "/hw_test.txt";
    const char* expected = "ESP32_PDM_SD_OK";

    File wf = SD.open(testPath, FILE_WRITE);
    if (!wf) {
        Serial.println(F("  [FAIL] Could not open /hw_test.txt for writing."));
        hw.sdOk = false;
        return;
    }
    wf.print(expected);
    wf.close();

    File rf = SD.open(testPath, FILE_READ);
    if (!rf) {
        Serial.println(F("  [FAIL] Could not open /hw_test.txt for reading."));
        hw.sdOk = false;
        return;
    }
    String readBack = rf.readString();
    rf.close();

    if (readBack == expected) {
        Serial.println(F("  [PASS] MicroSD write/readback verified (/hw_test.txt)."));
        hw.sdOk = true;
    } else {
        Serial.printf("  [FAIL] MicroSD readback mismatch: got '%s'\n", readBack.c_str());
        hw.sdOk = false;
    }
}

// ============================================================================
// MAX9814 Acoustic Burst Sampler (~8 kHz, 256 samples, AC-coupled RMS)
// ============================================================================
void sampleMicrophone() {
    uint16_t buf[MIC_SAMPLES];
    uint32_t sum = 0;
    uint16_t minVal = 4095;
    uint16_t maxVal = 0;

    uint32_t nextTick = micros();
    for (int i = 0; i < MIC_SAMPLES; i++) {
        while ((int32_t)(micros() - nextTick) < 0) {
            // Busy-wait for uniform ~8 kHz sampling
        }
        nextTick += MIC_SAMPLE_PERIOD_US;
        uint16_t v = (uint16_t)analogRead(PIN_MIC_ADC);
        buf[i] = v;
        sum += v;
        if (v < minVal) minVal = v;
        if (v > maxVal) maxVal = v;
    }

    float mean = (float)sum / MIC_SAMPLES;
    double sqSum = 0.0;
    for (int i = 0; i < MIC_SAMPLES; i++) {
        float ac = (float)buf[i] - mean;
        sqSum += (double)(ac * ac);
    }
    float rmsCounts = sqrtf((float)(sqSum / MIC_SAMPLES));
    constexpr float MV_PER_COUNT = 3300.0f / 4095.0f;

    sensorData.micDcMv  = mean * MV_PER_COUNT;
    sensorData.micRmsMv = rmsCounts * MV_PER_COUNT;
    sensorData.micPpCnt = (int)(maxVal - minVal);
}

// ============================================================================
// OLED Display Rendering (4 Pages)
// ============================================================================
void renderOled() {
    if (!hw.oledOk) return;

    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);

    if (oledPage == 0) {
        display.println(F("PDM HW TEST [1/4] ALL"));
        display.drawFastHLine(0, 9, 128, SSD1306_WHITE);

        display.setCursor(0, 12);
        display.printf("ACC:%s |a|=%.2fg", hw.mpuOk ? "OK" : "--", sensorData.amag_g);

        display.setCursor(0, 22);
        if (!isnan(sensorData.t_casing_c)) {
            display.printf("DS18:%.1fC", sensorData.t_casing_c);
        } else {
            display.print(F("DS18:--"));
        }
        if (!isnan(sensorData.t_amb_c)) {
            display.printf(" AMB:%.1fC", sensorData.t_amb_c);
        }

        display.setCursor(0, 32);
        display.printf("RH:%s%.0f%% RPM:%.0f",
                       isnan(sensorData.rh_pct) ? "--" : "",
                       isnan(sensorData.rh_pct) ? 0.0f : sensorData.rh_pct,
                       sensorData.rpm);

        display.setCursor(0, 42);
        display.printf("MIC:%.1fmVpp(%d)", sensorData.micRmsMv, sensorData.micPpCnt);

        display.setCursor(0, 54);
        display.printf("SD:%s ADS:PEND B1:%lu B2:%lu",
                       hw.sdOk ? "OK" : "NO",
                       (unsigned long)sensorData.btn1Count,
                       (unsigned long)sensorData.btn2Count);
    } else if (oledPage == 1) {
        display.println(F("PDM HW TEST [2/4] VIB"));
        display.drawFastHLine(0, 9, 128, SSD1306_WHITE);

        display.setCursor(0, 13);
        display.printf("MPU6050 (0x68): %s", hw.mpuOk ? "OK" : "FAIL");
        display.setCursor(0, 23);
        display.printf("Ax: %+.3f g", sensorData.ax_g);
        display.setCursor(0, 33);
        display.printf("Ay: %+.3f g", sensorData.ay_g);
        display.setCursor(0, 43);
        display.printf("Az: %+.3f g", sensorData.az_g);
        display.setCursor(0, 54);
        display.printf("MIC AC RMS: %.2f mV", sensorData.micRmsMv);
    } else if (oledPage == 2) {
        display.println(F("PDM HW TEST [3/4] THM"));
        display.drawFastHLine(0, 9, 128, SSD1306_WHITE);

        display.setCursor(0, 13);
        display.printf("DS18B20: %.2f C", isnan(sensorData.t_casing_c) ? -99.9f : sensorData.t_casing_c);
        display.setCursor(0, 23);
        display.printf("DHT22 T: %.2f C", isnan(sensorData.t_amb_c) ? -99.9f : sensorData.t_amb_c);
        display.setCursor(0, 33);
        display.printf("DHT22 RH: %.1f %%", isnan(sensorData.rh_pct) ? -1.0f : sensorData.rh_pct);
        display.setCursor(0, 43);
        display.printf("Delta-T: %+.2f C", isnan(sensorData.delta_t_c) ? 0.0f : sensorData.delta_t_c);
        display.setCursor(0, 54);
        display.printf("KY033:%d RPM:%.0f", sensorData.tachRawState, sensorData.rpm);
    } else {
        display.println(F("PDM HW TEST [4/4] SYS"));
        display.drawFastHLine(0, 9, 128, SSD1306_WHITE);

        display.setCursor(0, 13);
        display.printf("SD:%s (%lluMB)", hw.sdOk ? "PASS" : "FAIL", hw.sdSizeMB);
        display.setCursor(0, 23);
        display.printf("ADS(0x48): %s", hw.adsDetected ? "FOUND" : "PENDING");
        display.setCursor(0, 33);
        display.printf("BTN1(33):%s #%lu", sensorData.btn1Pressed ? "DN" : "UP", (unsigned long)sensorData.btn1Count);
        display.setCursor(0, 43);
        display.printf("BTN2(36):%s #%lu", sensorData.btn2Pressed ? "DN" : "UP", (unsigned long)sensorData.btn2Count);
        display.setCursor(0, 54);
        display.printf("BTN1:Page+LED BTN2:Rst");
    }

    display.display();
}

// ============================================================================
// Button Polling (20 ms debounced)
// ============================================================================
void pollButtons() {
    static bool lastRaw1 = HIGH;
    static bool lastRaw2 = HIGH;
    static bool stable1  = HIGH;
    static bool stable2  = HIGH;
    static uint32_t t1   = 0;
    static uint32_t t2   = 0;

    uint32_t now = millis();
    bool r1 = digitalRead(PIN_BTN_LEARN);
    bool r2 = digitalRead(PIN_BTN_RESET);

    if (r1 != lastRaw1) { lastRaw1 = r1; t1 = now; }
    if ((now - t1) >= BTN_DEBOUNCE_MS && r1 != stable1) {
        stable1 = r1;
        if (stable1 == LOW) {
            sensorData.btn1Count++;
            oledPage = (oledPage + 1) % NUM_OLED_PAGES;
            ledMode = (LedMode)(((int)ledMode + 1) % 6);
            Serial.printf("[BTN1 GPIO33] Pressed (#%lu) -> OLED Page %d/4, LED Mode %d\n",
                          (unsigned long)sensorData.btn1Count, oledPage + 1, (int)ledMode);
            updateStatusLed();
            renderOled();
        }
    }

    if (r2 != lastRaw2) { lastRaw2 = r2; t2 = now; }
    if ((now - t2) >= BTN_DEBOUNCE_MS && r2 != stable2) {
        stable2 = r2;
        if (stable2 == LOW) {
            sensorData.btn2Count++;
            noInterrupts();
            g_tachTotalPulses = 0;
            g_tachWindowPulses = 0;
            interrupts();
            sensorData.tachPulsesTotal = 0;
            Serial.printf("[BTN2 GPIO36] Pressed (#%lu) -> Tachometer counters reset!\n",
                          (unsigned long)sensorData.btn2Count);
            setRgb(false, false, true);
            delay(120);
            updateStatusLed();
            renderOled();
        }
    }

    sensorData.btn1Pressed = (stable1 == LOW);
    sensorData.btn2Pressed = (stable2 == LOW);
}

// ============================================================================
// Serial Command Handler
// ============================================================================
void printHelp() {
    Serial.println(F("\nCommands: [h/?]=help  [s]=rescan I2C & MicroSD  [l]=RGB sweep  [p]=next OLED page  [r]=reset counters"));
}

void handleSerial() {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\r' || c == '\n' || c == ' ') continue;
        switch (c) {
            case 'h':
            case '?':
                printHelp();
                break;
            case 's':
                scanI2CBus();
                initMpu6050();
                testMicroSD();
                updateStatusLed();
                break;
            case 'l':
                runRgbSweep();
                updateStatusLed();
                break;
            case 'p':
                oledPage = (oledPage + 1) % NUM_OLED_PAGES;
                Serial.printf("[CMD] OLED Page -> %d/%d\n", oledPage + 1, NUM_OLED_PAGES);
                renderOled();
                break;
            case 'r':
                noInterrupts();
                g_tachTotalPulses = 0;
                g_tachWindowPulses = 0;
                interrupts();
                sensorData.btn1Count = 0;
                sensorData.btn2Count = 0;
                ledMode = LED_AUTO;
                updateStatusLed();
                Serial.println(F("[CMD] Counters & LED mode reset to AUTO."));
                break;
            default:
                Serial.printf("[CMD] Unknown command '%c'. Send 'h' for help.\n", c);
                break;
        }
    }
}

// ============================================================================
// Setup
// ============================================================================
void setup() {
    // 1. Keep pending BC547 driver pins safely LOW immediately at boot
    pinMode(PIN_RELAY_CH1, OUTPUT); digitalWrite(PIN_RELAY_CH1, LOW);
    pinMode(PIN_RELAY_CH2, OUTPUT); digitalWrite(PIN_RELAY_CH2, LOW);
    pinMode(PIN_BUZZER, OUTPUT);    digitalWrite(PIN_BUZZER, LOW);

    // 2. RGB LED pins
    pinMode(PIN_LED_R, OUTPUT);
    pinMode(PIN_LED_G, OUTPUT);
    pinMode(PIN_LED_B, OUTPUT);
    setRgb(false, false, false);

    // 3. Buttons & Tachometer & ADC
    pinMode(PIN_BTN_LEARN, INPUT_PULLUP);
    pinMode(PIN_BTN_RESET, INPUT); // Input-only pin; uses external 10k RNW-52 #2 pull-up
    pinMode(PIN_IR_TACH, INPUT);   // Input-only pin; driven by KY-033 module
    pinMode(PIN_ADS_ALERT, INPUT); // Pending
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);

    Serial.begin(115200);
    delay(400);

    Serial.println(F("\n================================================================"));
    Serial.println(F("  ESP32 Predictive Maintenance - Stage-1 Hardware Diagnostic"));
    Serial.println(F("  Wired: I2C(MPU+OLED), DS18B20, DHT22, KY-033, MAX9814, SD, UI"));
    Serial.println(F("  Pending: ADS1115 (0x48), CT Bias, BC547 Drivers, Relays/Buzzer"));
    Serial.println(F("================================================================"));

    // RGB Startup Sweep
    runRgbSweep();

    // Check button idle states (verifies pull-ups!)
    hw.btn1IdleHigh = (digitalRead(PIN_BTN_LEARN) == HIGH);
    hw.btn2IdleHigh = (digitalRead(PIN_BTN_RESET) == HIGH);
    Serial.printf("\n--- Push Button Pull-Up Check ---\n");
    Serial.printf("  BTN1 (GPIO33, internal pull-up): %s\n",
                  hw.btn1IdleHigh ? "OK (HIGH at rest)" : "LOW at rest (stuck/held)");
    Serial.printf("  BTN2 (GPIO36, RNW-52 #2 10k pull-up): %s\n",
                  hw.btn2IdleHigh ? "OK (HIGH at rest)" : "LOW at rest! Check RNW-52 #2 Pin1->3.3V & Pin4->GPIO36");

    // I2C Init + Scan
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ_HZ);
    scanI2CBus();

    // OLED Init
    if (hw.oledOk) {
        if (display.begin(SSD1306_SWITCHCAPVCC, I2C_ADDR_OLED)) {
            display.clearDisplay();
            display.setTextSize(1);
            display.setTextColor(SSD1306_WHITE);
            display.setCursor(0, 0);
            display.println(F("PDM ESP32 SELF-TEST"));
            display.println(F("-------------------"));
            display.printf("MPU6050: %s\n", hw.mpuOk ? "OK" : "FAIL");
            display.printf("ADS1115: PENDING\n");
            display.println(F("Scanning sensors..."));
            display.display();
            Serial.println(F("[OLED] SSD1306/SSD1315 initialized (0x3C)."));
        } else {
            hw.oledOk = false;
            Serial.println(F("[OLED] display.begin() failed."));
        }
    }

    // MPU6050 Init
    initMpu6050();

    // DS18B20 Init
    Serial.println(F("\n--- DS18B20 1-Wire Test (GPIO4, 5k RNW-52 pull-up) ---"));
    ds18b20.begin();
    hw.dsCount = ds18b20.getDeviceCount();
    if (hw.dsCount > 0) {
        hw.dsOk = true;
        ds18b20.setResolution(12);
        ds18b20.setWaitForConversion(true);
        ds18b20.requestTemperatures();
        float t = ds18b20.getTempCByIndex(0);
        ds18b20.setWaitForConversion(false);
        ds18b20.requestTemperatures(); // Kick off async conversion for loop
        Serial.printf("  [OK] Found %d DS18B20 sensor(s). Initial Temp = %.2f C\n", hw.dsCount, t);
        sensorData.t_casing_c = (t != DEVICE_DISCONNECTED_C) ? t : NAN;
    } else {
        hw.dsOk = false;
        Serial.println(F("  [FAIL] No DS18B20 found on GPIO4! Check probe wiring & RNW-52 #2 Pins 2+3 pull-up."));
    }

    // DHT22 Init (needs ~2s after power-up)
    Serial.println(F("\n--- DHT22 Test (GPIO13) ---"));
    dht.begin();
    delay(2000);
    float dt = dht.readTemperature();
    float drh = dht.readHumidity();
    if (!isnan(dt) && !isnan(drh)) {
        hw.dhtOk = true;
        sensorData.t_amb_c = dt;
        sensorData.rh_pct = drh;
        Serial.printf("  [OK] DHT22 T_amb = %.2f C, RH = %.1f %%\n", dt, drh);
    } else {
        hw.dhtOk = false;
        Serial.println(F("  [FAIL] DHT22 returned NaN! Check VCC=3.3V, GND, DATA=GPIO13."));
    }

    // KY-033 Tachometer
    Serial.println(F("\n--- KY-033 Optical Tachometer Test (GPIO34) ---"));
    int irState = digitalRead(PIN_IR_TACH);
    Serial.printf("  Initial Logic State = %d (%s). Wave white strip to test ISR!\n",
                  irState, irState ? "HIGH" : "LOW");
    attachInterrupt(digitalPinToInterrupt(PIN_IR_TACH), onTachRising, RISING);

    // MAX9814 Microphone
    Serial.println(F("\n--- MAX9814 Microphone Test (GPIO32 / ADC1_CH4) ---"));
    sampleMicrophone();
    Serial.printf("  DC Bias = %.1f mV | AC RMS = %.2f mV | Peak-to-Peak = %d counts\n",
                  sensorData.micDcMv, sensorData.micRmsMv, sensorData.micPpCnt);

    // MicroSD
    testMicroSD();

    updateStatusLed();
    renderOled();
    printHelp();
    Serial.println(F("\n=== Entering Live Telemetry Loop (1 Hz) ==="));
}

// ============================================================================
// Main Loop
// ============================================================================
void loop() {
    static uint32_t lastReportMs = 0;
    static uint32_t lastDhtMs    = 0;

    pollButtons();
    handleSerial();

    uint32_t now = millis();

    // Poll DHT22 at >= 2.2 s cadence
    if ((now - lastDhtMs) >= DHT_INTERVAL_MS) {
        lastDhtMs = now;
        float t = dht.readTemperature();
        float h = dht.readHumidity();
        if (!isnan(t) && !isnan(h)) {
            hw.dhtOk = true;
            sensorData.t_amb_c = t;
            sensorData.rh_pct  = h;
        }
    }

    // 1 Hz live sensor readout + OLED refresh
    if ((now - lastReportMs) >= REPORT_INTERVAL_MS) {
        uint32_t elapsedMs = now - lastReportMs;
        lastReportMs = now;

        // 1. MPU6050
        readMpu6050();

        // 2. DS18B20 (read finished async conversion & start next)
        if (hw.dsOk) {
            float tc = ds18b20.getTempCByIndex(0);
            if (tc != DEVICE_DISCONNECTED_C && tc > -55.0f && tc < 125.0f) {
                sensorData.t_casing_c = tc;
            }
            ds18b20.requestTemperatures();
        }
        if (!isnan(sensorData.t_casing_c) && !isnan(sensorData.t_amb_c)) {
            sensorData.delta_t_c = sensorData.t_casing_c - sensorData.t_amb_c;
        }

        // 3. KY-033 Tachometer
        noInterrupts();
        uint32_t winPulses = g_tachWindowPulses;
        g_tachWindowPulses = 0;
        uint32_t totPulses = g_tachTotalPulses;
        interrupts();

        sensorData.tachPulsesWindow = winPulses;
        sensorData.tachPulsesTotal  = totPulses;
        sensorData.tachRawState     = digitalRead(PIN_IR_TACH);
        sensorData.rpm = (elapsedMs > 0) ? ((float)winPulses * 60000.0f / (float)elapsedMs) : 0.0f;

        // 4. MAX9814 Microphone
        sampleMicrophone();

        // 5. OLED & Status LED
        updateStatusLed();
        renderOled();

        // 6. Serial Summary
        Serial.printf(
            "[%6lus] MPU(%.2f,%.2f,%.2f |a|=%.2fg) | DS18=%.2fC DHT=%.2fC/%.1f%% dT=%+.2fC | IR=%d RPM=%.0f(tot=%lu) | MIC_dc=%.0fmV rms=%.2fmV pp=%d | BTN1=%d(#%lu) BTN2=%d(#%lu)\n",
            (unsigned long)(now / 1000UL),
            sensorData.ax_g, sensorData.ay_g, sensorData.az_g, sensorData.amag_g,
            isnan(sensorData.t_casing_c) ? -99.9f : sensorData.t_casing_c,
            isnan(sensorData.t_amb_c) ? -99.9f : sensorData.t_amb_c,
            isnan(sensorData.rh_pct) ? -1.0f : sensorData.rh_pct,
            isnan(sensorData.delta_t_c) ? 0.0f : sensorData.delta_t_c,
            sensorData.tachRawState,
            sensorData.rpm,
            (unsigned long)sensorData.tachPulsesTotal,
            sensorData.micDcMv,
            sensorData.micRmsMv,
            sensorData.micPpCnt,
            sensorData.btn1Pressed ? 1 : 0, (unsigned long)sensorData.btn1Count,
            sensorData.btn2Pressed ? 1 : 0, (unsigned long)sensorData.btn2Count
        );
    }
}
