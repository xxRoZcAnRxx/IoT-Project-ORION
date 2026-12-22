
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>

#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include <Adafruit_BMP280.h>

#include <RTClib.h>
#include <U8g2lib.h>

// ============================================================
// ORION V2 - Integrated Sensor Acquisition and Data Logger
// ESP32-WROOM-32
//
// Sensors:
//   ADXL345  - 3-axis acceleration
//   BMP280   - Temperature and pressure
//   DS3231   - Real-time clock
//   SH1106   - OLED display
//   MicroSD  - Local backup logging
//
// USB Serial:
//   DATA,sample,timestamp,ax,ay,az,temperature_C,pressure_Pa
//
// This is a bench demonstrator, not flight-qualified avionics.
// ============================================================


// ------------------------- PIN CONFIGURATION -------------------------

// I2C
#define I2C_SDA 21
#define I2C_SCL 22

// MicroSD SPI
#define SD_CS   5
#define SD_MOSI 23
#define SD_MISO 19
#define SD_SCK  18

// I2C addresses
#define ADXL345_ADDRESS 0x53
#define BMP280_ADDRESS  0x76


// ------------------------- CONFIGURATION -------------------------

#define LOG_INTERVAL 1000UL
#define SERIAL_BAUD 115200
#define LOG_FILE "/orion.csv"

// MicroSD SPI frequency
#define SD_FREQUENCY 1000000


// ------------------------- OBJECTS -------------------------

Adafruit_ADXL345_Unified adxl = Adafruit_ADXL345_Unified(12345);
Adafruit_BMP280 bmp;

RTC_DS3231 rtc;

U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(
    U8G2_R0,
    U8X8_PIN_NONE
);

SPIClass sdSPI(VSPI);


// ------------------------- SENSOR STATUS -------------------------

bool adxlReady = false;
bool bmpReady = false;
bool rtcReady = false;
bool oledReady = false;
bool sdReady = false;


// ------------------------- MEASUREMENTS -------------------------

float ax = 0.0;
float ay = 0.0;
float az = 0.0;

float temperature = 0.0;
float pressure = 0.0;

uint32_t sampleNumber = 0;
uint32_t lastLogTime = 0;


// ============================================================
// TIMESTAMP
// ============================================================

void getTimestamp(char *buffer, size_t bufferSize) {

    if (!rtcReady) {
        snprintf(
            buffer,
            bufferSize,
            "RTC_UNAVAILABLE"
        );
        return;
    }

    DateTime now = rtc.now();

    snprintf(
        buffer,
        bufferSize,
        "%04d-%02d-%02d %02d:%02d:%02d",
        now.year(),
        now.month(),
        now.day(),
        now.hour(),
        now.minute(),
        now.second()
    );
}


// ============================================================
// INITIALIZATION
// ============================================================

void initializeI2C() {

    Serial.println();
    Serial.println("Initializing I2C...");

    Wire.begin(I2C_SDA, I2C_SCL);

    Serial.println("[OK] I2C initialized.");
}


void initializeADXL345() {

    Serial.println("Initializing ADXL345...");

    if (adxl.begin(ADXL345_ADDRESS)) {

        adxl.setRange(ADXL345_RANGE_16_G);

        adxlReady = true;

        Serial.println("[OK] ADXL345 initialized.");

    } else {

        Serial.println("[ERROR] ADXL345 not detected.");
    }
}


void initializeBMP280() {

    Serial.println("Initializing BMP280...");

    if (bmp.begin(BMP280_ADDRESS)) {

        bmpReady = true;

        Serial.println("[OK] BMP280 initialized.");

    } else {

        Serial.println("[ERROR] BMP280 not detected.");
    }
}


void initializeRTC() {

    Serial.println("Initializing DS3231...");

    if (rtc.begin()) {

        rtcReady = true;

        // Set the RTC only if it has lost power.
        // This avoids resetting the clock on every restart.
        if (rtc.lostPower()) {

            Serial.println(
                "[WARNING] RTC lost power. Setting compile time."
            );

            rtc.adjust(
                DateTime(F(__DATE__), F(__TIME__))
            );
        }

        Serial.println("[OK] DS3231 initialized.");

    } else {

        Serial.println("[ERROR] DS3231 not detected.");
    }
}


void initializeOLED() {

    Serial.println("Initializing SH1106 OLED...");

    oledReady = oled.begin();

    if (oledReady) {

        oled.clearBuffer();

        oled.setFont(u8g2_font_6x10_tf);

        oled.drawStr(0, 15, "ORION V2");
        oled.drawStr(0, 32, "Initializing...");
        oled.drawStr(0, 49, "ESP32 System");

        oled.sendBuffer();

        Serial.println("[OK] OLED initialized.");

    } else {

        Serial.println("[ERROR] OLED initialization failed.");
    }
}


void initializeSD() {

    Serial.println("Initializing MicroSD...");

    sdSPI.begin(
        SD_SCK,
        SD_MISO,
        SD_MOSI,
        SD_CS
    );

    if (!SD.begin(SD_CS, sdSPI, SD_FREQUENCY)) {

        Serial.println("[ERROR] MicroSD initialization failed.");

        sdReady = false;
        return;
    }

    sdReady = true;

    Serial.println("[OK] MicroSD initialized.");

    // Open the file in append mode.
    // Create the CSV header if the file is empty.

    File file = SD.open(LOG_FILE, FILE_APPEND);

    if (!file) {

        Serial.println("[ERROR] Cannot open ORION CSV file.");

        sdReady = false;
        return;
    }

    if (file.size() == 0) {

        file.println(
            "sample,timestamp,ax,ay,az,temperature_C,pressure_Pa"
        );

        Serial.println("[OK] CSV header created.");

    } else {

        Serial.println("[OK] Existing CSV file found.");
    }

    file.close();
}


// ============================================================
// SENSOR ACQUISITION
// ============================================================

void readAccelerometer() {

    if (!adxlReady) {
        return;
    }

    sensors_event_t event;

    adxl.getEvent(&event);

    ax = event.acceleration.x;
    ay = event.acceleration.y;
    az = event.acceleration.z;
}


void readBMP280() {

    if (!bmpReady) {
        return;
    }

    temperature = bmp.readTemperature();

    pressure = bmp.readPressure();
}


void acquireMeasurements() {

    readAccelerometer();

    readBMP280();
}


// ============================================================
// USB SERIAL TELEMETRY
// ============================================================

void printTelemetry() {

    char timestamp[24];

    getTimestamp(timestamp, sizeof(timestamp));

    // Machine-readable format for the Python ground station.
    Serial.printf(
        "DATA,%lu,%s,%.3f,%.3f,%.3f,%.2f,%.2f\n",
        (unsigned long)sampleNumber,
        timestamp,
        ax,
        ay,
        az,
        temperature,
        pressure
    );
}


// ============================================================
// MICROSD LOGGING
// ============================================================

void logToSD() {

    if (!sdReady) {
        return;
    }

    File file = SD.open(LOG_FILE, FILE_APPEND);

    if (!file) {

        Serial.println("[ERROR] Failed to open CSV for writing.");

        return;
    }

    char timestamp[24];

    getTimestamp(timestamp, sizeof(timestamp));

    file.print(sampleNumber);
    file.print(",");
    file.print(timestamp);
    file.print(",");

    file.print(ax, 3);
    file.print(",");

    file.print(ay, 3);
    file.print(",");

    file.print(az, 3);
    file.print(",");

    file.print(temperature, 2);
    file.print(",");

    file.println(pressure, 2);

    file.close();
}


// ============================================================
// OLED DISPLAY
// ============================================================

void updateOLED() {

    if (!oledReady) {
        return;
    }

    oled.clearBuffer();

    oled.setFont(u8g2_font_6x10_tf);

    // Title
    oled.drawStr(0, 9, "ORION V2");

    // Accelerometer
    oled.setCursor(0, 21);
    oled.print("AX:");
    oled.print(ax, 1);

    oled.setCursor(65, 21);
    oled.print("AY:");
    oled.print(ay, 1);

    oled.setCursor(0, 33);
    oled.print("AZ:");
    oled.print(az, 1);

    // BMP280
    oled.setCursor(65, 33);
    oled.print("T:");
    oled.print(temperature, 1);
    oled.print("C");

    oled.setCursor(0, 45);
    oled.print("P:");
    oled.print(pressure / 100.0, 1);
    oled.print(" hPa");

    // System status
    oled.setCursor(0, 59);
    oled.print("SD:");

    oled.print(sdReady ? "OK" : "ERR");

    oled.setCursor(65, 59);
    oled.print("#");
    oled.print(sampleNumber);

    oled.sendBuffer();
}


// ============================================================
// SYSTEM STATUS
// ============================================================

void printSystemStatus() {

    Serial.println();
    Serial.println("========== ORION V2 STATUS ==========");

    Serial.printf(
        "ADXL345 : %s\n",
        adxlReady ? "READY" : "ERROR"
    );

    Serial.printf(
        "BMP280  : %s\n",
        bmpReady ? "READY" : "ERROR"
    );

    Serial.printf(
        "DS3231  : %s\n",
        rtcReady ? "READY" : "ERROR"
    );

    Serial.printf(
        "SH1106  : %s\n",
        oledReady ? "READY" : "ERROR"
    );

    Serial.printf(
        "MicroSD : %s\n",
        sdReady ? "READY" : "ERROR"
    );

    Serial.println("=====================================");
    Serial.println();
}


// ============================================================
// SETUP
// ============================================================

void setup() {

    Serial.begin(SERIAL_BAUD);

    delay(1000);

    Serial.println();
    Serial.println("=====================================");
    Serial.println("       ORION V2 - SYSTEM START       ");
    Serial.println("=====================================");

    // Initialize shared I2C bus
    initializeI2C();

    // Initialize sensors and peripherals
    initializeADXL345();

    initializeBMP280();

    initializeRTC();

    initializeOLED();

    initializeSD();

    // Display system status
    printSystemStatus();

    Serial.println("[ORION] Acquisition system started.");

    Serial.println(
        "[ORION] USB telemetry format: DATA,..."
    );

    Serial.println(
        "[ORION] Sampling interval: 1000 ms"
    );

    Serial.println();
}


// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

    uint32_t currentTime = millis();

    if (currentTime - lastLogTime >= LOG_INTERVAL) {

        lastLogTime = currentTime;

        // 1. Acquire measurements
        acquireMeasurements();

        // 2. Increment sample counter
        sampleNumber++;

        // 3. Send measurements to laptop over USB
        printTelemetry();

        // 4. Save measurements to MicroSD
        logToSD();

        // 5. Refresh OLED
        updateOLED();
    }
}
