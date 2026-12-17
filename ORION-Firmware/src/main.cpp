
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BMP280.h>

Adafruit_BMP280 bmp;

void setup() {
    Serial.begin(115200);
    delay(1000);

    Wire.begin(21, 22);

    Serial.println("\n===== ORION BMP280 TEST =====");

    if (!bmp.begin(0x76)) {
        Serial.println("[ERROR] BMP280 initialization failed!");
        while (1) delay(100);
    }

    Serial.println("[SUCCESS] BMP280 initialized.");

    bmp.setSampling(
        Adafruit_BMP280::MODE_NORMAL,
        Adafruit_BMP280::SAMPLING_X2,
        Adafruit_BMP280::SAMPLING_X16,
        Adafruit_BMP280::FILTER_X16,
        Adafruit_BMP280::STANDBY_MS_500
    );
}

void loop() {
    float temperature = bmp.readTemperature();
    float pressure = bmp.readPressure();

    Serial.printf(
        "Temperature: %.2f C | Pressure: %.2f Pa | %.2f hPa\n",
        temperature,
        pressure,
        pressure / 100.0
    );

    delay(1000);
}
