
#include <Arduino.h>
#include <Wire.h>

#define SDA_PIN 21
#define SCL_PIN 22

void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println("\n==============================");
    Serial.println("       ORION I2C SCANNER");
    Serial.println("==============================");

    Wire.begin(SDA_PIN, SCL_PIN);

    Serial.println("Scanning I2C bus...");

    int devicesFound = 0;

    for (byte address = 1; address < 127; address++) {
        Wire.beginTransmission(address);
        byte error = Wire.endTransmission();

        if (error == 0) {
            Serial.printf("Device found at 0x%02X\n", address);
            devicesFound++;
        }
    }

    Serial.println("------------------------------");
    Serial.printf("Total devices found: %d\n", devicesFound);
    Serial.println("Scan complete.");
}

void loop() {
}
