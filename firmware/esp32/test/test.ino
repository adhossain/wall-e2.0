// WALL-E ESP32 bring-up test: blinks the blue LED, prints a heartbeat and
// scans both I2C buses every 5 s, naming the devices it knows.
//   bus 1: SDA 21 / SCL 22   bus 2: SDA 16 / SCL 27
// Flash with:  firmware/esp32/esp.sh flash test   then: esp.sh monitor

#include <Wire.h>

const int LED = 2;                 // DevKit V1 on-board LED
TwoWire bus2 = TwoWire(1);

const char *known(uint8_t a) {
  switch (a) {
    case 0x29: return "VL53L1X ToF (factory address)";
    case 0x30: return "VL53L1X front";
    case 0x31: return "VL53L1X rear";
    case 0x32: return "HuskyLens";
    case 0x3C: return "OLED SH1106";
    case 0x40: return "INA219";
    case 0x48: return "ADS1115";
    case 0x68: return "MPU6050";
    default:   return "unknown";
  }
}

void scan(TwoWire &w, const char *name) {
  int n = 0;
  Serial.printf("%s:", name);
  for (uint8_t a = 1; a < 127; a++) {
    w.beginTransmission(a);
    if (w.endTransmission() == 0) {
      Serial.printf("\n  0x%02X  %s", a, known(a));
      n++;
    }
  }
  Serial.printf(n ? "\n" : " nothing found\n");
}

void setup() {
  Serial.begin(115200);
  pinMode(LED, OUTPUT);
  Wire.begin(21, 22, 100000);
  bus2.begin(16, 27, 100000);
  delay(500);
  Serial.println("\nWALL-E ESP32 test firmware");
}

void loop() {
  static uint32_t last = 0;
  digitalWrite(LED, (millis() / 500) % 2);
  if (millis() - last >= 5000 || last == 0) {
    last = millis() | 1;
    Serial.printf("--- uptime %lu s, free heap %u bytes\n", millis() / 1000, ESP.getFreeHeap());
    scan(Wire, "I2C bus 1 (21/22)");
    scan(bus2, "I2C bus 2 (16/27)");
  }
}
