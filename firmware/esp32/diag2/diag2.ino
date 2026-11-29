// I2C troubleshooting: line levels, normal + swapped scans, HuskyLens UART knock.
#include <Wire.h>

void levels(int sda, int scl, const char *name) {
  pinMode(sda, INPUT_PULLUP); pinMode(scl, INPUT_PULLUP);
  delay(5);
  int a = digitalRead(sda), b = digitalRead(scl);
  pinMode(sda, INPUT); pinMode(scl, INPUT);
  delay(5);
  int c = digitalRead(sda), d = digitalRead(scl);
  Serial.printf("%s idle: GPIO%d=%d GPIO%d=%d (with pull-up) | %d %d (no ESP32 pull-up: 1 = module pull-ups present)\n",
                name, sda, a, scl, b, c, d);
}

void scanPins(int sda, int scl, const char *label) {
  TwoWire &w = Wire;
  w.begin(sda, scl, 50000);
  Serial.printf("  scan SDA=%d SCL=%d %s:", sda, scl, label);
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    w.beginTransmission(a);
    if (w.endTransmission() == 0) { Serial.printf(" 0x%02X", a); n++; }
  }
  Serial.println(n ? "" : " none");
  w.end();
}

bool huskyUart(int rx, int tx, long baud) {
  Serial2.begin(baud, SERIAL_8N1, rx, tx);
  delay(50);
  while (Serial2.available()) Serial2.read();
  const uint8_t knock[] = {0x55, 0xAA, 0x11, 0x00, 0x2C, 0x3C};
  Serial2.write(knock, sizeof(knock));
  uint8_t buf[16]; int n = 0; uint32_t t0 = millis();
  while (millis() - t0 < 300 && n < 16) if (Serial2.available()) buf[n++] = Serial2.read();
  Serial2.end();
  Serial.printf("  HuskyLens UART rx=%d tx=%d @%ld: %d bytes", rx, tx, baud, n);
  for (int i = 0; i < n; i++) Serial.printf(" %02X", buf[i]);
  Serial.println();
  return n >= 6 && buf[0] == 0x55 && buf[1] == 0xAA;
}

void setup() {
  Serial.begin(115200);
  delay(3000);   // give the HuskyLens time to boot
  Serial.println("\n=== I2C troubleshooting ===");
  levels(21, 22, "bus1");
  levels(16, 27, "bus2");
  Serial.println("bus1 (gimbal ToF expected 0x29, ADS 0x48):");
  scanPins(21, 22, "(normal)");
  scanPins(22, 21, "(swapped)");
  Serial.println("bus2 (HuskyLens expected 0x32):");
  scanPins(16, 27, "(normal)");
  scanPins(27, 16, "(swapped)");
  Serial.println("HuskyLens in UART mode? (T is its TX, R its RX)");
  huskyUart(16, 27, 9600);
  huskyUart(27, 16, 9600);
  huskyUart(16, 27, 115200);
  huskyUart(27, 16, 115200);
  Serial.println("=== done ===");
}

void loop() { delay(1000); }
