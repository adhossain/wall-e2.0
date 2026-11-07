// XSHUT wiring test for the bumper ToFs, and a HuskyLens scan both ways round.
#include <Wire.h>
void scan(int sda, int scl, const char *label) {
  Wire.begin(sda, scl, 100000);
  Serial.printf("  %s:", label);
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); n++; } }
  Serial.println(n ? "" : " none");
  Wire.end();
}
void setup() {
  Serial.begin(115200);
  delay(2500);
  Serial.println("\n=== XSHUT test (bus 2, SDA 16 / SCL 17) ===");
  pinMode(4, OUTPUT); digitalWrite(4, LOW);
  pinMode(13, OUTPUT); digitalWrite(13, LOW);
  delay(50);
  scan(16, 17, "4 LOW, 13 LOW (both ToFs should be off)");
  pinMode(4, INPUT); delay(50);
  scan(16, 17, "4 released, 13 LOW (front only)");
  pinMode(4, OUTPUT); digitalWrite(4, LOW); delay(20);
  pinMode(13, INPUT); delay(50);
  scan(16, 17, "4 LOW, 13 released (rear only)");
  pinMode(4, INPUT); delay(50);
  scan(16, 17, "both released");
  Serial.println("bus 2 with SDA/SCL swapped:");
  scan(17, 16, "SDA 17 / SCL 16");
  Serial.println("=== done ===");
}
void loop() { delay(1000); }
