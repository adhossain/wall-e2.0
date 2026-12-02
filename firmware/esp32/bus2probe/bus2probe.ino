// Which pins is bus 2 really on? Scans SDA/SCL combinations every 3 s and prints
// idle line levels. Releases both bumper ToF XSHUTs so they answer (at 0x29).
#include <Wire.h>
const int combos[][2] = {{16, 27}, {16, 17}, {17, 16}, {27, 16}};
void setup() {
  Serial.begin(115200);
  pinMode(4, INPUT); pinMode(13, INPUT);
  pinMode(18, OUTPUT); digitalWrite(18, HIGH);   // HuskyLens power on
}
void loop() {
  for (auto &c : combos) {
    pinMode(c[0], INPUT_PULLUP); pinMode(c[1], INPUT_PULLUP); delay(5);
    int l0 = digitalRead(c[0]), l1 = digitalRead(c[1]);
    TwoWire w = TwoWire(1);
    w.begin(c[0], c[1], 100000); w.setTimeOut(20);
    Serial.printf("SDA %d / SCL %d  levels %d/%d :", c[0], c[1], l0, l1);
    int n = 0;
    for (uint8_t a = 1; a < 127; a++) { w.beginTransmission(a); if (w.endTransmission() == 0) { Serial.printf(" 0x%02X", a); n++; } }
    Serial.println(n ? "" : " none");
    w.end();
  }
  Serial.println("--");
  delay(3000);
}
