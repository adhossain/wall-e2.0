// WALL-E I2C live watch: for hunting loose wires by wiggling them.
// Probes every expected device about 50 times a second and prints one status
// line every 100 ms on USB serial (115200). A device that blinks off for even
// one probe is counted as a drop, so flickers too short to see are caught.
// View it with:  firmware/esp32/esp.sh watch
// Flash:         firmware/esp32/esp.sh flash i2cwatch
// Not the robot firmware: flash walle again afterwards.
//
// Line format:  W,<ms>,<live bits>,<drops 0>,<drops 1>,...,<bus1 SDA>,<bus1 SCL>,<bus2 SDA>,<bus2 SCL>,<husky power>
// Devices in order (keep in step with i2cwatch.py):
//   0 head ToF 0x29 (bus1)   1 OLED 0x3C (bus1)   2 INA219 0x40 (bus1)
//   3 ADS1115 0x48 (bus1)    4 PCA9548A 0x70 (bus1)
//   5 HuskyLens 0x32 (bus1, mux channel 0; power on GPIO18)
// Last field: HuskyLens power (1 on, 0 off). Send '1' / '0' on serial to switch it.
//   6 front ToF 0x30/0x29 (bus2)   7 rear ToF 0x31 (bus2)   8 LTC2944 0x64 (bus2)

#include <Wire.h>

TwoWire bus2 = TwoWire(1);
const int HUSKY_PWR = 18;
const int N = 9;
bool live[N];
uint32_t drops[N];
bool huskyOn = true;

bool probe(TwoWire &w, uint8_t a) { w.beginTransmission(a); return w.endTransmission() == 0; }

bool muxSelect(uint8_t mask) {
  Wire.beginTransmission(0x70); Wire.write(mask); return Wire.endTransmission() == 0;
}

void setup() {
  Serial.begin(115200);
  pinMode(HUSKY_PWR, OUTPUT); digitalWrite(HUSKY_PWR, HIGH);
  Wire.begin(21, 22, 100000);  Wire.setTimeOut(20);
  bus2.begin(16, 17, 100000);  bus2.setTimeOut(20);
  for (int i = 0; i < N; i++) { live[i] = false; drops[i] = 0; }
}

void check() {
  bool now[N];
  now[0] = probe(Wire, 0x29);
  now[1] = probe(Wire, 0x3C);
  now[2] = probe(Wire, 0x40);
  now[3] = probe(Wire, 0x48);
  now[4] = muxSelect(0x01);
  now[5] = now[4] && probe(Wire, 0x32);
  if (now[4]) muxSelect(0x00);
  // The test sketches don't re-address the bumper ToFs: after a power cycle
  // the front one is back at its factory 0x29.
  now[6] = probe(bus2, 0x30) || probe(bus2, 0x29);
  now[7] = probe(bus2, 0x31);
  now[8] = probe(bus2, 0x64);
  for (int i = 0; i < N; i++) {
    if (live[i] && !now[i] && !(i == 5 && !huskyOn)) drops[i]++;   // switched off: not a drop
    live[i] = now[i];
  }
}

uint32_t lastPrint = 0;
void setHusky(bool on) {
  if (!on) muxSelect(0x00);          // channel 0 off before the power goes
  huskyOn = on;
  digitalWrite(HUSKY_PWR, on ? HIGH : LOW);
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '1') setHusky(true);
    if (c == '0') setHusky(false);
  }
  check();
  if (millis() - lastPrint >= 100) {
    lastPrint = millis();
    uint16_t bits = 0;
    for (int i = 0; i < N; i++) if (live[i]) bits |= 1 << i;
    Serial.printf("W,%lu,%u", millis(), bits);
    for (int i = 0; i < N; i++) Serial.printf(",%lu", drops[i]);
    // Idle line levels: both should read 1 (pulled up). A 0 means held low.
    Serial.printf(",%d,%d,%d,%d,%d\n", digitalRead(21), digitalRead(22), digitalRead(16), digitalRead(17), huskyOn);
  }
  delay(15);
}
