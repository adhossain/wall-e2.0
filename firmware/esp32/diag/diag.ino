// WALL-E ESP32 hardware diagnostic. Once a second prints:
//  - I2C devices on both buses
//  - ADS1115: A0 battery (Voltage Sensor, x5), A1 ACS712-30A (10k/10k, x2), A2 cliff
//  - ToF distances: head (bus 1, 0x29), front 0x30 / rear 0x31 (bus 2, via XSHUT 4 / 13)
//  - HuskyLens knock (bus 2, 0x32)
//  - encoders, quadrature-decoded: signed counts (L 25/26, R 32/33)
// Shows a test screen on the OLED (SH1106, bus 1, 0x3C) if present.
// Flash: firmware/esp32/esp.sh flash diag

#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <VL53L1X.h>
#include <U8g2lib.h>

TwoWire bus2 = TwoWire(1);
Adafruit_ADS1115 ads;
VL53L1X tofHead, tofFront, tofRear;
U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
bool adsOk, headOk, frontOk, rearOk, oledOk;

const int XSHUT_F = 4, XSHUT_R = 13;

// ---- encoders: full quadrature decode on every edge of A and B
struct Enc { int a, b; volatile int32_t count; volatile uint8_t state; volatile uint32_t bad; };
// As wired (spin-tested 2026-11-07): left motor encoder on 25/26, right on 32/33; both count up going forward.
Enc encL = {25, 26, 0, 0, 0}, encR = {32, 33, 0, 0, 0};
const int L_SIGN = +1, R_SIGN = +1;
// index = old state (2 bits) << 2 | new state; +1 / -1 / 0, 2 = impossible jump
const int8_t QDEC[16] = {0, +1, -1, 2, -1, 0, 2, +1, +1, 2, 0, -1, 2, -1, +1, 0};
void IRAM_ATTR step(Enc &e) {
  uint8_t s = (digitalRead(e.a) << 1) | digitalRead(e.b);
  int8_t d = QDEC[(e.state << 2) | s];
  if (d == 2) e.bad++; else e.count += d;
  e.state = s;
}
void IRAM_ATTR isrL() { step(encL); }
void IRAM_ATTR isrR() { step(encR); }
void encBegin(Enc &e, void (*isr)()) {
  pinMode(e.a, INPUT_PULLUP); pinMode(e.b, INPUT_PULLUP);
  e.state = (digitalRead(e.a) << 1) | digitalRead(e.b);
  attachInterrupt(e.a, isr, CHANGE); attachInterrupt(e.b, isr, CHANGE);
}

bool present(TwoWire &w, uint8_t a) { w.beginTransmission(a); return w.endTransmission() == 0; }

void scan(TwoWire &w, const char *name) {
  Serial.printf("%s:", name);
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) if (present(w, a)) { Serial.printf(" 0x%02X", a); n++; }
  Serial.println(n ? "" : " none");
}

bool tofStart(VL53L1X &t, TwoWire &w, uint8_t newAddr) {
  t.setBus(&w); t.setTimeout(300);
  if (!t.init()) return false;
  if (newAddr) t.setAddress(newAddr);
  t.setDistanceMode(VL53L1X::Long); t.setMeasurementTimingBudget(50000); t.startContinuous(60);
  return true;
}

void tofPrint(const char *name, bool ok, VL53L1X &t) {
  if (!ok) { Serial.printf(" %s=absent", name); return; }
  uint16_t mm = t.read();
  Serial.printf(" %s=%umm(%s)", name, mm, t.timeoutOccurred() ? "timeout" : VL53L1X::rangeStatusToString(t.ranging_data.range_status));
}

bool huskyKnock() {
  const uint8_t knock[] = {0x55, 0xAA, 0x11, 0x00, 0x2C, 0x3C};
  bus2.beginTransmission(0x32); bus2.write(knock, sizeof(knock));
  if (bus2.endTransmission() != 0) return false;
  delay(20);
  uint8_t b[6] = {0}; int n = 0;
  bus2.requestFrom(0x32, 6);
  while (bus2.available() && n < 6) b[n++] = bus2.read();
  return n == 6 && b[0] == 0x55 && b[1] == 0xAA && b[4] == 0x2E;
}

void setup() {
  Serial.begin(115200);
  // hold both bumper ToFs off before the buses start
  pinMode(XSHUT_F, OUTPUT); digitalWrite(XSHUT_F, LOW);
  pinMode(XSHUT_R, OUTPUT); digitalWrite(XSHUT_R, LOW);
  Wire.begin(21, 22, 100000);
  bus2.begin(16, 17, 100000);
  encBegin(encL, isrL);
  encBegin(encR, isrR);
  delay(2000);   // HuskyLens boot

  adsOk = ads.begin(0x48, &Wire);
  if (adsOk) ads.setGain(GAIN_ONE);
  headOk = present(Wire, 0x29) && tofStart(tofHead, Wire, 0);
  // bumpers: release one at a time (float the pin: the module pulls XSHUT up)
  pinMode(XSHUT_F, INPUT); delay(10);
  frontOk = present(bus2, 0x29) && tofStart(tofFront, bus2, 0x30);
  pinMode(XSHUT_R, INPUT); delay(10);
  rearOk = present(bus2, 0x29) && tofStart(tofRear, bus2, 0x31);
  oledOk = present(Wire, 0x3C);
  if (oledOk) {
    oled.setBusClock(100000);
    oled.begin();
    oled.clearBuffer();
    oled.setFont(u8g2_font_6x12_tr);
    oled.drawStr(0, 12, "WALL-E ESP32 diag");
    oled.drawStr(0, 30, "OLED OK on bus 1");
    oled.drawFrame(0, 40, 128, 24);
    oled.sendBuffer();
  }
  Serial.printf("\nWALL-E ESP32 diag: ADS %d, ToF head %d front %d rear %d, OLED %d\n",
                adsOk, headOk, frontOk, rearOk, oledOk);
}

void loop() {
  // fast encoder line every 100 ms (esp.sh enc shows it live); full report every second
  static uint32_t lastFull = 0;
  delay(100);
  Serial.printf("ENC %ld %ld %lu %lu %d%d %d%d\n", (long)(L_SIGN * encL.count), (long)(R_SIGN * encR.count),
                (unsigned long)encL.bad, (unsigned long)encR.bad,
                digitalRead(encL.a), digitalRead(encL.b), digitalRead(encR.a), digitalRead(encR.b));
  if (millis() - lastFull < 1000) return;
  lastFull = millis();
  scan(Wire, "bus1");
  scan(bus2, "bus2");
  if (adsOk) {
    float v[4];
    for (int c = 0; c < 4; c++) v[c] = ads.computeVolts(ads.readADC_SingleEnded(c));
    float acsOut = v[1] * 2.0f;
    Serial.printf("ADS battery %.2f V (A0 %.3f) | ACS712 OUT %.3f V (A1 %.3f) ~%.1f A | cliff A2 %.3f V | A3 %.3f V\n",
                  v[0] * 5.0f, v[0], acsOut, v[1], (acsOut - 2.5f) / 0.066f, v[2], v[3]);
  }
  Serial.print("ToF:");
  tofPrint("head", headOk, tofHead);
  tofPrint("front", frontOk, tofFront);
  tofPrint("rear", rearOk, tofRear);
  Serial.println();
  Serial.printf("HuskyLens: %s\n", huskyKnock() ? "OK" : "no answer");
  Serial.printf("encoders: L=%ld (A%d B%d, bad %lu)  R=%ld (A%d B%d, bad %lu)\n",
                (long)encL.count, digitalRead(encL.a), digitalRead(encL.b), (unsigned long)encL.bad,
                (long)encR.count, digitalRead(encR.a), digitalRead(encR.b), (unsigned long)encR.bad);
}
