// WALL-E hardware live watch: every device on the ESP32, for hunting loose
// wires by wiggling them. I2C devices (live/dead + drop counts), both wheel
// encoders, ADS1115 inputs, INA219 readings, the LD2450 radar, and the
// HuskyLens power switch.
// Probes every expected device about 50 times a second and prints one status
// line every 100 ms on USB serial (115200). A device that blinks off for even
// one probe is counted as a drop, so flickers too short to see are caught.
// View it with:  firmware/esp32/esp.sh watch
// Flash:         firmware/esp32/esp.sh flash i2cwatch
// Not the robot firmware: flash walle again afterwards.
//
// Line format:  W,<ms>,<live bits>,<drops 0>,<drops 1>,...,<bus1 SDA>,<bus1 SCL>,<bus2 SDA>,<bus2 SCL>,<husky power>
// Devices in order (keep in step with i2cwatch.py):
//   0 head ToF 0x29 (bus1)   1 OLED 0x3C (bus1)   2 INA219 charger 0x40 (bus2)
//   3 ADS1115 0x48 (bus1)    4 PCA9548A 0x70 (bus2)
//   5 HuskyLens 0x32 (bus2, mux channel 0; power on GPIO18)
// Last field: HuskyLens power (1 on, 0 off). Send '1' / '0' on serial to switch it.
//
// Also, every 100 ms:  E,<encL>,<encR>,<abL>,<abR>,<badL>,<badR>
//   encoder counts (forward = up on both), A/B pin levels, impossible jumps
// and every 500 ms:    A,<a0>,<a1>,<a2>,<a3>,<inaBusV>,<inaA>,<radarFps>,<targets>,<nearestMm>,<batV>,<batA>
//   ADS1115 volts (A0 jack x30.6, A1 rear cliff, A2 front cliff, A3 USB-C x11;
//   "nan" when the ADS is missing), charger INA219 bus V and current (R100 shunt),
//   battery INA219 bus V and current (R005 shunt; + = robot drawing, - = charging),
//   radar frames per second, targets seen, nearest target distance.
// and every 100 ms:    U,<pingsSent>,<pongsBack>,<rxBytes>,<lastPongAgeMs>
//   Pi link (UART2: TX GPIO14 -> Pi pin 10, RX GPIO23 <- Pi pin 8, 115200):
//   "PING,<n>" goes to the Pi every 200 ms; i2cwatch.py answers "PONG,<n>"
//   on /dev/ttyS0. Pongs coming back prove Pi -> ESP32; the viewer counting
//   the pings proves ESP32 -> Pi. lastPongAgeMs = -1 before the first one.
//   6 front ToF 0x30 (bus2)   7 rear ToF 0x31 (bus2)   8 LTC2944 0x64 (bus2)
//   Both bumper ToFs wake at 0x29; like the robot firmware, the sketch holds both off
//   (XSHUT front GPIO4, rear GPIO13) and gives them 0x30 / 0x31 one at a time, at start
//   and again whenever one goes missing (unplugged and plugged back in).
//   9 INA219 battery 0x40 (bus1, R005 shunt: temporary gauge in place of the LTC2944)

#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <VL53L1X.h>

TwoWire bus2 = TwoWire(1);
const int HUSKY_PWR = 18;
const int N = 10;
bool live[N];
uint32_t drops[N];
bool huskyOn = true;


// ---- encoders: full quadrature decode on every edge of A and B (as diag)
struct Enc { int a, b; volatile int32_t count; volatile uint8_t state; volatile uint32_t bad; };
Enc encL = {26, 25, 0, 0, 0}, encR = {32, 33, 0, 0, 0};   // spin-tested; both count up going forward
const int8_t QDEC[16] = {0, +1, -1, 2, -1, 0, 2, +1, +1, 2, 0, -1, 2, -1, +1, 0};
void IRAM_ATTR encStep(Enc &e) {
  uint8_t st = (digitalRead(e.a) << 1) | digitalRead(e.b);
  int8_t d = QDEC[(e.state << 2) | st];
  if (d == 2) e.bad++; else e.count += d;
  e.state = st;
}
void IRAM_ATTR isrL() { encStep(encL); }
void IRAM_ATTR isrR() { encStep(encR); }
void encBegin(Enc &e, void (*isr)()) {
  pinMode(e.a, INPUT_PULLUP); pinMode(e.b, INPUT_PULLUP);
  e.state = (digitalRead(e.a) << 1) | digitalRead(e.b);
  attachInterrupt(e.a, isr, CHANGE); attachInterrupt(e.b, isr, CHANGE);
}

// ---- ADS1115 + INA219
Adafruit_ADS1115 ads;
bool adsOk = false;
bool analogOn = true;            // 'a' on serial switches the ADS/INA reads off and on
float adsV[4] = {NAN, NAN, NAN, NAN};
int adsCh = 0;
int16_t inaReg(TwoWire &w, uint8_t reg, bool &ok) {
  w.beginTransmission(0x40); w.write(reg);
  if (w.endTransmission() != 0 || w.requestFrom(0x40, 2) != 2) { ok = false; return 0; }
  ok = true; return (int16_t)((w.read() << 8) | w.read());
}
// shunt register: 10 uV per step at any PGA setting; bus register: 4 mV per step
// sign: +1 when VIN+ is on the source side. The battery INA219's sense wires are
// the other way round (2026-11-29), so its current is flipped: + = robot drawing.
const float BAT_SIGN = -1.0f;
void inaRead(TwoWire &w, float ohms, float &volts, float &amps) {
  bool ok1 = false, ok2 = false;
  int16_t shunt = inaReg(w, 0x01, ok1), bus = inaReg(w, 0x02, ok2);
  volts = (ok1 && ok2) ? (((uint16_t)bus >> 3) * 4) / 1000.0f : NAN;   // unsigned: 0..32 V
  amps = (ok1 && ok2) ? shunt * 10e-6f / ohms : NAN;
}

// ---- Pi link test (UART2)
const int LINK_TX = 14, LINK_RX = 23;
uint32_t pingsSent = 0, pongsBack = 0, linkRxBytes = 0, lastPongMs = 0, lastPingMs = 0;
char linkLine[32]; int linkLen = 0;
void pollLink() {
  if (millis() - lastPingMs >= 200) {
    lastPingMs = millis();
    Serial2.printf("PING,%lu\n", (unsigned long)++pingsSent);
  }
  while (Serial2.available()) {
    char c = Serial2.read(); linkRxBytes++;
    if (c == '\n') {
      linkLine[linkLen] = 0;
      if (strncmp(linkLine, "PONG,", 5) == 0) { pongsBack++; lastPongMs = millis(); }
      linkLen = 0;
    } else if (linkLen < (int)sizeof(linkLine) - 1) linkLine[linkLen++] = c;
    else linkLen = 0;
  }
}

// ---- HLK-LD2450 radar on UART1 (RX GPIO34, TX GPIO19, 256000 baud)
HardwareSerial radar(1);
uint8_t rbuf[30]; int rlen = 0;
uint32_t frames = 0, framesAtLast = 0;
int targets = 0; int nearestMm = 0;
int16_t ldVal(uint16_t raw) { return (raw & 0x8000) ? (int16_t)(raw & 0x7FFF) : -(int16_t)raw; }
void pollRadar() {
  while (radar.available()) {
    uint8_t b = radar.read();
    if (rlen < 4) {
      static const uint8_t head[4] = {0xAA, 0xFF, 0x03, 0x00};
      if (b == head[rlen]) rbuf[rlen++] = b; else rlen = (b == 0xAA) ? 1 : 0;
      continue;
    }
    rbuf[rlen++] = b;
    if (rlen == 30) {
      if (rbuf[28] == 0x55 && rbuf[29] == 0xCC) {
        frames++; targets = 0; nearestMm = 0;
        for (int i = 0; i < 3; i++) {
          const uint8_t *p = rbuf + 4 + i * 8;
          int16_t x = ldVal(p[0] | (p[1] << 8)), y = ldVal(p[2] | (p[3] << 8));
          if (x || y) {
            targets++;
            int d = (int)sqrtf((float)x * x + (float)y * y);
            if (!nearestMm || d < nearestMm) nearestMm = d;
          }
        }
      }
      rlen = 0;
    }
  }
}

bool probe(TwoWire &w, uint8_t a) { w.beginTransmission(a); return w.endTransmission() == 0; }

bool muxSelect(uint8_t mask) {
  bus2.beginTransmission(0x70); bus2.write(mask); return bus2.endTransmission() == 0;
}

// ---- bumper ToF addressing (XSHUT released = the module's own pull-up turns it on)
const int XSHUT_F = 4, XSHUT_R = 13;
VL53L1X tofAddr;
uint32_t readdressAt = 0, readdresses = 0;
bool setTofAddress(uint8_t to) {
  delay(10);                                    // VL53L1X boot time after XSHUT goes high
  bus2.beginTransmission(0x29);
  if (bus2.endTransmission() != 0) return false;
  tofAddr = VL53L1X();                          // fresh driver: talks to 0x29 (a reused one would
  tofAddr.setBus(&bus2); tofAddr.setAddress(to); //  still point at the sensor addressed before)
  return true;
}
void addressBumperTofs() {
  pinMode(XSHUT_F, OUTPUT); digitalWrite(XSHUT_F, LOW);
  pinMode(XSHUT_R, OUTPUT); digitalWrite(XSHUT_R, LOW);
  delay(10);
  pinMode(XSHUT_F, INPUT); setTofAddress(0x30);
  pinMode(XSHUT_R, INPUT); setTofAddress(0x31);
  readdressAt = millis(); readdresses++;
}

void setup() {
  Serial.begin(115200);
  pinMode(HUSKY_PWR, OUTPUT); digitalWrite(HUSKY_PWR, HIGH);
  Wire.begin(21, 22, 100000);  Wire.setTimeOut(20);
  bus2.begin(16, 27, 100000);  bus2.setTimeOut(20);
  addressBumperTofs();
  for (int i = 0; i < N; i++) { live[i] = false; drops[i] = 0; }
  encBegin(encL, isrL); encBegin(encR, isrR);
  adsOk = ads.begin(0x48, &Wire);
  if (adsOk) { ads.setGain(GAIN_ONE); ads.setDataRate(RATE_ADS1115_860SPS); }   // +-4.096 V, ~1.2 ms a reading
  Serial2.setRxBufferSize(1024);
  Serial2.begin(115200, SERIAL_8N1, LINK_RX, LINK_TX);
  radar.setRxBufferSize(2048);
  radar.begin(256000, SERIAL_8N1, 34, 19);
}

void check() {
  bool now[N];
  now[0] = probe(Wire, 0x29);
  now[1] = probe(Wire, 0x3C);
  now[2] = probe(bus2, 0x40);
  now[3] = probe(Wire, 0x48);
  now[4] = muxSelect(0x01);
  now[5] = now[4] && probe(bus2, 0x32);
  if (now[4]) muxSelect(0x00);
  // The test sketches don't re-address the bumper ToFs: after a power cycle
  // the front one is back at its factory 0x29.
  now[6] = probe(bus2, 0x30);
  now[7] = probe(bus2, 0x31);
  now[8] = probe(bus2, 0x64);
  now[9] = probe(Wire, 0x40);
  bool justReaddressed = millis() - readdressAt < 300;
  for (int i = 0; i < N; i++) {
    if (live[i] && !now[i] && !(i == 5 && !huskyOn) && !((i == 6 || i == 7) && justReaddressed)) drops[i]++;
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
    if (c == 'a') analogOn = !analogOn;
  }
  check();
  // a bumper ToF missing (e.g. just plugged in, back at 0x29): address both again, every 3 s at most
  if ((!live[6] || !live[7]) && millis() - readdressAt > 3000) addressBumperTofs();
  pollRadar();
  pollLink();
  // one ADS channel per loop, so a missing ADS can't stall the probes
  if (analogOn && adsOk && live[3]) { adsV[adsCh] = ads.computeVolts(ads.readADC_SingleEnded(adsCh)); }
  else adsV[adsCh] = NAN;
  adsCh = (adsCh + 1) % 4;
  static uint32_t lastA = 0;
  if (millis() - lastA >= 500) {
    float dt = (millis() - lastA) / 1000.0f;
    lastA = millis();
    float busV = NAN, amps = NAN, batV = NAN, batA = NAN;
    if (analogOn && live[2]) { inaRead(bus2, 0.005f, busV, amps); amps = -amps; }   // charger, R005 (2026-12-03), wires reversed
    if (analogOn && live[9]) { inaRead(Wire, 0.005f, batV, batA); batA *= BAT_SIGN; }   // battery, R005
    float fps = (frames - framesAtLast) / dt; framesAtLast = frames;
    Serial.printf("A,%.3f,%.3f,%.3f,%.3f,%.2f,%.3f,%.1f,%d,%d,%.2f,%.3f\n", adsV[0], adsV[1], adsV[2], adsV[3],
                  busV, amps, fps, fps > 0 ? targets : 0, fps > 0 ? nearestMm : 0, batV, batA);
  }
  if (millis() - lastPrint >= 100) {
    noInterrupts();
    long cl = encL.count, cr = encR.count; unsigned long bl = encL.bad, br = encR.bad;
    interrupts();
    Serial.printf("U,%lu,%lu,%lu,%ld\n", (unsigned long)pingsSent, (unsigned long)pongsBack,
                  (unsigned long)linkRxBytes, pongsBack ? (long)(millis() - lastPongMs) : -1L);
    Serial.printf("E,%ld,%ld,%d%d,%d%d,%lu,%lu\n", cl, cr, digitalRead(encL.a), digitalRead(encL.b),
                  digitalRead(encR.a), digitalRead(encR.b), bl, br);
    lastPrint = millis();
    uint16_t bits = 0;
    for (int i = 0; i < N; i++) if (live[i]) bits |= 1 << i;
    Serial.printf("W,%lu,%u", millis(), bits);
    for (int i = 0; i < N; i++) Serial.printf(",%lu", drops[i]);
    // Idle line levels: both should read 1 (pulled up). A 0 means held low.
    Serial.printf(",%d,%d,%d,%d,%d\n", digitalRead(21), digitalRead(22), digitalRead(16), digitalRead(27), huskyOn);
  }
  delay(15);
}
