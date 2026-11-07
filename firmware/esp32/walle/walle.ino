// WALL-E ESP32 sensor board firmware.
//
// Reads the sensors and streams them to the Pi over UART2, 115200 8N1:
//   ESP32 D14 (TX) -> Pi GPIO15/RXD (pin 10), ESP32 D23 (RX) <- Pi GPIO14/TXD (pin 8), GND.
// The USB port prints the same frames (plus start-up notes) for debugging.
//
// Every frame is one text line: $<type>,<fields...>*<XOR checksum, 2 hex>\n
// (checksum = XOR of every character between '$' and '*', as in NMEA).
//
// ESP32 -> Pi
//   $S,<ms>,<encL>,<encR>,<cliff_mV>          100 Hz. Encoder counts are cumulative, signed,
//                                              forward = up on both. Cliff = newest ADS A2 reading,
//                                              -1 if none in the last 50 ms.
//   $T,<id>,<mm>,<status>                      each new ToF reading. id h = head (gimbal),
//                                              f = front, r = rear. status = VL53L1X range status
//                                              (0 valid, 2 signal fail, 4 out of bounds, ...),
//                                              254 = read timeout.
//   $A,<a0_mV>,<a1_mV>,<a3_mV>                 4 Hz. ADS A0 battery sensor pin, A1 ACS712 pin,
//                                              A3 spare. Raw pin voltages: the Pi applies dividers.
//   $I,<fw>,<uptime_s>,<flags>,<badL>,<badR>,<rx_bad>,<tof_restarts>
//                                              1 Hz. flags bits: 0 ADS, 1 head ToF, 2 front ToF,
//                                              3 rear ToF, 4 OLED, 5 HuskyLens answers. ToF bits
//                                              mean "produced a reading in the last 1.5 s".
//                                              tof_restarts = times a silent ToF was set up again.
// Pi -> ESP32
//   $D,<page 0-7>,<256 hex chars>              one 128-byte OLED page (byte = 8 vertical
//                                              pixels, LSB on top), drawn as it arrives.
//   $O,<0|1>                                   OLED off / on.
//
// Buses: bus 1 (21/22, 400 kHz) head ToF 0x29, OLED 0x3C, ADS1115 0x48.
//        bus 2 (16/17, 100 kHz) front ToF 0x30 (XSHUT 4), rear ToF 0x31 (XSHUT 13), HuskyLens 0x32.
// Encoders: left 25/26, right 32/33, full quadrature decode in interrupts.
// Flash: firmware/esp32/esp.sh flash walle

#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <VL53L1X.h>
#include <U8g2lib.h>

#define FW_VERSION 3
const int LINK_TX = 14, LINK_RX = 23;
const long LINK_BAUD = 115200;
const int XSHUT_F = 4, XSHUT_R = 13;
const int CLIFF_CH = 2, BATT_CH = 0, ACS_CH = 1, SPARE_CH = 3;

TwoWire bus2 = TwoWire(1);
Adafruit_ADS1115 ads;
VL53L1X tofHead, tofFront, tofRear;
U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
bool adsOk, headOk, frontOk, rearOk, oledOk, huskyOk;

// ---- encoders: full quadrature decode on every edge of A and B
struct Enc { int a, b; volatile int32_t count; volatile uint8_t state; volatile uint32_t bad; };
Enc encL = {25, 26, 0, 0, 0}, encR = {32, 33, 0, 0, 0};   // spin-tested 2026-11-07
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

// ---- ADC: its own task, so the cliff is sampled steadily whatever the main loop does.
// Cliff on every conversion; every 8th conversion goes to battery / current / spare in turn.
volatile int32_t cliffMv = -1, battMv = -1, acsMv = -1, spareMv = -1;
volatile uint32_t cliffAt = 0, battAt = 0, acsAt = 0, spareAt = 0;   // millis() of each reading
// A reading older than this is reported as -1 (none), never as the last good value:
// a stalled ADC must not keep telling the Pi the floor is there.
const uint32_t CLIFF_FRESH_MS = 50, ANALOG_FRESH_MS = 2000;
int32_t fresh(int32_t mv, uint32_t at, uint32_t limit) { return at && millis() - at <= limit ? mv : -1; }
void adcTask(void *) {
  uint32_t n = 0;
  for (;;) {
    int ch = CLIFF_CH;
    if (++n % 8 == 0) { static int k = 0; const int other[3] = {BATT_CH, ACS_CH, SPARE_CH}; ch = other[k]; k = (k + 1) % 3; }
    int16_t raw = ads.readADC_SingleEnded(ch);
    int32_t mv = lroundf(ads.computeVolts(raw) * 1000.0f);
    uint32_t t = millis();
    if (ch == CLIFF_CH) { cliffMv = mv; cliffAt = t; } else if (ch == BATT_CH) { battMv = mv; battAt = t; }
    else if (ch == ACS_CH) { acsMv = mv; acsAt = t; } else { spareMv = mv; spareAt = t; }
    vTaskDelay(1);
  }
}

// ---- framing
char txBuf[160];
void sendFrame(const char *body) {
  uint8_t cs = 0;
  for (const char *p = body; *p; p++) cs ^= (uint8_t)*p;
  int n = snprintf(txBuf, sizeof(txBuf), "$%s*%02X\n", body, cs);
  Serial2.write((const uint8_t *)txBuf, n);
  Serial.write((const uint8_t *)txBuf, n);
}

// ---- ToF
bool present(TwoWire &w, uint8_t a) { w.beginTransmission(a); return w.endTransmission() == 0; }
bool tofStart(VL53L1X &t, TwoWire &w, uint8_t newAddr) {
  t.setBus(&w); t.setTimeout(100);
  if (!t.init()) return false;
  if (newAddr) t.setAddress(newAddr);
  t.setDistanceMode(VL53L1X::Long); t.setMeasurementTimingBudget(33000); t.startContinuous(40);
  return true;
}
// When each ToF last produced a reading. A sensor that browns out (e.g. a supply blip)
// comes back at 0x29 and idle, so a silent one is set up again rather than lost until reboot.
uint32_t headAt = 0, frontAt = 0, rearAt = 0, tofRestarts = 0;
const uint32_t TOF_SILENT_MS = 1500;
void tofPoll(VL53L1X &t, bool ok, char id, uint32_t &at) {
  if (!ok || !t.dataReady()) return;
  at = millis();
  uint16_t mm = t.read(false);
  char b[32];
  snprintf(b, sizeof(b), "T,%c,%u,%u", id, mm, t.timeoutOccurred() ? 254 : (unsigned)t.ranging_data.range_status);
  sendFrame(b);
}

// Front and rear share bus 2 and both boot at 0x29: hold both off, then wake and
// re-address them one at a time (XSHUT released = the module's pull-up turns it on).
void startBumpers() {
  pinMode(XSHUT_F, OUTPUT); digitalWrite(XSHUT_F, LOW);
  pinMode(XSHUT_R, OUTPUT); digitalWrite(XSHUT_R, LOW);
  delay(10);
  pinMode(XSHUT_F, INPUT); delay(10);
  frontOk = present(bus2, 0x29) && tofStart(tofFront, bus2, 0x30);
  pinMode(XSHUT_R, INPUT); delay(10);
  rearOk = present(bus2, 0x29) && tofStart(tofRear, bus2, 0x31);
  frontAt = rearAt = millis();   // give them a full silent period before judging again
}
void startHead() {
  headOk = present(Wire, 0x29) && tofStart(tofHead, Wire, 0);
  headAt = millis();
}

bool huskyKnock() {
  const uint8_t knock[] = {0x55, 0xAA, 0x11, 0x00, 0x2C, 0x3C};
  bus2.beginTransmission(0x32); bus2.write(knock, sizeof(knock));
  if (bus2.endTransmission() != 0) return false;
  delay(5);
  uint8_t b[6] = {0}; int n = 0;
  bus2.requestFrom(0x32, 6);
  while (bus2.available() && n < 6) b[n++] = bus2.read();
  return n == 6 && b[0] == 0x55 && b[1] == 0xAA && b[4] == 0x2E;
}

// ---- commands from the Pi
char rxLine[300]; int rxLen = 0; uint32_t rxBad = 0;
int hexVal(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1; }
void handleLine(char *s) {
  if (s[0] != '$') { rxBad++; return; }
  char *star = strrchr(s, '*');
  if (!star || hexVal(star[1]) < 0 || hexVal(star[2]) < 0) { rxBad++; return; }
  uint8_t cs = 0;
  for (char *p = s + 1; p < star; p++) cs ^= (uint8_t)*p;
  if (cs != (hexVal(star[1]) << 4 | hexVal(star[2]))) { rxBad++; return; }
  *star = 0;
  char *body = s + 1;
  if (body[0] == 'D' && body[1] == ',' && oledOk) {
    int page = atoi(body + 2);
    char *hex = strchr(body + 2, ',');
    if (page < 0 || page > 7 || !hex || strlen(hex + 1) != 256) { rxBad++; return; }
    hex++;
    uint8_t *buf = oled.getBufferPtr() + page * 128;
    for (int i = 0; i < 128; i++) buf[i] = hexVal(hex[2 * i]) << 4 | hexVal(hex[2 * i + 1]);
    oled.updateDisplayArea(0, page, 16, 1);
  } else if (body[0] == 'O' && body[1] == ',' && oledOk) {
    oled.setPowerSave(body[2] == '0');
  }
}
void pollRx() {
  while (Serial2.available()) {
    char c = Serial2.read();
    if (c == '\n') { rxLine[rxLen] = 0; if (rxLen) handleLine(rxLine); rxLen = 0; }
    else if (c != '\r') { if (rxLen < (int)sizeof(rxLine) - 1) rxLine[rxLen++] = c; else rxLen = 0; }
  }
}

void setup() {
  Serial.begin(115200);
  Serial2.setRxBufferSize(1024);
  Serial2.begin(LINK_BAUD, SERIAL_8N1, LINK_RX, LINK_TX);
  pinMode(XSHUT_F, OUTPUT); digitalWrite(XSHUT_F, LOW);   // both bumper ToFs off until addressed
  pinMode(XSHUT_R, OUTPUT); digitalWrite(XSHUT_R, LOW);
  Wire.begin(21, 22, 400000);
  bus2.begin(16, 17, 100000);
  encBegin(encL, isrL);
  encBegin(encR, isrR);
  delay(1500);   // HuskyLens boot

  adsOk = ads.begin(0x48, &Wire);
  if (adsOk) { ads.setGain(GAIN_ONE); ads.setDataRate(RATE_ADS1115_860SPS); }
  startHead();
  startBumpers();
  oledOk = present(Wire, 0x3C);
  if (oledOk) {
    oled.setBusClock(400000);
    oled.begin();
    oled.setFlipMode(1);                       // panel is mounted upside down: the Pi sends it upright
    oled.clearBuffer();
    oled.setFont(u8g2_font_6x12_tr);
    oled.drawStr(0, 12, "WALL-E sensor board");
    oled.drawStr(0, 30, "waiting for the Pi");
    oled.sendBuffer();
  }
  huskyOk = huskyKnock();
  if (adsOk) xTaskCreatePinnedToCore(adcTask, "adc", 4096, nullptr, 2, nullptr, 0);
  enableLoopWDT();   // the main loop stalls for 5 s -> the board restarts
  Serial.printf("# WALL-E sensor board fw %d: ADS %d head %d front %d rear %d OLED %d Husky %d\n",
                FW_VERSION, adsOk, headOk, frontOk, rearOk, oledOk, huskyOk);
}

void loop() {
  static uint32_t lastS = 0, lastA = 0, lastI = 0;
  uint32_t now = millis();
  char b[96];
  pollRx();
  if (now - lastS >= 10) {
    lastS = now;
    snprintf(b, sizeof(b), "S,%lu,%ld,%ld,%ld", (unsigned long)now, (long)encL.count, (long)encR.count,
             (long)fresh(cliffMv, cliffAt, CLIFF_FRESH_MS));
    sendFrame(b);
  }
  tofPoll(tofHead, headOk, 'h', headAt);
  tofPoll(tofFront, frontOk, 'f', frontAt);
  tofPoll(tofRear, rearOk, 'r', rearAt);
  if (now - lastA >= 250) {
    lastA = now;
    snprintf(b, sizeof(b), "A,%ld,%ld,%ld", (long)fresh(battMv, battAt, ANALOG_FRESH_MS),
             (long)fresh(acsMv, acsAt, ANALOG_FRESH_MS), (long)fresh(spareMv, spareAt, ANALOG_FRESH_MS));
    sendFrame(b);
  }
  if (now - lastI >= 1000) {
    lastI = now;
    huskyOk = huskyKnock();
    // flags = devices producing readings NOW, not just found at boot
    bool headLive = headOk && now - headAt < TOF_SILENT_MS;
    bool frontLive = frontOk && now - frontAt < TOF_SILENT_MS;
    bool rearLive = rearOk && now - rearAt < TOF_SILENT_MS;
    int flags = adsOk | headLive << 1 | frontLive << 2 | rearLive << 3 | oledOk << 4 | huskyOk << 5;
    snprintf(b, sizeof(b), "I,%d,%lu,%d,%lu,%lu,%lu,%lu", FW_VERSION, (unsigned long)(now / 1000), flags,
             (unsigned long)encL.bad, (unsigned long)encR.bad, (unsigned long)rxBad, (unsigned long)tofRestarts);
    sendFrame(b);
  }
  // A silent ToF (or one that failed at boot) is set up again: every 3 s for the first
  // three tries, then every 30 s, so an unplugged sensor does not keep interrupting the
  // other bumper ToF (restarting one restarts both).
  static uint32_t lastRetry = 0, failedTries = 0;
  now = millis();
  bool bumpers = now - frontAt > TOF_SILENT_MS || now - rearAt > TOF_SILENT_MS;
  bool head = now - headAt > TOF_SILENT_MS;
  if (!bumpers && !head) failedTries = 0;
  if (now - lastRetry >= (failedTries < 3 ? 3000u : 30000u)) {
    if (bumpers || head) {
      lastRetry = now;
      failedTries++;
      tofRestarts++;
      if (bumpers) startBumpers();
      if (head) startHead();
      Serial.printf("# ToF restart %lu: head %d front %d rear %d\n", (unsigned long)tofRestarts, headOk, frontOk, rearOk);
    }
  }
  delay(1);
}
