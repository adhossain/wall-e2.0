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
//   $P,<shunt_uV>,<bus_mV>                     10 Hz. INA219 (bus 1, 0x40) in the charger line:
//                                              shunt voltage across its stock 0.1 ohm (signed,
//                                              10 uV steps; 100 uV = 1 mA) and the voltage at
//                                              VIN- (= the pack). Not sent if no INA219.
//   $I,<fw>,<uptime_s>,<flags>,<badL>,<badR>,<rx_bad>,<tof_restarts>,<quiet>
//                                              1 Hz. flags bits: 0 ADS, 1 head ToF, 2 front ToF,
//                                              3 rear ToF, 4 OLED, 5 HuskyLens answers, 6 INA219. ToF bits
//                                              mean "produced a reading in the last 1.5 s".
//                                              tof_restarts = times a silent ToF was set up again.
//                                              quiet = 1 while in quiet mode (fw 7).
//   $H,<algo>,<frame>,<learned>,<n>[,<k>,<id>,<x>,<y>,<w>,<h>]*n
//                                              ~10 Hz while the HuskyLens answers (fw 6). algo =
//                                              the mode the Pi last set (-1 none since boot; the
//                                              HuskyLens can't be asked), frame = its frame counter,
//                                              learned = IDs it has learned, n <= 8 objects. k b =
//                                              block: x,y centre + w,h size; k a = arrow (line
//                                              mode): x,y origin -> w,h target. 320x240 pixels.
//                                              id 0 = seen but not learned.
// Pi -> ESP32
//   $D,<page 0-7>,<256 hex chars>              one 128-byte OLED page (byte = 8 vertical
//                                              pixels, LSB on top), drawn as it arrives.
//   $O,<0|1>                                   OLED off / on.
//   $K,<algo>                                  HuskyLens mode: 0 face recognition, 1 object
//                                              tracking, 2 object recognition, 3 line tracking,
//                                              4 colour recognition, 5 tag recognition,
//                                              6 object classification.
//   $L,<id>                                    HuskyLens: learn what is in front of it as <id>.
//   $F                                         HuskyLens: forget everything in this mode.
//   $N,<id>,<name>                             HuskyLens: the name shown on its screen (<= 20).
//   $Z,<0|1>                                   quiet mode (fw 7), while the robot sleeps: the
//                                              sensors keep running, but S goes to 4 Hz, each
//                                              ToF to 2 Hz, P 2 Hz, A and H 1 Hz. It lapses by
//                                              itself 15 s after the last $Z,1, so a Pi that
//                                              stops asking always gets full rate back.
//
// Buses: bus 1 (21/22, 400 kHz) head ToF 0x29, OLED 0x3C, ADS1115 0x48, INA219 0x40.
//        bus 2 (16/17, 100 kHz) front ToF 0x30 (XSHUT 4), rear ToF 0x31 (XSHUT 13), HuskyLens 0x32.
// Encoders: left 25/26, right 32/33, full quadrature decode in interrupts.
// Flash: firmware/esp32/esp.sh flash walle

#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <VL53L1X.h>
#include <U8g2lib.h>

#define FW_VERSION 7
const int LINK_TX = 14, LINK_RX = 23;
const long LINK_BAUD = 115200;
const int XSHUT_F = 4, XSHUT_R = 13;
const int CLIFF_CH = 2, BATT_CH = 0, ACS_CH = 1, SPARE_CH = 3;

TwoWire bus2 = TwoWire(1);
uint32_t rxBad = 0;             // bad frames from the Pi
uint32_t quietUntil = 0;        // millis() when quiet mode lapses; 0 = full rate
const uint32_t QUIET_HOLD_MS = 15000;
Adafruit_ADS1115 ads;
VL53L1X tofHead, tofFront, tofRear;
U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
bool adsOk, headOk, frontOk, rearOk, oledOk, huskyOk, inaOk;
// Up here, before any function: Arduino puts its generated prototypes above the first one.
struct HlFrame { uint8_t cmd, len; uint8_t d[32]; };   // one HuskyLens frame


// ---- encoders: full quadrature decode on every edge of A and B
struct Enc { int a, b; volatile int32_t count; volatile uint8_t state; volatile uint32_t bad; };
Enc encL = {25, 26, 0, 0, 0}, encR = {32, 33, 0, 0, 0};   // spin-tested 2026-11-07
const int8_t QDEC[16] = {0, +1, -1, 2, -1, 0, 2, +1, +1, 2, 0, -1, 2, -1, +1, 0};
// (down here, after the structs, because Arduino puts its prototypes above the first function)
bool quiet() { return quietUntil && (int32_t)(quietUntil - millis()) > 0; }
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
char txBuf[320];
void sendFrame(const char *body) {
  uint8_t cs = 0;
  for (const char *p = body; *p; p++) cs ^= (uint8_t)*p;
  int n = snprintf(txBuf, sizeof(txBuf), "$%s*%02X\n", body, cs);
  Serial2.write((const uint8_t *)txBuf, n);
  Serial.write((const uint8_t *)txBuf, n);
}

// ---- INA219: read its registers directly. Power-on config 0x399F suits the stock 0.1 ohm
// shunt: 32 V bus range, +-320 mV shunt range (+-3.2 A), 12-bit, continuous. No calibration
// register needed: the Pi turns shunt volts into amps.
const uint8_t INA_ADDR = 0x40;
bool inaRead(uint8_t reg, int16_t &value) {
  Wire.beginTransmission(INA_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(INA_ADDR, (uint8_t)2) != 2) return false;
  value = (int16_t)(Wire.read() << 8 | Wire.read());
  return true;
}
bool inaBegin() {
  Wire.beginTransmission(INA_ADDR); Wire.write(0x00); Wire.write(0x39); Wire.write(0x9F);
  return Wire.endTransmission() == 0;
}

// ---- ToF
bool present(TwoWire &w, uint8_t a) { w.beginTransmission(a); return w.endTransmission() == 0; }
bool tofStart(VL53L1X &t, TwoWire &w, uint8_t newAddr) {
  // A fresh driver object: after setAddress() the old one keeps talking to 0x30/0x31, but a
  // sensor that was reset (XSHUT, brown-out) is back at 0x29, so a restart could never work.
  t = VL53L1X();
  t.setBus(&w); t.setTimeout(100);
  if (!t.init()) return false;
  if (newAddr) t.setAddress(newAddr);
  t.setDistanceMode(VL53L1X::Long); t.setMeasurementTimingBudget(33000); t.startContinuous(40);
  return true;
}
// When each ToF last produced a reading. A sensor that browns out (e.g. a supply blip)
// comes back at 0x29 and idle, so a silent one is set up again rather than lost until reboot.
uint32_t headAt = 0, frontAt = 0, rearAt = 0, tofRestarts = 0;
uint32_t headSent = 0, frontSent = 0, rearSent = 0;
const uint32_t TOF_SILENT_MS = 1500;
void tofPoll(VL53L1X &t, bool ok, char id, uint32_t &at, uint32_t &sentAt) {
  if (!ok || !t.dataReady()) return;
  at = millis();
  uint16_t mm = t.read(false);
  if (quiet() && at - sentAt < 500) return;     // read, but don't send
  sentAt = at;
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

// ---- HuskyLens (bus 2, 0x32), DFRobot's binary protocol. Frame: 55 AA 11 <len> <cmd> <data>
// <sum>, sum = low byte of the sum of every byte before it; values are little-endian int16.
// Over I2C it is read as a byte stream, 16 bytes per read, as DFRobot's own library does.
const uint8_t HL_ADDR = 0x32, HL_REQ = 0x20, HL_INFO = 0x29, HL_BLOCK = 0x2A, HL_ARROW = 0x2B,
              HL_KNOCK = 0x2C, HL_ALGO = 0x2D, HL_OK = 0x2E, HL_NAME = 0x2F, HL_LEARN = 0x36,
              HL_FORGET = 0x37;
const int HL_MAX = 8;           // objects per $H frame
int hlAlgo = -1;                // the mode the Pi last asked for
uint8_t hlBuf[16]; int hlN = 0, hlPos = 0;
int16_t le16(const uint8_t *p) { return (int16_t)(p[0] | p[1] << 8); }

bool hlSend(uint8_t cmd, const uint8_t *data = nullptr, uint8_t len = 0) {
  uint8_t f[40] = {0x55, 0xAA, 0x11, len, cmd};
  if (len > sizeof(f) - 6) return false;
  if (len) memcpy(f + 5, data, len);
  uint8_t sum = 0;
  for (int i = 0; i < 5 + len; i++) sum += f[i];
  f[5 + len] = sum;
  hlN = hlPos = 0;              // whatever was left over belongs to an older reply
  bus2.beginTransmission(HL_ADDR); bus2.write(f, 6 + len);
  return bus2.endTransmission() == 0;
}
bool hlByte(uint8_t &b, uint32_t deadline) {
  while (hlPos >= hlN) {
    if ((int32_t)(millis() - deadline) > 0) return false;
    hlN = bus2.requestFrom(HL_ADDR, (uint8_t)16); hlPos = 0;
    if (hlN <= 0) { hlN = 0; delay(1); continue; }
    for (int i = 0; i < hlN; i++) hlBuf[i] = bus2.read();
  }
  b = hlBuf[hlPos++];
  return true;
}
// The next complete, checksummed frame, or false at the deadline.
bool hlRead(HlFrame &f, uint32_t deadline) {
  uint8_t b, len, cmd, cs;
  for (;;) {
    if (!hlByte(b, deadline)) return false;
    if (b != 0x55) continue;
    if (!hlByte(b, deadline)) return false;
    if (b != 0xAA) continue;
    if (!hlByte(b, deadline)) return false;
    if (b != 0x11) continue;
    if (!hlByte(len, deadline) || !hlByte(cmd, deadline)) return false;
    if (len > sizeof(f.d)) continue;
    uint8_t sum = 0x55 + 0xAA + 0x11 + len + cmd;
    for (int i = 0; i < len; i++) { if (!hlByte(f.d[i], deadline)) return false; sum += f.d[i]; }
    if (!hlByte(cs, deadline)) return false;
    if (cs != sum) continue;
    f.cmd = cmd; f.len = len;
    return true;
  }
}
bool huskyKnock() {
  if (!hlSend(HL_KNOCK)) return false;
  delay(5);
  HlFrame f;
  uint32_t deadline = millis() + 30;
  while (hlRead(f, deadline)) if (f.cmd == HL_OK) return true;
  return false;
}
// One request -> "$H,..." in out. False if the HuskyLens did not answer properly.
bool huskyPoll(char *out, size_t cap) {
  if (!hlSend(HL_REQ)) return false;
  uint32_t deadline = millis() + 40;
  HlFrame f;
  do {                          // skip an OK left over from a mode / learn command
    if (!hlRead(f, deadline)) return false;
  } while (f.cmd != HL_INFO);
  if (f.len < 6) return false;
  int n = le16(f.d), learned = le16(f.d + 2), frame = (uint16_t)le16(f.d + 4);
  if (n < 0 || n > 40) return false;
  int len = snprintf(out, cap, "H,%d,%d,%d,%d", hlAlgo, frame, learned, n < HL_MAX ? n : HL_MAX);
  for (int i = 0; i < n; i++) {
    if (!hlRead(f, deadline)) return false;
    if ((f.cmd != HL_BLOCK && f.cmd != HL_ARROW) || f.len < 10) return false;
    if (i >= HL_MAX) continue;
    len += snprintf(out + len, cap - len, ",%c,%d,%d,%d,%d,%d", f.cmd == HL_BLOCK ? 'b' : 'a',
                    le16(f.d + 8), le16(f.d), le16(f.d + 2), le16(f.d + 4), le16(f.d + 6));
  }
  return true;
}
void huskyCommand(char *body) {
  uint8_t d[24];
  if (body[0] == 'K' && body[1] == ',') {
    int algo = atoi(body + 2);
    if (algo < 0 || algo > 6) { rxBad++; return; }
    d[0] = algo; d[1] = 0;
    if (hlSend(HL_ALGO, d, 2)) hlAlgo = algo;
  } else if (body[0] == 'L' && body[1] == ',') {
    int id = atoi(body + 2);
    if (id < 1 || id > 255) { rxBad++; return; }
    d[0] = id; d[1] = 0;
    hlSend(HL_LEARN, d, 2);
  } else if (body[0] == 'F' && body[1] == 0) {
    hlSend(HL_FORGET);
  } else if (body[0] == 'N' && body[1] == ',') {
    int id = atoi(body + 2);
    char *name = strchr(body + 2, ',');
    if (id < 1 || id > 255 || !name) { rxBad++; return; }
    name++;
    int n = strlen(name);
    if (n > 20) n = 20;
    d[0] = id; d[1] = n + 1;
    memcpy(d + 2, name, n); d[2 + n] = 0;
    hlSend(HL_NAME, d, n + 3);
  }
}

// ---- commands from the Pi
char rxLine[300]; int rxLen = 0;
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
  } else if (body[0] == 'Z' && body[1] == ',') {
    quietUntil = body[2] == '1' ? (millis() + QUIET_HOLD_MS) | 1 : 0;
  } else if (strchr("KLFN", body[0]) && (body[1] == ',' || body[1] == 0)) {
    huskyCommand(body);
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
  inaOk = inaBegin();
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
  Serial.printf("# WALL-E sensor board fw %d: ADS %d head %d front %d rear %d OLED %d Husky %d INA219 %d\n",
                FW_VERSION, adsOk, headOk, frontOk, rearOk, oledOk, huskyOk, inaOk);
}

void loop() {
  static uint32_t lastS = 0, lastA = 0, lastI = 0;
  uint32_t now = millis();
  char b[96];
  pollRx();
  bool q = quiet();
  if (now - lastS >= (q ? 250u : 10u)) {
    lastS = now;
    snprintf(b, sizeof(b), "S,%lu,%ld,%ld,%ld", (unsigned long)now, (long)encL.count, (long)encR.count,
             (long)fresh(cliffMv, cliffAt, CLIFF_FRESH_MS));
    sendFrame(b);
  }
  tofPoll(tofHead, headOk, 'h', headAt, headSent);
  tofPoll(tofFront, frontOk, 'f', frontAt, frontSent);
  tofPoll(tofRear, rearOk, 'r', rearAt, rearSent);
  static uint32_t lastP = 0;
  if (inaOk && now - lastP >= (q ? 500u : 100u)) {
    lastP = now;
    int16_t shunt, bus;
    if (inaRead(0x01, shunt) && inaRead(0x02, bus)) {
      snprintf(b, sizeof(b), "P,%ld,%ld", (long)shunt * 10, (long)((bus >> 3) * 4));
      sendFrame(b);
    }
  }
  if (now - lastA >= (q ? 1000u : 250u)) {
    lastA = now;
    snprintf(b, sizeof(b), "A,%ld,%ld,%ld", (long)fresh(battMv, battAt, ANALOG_FRESH_MS),
             (long)fresh(acsMv, acsAt, ANALOG_FRESH_MS), (long)fresh(spareMv, spareAt, ANALOG_FRESH_MS));
    sendFrame(b);
  }
  // HuskyLens: results ~10 Hz while it answers; when it stops, knock once a second.
  static uint32_t lastH = 0;
  if (now - lastH >= (huskyOk && !q ? 100u : 1000u)) {
    lastH = now;
    static char hb[260];
    if (huskyOk) {
      huskyOk = huskyPoll(hb, sizeof(hb));
      if (huskyOk) sendFrame(hb);
    } else {
      huskyOk = huskyKnock();
    }
  }
  if (now - lastI >= 1000) {
    lastI = now;
    // flags = devices producing readings NOW, not just found at boot
    bool headLive = headOk && now - headAt < TOF_SILENT_MS;
    bool frontLive = frontOk && now - frontAt < TOF_SILENT_MS;
    bool rearLive = rearOk && now - rearAt < TOF_SILENT_MS;
    if (!inaOk) inaOk = inaBegin();       // plugged in later
    int flags = adsOk | headLive << 1 | frontLive << 2 | rearLive << 3 | oledOk << 4 | huskyOk << 5 | inaOk << 6;
    snprintf(b, sizeof(b), "I,%d,%lu,%d,%lu,%lu,%lu,%lu,%d", FW_VERSION, (unsigned long)(now / 1000), flags,
             (unsigned long)encL.bad, (unsigned long)encR.bad, (unsigned long)rxBad, (unsigned long)tofRestarts,
             q ? 1 : 0);
    sendFrame(b);
  }
  // A silent ToF (or one that failed at boot) is set up again: every 3 s for the first
  // three tries, then every 30 s, so an unplugged sensor does not keep interrupting the
  // other bumper ToF (restarting one restarts both).
  static uint32_t lastRetry = 0, failedTries = 0;
  now = millis();
  bool bumpers = now - frontAt > TOF_SILENT_MS || now - rearAt > TOF_SILENT_MS;
  bool head = now - headAt > TOF_SILENT_MS;
  // count only genuine recoveries (right after a restart the timestamps are fresh too)
  if (!bumpers && !head && frontOk && rearOk && headOk) failedTries = 0;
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
