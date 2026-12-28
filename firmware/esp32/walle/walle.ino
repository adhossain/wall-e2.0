// WALL-E ESP32 sensor board firmware (fw 8, November 2026 hardware).
//
// Reads the sensors and streams them to the Pi over UART2, 115200 8N1:
//   ESP32 D14 (TX) -> Pi GPIO15/RXD (pin 10), ESP32 D23 (RX) <- Pi GPIO14/TXD (pin 8), GND.
// The USB port prints the same frames (plus start-up notes) for debugging.
//
// Every frame is one text line: $<type>,<fields...>*<XOR checksum, 2 hex>\n
// (checksum = XOR of every character between '$' and '*', as in NMEA).
// Values are RAW (pin millivolts, shunt microvolts, register counts): the Pi applies
// dividers, shunt ohms and signs from walle.yaml, and shows them in its device check.
//
// ESP32 -> Pi
//   $S,<ms>,<encL>,<encR>,<cliffF_mV>,<cliffR_mV>
//                                              100 Hz. Encoder counts are cumulative, signed,
//                                              forward = up on both. Cliffs = newest ADS A2 (front)
//                                              and A1 (rear) readings, -1 if none in the last 50 ms.
//   $T,<id>,<mm>,<status>                      each new ToF reading. id h = head (gimbal),
//                                              f = front, r = rear. status = VL53L1X range status
//                                              (0 valid, 2 signal fail, 4 out of bounds, ...),
//                                              254 = read timeout.
//   $A,<a0_mV>,<a1_mV>,<a2_mV>,<a3_mV>         4 Hz. All four ADS1115 pins: A0 DC jack divider
//                                              (green BMS C+), A1 rear cliff, A2 front cliff,
//                                              A3 USB-C input divider. -1 = no fresh reading.
//   $P,<shunt_uV>,<bus_mV>                     10 Hz. Charger INA219 (bus 2, 0x40, R100) in the
//                                              USB-C charger line. Not sent if it is missing.
//   $B,<shunt_uV>,<bus_mV>,<int_uVs>           10 Hz. Battery INA219 (bus 1, 0x40, R005) in the
//                                              main battery wire: shunt voltage as wired (the Pi
//                                              applies the sign), bus voltage, and the shunt
//                                              voltage summed over time since boot (uV x s,
//                                              sampled every 20 ms) for coulomb counting -- the
//                                              INA219 has no counter of its own.
//   $C,<charge>,<volt>,<curr>,<temp>,<status>   10 Hz (2 Hz quiet). LTC2944 battery gauge (fw 11,
//                                              bus 1 or 2, 0x64), raw 16-bit registers: the Pi
//                                              applies the shunt (R005), prescaler 256 and sign.
//                                              charge = accumulated-charge register (wraps; the
//                                              chip keeps counting while the ESP32 restarts, as
//                                              long as the battery powers it), volt = 70.8 V full
//                                              scale, curr = 32767 at zero, temp = 510 K full scale.
//   $R,<x1>,<y1>,<v1>,<x2>,<y2>,<v2>,<x3>,<y3>,<v3>
//                                              ~10 Hz. HLK-LD2450 radar: up to 3 targets, x/y in
//                                              mm (x + = right, y = ahead), v in cm/s; 0,0,0 = no
//                                              target in that slot.
//   $I,<fw>,<uptime_s>,<flags>,<badL>,<badR>,<rx_bad>,<tof_restarts>,<quiet>,<radar_frames>,
//       <bus2_recoveries> (fw 13)
//                                              1 Hz. flags bits: 0 ADS, 1 head ToF, 2 front ToF,
//                                              3 rear ToF, 4 OLED, 5 HuskyLens answers, 6 charger
//                                              INA219, 7 battery INA219, 8 bus 2 stuck (fw 13; was the PCA9548A mux), 9 LTC2944
//                                              present, 10 radar (frames in the last 2 s),
//                                              11 HuskyLens power on. ToF bits mean "produced a
//                                              reading in the last 1.5 s".
//                                              bus2_recoveries = times bus 2 was freed.
//   $H,<algo>,<frame>,<learned>,<n>[,<k>,<id>,<x>,<y>,<w>,<h>]*n
//                                              ~10 Hz while the HuskyLens answers. algo = the mode
//                                              the Pi last set (-1 none since boot), frame = its
//                                              frame counter, learned = IDs it has learned, n <= 8
//                                              objects. k b = block: x,y centre + w,h size; k a =
//                                              arrow (line mode): x,y origin -> w,h target.
//                                              320x240 pixels. id 0 = seen but not learned.
// Pi -> ESP32
//   $D,<page 0-7>,<256 hex chars>              one 128-byte OLED page (byte = 8 vertical
//                                              pixels, LSB on top), drawn as it arrives.
//   $O,<0|1>                                   OLED off / on.
//   $U,<0|1>                                   HuskyLens power off / on (GPIO18). On at boot.
//   $K,<algo>                                  HuskyLens mode: 0 face recognition, 1 object
//                                              tracking, 2 object recognition, 3 line tracking,
//                                              4 colour recognition, 5 tag recognition,
//                                              6 object classification.
//   $L,<id>                                    HuskyLens: learn what is in front of it as <id>.
//   $F                                         HuskyLens: forget everything in this mode.
//   $N,<id>,<name>                             HuskyLens: the name shown on its screen (<= 20).
//   $Z,<0|1>                                   quiet mode, while the robot sleeps: the sensors
//                                              keep running, but S goes to 4 Hz, each ToF to
//                                              2 Hz, P and B 2 Hz, A, H and R 1 Hz. It lapses by
//                                              itself 15 s after the last $Z,1.
//
// Buses (both 100 kHz):
//   bus 1 (SDA 21 / SCL 22): head ToF 0x29, OLED 0x3C, ADS1115 0x48, battery INA219 0x40
//         (replaced by the LTC2944 0x64 on 2026-12-27; either is used if present).
//   bus 2 (SDA 16 / SCL 27 -- GPIO17 is shorted to ground on this board): charger INA219 0x40,
//         HuskyLens 0x32, front ToF 0x30 (XSHUT 4),
//         rear ToF 0x31 (XSHUT 13). The LTC2944 is looked for on both buses (bus 1 first).
// Encoders: left A 26 / B 25 (rewired 2026-11-29), right A 32 / B 33, full quadrature decode.
// HuskyLens power: GPIO18 (D4184 + P-FET), high = on. Radar: UART1 RX 34 / TX 19, 256000.
// Flash: firmware/esp32/esp.sh flash walle

#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <VL53L1X.h>
#include <U8g2lib.h>

#define FW_VERSION 13
const int LINK_TX = 14, LINK_RX = 23;
const long LINK_BAUD = 115200;
const int XSHUT_F = 4, XSHUT_R = 13;
const int HUSKY_PWR = 18, RADAR_RX = 34, RADAR_TX = 19;
const int JACK_CH = 0, CLIFF_R_CH = 1, CLIFF_F_CH = 2, USBC_CH = 3;
const uint8_t INA_ADDR = 0x40, LTC_ADDR = 0x64;

TwoWire bus2 = TwoWire(1);
HardwareSerial radar(1);
uint32_t rxBad = 0;             // bad frames from the Pi
uint32_t quietUntil = 0;        // millis() when quiet mode lapses; 0 = full rate
const uint32_t QUIET_HOLD_MS = 15000;
Adafruit_ADS1115 ads;
VL53L1X tofHead, tofFront, tofRear;
U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
bool adsOk, headOk, frontOk, rearOk, oledOk, huskyOk, inaChgOk, inaBatOk, ltcOk;
bool huskyPower = true;
// Up here, before any function: Arduino puts its generated prototypes above the first one.
struct HlFrame { uint8_t cmd, len; uint8_t d[32]; };   // one HuskyLens frame

// ---- encoders: full quadrature decode on every edge of A and B
struct Enc { int a, b; volatile int32_t count; volatile uint8_t state; volatile uint32_t bad; };
Enc encL = {26, 25, 0, 0, 0}, encR = {32, 33, 0, 0, 0};   // left A/B swapped 2026-11-29 (rewired)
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

// ---- ADC: its own task, so both cliffs are sampled steadily whatever the main loop does.
// Front and rear cliff take turns; every 8th conversion reads the DC jack / USB-C pin.
volatile int32_t adcMv[4] = {-1, -1, -1, -1};
volatile uint32_t adcAt[4] = {0, 0, 0, 0};       // millis() of each reading
// A reading older than this is reported as -1 (none), never as the last good value:
// a stalled ADC must not keep telling the Pi the floor is there.
const uint32_t CLIFF_FRESH_MS = 50, ANALOG_FRESH_MS = 2000;
int32_t fresh(int ch, uint32_t limit) { uint32_t at = adcAt[ch]; return at && millis() - at <= limit ? adcMv[ch] : -1; }
void adcTask(void *) {
  uint32_t n = 0;
  for (;;) {
    n++;
    int ch = (n & 1) ? CLIFF_F_CH : CLIFF_R_CH;
    if (n % 8 == 0) ch = (n % 16 == 0) ? USBC_CH : JACK_CH;
    int16_t raw = ads.readADC_SingleEnded(ch);
    adcMv[ch] = lroundf(ads.computeVolts(raw) * 1000.0f);
    adcAt[ch] = millis();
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

// ---- INA219s: registers read directly. Shunt register = 10 uV per step at any gain;
// bus register = 4 mV per step, unsigned (0-32 V).
//   charger (bus 2, R100): 0x399F = 32 V, +-320 mV (+-3.2 A), 12-bit, continuous.
//   battery (bus 1, R005): 0x29E7 = 32 V, +-80 mV (+-16 A), bus 12-bit, shunt 16-sample
//                          average (8.5 ms), continuous.
bool present(TwoWire &w, uint8_t a) { w.beginTransmission(a); return w.endTransmission() == 0; }
bool inaRead(TwoWire &w, uint8_t reg, int16_t &value) {
  w.beginTransmission(INA_ADDR); w.write(reg);
  if (w.endTransmission(false) != 0) return false;
  if (w.requestFrom(INA_ADDR, (uint8_t)2) != 2) return false;
  value = (int16_t)(w.read() << 8 | w.read());
  return true;
}
bool inaBegin(TwoWire &w, uint16_t config) {
  w.beginTransmission(INA_ADDR); w.write(0x00); w.write(config >> 8); w.write(config & 0xFF);
  return w.endTransmission() == 0;
}
// Battery coulomb counting: the shunt voltage summed every 20 ms (uV x ms, 64-bit).
int64_t batIntUvMs = 0;
int32_t batShuntUv = 0, batBusMv = 0;
uint32_t batLastAt = 0;
void batSample() {
  int16_t shunt, bus;
  if (!inaBatOk || !inaRead(Wire, 0x01, shunt) || !inaRead(Wire, 0x02, bus)) return;
  uint32_t now = millis();
  batShuntUv = (int32_t)shunt * 10;
  batBusMv = ((uint16_t)bus >> 3) * 4;
  if (batLastAt) batIntUvMs += (int64_t)batShuntUv * (int32_t)(now - batLastAt);
  batLastAt = now;
}

// ---- LTC2944 battery gauge. Control register: ADC automatic (11), prescaler M = 256 (100),
// ALCC pin off (00), no shutdown -> 0xE0. Writing it does not clear the charge register.
// Registers 0x00..0x15 are read in one burst (auto-increment).
const uint8_t LTC_CTRL = 0xE0;
TwoWire *ltcBus = nullptr;
uint16_t ltcCharge, ltcVolt, ltcCurr, ltcTemp; uint8_t ltcStatus;
bool ltcBegin() {
  TwoWire *buses[] = {&Wire, &bus2};
  for (TwoWire *w : buses) {
    if (!present(*w, LTC_ADDR)) continue;
    w->beginTransmission(LTC_ADDR); w->write(0x01); w->write(LTC_CTRL);
    if (w->endTransmission() == 0) { ltcBus = w; return true; }
  }
  ltcBus = nullptr;
  return false;
}
bool ltcRead() {
  if (!ltcBus) return false;
  uint8_t r[22];
  ltcBus->beginTransmission(LTC_ADDR); ltcBus->write(0x00);
  if (ltcBus->endTransmission(false) != 0) return false;
  if (ltcBus->requestFrom(LTC_ADDR, (uint8_t)22) != 22) return false;
  for (int i = 0; i < 22; i++) r[i] = ltcBus->read();
  if (r[1] != LTC_CTRL) {                          // the chip lost power and reset: set it up again
    ltcBus->beginTransmission(LTC_ADDR); ltcBus->write(0x01); ltcBus->write(LTC_CTRL); ltcBus->endTransmission();
  }
  ltcStatus = r[0];
  ltcCharge = r[2] << 8 | r[3];
  ltcVolt = r[8] << 8 | r[9];
  ltcCurr = r[14] << 8 | r[15];
  ltcTemp = r[20] << 8 | r[21];
  return true;
}

// ---- ToF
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

// ---- HLK-LD2450 radar: AA FF 03 00 + 3 x 8 bytes + 55 CC (30 bytes) per frame
uint8_t rbuf[30]; int rlen = 0;
uint32_t radarFrames = 0, radarAt = 0;
int16_t rx_[3], ry_[3], rv_[3];
bool radarNew = false;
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
        for (int i = 0; i < 3; i++) {
          const uint8_t *p = rbuf + 4 + i * 8;
          rx_[i] = ldVal(p[0] | (p[1] << 8));
          ry_[i] = ldVal(p[2] | (p[3] << 8));
          rv_[i] = ldVal(p[4] | (p[5] << 8));
        }
        radarFrames++; radarAt = millis(); radarNew = true;
      }
      rlen = 0;
    }
  }
}

// ---- HuskyLens (bus 2, 0x32), DFRobot's binary protocol. Frame:
// 55 AA 11 <len> <cmd> <data> <sum>, sum = low byte of the sum of every byte before it;
// values are little-endian int16. Read as a byte stream, 16 bytes per read.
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
  if (!huskyPower) return false;
  bool ok = false;
  if (hlSend(HL_KNOCK)) {
    delay(5);
    HlFrame f;
    uint32_t deadline = millis() + 30;
    while (hlRead(f, deadline)) if (f.cmd == HL_OK) { ok = true; break; }
  }
  return ok;
}
// One request -> "$H,..." in out. False if the HuskyLens did not answer properly.
bool huskyPollRaw(char *out, size_t cap) {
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
bool huskyPoll(char *out, size_t cap) {
  if (!huskyPower) return false;
  return huskyPollRaw(out, cap);
}
void huskyCommand(char *body) {
  uint8_t d[24];
  if (!huskyPower) return;
  if (body[0] == 'K' && body[1] == ',') {
    int algo = atoi(body + 2);
    if (algo < 0 || algo > 6) rxBad++;
    else { d[0] = algo; d[1] = 0; if (hlSend(HL_ALGO, d, 2)) hlAlgo = algo; }
  } else if (body[0] == 'L' && body[1] == ',') {
    int id = atoi(body + 2);
    if (id < 1 || id > 255) rxBad++;
    else { d[0] = id; d[1] = 0; hlSend(HL_LEARN, d, 2); }
  } else if (body[0] == 'F' && body[1] == 0) {
    hlSend(HL_FORGET);
  } else if (body[0] == 'N' && body[1] == ',') {
    int id = atoi(body + 2);
    char *name = strchr(body + 2, ',');
    if (id < 1 || id > 255 || !name) rxBad++;
    else {
      name++;
      int n = strlen(name);
      if (n > 20) n = 20;
      d[0] = id; d[1] = n + 1;
      memcpy(d + 2, name, n); d[2 + n] = 0;
      hlSend(HL_NAME, d, n + 3);
    }
  }
}
void setHuskyPower(bool on) {
  huskyPower = on;
  digitalWrite(HUSKY_PWR, on ? HIGH : LOW);
  if (!on) huskyOk = false;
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
  } else if (body[0] == 'U' && body[1] == ',') {
    setHuskyPower(body[2] == '1');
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

// ---- Bus 2 recovery (fw 13). A chip that stops mid-byte can hold SDA low, and then nothing on
// bus 2 answers: the bumper ToFs and the charger INA219 go blind with it. Seen with the
// HuskyLens behind the PCA9548A (2026-12-28). Checked once a second: SDA or SCL low while the
// bus is idle, or none of the bus 2 chips answering although some did before, two checks in a
// row -> HuskyLens power off, 9 clock pulses and a STOP to free the bus, power back on. Repeats
// back off (5 s, 30 s, then every 2 min) so a missing chip does not keep restarting the HuskyLens.
const uint8_t BUS2_SDA = 16, BUS2_SCL = 27;
uint32_t bus2Recoveries = 0;
bool bus2Stuck = false;
bool bus2LineLow() {
  for (int i = 0; i < 3; i++) {
    if (digitalRead(BUS2_SDA) && digitalRead(BUS2_SCL)) return false;
    delayMicroseconds(50);
  }
  return true;
}
bool bus2Answers() {
  return present(bus2, 0x30) || present(bus2, 0x31) || present(bus2, INA_ADDR) ||
         (huskyPower && present(bus2, HL_ADDR));
}
void bus2Recover() {
  bool wasOn = huskyPower;
  if (wasOn) digitalWrite(HUSKY_PWR, LOW);
  huskyOk = false;
  bus2.end();
  pinMode(BUS2_SDA, INPUT_PULLUP);
  pinMode(BUS2_SCL, OUTPUT_OPEN_DRAIN); digitalWrite(BUS2_SCL, HIGH);
  delay(300);                                    // HuskyLens fully off
  for (int i = 0; i < 9 && !digitalRead(BUS2_SDA); i++) {
    digitalWrite(BUS2_SCL, LOW);  delayMicroseconds(10);
    digitalWrite(BUS2_SCL, HIGH); delayMicroseconds(10);
  }
  pinMode(BUS2_SDA, OUTPUT_OPEN_DRAIN);          // STOP: SDA rises while SCL is high
  digitalWrite(BUS2_SDA, LOW);  delayMicroseconds(10);
  digitalWrite(BUS2_SCL, HIGH); delayMicroseconds(10);
  digitalWrite(BUS2_SDA, HIGH); delayMicroseconds(10);
  bus2.begin(BUS2_SDA, BUS2_SCL, 100000); bus2.setTimeOut(20);
  if (wasOn) digitalWrite(HUSKY_PWR, HIGH);      // it boots in ~1.5 s; the knock finds it again
  inaChgOk = false;                              // set up again on the next check
  bus2Recoveries++;
  Serial.printf("# bus 2 recovery %lu: SDA %d SCL %d after\n", (unsigned long)bus2Recoveries,
                digitalRead(BUS2_SDA), digitalRead(BUS2_SCL));
}
void bus2Check(uint32_t now) {
  static bool seenAlive = false;
  static uint8_t bad = 0, tries = 0;
  static uint32_t nextTry = 0;
  bool low = bus2LineLow();
  bool alive = !low && bus2Answers();
  if (alive) { seenAlive = true; bad = 0; tries = 0; bus2Stuck = false; return; }
  if (!low && !seenAlive) return;                // nothing on bus 2 yet: not stuck, just empty
  if (++bad < 2) return;
  bus2Stuck = true;
  if ((int32_t)(now - nextTry) < 0) return;
  bus2Recover();
  tries++;
  nextTry = now + (tries < 2 ? 5000u : tries < 4 ? 30000u : 120000u);
}

void setup() {
  Serial.begin(115200);
  Serial2.setRxBufferSize(1024);
  Serial2.begin(LINK_BAUD, SERIAL_8N1, LINK_RX, LINK_TX);
  radar.setRxBufferSize(2048);
  radar.begin(256000, SERIAL_8N1, RADAR_RX, RADAR_TX);
  pinMode(HUSKY_PWR, OUTPUT); digitalWrite(HUSKY_PWR, HIGH);   // HuskyLens on
  pinMode(XSHUT_F, OUTPUT); digitalWrite(XSHUT_F, LOW);        // both bumper ToFs off until addressed
  pinMode(XSHUT_R, OUTPUT); digitalWrite(XSHUT_R, LOW);
  Wire.begin(21, 22, 100000);   Wire.setTimeOut(20);
  bus2.begin(16, 27, 100000);   bus2.setTimeOut(20);
  encBegin(encL, isrL);
  encBegin(encR, isrR);
  delay(1500);   // HuskyLens boot

  adsOk = ads.begin(0x48, &Wire);
  if (adsOk) { ads.setGain(GAIN_ONE); ads.setDataRate(RATE_ADS1115_860SPS); }
  startHead();
  startBumpers();
  inaChgOk = inaBegin(bus2, 0x399F);
  inaBatOk = inaBegin(Wire, 0x29E7);
  ltcOk = ltcBegin();
  oledOk = present(Wire, 0x3C);
  if (oledOk) {
    oled.setBusClock(100000);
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
  Serial.printf("# WALL-E sensor board fw %d: ADS %d head %d front %d rear %d OLED %d Husky %d "
                "INA chg %d bat %d LTC %d\n", FW_VERSION, adsOk, headOk, frontOk, rearOk,
                oledOk, huskyOk, inaChgOk, inaBatOk, ltcOk);
}

void loop() {
  static uint32_t lastS = 0, lastA = 0, lastI = 0, lastP = 0, lastB = 0, lastBs = 0, lastR = 0, lastC = 0;
  uint32_t now = millis();
  char b[128];
  pollRx();
  pollRadar();
  bool q = quiet();
  if (now - lastS >= (q ? 250u : 10u)) {
    lastS = now;
    snprintf(b, sizeof(b), "S,%lu,%ld,%ld,%ld,%ld", (unsigned long)now, (long)encL.count, (long)encR.count,
             (long)fresh(CLIFF_F_CH, CLIFF_FRESH_MS), (long)fresh(CLIFF_R_CH, CLIFF_FRESH_MS));
    sendFrame(b);
  }
  tofPoll(tofHead, headOk, 'h', headAt, headSent);
  tofPoll(tofFront, frontOk, 'f', frontAt, frontSent);
  tofPoll(tofRear, rearOk, 'r', rearAt, rearSent);
  if (now - lastBs >= 20) { lastBs = now; batSample(); }          // coulomb counting, 50 Hz
  if (inaBatOk && now - lastB >= (q ? 500u : 100u)) {
    lastB = now;
    snprintf(b, sizeof(b), "B,%ld,%ld,%lld", (long)batShuntUv, (long)batBusMv, (long long)(batIntUvMs / 1000));
    sendFrame(b);
  }
  if (ltcOk && now - lastC >= (q ? 500u : 100u)) {
    lastC = now;
    if (ltcRead()) {
      snprintf(b, sizeof(b), "C,%u,%u,%u,%u,%u", ltcCharge, ltcVolt, ltcCurr, ltcTemp, ltcStatus);
      sendFrame(b);
    } else {
      ltcOk = false;
    }
  }
  if (inaChgOk && now - lastP >= (q ? 500u : 100u)) {
    lastP = now;
    int16_t shunt, bus;
    if (inaRead(bus2, 0x01, shunt) && inaRead(bus2, 0x02, bus)) {
      snprintf(b, sizeof(b), "P,%ld,%ld", (long)shunt * 10, (long)(((uint16_t)bus >> 3) * 4));
      sendFrame(b);
    }
  }
  if (now - lastA >= (q ? 1000u : 250u)) {
    lastA = now;
    snprintf(b, sizeof(b), "A,%ld,%ld,%ld,%ld", (long)fresh(JACK_CH, ANALOG_FRESH_MS),
             (long)fresh(CLIFF_R_CH, ANALOG_FRESH_MS), (long)fresh(CLIFF_F_CH, ANALOG_FRESH_MS),
             (long)fresh(USBC_CH, ANALOG_FRESH_MS));
    sendFrame(b);
  }
  if (radarNew && now - lastR >= (q ? 1000u : 100u)) {
    lastR = now; radarNew = false;
    snprintf(b, sizeof(b), "R,%d,%d,%d,%d,%d,%d,%d,%d,%d", rx_[0], ry_[0], rv_[0], rx_[1], ry_[1], rv_[1],
             rx_[2], ry_[2], rv_[2]);
    sendFrame(b);
  }
  // HuskyLens: results ~10 Hz while it answers; when it stops, knock once a second.
  static uint32_t lastH = 0;
  if (huskyPower && now - lastH >= (huskyOk && !q ? 100u : 1000u)) {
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
    // flags = devices producing readings NOW, not just found at boot. A fresh clock and a
    // signed difference: a reading taken later in this loop is newer than `now`, and the
    // unsigned "now - at" then wrapped to ~49 days -- the flag flickered off (fw 8 bug).
    uint32_t t = millis();
    auto recent = [t](uint32_t at, uint32_t limit) { return at && (int32_t)(t - at) < (int32_t)limit; };
    bool headLive = headOk && recent(headAt, TOF_SILENT_MS);
    bool frontLive = frontOk && recent(frontAt, TOF_SILENT_MS);
    bool rearLive = rearOk && recent(rearAt, TOF_SILENT_MS);
    bool radarLive = recent(radarAt, 2000);
    // devices plugged in (or back) later
    if (!inaChgOk) inaChgOk = inaBegin(bus2, 0x399F);
    if (!inaBatOk) inaBatOk = inaBegin(Wire, 0x29E7);
    bus2Check(now);
    if (!ltcOk) ltcOk = ltcBegin();
    int16_t dummy;
    if (inaBatOk && !inaRead(Wire, 0x02, dummy)) inaBatOk = false;
    if (inaChgOk && !inaRead(bus2, 0x02, dummy)) inaChgOk = false;
    int flags = adsOk | headLive << 1 | frontLive << 2 | rearLive << 3 | oledOk << 4 | huskyOk << 5 |
                inaChgOk << 6 | inaBatOk << 7 | bus2Stuck << 8 | ltcOk << 9 | radarLive << 10 | huskyPower << 11;
    snprintf(b, sizeof(b), "I,%d,%lu,%d,%lu,%lu,%lu,%lu,%d,%lu,%lu", FW_VERSION, (unsigned long)(now / 1000), flags,
             (unsigned long)encL.bad, (unsigned long)encR.bad, (unsigned long)rxBad, (unsigned long)tofRestarts,
             q ? 1 : 0, (unsigned long)radarFrames, (unsigned long)bus2Recoveries);
    sendFrame(b);
  }
  // A silent ToF (or one that failed at boot) is set up again: every 3 s for the first
  // three tries, then every 30 s, so an unplugged sensor does not keep interrupting the
  // other bumper ToF (restarting one restarts both).
  static uint32_t lastRetry = 0, failedTries = 0;
  now = millis();
  bool bumpers = (int32_t)(now - frontAt) > (int32_t)TOF_SILENT_MS || (int32_t)(now - rearAt) > (int32_t)TOF_SILENT_MS;
  bool head = (int32_t)(now - headAt) > (int32_t)TOF_SILENT_MS;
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
