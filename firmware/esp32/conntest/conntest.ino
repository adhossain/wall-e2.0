// WALL-E connection test for the November 2026 hardware upgrade.
// Prints one report every 4 s on USB serial (115200):
//   - both I2C buses scanned and named
//   - HuskyLens power switch (GPIO18 -> D4184 -> NDP6020P) turned ON,
//     then PCA9548A channel 0 scanned for the HuskyLens (0x32)
//   - ADS1115 A0..A3 in volts (A1 rear cliff, A2 front cliff, A3 USB-C x11)
//   - INA219 bus voltage and shunt current
//   - HLK-LD2450 radar on UART1 (RX GPIO34, TX GPIO19, 256000 baud): frames and targets
// Flash:  ESP_PORT=/dev/ttyACM0 firmware/esp32/esp.sh flash conntest
// Not the robot firmware: flash walle again afterwards.

#include <Wire.h>
#include <Adafruit_ADS1X15.h>

TwoWire bus2 = TwoWire(1);
Adafruit_ADS1115 ads;
bool adsOk = false;
HardwareSerial radar(1);

const int HUSKY_PWR = 18, RADAR_RX = 34, RADAR_TX = 19;
const uint8_t MUX = 0x70, HUSKY = 0x32, INA = 0x40;

const char *known(uint8_t a) {
  switch (a) {
    case 0x29: return "VL53L1X (factory addr)";
    case 0x30: return "VL53L1X front";
    case 0x31: return "VL53L1X rear";
    case 0x32: return "HuskyLens";
    case 0x3C: return "OLED";
    case 0x40: return "INA219";
    case 0x48: return "ADS1115";
    case 0x64: return "LTC2944";
    case 0x70: return "PCA9548A";
    default:   return "?";
  }
}

bool present(TwoWire &w, uint8_t a) { w.beginTransmission(a); return w.endTransmission() == 0; }

void scan(TwoWire &w, const char *name) {
  Serial.printf("  %s:", name);
  int n = 0;
  for (uint8_t a = 1; a < 127; a++)
    if (present(w, a)) { Serial.printf(" 0x%02X(%s)", a, known(a)); n++; }
  if (!n) Serial.print(" nothing");
  Serial.println();
}

bool muxSelect(uint8_t mask) {
  bus2.beginTransmission(MUX); bus2.write(mask); return bus2.endTransmission() == 0;
}

int16_t inaReg(uint8_t reg, bool &ok) {
  bus2.beginTransmission(INA); bus2.write(reg);
  if (bus2.endTransmission() != 0 || bus2.requestFrom((int)INA, 2) != 2) { ok = false; return 0; }
  ok = true; return (int16_t)((bus2.read() << 8) | bus2.read());
}

// ---- LD2450: AA FF 03 00 + 3 x 8 bytes + 55 CC (30 bytes) ----
uint8_t rbuf[30]; int rlen = 0;
uint32_t frames = 0, rbytes = 0;
int16_t tx[3], ty[3], tv[3];
int16_t ldVal(uint16_t raw) { return (raw & 0x8000) ? (int16_t)(raw & 0x7FFF) : -(int16_t)raw; }

void pollRadar() {
  while (radar.available()) {
    uint8_t b = radar.read(); rbytes++;
    if (rlen < 4) {
      static const uint8_t head[4] = {0xAA, 0xFF, 0x03, 0x00};
      if (b == head[rlen]) rbuf[rlen++] = b; else rlen = (b == 0xAA) ? 1 : 0;
      continue;
    }
    rbuf[rlen++] = b;
    if (rlen == 30) {
      if (rbuf[28] == 0x55 && rbuf[29] == 0xCC) {
        frames++;
        for (int i = 0; i < 3; i++) {
          const uint8_t *p = rbuf + 4 + i * 8;
          tx[i] = ldVal(p[0] | (p[1] << 8));
          ty[i] = ldVal(p[2] | (p[3] << 8));
          tv[i] = ldVal(p[4] | (p[5] << 8));
        }
      }
      rlen = 0;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(HUSKY_PWR, OUTPUT); digitalWrite(HUSKY_PWR, LOW);
  Wire.begin(21, 22, 100000);
  bus2.begin(16, 27, 100000);
  adsOk = ads.begin(0x48, &Wire);
  if (adsOk) ads.setGain(GAIN_ONE);              // +-4.096 V
  radar.begin(256000, SERIAL_8N1, RADAR_RX, RADAR_TX);
  delay(300);
  Serial.println("\n# WALL-E connection test");
  Serial.println("# step 1: HuskyLens power OFF (GPIO18 low)");
  muxSelect(0x00);
  scan(Wire, "bus1 (21/22)");
  Serial.printf("  mux ch0 with HuskyLens off: %s\n",
                muxSelect(0x01) ? (present(bus2, HUSKY) ? "HuskyLens answers (switch NOT cutting power?)" : "silent (good)") : "mux not answering");
  muxSelect(0x00);
  Serial.println("# step 2: HuskyLens power ON (GPIO18 high), waiting 3 s to boot");
  digitalWrite(HUSKY_PWR, HIGH);
  delay(3000);
}

uint32_t last = 0;
void loop() {
  pollRadar();
  if (millis() - last < 4000) return;
  last = millis();
  Serial.printf("\n=== report at %lu s ===\n", millis() / 1000);
  muxSelect(0x00);
  scan(Wire, "bus1 (21/22)");
  scan(bus2, "bus2 (16/27)");
  if (muxSelect(0x01)) {
    Serial.printf("  mux ch0 (HuskyLens on): %s\n", present(bus2, HUSKY) ? "0x32 HuskyLens OK" : "no HuskyLens");
    muxSelect(0x00);
  } else {
    Serial.println("  mux (0x70) not answering");
  }
  if (adsOk) {
    float v[4];
    for (int c = 0; c < 4; c++) v[c] = ads.computeVolts(ads.readADC_SingleEnded(c));
    Serial.printf("  ADS1115: A0 %.3f V (spare) | A1 %.3f V (rear cliff) | A2 %.3f V (front cliff) | A3 %.3f V -> USB-C %.2f V\n",
                  v[0], v[1], v[2], v[3], v[3] * 11.0f);
  } else {
    Serial.println("  ADS1115 not found");
  }
  bool ok1, ok2;
  int16_t shunt = inaReg(0x01, ok1), bus = inaReg(0x02, ok2);
  if (ok1 && ok2)
    Serial.printf("  INA219: bus %.2f V, shunt %.2f mV -> %.3f A (0.1 ohm)\n",
                  (((uint16_t)bus >> 3) * 4) / 1000.0f, shunt * 0.01f, shunt * 0.01f / 100.0f);
  else
    Serial.println("  INA219 not answering at 0x40");
  Serial.printf("  radar: %lu bytes, %lu frames", rbytes, frames);
  if (frames) {
    for (int i = 0; i < 3; i++)
      if (tx[i] || ty[i]) Serial.printf(" | T%d x=%d y=%d mm v=%d cm/s", i + 1, tx[i], ty[i], tv[i]);
  }
  Serial.println();
}
