// Which ESP32 pin (14 or 23) sees the Pi's TX? Pull-down both; report level, mV and edges.
volatile uint32_t e14 = 0, e23 = 0;
void IRAM_ATTR i14() { e14++; }
void IRAM_ATTR i23() { e23++; }
void setup() {
  Serial.begin(115200);
  pinMode(14, INPUT_PULLDOWN); pinMode(23, INPUT_PULLDOWN);
  attachInterrupt(14, i14, CHANGE); attachInterrupt(23, i23, CHANGE);
}
void loop() {
  delay(300);
  Serial.printf("LINE 14=%d (%d mV) edges %lu | 23=%d edges %lu\n", digitalRead(14), analogReadMilliVolts(14),
                (unsigned long)e14, digitalRead(23), (unsigned long)e23);
  pinMode(14, INPUT_PULLDOWN); attachInterrupt(14, i14, CHANGE);   // analogRead detaches the pin
}
