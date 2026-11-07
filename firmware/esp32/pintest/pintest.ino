// Encoder pin check, digital only (no ADC): levels with pull-up and pull-down.
const int PINS[] = {32, 33, 25, 26, 18, 19};
const char *NAMES[] = {"L-A 32", "L-B 33", "R-A 25", "R-B 26", "spare 18", "spare 19"};
void setup() {
  Serial.begin(115200);
  delay(500);
  for (int i = 0; i < 6; i++) { pinMode(PINS[i], INPUT_PULLUP); }
  delay(20);
  Serial.print("first read after boot (pull-up):");
  for (int i = 0; i < 6; i++) Serial.printf(" %s=%d", NAMES[i], digitalRead(PINS[i]));
  Serial.println();
}
void loop() {
  for (int i = 0; i < 6; i++) {
    int p = PINS[i];
    pinMode(p, INPUT_PULLUP);   delay(5); int up = digitalRead(p);
    pinMode(p, INPUT_PULLDOWN); delay(5); int down = digitalRead(p);
    pinMode(p, INPUT_PULLUP);
    Serial.printf("%s: pull-up=%d pull-down=%d\n", NAMES[i], up, down);
  }
  Serial.println("--");
  delay(1000);
}
