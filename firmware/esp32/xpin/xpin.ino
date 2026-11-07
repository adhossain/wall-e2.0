// Is anything with a pull-up (a ToF XSHUT) on GPIO4 / GPIO13?
void setup() { Serial.begin(115200); delay(1500); }
void loop() {
  pinMode(4, INPUT_PULLDOWN); pinMode(13, INPUT_PULLDOWN); delay(10);
  int a = digitalRead(4), b = digitalRead(13);
  int ma = analogReadMilliVolts(4), mb = analogReadMilliVolts(13);
  Serial.printf("with ESP32 pull-down: GPIO4=%d (%d mV)  GPIO13=%d (%d mV)\n", a, ma, b, mb);
  delay(1000);
}
