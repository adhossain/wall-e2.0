// UART link test to the Pi, 115200 8N1. Documented wiring:
//   ESP32 D14 (TX) -> Pi GPIO15/RXD (pin 10), ESP32 D23 (RX) <- Pi GPIO14/TXD (pin 8), GND -> pin 6.
// With AUTOSWAP 1 it alternates every 3 s between the documented pins ("N") and swapped pins ("S"), so one
// flash tells whether the link works and whether the two wires are crossed.
// Sends "PING <mode> n" every 200 ms and answers each received line with "ECHO <mode> <line>".
// Flash: firmware/esp32/esp.sh flash uarttest
#define AUTOSWAP 0   // 1 = alternate normal/swapped pins every 3 s (wiring check)
const int PIN_A = 14, PIN_B = 23;
bool swapped = false;

void start() {
  Serial2.end();
  int tx = swapped ? PIN_B : PIN_A, rx = swapped ? PIN_A : PIN_B;
  Serial2.begin(115200, SERIAL_8N1, rx, tx);
  Serial.printf("mode %c: TX %d, RX %d\n", swapped ? 'S' : 'N', tx, rx);
}

void setup() {
  Serial.begin(115200);
  start();
}

void loop() {
  static uint32_t n = 0, last = 0, flip = 0;
  static String line;
  char m = swapped ? 'S' : 'N';
  if (AUTOSWAP && millis() - flip >= 3000) { flip = millis(); swapped = !swapped; line = ""; start(); return; }
  if (millis() - last >= 200) {
    last = millis();
    Serial2.printf("PING %c %lu\n", m, (unsigned long)n++);
  }
  while (Serial2.available()) {
    char c = Serial2.read();
    if (c == '\n') { Serial2.printf("ECHO %c %s\n", m, line.c_str()); Serial.printf("got (%c): %s\n", m, line.c_str()); line = ""; }
    else if (c != '\r' && line.length() < 120) line += c;
  }
}
