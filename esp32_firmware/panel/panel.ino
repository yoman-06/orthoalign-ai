// ESP32 "panel": 3 push buttons (pull-up) + 3 LEDs.
//   out: READY | HB (1 Hz) | BTN START|STOP|RESET
//   in : LED <GREEN|YELLOW|RED> <ON|OFF|BLINK>
// ===================== TO SET DURING ASSEMBLY =====================
const int BTN_PIN[3] = {32, 33, 25};     // START, STOP, RESET (to GND when pressed)
const int LED_PIN[3] = {26, 27, 14};     // GREEN, YELLOW, RED
// ==================================================================
const char* BTN_NAME[3] = {"START", "STOP", "RESET"};
const char* LED_NAME[3] = {"GREEN", "YELLOW", "RED"};
const unsigned long DEBOUNCE_MS = 30, BLINK_MS = 500;

int ledMode[3] = {0, 0, 0};              // 0 off, 1 on, 2 blink
bool stable[3] = {false, false, false}, raw[3] = {false, false, false};
unsigned long tChange[3] = {0, 0, 0}, tHb = 0;
String buf;

void handle(String l) {
  l.trim();
  if (!l.startsWith("LED ")) return;
  int sp = l.indexOf(' ', 4);
  if (sp < 0) return;
  String name = l.substring(4, sp), mode = l.substring(sp + 1);
  for (int i = 0; i < 3; i++) if (name == LED_NAME[i])
    ledMode[i] = mode == "ON" ? 1 : (mode == "BLINK" ? 2 : 0);
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(10);
  for (int i = 0; i < 3; i++) { pinMode(BTN_PIN[i], INPUT_PULLUP); pinMode(LED_PIN[i], OUTPUT); }
  Serial.println("READY");
}

void loop() {
  unsigned long now = millis();
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { handle(buf); buf = ""; } else if (c != '\r') buf += c;
  }
  for (int i = 0; i < 3; i++) {                         // debounce, report on press only
    bool r = digitalRead(BTN_PIN[i]) == LOW;
    if (r != raw[i]) { raw[i] = r; tChange[i] = now; }
    if (now - tChange[i] >= DEBOUNCE_MS && raw[i] != stable[i]) {
      stable[i] = raw[i];
      if (stable[i]) { Serial.print("BTN "); Serial.println(BTN_NAME[i]); }
    }
  }
  bool blinkOn = (now / BLINK_MS) % 2 == 0;
  for (int i = 0; i < 3; i++)
    digitalWrite(LED_PIN[i], ledMode[i] == 1 || (ledMode[i] == 2 && blinkOn));
  if (now - tHb >= 1000) { tHb = now; Serial.println("HB"); }
}
