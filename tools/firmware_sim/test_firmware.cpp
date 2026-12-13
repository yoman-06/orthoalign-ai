// Test du firmware reel (esp32_firmware/src/main.cpp) sans ESP32.
// Lance par tools/firmware_sim/run.sh : en-tetes Arduino simules,
// commandes serie rejouees, impulsions PWM verifiees.
#include "Arduino.h"
#include "Adafruit_PWMServoDriver.h"
#include <cassert>
#include <cmath>
#include <cstring>

FakeSerial Serial;
void delay(unsigned long) {}
void setup(); void loop();
extern Adafruit_PWMServoDriver pwm;

static int ticks_of(int us) { return (int)((us * 4096.0) / 20000.0); }

static void send(const char* line) {
  Serial.in += line; Serial.in += "\n";
  Serial.out.clear();
  while (Serial.available()) loop();
}
static std::string out() { return Serial.out; }
static bool has(const char* s) { return out().find(s) != std::string::npos; }

int main() {
  setup();
  assert(has("READY"));

  // 1. pose nulle -> exactement les homes
  send("MOVE 0 0 0 0 0 0");
  assert(has("ACK MOVE"));
  const int homes[6] = {1757, 1464, 1688, 1480, 1734, 1384};
  for (int i = 0; i < 6; i++) assert(pwm.pulses[i] == ticks_of(homes[i]));
  printf("1. MOVE pose nulle -> homes exacts            OK\n");

  // 2. sway +5 mm -> memes impulsions que le calcul hote
  const int attendu[6] = {1878, 1420, 1601, 1412, 1677, 1529};
  send("MOVE 0 5 0 0 0 0");
  assert(has("ACK MOVE"));
  for (int i = 0; i < 6; i++) {
    // Meme quantification que le firmware : 1 tick = 4,88 us.
    assert(pwm.pulses[i] == ticks_of(attendu[i]));
  }
  printf("2. MOVE sway +5 mm -> IK identique au modele  OK\n");

  // 3. pose hors portee -> refus, aucun servo ne bouge
  int avant[6]; memcpy(avant, pwm.pulses, sizeof(avant));
  send("MOVE 0 60 0 0 0 0");
  assert(has("ERR IK"));
  for (int i = 0; i < 6; i++) assert(pwm.pulses[i] == avant[i]);
  printf("3. pose hors portee -> ERR IK, rien ne bouge  OK\n");

  // 4. STOP fige, MOVE et SRV refuses
  send("STOP");
  assert(has("ACK STOP"));
  send("MOVE 0 5 0 0 0 0");
  assert(has("ERR HALTED"));
  for (int i = 0; i < 6; i++) assert(pwm.pulses[i] == avant[i]);
  printf("4. STOP -> MOVE refuse (ERR HALTED)           OK\n");

  // 5. HOME re-arme, puis SRV manuel
  send("HOME");
  assert(has("ACK HOME"));
  send("SRV 0 1900");
  assert(has("ACK SRV 1900"));
  assert(pwm.pulses[0] == ticks_of(1900));
  printf("5. HOME re-arme + SRV manuel                  OK\n");

  // 6. SRV hors plage -> borne par le firmware
  send("SRV 0 9999");
  assert(has("ACK SRV 2124"));
  assert(pwm.pulses[0] == ticks_of(2124));
  send("SRV 0 0");
  assert(has("ACK SRV 1021"));
  printf("6. SRV hors plage -> bornee a la calibration  OK\n");

  // 7. CAL / WHERE / HOME n
  send("CAL");
  assert(has("CAL END"));
  send("WHERE");
  assert(has("WHERE "));
  send("HOME 3");
  assert(has("ACK HOME 3"));
  assert(pwm.pulses[3] == ticks_of(1480));
  printf("7. CAL / WHERE / HOME n                       OK\n");

  printf("\nFIRMWARE OK\n");
  return 0;
}
