#pragma once
class Adafruit_PWMServoDriver {
public:
  int pulses[16];
  explicit Adafruit_PWMServoDriver(int addr = 0x40) { (void)addr; for (int i = 0; i < 16; i++) pulses[i] = -1; }
  void begin() {}
  void setPWMFreq(float) {}
  void setPWM(int ch, int, int ticks) { if (ch >= 0 && ch < 16) pulses[ch] = ticks; }
};
