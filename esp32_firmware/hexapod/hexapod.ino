// ESP32 "hexapod": 6 hexapod servos + 1 crank-slider servo (translation). Library: ESP32Servo.
// Protocol (text, 115200, '\n'):
//   in : EN 1|0 | MOVE s w h r p y | SRV i deg | STOP | HOME | SPD deg_s      (mm, degrees)
//   out: READY | ACK <cmd> | ERR <code> | POS s w h r p y  (10 Hz)
#include <ESP32Servo.h>
#include <math.h>

// ===================== TO SET DURING ASSEMBLY =====================
const int   PIN[7]  = {13, 12, 14, 27, 26, 25, 33};      // 0..5 hexapod, 6 crank servo
float       HOME[7] = {90, 90, 90, 90, 90, 90, 90};      // horns mounted at 90 deg = neutral
float       AMIN[7] = {60, 60, 60, 60, 60, 60, 0};       // conservative limits: widen after tests
float       AMAX[7] = {120, 120, 120, 120, 120, 120, 180};
// crank-slider (mm / deg)
const float CRANK_R = 20.0, ROD_L = 60.0, OFFSET_E = 0.0;
const float TH_MIN = 0.0, TH_MAX = 180.0;                // crank range where x(theta) is monotonic
const float CRANK_HOME_DEG = 90.0;                       // crank angle at pose = 0
const float CRANK_SERVO_OFFSET = 0.0, CRANK_SERVO_SIGN = 1.0;   // servo = offset + sign * theta
const int   SLIDER_AXIS = 1;                             // 0 surge, 1 sway, 2 heave
// ==================================================================

Servo sv[7];
float cur[7], tgt[7], lastPose[6] = {0, 0, 0, 0, 0, 0};
float maxSpeed = 60.0;                                   // deg/s
bool en = false;
unsigned long tPrev = 0, tPos = 0;
String buf;

// ---- crank-slider: x = r cos(th) + sqrt(l^2 - (r sin(th) + e)^2)
bool sliderX(float thDeg, float &x) {
  float th = thDeg * DEG_TO_RAD, s = ROD_L * ROD_L - sq(CRANK_R * sin(th) + OFFSET_E);
  if (s < 0) return false;
  x = CRANK_R * cos(th) + sqrt(s);
  return true;
}
// inverse by bisection (x(theta) assumed monotonic on [TH_MIN, TH_MAX])
bool crankAngleForX(float x, float &thDeg) {
  float a = TH_MIN, b = TH_MAX, xa, xb;
  if (!sliderX(a, xa) || !sliderX(b, xb)) return false;
  if (x < fmin(xa, xb) - 1e-3 || x > fmax(xa, xb) + 1e-3) return false;   // out of stroke
  bool dec = xa > xb;
  for (int i = 0; i < 40; i++) {
    float m = 0.5 * (a + b), xm;
    if (!sliderX(m, xm)) return false;
    if ((xm > x) == dec) a = m; else b = m;
  }
  thDeg = 0.5 * (a + b);
  return true;
}

// ---- hexapod inverse kinematics: geometry not measured yet -> to write after assembly
bool inverseKinematics(const float p[6], float ang[6]) {
  return false;   // TODO: base/platform joint coordinates, horn and rod lengths
}

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
void setTarget(int i, float deg) { tgt[i] = clampf(deg, AMIN[i], AMAX[i]); }

void enable(bool on) {
  if (on && !en) {
    for (int i = 0; i < 7; i++) { cur[i] = tgt[i] = HOME[i]; sv[i].attach(PIN[i], 500, 2400); sv[i].write(cur[i]); }
  } else if (!on) {
    for (int i = 0; i < 7; i++) sv[i].detach();
  }
  en = on;
}

void handle(String l) {
  l.trim();
  if (l.length() == 0) return;
  if (l.startsWith("EN ")) { enable(l.charAt(3) == '1'); Serial.println("ACK EN"); return; }
  if (l.startsWith("SPD ")) { maxSpeed = clampf(l.substring(4).toFloat(), 5, 300); Serial.println("ACK SPD"); return; }
  if (l == "STOP") { for (int i = 0; i < 7; i++) tgt[i] = cur[i]; Serial.println("ACK STOP"); return; }
  if (!en) { Serial.println("ERR NOT_ENABLED"); return; }
  if (l == "HOME") {
    for (int i = 0; i < 7; i++) tgt[i] = HOME[i];
    for (int i = 0; i < 6; i++) lastPose[i] = 0;
    Serial.println("ACK HOME"); return;
  }
  if (l.startsWith("SRV ")) {
    int i; float d;
    if (sscanf(l.c_str() + 4, "%d %f", &i, &d) == 2 && i >= 0 && i < 7) { setTarget(i, d); Serial.println("ACK SRV"); }
    else Serial.println("ERR BAD_SRV");
    return;
  }
  if (l.startsWith("MOVE ")) {
    float p[6];
    if (sscanf(l.c_str() + 5, "%f %f %f %f %f %f", &p[0], &p[1], &p[2], &p[3], &p[4], &p[5]) != 6) {
      Serial.println("ERR BAD_MOVE"); return;
    }
    float xHome, x, th;
    sliderX(CRANK_HOME_DEG, xHome);
    x = xHome + p[SLIDER_AXIS];
    if (!crankAngleForX(x, th)) { Serial.println("ERR OUT_OF_STROKE"); return; }
    float ang[6];
    bool ik = inverseKinematics(p, ang);
    if (ik) for (int i = 0; i < 6; i++) setTarget(i, ang[i]);
    setTarget(6, CRANK_SERVO_OFFSET + CRANK_SERVO_SIGN * th);
    for (int i = 0; i < 6; i++) lastPose[i] = p[i];
    Serial.println(ik ? "ACK MOVE" : "ACK MOVE SLIDER_ONLY");
    return;
  }
  Serial.println("ERR UNKNOWN");
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(10);
  for (int t = 0; t < 4; t++) ESP32PWM::allocateTimer(t);
  for (int i = 0; i < 7; i++) { sv[i].setPeriodHertz(50); cur[i] = tgt[i] = HOME[i]; }
  Serial.println("READY");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { handle(buf); buf = ""; } else if (c != '\r') buf += c;
  }
  unsigned long now = millis();
  float dt = (now - tPrev) / 1000.0;
  if (dt >= 0.01) {                                    // 100 Hz ramp, speed-limited
    tPrev = now;
    if (en) for (int i = 0; i < 7; i++) {
      float d = tgt[i] - cur[i], st = maxSpeed * dt;
      cur[i] += clampf(d, -st, st);
      sv[i].write(cur[i]);
    }
  }
  if (en && now - tPos >= 100) {                       // open-loop estimate; MPU6050 to be added
    tPos = now;
    Serial.printf("POS %.3f %.3f %.3f %.3f %.3f %.3f\n", lastPose[0], lastPose[1], lastPose[2],
                  lastPose[3], lastPose[4], lastPose[5]);
  }
}
