#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// --- Configuration PCA9685 ---
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
#define PWM_FREQ 50

// --- CALIBRATION (Tes valeurs) ---
struct ServoCalib {
  int us45;
  int us90;
  int us135;
  int usHome;
  int m;
};

const ServoCalib calibs[6] = {
  {1021, 1573, 2124, 1757, -1}, // S0
  {1100, 1646, 2192, 1464,  1}, // S1
  {962,  1506, 2051, 1688, -1}, // S2
  {1123, 1658, 2192, 1480,  1}, // S3
  {1001, 1550, 2100, 1734, -1}, // S4
  {1001, 1575, 2148, 1384,  1}  // S5
};

// --- État ---
float current_pose[6] = {0, 0, 0, 0, 0, 0}; // s, w, h, r, p, y (mm et degrés)

// --- Fonctions d'impulsion ---
int us_to_ticks(int us) {
  // 50Hz -> 20000us de période -> 4096 ticks
  return (int)((us * 4096.0) / 20000.0);
}

void set_servo_us(int channel, int us) {
  int ticks = us_to_ticks(us);
  pwm.setPWM(channel, 0, ticks);
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22); // SDA, SCL sur ESP32
  pwm.begin();
  pwm.setPWMFreq(PWM_FREQ);
  delay(10);
  
  // Initialiser à Home
  for (int i = 0; i < 6; i++) {
    set_servo_us(i, calibs[i].usHome);
  }
  Serial.println("READY");
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    
    if (line.startsWith("MOVE ")) {
      // Format: MOVE s w h r p y (mm, degrés)
      float s, w, h, r, p, y;
      int parsed = sscanf(line.c_str(), "MOVE %f %f %f %f %f %f", &s, &w, &h, &r, &p, &y);
      if (parsed == 6) {
        current_pose[0] = s; current_pose[1] = w; current_pose[2] = h;
        current_pose[3] = r; current_pose[4] = p; current_pose[5] = y;
        
        // TODO: Appeler ici la fonction d'IK de ton Test_6DOF_P09
        // Exemple fictif : compute_IK(s, w, h, r, p, y);
        
        Serial.println("ACK MOVE");
      } else {
        Serial.println("ERR BAD_MOVE");
      }
    } 
    else if (line == "STOP") {
      // Arrêt d'urgence (couper le PWM ou garder la position)
      for (int i = 0; i < 6; i++) set_servo_us(i, calibs[i].usHome); // Sécurité
      Serial.println("ACK STOP");
    }
    else if (line == "HOME") {
      for (int i = 0; i < 6; i++) set_servo_us(i, calibs[i].usHome);
      Serial.println("ACK HOME");
    }
    else if (line == "POS") {
      // Renvoie la position actuelle
      Serial.print("POS ");
      for (int i = 0; i < 6; i++) {
        Serial.print(current_pose[i]);
        if (i < 5) Serial.print(" ");
      }
      Serial.println();
    }
  }
}