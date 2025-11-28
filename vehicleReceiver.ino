// Vehicle Receiver Code
#include <WiFi.h>
#include <esp_now.h>
#include "driver/ledc.h"

// Pins
const int EN_R = 25, IN1_R = 26, IN2_R = 27;   // Right
const int EN_F = 14, IN1_F = 12, IN2_F = 13;   // Front
const int EN_L = 33, IN1_L = 32, IN2_L = 23;   // Left

// PWM
const int PWM_FREQ = 20000;
const int PWM_BITS = 8;
const int PWM_MAX  = 255;

// Power knobs
uint8_t DUTY_DUO            = 180;
uint8_t DUTY_SPIN           = 180;
uint8_t DUTY_COUNTER_FWD    = 191;
uint8_t DUTY_COUNTER_BACK   = 200;
uint8_t DUTY_COUNTER_LEFT   = 200;
uint8_t DUTY_COUNTER_RIGHT  = 200;

// Wheel polarity
bool INVERT_L = false;
bool INVERT_R = false;  // INVERTED INVERTED
bool INVERT_F = false;

// Forward
int FWD_SIGN_F  = +1;  
int FWD_SIGN_L  = +1;
int FWD_SIGN_R  = +1;   // actually -1

// Backward
int BACK_SIGN_F = -1;
int BACK_SIGN_L = -1;
int BACK_SIGN_R = -1;   // actually +1

// Left
int LEFT_SIGN_F = +1;
int LEFT_SIGN_L = -1;
int LEFT_SIGN_R = -1;   // actually +1

// Right
int RIGHT_SIGN_F = -1;
int RIGHT_SIGN_L = +1;
int RIGHT_SIGN_R = +1;  // actually -1

// Spin (Left reversed)
int SPIN_CCW_SIGN_ALL = -1;
int SPIN_CCW_SIGN_L   = +1;

// Deadzone threshold
const int DEADZONE = 50;

// Packet from glove
typedef struct {
  byte xAxisValue;
  byte yAxisValue;
  byte rotateMode;   // 1 = rotation mode, 0 = normal
} GloveData;

GloveData data;

int centered(byte v) { return v - 127; }

// Motor drive
void motorDrive(int inA, int inB, int pwmPin, bool invert, int dutySigned) {
  int d = dutySigned;
  if (invert) d = -d;

  if (d > 0) {
    digitalWrite(inA, HIGH); digitalWrite(inB, LOW);
    ledcWrite(pwmPin, min(d, PWM_MAX));
  }
  else if (d < 0) {
    digitalWrite(inA, LOW); digitalWrite(inB, HIGH);
    ledcWrite(pwmPin, min(-d, PWM_MAX));
  }
  else {
    digitalWrite(inA, LOW); digitalWrite(inB, LOW);
    ledcWrite(pwmPin, 0);
  }
}

void stopAll() {
  motorDrive(IN1_F, IN2_F, EN_F, INVERT_F, 0);
  motorDrive(IN1_L, IN2_L, EN_L, INVERT_L, 0);
  motorDrive(IN1_R, IN2_R, EN_R, INVERT_R, 0);
}

// Movement
void doForward() {
  motorDrive(IN1_F, IN2_F, EN_F, INVERT_F, FWD_SIGN_F * DUTY_DUO);
  motorDrive(IN1_L, IN2_L, EN_L, INVERT_L, FWD_SIGN_L * DUTY_DUO);  
  motorDrive(IN1_R, IN2_R, EN_R, INVERT_R, FWD_SIGN_R * DUTY_COUNTER_FWD); 
}

void doBack() {
  motorDrive(IN1_F, IN2_F, EN_F, INVERT_F, BACK_SIGN_F * DUTY_DUO);
  motorDrive(IN1_L, IN2_L, EN_L, INVERT_L, BACK_SIGN_L * DUTY_DUO);
  motorDrive(IN1_R, IN2_R, EN_R, INVERT_R, BACK_SIGN_R * DUTY_COUNTER_BACK);
}

void doLeft() {
  motorDrive(IN1_L, IN2_L, EN_L, INVERT_L, LEFT_SIGN_L * DUTY_COUNTER_LEFT);         // actually front
  motorDrive(IN1_F, IN2_F, EN_F, INVERT_F, LEFT_SIGN_F * DUTY_DUO);                  // actually left
  motorDrive(IN1_R, IN2_R, EN_R, INVERT_R, -LEFT_SIGN_R * DUTY_DUO);
}

void doRight() {
  motorDrive(IN1_L, IN2_L, EN_L, INVERT_L, RIGHT_SIGN_L * DUTY_COUNTER_RIGHT);       // actually front
  motorDrive(IN1_F, IN2_F, EN_F, INVERT_F, -RIGHT_SIGN_F * 170);                 // actually left
  motorDrive(IN1_R, IN2_R, EN_R, INVERT_R, RIGHT_SIGN_R * 185);
}

void doSpinCCW() {  // rotate left
  motorDrive(IN1_F, IN2_F, EN_F, INVERT_F, SPIN_CCW_SIGN_ALL * DUTY_SPIN);
  motorDrive(IN1_L, IN2_L, EN_L, INVERT_L, SPIN_CCW_SIGN_ALL   * DUTY_SPIN);
  motorDrive(IN1_R, IN2_R, EN_R, INVERT_R, SPIN_CCW_SIGN_L * DUTY_SPIN);
}

void doSpinCW() {   // rotate right
  motorDrive(IN1_F, IN2_F, EN_F, INVERT_F, -SPIN_CCW_SIGN_ALL * DUTY_SPIN);
  motorDrive(IN1_L, IN2_L, EN_L, INVERT_L, -SPIN_CCW_SIGN_ALL   * DUTY_SPIN);
  motorDrive(IN1_R, IN2_R, EN_R, INVERT_R, -SPIN_CCW_SIGN_L * DUTY_SPIN);
}

// Receive callback
void OnDataRecv(const esp_now_recv_info *info, const uint8_t *incoming, int len) {
  memcpy(&data, incoming, sizeof(data));

  int X = centered(data.xAxisValue);
  int Y = centered(data.yAxisValue);
  bool rotateMode = data.rotateMode;

  static bool lastRotateState = false;

  if (rotateMode != lastRotateState) {
    if (rotateMode)
      Serial.println("=== ROTATE MODE: BUTTON PRESSED ===");
    else
      Serial.println("=== NORMAL MODE: BUTTON RELEASED ===");
    lastRotateState = rotateMode;
  }

  Serial.printf("Recv -> X:%d  Y:%d  rotate:%d\n", X, Y, rotateMode);

  if (rotateMode) {
    if (Y > DEADZONE) {
      Serial.println("Rotate RIGHT (CW)");
      doSpinCW();
    }
    else if (Y < -DEADZONE) {
      Serial.println("Rotate LEFT (CCW)");
      doSpinCCW();
    }
    else {
      Serial.println("RotateMode: No movement (Y in deadzone)");
      stopAll();
    }
    return;
  }

  if (abs(X) < DEADZONE && abs(Y) < DEADZONE) {
    Serial.println("NormalMode: STOP (deadzone)");
    stopAll();
    return;
  }

  if (abs(X) >= abs(Y)) {
    if (X > 0) {
      Serial.println("NormalMode: FORWARD");
      doForward();
    } else {
      Serial.println("NormalMode: BACK");
      doBack();
    }
  } else {
    if (Y > 0) {
      Serial.println("NormalMode: RIGHT (strafe)");
      doRight();
    } else {
      Serial.println("NormalMode: LEFT (strafe)");
      doLeft();
    }
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(IN1_L,OUTPUT); pinMode(IN2_L,OUTPUT);
  pinMode(IN1_R,OUTPUT); pinMode(IN2_R,OUTPUT);
  pinMode(IN1_F,OUTPUT); pinMode(IN2_F,OUTPUT);

  ledcAttach(EN_L, PWM_FREQ, PWM_BITS);
  ledcAttach(EN_R, PWM_FREQ, PWM_BITS);
  ledcAttach(EN_F, PWM_FREQ, PWM_BITS);

  stopAll();

  WiFi.mode(WIFI_STA);
  esp_now_init();
  esp_now_register_recv_cb(OnDataRecv);

  Serial.println("Vehicle ready with rotation mode");
}

void loop () {}