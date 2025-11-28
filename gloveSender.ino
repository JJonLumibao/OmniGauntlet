// Glove Sender Code
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#define MPU_ADDR 0x68

const int ROTATE_BUTTON_PIN = 18;
int buttonState = 0;
int lastButtonState = 0;

// Data packet
typedef struct {
  byte xAxisValue;
  byte yAxisValue;
  byte rotateMode;
} GloveData;

GloveData data;

uint8_t receiverAddress[] = {0x38, 0x18, 0x2B, 0x8B, 0x4C, 0x1C};

int16_t makeInt16(uint8_t high, uint8_t low) {
  return (int16_t)((high << 8) | low);
}

void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Sent OK" : "Send FAIL");
}

void setup() {
  Serial.begin(115200);

  Wire.begin(21, 22);
  delay(100);

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();

  WiFi.mode(WIFI_STA);
  esp_now_init();
  esp_now_register_send_cb(OnDataSent);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, receiverAddress, 6);
  peer.channel = 0;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  pinMode(ROTATE_BUTTON_PIN, INPUT_PULLDOWN);

  Serial.println("Glove sender ready!");
}

void loop() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 6);

  buttonState = digitalRead(ROTATE_BUTTON_PIN);

  if (buttonState != lastButtonState) {
    if (buttonState == HIGH) {
      Serial.println("Button Pressed!");
    }
    delay(50);
  }

  lastButtonState = buttonState;

  if (Wire.available() == 6) {
    int16_t ax = makeInt16(Wire.read(), Wire.read());
    int16_t ay = makeInt16(Wire.read(), Wire.read());
    Wire.read(); Wire.read();

    float Ax = ax / 16384.0f;
    float Ay = ay / 16384.0f;

    const float THRESH = 0.08f;
    if (fabs(Ax) < THRESH) Ax = 0;
    if (fabs(Ay) < THRESH) Ay = 0;

    int X = constrain((int)(Ax * 100), -100, 100);
    int Y = constrain((int)(Ay * 100), -100, 100);

    data.xAxisValue = map(X, -100, 100, 0, 254);
    data.yAxisValue = map(Y, -100, 100, 0, 254);
    data.rotateMode = (digitalRead(ROTATE_BUTTON_PIN) == HIGH) ? 1 : 0;

    esp_now_send(receiverAddress, (uint8_t*)&data, sizeof(data));
  }

  delay(30);
}
