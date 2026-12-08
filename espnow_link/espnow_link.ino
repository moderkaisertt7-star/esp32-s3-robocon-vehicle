// TAY CAM ESP-NOW (board thu 2) - ESP32-S3. Gui lenh den robot, broadcast, kenh 1.
// Go lenh vao Serial Monitor (115200, newline):
//   M <L> <R>  lai tay, PWM -960..960 (vd: M 600 600 tien, M -600 600 quay)
//   S phanh | 0 standby | L do line | F tien PID
// Lenh M duoc gui lap 20 Hz; robot tu phanh neu mat tin > 400 ms. Gui S/0/L/F de thoat M.
// Build: FQBN esp32:esp32:esp32s3 (USB CDC On Boot = Enabled)
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#define ESPNOW_CHANNEL 1

typedef struct __attribute__((packed)) {
  uint8_t magic; uint8_t seq; uint8_t cmd; int16_t left; int16_t right;
} EspNowCmd;   // phai TRUNG khop firmware robot

static const uint8_t BCAST[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
static uint8_t seq = 0, curCmd = 2;
static int16_t curL = 0, curR = 0;
static uint32_t lastTx = 0;

static void sendNow() {
  EspNowCmd c = {0xA5, seq++, curCmd, curL, curR};
  esp_now_send(BCAST, (uint8_t*)&c, sizeof(c));
}

void setup() {
  Serial.begin(115200);
  delay(500);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW init FAIL"); while (1) delay(1000); }
  esp_now_peer_info_t p = {};
  memcpy(p.peer_addr, BCAST, 6);
  p.channel = ESPNOW_CHANNEL;
  p.encrypt = false;
  esp_now_add_peer(&p);
  Serial.print("TAY CAM san sang. MAC: "); Serial.println(WiFi.macAddress());
  Serial.println("Lenh: M <L> <R> | S | 0 | L | F");
}

void loop() {
  if (Serial.available()) {
    String s = Serial.readStringUntil('\n'); s.trim();
    if (s.length()) {
      char k = toupper(s[0]);
      if (k == 'M') {
        int sp = s.indexOf(' ', 2);
        if (sp > 0) { curL = constrain(s.substring(2, sp).toInt(), -960, 960);
                      curR = constrain(s.substring(sp + 1).toInt(), -960, 960); curCmd = 0; }
      } else if (k == 'S') { curCmd = 1; curL = curR = 0; }
      else if (k == '0')   { curCmd = 2; curL = curR = 0; }
      else if (k == 'L')   { curCmd = 3; }
      else if (k == 'F')   { curCmd = 4; }
      Serial.printf("-> cmd=%u L=%d R=%d\n", curCmd, curL, curR);
    }
  }
  if (millis() - lastTx >= 50) { lastTx = millis(); sendNow(); }
}
