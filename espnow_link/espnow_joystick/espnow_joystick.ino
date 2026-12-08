// TAY CAM JOYSTICK ESP-NOW - DONG BO 100% VOI ROBO.ino (2x L298N, 4 BANH, PWM 8-BIT 0..225)
// Board tay cam: ESP32 DevKit (FQBN: esp32:esp32:esp32)
// Board robot  : ESP32-S3 chay ROBO.ino (WiFi AP "ROBOCON_4WD" kenh 1)
//
// QUY UOC driveTank(left, right) CUA ROBO.ino:
//   Tien      : left = +spd, right = +spd
//   Lui       : left = -spd, right = -spd
//   Quay Trai : left = -spd, right = +spd
//   Quay Phai : left = +spd, right = -spd
//   Dai PWM   : 8-bit 0..225 (MAX_SPEED=225, baseSpeed=145, TURN_MIN_PWM=115, TURN_MAX_PWM=185)
//
// CHAN NOI JOYSTICK (chi dung ADC1, KHONG dung ADC2 vi WiFi/ESP-NOW chiem ADC2):
//   VRx -> GPIO34 (ADC1_CH6)
//   VRy -> GPIO35 (ADC1_CH7)
//   SW  -> GPIO32 (nut nhan keo xuong GND, dung INPUT_PULLUP)
//   VCC -> 3V3    (TUYET DOI KHONG cap 5V vao ADC ESP32)
//   GND -> GND
//
// DIEU KHIEN:
//   - Day can Y: Tien / Lui | Day can X: Quay Trai / Phai (vung chet 18% de day thang L==R)
//   - Tha tay  : Gui L=0, R=0 (4 banh dung)
//   - Nhan giu SW: DUNG KHAN CAP (STATE_IDLE)
//   - Nhan dup SW: Bat/tat che do Do Line (STATE_LINE_FOLLOW); gat can de lay lai lai tay
//   - Serial (115200): IY (dao Y), IX (dao X), SW (doi truc X/Y), CAL (calib tam),
//                      M <L> <R>, S (dung), L (do line), W (bam tuong), J (joystick)

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#define PIN_VRX 34
#define PIN_VRY 35
#define PIN_SW  32

#define ESPNOW_CHANNEL   1

// Thong so PWM 8-bit dong bo 100% voi ROBO.ino
#define ROBOT_MIN_PWM    95      // nguong khoi dong L298N (8-bit)
#define ROBOT_DRIVE_PWM  185     // toc do toi da khi chay thang (ROBO.ino MAX_SPEED = 225)
#define ROBOT_TURN_PWM   135     // toc do toi da khi quay trai/phai tai cho (ha tu 185 xuong 135)
#define ROBOT_MAX_PWM    225     // MAX_SPEED cua ROBO.ino
#define TURN_MIX_GAIN    0.60f   // giam do nhay re khi dang chay thang/lui de om cua muot hon

#define DEADZONE_Y       0.30f
#define DEADZONE_X       0.30f

// Co cau hinh truc (chinh o day hoac thu nong qua Serial: IY / IX / SW)
static bool invertY = false;     // true neu day len ma xe lui
static bool invertX = true;      // da dao lai cho dung Trai <-> Phai theo xe anh
static bool swapXY  = false;     // true neu day len ma xe lai quay

// Goi tin 9 byte PHAI TRUNG KHOP struct EspNowCmd trong ROBO.ino
typedef struct __attribute__((packed)) {
  uint8_t magic;   // 0xA5
  uint8_t seq;
  uint8_t cmd;     // 0=driveTank(left,right), 1=STOP/IDLE, 2=LINE_FOLLOW, 3=WALL_FOLLOW
  int16_t left;    // -225..225
  int16_t right;   // -225..225
  uint8_t auxLed;  // 0=tat LED gan them, 1=chop LED gan them (GPIO 18 tren S3)
} EspNowCmd;

static const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static uint8_t  seq         = 0;
static int      centerX     = 2048;
static int      centerY     = 2048;
static uint32_t lastTxMs    = 0;
static uint32_t lastPrintMs = 0;

static bool     prevSwState   = false;
static uint32_t lastSwEdgeMs  = 0;
static bool     auxLedBlink   = false;

static uint8_t serialCmd = 255;  // 255 = dang dung joystick
static int16_t serL = 0, serR = 0;

static int avgRead(int pin) {
  long sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(pin);
  return (int)(sum / 16);
}

static void calibrateCenter() {
  delay(250);
  centerX = avgRead(PIN_VRX);
  centerY = avgRead(PIN_VRY);
  Serial.printf("[CAL] Tam joystick: X=%d, Y=%d\n", centerX, centerY);
  if (centerX < 1200 || centerX > 2900 || centerY < 1200 || centerY > 2900) {
    Serial.println("[CANH BAO] Tam lech lon! Kiem tra day VRx/VRy va nguon 3.3V.");
  }
}

static float normalizeAxis(int raw, int center, float deadzone) {
  float v = (raw >= center)
              ? (float)(raw - center) / (float)max(1, 4095 - center)
              : (float)(raw - center) / (float)max(1, center);
  v = constrain(v, -1.0f, 1.0f);
  if (fabsf(v) < deadzone) return 0.0f;
  return (v > 0.0f) ? (v - deadzone) / (1.0f - deadzone)
                    : (v + deadzone) / (1.0f - deadzone);
}

static int16_t mapToRobotPwm(float normVal, int maxPwm) {
  float mag = fabsf(normVal);
  if (mag < 0.05f) return 0;
  int pwm = ROBOT_MIN_PWM + (int)(mag * (float)(maxPwm - ROBOT_MIN_PWM));
  pwm = constrain(pwm, ROBOT_MIN_PWM, ROBOT_MAX_PWM);
  return (normVal > 0.0f) ? (int16_t)pwm : (int16_t)(-pwm);
}

static void sendPkt(uint8_t cmd, int16_t l, int16_t r) {
  EspNowCmd pkt = {0xA5, seq++, cmd, l, r, auxLedBlink ? (uint8_t)1 : (uint8_t)0};
  esp_now_send(BCAST, (const uint8_t*)&pkt, sizeof(pkt));
}

void setup() {
  Serial.begin(115200);
  delay(400);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_VRX, ADC_11db);
  analogSetPinAttenuation(PIN_VRY, ADC_11db);
  pinMode(PIN_SW, INPUT_PULLUP);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("[ESPNOW] init FAIL!");
    while (1) delay(1000);
  }

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BCAST, 6);
  peer.channel = ESPNOW_CHANNEL;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  Serial.println("=== TAY CAM JOYSTICK ROBOCON 4WD (2x L298N) ===");
  Serial.print("MAC tay cam: ");
  Serial.println(WiFi.macAddress());
  Serial.println("Giu yen can joystick de hieu chuan tam...");
  calibrateCenter();
  Serial.println("Lenh Serial: IY | IX | SW | CAL | M <L> <R> | S | L | W | J");
}

void loop() {
  if (Serial.available()) {
    String s = Serial.readStringUntil('\n');
    s.trim();
    String up = s;
    up.toUpperCase();
    if (up == "IY") {
      invertY = !invertY;
      Serial.printf("[CFG] invertY = %d\n", invertY ? 1 : 0);
    } else if (up == "IX") {
      invertX = !invertX;
      Serial.printf("[CFG] invertX = %d\n", invertX ? 1 : 0);
    } else if (up == "SW") {
      swapXY = !swapXY;
      Serial.printf("[CFG] swapXY = %d\n", swapXY ? 1 : 0);
    } else if (up == "CAL") {
      calibrateCenter();
    } else if (up.length()) {
      char k = up[0];
      if (k == 'M') {
        int sp = s.indexOf(' ', 2);
        if (sp > 0) {
          serL = constrain(s.substring(2, sp).toInt(), -ROBOT_MAX_PWM, ROBOT_MAX_PWM);
          serR = constrain(s.substring(sp + 1).toInt(), -ROBOT_MAX_PWM, ROBOT_MAX_PWM);
          serialCmd = 0;
        }
      } else if (k == 'S' || k == '0') { serialCmd = 1; serL = serR = 0; }
      else if (k == 'L')               { serialCmd = 2; }
      else if (k == 'W')               { serialCmd = 3; }
      else if (k == 'J')               { serialCmd = 255; }
      Serial.printf("[SER] cmd=%u L=%d R=%d\n", serialCmd, serL, serR);
    }
  }

  // Gui dinh ky 20 Hz (50 ms) — ROBO.ino failsafe 600 ms
  uint32_t now = millis();
  if (now - lastTxMs < 50) return;
  lastTxMs = now;

  int rawX = avgRead(PIN_VRX);
  int rawY = avgRead(PIN_VRY);
  float axX = normalizeAxis(rawX, centerX, DEADZONE_X);
  float axY = normalizeAxis(rawY, centerY, DEADZONE_Y);

  float turn = swapXY ? axY : axX;
  float fwd  = swapXY ? axX : axY;

  if (invertY) fwd  = -fwd;
  if (invertX) turn = -turn;

  // Bam nut giua SW de bat/tat chop den LED gan them tren xe (debounce 250 ms)
  bool swPressed = (digitalRead(PIN_SW) == LOW);
  if (swPressed && !prevSwState && (now - lastSwEdgeMs >= 250)) {
    lastSwEdgeMs = now;
    auxLedBlink = !auxLedBlink;
    Serial.printf("[SW] Den LED gan them -> %s\n", auxLedBlink ? "CHOP" : "TAT");
  }
  prevSwState = swPressed;

  bool stickMoved = (fwd != 0.0f || turn != 0.0f);
  if (stickMoved) {
    serialCmd = 255;
  }

  if (serialCmd != 255) {
    sendPkt(serialCmd, serL, serR);
  } else {
    // Khop 100% driveTank(left, right) cua ROBO.ino:
    //   Tien (fwd > 0) : L+, R+
    //   Phai (turn > 0): L+, R-
    //   Trai (turn < 0): L-, R+
    float mixTurn = (fwd != 0.0f) ? (turn * TURN_MIX_GAIN) : turn;
    float normL = constrain(fwd + mixTurn, -1.0f, 1.0f);
    float normR = constrain(fwd - mixTurn, -1.0f, 1.0f);
    int maxPwm = (fwd == 0.0f && turn != 0.0f) ? ROBOT_TURN_PWM : ROBOT_DRIVE_PWM;

    int16_t pwmL = mapToRobotPwm(normL, maxPwm);
    int16_t pwmR = mapToRobotPwm(normR, maxPwm);
    sendPkt(0, pwmL, pwmR);

    if (now - lastPrintMs >= 300) {
      lastPrintMs = now;
      Serial.printf("RAW(%4d,%4d) fwd=%+.2f turn=%+.2f -> L=%4d R=%4d | LED:%d\n",
                    rawX, rawY, fwd, turn, pwmL, pwmR, auxLedBlink ? 1 : 0);
    }
  }
}
