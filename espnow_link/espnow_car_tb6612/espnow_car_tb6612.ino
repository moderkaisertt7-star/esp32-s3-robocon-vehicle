// XE 2 BANH ESP32 DEVKIT + 1x TB6612FNG - DONG BO 100% VOI TAY CAM espnow_joystick.ino
// Board xe   : ESP32 DevKit (ESP32-D0WD-V3, FQBN: esp32:esp32:esp32)
// Tay cam    : espnow_joystick.ino (ESP-NOW kenh 1, goi tin 9 byte, PWM 8-bit -225..225)
// Driver     : 1x TB6612FNG (PWM 20 kHz, 8-bit) + 2 dong co DC (Trai = kenh A, Phai = kenh B)
//
// SO DO DAU DAY (DUNG THEO CODE CU HYBRID MAZE ROBOT v1.0 - ESP32-WROOM-32 -> TB6612FNG):
//   GPIO 26 -> PWMA   |  GPIO 19 -> AIN1  |  GPIO 18 -> AIN2  (Dong co Trai: AO1, AO2)
//   GPIO 5  -> PWMB   |  GPIO 15 -> BIN1  |  GPIO 2  -> BIN2  (Dong co Phai: BO1, BO2)
//   GPIO 23 -> STBY   (Keo HIGH khi chay, LOW khi dung/failsafe)
//   Can bang 2 banh: TRIM_L_PCT = 100, TRIM_R_PCT = 95
//
// DEN LED PHU (bam nut giua SW tren joystick de bat/tat chop):
//   GPIO 25 -> Chan trong cho LED gan them (GPIO 25 -> tro 220-330 Ohm -> LED(+) -> LED(-) -> GND)

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// ================= 1. CHAN PHAN CUNG (THEO DUNG CODE CU) =================
#define PIN_PWMA  26
#define PIN_AIN1  19
#define PIN_AIN2  18

#define PIN_PWMB  5
#define PIN_BIN1  15
#define PIN_BIN2  2

#define PIN_STBY  23

#define PIN_EXT_LED 25   // Chan trong (khong trung TB6612, HC-SR04, TCRT5000L)

// Can bang toc do 2 banh theo code cu
#define TRIM_L_PCT 100
#define TRIM_R_PCT 95

// ================= 2. CAU HINH DONG CO & ESP-NOW =================
#define ESPNOW_CHANNEL   1
#define PWM_FREQ_HZ      20000   // 20 kHz em ai cho MOSFET cua TB6612FNG
#define PWM_RES_BITS     8       // 0..255 (khop thang -225..225 cua tay cam)
#define MAX_SPEED        225
#define FAILSAFE_MS      600     // Mat tin qua 600 ms -> tu ngat dong co

// Doi thanh true neu banh quay nguoc chieu (hoac dao 2 day dong co tai AO1/AO2, BO1/BO2)
static bool invertLeft  = false;
static bool invertRight = false;
static bool swapMotors  = false;

// Goi tin 9 byte PHAI TRUNG KHOP struct EspNowCmd trong espnow_joystick.ino
typedef struct __attribute__((packed)) {
  uint8_t magic;   // 0xA5
  uint8_t seq;
  uint8_t cmd;     // 0=driveTank(left,right), 1=STOP/IDLE, 2=LINE, 3=WALL
  int16_t left;    // -225..225
  int16_t right;   // -225..225
  uint8_t auxLed;  // 0=tat LED phu, 1=chop LED phu
} EspNowCmd;

static volatile bool enHasNew = false;
static EspNowCmd     enPkt;
static uint32_t      enLastRxMs = 0;
static bool          enActive = false;
static bool          extLedBlink = false;
static bool          ledPhase = false;
static uint32_t      lastLedMs = 0;
static uint32_t      lastPrintMs = 0;

// ================= 3. DIEU KHIEN TB6612FNG =================
static void setChannel(int in1, int in2, int pwmPin, int spd) {
  spd = constrain(spd, -MAX_SPEED, MAX_SPEED);
  if (spd > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    ledcWrite(pwmPin, spd);
  } else if (spd < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    ledcWrite(pwmPin, -spd);
  } else {
    // Short-brake nhe hoac coast: LOW/LOW = coast, PWM = 0
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    ledcWrite(pwmPin, 0);
  }
}

static void stopMotors() {
  setChannel(PIN_AIN1, PIN_AIN2, PIN_PWMA, 0);
  setChannel(PIN_BIN1, PIN_BIN2, PIN_PWMB, 0);
  digitalWrite(PIN_STBY, LOW);
}

static void driveTank(int leftSpd, int rightSpd) {
  leftSpd  = constrain(leftSpd,  -MAX_SPEED, MAX_SPEED);
  rightSpd = constrain(rightSpd, -MAX_SPEED, MAX_SPEED);

  if (leftSpd == 0 && rightSpd == 0) {
    stopMotors();
    return;
  }

  int cmdA = swapMotors ? rightSpd : leftSpd;
  int cmdB = swapMotors ? leftSpd  : rightSpd;
  if (invertLeft)  cmdA = -cmdA;
  if (invertRight) cmdB = -cmdB;
  cmdA = (cmdA * TRIM_L_PCT) / 100;
  cmdB = (cmdB * TRIM_R_PCT) / 100;

  digitalWrite(PIN_STBY, HIGH);
  setChannel(PIN_AIN1, PIN_AIN2, PIN_PWMA, cmdA);
  setChannel(PIN_BIN1, PIN_BIN2, PIN_PWMB, cmdB);
}

// ================= 4. CALLBACK ESP-NOW (ESP32 Core 3.x) =================
static void onEspNowRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  (void)info;
  if (len != (int)sizeof(EspNowCmd)) return;
  EspNowCmd tmp;
  memcpy(&tmp, data, sizeof(tmp));
  if (tmp.magic != 0xA5) return;
  enPkt = tmp;
  enHasNew = true;
}

static void setupEspNow() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("[ESPNOW] Khoi tao THAT BAI!");
    return;
  }
  esp_now_register_recv_cb(onEspNowRecv);
  Serial.printf("[ESPNOW] San sang (kenh %d), MAC xe: %s\n",
                ESPNOW_CHANNEL, WiFi.macAddress().c_str());
}

static void updateAuxLed() {
  if (!extLedBlink) {
    if (ledPhase) {
      ledPhase = false;
      digitalWrite(PIN_EXT_LED, LOW);
    }
    return;
  }
  uint32_t now = millis();
  if (now - lastLedMs >= 120) {
    lastLedMs = now;
    ledPhase = !ledPhase;
    digitalWrite(PIN_EXT_LED, ledPhase ? HIGH : LOW);
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  pinMode(PIN_EXT_LED, OUTPUT);

  digitalWrite(PIN_STBY, LOW);
  digitalWrite(PIN_EXT_LED, LOW);

  ledcAttach(PIN_PWMA, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttach(PIN_PWMB, PWM_FREQ_HZ, PWM_RES_BITS);
  stopMotors();

  Serial.println("=== XE 2WD ESP32 + TB6612FNG (ESP-NOW JOYSTICK) ===");
  setupEspNow();
  Serial.println("Lenh Serial test: IL (dao Trai) | IR (dao Phai) | SWAP (doi A/B) | S (dung)");
}

void loop() {
  // Lenh debug nhanh qua Serial neu can dao chieu banh
  if (Serial.available()) {
    String s = Serial.readStringUntil('\n');
    s.trim();
    s.toUpperCase();
    if (s == "IL")        { invertLeft  = !invertLeft;  Serial.printf("[CFG] invertLeft=%d\n", invertLeft); }
    else if (s == "IR")   { invertRight = !invertRight; Serial.printf("[CFG] invertRight=%d\n", invertRight); }
    else if (s == "SWAP") { swapMotors  = !swapMotors;  Serial.printf("[CFG] swapMotors=%d\n", swapMotors); }
    else if (s == "S")    { stopMotors(); Serial.println("[CMD] STOP"); }
  }

  uint32_t now = millis();

  if (enHasNew) {
    noInterrupts();
    EspNowCmd p = enPkt;
    enHasNew = false;
    interrupts();

    enLastRxMs = now;
    enActive = true;
    extLedBlink = (p.auxLed != 0);

    if (p.cmd == 0) {
      driveTank(p.left, p.right);
    } else {
      stopMotors();
    }

    if (now - lastPrintMs >= 300) {
      lastPrintMs = now;
      Serial.printf("[RX] seq=%3u cmd=%u L=%4d R=%4d LED=%u\n",
                    p.seq, p.cmd, p.left, p.right, p.auxLed);
    }
  }

  // Failsafe: mat song qua 600 ms -> dung xe
  if (enActive && (now - enLastRxMs > FAILSAFE_MS)) {
    enActive = false;
    stopMotors();
    Serial.println("[FAILSAFE] Mat tin hieu ESP-NOW -> DUNG XE");
  }

  updateAuxLed();
}
