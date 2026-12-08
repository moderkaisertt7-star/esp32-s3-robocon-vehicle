/**
 * ============================================================================
 * FIRMWARE TOI UU CHO PHUONG AN 4 (4WD SIEU GON): ESP32-S3 + TB6612FNG + MPU6050
 * (BAN FIX CHUAN ARDUINO IDE 2.x + CORE ESP32 3.3.3 + DUAL USB/UART SERIAL)
 * ============================================================================
 * Thiet ke & Ban giao ky thuat:
 *   - Phan cung (Phuong an 4):
 *       1. MCU: ESP32-S3 N16R8 (16MB Flash, 8MB OPI PSRAM) tren Board mo rong 44 chan
 *       2. Driver: 1x TB6612FNG (VM = 5.50V tu Buck TENSTAR ROBOT, VCC = 3.3V)
 *       3. Dong co: 4x Dong co choi than 5V
 *            + Kenh A (AO1, AO2): 2 dong co 5V Ve Trai mac song song (~5.05V)
 *            + Kenh B (BO1, BO2): 2 dong co 5V Ve Phai mac song song (~5.05V)
 *       4. Cam bien goc: 1x MPU6050 giao tiep I2C truc tiep (3.3V)
 *       5. Nguon: Pin 4S 16.4V -> Buck TENSTAR (5.50V) cho VM; Nguon phu 5V cho ESP32-S3
 *
 *   - So do cam chan tren De mo rong 44 chan (100% GPIO an toan):
 *       + MPU6050 : VCC -> Hang V (3.3V), GND -> Hang G, SDA -> GPIO 8, SCL -> GPIO 9
 *       + TB6612 A: PWMA -> GPIO 4, AIN1 -> GPIO 5, AIN2 -> GPIO 6 (2 banh Trai)
 *       + TB6612 B: PWMB -> GPIO 17, BIN1 -> GPIO 15, BIN2 -> GPIO 16 (2 banh Phai)
 *       + TB6612  : STBY -> GPIO 7, VCC -> Hang V (3.3V), GND -> Hang G
 *
 *   - Cach chon Board trong Arduino IDE 2.x de khong bi loi "exit status 1":
 *       + Tools -> Board -> esp32 -> "ESP32S3 Dev Module"
 *         (KHONG de "ESP32 Family Device" do Arduino IDE tu nhan dien tren COM5)
 *       + Tools -> Port -> COM5
 *       + Tools -> USB CDC On Boot -> "Enabled"
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#if defined(SOC_USB_SERIAL_JTAG_SUPPORTED) && SOC_USB_SERIAL_JTAG_SUPPORTED
#include "HWCDC.h"
#endif

// ===================== 0. KHAI BAO KIEU & PROTOTYPE TUONG MINH =====================
// Đặt enum và toàn bộ prototype lên đầu file để bộ tiền xử lý Arduino IDE (.ino)
// không bao giờ chèn prototype sai vị trí gây lỗi "Compilation error: exit status 1"
enum ControlMode {
    MODE_STANDBY = 0,     // Ngắt cầu H (STBY = LOW)
    MODE_SHORT_BRAKE,     // Phanh điện từ khóa cứng 4 bánh (IN1=HIGH, IN2=HIGH)
    MODE_PID_FORWARD,     // Tiến thẳng khóa góc Yaw bằng PID
    MODE_PID_BACKWARD,    // Lùi thẳng khóa góc Yaw bằng PID
    MODE_PID_TURN,        // Xoay tại chỗ tới góc targetYawDeg rồi tự động Short Brake
    MODE_MANUAL_PWM       // Điều khiển trực tiếp xung PWM 2 vế
};

bool mpuWriteReg(uint8_t reg, uint8_t val);
bool mpuReadBytes(uint8_t reg, uint8_t *buf, uint8_t len);
bool initMPU6050();
void calibrateGyroBias(uint16_t samples = 300);
bool updateYawFromMPU(float dtSec);
void initTB6612();
void writePwmDuty(uint8_t pin, uint8_t ch, uint32_t duty);
int  stepChannelSafe(int currentVal, int targetVal, uint32_t &revLockUntil,
                     uint8_t pinIn1, uint8_t pinIn2, uint8_t pinPwm, uint8_t ledcCh);
void applyHardwareBrake();
void applyHardwareStandby();
void setMode(ControlMode newMode, float newTargetYaw = 0.0f);
void runControlLoop200Hz(float dtSec);
void printSerialHelp();
void processSerialCommand(String line);
const char* modeName(ControlMode m);
void sendStatusJson();
void setupWebServer();

// ===================== 0B. DUAL SERIAL (TUONG THICH CA CONG USB COM5 VA UART0) =====================
#if defined(SOC_USB_SERIAL_JTAG_SUPPORTED) && SOC_USB_SERIAL_JTAG_SUPPORTED && (!defined(ARDUINO_USB_CDC_ON_BOOT) || (ARDUINO_USB_CDC_ON_BOOT == 0))
static HWCDC UsbJtagPort;
#endif

class DualSerialLogger : public Print {
public:
    void begin(unsigned long baud) {
        Serial.begin(baud);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && (ARDUINO_USB_CDC_ON_BOOT > 0)
        Serial0.begin(baud);
#elif defined(SOC_USB_SERIAL_JTAG_SUPPORTED) && SOC_USB_SERIAL_JTAG_SUPPORTED
        UsbJtagPort.begin(baud);
#endif
    }

    size_t write(uint8_t c) override {
        Serial.write(c);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && (ARDUINO_USB_CDC_ON_BOOT > 0)
        Serial0.write(c);
#elif defined(SOC_USB_SERIAL_JTAG_SUPPORTED) && SOC_USB_SERIAL_JTAG_SUPPORTED
        UsbJtagPort.write(c);
#endif
        return 1;
    }

    size_t write(const uint8_t *buffer, size_t size) override {
        Serial.write(buffer, size);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && (ARDUINO_USB_CDC_ON_BOOT > 0)
        Serial0.write(buffer, size);
#elif defined(SOC_USB_SERIAL_JTAG_SUPPORTED) && SOC_USB_SERIAL_JTAG_SUPPORTED
        UsbJtagPort.write(buffer, size);
#endif
        return size;
    }
};

static DualSerialLogger LogPort;

// ===================== 1. DINH NGHIA CHAN GPIO (PA4 CHUAN DE 44 CHAN) =====================
#define PIN_I2C_SDA       8
#define PIN_I2C_SCL       9

// Kênh A TB6612FNG -> 2 Động cơ 5V Vế Trái (Mắc song song)
#define PIN_PWMA          4
#define PIN_AIN1          5
#define PIN_AIN2          6

// Chân kích hoạt tầng công suất TB6612FNG
#define PIN_STBY          7

// Kênh B TB6612FNG -> 2 Động cơ 5V Vế Phải (Mắc song song)
#define PIN_BIN1          15
#define PIN_BIN2          16
#define PIN_PWMB          17

// ===================== 2. CAU HINH PWM & BAO VE DONG DIEN TB6612FNG =====================
#define PWM_FREQ_HZ       20000   // 20 kHz: Không kêu rít cuộn dây, giảm dòng ripple
#define PWM_RES_BITS      10      // 10-bit: Dải giá trị 0..1023
#define PWM_MAX_DUTY      1023

#define CH_LEDC_A         0
#define CH_LEDC_B         1

// Giới hạn an toàn điện học cho 2 motor 5V mắc song song / kênh (VM = 5.50V)
int   MAX_SAFE_PWM        = 960;  // ~94% duty (~5.0V hiệu dụng trên motor, bảo vệ nhiệt MOSFET)
int   MIN_DEADZONE_PWM    = 170;  // Ngưỡng thắng ma sát tĩnh 4 bánh 4WD
int   SLEW_STEP_PER_5MS   = 28;   // Soft-start: ~180 ms từ 0 -> 100%, giữ I_peak < 1.5A/kênh
const uint32_t REV_DEADTIME_MS = 60; // Thời gian trễ triệt tiêu Back-EMF khi đảo chiều quay

// ===================== 3. CAU HINH WI-FI WEB DASHBOARD =====================
const char* WIFI_AP_SSID  = "ROBOCON_PA4_S3";
const char* WIFI_AP_PASS  = "12345678";
WebServer server(80);

// ===================== 4. BIEN TRANG THAI MPU6050 & DIEU KHIEN PID =====================
uint8_t mpuAddr           = 0x68;
bool    mpuOnline         = false;
uint8_t imuFailCount      = 0;

float   yawDeg            = 0.0f;     // Góc hướng đầu xe tích phân (độ, +: lệch Trái / CCW)
float   gyroZDps          = 0.0f;     // Vận tốc góc trục Z (độ/giây)
float   prevGyroZDps      = 0.0f;
float   gyroZBiasRaw      = 0.0f;     // Sai số điểm không của Gyro Z
uint32_t lastControlUs    = 0;

// Thông số PID Giữ Hướng & Xoay Góc (có thể chỉnh nóng qua Web hoặc Serial)
float   kpYaw             = 14.5f;
float   kiYaw             = 0.15f;
float   kdYaw             = 4.2f;

int     baseCruisePwm     = 580;      // Tốc độ chạy thẳng mặc định (0..1023)
int     maxTurnPwm        = 520;      // Tốc độ xoay tại chỗ tối đa (4WD Skid-Steer)
float   trimLeft          = 1.00f;    // Hệ số cân bằng cơ khí Vế Trái (0.80 .. 1.20)
float   trimRight         = 1.00f;    // Hệ số cân bằng cơ khí Vế Phải (0.80 .. 1.20)

float   targetYawDeg      = 0.0f;
float   pidIntegral       = 0.0f;
float   prevYawErr        = 0.0f;
uint32_t turnSettledMs    = 0;

ControlMode currentMode   = MODE_STANDBY;

// Biến trạng thái bộ điều khiển động cơ có Soft-Start & Reversal Protection
int      targetPwmL       = 0;
int      targetPwmR       = 0;
int      actualPwmL       = 0;
int      actualPwmR       = 0;
int      manualCmdL       = 0;
int      manualCmdR       = 0;
uint32_t revLockUntilL    = 0;
uint32_t revLockUntilR    = 0;

// ===================== 5. GIAO TIEP THANH GHI MPU6050 (0 THU VIEN NGOAI) =====================
bool mpuWriteReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(mpuAddr);
    Wire.write(reg);
    Wire.write(val);
    return (Wire.endTransmission(true) == 0);
}

bool mpuReadBytes(uint8_t reg, uint8_t *buf, uint8_t len) {
    Wire.beginTransmission(mpuAddr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    uint8_t got = Wire.requestFrom(mpuAddr, len, (uint8_t)true);
    if (got != len) return false;
    for (uint8_t i = 0; i < len; i++) {
        buf[i] = Wire.read();
    }
    return true;
}

bool initMPU6050() {
    const uint8_t candidates[2] = {0x68, 0x69};
    mpuOnline = false;
    for (int i = 0; i < 2; i++) {
        Wire.beginTransmission(candidates[i]);
        if (Wire.endTransmission(true) == 0) {
            mpuAddr = candidates[i];
            mpuOnline = true;
            break;
        }
    }
    if (!mpuOnline) {
        LogPort.println("[LOI] Khong tim thay MPU6050 tren GPIO 8 (SDA) / GPIO 9 (SCL)!");
        return false;
    }

    // 1. Đánh thức MPU6050, chọn xung nhịp PLL với Gyro Z (thanh ghi PWR_MGMT_1 = 0x6B)
    mpuWriteReg(0x6B, 0x03);
    delay(15);
    // 2. Bật bộ lọc thông thấp phần cứng DLPF = 21 Hz (thanh ghi CONFIG = 0x1A -> giá trị 0x04)
    mpuWriteReg(0x1A, 0x04);
    // 3. Đặt tần số lấy mẫu 200 Hz: SMPLRT_DIV (0x19) = (1000Hz / 200Hz) - 1 = 4
    mpuWriteReg(0x19, 0x04);
    // 4. Đặt thang đo Gyro +-500 deg/s (GYRO_CONFIG = 0x1B -> 0x08, độ nhạy 65.5 LSB/(deg/s))
    mpuWriteReg(0x1B, 0x08);

    LogPort.printf("[OK] MPU6050 san sang tai dia chi 0x%02X (DLPF=21Hz, Range=+-500dps)\n", mpuAddr);
    return true;
}

void calibrateGyroBias(uint16_t samples) {
    if (!mpuOnline && !initMPU6050()) return;
    LogPort.println("[CALIB] Giu xe dung yen de hieu chuan diem khong MPU6050...");
    double sumRaw = 0.0;
    uint16_t valid = 0;
    uint8_t buf[2];

    for (uint16_t i = 0; i < samples; i++) {
        if (mpuReadBytes(0x47, buf, 2)) {
            int16_t rawGz = (int16_t)((buf[0] << 8) | buf[1]);
            sumRaw += rawGz;
            valid++;
        }
        delay(3);
    }
    if (valid > 0) {
        gyroZBiasRaw = (float)(sumRaw / valid);
    }
    yawDeg = 0.0f;
    targetYawDeg = 0.0f;
    prevGyroZDps = 0.0f;
    pidIntegral = 0.0f;
    prevYawErr = 0.0f;
    lastControlUs = micros();
    LogPort.printf("[OK] Gyro Z Bias = %.2f LSB | Goc Yaw = 0.00 deg\n", gyroZBiasRaw);
}

bool updateYawFromMPU(float dtSec) {
    if (!mpuOnline) return false;
    uint8_t buf[2];
    if (!mpuReadBytes(0x47, buf, 2)) {
        imuFailCount++;
        if (imuFailCount > 10) {
            if (currentMode == MODE_PID_FORWARD || currentMode == MODE_PID_BACKWARD || currentMode == MODE_PID_TURN) {
                currentMode = MODE_SHORT_BRAKE;
                LogPort.println("[BAO VE] Mat tin hieu I2C MPU6050 -> Kich hoat Short Brake!");
            }
        }
        return false;
    }
    imuFailCount = 0;
    int16_t rawGz = (int16_t)((buf[0] << 8) | buf[1]);
    float rateDps = ((float)rawGz - gyroZBiasRaw) / 65.5f;

    if (fabsf(rateDps) < 0.18f) {
        rateDps = 0.0f;
    }
    gyroZDps = rateDps;

    yawDeg += 0.5f * (prevGyroZDps + gyroZDps) * dtSec;
    prevGyroZDps = gyroZDps;
    return true;
}

// ===================== 6. TANG CONG SUAT TB6612FNG CO BAO VE DONG DIEN =====================
void initTB6612() {
    pinMode(PIN_AIN1, OUTPUT);
    pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_BIN1, OUTPUT);
    pinMode(PIN_BIN2, OUTPUT);
    pinMode(PIN_STBY, OUTPUT);

    digitalWrite(PIN_STBY, LOW);
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, LOW);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttach(PIN_PWMA, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttach(PIN_PWMB, PWM_FREQ_HZ, PWM_RES_BITS);
#else
    ledcSetup(CH_LEDC_A, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcSetup(CH_LEDC_B, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttachPin(PIN_PWMA, CH_LEDC_A);
    ledcAttachPin(PIN_PWMB, CH_LEDC_B);
#endif
}

void writePwmDuty(uint8_t pin, uint8_t ch, uint32_t duty) {
    duty = constrain(duty, 0, PWM_MAX_DUTY);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    (void)ch;
    ledcWrite(pin, duty);
#else
    (void)pin;
    ledcWrite(ch, duty);
#endif
}

int stepChannelSafe(int currentVal, int targetVal, uint32_t &revLockUntil,
                    uint8_t pinIn1, uint8_t pinIn2, uint8_t pinPwm, uint8_t ledcCh) {
    uint32_t nowMs = millis();

    if (nowMs < revLockUntil) {
        digitalWrite(pinIn1, LOW);
        digitalWrite(pinIn2, LOW);
        writePwmDuty(pinPwm, ledcCh, 0);
        return 0;
    }

    if ((currentVal > 0 && targetVal < 0) || (currentVal < 0 && targetVal > 0)) {
        if (abs(currentVal) <= SLEW_STEP_PER_5MS * 2) {
            revLockUntil = nowMs + REV_DEADTIME_MS;
            digitalWrite(pinIn1, LOW);
            digitalWrite(pinIn2, LOW);
            writePwmDuty(pinPwm, ledcCh, 0);
            return 0;
        }
        targetVal = 0;
    }

    int nextVal = currentVal;
    int diff = targetVal - currentVal;
    if (abs(diff) <= SLEW_STEP_PER_5MS) {
        nextVal = targetVal;
    } else {
        nextVal += (diff > 0) ? SLEW_STEP_PER_5MS : -SLEW_STEP_PER_5MS;
    }

    nextVal = constrain(nextVal, -MAX_SAFE_PWM, MAX_SAFE_PWM);

    if (nextVal == 0) {
        digitalWrite(pinIn1, LOW);
        digitalWrite(pinIn2, LOW);
        writePwmDuty(pinPwm, ledcCh, 0);
    } else if (nextVal > 0) {
        uint32_t duty = (abs(nextVal) < MIN_DEADZONE_PWM) ? MIN_DEADZONE_PWM : nextVal;
        digitalWrite(pinIn1, HIGH);
        digitalWrite(pinIn2, LOW);
        writePwmDuty(pinPwm, ledcCh, duty);
    } else {
        uint32_t duty = (abs(nextVal) < MIN_DEADZONE_PWM) ? MIN_DEADZONE_PWM : -nextVal;
        digitalWrite(pinIn1, LOW);
        digitalWrite(pinIn2, HIGH);
        writePwmDuty(pinPwm, ledcCh, duty);
    }
    return nextVal;
}

void applyHardwareBrake() {
    digitalWrite(PIN_STBY, HIGH);
    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, HIGH);
    digitalWrite(PIN_BIN1, HIGH);
    digitalWrite(PIN_BIN2, HIGH);
    writePwmDuty(PIN_PWMA, CH_LEDC_A, 0);
    writePwmDuty(PIN_PWMB, CH_LEDC_B, 0);
    actualPwmL = 0;
    actualPwmR = 0;
    targetPwmL = 0;
    targetPwmR = 0;
}

void applyHardwareStandby() {
    digitalWrite(PIN_STBY, LOW);
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, LOW);
    writePwmDuty(PIN_PWMA, CH_LEDC_A, 0);
    writePwmDuty(PIN_PWMB, CH_LEDC_B, 0);
    actualPwmL = 0;
    actualPwmR = 0;
    targetPwmL = 0;
    targetPwmR = 0;
}

// ===================== 7. BO DIEU KHIEN PID GIU HUONG & XOAY GOC 4WD =====================
void setMode(ControlMode newMode, float newTargetYaw) {
    pidIntegral = 0.0f;
    prevYawErr = 0.0f;
    turnSettledMs = 0;
    currentMode = newMode;
    if (newMode == MODE_PID_FORWARD || newMode == MODE_PID_BACKWARD || newMode == MODE_PID_TURN) {
        targetYawDeg = newTargetYaw;
    }
}

void runControlLoop200Hz(float dtSec) {
    updateYawFromMPU(dtSec);

    if (currentMode == MODE_STANDBY) {
        applyHardwareStandby();
        return;
    }
    if (currentMode == MODE_SHORT_BRAKE) {
        applyHardwareBrake();
        return;
    }

    digitalWrite(PIN_STBY, HIGH);

    if (currentMode == MODE_MANUAL_PWM) {
        targetPwmL = (int)(manualCmdL * trimLeft);
        targetPwmR = (int)(manualCmdR * trimRight);
    } else {
        float yawErr = targetYawDeg - yawDeg;
        pidIntegral = constrain(pidIntegral + yawErr * dtSec, -35.0f, 35.0f);
        float pidOut = (kpYaw * yawErr) + (kiYaw * pidIntegral) - (kdYaw * gyroZDps);

        if (currentMode == MODE_PID_FORWARD) {
            int cmdL = baseCruisePwm - (int)pidOut;
            int cmdR = baseCruisePwm + (int)pidOut;
            targetPwmL = (int)(cmdL * trimLeft);
            targetPwmR = (int)(cmdR * trimRight);
        } else if (currentMode == MODE_PID_BACKWARD) {
            int cmdL = -baseCruisePwm - (int)pidOut;
            int cmdR = -baseCruisePwm + (int)pidOut;
            targetPwmL = (int)(cmdL * trimLeft);
            targetPwmR = (int)(cmdR * trimRight);
        } else if (currentMode == MODE_PID_TURN) {
            if (fabsf(yawErr) <= 1.2f && fabsf(gyroZDps) <= 8.0f) {
                if (turnSettledMs == 0) turnSettledMs = millis();
                if (millis() - turnSettledMs >= 60) {
                    applyHardwareBrake();
                    currentMode = MODE_SHORT_BRAKE;
                    LogPort.printf("[OK] Da xoay xong! Goc Yaw = %.2f deg (Muc tieu: %.2f deg)\n", yawDeg, targetYawDeg);
                    return;
                }
            } else {
                turnSettledMs = 0;
            }
            int turnCmd = constrain((int)(pidOut * 1.35f), -maxTurnPwm, maxTurnPwm);
            targetPwmL = (int)(-turnCmd * trimLeft);
            targetPwmR = (int)(+turnCmd * trimRight);
        }
    }

    actualPwmL = stepChannelSafe(actualPwmL, targetPwmL, revLockUntilL,
                                 PIN_AIN1, PIN_AIN2, PIN_PWMA, CH_LEDC_A);
    actualPwmR = stepChannelSafe(actualPwmR, targetPwmR, revLockUntilR,
                                 PIN_BIN1, PIN_BIN2, PIN_PWMB, CH_LEDC_B);
}

// ===================== 8. GIAO DIEN LENH SERIAL MONITOR (TIEN LOI KHI CAM CAP USB) =====================
void printSerialHelp() {
    LogPort.println("\n================ BANG LENH DIEU KHIEN NHANH (PA4 4WD) ================");
    LogPort.println("  F              : Chay TIEN giu thang huong hien tai (PID Yaw-Lock)");
    LogPort.println("  B              : Chay LUI giu thang huong hien tai (PID Yaw-Lock)");
    LogPort.println("  L              : Xoay TRAI 90 do tai cho roi phanh Short Brake");
    LogPort.println("  R              : Xoay PHAI 90 do tai cho roi phanh Short Brake");
    LogPort.println("  T <goc>        : Xoay toi goc tuyet doi <goc> do (vd: T 45 hoac T -180)");
    LogPort.println("  M <pwmL> <pwmR>: Dieu khien truc tiep 2 ve (-960..960, vd: M 500 500)");
    LogPort.println("  S              : Phanh dien tu SHORT BRAKE (khoa 4 banh tuc thi)");
    LogPort.println("  0              : Ngat cau H STANDBY (STBY = LOW)");
    LogPort.println("  Z              : Reset goc Yaw ve 0.0 do");
    LogPort.println("  C              : Hieu chuan lai Gyro Z Bias (giu xe dung yen)");
    LogPort.println("  V <pwm>        : Dat toc do chay co ban (200..960, vd: V 620)");
    LogPort.println("  P <kp> <ki> <kd>: Chinh thong so PID nong (vd: P 15.0 0.2 4.5)");
    LogPort.println("======================================================================");
}

void processSerialCommand(String line) {
    line.trim();
    if (line.length() == 0) return;
    char cmd = toupper(line.charAt(0));
    String arg = line.substring(1);
    arg.trim();

    switch (cmd) {
        case 'F':
            setMode(MODE_PID_FORWARD, yawDeg);
            LogPort.printf(">>> [TIEN PID] Khoa goc Yaw = %.2f deg | Speed = %d\n", targetYawDeg, baseCruisePwm);
            break;
        case 'B':
            setMode(MODE_PID_BACKWARD, yawDeg);
            LogPort.printf(">>> [LUI PID] Khoa goc Yaw = %.2f deg | Speed = %d\n", targetYawDeg, baseCruisePwm);
            break;
        case 'L':
            setMode(MODE_PID_TURN, yawDeg + 90.0f);
            LogPort.printf(">>> [XOAY TRAI 90] Muc tieu Yaw = %.2f deg\n", targetYawDeg);
            break;
        case 'R':
            setMode(MODE_PID_TURN, yawDeg - 90.0f);
            LogPort.printf(">>> [XOAY PHAI 90] Muc tieu Yaw = %.2f deg\n", targetYawDeg);
            break;
        case 'T': {
            float angle = arg.toFloat();
            setMode(MODE_PID_TURN, angle);
            LogPort.printf(">>> [XOAY GOC] Muc tieu Yaw = %.2f deg\n", targetYawDeg);
            break;
        }
        case 'M': {
            int sp = arg.indexOf(' ');
            if (sp > 0) {
                manualCmdL = arg.substring(0, sp).toInt();
                manualCmdR = arg.substring(sp + 1).toInt();
                setMode(MODE_MANUAL_PWM);
                LogPort.printf(">>> [MANUAL PWM] Trai = %d | Phai = %d\n", manualCmdL, manualCmdR);
            }
            break;
        }
        case 'S':
            setMode(MODE_SHORT_BRAKE);
            LogPort.println(">>> [SHORT BRAKE] Khoa phanh dien tu 4 banh!");
            break;
        case '0':
            setMode(MODE_STANDBY);
            LogPort.println(">>> [STANDBY] Da ngat tang cong suat TB6612FNG (STBY=LOW).");
            break;
        case 'Z':
            yawDeg = 0.0f;
            targetYawDeg = 0.0f;
            LogPort.println(">>> [ZERO YAW] Da dat lai Yaw = 0.00 deg.");
            break;
        case 'C':
            setMode(MODE_STANDBY);
            calibrateGyroBias(300);
            break;
        case 'V':
            baseCruisePwm = constrain(arg.toInt(), 200, MAX_SAFE_PWM);
            LogPort.printf(">>> [SPEED] Toc do chay = %d / 1023\n", baseCruisePwm);
            break;
        case 'P': {
            float kp, ki, kd;
            if (sscanf(arg.c_str(), "%f %f %f", &kp, &ki, &kd) == 3) {
                kpYaw = kp; kiYaw = ki; kdYaw = kd;
                LogPort.printf(">>> [PID] Kp=%.2f | Ki=%.2f | Kd=%.2f\n", kpYaw, kiYaw, kdYaw);
            }
            break;
        }
        case '?':
        case 'H':
            printSerialHelp();
            break;
        default:
            LogPort.println("[?] Lenh khong hop le. Go '?' de xem bang lenh.");
            break;
    }
}

// ===================== 9. GIAO DIEN WEB DASHBOARD (192.168.4.1) =====================
const char WEB_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>ROBOCON PA4 - ESP32-S3 4WD Controller</title>
<style>
  body{font-family:system-ui,-apple-system,sans-serif;background:#0f172a;color:#f8fafc;margin:0;padding:12px;text-align:center}
  h2{margin:4px 0;color:#38bdf8;font-size:1.25rem}
  .sub{font-size:0.8rem;color:#94a3b8;margin-bottom:10px}
  .grid{display:grid;grid-template-columns:repeat(2,1fr);gap:8px;max-width:480px;margin:0 auto 12px}
  .card{background:#1e293b;border:1px solid #334155;border-radius:10px;padding:10px}
  .lbl{font-size:0.75rem;color:#94a3b8}
  .val{font-size:1.35rem;font-weight:700;color:#22c55e;margin-top:2px}
  .btns{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;max-width:480px;margin:0 auto 12px}
  button{background:#2563eb;color:#fff;border:none;border-radius:10px;padding:14px 8px;font-size:0.95rem;font-weight:700;cursor:pointer}
  button.warn{background:#dc2626}
  button.sec{background:#475569}
  button.ok{background:#16a34a}
  .sliders{max-width:480px;margin:0 auto;background:#1e293b;border-radius:10px;padding:12px;text-align:left}
  .row{margin-bottom:8px;font-size:0.85rem}
  input[type=range]{width:100%}
</style>
</head>
<body>
  <h2>ROBOCON PA4 - 4WD TB6612FNG</h2>
  <div class="sub">VM = 5.50V (~5.05V Motor) | Soft-Start & Short-Brake Active</div>
  <div class="grid">
    <div class="card"><div class="lbl">Góc Yaw (MPU6050)</div><div class="val" id="yaw">0.0°</div></div>
    <div class="card"><div class="lbl">Góc Đích (Target)</div><div class="val" id="tyaw">0.0°</div></div>
    <div class="card"><div class="lbl">PWM Trái / Phải</div><div class="val" id="pwm">0 / 0</div></div>
    <div class="card"><div class="lbl">Chế Độ Cầu H</div><div class="val" id="mode">STANDBY</div></div>
  </div>
  <div class="btns">
    <button class="sec" onclick="cmd('turn_l45')">Trái 45°</button>
    <button class="ok" onclick="cmd('fwd')">TIẾN (PID)</button>
    <button class="sec" onclick="cmd('turn_r45')">Phải 45°</button>
    <button onclick="cmd('turn_l90')">Quay Trái 90°</button>
    <button class="warn" onclick="cmd('brake')">PHANH (BRAKE)</button>
    <button onclick="cmd('turn_r90')">Quay Phải 90°</button>
    <button class="sec" onclick="cmd('zero')">Zero Yaw (0°)</button>
    <button class="ok" onclick="cmd('bwd')">LÙI (PID)</button>
    <button class="sec" onclick="cmd('turn_180')">Quay 180°</button>
  </div>
  <div class="btns" style="grid-template-columns:repeat(2,1fr)">
    <button class="sec" onclick="cmd('stby')">Ngắt Cầu H (Standby)</button>
    <button class="sec" onclick="cmd('calib')">Calib Gyro (Đứng yên)</button>
  </div>
  <div class="sliders">
    <div class="row">Tốc độ chạy (<span id="v_lbl">580</span>/1023): <input type="range" min="220" max="960" value="580" oninput="setCfg('spd',this.value,'v_lbl')"></div>
    <div class="row">Hệ số Kp giữ hướng (<span id="kp_lbl">14.5</span>): <input type="range" min="2" max="40" step="0.5" value="14.5" oninput="setCfg('kp',this.value,'kp_lbl')"></div>
    <div class="row">Hệ số Kd giảm vọt lố (<span id="kd_lbl">4.2</span>): <input type="range" min="0" max="20" step="0.2" value="4.2" oninput="setCfg('kd',this.value,'kd_lbl')"></div>
  </div>
<script>
function cmd(c){fetch('/cmd?c='+c).then(r=>r.json()).then(u);}
function setCfg(k,v,id){document.getElementById(id).innerText=v;fetch('/cfg?'+k+'='+v);}
function u(d){
  document.getElementById('yaw').innerText=d.yaw.toFixed(1)+'°';
  document.getElementById('tyaw').innerText=d.tyaw.toFixed(1)+'°';
  document.getElementById('pwm').innerText=d.pwmL+' / '+d.pwmR;
  document.getElementById('mode').innerText=d.mode;
}
setInterval(()=>{fetch('/status').then(r=>r.json()).then(u).catch(()=>{});},200);
</script>
</body>
</html>
)rawliteral";

const char* modeName(ControlMode m) {
    switch (m) {
        case MODE_STANDBY:      return "STANDBY";
        case MODE_SHORT_BRAKE:  return "SHORT_BRAKE";
        case MODE_PID_FORWARD:  return "PID_FORWARD";
        case MODE_PID_BACKWARD: return "PID_BACKWARD";
        case MODE_PID_TURN:     return "PID_TURN";
        case MODE_MANUAL_PWM:   return "MANUAL_PWM";
        default:                return "UNKNOWN";
    }
}

void sendStatusJson() {
    char json[192];
    snprintf(json, sizeof(json),
             "{\"yaw\":%.2f,\"tyaw\":%.2f,\"gz\":%.1f,\"pwmL\":%d,\"pwmR\":%d,\"mode\":\"%s\",\"mpu\":%d}",
             yawDeg, targetYawDeg, gyroZDps, actualPwmL, actualPwmR, modeName(currentMode), mpuOnline ? 1 : 0);
    server.send(200, "application/json", json);
}

void setupWebServer() {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);

    server.on("/", HTTP_GET, []() {
        server.send_P(200, "text/html", WEB_HTML);
    });

    server.on("/status", HTTP_GET, sendStatusJson);

    server.on("/cmd", HTTP_GET, []() {
        String c = server.arg("c");
        if      (c == "fwd")      setMode(MODE_PID_FORWARD, yawDeg);
        else if (c == "bwd")      setMode(MODE_PID_BACKWARD, yawDeg);
        else if (c == "turn_l90") setMode(MODE_PID_TURN, yawDeg + 90.0f);
        else if (c == "turn_r90") setMode(MODE_PID_TURN, yawDeg - 90.0f);
        else if (c == "turn_l45") setMode(MODE_PID_TURN, yawDeg + 45.0f);
        else if (c == "turn_r45") setMode(MODE_PID_TURN, yawDeg - 45.0f);
        else if (c == "turn_180") setMode(MODE_PID_TURN, yawDeg + 180.0f);
        else if (c == "brake")    setMode(MODE_SHORT_BRAKE);
        else if (c == "stby")     setMode(MODE_STANDBY);
        else if (c == "zero")     { yawDeg = 0.0f; targetYawDeg = 0.0f; }
        else if (c == "calib")    { setMode(MODE_STANDBY); calibrateGyroBias(200); }
        sendStatusJson();
    });

    server.on("/cfg", HTTP_GET, []() {
        if (server.hasArg("spd")) baseCruisePwm = constrain(server.arg("spd").toInt(), 200, MAX_SAFE_PWM);
        if (server.hasArg("kp"))  kpYaw = server.arg("kp").toFloat();
        if (server.hasArg("kd"))  kdYaw = server.arg("kd").toFloat();
        sendStatusJson();
    });

    server.begin();
    LogPort.printf("[WIFI] Access Point: %s (MK: %s) | Web UI: http://192.168.4.1\n",
                   WIFI_AP_SSID, WIFI_AP_PASS);
}

// ===================== 10. SETUP & VONG LAP THOI GIAN THUC 200 HZ =====================
void setup() {
    LogPort.begin(115200);
    delay(600);
    LogPort.println("\n======================================================================");
    LogPort.println("  ROBOCON PHUONG AN 4: ESP32-S3 + TB6612FNG + 4x MOTOR 5V + MPU6050");
    LogPort.println("  Kiem tra truoc khi cap nguon: Buck TENSTAR = 5.50V | Jumper V = 3.3V");
    LogPort.println("======================================================================");

    initTB6612();

    // Khởi tạo bus I2C tốc độ 400 kHz trên GPIO 8 (SDA) và GPIO 9 (SCL)
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
    Wire.setTimeOut(20);

    if (initMPU6050()) {
        calibrateGyroBias(300);
    }

    setupWebServer();
    printSerialHelp();
    lastControlUs = micros();
}

void loop() {
    // 1. Phục vụ giao diện Web Wi-Fi không trễ
    server.handleClient();

    // 2. Đọc lệnh từ Serial Monitor (cả cổng USB-Serial/JTAG COM5 lẫn UART0)
    if (Serial.available()) {
        String cmdLine = Serial.readStringUntil('\n');
        processSerialCommand(cmdLine);
    }
#if defined(ARDUINO_USB_CDC_ON_BOOT) && (ARDUINO_USB_CDC_ON_BOOT > 0)
    if (Serial0.available()) {
        String cmdLine = Serial0.readStringUntil('\n');
        processSerialCommand(cmdLine);
    }
#elif defined(SOC_USB_SERIAL_JTAG_SUPPORTED) && SOC_USB_SERIAL_JTAG_SUPPORTED
    if (UsbJtagPort.available()) {
        String cmdLine = UsbJtagPort.readStringUntil('\n');
        processSerialCommand(cmdLine);
    }
#endif

    // 3. Vòng điều khiển thời gian thực 200 Hz (chu kỳ 5000 us = 5 ms)
    uint32_t nowUs = micros();
    if (nowUs - lastControlUs >= 5000) {
        float dtSec = (nowUs - lastControlUs) * 1e-6f;
        lastControlUs = nowUs;
        if (dtSec > 0.05f) dtSec = 0.005f;
        runControlLoop200Hz(dtSec);
    }

    // 4. Xuất Telemetry định kỳ mỗi 250 ms lên Serial Monitor khi xe đang hoạt động
    static uint32_t lastTelemetryMs = 0;
    if (currentMode != MODE_STANDBY && (millis() - lastTelemetryMs >= 250)) {
        lastTelemetryMs = millis();
        LogPort.printf("[%s] Yaw: %6.2f deg (Target: %6.2f) | GyroZ: %6.1f dps | PWM_L: %4d | PWM_R: %4d\n",
                       modeName(currentMode), yawDeg, targetYawDeg, gyroZDps, actualPwmL, actualPwmR);
    }
}
