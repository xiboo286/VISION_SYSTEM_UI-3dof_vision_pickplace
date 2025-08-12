#include <Wire.h>

//–––––––– CONFIG ––––––––––
const uint8_t motorPin = 5; // PWM to driver
const uint8_t encoderPin = 3; // encoder A (interrupt)
const int PULSES_PER_REV = 330;
const float ROLLER_DIA = 34.0; // ✅ Cập nhật từ 28mm lên 34mm
const float BELT_THICK = 1.0;
const float EFFECTIVE_DIA = ROLLER_DIA + 2 * BELT_THICK;
const float CIRCUMFERENCE = 3.14159 * EFFECTIVE_DIA; // mm
const int PWM_base = 95; // ✅ Giảm từ 120 xuống 95 như PID_Serial_Setpoint_Full
const float RAW_LIMIT = 30.0;
const int PWM_delta_max = 8;
#define I2C_ADDRESS 0x08

// kiểm tra ổn định
volatile bool statusRequested = false;
bool conveyorStable = true; // Mặc định là ổn định
bool lastStableState = true; // Lưu trạng thái trước đó
int unstableCount = 0; // Đếm số lần không ổn định liên tiếp
int stableCount = 0; // Đếm số lần ổn định liên tiếp
const int STABILITY_THRESHOLD = 4; // Số lần liên tiếp để xác nhận thay đổi trạng thái
const float STABILITY_TOLERANCE = 9.0; // ±9 mm/s
bool initialStabilityChecked = false; // Đã kiểm tra ổn định ban đầu chưa
unsigned long startupTime = 0; // Thời điểm khởi động băng tải
const unsigned long STARTUP_DELAY = 4000; // 40 giây chờ ổn định ban đầu

//–––––– PID - BÁM THEO RPM (như PID_Serial_Setpoint_Full) ––––––
float Kp = 2.1, Ki = 7.0, Kd = 0.0; // ✅ Tham số từ PID_Serial_Setpoint_Full
float setpoint = 100.0; // ✅ RPM setpoint (thay vì 90 RPM)
bool manualStop = false; // Dừng băng tải theo lệnh ngoài
bool systemEnabled = false; // Mặc định băng tải TẮT khi khởi động

//–––––– STATE –––––
volatile long pulseCount = 0;
unsigned long lastPulseMicros = 0;
unsigned long lastVelTime = 0;
unsigned long lastPIDTime = 0;
float velocity_rpm = 0.0; // ✅ Bám theo RPM
float velocity_mm_s = 0.0; // ✅ Cho hiển thị và stability check
float errorPrev = 0, integral = 0;
int pwmOut = PWM_base;
volatile float newSetpoint = NAN;

//–––––– TRUNG BÌNH TRƯỢT ––––––
#define BUF_N 10 // 10 mẫu gần nhất → ~0,5 s
float rpmBuf[BUF_N] = { 0 };
float mmsBuf[BUF_N] = { 0 };
uint8_t bufIdx = 0;
float rpmAvg = 0; // RPM trung bình
float speedAvg = 0; // mm/s trung bình để gửi cho Uno

const int BOOST_PWM = 100; // PWM cho boost
const int BOOST_DURATION_MS = 2000; // thời gian giữ boost (ms)
bool boostActive = false;
unsigned long boostStart = 0;

//–––––– PROTOTYPES ––––––
void countPulse();
void calculateVelocity();
void calculatePID();
void resetPID();
void showRealtime();
void onI2CReceive(int);
void onI2CRequest();
void checkConveyorStability();
float rpmToMMps(float rpm, float diameter_mm);

void setup() {
  pinMode(motorPin, OUTPUT);
  pinMode(encoderPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encoderPin), countPulse, RISING);
  
  Serial.begin(115200);
  
  Wire.begin(I2C_ADDRESS);
  Wire.onReceive(onI2CReceive);
  Wire.onRequest(onI2CRequest);
  
  lastVelTime = millis();
  lastPIDTime = millis();
  resetPID();
  
  analogWrite(motorPin, 0); // Đảm bảo motor TẮT
  systemEnabled = false; // Đánh dấu hệ thống chưa được bật
  
  Serial.println(F("Nano ready – PID follows 120 RPM, I2C sends mm/s"));
}

//–––––– LOOP ––––––
void loop() {
  if (!isnan(newSetpoint)) {
    setpoint = newSetpoint;
    resetPID();
    newSetpoint = NAN;
  }
  
  unsigned long now = millis();
  
  if (boostActive) {
    if (now - boostStart < BOOST_DURATION_MS) {
      analogWrite(motorPin, BOOST_PWM); // mồi ga
    } else {
      boostActive = false;
      lastPIDTime = now; // tránh PID quá sớm
      analogWrite(motorPin, pwmOut); // quay về PWM PID
    }
  }
  
  // 1) Tính vận tốc mỗi 50 ms
  if (now - lastVelTime >= 50) {
    calculateVelocity();
    lastVelTime = now;
  }
  
  // 2) PID mỗi 50 ms
  if (systemEnabled && !manualStop && !boostActive && now - lastPIDTime >= 50) {
    calculatePID();
    analogWrite(motorPin, pwmOut);
    lastPIDTime = now;
  }
  
  // 3) Hiển thị mỗi 500 ms
  static unsigned long dispT = 0;
  if (now - dispT >= 500) {
    showRealtime();
    dispT = now;
  }
}

//–––––– FUNCTIONS ––––––
// Ngắt encoder
void countPulse() {
  unsigned long m = micros();
  if (m - lastPulseMicros > 1000) { // debounce 1 ms
    pulseCount++;
    lastPulseMicros = m;
  }
}

// ✅ Tính vận tốc RPM (như PID_Serial_Setpoint_Full)
void calculateVelocity() {
  noInterrupts();
  long cnt = pulseCount;
  pulseCount = 0;
  interrupts();
  
  float revolutions = float(cnt) / PULSES_PER_REV;
  velocity_rpm = (revolutions / 0.05) * 60.0; // dt = 50ms = 0.05s
  velocity_mm_s = rpmToMMps(velocity_rpm, EFFECTIVE_DIA); // Convert cho stability check
  
  // Cập nhật buffer cho cả RPM và mm/s
  rpmBuf[bufIdx] = velocity_rpm;
  mmsBuf[bufIdx] = velocity_mm_s;
  bufIdx = (bufIdx + 1) % BUF_N;
  
  // Tính RPM trung bình
  float rpmSum = 0, rpmMinV = rpmBuf[0], rpmMaxV = rpmBuf[0];
  for (uint8_t i = 0; i < BUF_N; i++) {
    float v = rpmBuf[i];
    if (v < rpmMinV) rpmMinV = v;
    if (v > rpmMaxV) rpmMaxV = v;
    rpmSum += v;
  }
  rpmAvg = (rpmSum - rpmMinV - rpmMaxV) / (BUF_N - 2);
  
  // Tính mm/s trung bình
  float mmsSum = 0, mmsMinV = mmsBuf[0], mmsMaxV = mmsBuf[0];
  for (uint8_t i = 0; i < BUF_N; i++) {
    float v = mmsBuf[i];
    if (v < mmsMinV) mmsMinV = v;
    if (v > mmsMaxV) mmsMaxV = v;
    mmsSum += v;
  }
  speedAvg = (mmsSum - mmsMinV - mmsMaxV) / (BUF_N - 2);
  
  // Kiểm tra ổn định
  checkConveyorStability();
}

// ✅ PID BÁM THEO RPM (cải thiện từ PID_Serial_Setpoint_Full)
void calculatePID() {
  float dt = 0.05; // 50ms cố định
  
  float error = setpoint - velocity_rpm; // ✅ So sánh RPM
  
  integral += error * dt;
  integral = constrain(integral, -1000, +1000);
  
  float deriv = (error - errorPrev) / dt;
  
  float raw = Kp * error + Ki * integral + Kd * deriv;
  raw = constrain(raw, -RAW_LIMIT, RAW_LIMIT); // ✅ Sửa lỗi: dùng RAW_LIMIT thay vì 0-255
  
  int targetPwm = constrain(PWM_base + int(raw), 0, 255);
  
  // Áp dụng ramping để tránh thay đổi PWM đột ngột
  int delta = targetPwm - pwmOut;
  if (delta > PWM_delta_max) delta = PWM_delta_max;
  else if (delta < -PWM_delta_max) delta = -PWM_delta_max;
  
  pwmOut += delta; // ✅ Sửa lỗi: dùng ramping thay vì gán raw trực tiếp
  pwmOut = constrain(pwmOut, 0, 255);
  
  errorPrev = error;
}

// Reset tích lũy PID
void resetPID() {
  integral = 0;
  errorPrev = 0;
}

// ✅ Convert RPM sang mm/s (từ PID_Serial_Setpoint_Full)
float rpmToMMps(float rpm, float diameter_mm) {
  float circumference = 3.14159 * diameter_mm; // mm
  float mm_per_sec = (rpm * circumference) / 60.0;
  return mm_per_sec;
}

// Hiển thị - theo format RPM
void showRealtime() {
  Serial.print(F("RPM:")); Serial.print(velocity_rpm, 1);
  Serial.print(F("\tRPM̄:")); Serial.print(rpmAvg, 1);
  Serial.print(F("\tmm/s̄:")); Serial.print(speedAvg, 1);
  Serial.print(F("\tPWM:")); Serial.print(pwmOut);
  Serial.print(F("\tSP_RPM:")); Serial.print(setpoint, 1);
  Serial.print(F("\tKp:")); Serial.print(Kp, 3);
  Serial.print(F("\tKi:")); Serial.print(Ki, 3);
  Serial.print(F("\tKd:")); Serial.print(Kd, 3);
  // 2 kênh giả để plotter scale trục Y từ 0 đến 300
  Serial.print(F("\tYmin:0\tYmax:300"));
  Serial.println();
}

// I2C receive - giữ nguyên logic điều khiển
void onI2CReceive(int bytes) {
  if (bytes == 1) {
    byte cmd = Wire.read();
    if (cmd == 0x02) { // STOP
      manualStop = true;
      systemEnabled = false;
      pwmOut = 0;
      analogWrite(motorPin, 0);
      resetPID();
      // Reset trạng thái ổn định
      conveyorStable = true;
      lastStableState = true;
      unstableCount = 0;
      stableCount = 0;
      initialStabilityChecked = false;
      startupTime = 0;
    } else if (cmd == 0x01) { // RUN
      systemEnabled = true;
      manualStop = false;
      resetPID();
      boostActive = true;
      boostStart = millis();
      // Đánh dấu thời điểm khởi động
      startupTime = millis();
      initialStabilityChecked = false;
    } else if (cmd == 0x03) { // STATUS REQUEST
      statusRequested = true;
    }
  } else if (bytes == 4) {
    union { byte b[4]; float f; } u;
    for (byte i = 0; i < 4; i++) u.b[i] = Wire.read();
    newSetpoint = u.f; // ✅ Nhận setpoint RPM
  } else {
    while (Wire.available()) Wire.read();
  }
}

// ✅ I2C request - trả về mm/s (convert từ RPM)
void onI2CRequest() {
  if (statusRequested) {
    // Gửi 1 byte trạng thái: 1=stable, 0=unstable
    Wire.write(conveyorStable ? 1 : 0);
    statusRequested = false;
  } else {
    // Gửi mm/s (đã convert từ RPM trung bình)
    union {
      byte b[4];
      float f;
    } u;
    u.f = speedAvg; // speedAvg đã là mm/s
    Wire.write(u.b, 4);
  }
}

// kiểm tra ổn định - dùng mm/s để check
void checkConveyorStability() {
  // Không kiểm tra nếu:
  // - Băng tải đang dừng (setpoint = 0)
  // - Đang trong giai đoạn boost
  // - Chưa qua thời gian khởi động
  if (setpoint == 0 || boostActive || !systemEnabled) {
    return;
  }
  
  // Kiểm tra thời gian khởi động
  if (!initialStabilityChecked && startupTime > 0) {
    if (millis() - startupTime < STARTUP_DELAY) {
      return; // Chưa đủ thời gian khởi động
    }
  }
  
  // Convert setpoint RPM sang mm/s để so sánh
  float setpoint_mm_s = rpmToMMps(setpoint, EFFECTIVE_DIA);
  
  // Tính sai số so với setpoint (dùng mm/s)
  float error = abs(speedAvg - setpoint_mm_s);
  bool currentlyStable = (error <= STABILITY_TOLERANCE);
  
  // Đếm số lần ổn định/không ổn định liên tiếp
  if (currentlyStable) {
    stableCount++;
    unstableCount = 0;
  } else {
    unstableCount++;
    stableCount = 0;
  }
  
  // Kiểm tra thay đổi trạng thái
  if (conveyorStable && unstableCount >= STABILITY_THRESHOLD) {
    // Chuyển từ ổn định sang không ổn định
    conveyorStable = false;
    Serial.print(F("CONV_UNSTABLE:"));
    Serial.println(speedAvg, 1);
  } else if (!conveyorStable && stableCount >= STABILITY_THRESHOLD) {
    // Chuyển từ không ổn định sang ổn định
    conveyorStable = true;
    Serial.println(F("CONV_STABLE"));
  }
}
