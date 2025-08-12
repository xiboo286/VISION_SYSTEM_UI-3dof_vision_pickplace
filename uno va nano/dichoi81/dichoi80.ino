#include "longnoi.h"
#include <Wire.h>

#define LINK1 116
#define LINK2 135
#define LINK3 160
#define LINK4 70

unsigned long thoiGianBatDau = 0;
bool dangKich = false;
bool daXuLy = false;
bool CT_EMC = true;

StepMotorARM<LINK1, LINK2, LINK3, LINK4> ARM;
String data;
byte shape = 0;
unsigned long lastCommandTime = 0;
const unsigned int COMMAND_TIMEOUT = 1000;

enum SystemState : byte {
  STATE_STOPPED,
  STATE_RUNNING,
  STATE_EMERGENCY
};

SystemState systemState = STATE_STOPPED;
bool lastStartPressed = false;
bool lastStopPressed = false;
bool lastEmcPressed = false;
bool bothButtonsPressed = false;

enum RobotMode : byte {
  MODE_AUTO,
  MODE_MANUAL
  
};

RobotMode currentMode = MODE_AUTO;
const int JOG_STEPS = 1000;

// Biến điều khiển băng tải
bool conveyor_running = false;
unsigned long last_speed_read = 0;
const unsigned int SPEED_READ_INTERVAL = 1000;
// Thêm các biến bị thiếu
bool lastConveyorStatus = true;  // Lưu trạng thái băng tải trước đó
unsigned long lastStatusCheck = 0;
const unsigned long STATUS_CHECK_INTERVAL = 500;  // Check mỗi 500ms


// Lưu error messages trong PROGMEM
const char I2C_OK_MSG[] PROGMEM = "I2C OK - CMD: 0x";
const char I2C_ERROR_MSG[] PROGMEM = "I2C Error: ";
const char I2C_RETRY_MSG[] PROGMEM = " - Retry ";

// Hàm reset I2C bus khi bị lỗi
void resetI2C() {
  Wire.end();
  delay(100);
  Wire.begin();
  delay(100);
}

// Thêm hàm kiểm tra và chuyển tiếp trạng thái
void checkAndForwardConveyorStatus() {
  // Gửi lệnh yêu cầu trạng thái
  Wire.beginTransmission(0x08);
  Wire.write(0x03);  // STATUS REQUEST
  byte error = Wire.endTransmission();
  if (error != 0) return;  // Lỗi giao tiếp

  delay(5);

  // Đọc 1 byte trạng thái
  Wire.requestFrom(0x08, 1);
  if (Wire.available()) {
    byte status = Wire.read();
    bool isStable = (status == 1);

    // Nếu trạng thái thay đổi, chuyển tiếp lên Python
    if (isStable != lastConveyorStatus) {
      lastConveyorStatus = isStable;
      if (isStable) {
        Serial.println(F("CONV_STABLE"));
      } else {
        // Đọc thêm vận tốc để gửi kèm
        float speed = readConveyorSpeed();
        Serial.print(F("CONV_UNSTABLE:"));
        Serial.println(speed, 1);
      }
    }
  }
}


// Thêm hàm test I2C connection
void testI2CConnection() {
  Serial.println(F("Testing I2C connection to 0x08..."));
  Serial.println(F("Nhan start de conect!!!!!!!"));
  Wire.beginTransmission(0x08);
  byte error = Wire.endTransmission();

  if (error == 0) {
    Serial.println(F("I2C device found at 0x08"));
  } else {
    Serial.print(F("I2C error code: "));
    Serial.println(error);
    Serial.println(F("1=data too long, 2=NACK addr, 3=NACK data, 4=other"));
  }
}

// Cải thiện hàm sendI2CCommand
bool sendI2CCommand(byte address, byte command, byte retries = 3) {
  Serial.print(F("Sending I2C command 0x"));
  Serial.print(command, HEX);
  Serial.print(F(" to address 0x"));
  Serial.println(address, HEX);

  for (byte i = 0; i < retries; i++) {
    Wire.beginTransmission(address);
    Wire.write(command);
    byte error = Wire.endTransmission();

    if (error == 0) {
      Serial.println(F("I2C command sent successfully"));
      return true;
    } else {
      Serial.print(F("I2C Error code: "));
      Serial.print(error);
      Serial.print(F(" - Attempt "));
      Serial.print(i + 1);
      Serial.print(F("/"));
      Serial.println(retries);

      if (error == 2) {
        Serial.println(F("NACK on address - Device not responding"));
      } else if (error == 3) {
        Serial.println(F("NACK on data - Command not accepted"));
      }

      delay(100);

      if (i == retries - 1) {
        Serial.println(F("Resetting I2C bus..."));
        resetI2C();
      }
    }
  }

  return false;
}

// Hàm đọc vận tốc băng tải
float readConveyorSpeed() {
  Wire.requestFrom(0x08, 4);
  union {
    float value;
    byte bytes[4];
  } data;

  if (Wire.available() == 4) {
    for (byte i = 0; i < 4; i++) {
      data.bytes[i] = Wire.read();
    }
    return data.value;
  }
  return -1.0;
}

// Hàm bật băng tải với xác nhận
void startConveyor() {
  Serial.println(F("Starting conveyor..."));
  if (sendI2CCommand(0x08, 0x01)) {
    conveyor_running = true;
    last_speed_read = millis();
    Serial.println(F("Conveyor STARTED"));
  } else {
    Serial.println(F("FAILED to start conveyor"));
  }
}

// Cải thiện hàm stopConveyor
void stopConveyor() {
  Serial.println(F("=== STOPPING CONVEYOR ==="));

  // Thử gửi lệnh stop nhiều lần
  for (byte attempt = 0; attempt < 5; attempt++) {
    Serial.print(F("Stop attempt "));
    Serial.print(attempt + 1);
    Serial.println(F("/5"));

    if (sendI2CCommand(0x08, 0x02)) {
      conveyor_running = false;
      Serial.println(F("Conveyor STOPPED successfully"));
      return;
    }
    delay(200);
  }

  Serial.println(F("FAILED to stop conveyor after 5 attempts"));
  conveyor_running = false;  // Force stop state
}

// Hàm clear serial buffer
void clearSerialBuffer() {
  while (Serial.available() > 0) {
    Serial.read();
  }
}

void handleManualMode() {
  // Xử lý đọc vận tốc băng tải
  if (conveyor_running && (millis() - last_speed_read >= SPEED_READ_INTERVAL)) {
    float speed = readConveyorSpeed();
    if (speed >= 0) {
      Serial.print(F("Conveyor Speed: "));
      Serial.print(speed, 2);
      Serial.println(F(" mm/s"));
    }
    last_speed_read = millis();
  }

  if (Serial.available() > 0) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    command.toUpperCase();

    Serial.print(F("Received: "));
    Serial.println(command);

    // Kiểm tra trạng thái hệ thống trước khi thực hiện lệnh
    if (!isSystemReady()) {
      return;  // Không thực hiện lệnh nếu hệ thống không sẵn sàng
    }

    long pos;

    if (command == F("J1+")) {
      pos = Step_x.currentPosition() + JOG_STEPS;
      Step_x.setMaxSpeed(speedRun);
      Step_x.setAcceleration(20000);
      Step_x.moveTo(pos);
      Serial.println(F("J1+ executed"));
    } else if (command == F("J1-")) {
      pos = Step_x.currentPosition() - JOG_STEPS;
      Step_x.setMaxSpeed(speedRun);
      Step_x.setAcceleration(20000);
      Step_x.moveTo(pos);
      Serial.println(F("J1- executed"));
    } else if (command == F("J2+")) {
      pos = Step_y.currentPosition() + JOG_STEPS;
      Step_y.setMaxSpeed(speedRun);
      Step_y.setAcceleration(20000);
      Step_y.moveTo(pos);
      Serial.println(F("J2+ executed"));
    } else if (command == F("J2-")) {
      pos = Step_y.currentPosition() - JOG_STEPS;
      Step_y.setMaxSpeed(speedRun);
      Step_y.setAcceleration(20000);
      Step_y.moveTo(pos);
      Serial.println(F("J2- executed"));
    } else if (command == F("J3+")) {
      pos = Step_z.currentPosition() + JOG_STEPS;
      Step_z.setMaxSpeed(speedRun);
      Step_z.setAcceleration(20000);
      Step_z.moveTo(pos);
      Serial.println(F("J3+ executed"));
    } else if (command == F("J3-")) {
      pos = Step_z.currentPosition() - JOG_STEPS;
      Step_z.setMaxSpeed(speedRun);
      Step_z.setAcceleration(20000);
      Step_z.moveTo(pos);
      Serial.println(F("J3- executed"));
    } else if (command == F("HOME")) {
      ARM.home();
      Serial.println(F("HOME executed"));
    } else if (command == F("GRIPPER_ON")) {
      ARM.giac_hut(1);
      Serial.println(F("Gripper ON"));
    } else if (command == F("GRIPPER_OFF")) {
      ARM.giac_hut(0);
      Serial.println(F("Gripper OFF"));
    } else if (command == F("READY")) {
      //ARM.home();
      ARM.run_to_potision(90.000000, 72.679488, 155.69);
      Serial.println(F("READY executed"));
    } else if (command == F("CONVEYOR_ON")) {
      startConveyor();
    } else if (command == F("CONVEYOR_OFF")) {
      stopConveyor();
    } else if (command == F("START")) {
      if (systemState == STATE_STOPPED) {
        systemState = STATE_RUNNING;
        Serial.println(F("HE THONG DANG CHAY"));
      } else {
        Serial.println(F("System already running"));
      }
    } else if (command == F("STOP")) {
      if (systemState == STATE_RUNNING) {
        systemState = STATE_STOPPED;
        Serial.println(F("HE THONG DANG STOP"));
      } else {
        Serial.println(F("System already stopped"));
      }
    } else if (command == F("SWITCH_AUTO") || command == F("SET_AUTO")) {
      Serial.println(F("Switching to AUTO mode..."));
      currentMode = MODE_AUTO;
      clearSerialBuffer();
      startConveyor();
      ARM.home();
      ARM.run_to_potision(90.000000, 72.679488, 155.69);
      Serial.println(F("Switched to AUTO mode"));
      Serial.println(F("AUTO_MODE_ACTIVE"));
      Serial.println(F("san sang toa do tiep theo"));
    } else {
      Serial.print(F("Unknown command: "));
      Serial.println(command);
    }
  }

  lastCommandTime = millis();

  if (systemState == STATE_RUNNING) {
    // Chỉ gọi run() nếu motor đang cần di chuyển
    if (Step_x.distanceToGo() != 0) Step_x.run();
    if (Step_y.distanceToGo() != 0) Step_y.run();
    if (Step_z.distanceToGo() != 0) Step_z.run();

    ARM.update_giac_hut();
  }
}

void handleAutoMode() {
  // Chỉ xử lý nếu có dữ liệu, không block
  if (Serial.available() > 0) {
    data = Serial.readStringUntil('\n');
    data.trim();
    lastCommandTime = millis();

    if (data == F("SWITCH_MANUAL") || data == F("SET_MANUAL")) {
      Serial.println(F("Switching to MANUAL mode..."));
      currentMode = MODE_MANUAL;
      clearSerialBuffer();
      stopConveyor();
      // ─── Dừng mọi chuyển động đang pend ───
      Step_x.stop();
      Step_y.stop();
      Step_z.stop();
      // cho nó 1–2 chu kỳ để decelerate xuống 0
      for (int i = 0; i < 10; ++i) {
        if (Step_x.distanceToGo() != 0) Step_x.run();
        if (Step_y.distanceToGo() != 0) Step_y.run();
        if (Step_z.distanceToGo() != 0) Step_z.run();
      }
      // reset currentPosition thành target để clear distanceToGo
      Step_x.setCurrentPosition(Step_x.currentPosition());
      Step_y.setCurrentPosition(Step_y.currentPosition());
      Step_z.setCurrentPosition(Step_z.currentPosition());
      // ───────────────────────────────────────
      Serial.println(F("Switched to MANUAL mode"));
      Serial.println(F("MANUAL_MODE_ACTIVE"));
      Serial.println(F("Manual commands: J1+, J1-, J2+, J2-, J3+, J3-, HOME, GRIPPER_ON, GRIPPER_OFF, CONVEYOR_ON, CONVEYOR_OFF"));
      return;
    } else if (data == F("START")) {
      if (systemState == STATE_STOPPED) {
        systemState = STATE_RUNNING;
        Serial.println(F("HE THONG DANG CHAY"));
        startConveyor();
      } else {
        Serial.println(F("System already running"));
      }
      return;
    } else if (data == F("STOP")) {
      if (systemState == STATE_RUNNING) {
        systemState = STATE_STOPPED;
        stopConveyor();
        Serial.println(F("HE THONG DANG STOP"));
      } else {
        Serial.println(F("System already stopped"));
      }
      return;
    }

    // Kiểm tra trạng thái hệ thống trước khi xử lý tọa độ
    if (!isSystemReady()) {
      return;
    }

    int c1 = data.indexOf(',');
    int c2 = data.indexOf(',', c1 + 1);
    int c3 = data.indexOf(',', c2 + 1);
    int c4 = data.indexOf(',', c3 + 1);

    if (c1 > 0 && c2 > 0 && c3 > 0 && c4 > 0) {
      float t1 = data.substring(0, c1).toFloat();
      float t2 = data.substring(c1 + 1, c2).toFloat();
      float t3 = data.substring(c2 + 1, c3).toFloat();
      byte shape = data.substring(c3 + 1, c4).toInt();
      float t_pred = data.substring(c4 + 1).toFloat();

      Serial.print(t1, 2);
      Serial.print(F(","));
      Serial.print(t2, 2);
      Serial.print(F(","));
      Serial.print(t3, 2);
      Serial.print(F(" "));
      Serial.print(shape);
      Serial.print(F("///"));
      Serial.print(t_pred, 3);
      Serial.print(F(" "));

      float distance = 300.00;
      float T_conveyor = distance / 150.0;
      float T_wait = T_conveyor - t_pred;
      Serial.print(T_wait, 3);

      if (T_wait > 0) {
        ARM.wait(T_wait);
      }

      ARM.run_to_potision(t1, t2, t3);
      ARM.giac_hut(1);
      Serial.flush();
      ARM.run_to_potision(t1, t2, 155.69);
      Serial.flush();
      ARM.placeObject(shape);
      updateSystemState();
      Serial.println(F("\r\nsan sang toa do tiep theo"));
    }
  }
  if (millis() - lastStatusCheck >= STATUS_CHECK_INTERVAL) {
    checkAndForwardConveyorStatus();
    lastStatusCheck = millis();
  }
}

void updateSystemState() {
  if (CT_EMC) {
    // Đọc trạng thái theo cách mới
    int stop = digitalRead(STOP_PIN);    // A0
    int start = digitalRead(START_PIN);  // A1
    int emc = digitalRead(EMC_PIN);      // A2

    // Logic relay mồi khi nhấn STOP - SỬA ĐỔNG GIẢN
    if (stop == LOW && !dangKich && !daXuLy) {
      digitalWrite(RELAY_PIN, HIGH);  // Bật relay mồi
      Serial.println("Stopingggggggg");
      delay(500);                    // Delay 500ms thay vì đếm thời gian
      digitalWrite(RELAY_PIN, LOW);  // Tắt relay mồi
      Serial.println("HE THONG DANG STOP");
      daXuLy = true;
    }

    // Reset cờ xử lý khi thả nút stop
    if (stop == HIGH && daXuLy) {
      daXuLy = false;
    }

    // Kiểm tra emergency
    if (start == HIGH && emc == HIGH) {
      CT_EMC = false;
      Serial.println("EMC rồi nên reset UNO deyyyy");
    }
  }

  // Nếu đã emergency, không xử lý logic cũ
  if (!CT_EMC) {
    return;
  }

  // Đọc trạng thái các nút
  bool startStopPinState = digitalRead(STARTSTOP_PIN);
  bool emcPressed = digitalRead(EMC_PIN) == HIGH;

  // Debug - in ra trạng thái nút khi có thay đổi
  static bool lastPinState = startStopPinState;
  if (startStopPinState != lastPinState) {
    // Serial.print(F("STARTSTOP_PIN changed to: "));
    // Serial.println(startStopPinState ? "HIGH" : "LOW");
    lastPinState = startStopPinState;
  }

  // Xác định START hay STOP
  bool startPressed = false;
  bool stopPressed = false;

  if (systemState == STATE_STOPPED) {
    // Khi đang STOP, LOW = START
    startPressed = (startStopPinState == LOW);
  } else if (systemState == STATE_RUNNING) {
    // Khi đang RUNNING, HIGH = STOP
    stopPressed = (startStopPinState == HIGH);
  }

  // Reset bothButtonsPressed nếu các nút không còn được nhấn
  if (!(stopPressed && emcPressed)) {
    bothButtonsPressed = false;
  }

  // Kiểm tra cả STOP và EMERGENCY cùng được nhấn trong chế độ AUTO
  if (currentMode == MODE_AUTO && systemState == STATE_RUNNING && startStopPinState == HIGH && emcPressed && !bothButtonsPressed) {
    bothButtonsPressed = true;
    systemState = STATE_EMERGENCY;
    stopConveyor();
    ARM.giac_hut(0);
    Serial.println(F("\r\nSTOP + EMERGENCY PRESSED - Reset Arduino de tiep tuc"));
    return;
  }

  // Xử lý EMERGENCY đơn - ưu tiên cao nhất
  if (emcPressed && !lastEmcPressed && !bothButtonsPressed) {
    systemState = STATE_EMERGENCY;
    stopConveyor();
    ARM.giac_hut(0);
    Serial.print(F("\r\n"));
    Serial.println(F("HE THONG DUNG KHAN CAP - Reset Arduino de tiep tuc"));
  }

  // Nếu đang EMERGENCY, không xử lý gì thêm
  if (systemState == STATE_EMERGENCY) {
    lastEmcPressed = emcPressed;
    return;
  }

  // Xử lý START/STOP bình thường
  if (systemState == STATE_STOPPED) {
    if (startPressed && !lastStartPressed) {
      systemState = STATE_RUNNING;
      Serial.print(F("\r\n"));
      Serial.println(F("HE THONG DANG CHAY"));
      if (currentMode == MODE_AUTO) {
        startConveyor();  // Chỉ bật băng tải khi nhấn START
      }
    }
  } else if (systemState == STATE_RUNNING) {
    if (stopPressed && !lastStopPressed) {
      systemState = STATE_STOPPED;
      stopConveyor();
      Serial.print(F("\r\n"));
      Serial.println(F("HE THONG DANG STOP"));
    }
  }

  // Cập nhật trạng thái nút
  lastStartPressed = startPressed;
  lastStopPressed = stopPressed;
  lastEmcPressed = emcPressed;
}


// Hàm kiểm tra xem có được phép thực hiện lệnh không
bool isSystemReady() {
  if (!CT_EMC) {
    Serial.println(F("HE THONG DUNG KHAN CAP"));
    return false;
  }

  if (systemState != STATE_RUNNING) {
    if (systemState == STATE_STOPPED) {
      Serial.println(F("HE THONG DANG STOP"));
    } else if (systemState == STATE_EMERGENCY) {
      Serial.println(F("HE THONG DUNG KHAN CAP"));
    }
    return false;
  }
  return true;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);


  // Khởi tạo các chân nút nhấn
  pinMode(STARTSTOP_PIN, INPUT_PULLUP);
  pinMode(EMC_PIN, INPUT_PULLUP);
  // Thêm khởi tạo cho logic mới
  pinMode(STOP_PIN, INPUT_PULLUP);   // A0 - stop
  pinMode(START_PIN, INPUT_PULLUP);  // A1 - start
  pinMode(RELAY_PIN, OUTPUT);        // A3 - relay mồi
  digitalWrite(RELAY_PIN, LOW);      // Ban đầu tắt relay

  ARM.setup();
  delay(1000);

  testI2CConnection();
  resetI2C();
  stopConveyor();
  delay(100);

  // Reset tất cả biến trạng thái
  systemState = STATE_STOPPED;
  lastStartPressed = false;
  lastStopPressed = false;
  bothButtonsPressed = false;
  conveyor_running = false;
  // Khởi tạo biến relay mồi
  CT_EMC = true;
  dangKich = false;
  daXuLy = false;
  thoiGianBatDau = 0;
  // Khởi tạo biến conveyor status
  lastConveyorStatus = true;
  lastStatusCheck = 0;


  // Đọc trạng thái hiện tại của nút EMC
  bool currentEmcPin = digitalRead(EMC_PIN);
  lastEmcPressed = (currentEmcPin == HIGH);

  // Hiển thị trạng thái ban đầu
  Serial.println(F("HE THONG DANG CHAY"));
  Serial.println(F("READY_FOR_MODE_SELECTION"));

  // Chờ lệnh chọn mode từ Python
  while (true) {
    if (Serial.available() > 0) {
      String modeCmd = Serial.readStringUntil('\n');
      modeCmd.trim();

      if (modeCmd == F("SET_AUTO")) {
        currentMode = MODE_AUTO;
        Serial.println(F("AUTO_MODE_ACTIVE"));
        Serial.println(F(" HOMeING....."));
        ARM.home();
        Serial.println(F(" readyingg....."));
        ARM.run_to_potision(90.000000, 72.679488, 155.69);
        Serial.println(F("san sang toa do tiep theo"));
        // KHÔNG tự động start conveyor ở đây
        break;
      } else if (modeCmd == F("SET_MANUAL")) {
        currentMode = MODE_MANUAL;
        Serial.println(F("MANUAL_MODE_ACTIVE"));
        Serial.println(F("Manual commands: J1+, J1-, J2+, J2-, J3+, J3-, HOME, GRIPPER_ON, GRIPPER_OFF, CONVEYOR_ON, CONVEYOR_OFF"));
        stopConveyor();
        break;
      }
    }
  }
}


void loop() {
  // Luôn cập nhật trạng thái hệ thống (cả AUTO và MANUAL)
  updateSystemState();

  // Chỉ update giác hút khi hệ thống đang chạy
  if (systemState == STATE_RUNNING) {
    ARM.update_giac_hut();
  }
  updateSystemState();
  // Xử lý theo mode
  if (currentMode == MODE_MANUAL) {
    handleManualMode();
  } else {
    handleAutoMode();
  }
  updateSystemState();
  // Timeout message
  if (millis() - lastCommandTime > COMMAND_TIMEOUT) {
    if (currentMode == MODE_AUTO && systemState == STATE_RUNNING) {
      Serial.println(F("\r\nsan sang toa do tiep theo"));
    }
    lastCommandTime = millis();
  }
}