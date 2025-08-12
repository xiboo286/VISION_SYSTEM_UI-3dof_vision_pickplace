#include <Arduino.h>
#include <AccelStepper.h>
#include <math.h>


#define RAD2DEG 180 / PI
#define PITCH_ANGLE 0
#define HOME_ANGLE_Y 90
#define HOME_ANGLE_Z 180
#define MICRO_STEP (200 * 32)
#define TISO 14.1  // Tỉ số truyền 90/20

// công tắc hành trình
#define END_X 9
#define END_Y 10
#define END_Z 11
// khai báo chân các step
#define step_x 2
#define dir_x 5
#define step_y 3
#define dir_y 6
#define step_z 4
#define dir_z 7
#define enable 8

#define DC_hut 12
#define Van_hut 13

#define STARTSTOP_PIN A1  // Chân đọc tín hiệu START/STOP
#define START_PIN A1      // Chân đọc tín hiệu START
#define STOP_PIN A0       // Chân đọc tín hiệu STOP
#define EMC_PIN A2        // Chân đọc tín hiệu EMERGENCY
#define RELAY_PIN A3


// STEP
float valuestep = 0;
#define maxspeed 10528
#define maxaccel 10528
#define speedRun 10528

AccelStepper Step_x(AccelStepper::DRIVER, step_x, dir_x, enable);
AccelStepper Step_y(AccelStepper::DRIVER, step_y, dir_y, enable);
AccelStepper Step_z(AccelStepper::DRIVER, step_z, dir_z, enable);

static int giac_hut_state = 0;
static unsigned long giac_hut_start_time = 0;
template<byte LINK1, byte LINK2, byte LINK3, byte LINK4>
class StepMotorARM {
private:
  // Khai báo trước một mảng để lưu trữ tất cả các giá trị x, y, z
  float coordinates[25][3];  // Mảng lưu tối đa 100 bước, mỗi bước lưu 3 giá trị x, y, z
  int currentIndex = 0;      // Biến chỉ số để theo dõi vị trí hiện tại trong mảng

  // Khai báo hàm chạy thời gian
  unsigned long startTime = 0;       // Thời gian bắt đầu đếm
  unsigned long previousMillis = 0;  // Thời gian trước đó
  bool batDauDem = false;            // Cờ kiểm tra xem có bắt đầu đếm chưa
  void home_x() {
    int homeX = 0;
    Step_x.setMaxSpeed(maxspeed);
    Step_x.setAcceleration(20000);
    Step_x.enableOutputs();

    while (digitalRead(END_X) != 0) {
      Step_x.moveTo(homeX);
      homeX--;
      Step_x.run();
    }
    Step_x.setCurrentPosition(0);
    homeX = 0;
  }

  void home_yz() {
    // Serial.println("waitting home yz");
    int homeY = 0;
    int homeZ = 0;
    Step_y.setMaxSpeed(maxspeed);
    Step_z.setMaxSpeed(maxspeed);
    Step_y.setAcceleration(20000);
    Step_z.setAcceleration(20000);
    while (digitalRead(END_Y) and digitalRead(END_Z)) {
      Step_y.moveTo(homeY);
      Step_z.moveTo(homeZ);
      homeY++;
      homeZ--;
      Step_y.run();
      Step_z.run();
    }

    while (digitalRead(END_Y)) {
      Step_y.moveTo(homeY);
      homeY++;
      Step_y.run();
    }
    Step_y.setCurrentPosition(0);  // giá trị măc định của y là 137 độ 11134

    while (digitalRead(END_Z)) {
      Step_z.moveTo(homeZ);
      homeZ--;
      Step_z.run();
    }
    Step_z.setCurrentPosition(0);

    homeY = 0;
    homeZ = 0;
  }

  long degtostep(float deg) {
    valuestep = deg / 360.0 * MICRO_STEP * TISO;  // deg/(1.8/32)*32/9;
    return valuestep;
  }

  float demThoiGian(unsigned long tongThoiGian) {
    unsigned long currentMillis = millis();  // Lấy thời gian hiện tại

    // Nếu chưa bắt đầu đếm, khởi tạo thời gian bắt đầu và bật cờ
    if (!batDauDem) {
      startTime = millis();
      batDauDem = true;
    }

    previousMillis = currentMillis;                 // Cập nhật thời gian trước đó
    float elapsedTime = currentMillis - startTime;  // Tính thời gian đã trôi qua
    // Kiểm tra nếu đã đếm đủ tổng thời gian
    if (elapsedTime >= tongThoiGian) {
      // Serial.println("Hoàn thành đếm thời gian!");
      batDauDem = false;  // Đặt lại cờ để chuẩn bị cho lần đếm mới
    }
    return elapsedTime / 1000;  // Trả về giá trị theo giây
  }
  void invk(float x, float y, float z, float qt, double *theta) {
    float link1 = LINK1;
    float link2 = LINK2;
    float link3 = LINK3;
    float link4 = LINK4;
    double r = sqrt(x * x + y * y) - link4 * cos(qt);
    double s = link4 * sin(qt) + z - link1;
    theta[0] = atan2(y, x) * RAD2DEG;
    double D = (r * r + s * s - link2 * link2 - link3 * link3) / (2 * link2 * link3);
    double D1_sl = sqrt(abs(1 - D * D));
    double alpha = atan2(link3 * D1_sl, link2 + link3 * D) * RAD2DEG;
    double phi = atan2(s, r) * RAD2DEG;
    theta[1] = phi + alpha;
    theta[2] = -acos(D) * RAD2DEG;
    theta[3] = qt - (theta[1] + theta[2]);
  }
  void FKN(double t1, double t2, double t3, double t4, float &x, float &y, float &z) {
    float a1 = LINK1;
    float a2 = LINK2;
    float a3 = LINK3;
    float a4 = LINK4;

    // Tính toán giá trị x, y, z trực tiếp từ các góc
    x = a1 * sin(t1) + a2 * cos(t1) * sin(t2) + a3 * cos(t1) * sin(t2 + t3) + a4 * cos(t1) * sin(t2 + t3 + t4);
    y = a1 * cos(t1) - a2 * sin(t1) * sin(t2) - a3 * sin(t1) * sin(t2 + t3) - a4 * sin(t1) * sin(t2 + t3 + t4);
    z = a2 * cos(t2) + a3 * cos(t2 + t3) + a4 * cos(t2 + t3 + t4);
  }

public:


  void setup() {
    pinMode(END_X, INPUT_PULLUP);
    pinMode(END_Y, INPUT_PULLUP);
    pinMode(END_Z, INPUT_PULLUP);
    //     pinMode(END_Z, INPUT_PULLUP); INPUT
    Step_x.setEnablePin(enable);
    Step_x.setPinsInverted(false, false, true);
    Step_x.enableOutputs();
    // Step_y.setEnablePin(enable);
    Step_y.setPinsInverted(false, false, true);
    Step_y.enableOutputs();
    // Step_z.setEnablePin(enable);
    Step_z.setPinsInverted(false, false, true);
    Step_z.enableOutputs();

    pinMode(DC_hut, OUTPUT);
    pinMode(Van_hut, OUTPUT);
    giac_hut(0);
  }

  void home() {

    home_yz();
    home_x();
  }
  // bước về độ
  float steptodeg(long steps) {
    return (float)steps * 360.0 / (MICRO_STEP * TISO);
  }

  // Hàm lấy vị trí hiện tại dưới dạng theta degrees
  void getCurrentTheta(double current_theta[3]) {
    long current_x_steps = Step_x.currentPosition();
    long current_y_steps = Step_y.currentPosition();
    long current_z_steps = Step_z.currentPosition();
    long y_1 = degtostep(HOME_ANGLE_Y);
    long z_1 = degtostep(HOME_ANGLE_Z);
    current_theta[0] = steptodeg(current_x_steps);
    current_theta[1] = steptodeg(y_1 + current_y_steps);
    current_theta[2] = steptodeg(z_1 - current_z_steps);
  }


  void wait(float seconds) {
    unsigned long t0 = millis();
    while (millis() - t0 < seconds * 1000) {
      // Có thể thêm yield(); nếu dùng ESP hoặc task khác
    }
  }





  void invk_Parallelogram(float x, float y, float z, double *theta) {
    // Khai báo các biến cần thiết
    float l1 = LINK1;
    float l2 = LINK2;
    float l3 = LINK3;
    float l4 = LINK4;
    float d = 29;  // Giả sử d = 0 như trong code MATLAB

    // Tính các giá trị intermediates
    float a = sqrt(x * x + y * y) - l4;
    float b = z + d - l1;

    // Tính góc theta theo công thức inverse kinematics
    float theta3 = acos((l2 * l2 + l3 * l3 - a * a - b * b) / (2 * l2 * l3));
    float r = sqrt((l2 - l3 * cos(theta3)) * (l2 - l3 * cos(theta3)) + (l3 * sin(theta3)) * (l3 * sin(theta3)));

    // Tính toán các góc theta1, theta2, theta3
    theta[0] = atan2(y, x) * 180.0 / PI;                                                                // Chuyển sang độ
    theta[1] = (acos(-b / r) - atan2((l2 - l3 * cos(theta3)) / r, l3 * sin(theta3) / r)) * 180.0 / PI;  // Chuyển sang độ
    theta[2] = theta3 * 180.0 / PI + theta[1];                                                          // Chuyển sang độ
  }

  void run_to_potision(float x, float y, float z) {

    x = degtostep(x);
    y = degtostep(y);
    z = degtostep(z);


    long y_1 = ((HOME_ANGLE_Y / 360.0) * MICRO_STEP * TISO);  // 137 & 111 là giá trị bước của robot ở vị trí HOME
    long z_1 = ((HOME_ANGLE_Z / 360.0) * MICRO_STEP * TISO);  // 32/7 là tỉ số truyền của step và rô đai

    Step_x.moveTo(x);
    Step_x.setMaxSpeed(speedRun);
    Step_x.setAcceleration(maxaccel);
    // Serial.println(-(y_1 - y));
    // Serial.println(Step_y.currentPosition()); // theta hiện tại ( lun cập nhật )
    // Serial.println(-(90.0 / 360.0) * 200 * 32 * 32 / 7);
    Step_y.moveTo(-(y_1 - y));
    Step_y.setMaxSpeed(speedRun);
    Step_y.setAcceleration(maxaccel);

    // Step_z.moveTo(-(z_1 - z));
    Step_z.moveTo(z_1 - z);
    Step_z.setMaxSpeed(speedRun);
    Step_z.setAcceleration(maxaccel);

    // Serial.println((y_1 - y));
    // Serial.println((y_1 - y) + (z_1 - z));
    // Serial.println(Step_z.currentPosition());
    // Serial.println(-(90.0 / 360.0) * 200 * 32 * 32 / 7);
    while (Step_x.distanceToGo() != 0 or Step_y.distanceToGo() != 0 or Step_z.distanceToGo() != 0) {
      Step_x.setSpeed(speedRun);
      Step_x.runSpeedToPosition();

      Step_y.setSpeed(speedRun);
      Step_y.runSpeedToPosition();

      Step_z.setSpeed(speedRun);
      Step_z.runSpeedToPosition();

      update_giac_hut();
    }
  }

  void run_to_potision_MM(float x, float y, float z) {

    x = degtostep(x);
    y = degtostep(y);
    z = degtostep(z);


    long y_1 = ((HOME_ANGLE_Y / 360.0) * MICRO_STEP * TISO);  // 137 & 111 là giá trị bước của robot ở vị trí HOME
    long z_1 = ((HOME_ANGLE_Z / 360.0) * MICRO_STEP * TISO);  // 32/7 là tỉ số truyền của step và rô đai

    Step_x.moveTo(x);
    Step_x.setMaxSpeed(speedRun);
    Step_x.setAcceleration(maxaccel);
    // Serial.println(-(y_1 - y));
    // Serial.println(Step_y.currentPosition()); // theta hiện tại ( lun cập nhật )
    // Serial.println(-(90.0 / 360.0) * 200 * 32 * 32 / 7);
    Step_y.moveTo(-(y_1 - y));
    Step_y.setMaxSpeed(speedRun);
    Step_y.setAcceleration(maxaccel);

    // Step_z.moveTo(-(z_1 - z));
    Step_z.moveTo(z_1 - z);
    Step_z.setMaxSpeed(speedRun);
    Step_z.setAcceleration(maxaccel);

    // Serial.println((y_1 - y));
    // Serial.println((y_1 - y) + (z_1 - z));
    // Serial.println(Step_z.currentPosition());
    // Serial.println(-(90.0 / 360.0) * 200 * 32 * 32 / 7);
    while (Step_x.distanceToGo() != 0 or Step_y.distanceToGo() != 0 or Step_z.distanceToGo() != 0) {
      Step_x.setSpeed(speedRun);
      Step_x.runSpeedToPosition();

      Step_y.setSpeed(speedRun);
      Step_y.runSpeedToPosition();

      Step_z.setSpeed(speedRun);
      Step_z.runSpeedToPosition();
    }
  }

  void home_afterSethome() {
    // myservo.write(kep);
    Step_x.moveTo(0);
    Step_y.moveTo(0);
    Step_z.moveTo(0);
    while (Step_x.distanceToGo() != 0 or Step_y.distanceToGo() != 0 or Step_z.distanceToGo() != 0) {
      Step_x.setSpeed(speedRun / 3);
      Step_x.runSpeedToPosition();

      Step_y.setSpeed(speedRun / 3);
      Step_y.runSpeedToPosition();

      Step_z.setSpeed(speedRun / 3);
      Step_z.runSpeedToPosition();
    }
  }
  void PathPlan(float start[], float end[], unsigned long totalTime, double theta[]) {
    while (true) {
      // Thời gian tính bằng giây
      float currentTime = demThoiGian(totalTime);  // là thời gian chạy với totalTime là mili giây
      if (currentTime * 1000 >= totalTime) break;
      // Tính độ lớn của vector
      float l = sqrt(pow(end[0] - start[0], 2) + pow(end[1] - start[1], 2) + pow(end[2] - start[2], 2));  // pow là lũy thừa vd: 2^3 = pow(2, 3)

      // Tính các hệ số cho phương trình bậc 3
      float a0 = 0;
      float a1 = 0;
      float a2 = 3 * l / pow(totalTime / 1000, 2);
      float a3 = -2 * l / pow(totalTime / 1000, 3);

      // Tính giá trị q dựa trên thời gian currentTime
      float q = a3 * pow(currentTime, 3) + a2 * pow(currentTime, 2) + a1 * currentTime + a0;
      // Serial.print(" CurrentQ: ");
      // Serial.print(currentTime);
      // Tính tọa độ hiện tại
      float current[3];

      for (int j = 0; j < 3; j++) {
        current[j] = start[j] + ((end[j] - start[j]) / l) * q;
      }

      // Serial.print(" Current0: ");
      // Serial.print(current[0]);
      // Serial.print(" Current1: ");
      // Serial.print(current[1]);
      // Serial.print(" Current2: ");
      // Serial.println(current[2]);


      // Tính động học cho robot
      // invk(current[0], current[1], current[2], PITCH_ANGLE, theta);
      invk_Parallelogram(current[0], current[1], current[2], theta);
      // Serial.print(" CurrentTheta: ");
      // Serial.print(theta[0]);
      // Serial.print(" CurrentTheta: ");
      // Serial.print(theta[1]);
      // Serial.print(" CurrentTheta: ");
      // Serial.println(theta[2]);
      // Chạy đến vị trí chỉ định
      run_to_potision(theta[0], theta[1], theta[2]);
    }
  }

  void giac_hut(int action) {
    if (action != giac_hut_state) {
      giac_hut_state = action;
      if (giac_hut_state == 1) {
        digitalWrite(DC_hut, HIGH);
        digitalWrite(Van_hut, HIGH);
        giac_hut_start_time = millis();
      } else {
        digitalWrite(DC_hut, LOW);
        digitalWrite(Van_hut, LOW);
        giac_hut_start_time = 0;
      }
    }
  }
  void update_giac_hut() {
    if (giac_hut_state == 1 && giac_hut_start_time > 0) {
      if (millis() - giac_hut_start_time > 400) {
        digitalWrite(DC_hut, LOW);
        giac_hut_start_time = 0;
      }
    }
  }



  void placeObject(int shape) {
    switch (shape) {
      case 1:  // Hình vuông
        // Di chuyển đến trên vị trí thả (square)
        run_to_potision(0, 82.935342, 153.67);  // “trên”
        //delay(50);
        run_to_potision(0, 42.470378, 112.19);  // “hạ”
        //delay(50);
        // Tắt giác hút
        giac_hut(0);
        //delay(50);
        run_to_potision(0, 82.935342, 153.67);  // “trên”
        //delay(50);
        break;

      case 2:  // Hình tròn
        // Di chuyển đến trên vị trí thả (circle)
        run_to_potision(19.179008, 77.561375, 154.52);  // thay x2_top, y2_top, z2_top
        //delay(50);
        run_to_potision(19.179008, 40.019646, 116.00);  // thay x2_down, y2_down, z2_down
        //delay(50);
        // Tắt giác hút
        giac_hut(0);
        //delay(50);
        run_to_potision(19.179008, 77.561375, 154.52);  // thay x2_top, y2_top, z2_top
        //delay(50);
        break;

      case 3:  // Hình tam giác
        // Di chuyển đến trên vị trí thả (triangle)
        run_to_potision(34.286877, 68.675764, 156.91);  // thay x3_top, y3_top, z3_top
        //delay(50);
        run_to_potision(34.286877, 28.357696, 122.52);  // thay x3_down, y3_down, z3_down
        //delay(50);
        // Tắt giác hút
        giac_hut(0);
        //delay(50);
        run_to_potision(34.286877, 68.675764, 156.91);  // thay x3_top, y3_top, z3_top
        //delay(50);
        break;
    }

    // (Nếu cần) quay về vị trí chờ
    run_to_potision(90.0, 72.679488, 155.685843);
    //delay(50);
  }
};