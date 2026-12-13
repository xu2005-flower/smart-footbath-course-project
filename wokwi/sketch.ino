#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <OneWire.h>
#include <DallasTemperature.h>

// ---------------- 引脚定义 ----------------
const int pinTeach = 0;    // 示教/学习按键
const int pinReplay = 2;   // 复现/往返按键
const int pinWaterMin = 33;// 低水位开关
const int pinWaterMax = 32;// 高水位开关
const int pinHeat = 16;    // 加热指示 (红LED)
const int pinPump = 19;    // 气泵指示 (蓝LED)
const int pinVib = 23;     // 振动指示 (黄LED)
const int pinRedL = 5;     // 红光指示 (红LED)
const int pinBuzzer = 4;   // 蜂鸣器

// 编码器引脚
const int encL_CLK = 34, encL_DT = 35;
const int encR_CLK = 36, encR_DT = 39;

// DS18B20 温度引脚
const int pinTemp = 18;

// ---------------- 对象实例化 ----------------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
Adafruit_MPU6050 mpu;
OneWire oneWire(pinTemp);
DallasTemperature tempSensor(&oneWire);

// ---------------- 核心状态机与变量 ----------------
enum Mode { IDLE, TEACH, REPLAY, ERROR_STATE };
Mode currentMode = IDLE;

// 编码器脉冲计数 (中断更新)
volatile long pulseLeft = 0;
volatile long pulseRight = 0;

// 里程计与路径记录变量
struct Pose { float x; float y; float theta; };
Pose currentPose = {0.0, 0.0, 0.0};
const int MAX_POINTS = 500; // 仿真为了节省内存设为500，实机可设2000
Pose path[MAX_POINTS];
int pathCount = 0;

// 物理参数定义
const float WHEEL_CIRCUMFERENCE = 0.251; // 轮直径80mm，周长约0.251m
const float WHEEL_BASE = 0.260;          // 轮距 260mm
const int PULSE_PER_REV = 300;           // 假设电机每圈300个脉冲

// 计时器与温度
unsigned long lastTickTime = 0;
float currentTemp = 0.0;
const float TARGET_TEMP = 40.0; // 目标水温40度

// ---------------- 中断服务函数 (读取编码器) ----------------
void IRAM_ATTR isr_encL() {
  if (digitalRead(encL_CLK) == digitalRead(encL_DT)) pulseLeft++;
  else pulseLeft--;
}
void IRAM_ATTR isr_encR() {
  if (digitalRead(encR_CLK) == digitalRead(encR_DT)) pulseRight++;
  else pulseRight--;
}

// ---------------- 初始化 ----------------
void setup() {
  Serial.begin(115200);
  
  // 初始化引脚
  pinMode(pinTeach, INPUT_PULLUP);
  pinMode(pinReplay, INPUT_PULLUP);
  pinMode(pinWaterMin, INPUT_PULLUP);
  pinMode(pinWaterMax, INPUT_PULLUP);
  
  pinMode(pinHeat, OUTPUT);
  pinMode(pinPump, OUTPUT);
  pinMode(pinVib, OUTPUT);
  pinMode(pinRedL, OUTPUT);
  pinMode(pinBuzzer, OUTPUT);

  pinMode(encL_CLK, INPUT); pinMode(encL_DT, INPUT);
  pinMode(encR_CLK, INPUT); pinMode(encR_DT, INPUT);

  // 绑定编码器中断
  attachInterrupt(digitalPinToInterrupt(encL_CLK), isr_encL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encR_CLK), isr_encR, CHANGE);

  // 初始化 OLED
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("SSD1306 allocation failed"));
  }
  display.clearDisplay();
  display.setTextColor(WHITE);

  // 初始化 MPU6050
  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
  } else {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  }

  // 初始化温度计
  tempSensor.begin();

  // 蜂鸣器开机提示音
  tone(pinBuzzer, 1000, 200);
  Serial.println("System Initialized.");
}

// ---------------- 里程计与运动学推算 ----------------
void updateOdometry() {
  static long lastPulseL = 0;
  static long lastPulseR = 0;
  
  // 计算增量
  long dPulseL = pulseLeft - lastPulseL;
  long dPulseR = pulseRight - lastPulseR;
  lastPulseL = pulseLeft;
  lastPulseR = pulseRight;

  // 换算位移 (米)
  float dsL = (float)dPulseL / PULSE_PER_REV * WHEEL_CIRCUMFERENCE;
  float dsR = (float)dPulseR / PULSE_PER_REV * WHEEL_CIRCUMFERENCE;

  float ds = (dsL + dsR) / 2.0;               // 线位移
  float dTheta = (dsR - dsL) / WHEEL_BASE;    // 航向变化[cite: 1]

  // 更新当前位姿[cite: 1]
  currentPose.x += ds * cos(currentPose.theta);
  currentPose.y += ds * sin(currentPose.theta);
  currentPose.theta += dTheta;
}

// ---------------- 屏幕 UI 更新 ----------------
void updateDisplay() {
  display.clearDisplay();
  
  // 显示模式
  display.setCursor(0, 0);
  display.print("Mode: ");
  if (currentMode == IDLE) display.print("IDLE");
  else if (currentMode == TEACH) display.print("TEACHING...");
  else if (currentMode == REPLAY) display.print("REPLAYING");
  else display.print("ERROR/TILT!");

  // 显示水温
  display.setCursor(0, 15);
  display.print("Temp: ");
  display.print(currentTemp, 1);
  display.print(" C");

  // 显示路径点数量
  display.setCursor(0, 30);
  display.print("Path Pts: ");
  display.print(pathCount);
  display.print("/");
  display.print(MAX_POINTS);

  // 显示当前坐标推算
  display.setCursor(0, 45);
  display.print("X:"); display.print(currentPose.x, 2);
  display.print(" Y:"); display.print(currentPose.y, 2);

  display.display();
}

// ---------------- 主循环 ----------------
void loop() {
  unsigned long currentTime = millis();

  // 1. 按键逻辑 (防抖略，直接判断)
  if (digitalRead(pinTeach) == LOW) {
    if (currentMode != TEACH) {
      currentMode = TEACH;
      pathCount = 0; // 清空路径
      currentPose = {0,0,0}; // 原点重置
      tone(pinBuzzer, 1500, 100);
      delay(300); // 简单防抖
    }
  }
  if (digitalRead(pinReplay) == LOW) {
    if (currentMode != REPLAY && pathCount > 0) {
      currentMode = REPLAY;
      tone(pinBuzzer, 2000, 100);
      delay(300);
    }
  }

  // 2. 固定周期任务 (50ms 采样与记录)[cite: 1]
  if (currentTime - lastTickTime >= 50) {
    lastTickTime = currentTime;
    
    updateOdometry(); // 推算坐标

    // 如果处于示教模式，记录点位[cite: 1]
    if (currentMode == TEACH && pathCount < MAX_POINTS) {
      path[pathCount] = currentPose;
      pathCount++;
    }

    // 如果处于复现模式，纯追踪算法模拟 (此处仅做状态指示)[cite: 1]
    if (currentMode == REPLAY) {
      // 仿真环境中无法真实跑车，闪烁蜂鸣器与LED模拟正在"照着走"
      digitalWrite(pinPump, (millis()/200)%2);
    } else {
      digitalWrite(pinPump, LOW);
    }
  }

  // 3. 安全检测与恒温控制
  tempSensor.requestTemperatures();
  currentTemp = tempSensor.getTempCByIndex(0);

  // IMU 倾覆检测[cite: 1]
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  // a.acceleration.x/y > 4.9 约等于 > 30度倾斜
  if (abs(a.acceleration.x) > 5.0 || abs(a.acceleration.y) > 5.0) {
    currentMode = ERROR_STATE; 
    digitalWrite(pinHeat, LOW); // 立即关热[cite: 1]
    tone(pinBuzzer, 500, 500);  // 报错音
  }

  // 防干烧检测 (水位)[cite: 1]
  bool hasWater = (digitalRead(pinWaterMin) == LOW); 

  // PID/恒温控制模拟：有水且温度低，且没在移动时才加热[cite: 1]
  if (currentMode == IDLE && hasWater && currentTemp < TARGET_TEMP) {
    digitalWrite(pinHeat, HIGH); // 开启加热指示灯
  } else {
    digitalWrite(pinHeat, LOW);
  }

  // 4. 刷新屏幕
  updateDisplay();
}
