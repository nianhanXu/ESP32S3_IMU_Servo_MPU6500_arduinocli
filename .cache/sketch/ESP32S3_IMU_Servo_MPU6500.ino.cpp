#include <Arduino.h>
#line 1 "D:\\2codeME\\1无人机项目\\Arduino_ESP32C3_IMU - 副本20250825\\ESP32S3_IMU_Servo_MPU6500\\ESP32S3_IMU_Servo_MPU6500.ino"
/**
 * @file ESP32S3_IMU_Servo_Integrated.ino
 * @brief ESP32S3 IMU检测与舵机控制整合项目
 * @author ESP32S3 Integration Project
 * @version 1.0
 * @date 2025-01-24
 *
 * 整合SH5001 IMU姿态检测和舵机控制功能
 * - IMU数据通过串口发送用于3D可视化
 * - 舵机1和舵机2依次旋转180度后回到原位
 */

#include <Wire.h>
#include <ESP32Servo.h>
#include "Fusion.h"
#include "IMU_Driver.h"

// 日志标签
const char* TAG = "IMU_SERVO_INTEGRATED";

// IMU数据采样周期 (100Hz = 10ms)
#define SAMPLE_PERIOD_MS    10
#define SAMPLE_PERIOD_S     (SAMPLE_PERIOD_MS / 1000.0f)

// ESP32S3引脚定义
#define SDA_PIN 8    // I2C数据引脚 (GPIO8)
#define SCL_PIN 9    // I2C时钟引脚 (GPIO9)

// 舵机引脚定义 (ESP32S3)
#define SERVO1_PIN 10   // 舵机1信号引脚 (GPIO10)
#define SERVO2_PIN 11   // 舵机2信号引脚 (GPIO11)
// 不使用舵机3，按需求只控制两个舵机

// 舵机控制参数
#define SERVO_MOVE_DELAY 20    // 舵机移动延时(毫秒)
#define SERVO_ANGLE_STEP 2     // 每次移动的角度步长
#define SERVO_PAUSE_TIME 1000  // 舵机到达目标位置后的暂停时间

// 全局变量 - IMU相关
FusionAhrs ahrs;
IMU_Driver imu;
unsigned long lastSampleTime = 0;

// 全局变量 - IMU校准偏置
float accelBias[3] = {0.0f, 0.0f, 0.0f}; // 加速度计零偏: [X, Y, Z]
float gyroBias[3] = {0.0f, 0.0f, 0.0f};  // 陀螺仪零偏: [X, Y, Z]
bool isCalibrated = false; // 校准标志位

// 全局变量 - 舵机相关
Servo servo1;
Servo servo2;

// 舵机状态枚举
enum ServoState {
  SERVO_IDLE,           // 空闲状态
  SERVO1_MOVING_TO_180, // 舵机1移动到180度
  SERVO1_PAUSE_AT_180,  // 舵机1在180度暂停
  SERVO1_MOVING_TO_0,   // 舵机1回到0度
  SERVO1_PAUSE_AT_0,    // 舵机1在0度暂停
  SERVO2_MOVING_TO_180, // 舵机2移动到180度
  SERVO2_PAUSE_AT_180,  // 舵机2在180度暂停
  SERVO2_MOVING_TO_0,   // 舵机2回到0度
  SERVO2_PAUSE_AT_0     // 舵机2在0度暂停
};

// 舵机控制变量
ServoState currentServoState = SERVO_IDLE;
int servo1_angle = 0;
int servo2_angle = 0;
unsigned long lastServoMoveTime = 0;
unsigned long servoPauseStartTime = 0;

// 函数声明
void initializeFusion();
void processSensorData(float accel_x, float accel_y, float accel_z, float gyro_x, float gyro_y, float gyro_z);
void printResults();
void updateServoControl(unsigned long currentTime);
void calibrateIMU(uint16_t samples = 1000);
void applyCalibration(float &ax, float &ay, float &az, float &gx, float &gy, float &gz);

/**
 * @brief Arduino初始化函数
 */
#line 84 "D:\\2codeME\\1无人机项目\\Arduino_ESP32C3_IMU - 副本20250825\\ESP32S3_IMU_Servo_MPU6500\\ESP32S3_IMU_Servo_MPU6500.ino"
void setup();
#line 150 "D:\\2codeME\\1无人机项目\\Arduino_ESP32C3_IMU - 副本20250825\\ESP32S3_IMU_Servo_MPU6500\\ESP32S3_IMU_Servo_MPU6500.ino"
void loop();
#line 338 "D:\\2codeME\\1无人机项目\\Arduino_ESP32C3_IMU - 副本20250825\\ESP32S3_IMU_Servo_MPU6500\\ESP32S3_IMU_Servo_MPU6500.ino"
void calibrateIMU(uint16_t samples);
#line 84 "D:\\2codeME\\1无人机项目\\Arduino_ESP32C3_IMU - 副本20250825\\ESP32S3_IMU_Servo_MPU6500\\ESP32S3_IMU_Servo_MPU6500.ino"
void setup() {
  // 初始化串口
  Serial.begin(115200);
  while (!Serial) {
    delay(10);
  }
  
  Serial.println("========================================");
  Serial.println("ESP32S3 IMU+舵机整合项目启动");
  Serial.println("========================================");
  
  // 初始化I2C
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000); // 400kHz
  
  Serial.println("I2C总线初始化完成");
  
  // 初始化IMU传感器
  if (!imu.begin()) {
    Serial.println("错误: IMU初始化失败!");
    Serial.println("请检查:");
    Serial.println("1. MPU9250连接是否正确");
    Serial.println("2. I2C引脚配置 (SDA=GPIO8, SCL=GPIO9)");
    Serial.println("3. 传感器供电是否正常");
    Serial.println("4. I2C地址设置 (AD0=GND时为0x68, AD0=VCC时为0x69)");
    while (1) {
      delay(1000);
    }
  }
  
  Serial.println("IMU传感器初始化成功");
  
  // 立即执行IMU校准！这是关键步骤。
  calibrateIMU(500); // 采集500个样本进行校准（约5秒）

  // 初始化Fusion AHRS算法
  initializeFusion();
  
  Serial.println("Fusion AHRS算法初始化完成");
  
  // 初始化舵机
  servo1.attach(SERVO1_PIN);
  servo2.attach(SERVO2_PIN);
  
  // 设置舵机初始位置
  servo1.write(0);
  servo2.write(0);
  servo1_angle = 0;
  servo2_angle = 0;
  
  Serial.println("舵机初始化完成");
  Serial.println("系统准备就绪，开始数据采集和舵机控制...");
  Serial.println("========================================");
  
  lastSampleTime = millis();
  lastServoMoveTime = millis();
  
  // 延时后开始舵机控制序列
  delay(2000);
  currentServoState = SERVO1_MOVING_TO_180;
  servoPauseStartTime = millis();
}

/**
 * @brief Arduino主循环函数
 */
void loop() {
  unsigned long currentTime = millis();
  
  // IMU数据采集和输出 (100Hz)
  if (currentTime - lastSampleTime >= SAMPLE_PERIOD_MS) {
    lastSampleTime = currentTime;
    
    // 读取IMU数据
    float accel_x, accel_y, accel_z;
    float gyro_x, gyro_y, gyro_z;
    
    if (imu.readData(accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z)) {
      // 应用校准偏置！减去零漂
      applyCalibration(accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z);
      
      // 处理传感器数据
      processSensorData(accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z);
      
      // 输出四元数数据用于3D可视化
      printResults();
    } else {
      Serial.println("警告: 读取IMU数据失败");
    }
  }
  
  // 舵机控制逻辑
  updateServoControl(currentTime);
  
  // 短暂延时，避免占用过多CPU
  delay(1);
}

/**
 * @brief 初始化Fusion AHRS算法
 */
void initializeFusion() {
  // 初始化AHRS算法
  FusionAhrsInitialise(&ahrs);
  
  // 设置AHRS算法参数
  const FusionAhrsSettings settings = {
    .convention = FusionConventionNwu,          // 北-西-上坐标系
    .gain = 0.5f,                               // 融合增益
    .gyroscopeRange = 2000.0f,                  // 陀螺仪量程 (度/秒)
    .accelerationRejection = 10.0f,             // 加速度拒绝阈值 (度)
    .magneticRejection = 10.0f,                 // 磁场拒绝阈值 (度)
    .recoveryTriggerPeriod = 5 * (1000 / SAMPLE_PERIOD_MS), // 恢复触发周期 (5秒)
  };
  
  FusionAhrsSetSettings(&ahrs, &settings);
}

/**
 * @brief 处理传感器数据
 */
void processSensorData(float accel_x, float accel_y, float accel_z,
                      float gyro_x, float gyro_y, float gyro_z) {
  // 准备Fusion库所需的数据格式
  const FusionVector gyroscope = {
    .axis = {gyro_x, gyro_y, gyro_z}
  };
  const FusionVector accelerometer = {
    .axis = {accel_x, accel_y, accel_z}
  };
  // 更新AHRS算法 (仅使用陀螺仪和加速度计)
  FusionAhrsUpdateNoMagnetometer(&ahrs, gyroscope, accelerometer, SAMPLE_PERIOD_S);
}

/**
 * @brief 打印IMU结果 (四元数格式用于3D可视化)
 */
void printResults() {
  // 获取四元数
  const FusionQuaternion quaternion = FusionAhrsGetQuaternion(&ahrs);

  // 输出四元数格式，用于3D可视化
  Serial.print(quaternion.element.w, 4);
  Serial.print(",");
  Serial.print(quaternion.element.x, 4);
  Serial.print(",");
  Serial.print(quaternion.element.y, 4);
  Serial.print(",");
  Serial.print(quaternion.element.z, 4);
  Serial.print("\n");
}

/**
 * @brief 更新舵机控制逻辑
 */
void updateServoControl(unsigned long currentTime) {
  // 检查是否到了舵机移动时间
  if (currentTime - lastServoMoveTime < SERVO_MOVE_DELAY) {
    return;
  }
  
  lastServoMoveTime = currentTime;
  
  switch (currentServoState) {
    case SERVO_IDLE:
      // 空闲状态，等待开始
      break;
      
    case SERVO1_MOVING_TO_180:
      // 舵机1移动到180度
      if (servo1_angle < 180) {
        servo1_angle += SERVO_ANGLE_STEP;
        if (servo1_angle > 180) servo1_angle = 180;
        servo1.write(servo1_angle);
      } else {
        // 到达180度，开始暂停
        currentServoState = SERVO1_PAUSE_AT_180;
        servoPauseStartTime = currentTime;
      }
      break;
      
    case SERVO1_PAUSE_AT_180:
      // 舵机1在180度暂停
      if (currentTime - servoPauseStartTime >= SERVO_PAUSE_TIME) {
        currentServoState = SERVO1_MOVING_TO_0;
      }
      break;
      
    case SERVO1_MOVING_TO_0:
      // 舵机1回到0度
      if (servo1_angle > 0) {
        servo1_angle -= SERVO_ANGLE_STEP;
        if (servo1_angle < 0) servo1_angle = 0;
        servo1.write(servo1_angle);
      } else {
        // 回到0度，开始暂停
        currentServoState = SERVO1_PAUSE_AT_0;
        servoPauseStartTime = currentTime;
      }
      break;
      
    case SERVO1_PAUSE_AT_0:
      // 舵机1在0度暂停
      if (currentTime - servoPauseStartTime >= SERVO_PAUSE_TIME) {
        currentServoState = SERVO2_MOVING_TO_180;
      }
      break;
      
    case SERVO2_MOVING_TO_180:
      // 舵机2移动到180度
      if (servo2_angle < 180) {
        servo2_angle += SERVO_ANGLE_STEP;
        if (servo2_angle > 180) servo2_angle = 180;
        servo2.write(servo2_angle);
      } else {
        // 到达180度，开始暂停
        currentServoState = SERVO2_PAUSE_AT_180;
        servoPauseStartTime = currentTime;
      }
      break;
      
    case SERVO2_PAUSE_AT_180:
      // 舵机2在180度暂停
      if (currentTime - servoPauseStartTime >= SERVO_PAUSE_TIME) {
        currentServoState = SERVO2_MOVING_TO_0;
      }
      break;
      
    case SERVO2_MOVING_TO_0:
      // 舵机2回到0度
      if (servo2_angle > 0) {
        servo2_angle -= SERVO_ANGLE_STEP;
        if (servo2_angle < 0) servo2_angle = 0;
        servo2.write(servo2_angle);
      } else {
        // 回到0度，开始暂停
        currentServoState = SERVO2_PAUSE_AT_0;
        servoPauseStartTime = currentTime;
      }
      break;
      
    case SERVO2_PAUSE_AT_0:
      // 舵机2在0度暂停，然后重新开始循环
      if (currentTime - servoPauseStartTime >= SERVO_PAUSE_TIME ) {
        currentServoState = SERVO1_MOVING_TO_180;
      }
      break;
  }
}

/**
 * @brief 校准IMU传感器，计算零偏
 * @param samples 需要采集的样本数量（样本越多，校准越精确，但时间越长）
 */
void calibrateIMU(uint16_t samples) {
  Serial.println("\n开始IMU校准...");
  Serial.println("请确保传感器绝对静止并水平放置！");
  Serial.println("校准进行中...");

  float tempAccel[3] = {0.0f, 0.0f, 0.0f};
  float tempGyro[3] = {0.0f, 0.0f, 0.0f};

  // 丢弃前50个样本，等待传感器稳定
  for (int i = 0; i < 50; i++) {
    float ax, ay, az, gx, gy, gz;
    imu.readData(ax, ay, az, gx, gy, gz);
    delay(5);
  }

  // 采集指定数量的样本并累加
  for (uint16_t i = 0; i < samples; i++) {
    float ax, ay, az, gx, gy, gz;
    if (imu.readData(ax, ay, az, gx, gy, gz)) {
      tempAccel[0] += ax;
      tempAccel[1] += ay;
      tempAccel[2] += az;
      
      tempGyro[0] += gx;
      tempGyro[1] += gy;
      tempGyro[2] += gz;
    }
    delay(SAMPLE_PERIOD_MS); // 按照采样周期等待
    
    // 显示进度
    if (i % 100 == 0) {
      Serial.print(".");
    }
  }

  // 计算平均值，得到零偏
  for (int i = 0; i < 3; i++) {
    accelBias[i] = tempAccel[i] / samples;
    gyroBias[i] = tempGyro[i] / samples;
  }

  Serial.println("\n校准完成！偏置值如下：");
  Serial.print("加速度计零偏 [X, Y, Z]: ");
  Serial.print(accelBias[0], 6); Serial.print(", ");
  Serial.print(accelBias[1], 6); Serial.print(", ");
  Serial.println(accelBias[2], 6);
  
  Serial.print("陀螺仪零偏    [X, Y, Z]: ");
  Serial.print(gyroBias[0], 6); Serial.print(", ");
  Serial.print(gyroBias[1], 6); Serial.print(", ");
  Serial.println(gyroBias[2], 6);
  Serial.println("这些值已保存，将在后续数据中自动扣除。\n");

  isCalibrated = true; // 设置校准标志
}

/**
 * @brief 应用校准偏置到原始数据
 * @param ax 原始加速度X轴数据
 * @param ay 原始加速度Y轴数据
 * @param az 原始加速度Z轴数据
 * @param gx 原始陀螺仪X轴数据
 * @param gy 原始陀螺仪Y轴数据
 * @param gz 原始陀螺仪Z轴数据
 */
void applyCalibration(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  if (!isCalibrated) {
    return; // 如果未校准，直接返回原始数据
  }
  
  // 应用校准：原始数据减去零偏
  ax = ax - accelBias[0];
  ay = ay - accelBias[1];
  az = az - accelBias[2];
  
  gx = gx - gyroBias[0];
  gy = gy - gyroBias[1];
  gz = gz - gyroBias[2];
}
