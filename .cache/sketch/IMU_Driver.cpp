#line 1 "D:\\2codeME\\1无人机项目\\Arduino_ESP32C3_IMU - 副本20250825\\ESP32S3_IMU_Servo_MPU6500\\IMU_Driver.cpp"
/**
 * @file IMU_Driver.cpp
 * @brief IMU传感器驱动实现 (Arduino版本) - MPU6500
 * @author ESP32S3 IMU Servo Integration Project
 */

#include "IMU_Driver.h"

/**
 * @brief 构造函数
 */
IMU_Driver::IMU_Driver(uint8_t addr) {
    deviceAddress = addr;
    gyroScale = 131.0f;    // ±250°/s时的LSB/(°/s) (32768/250)
    accelScale = 16384.0f; // ±2g时的LSB/g (32768/2)
}

/**
 * @brief 初始化IMU传感器
 */
bool IMU_Driver::begin() {
    // 检查设备连接
    if (!testConnection()) {
        Serial.println("错误: 无法检测到MPU6500设备");
        return false;
    }

    Serial.print("检测到MPU6500设备，ID: 0x");
    Serial.println(getDeviceID(), HEX);

    // 复位设备
    reset();
    delay(100); // 等待复位完成

    // 使用标准初始化方法 (参考MPU6050库)
    initialize();

    delay(50); // 等待配置生效

    Serial.println("MPU6500初始化完成");
    return true;
}

/**
 * @brief 标准初始化方法 (兼容MPU6050库)
 */
void IMU_Driver::initialize() {
    // 设置时钟源为X轴陀螺仪PLL (参考MPU6050库)
    setClockSource(MPU6500_CLOCK_PLL_XGYRO);
    
    // 设置陀螺仪量程为±250°/s
    setFullScaleGyroRange(GYRO_RANGE_250DPS);
    
    // 设置加速度计量程为±2g
    setFullScaleAccelRange(ACCEL_RANGE_2G);
    
    // 禁用睡眠模式
    setSleepEnabled(false);
    
    // 设置采样率 (1kHz / (1 + 9) = 100Hz)
    setSampleRate(9);

    // 设置数字低通滤波器 (42Hz)
    setDLPF(MPU6500_DLPF_BW_42);
    
    // 设置加速度计数字低通滤波器 (41Hz)
    setAccelDLPF(MPU6500_ACCEL_DLPF_41);
}

/**
 * @brief 读取IMU数据
 */
bool IMU_Driver::readData(float& accel_x, float& accel_y, float& accel_z,
                         float& gyro_x, float& gyro_y, float& gyro_z) {
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    
    if (!readRawData(accel_raw, gyro_raw)) {
        return false;
    }
    
    // 转换为物理单位
    accel_x = accel_raw[0] / accelScale;
    accel_y = accel_raw[1] / accelScale;
    accel_z = accel_raw[2] / accelScale;
    
    gyro_x = gyro_raw[0] / gyroScale;
    gyro_y = gyro_raw[1] / gyroScale;
    gyro_z = gyro_raw[2] / gyroScale;
    
    return true;
}

/**
 * @brief 读取原始数据
 */
bool IMU_Driver::readRawData(int16_t accel_raw[3], int16_t gyro_raw[3]) {
    uint8_t buffer[14];

    // 从MPU6500_ACCEL_XOUT_H开始连续读取14个字节
    // 0x3B-0x40: 加速度计数据 (X, Y, Z) - 大端格式
    // 0x41-0x42: 温度数据
    // 0x43-0x48: 陀螺仪数据 (X, Y, Z) - 大端格式
    if (!readRegisters(MPU6500_ACCEL_XOUT_H, buffer, 14)) {
        return false;
    }

    // 组合高低字节 (大端格式: 高字节在前，低字节在后)
    accel_raw[0] = (int16_t)((buffer[0] << 8) | buffer[1]);   // ACCEL_X
    accel_raw[1] = (int16_t)((buffer[2] << 8) | buffer[3]);   // ACCEL_Y
    accel_raw[2] = (int16_t)((buffer[4] << 8) | buffer[5]);   // ACCEL_Z

    // 跳过温度数据 (buffer[6], buffer[7])
    gyro_raw[0] = (int16_t)((buffer[8] << 8) | buffer[9]);    // GYRO_X
    gyro_raw[1] = (int16_t)((buffer[10] << 8) | buffer[11]);  // GYRO_Y
    gyro_raw[2] = (int16_t)((buffer[12] << 8) | buffer[13]);  // GYRO_Z

    return true;
}

/**
 * @brief 检查设备连接
 */
bool IMU_Driver::testConnection() {
    uint8_t deviceID = getDeviceID();
    return (deviceID == MPU6500_DEVICE_ID);
}

/**
 * @brief 设置陀螺仪量程
 */
bool IMU_Driver::setGyroRange(uint8_t range) {
    if (!writeRegister(MPU6500_GYRO_CONFIG, range)) {
        return false;
    }

    // 更新量程转换因子
    switch (range) {
        case GYRO_RANGE_250DPS:
            gyroScale = 131.0f;     // 32768/250
            break;
        case GYRO_RANGE_500DPS:
            gyroScale = 65.5f;      // 32768/500
            break;
        case GYRO_RANGE_1000DPS:
            gyroScale = 32.8f;      // 32768/1000
            break;
        case GYRO_RANGE_2000DPS:
            gyroScale = 16.4f;      // 32768/2000
            break;
        default:
            return false;
    }

    return true;
}

/**
 * @brief 设置加速度计量程
 */
bool IMU_Driver::setAccelRange(uint8_t range) {
    if (!writeRegister(MPU6500_ACCEL_CONFIG, range)) {
        return false;
    }

    // 更新量程转换因子
    switch (range) {
        case ACCEL_RANGE_2G:
            accelScale = 16384.0f;  // 32768/2
            break;
        case ACCEL_RANGE_4G:
            accelScale = 8192.0f;   // 32768/4
            break;
        case ACCEL_RANGE_8G:
            accelScale = 4096.0f;   // 32768/8
            break;
        case ACCEL_RANGE_16G:
            accelScale = 2048.0f;   // 32768/16
            break;
        default:
            return false;
    }

    return true;
}

/**
 * @brief 获取设备ID
 */
uint8_t IMU_Driver::getDeviceID() {
    return readRegister(MPU6500_WHO_AM_I);
}

/**
 * @brief 读取温度数据
 */
float IMU_Driver::getTemperature() {
    uint8_t temp_data[2];
    
    // 读取温度数据 (大端格式)
    if (readRegisters(MPU6500_TEMP_OUT_H, temp_data, 2)) {
        int16_t temp_raw = (int16_t)((temp_data[0] << 8) | temp_data[1]);
        
        // 根据MPU6500数据手册公式计算温度
        // Temperature in degrees C = (TEMP_OUT Register Value as a signed quantity)/333.87 + 21.0
        return (temp_raw / 333.87f) + 21.0f;
    }

    return 0.0;
}

/**
 * @brief 设置睡眠模式
 */
void IMU_Driver::setSleepEnabled(bool enabled) {
    uint8_t reg_data = readRegister(MPU6500_PWR_MGMT_1);
    if (enabled) {
        reg_data |= 0x40;  // 设置睡眠位
    } else {
        reg_data &= 0xBF;  // 清除睡眠位
    }
    writeRegister(MPU6500_PWR_MGMT_1, reg_data);
}

/**
 * @brief 设置全量程陀螺仪范围 (兼容MPU6050库)
 */
void IMU_Driver::setFullScaleGyroRange(uint8_t range) {
    setGyroRange(range);
}

/**
 * @brief 设置全量程加速度计范围 (兼容MPU6050库)
 */
void IMU_Driver::setFullScaleAccelRange(uint8_t range) {
    setAccelRange(range);
}

/**
 * @brief 写寄存器
 */
bool IMU_Driver::writeRegister(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(deviceAddress);
    Wire.write(reg);
    Wire.write(value);
    return (Wire.endTransmission() == 0);
}

/**
 * @brief 读单个寄存器
 */
uint8_t IMU_Driver::readRegister(uint8_t reg) {
    Wire.beginTransmission(deviceAddress);
    Wire.write(reg);
    if (Wire.endTransmission() != 0) {
        return 0;
    }
    
    Wire.requestFrom(deviceAddress, (uint8_t)1);
    if (Wire.available()) {
        return Wire.read();
    }
    return 0;
}

/**
 * @brief 读多个寄存器
 */
bool IMU_Driver::readRegisters(uint8_t reg, uint8_t* buffer, uint8_t length) {
    Wire.beginTransmission(deviceAddress);
    Wire.write(reg);
    if (Wire.endTransmission() != 0) {
        return false;
    }
    
    Wire.requestFrom(deviceAddress, length);
    uint8_t i = 0;
    while (Wire.available() && i < length) {
        buffer[i++] = Wire.read();
    }
    
    return (i == length);
}

/**
 * @brief 组合高低字节
 */
int16_t IMU_Driver::combineBytes(uint8_t high, uint8_t low) {
    return (int16_t)((high << 8) | low);
}

/**
 * @brief 复位设备
 */
void IMU_Driver::reset() {
    // 写入复位位
    writeRegister(MPU6500_PWR_MGMT_1, 0x80);
    delay(100);

    // 清除睡眠模式
    writeRegister(MPU6500_PWR_MGMT_1, 0x00);
    delay(100);
}

/**
 * @brief 配置加速度计
 */
void IMU_Driver::configAccelerometer() {
    // 设置加速度计量程为±2g
    setAccelRange(ACCEL_RANGE_2G);
}

/**
 * @brief 配置陀螺仪
 */
void IMU_Driver::configGyroscope() {
    // 设置陀螺仪量程为±250°/s
    setGyroRange(GYRO_RANGE_250DPS);
}

/**
 * @brief 设置采样率
 */
void IMU_Driver::setSampleRate(uint8_t rate) {
    writeRegister(MPU6500_SMPLRT_DIV, rate);
}

/**
 * @brief 设置时钟源
 */
void IMU_Driver::setClockSource(uint8_t source) {
    uint8_t reg_data = readRegister(MPU6500_PWR_MGMT_1);
    reg_data = (reg_data & 0xF8) | source;
    writeRegister(MPU6500_PWR_MGMT_1, reg_data);
}

/**
 * @brief 设置数字低通滤波器
 */
void IMU_Driver::setDLPF(uint8_t bandwidth) {
    writeRegister(MPU6500_CONFIG, bandwidth);
}

/**
 * @brief 设置加速度计数字低通滤波器 (MPU6500特有)
 */
void IMU_Driver::setAccelDLPF(uint8_t bandwidth) {
    uint8_t reg_data = readRegister(MPU6500_ACCEL_CONFIG2);
    reg_data = (reg_data & 0xF8) | bandwidth;
    writeRegister(MPU6500_ACCEL_CONFIG2, reg_data);
}
