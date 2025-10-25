#line 1 "D:\\2codeME\\1无人机项目\\Arduino_ESP32C3_IMU - 副本20250825\\ESP32S3_IMU_Servo_MPU6500\\IMU_Driver.h"
/**
 * @file IMU_Driver.h
 * @brief IMU传感器驱动头文件 (Arduino版本) - MPU6500
 * @author ESP32S3 IMU Servo Integration Project
 */

#ifndef IMU_DRIVER_H
#define IMU_DRIVER_H

#include <Arduino.h>
#include <Wire.h>

// MPU6500寄存器地址 (与MPU6050基本相同)
#define MPU6500_ADDR            0x68    // MPU6500 I2C地址 (AD0=GND)
#define MPU6500_ADDR_ALT        0x69    // MPU6500 I2C地址 (AD0=VCC)
#define MPU6500_WHO_AM_I        0x75    // 设备ID寄存器
#define MPU6500_DEVICE_ID       0x70    // MPU6500设备ID

// 数据寄存器
#define MPU6500_ACCEL_XOUT_H    0x3B    // 加速度计X轴高字节
#define MPU6500_ACCEL_XOUT_L    0x3C    // 加速度计X轴低字节
#define MPU6500_ACCEL_YOUT_H    0x3D    // 加速度计Y轴高字节
#define MPU6500_ACCEL_YOUT_L    0x3E    // 加速度计Y轴低字节
#define MPU6500_ACCEL_ZOUT_H    0x3F    // 加速度计Z轴高字节
#define MPU6500_ACCEL_ZOUT_L    0x40    // 加速度计Z轴低字节
#define MPU6500_TEMP_OUT_H      0x41    // 温度高字节
#define MPU6500_TEMP_OUT_L      0x42    // 温度低字节
#define MPU6500_GYRO_XOUT_H     0x43    // 陀螺仪X轴高字节
#define MPU6500_GYRO_XOUT_L     0x44    // 陀螺仪X轴低字节
#define MPU6500_GYRO_YOUT_H     0x45    // 陀螺仪Y轴高字节
#define MPU6500_GYRO_YOUT_L     0x46    // 陀螺仪Y轴低字节
#define MPU6500_GYRO_ZOUT_H     0x47    // 陀螺仪Z轴高字节
#define MPU6500_GYRO_ZOUT_L     0x48    // 陀螺仪Z轴低字节

// 配置寄存器
#define MPU6500_SMPLRT_DIV      0x19    // 采样率分频器
#define MPU6500_CONFIG          0x1A    // 配置寄存器
#define MPU6500_GYRO_CONFIG     0x1B    // 陀螺仪配置寄存器
#define MPU6500_ACCEL_CONFIG    0x1C    // 加速度计配置寄存器
#define MPU6500_ACCEL_CONFIG2   0x1D    // 加速度计配置寄存器2
#define MPU6500_PWR_MGMT_1      0x6B    // 电源管理寄存器1
#define MPU6500_PWR_MGMT_2      0x6C    // 电源管理寄存器2
#define MPU6500_INT_PIN_CFG     0x37    // 中断引脚配置寄存器

// 量程配置 - 陀螺仪
#define GYRO_RANGE_250DPS       0x00    // ±250°/s
#define GYRO_RANGE_500DPS       0x08    // ±500°/s
#define GYRO_RANGE_1000DPS      0x10    // ±1000°/s
#define GYRO_RANGE_2000DPS      0x18    // ±2000°/s

// 量程配置 - 加速度计
#define ACCEL_RANGE_2G          0x00    // ±2g
#define ACCEL_RANGE_4G          0x08    // ±4g
#define ACCEL_RANGE_8G          0x10    // ±8g
#define ACCEL_RANGE_16G         0x18    // ±16g

// 时钟源配置
#define MPU6500_CLOCK_INTERNAL  0x00    // 内部时钟
#define MPU6500_CLOCK_PLL_XGYRO 0x01    // X轴陀螺仪PLL
#define MPU6500_CLOCK_PLL_YGYRO 0x02    // Y轴陀螺仪PLL
#define MPU6500_CLOCK_PLL_ZGYRO 0x03    // Z轴陀螺仪PLL

// 数字低通滤波器配置
#define MPU6500_DLPF_BW_256     0x00    // 256Hz带宽
#define MPU6500_DLPF_BW_188     0x01    // 188Hz带宽
#define MPU6500_DLPF_BW_98      0x02    // 98Hz带宽
#define MPU6500_DLPF_BW_42      0x03    // 42Hz带宽
#define MPU6500_DLPF_BW_20      0x04    // 20Hz带宽
#define MPU6500_DLPF_BW_10      0x05    // 10Hz带宽
#define MPU6500_DLPF_BW_5       0x06    // 5Hz带宽

// 加速度计数字低通滤波器配置 (MPU6500特有)
#define MPU6500_ACCEL_DLPF_460  0x00    // 460Hz带宽
#define MPU6500_ACCEL_DLPF_184  0x01    // 184Hz带宽
#define MPU6500_ACCEL_DLPF_92   0x02    // 92Hz带宽
#define MPU6500_ACCEL_DLPF_41   0x03    // 41Hz带宽
#define MPU6500_ACCEL_DLPF_20   0x04    // 20Hz带宽
#define MPU6500_ACCEL_DLPF_10   0x05    // 10Hz带宽
#define MPU6500_ACCEL_DLPF_5    0x06    // 5Hz带宽

/**
 * @brief IMU驱动类
 */
class IMU_Driver {
private:
    uint8_t deviceAddress;
    float gyroScale;    // 陀螺仪量程转换因子
    float accelScale;   // 加速度计量程转换因子

    // 私有方法
    bool writeRegister(uint8_t reg, uint8_t value);
    uint8_t readRegister(uint8_t reg);
    bool readRegisters(uint8_t reg, uint8_t* buffer, uint8_t length);
    int16_t combineBytes(uint8_t high, uint8_t low);

    // MPU6500特有的私有方法
    void reset();
    void configAccelerometer();
    void configGyroscope();
    void setSampleRate(uint8_t rate);
    void setClockSource(uint8_t source);
    void setDLPF(uint8_t bandwidth);
    void setAccelDLPF(uint8_t bandwidth);

public:
    /**
     * @brief 构造函数
     * @param addr I2C设备地址 (默认0x68)
     */
    IMU_Driver(uint8_t addr = MPU6500_ADDR);
    
    /**
     * @brief 初始化IMU传感器
     * @return true 成功，false 失败
     */
    bool begin();
    
    /**
     * @brief 读取IMU数据
     * @param accel_x 加速度计X轴输出 (g)
     * @param accel_y 加速度计Y轴输出 (g)
     * @param accel_z 加速度计Z轴输出 (g)
     * @param gyro_x 陀螺仪X轴输出 (度/秒)
     * @param gyro_y 陀螺仪Y轴输出 (度/秒)
     * @param gyro_z 陀螺仪Z轴输出 (度/秒)
     * @return true 成功，false 失败
     */
    bool readData(float& accel_x, float& accel_y, float& accel_z,
                  float& gyro_x, float& gyro_y, float& gyro_z);
    
    /**
     * @brief 读取原始数据
     * @param accel_raw 加速度计原始数据数组 [x, y, z]
     * @param gyro_raw 陀螺仪原始数据数组 [x, y, z]
     * @return true 成功，false 失败
     */
    bool readRawData(int16_t accel_raw[3], int16_t gyro_raw[3]);
    
    /**
     * @brief 检查设备连接
     * @return true 连接正常，false 连接异常
     */
    bool testConnection();
    
    /**
     * @brief 设置陀螺仪量程
     * @param range 量程设置 (GYRO_RANGE_250DPS, GYRO_RANGE_500DPS, 等)
     * @return true 成功，false 失败
     */
    bool setGyroRange(uint8_t range);

    /**
     * @brief 设置加速度计量程
     * @param range 量程设置 (ACCEL_RANGE_2G, ACCEL_RANGE_4G, 等)
     * @return true 成功，false 失败
     */
    bool setAccelRange(uint8_t range);

    /**
     * @brief 获取设备ID
     * @return 设备ID (正常应为0x70)
     */
    uint8_t getDeviceID();

    /**
     * @brief 读取温度数据
     * @return 温度值 (摄氏度)
     */
    float getTemperature();
    
    /**
     * @brief 设置睡眠模式
     * @param enabled true启用睡眠，false禁用睡眠
     */
    void setSleepEnabled(bool enabled);
    
    /**
     * @brief 设置全量程陀螺仪范围 (兼容MPU6050库)
     * @param range 量程设置
     */
    void setFullScaleGyroRange(uint8_t range);
    
    /**
     * @brief 设置全量程加速度计范围 (兼容MPU6050库)
     * @param range 量程设置
     */
    void setFullScaleAccelRange(uint8_t range);
    
    /**
     * @brief 初始化传感器 (兼容MPU6050库)
     */
    void initialize();
};

#endif // IMU_DRIVER_H
