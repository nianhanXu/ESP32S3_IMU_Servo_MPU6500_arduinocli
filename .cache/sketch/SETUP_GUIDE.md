#line 1 "D:\\2codeME\\1无人机项目\\Arduino_ESP32C3_IMU - 副本20250825\\ESP32S3_IMU_Servo_MPU6500\\SETUP_GUIDE.md"
# ESP32S3 IMU+舵机整合项目 - 快速设置指南 (MPU6500版本)

## 🚀 快速开始

### 第一步：准备库文件

#### 1. 复制Fusion库
将以下文件夹复制到Arduino库目录：
```
从: Arduino_ESP32C3_IMU - 副本/libraries/Fusion
到: [Arduino库目录]/Fusion
```

Arduino库目录位置：
- **Windows**: `文档/Arduino/libraries/`
- **macOS**: `~/Documents/Arduino/libraries/`
- **Linux**: `~/Arduino/libraries/`

#### 2. 安装ESP32Servo库
在Arduino IDE中：
1. 工具 → 管理库
2. 搜索 "ESP32Servo"
3. 安装最新版本

### 第二步：硬件连接

#### IMU传感器 (MPU6500)
```
ESP32S3 → MPU6500
GPIO8   → SDA
GPIO9   → SCL
3.3V    → VCC
GND     → GND
```

#### 舵机连接
```
ESP32S3 → 舵机
GPIO10  → 舵机1信号线
GPIO11  → 舵机2信号线
5V电源  → 舵机红线 (需要外部5V电源)
GND     → 舵机黑线
```

### 第三步：Arduino IDE设置

1. **选择开发板**: ESP32S3 Dev Module
2. **选择端口**: 对应的COM端口
3. **打开项目**: ESP32S3_IMU_Servo_MPU6500.ino
4. **编译上传**: 点击上传按钮

### 第四步：验证功能

#### 串口监视器输出
波特率设置为 **115200**，应该看到：
```
========================================
ESP32S3 IMU+舵机整合项目启动 (MPU6500)
========================================
I2C总线初始化完成
检测到MPU6500设备，ID: 0x70
MPU6500初始化完成
Fusion AHRS算法初始化完成
舵机初始化完成
系统准备就绪，开始数据采集和舵机控制...
========================================
1.0000,0.0000,0.0000,0.0000
0.9999,0.0001,-0.0001,0.0000
...
```

#### 预期行为
- **IMU数据**: 连续输出四元数格式的姿态数据
- **舵机动作**: 
  1. 舵机1从0度转到180度，暂停1秒，回到0度，暂停1秒
  2. 舵机2从0度转到180度，暂停1秒，回到0度，暂停1秒
  3. 循环重复

## 🔧 常见问题解决

### 编译错误
- **"Fusion.h: No such file"** → 检查Fusion库是否正确复制
- **"ESP32Servo.h: No such file"** → 安装ESP32Servo库

### 运行时问题
- **IMU初始化失败** → 检查I2C连接和MPU6500电源
- **舵机不动** → 检查5V电源和信号线连接
- **数据输出异常** → 检查串口波特率设置

### 硬件检查清单
- [ ] MPU6500的AD0引脚接GND (使用0x68地址)
- [ ] I2C连接正确 (SDA→GPIO8, SCL→GPIO9)
- [ ] 舵机有独立5V电源供电
- [ ] 所有GND连接在一起
- [ ] 舵机信号线连接正确

## 📊 性能参数

- **IMU采样频率**: 100Hz
- **舵机更新频率**: 50Hz
- **串口波特率**: 115200
- **内存占用**: ~60KB Flash, ~15KB RAM

## 🎯 MPU6500特色功能

### 1. 低功耗设计
MPU6500相比MPU6050功耗更低，适合电池供电应用。

### 2. 增强的数字滤波器
- 陀螺仪数字低通滤波器: 256Hz, 188Hz, 98Hz, 42Hz, 20Hz, 10Hz, 5Hz
- 加速度计独立数字低通滤波器: 460Hz, 184Hz, 92Hz, 41Hz, 20Hz, 10Hz, 5Hz

### 3. 改进的温度稳定性
内置温度补偿算法，提供更稳定的测量结果。

### 4. 完全兼容MPU6050
寄存器映射完全兼容，可以直接替换MPU6050使用。

## 🔍 调试技巧

### 1. I2C扫描
如果设备检测失败，可以使用I2C扫描代码检查设备地址：
```cpp
for (uint8_t addr = 1; addr < 127; addr++) {
  Wire.beginTransmission(addr);
  if (Wire.endTransmission() == 0) {
    Serial.print("Found device at 0x");
    Serial.println(addr, HEX);
  }
}
```

### 2. 寄存器读取测试
检查WHO_AM_I寄存器：
```cpp
uint8_t deviceID = readRegister(0x75);
Serial.print("Device ID: 0x");
Serial.println(deviceID, HEX);
// 应该输出: Device ID: 0x70
```

### 3. 数据范围检查
确保传感器数据在合理范围内：
- 加速度计静态时应接近 (0, 0, ±1g)
- 陀螺仪静态时应接近 (0, 0, 0)

## 📞 技术支持

如果遇到问题，请检查：
1. 硬件连接是否正确
2. 库文件是否正确安装
3. 开发板选择是否正确
4. 串口监视器波特率设置

项目文件结构：
```
ESP32S3_IMU_Servo_MPU6500/
├── ESP32S3_IMU_Servo_MPU6500.ino     # 主程序
├── IMU_Driver.h                       # IMU驱动头文件
├── IMU_Driver.cpp                     # IMU驱动实现
├── README.md                          # 详细说明文档
└── SETUP_GUIDE.md                     # 本设置指南
```

## 🔄 与其他版本的区别

| 特性 | MPU6500版本 | MPU9250版本 | 区别说明 |
|------|-------------|-------------|----------|
| 设备ID | 0x70 | 0x71 | 不同的设备标识 |
| 轴数 | 6轴 | 9轴 | MPU9250多了磁力计 |
| 功耗 | 更低 | 中等 | MPU6500功耗优化 |
| 滤波器 | 增强 | 标准 | MPU6500有独立加速度计滤波器 |
| 成本 | 更低 | 中等 | MPU6500价格更便宜 |

选择MPU6500的优势：
- ✅ 更低的功耗
- ✅ 更好的性价比
- ✅ 增强的数字滤波器
- ✅ 改进的温度稳定性
- ✅ 完全兼容MPU6050生态
