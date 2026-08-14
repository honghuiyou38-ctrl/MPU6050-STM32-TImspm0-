[README_chinese.md](https://github.com/user-attachments/files/31069814/README_chinese.md)
# mpu6050姿态解算 & 调试说明（必看）

## 简介
目前国产的mpu6050芯片较多存在翻新和仿冒，原始寄存器读取原始加速度和陀螺仪数据没有问题，但是DMP的RAM单元有缺陷，固件写进去经常出现校验失败，因此dmp库经常出现初始化异常现象，即使最后调通也会出现yaw值零偏太大的现象，几乎使得mpu6050无法用于正常的项目中，因此我写了一个非dmp库的mpu6050驱动，几乎所有的mpu6050都能适配，因为每个mpu6050硬件存在一定差异，因此附上调试说明，但是半数的6050只需轻微调整甚至能直接使用
>适用：STM32HAL库，STM32标准库，TIMSPM0 Driverlib

>注意事项：初始化期间mpu6050需静止，否则YAW值误差较大，因此项目使用过程中可以等读取到姿态解算值再开始下一步动作
---

## A.接线:

### 一、STM32HAL库
| 功能 | MCU 引脚 | 说明 |# mpu6050姿态解算 & 调试说明（必看）

## 简介
目前国产的mpu6050芯片较多存在翻新和仿冒，原始寄存器读取原始加速度和陀螺仪数据没有问题，但是DMP的RAM单元有缺陷，固件写进去经常出现校验失败，因此dmp库经常出现初始化异常现象，即使最后调通也会出现yaw值零偏太大的现象，几乎使得mpu6050无法用于正常的项目中，因此我写了一个非dmp库的mpu6050驱动，几乎所有的mpu6050都能适配，因为每个mpu6050硬件存在一定差异，因此附上调试说明，但是半数的6050只需轻微调整甚至能直接使用
>适用：STM32HAL库，STM32标准库，TIMSPM0 Driverlib

>注意事项：初始化期间mpu6050需静止，否则YAW值误差较大，因此项目使用过程中可以等读取到姿态解算值再开始下一步动作
---

## A.接线:

### 一、STM32HAL库
| 功能 | MCU 引脚 | 说明 |
|------|---------|------|
| **I2C SDA** | PB11 | 数据线, 400kHz |
| **I2C SCL** | PB10 | 时钟线, 400kHz |
| **VCC** | 3.3V | — |
| **GND** | GND | — |
| **I2C 地址** | 0x68 | AD0 接 GND或悬空 |
> 使用stm32f103c8t6的I2C2
---

### 二、STM32标准库
- 待移植
---

### 三、TImspm0 Driverlib
- 待移植
---

## B.调试说明（只需mpu_port.c中的宏定义）:

### 1.调整Yaw整圈比例
参数即当前增益为：
#define MPU6050_GYRO_GAIN_Z  1.0080f

例如如实际旋转360°，但是显示数据为 M 度：
新增益 = 当前增益 × 360 ÷ M

例如显示363°：
则1.0080 × 360 ÷ 363 ≈ 0.9997
那么就改为
#define MPU6050_GYRO_GAIN_Z  0.9997f
建议尝试多次掐头去尾取平均值作为M带入计算。

### 2.调整Yaw静止漂移
参数：
#define GYRO_Z_RATE_DEADBAND_DPS 0.10f

作用：Z轴角速度小于这个值时，直接当作0。
静止时Yaw仍缓慢变化：可调到 0.12～0.18
非常慢的真实旋转检测不到：调小到 0.06～0.09
不建议超过 0.20，否则容易丢失慢速旋转


### 3.调整Z轴零偏跟踪速度
参数：
#define GYRO_BIAS_TRACK_ALPHA_Z 0.020f

作用：板子静止后，自动跟踪陀螺仪Z轴零偏。
静止后漂移消除太慢：增加到 0.03～0.05
静止时数值抖动或零偏被过度修改：降低到 0.005～0.015
不建议超过 0.05


### 4.调整静止判断角速度
参数：
#define GYRO_STATIONARY_RATE_DPS 0.35f

三个轴角速度都小于这个值，才可能判定为静止。
放着不动却始终不进行零偏校正：调到 0.45～0.60
慢速转动时被误判为静止：调到 0.20～0.30
这个值不要设得太大，否则慢慢旋转时程序可能错误修改零偏。


### 5.调整进入静止状态的时间
参数：
#define GYRO_STATIONARY_SAMPLES 40U

当前更新频率200Hz，40次约等于0.2秒。
希望更快修正零偏：降低到 20～30
防止短暂停顿被误判静止：增加到 80～150

推荐设为：
#define GYRO_STATIONARY_SAMPLES 80U

也就是静止约0.4秒后才开始跟踪零偏，通常更可靠。


### 6. 调整开机校准精度
参数：
#define MPU6050_CALIBRATION_SAMPLES 1000U

当前1000次，校准大约2秒
用于提高初始零偏稳定性
校准期间必须完全静止


### 7. 调整Pitch和Roll显示比例
如果Pitch或Roll角度整体偏大或偏小，调整：

#define MPU6050_PITCH_OUTPUT_GAIN 1.0f
#define MPU6050_ROLL_OUTPUT_GAIN  1.0f

计算方法相同：
新增益 = 当前增益 × 实际角度 ÷ 显示角度

例如实际倾斜45°，显示40°：
1.0 × 45 ÷ 40 = 1.125


### 8. 姿态响应和稳定程度
参数：

#define MAHONY_TWO_KP_MOVING 2.0f
#define MAHONY_TWO_KP_STILL  8.0f

MAHONY_TWO_KP_MOVING增大：Pitch/Roll修正更快，但抖动可能增加
减小：动画更平滑，但跟随变慢
MAHONY_TWO_KP_STILL增大：静止后Pitch/Roll更快回到重力方向
它们主要影响Pitch和Roll，对没有磁力计约束的Yaw帮助有限。
|------|---------|------|
| **I2C SDA** | PB11 | 数据线, 400kHz |
| **I2C SCL** | PB10 | 时钟线, 400kHz |
| **VCC** | 3.3V | — |
| **GND** | GND | — |
| **I2C 地址** | 0x68 | AD0 接 GND或悬空 |
> 使用stm32f103c8t6的I2C2
---

### 二、STM32标准库
- 待移植
---

### 三、TImspm0 Driverlib
- 待移植
---

## B.调试说明（只需mpu_port.c中的宏定义）:

### 1.调整Yaw整圈比例
参数即当前增益为：
#define MPU6050_GYRO_GAIN_Z  1.0080f

例如如实际旋转360°，但是显示数据为 M 度：
新增益 = 当前增益 × 360 ÷ M

例如显示363°：
则1.0080 × 360 ÷ 363 ≈ 0.9997
那么就改为
#define MPU6050_GYRO_GAIN_Z  0.9997f

pitch和roll同理调试：29和30行
#define MPU6050_GYRO_GAIN_X          1.22f
#define MPU6050_GYRO_GAIN_Y          1.22f

建议尝试多次掐头去尾取平均值作为M带入计算。

### 2.调整Yaw静止漂移
参数：
#define GYRO_Z_RATE_DEADBAND_DPS 0.10f

作用：Z轴角速度小于这个值时，直接当作0。
静止时Yaw仍缓慢变化：可调到 0.12～0.18
非常慢的真实旋转检测不到：调小到 0.06～0.09
不建议超过 0.20，否则容易丢失慢速旋转


### 3.调整Z轴零偏跟踪速度
参数：
#define GYRO_BIAS_TRACK_ALPHA_Z 0.020f

作用：板子静止后，自动跟踪陀螺仪Z轴零偏。
静止后漂移消除太慢：增加到 0.03～0.05
静止时数值抖动或零偏被过度修改：降低到 0.005～0.015
不建议超过 0.05


### 4.调整静止判断角速度
参数：
#define GYRO_STATIONARY_RATE_DPS 0.35f

三个轴角速度都小于这个值，才可能判定为静止。
放着不动却始终不进行零偏校正：调到 0.45～0.60
慢速转动时被误判为静止：调到 0.20～0.30
这个值不要设得太大，否则慢慢旋转时程序可能错误修改零偏。


### 5.调整进入静止状态的时间
参数：
#define GYRO_STATIONARY_SAMPLES 40U

当前更新频率200Hz，40次约等于0.2秒。
希望更快修正零偏：降低到 20～30
防止短暂停顿被误判静止：增加到 80～150

推荐设为：
#define GYRO_STATIONARY_SAMPLES 80U

也就是静止约0.4秒后才开始跟踪零偏，通常更可靠。


### 6. 调整开机校准精度
参数：
#define MPU6050_CALIBRATION_SAMPLES 1000U

当前1000次，校准大约2秒
用于提高初始零偏稳定性
校准期间必须完全静止


### 7. 调整Pitch和Roll显示比例
如果Pitch或Roll角度整体偏大或偏小，调整：
#define MPU6050_PITCH_OUTPUT_GAIN 1.0f
#define MPU6050_ROLL_OUTPUT_GAIN  1.0f

计算方法相同：
新增益 = 当前增益 × 实际角度 ÷ 显示角度

例如实际倾斜45°，显示40°：
1.0 × 45 ÷ 40 = 1.125


### 8. 姿态响应和稳定程度
参数：
#define MAHONY_TWO_KP_MOVING 2.0f
#define MAHONY_TWO_KP_STILL  8.0f

MAHONY_TWO_KP_MOVING增大：Pitch/Roll修正更快，但抖动可能增加
减小：动画更平滑，但跟随变慢
MAHONY_TWO_KP_STILL增大：静止后Pitch/Roll更快回到重力方向
它们主要影响Pitch和Roll，对没有磁力计约束的Yaw帮助有限。
