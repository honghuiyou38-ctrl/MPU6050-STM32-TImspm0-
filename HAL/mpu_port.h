#ifndef MPU_PORT_H
#define MPU_PORT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef enum {
    MPU6050_OK = 0,
    MPU6050_NOT_READY = 1,
    MPU6050_ERROR_I2C = -1,
    MPU6050_ERROR_ID = -2,
    MPU6050_ERROR_CONFIG = -3,
    MPU6050_ERROR_CALIBRATION = -4
} MPU6050_Status_t;

typedef struct {
    int16_t Accel_X_RAW;
    int16_t Accel_Y_RAW;
    int16_t Accel_Z_RAW;
    int16_t Gyro_X_RAW;
    int16_t Gyro_Y_RAW;
    int16_t Gyro_Z_RAW;

    float Ax;
    float Ay;
    float Az;
    float Gx;
    float Gy;
    float Gz;
    float Temperature;

    float Pitch;
    float Roll;
    float Yaw;
    float AccelPitch;
    float AccelRoll;

    float AccelBiasX;
    float AccelBiasY;
    float AccelBiasZ;
    float GyroBiasX;
    float GyroBiasY;
    float GyroBiasZ;

    float q0;
    float q1;
    float q2;
    float q3;
    float integralX;
    float integralY;
    float integralZ;
    float lastYawWrapped;
    uint32_t lastUpdateTick;
    uint16_t stationarySamples;
    uint8_t initialized;
} MPU6050_t;

/*
 * 默认使用I2C2，本项目中PB10为SCL、PB11为SDA。
 * 本函数会执行约两秒的校准，校准期间请让模块保持水平并完全静止。
 */
MPU6050_Status_t MPU6050_Init(MPU6050_t *mpu);

/* 需要频繁调用；每5毫秒处理一次新数据，采样更新频率为200Hz。 */
MPU6050_Status_t MPU6050_Update(MPU6050_t *mpu);

/* 将当前航向角设为零点。 */
void MPU6050_ResetYaw(MPU6050_t *mpu);

#ifdef __cplusplus
}
#endif

#endif /* MPU_PORT_H 结束 */
