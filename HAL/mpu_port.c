#include "mpu_port.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "i2c.h"

/* HAL库要求将7位设备地址左移一位后使用。 */
#define MPU6050_I2C_ADDRESS          (0x68U << 1)
#define MPU6050_REG_SMPLRT_DIV       0x19U
#define MPU6050_REG_CONFIG           0x1AU
#define MPU6050_REG_GYRO_CONFIG      0x1BU
#define MPU6050_REG_ACCEL_CONFIG     0x1CU
#define MPU6050_REG_ACCEL_XOUT_H     0x3BU
#define MPU6050_REG_PWR_MGMT_1       0x6BU
#define MPU6050_REG_WHO_AM_I         0x75U

#define MPU6050_WHO_AM_I_VALUE       0x68U
#define MPU6050_UPDATE_PERIOD_MS     5U
#define MPU6050_CALIBRATION_SAMPLES  1000U
#define MPU6050_I2C_TIMEOUT_MS       20U
#define MPU6050_INIT_RETRIES         5U
#define MPU6050_READ_RETRIES         3U

#define MPU6050_ACCEL_SCALE          16384.0f
#define MPU6050_GYRO_SCALE           65.5f
#define MPU6050_GYRO_GAIN_X          1.22f
#define MPU6050_GYRO_GAIN_Y          1.22f
#define MPU6050_GYRO_GAIN_Z          1.0080f
#define MPU6050_PITCH_OUTPUT_GAIN    1.0f
#define MPU6050_ROLL_OUTPUT_GAIN     1.0f
#define DEG_TO_RAD                   0.01745329251994329577f
#define RAD_TO_DEG                   57.29577951308232088f

#define MAHONY_TWO_KP_MOVING         2.0f
#define MAHONY_TWO_KP_STILL          8.0f
#define MAHONY_STILL_RATE_DPS        30.0f
#define MAHONY_TWO_KI                0.0f

#define GYRO_STATIONARY_RATE_DPS     0.35f
#define GYRO_STATIONARY_ACCEL_MIN    0.97f
#define GYRO_STATIONARY_ACCEL_MAX    1.03f
#define GYRO_STATIONARY_SAMPLES      40U
#define GYRO_BIAS_TRACK_ALPHA_XY     0.002f
#define GYRO_BIAS_TRACK_ALPHA_Z      0.020f
#define GYRO_RATE_DEADBAND_DPS       0.06f
#define GYRO_Z_RATE_DEADBAND_DPS     0.10f

static void MPU6050_RecoverI2C(void)
{
    /* I2C2仅供MPU6050使用，因此发生异常时可以安全地重新初始化。 */
    (void)HAL_I2C_DeInit(&hi2c2);
    HAL_Delay(1U);
    (void)HAL_I2C_Init(&hi2c2);
}

static bool MPU6050_ReadRegisters(uint8_t reg, uint8_t *data, uint16_t length)
{
    uint8_t attempt;

    if ((data == NULL) || (length == 0U)) {
        return false;
    }

    for (attempt = 0U; attempt < MPU6050_READ_RETRIES; ++attempt) {
        if (HAL_I2C_Mem_Read(&hi2c2, MPU6050_I2C_ADDRESS, reg,
                            I2C_MEMADD_SIZE_8BIT, data, length,
                            MPU6050_I2C_TIMEOUT_MS) == HAL_OK) {
            return true;
        }
        MPU6050_RecoverI2C();
    }
    return false;
}

static bool MPU6050_WriteRegister(uint8_t reg, uint8_t value)
{
    uint8_t attempt;

    for (attempt = 0U; attempt < MPU6050_READ_RETRIES; ++attempt) {
        if (HAL_I2C_Mem_Write(&hi2c2, MPU6050_I2C_ADDRESS, reg,
                             I2C_MEMADD_SIZE_8BIT, &value, 1U,
                             MPU6050_I2C_TIMEOUT_MS) == HAL_OK) {
            return true;
        }
        MPU6050_RecoverI2C();
    }
    return false;
}

static int16_t MPU6050_ToInt16(uint8_t msb, uint8_t lsb)
{
    return (int16_t)(((uint16_t)msb << 8) | lsb);
}

static bool MPU6050_ReadRaw(MPU6050_t *mpu)
{
    uint8_t data[14];
    int16_t temperatureRaw;

    if (!MPU6050_ReadRegisters(MPU6050_REG_ACCEL_XOUT_H, data,
                               (uint16_t)sizeof(data))) {
        return false;
    }

    mpu->Accel_X_RAW = MPU6050_ToInt16(data[0], data[1]);
    mpu->Accel_Y_RAW = MPU6050_ToInt16(data[2], data[3]);
    mpu->Accel_Z_RAW = MPU6050_ToInt16(data[4], data[5]);
    temperatureRaw = MPU6050_ToInt16(data[6], data[7]);
    mpu->Gyro_X_RAW = MPU6050_ToInt16(data[8], data[9]);
    mpu->Gyro_Y_RAW = MPU6050_ToInt16(data[10], data[11]);
    mpu->Gyro_Z_RAW = MPU6050_ToInt16(data[12], data[13]);

    mpu->Ax = ((float)mpu->Accel_X_RAW - mpu->AccelBiasX) /
              MPU6050_ACCEL_SCALE;
    mpu->Ay = ((float)mpu->Accel_Y_RAW - mpu->AccelBiasY) /
              MPU6050_ACCEL_SCALE;
    mpu->Az = ((float)mpu->Accel_Z_RAW - mpu->AccelBiasZ) /
              MPU6050_ACCEL_SCALE;
    mpu->Gx = (((float)mpu->Gyro_X_RAW - mpu->GyroBiasX) /
               MPU6050_GYRO_SCALE) * MPU6050_GYRO_GAIN_X;
    mpu->Gy = (((float)mpu->Gyro_Y_RAW - mpu->GyroBiasY) /
               MPU6050_GYRO_SCALE) * MPU6050_GYRO_GAIN_Y;
    mpu->Gz = (((float)mpu->Gyro_Z_RAW - mpu->GyroBiasZ) /
               MPU6050_GYRO_SCALE) * MPU6050_GYRO_GAIN_Z;
    mpu->Temperature = (float)temperatureRaw / 340.0f + 36.53f;
    mpu->AccelRoll = atan2f(mpu->Ay, mpu->Az) * RAD_TO_DEG;
    mpu->AccelPitch = atan2f(-mpu->Ax,
                             sqrtf(mpu->Ay * mpu->Ay + mpu->Az * mpu->Az)) *
                      RAD_TO_DEG;
    return true;
}

static MPU6050_Status_t MPU6050_Calibrate(MPU6050_t *mpu)
{
    int64_t gyroX = 0;
    int64_t gyroY = 0;
    int64_t gyroZ = 0;
    int64_t accelX = 0;
    int64_t accelY = 0;
    int64_t accelZ = 0;
    uint16_t sample;

    for (sample = 0U; sample < MPU6050_CALIBRATION_SAMPLES; ++sample) {
        if (!MPU6050_ReadRaw(mpu)) {
            return MPU6050_ERROR_CALIBRATION;
        }
        gyroX += mpu->Gyro_X_RAW;
        gyroY += mpu->Gyro_Y_RAW;
        gyroZ += mpu->Gyro_Z_RAW;
        accelX += mpu->Accel_X_RAW;
        accelY += mpu->Accel_Y_RAW;
        accelZ += mpu->Accel_Z_RAW;
        HAL_Delay(2U);
    }

    mpu->GyroBiasX = (float)gyroX / MPU6050_CALIBRATION_SAMPLES;
    mpu->GyroBiasY = (float)gyroY / MPU6050_CALIBRATION_SAMPLES;
    mpu->GyroBiasZ = (float)gyroZ / MPU6050_CALIBRATION_SAMPLES;
    mpu->AccelBiasX = (float)accelX / MPU6050_CALIBRATION_SAMPLES;
    mpu->AccelBiasY = (float)accelY / MPU6050_CALIBRATION_SAMPLES;
    mpu->AccelBiasZ = (float)accelZ / MPU6050_CALIBRATION_SAMPLES;
    mpu->AccelBiasZ += (mpu->AccelBiasZ >= 0.0f)
                           ? -MPU6050_ACCEL_SCALE
                           : MPU6050_ACCEL_SCALE;
    return MPU6050_OK;
}

static void MPU6050_InitializeQuaternion(MPU6050_t *mpu)
{
    float roll = mpu->AccelRoll * DEG_TO_RAD;
    float pitch = mpu->AccelPitch * DEG_TO_RAD;
    float cr = cosf(roll * 0.5f);
    float sr = sinf(roll * 0.5f);
    float cp = cosf(pitch * 0.5f);
    float sp = sinf(pitch * 0.5f);

    mpu->q0 = cr * cp;
    mpu->q1 = sr * cp;
    mpu->q2 = cr * sp;
    mpu->q3 = -sr * sp;
    mpu->Roll = roll * RAD_TO_DEG * MPU6050_ROLL_OUTPUT_GAIN;
    mpu->Pitch = pitch * RAD_TO_DEG * MPU6050_PITCH_OUTPUT_GAIN;
    mpu->Yaw = 0.0f;
    mpu->lastYawWrapped = 0.0f;
}

static void MPU6050_TrackGyroBias(MPU6050_t *mpu)
{
    float accelNorm = sqrtf(mpu->Ax * mpu->Ax + mpu->Ay * mpu->Ay +
                            mpu->Az * mpu->Az);
    float maxRate = fmaxf(fabsf(mpu->Gx),
                          fmaxf(fabsf(mpu->Gy), fabsf(mpu->Gz)));

    if ((maxRate < GYRO_STATIONARY_RATE_DPS) &&
        (accelNorm > GYRO_STATIONARY_ACCEL_MIN) &&
        (accelNorm < GYRO_STATIONARY_ACCEL_MAX)) {
        if (mpu->stationarySamples < GYRO_STATIONARY_SAMPLES) {
            ++mpu->stationarySamples;
        } else {
            mpu->GyroBiasX += ((float)mpu->Gyro_X_RAW - mpu->GyroBiasX) *
                              GYRO_BIAS_TRACK_ALPHA_XY;
            mpu->GyroBiasY += ((float)mpu->Gyro_Y_RAW - mpu->GyroBiasY) *
                              GYRO_BIAS_TRACK_ALPHA_XY;
            mpu->GyroBiasZ += ((float)mpu->Gyro_Z_RAW - mpu->GyroBiasZ) *
                              GYRO_BIAS_TRACK_ALPHA_Z;
            mpu->Gx = (((float)mpu->Gyro_X_RAW - mpu->GyroBiasX) /
                       MPU6050_GYRO_SCALE) * MPU6050_GYRO_GAIN_X;
            mpu->Gy = (((float)mpu->Gyro_Y_RAW - mpu->GyroBiasY) /
                       MPU6050_GYRO_SCALE) * MPU6050_GYRO_GAIN_Y;
            mpu->Gz = (((float)mpu->Gyro_Z_RAW - mpu->GyroBiasZ) /
                       MPU6050_GYRO_SCALE) * MPU6050_GYRO_GAIN_Z;
        }
    } else {
        mpu->stationarySamples = 0U;
    }

    if (fabsf(mpu->Gx) < GYRO_RATE_DEADBAND_DPS) {
        mpu->Gx = 0.0f;
    }
    if (fabsf(mpu->Gy) < GYRO_RATE_DEADBAND_DPS) {
        mpu->Gy = 0.0f;
    }
    if (fabsf(mpu->Gz) < GYRO_Z_RATE_DEADBAND_DPS) {
        mpu->Gz = 0.0f;
    }
}

static void MPU6050_MahonyUpdate(MPU6050_t *mpu, float dt)
{
    float q0 = mpu->q0;
    float q1 = mpu->q1;
    float q2 = mpu->q2;
    float q3 = mpu->q3;
    float gx = mpu->Gx * DEG_TO_RAD;
    float gy = mpu->Gy * DEG_TO_RAD;
    float gz = mpu->Gz * DEG_TO_RAD;
    float ax = mpu->Ax;
    float ay = mpu->Ay;
    float az = mpu->Az;
    float norm = sqrtf(ax * ax + ay * ay + az * az);
    float gyroRate = sqrtf(mpu->Gx * mpu->Gx + mpu->Gy * mpu->Gy +
                           mpu->Gz * mpu->Gz);
    float twoKp = MAHONY_TWO_KP_MOVING;

    if (gyroRate < MAHONY_STILL_RATE_DPS) {
        twoKp += (MAHONY_TWO_KP_STILL - MAHONY_TWO_KP_MOVING) *
                 (1.0f - gyroRate / MAHONY_STILL_RATE_DPS);
    }

    if ((norm > 0.75f) && (norm < 1.25f)) {
        float halfVx;
        float halfVy;
        float halfVz;
        float halfEx;
        float halfEy;
        float halfEz;

        ax /= norm;
        ay /= norm;
        az /= norm;
        halfVx = q1 * q3 - q0 * q2;
        halfVy = q0 * q1 + q2 * q3;
        halfVz = q0 * q0 - 0.5f + q3 * q3;
        halfEx = ay * halfVz - az * halfVy;
        halfEy = az * halfVx - ax * halfVz;
        halfEz = ax * halfVy - ay * halfVx;
        mpu->integralX += MAHONY_TWO_KI * halfEx * dt;
        mpu->integralY += MAHONY_TWO_KI * halfEy * dt;
        mpu->integralZ += MAHONY_TWO_KI * halfEz * dt;
        gx += mpu->integralX + twoKp * halfEx;
        gy += mpu->integralY + twoKp * halfEy;
        gz += mpu->integralZ + twoKp * halfEz;
    }

    {
        float halfDt = 0.5f * dt;
        float oldQ0 = q0;
        float oldQ1 = q1;
        float oldQ2 = q2;

        q0 += (-oldQ1 * gx - oldQ2 * gy - q3 * gz) * halfDt;
        q1 += (oldQ0 * gx + oldQ2 * gz - q3 * gy) * halfDt;
        q2 += (oldQ0 * gy - oldQ1 * gz + q3 * gx) * halfDt;
        q3 += (oldQ0 * gz + oldQ1 * gy - oldQ2 * gx) * halfDt;
    }

    norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (norm > 0.0f) {
        q0 /= norm;
        q1 /= norm;
        q2 /= norm;
        q3 /= norm;
    }
    mpu->q0 = q0;
    mpu->q1 = q1;
    mpu->q2 = q2;
    mpu->q3 = q3;

    {
        float sinPitch = 2.0f * (q0 * q2 - q3 * q1);
        float yawWrapped;
        float yawDelta;

        if (sinPitch > 1.0f) {
            sinPitch = 1.0f;
        }
        if (sinPitch < -1.0f) {
            sinPitch = -1.0f;
        }
        mpu->Roll = atan2f(2.0f * (q0 * q1 + q2 * q3),
                           1.0f - 2.0f * (q1 * q1 + q2 * q2)) *
                    RAD_TO_DEG * MPU6050_ROLL_OUTPUT_GAIN;
        mpu->Pitch = asinf(sinPitch) * RAD_TO_DEG *
                     MPU6050_PITCH_OUTPUT_GAIN;
        yawWrapped = atan2f(2.0f * (q0 * q3 + q1 * q2),
                            1.0f - 2.0f * (q2 * q2 + q3 * q3)) * RAD_TO_DEG;
        yawDelta = yawWrapped - mpu->lastYawWrapped;
        if (yawDelta > 180.0f) {
            yawDelta -= 360.0f;
        }
        if (yawDelta < -180.0f) {
            yawDelta += 360.0f;
        }
        mpu->Yaw += yawDelta;
        mpu->lastYawWrapped = yawWrapped;
    }
}

MPU6050_Status_t MPU6050_Init(MPU6050_t *mpu)
{
    uint8_t whoAmI = 0U;
    uint8_t attempt;
    bool deviceFound = false;
    bool deviceConfigured = false;
    MPU6050_Status_t status;

    if (mpu == NULL) {
        return MPU6050_ERROR_CONFIG;
    }
    memset(mpu, 0, sizeof(*mpu));
    HAL_Delay(100U);

    for (attempt = 0U; attempt < MPU6050_INIT_RETRIES; ++attempt) {
        whoAmI = 0U;
        if (MPU6050_ReadRegisters(MPU6050_REG_WHO_AM_I, &whoAmI, 1U) &&
            (whoAmI == MPU6050_WHO_AM_I_VALUE)) {
            deviceFound = true;
            break;
        }
        MPU6050_RecoverI2C();
        HAL_Delay(20U);
    }
    if (!deviceFound) {
        return (whoAmI == 0U) ? MPU6050_ERROR_I2C : MPU6050_ERROR_ID;
    }

    for (attempt = 0U; attempt < MPU6050_INIT_RETRIES; ++attempt) {
        if (MPU6050_WriteRegister(MPU6050_REG_PWR_MGMT_1, 0x80U)) {
            HAL_Delay(150U);
            if (MPU6050_WriteRegister(MPU6050_REG_PWR_MGMT_1, 0x01U) &&
                MPU6050_WriteRegister(MPU6050_REG_CONFIG, 0x03U) &&
                MPU6050_WriteRegister(MPU6050_REG_SMPLRT_DIV, 0x04U) &&
                MPU6050_WriteRegister(MPU6050_REG_ACCEL_CONFIG, 0x00U) &&
                MPU6050_WriteRegister(MPU6050_REG_GYRO_CONFIG, 0x08U)) {
                deviceConfigured = true;
                break;
            }
        }
        MPU6050_RecoverI2C();
        HAL_Delay(20U);
    }
    if (!deviceConfigured) {
        return MPU6050_ERROR_CONFIG;
    }
    HAL_Delay(50U);

    status = MPU6050_Calibrate(mpu);
    if (status != MPU6050_OK) {
        return status;
    }
    if (!MPU6050_ReadRaw(mpu)) {
        return MPU6050_ERROR_I2C;
    }

    MPU6050_InitializeQuaternion(mpu);
    mpu->lastUpdateTick = HAL_GetTick();
    mpu->initialized = 1U;
    return MPU6050_OK;
}

MPU6050_Status_t MPU6050_Update(MPU6050_t *mpu)
{
    uint32_t now;
    uint32_t elapsedMs;
    float remainingDt;

    if ((mpu == NULL) || (mpu->initialized == 0U)) {
        return MPU6050_ERROR_CONFIG;
    }

    now = HAL_GetTick();
    elapsedMs = now - mpu->lastUpdateTick;
    if (elapsedMs < MPU6050_UPDATE_PERIOD_MS) {
        return MPU6050_NOT_READY;
    }
    if (!MPU6050_ReadRaw(mpu)) {
        return MPU6050_ERROR_I2C;
    }

    MPU6050_TrackGyroBias(mpu);
    mpu->lastUpdateTick = now;
    remainingDt = (float)elapsedMs * 0.001f;
    while (remainingDt > 0.010f) {
        MPU6050_MahonyUpdate(mpu, 0.010f);
        remainingDt -= 0.010f;
    }
    if (remainingDt > 0.000001f) {
        MPU6050_MahonyUpdate(mpu, remainingDt);
    }
    return MPU6050_OK;
}

void MPU6050_ResetYaw(MPU6050_t *mpu)
{
    if (mpu != NULL) {
        mpu->Yaw = 0.0f;
        mpu->lastYawWrapped =
            atan2f(2.0f * (mpu->q0 * mpu->q3 + mpu->q1 * mpu->q2),
                   1.0f - 2.0f * (mpu->q2 * mpu->q2 +
                                  mpu->q3 * mpu->q3)) *
            RAD_TO_DEG;
    }
}
