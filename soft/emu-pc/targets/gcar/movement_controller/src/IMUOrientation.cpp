#include "IMUOrientation.h"

#include "Log.h"

#include <cmath>

namespace
{
Log imuLog;

#ifndef IMU_AUTO_CALIBRATE
/* Offsets measured once on the reference GCar, in sensor units: acceleration
 * in m/s^2 and gyro in rad/s. Define IMU_AUTO_CALIBRATE to measure new ones
 * at every boot instead */
constexpr float kAccOffsetX = -0.7929f;
constexpr float kAccOffsetY = 0.1599f;
constexpr float kAccOffsetZ = 1.9212f;
constexpr float kGyroOffsetX = -0.0346f;
constexpr float kGyroOffsetY = 0.0158f;
constexpr float kGyroOffsetZ = 0.0100f;
#endif
}

// Conversion
#ifndef RAD_TO_DEG
#define RAD_TO_DEG 57.2957795f
#endif

bool IMUOrientation::begin(uint8_t addr, TwoWire *theWire)
{
    if (!mpu.begin(addr, theWire)) {
        return false;
    }
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    prevMicros = micros();
    return true;
}

void IMUOrientation::calibrate(bool print)
{
#ifdef IMU_AUTO_CALIBRATE
    // Warm up
    for (int i = 0; i < 50; i++) {
        sensors_event_t a, g, temp;
        mpu.getEvent(&a, &g, &temp);
        delay(5);
    }
    const int N = 600;
    double sumAx = 0, sumAy = 0, sumAz = 0, sumGx = 0, sumGy = 0, sumGz = 0;
    for (int i = 0; i < N; i++) {
        sensors_event_t a, g, temp;
        mpu.getEvent(&a, &g, &temp);
        sumAx += a.acceleration.x;
        sumAy += a.acceleration.y;
        sumAz += a.acceleration.z;
        sumGx += g.gyro.x;
        sumGy += g.gyro.y;
        sumGz += g.gyro.z;
        delay(2);
    }
    offsets.accX = sumAx / N;
    offsets.accY = sumAy / N;
    offsets.accZ = (sumAz / N) - SENSORS_GRAVITY_STANDARD; // expect 1g on Z
    offsets.gyroX = sumGx / N;
    offsets.gyroY = sumGy / N;
    offsets.gyroZ = sumGz / N;
#else
    offsets.accX = kAccOffsetX;
    offsets.accY = kAccOffsetY;
    offsets.accZ = kAccOffsetZ;
    offsets.gyroX = kGyroOffsetX;
    offsets.gyroY = kGyroOffsetY;
    offsets.gyroZ = kGyroOffsetZ;
#endif
    if (print) {
#ifdef IMU_AUTO_CALIBRATE
        imuLog.logln(F("IMU Calibration complete"));
#else
        imuLog.logln(F("IMU fixed offsets"));
#endif
        imuLog.log(F("Acc Offsets: "));
        imuLog.log(offsets.accX, 4);
        imuLog.log(',');
        imuLog.log(offsets.accY, 4);
        imuLog.log(',');
        imuLog.log(offsets.accZ, 4);
        imuLog.logln();
        imuLog.log(F("Gyro Offsets: "));
        imuLog.log(offsets.gyroX, 4);
        imuLog.log(',');
        imuLog.log(offsets.gyroY, 4);
        imuLog.log(',');
        imuLog.log(offsets.gyroZ, 4);
        imuLog.logln();
    }
    // Initialize orientation from accel
    sensors_event_t a2, g2, t2;
    mpu.getEvent(&a2, &g2, &t2);
    rollDeg = atan2(a2.acceleration.y, a2.acceleration.z) * RAD_TO_DEG;
    pitchDeg = atan2(-a2.acceleration.x, sqrt(a2.acceleration.y * a2.acceleration.y +
                                              a2.acceleration.z * a2.acceleration.z)) *
               RAD_TO_DEG;
    yawDeg = 0.0f;
}

void IMUOrientation::update()
{
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    unsigned long now = micros();
    float dt = (now - prevMicros) / 1000000.0f;
    prevMicros = now;
    lastDtSeconds = dt;
    // Apply offsets
    float ax = a.acceleration.x - offsets.accX;
    float ay = a.acceleration.y - offsets.accY;
    float az = a.acceleration.z - offsets.accZ;
    float gx = (g.gyro.x - offsets.gyroX) * RAD_TO_DEG; // deg/s
    float gy = (g.gyro.y - offsets.gyroY) * RAD_TO_DEG;
    float rawGz = (g.gyro.z - offsets.gyroZ) * RAD_TO_DEG;
    lastRawGyroZDeg = rawGz;

    // Spike rejection
    bool spike = fabs(rawGz) > IMU_GYROZ_SPIKE_REJECT_DEG_S;
    if (spike) {
        rawGz = lastGyroZDeg; // hold previous
    }
    lastGyroSpike = spike;

    // Bias estimation: update only if not a spike and magnitude moderate
    if (!spike && fabs(rawGz) < IMU_GYROZ_BIAS_THRESHOLD_DEG_S) {
        gyroZBias = gyroZBias + IMU_GYROZ_BIAS_ALPHA * (rawGz - gyroZBias);
    }
    float gz = rawGz - gyroZBias;
    // Clamp
    if (gz > IMU_GYROZ_CLAMP_DEG_S)
        gz = IMU_GYROZ_CLAMP_DEG_S;
    if (gz < -IMU_GYROZ_CLAMP_DEG_S)
        gz = -IMU_GYROZ_CLAMP_DEG_S;
    lastGyroZDeg = gz;

    // Integrate yaw directly from gyro (will drift without mag)
    yawDeg += gz * dt;

    // Compute accel angles
    float accelRoll = atan2(ay, az) * RAD_TO_DEG;
    float accelPitch = atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG;

    // Complementary filter for roll/pitch
    rollDeg = alpha * (rollDeg + gx * dt) + (1.0f - alpha) * accelRoll;
    pitchDeg = alpha * (pitchDeg + gy * dt) + (1.0f - alpha) * accelPitch;

    // Normalize yaw within -180..180
    if (yawDeg > 180.0f)
        yawDeg -= 360.0f;
    if (yawDeg < -180.0f)
        yawDeg += 360.0f;
}
