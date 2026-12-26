#pragma once
#include "IMUOrientationInterface.h"

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Arduino.h>
#include <Wire.h>

/* Configuration (override via -D flags). */
#ifndef IMU_GYROZ_CLAMP_DEG_S
#define IMU_GYROZ_CLAMP_DEG_S 400.0f
#endif
#ifndef IMU_GYROZ_SPIKE_REJECT_DEG_S
#define IMU_GYROZ_SPIKE_REJECT_DEG_S 800.0f
#endif
#ifndef IMU_GYROZ_BIAS_ALPHA
#define IMU_GYROZ_BIAS_ALPHA 0.01f
#endif
#ifndef IMU_GYROZ_BIAS_THRESHOLD_DEG_S
#define IMU_GYROZ_BIAS_THRESHOLD_DEG_S 1.0f
#endif
#ifndef IMU_IDLE_YAW_DAMP_RATE
#define IMU_IDLE_YAW_DAMP_RATE 0.25f /* per second fraction toward zero when idle. */
#endif

/* Define IMU_AUTO_CALIBRATE at build time to average fresh offsets at every
 * boot; without it the offsets measured on the reference GCar are used */

class IMUOrientation : public IMUOrientationInterface {
public:
    bool begin(uint8_t addr = 0x68, TwoWire *theWire = &Wire) override;
    void calibrate(bool print = true) override;
    void update() override;

    float roll() const override
    {
        return rollDeg;
    }
    float pitch() const override
    {
        return pitchDeg;
    }
    float yaw() const override
    {
        return yawDeg;
    }
    float gyroZDeg() const override
    {
        return lastGyroZDeg;
    }
    float rawGyroZDeg() const override
    {
        return lastRawGyroZDeg;
    }
    float sampleDtSeconds() const override
    {
        return lastDtSeconds;
    }
    float accelMagnitude() const override
    {
        return lastAccelMagnitude;
    }

    void zeroYaw() override
    {
        yawDeg = 0.0f;
    }

private:
    Adafruit_MPU6050 mpu;
    Offsets offsets;
    uint8_t address_ = IMU_I2C_ADDR;
    TwoWire *bus_ = nullptr;

    /* Simple complementary filter parameters. */
    const float alpha = 0.96f; /* gyro weight. */

    /* State. */
    float rollDeg{ 0 }, pitchDeg{ 0 }, yawDeg{ 0 };
    unsigned long prevMicros{ 0 };
    float lastGyroZDeg{ 0 };
    float lastRawGyroZDeg{ 0 };
    float lastDtSeconds{ 0 };
    float lastAccelMagnitude{ 0 };
    float gyroZBias{ 0 };
    bool lastGyroSpike{ false };
    uint8_t zeroSampleCount{ 0 };
    uint32_t lastRecoveryMs{ 0 };
};
