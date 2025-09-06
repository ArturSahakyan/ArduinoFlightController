#ifndef MPU_H
#define MPU_H

#include <Arduino.h>

class MPU {
  private:
    // For Class
    bool m_hasShutdown = true;

    // Const Values
    const int MPU_ADDR = 0x68;
    const int MPU_ACCEL_READ = 0x3B;
    const int MPU_GYRO_READ  = 0x43;
    const int CAL_SAMPLES = 2000;

    // Adjust these to match your MPU configuration
    const float GYRO_SENS = 32.8f;    // LSB per deg/s (example: 32.8 for ±1000 dps)
    const float ACCEL_SENS = 4096.0f; // LSB per g (example: 4096 for ±8g)

    // Madgwick parameters
    float m_gradientStep = 0.1f; // filter gain. Increase for faster response but more noise. Try 0.04 - 0.2

    // quaternion (w, x, y, z)
    float m_q0 = 1.0f, m_q1 = 0.0f, m_q2 = 0.0f, m_q3 = 0.0f;

    // bias (calibration)
    float m_gyroBiasX = 0, m_gyroBiasY = 0, m_gyroBiasZ = 0;

  private:
    void MadgwickAHRSupdateIMU(float gx, float gy, float gz, float ax, float ay, float az, float dt);
    bool readRawAccelGyro(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz);
    void calibrateGyro();
    void quaternionToEuler(float &yaw, float &pitch, float &roll);

  public:
    MPU() {}

    void init();
    void shutDown();

    void update(float dt);

    // TEMP
    void getEuler(float& yaw, float& pitch, float& roll) { this->quaternionToEuler(yaw, pitch, roll); }
};

#endif // MPU_H