#include "MPU.h"

#include <Wire.h>
#include "FlightMath.h"

void MPU::MadgwickAHRSupdateIMU(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
  float recipNorm;
  float s0, s1, s2, s3;
  float qDot1, qDot2, qDot3, qDot4;
  float _2q0 = 2.0f * this->m_q0;
  float _2q1 = 2.0f * this->m_q1;
  float _2q2 = 2.0f * this->m_q2;
  float _2q3 = 2.0f * this->m_q3;
  float _4q0 = 4.0f * this->m_q0;
  float _4q1 = 4.0f * this->m_q1;
  float _4q2 = 4.0f * this->m_q2;
  float _8q1 = 8.0f * this->m_q1;
  float _8q2 = 8.0f * this->m_q2;
  float q0q0 = this->m_q0 * this->m_q0;
  float q1q1 = this->m_q1 * this->m_q1;
  float q2q2 = this->m_q2 * this->m_q2;
  float q3q3 = this->m_q3 * this->m_q3;

  // Normalise accelerometer measurement
  recipNorm = sqrtf(ax * ax + ay * ay + az * az);
  if (recipNorm == 0.0f) return; // handle NaN
  recipNorm = 1.0f / recipNorm;
  ax *= recipNorm; ay *= recipNorm; az *= recipNorm;

  // Rate of change of quaternion from gyroscope
  qDot1 = 0.5f * (-this->m_q1 * gx - this->m_q2 * gy - this->m_q3 * gz);
  qDot2 = 0.5f * ( this->m_q0 * gx + this->m_q2 * gz - this->m_q3 * gy);
  qDot3 = 0.5f * ( this->m_q0 * gy - this->m_q1 * gz + this->m_q3 * gx);
  qDot4 = 0.5f * ( this->m_q0 * gz + this->m_q1 * gy - this->m_q2 * gx);

  // Compute the objective function and jacobian (grad)
  float _2q0q2 = 2.0f * this->m_q0 * this->m_q2;
  float _2q2q3 = 2.0f * this->m_q2 * this->m_q3;
  float f1 = 2.0f*(this->m_q1*this->m_q3 - this->m_q0*this->m_q2) - ax;
  float f2 = 2.0f*(this->m_q0*this->m_q1 + this->m_q2*this->m_q3) - ay;
  float f3 = 2.0f*(0.5f - this->m_q1*this->m_q1 - this->m_q2*this->m_q2) - az;

  s0 = -_2q2 * f1 + _2q1 * f2;
  s1 = _2q3 * f1 + _2q0 * f2 - _4q1 * f3;
  s2 = -_2q0 * f1 + _2q3 * f2 - _4q2 * f3;
  s3 = _2q1 * f1 + _2q2 * f2;

  // Normalize step magnitude
  recipNorm = FlightMath::invSqrt(s0*s0 + s1*s1 + s2*s2 + s3*s3);
  s0 *= recipNorm;
  s1 *= recipNorm;
  s2 *= recipNorm;
  s3 *= recipNorm;

  // Apply feedback step
  qDot1 -= this->m_gradientStep * s0;
  qDot2 -= this->m_gradientStep * s1;
  qDot3 -= this->m_gradientStep * s2;
  qDot4 -= this->m_gradientStep * s3;

  // Integrate to yield quaternion
  this->m_q0 += qDot1 * dt;
  this->m_q1 += qDot2 * dt;
  this->m_q2 += qDot3 * dt;
  this->m_q3 += qDot4 * dt;

  // Normalise quaternion
  recipNorm = FlightMath::invSqrt(this->m_q0*this->m_q0 + this->m_q1*this->m_q1 + this->m_q2*this->m_q2 + this->m_q3*this->m_q3);
  this->m_q0 *= recipNorm;
  this->m_q1 *= recipNorm;
  this->m_q2 *= recipNorm;
  this->m_q3 *= recipNorm;
}

bool MPU::readRawAccelGyro(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(MPU_ACCEL_READ);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true); // we could read accel+temp+gyro, but read 14 to be safe
  if (Wire.available() < 14) return false;

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  int16_t temp = (Wire.read() << 8) | Wire.read(); // discard or use if you want
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();

  return true;
}

void MPU::calibrateGyro() {
  long sx=0, sy=0, sz=0;
  Serial.println("Calibrating gyro - keep still");
  for (int i=0;i<CAL_SAMPLES;i++) {
    int16_t ax,ay,az,gx,gy,gz;
    readRawAccelGyro(ax,ay,az,gx,gy,gz);
    sx += gx; sy += gy; sz += gz;

    delay(2);
  }

  m_gyroBiasX = sx / (float)CAL_SAMPLES;
  m_gyroBiasY = sy / (float)CAL_SAMPLES;
  m_gyroBiasZ = sz / (float)CAL_SAMPLES;

  Serial.println("Gyro biases:");
  Serial.println(m_gyroBiasX);
  Serial.println(m_gyroBiasY);
  Serial.println(m_gyroBiasZ);
}

void MPU::quaternionToEuler(float &yaw, float &pitch, float &roll) {
  // roll (x-axis rotation)
  roll = atan2f(2.0f*(this->m_q0*this->m_q1 + this->m_q2*this->m_q3), 1.0f - 2.0f*(this->m_q1*this->m_q1 + this->m_q2*this->m_q2)) * 180.0f / PI;
  // pitch (y-axis rotation)
  pitch = atan2f(2.0f*(this->m_q0*this->m_q2 - this->m_q1*this->m_q3), 1.0f - 2.0f*(this->m_q2*this->m_q2 + this->m_q3*this->m_q3)) * 180.0f / PI;
  // yaw (z-axis rotation)
  yaw = atan2f( 2.0f*(this->m_q0*this->m_q3 + this->m_q1*this->m_q2), 1.0f - 2.0f*(this->m_q2*this->m_q2 + this->m_q3*this->m_q3) ) * 180.0f / PI;
}

void MPU::init() {
  if (!m_hasShutdown)
    return;

  // Wake up MPU6050 and configure (adjust to your preferred ranges)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission(true); // wake
  // GYRO config: choose ±1000dps example (0x10). Match GYRO_SENS constant above.
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1B); Wire.write(0x10); Wire.endTransmission(true);
  // ACCEL config: ±8g (0x10) -- match ACCEL_SENS above
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1C); Wire.write(0x10); Wire.endTransmission(true);
  // DLPF / sample rate settings (optional)
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission(true);

  this->calibrateGyro();
  m_hasShutdown = false;
}

void MPU::shutDown() {
  if (m_hasShutdown)
    return;

  this->m_q0 = 1.0f;
  this->m_q1 = 0.0f;
  this->m_q2 = 0.0f;
  this->m_q3 = 0.0f;

  // bias (calibration)
  this->m_gyroBiasX = 0;
  this->m_gyroBiasY = 0;
  this->m_gyroBiasZ = 0;

  this->m_hasShutdown = true;
}

void MPU::update(float dt) {
  // read raw
  int16_t raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz;
  if (!readRawAccelGyro(raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz)) return;

  // convert accel -> g
  float ax = (float)raw_ax / ACCEL_SENS;
  float ay = (float)raw_ay / ACCEL_SENS;
  float az = (float)raw_az / ACCEL_SENS;

  // convert gyro -> deg/s, subtract bias, then to rad/s
  float gx_dps = ((float)raw_gx - this->m_gyroBiasX) / GYRO_SENS;
  float gy_dps = ((float)raw_gy - this->m_gyroBiasY) / GYRO_SENS;
  float gz_dps = ((float)raw_gz - this->m_gyroBiasZ) / GYRO_SENS;

  float gx = gx_dps * (PI / 180.0f);
  float gy = gy_dps * (PI / 180.0f);
  float gz = gz_dps * (PI / 180.0f);

  // run Madgwick IMU update
  MadgwickAHRSupdateIMU(gx, gy, gz, ax, ay, az, dt);
}