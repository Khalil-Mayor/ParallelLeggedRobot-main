#include "imu.h"
#include <Arduino.h>

IMU::IMU()
{
    // 初始化数据
    accelData.ax = 0;
    accelData.ay = 0;
    accelData.az = 0;
    gyroData.gx = 0;
    gyroData.gy = 0;
    gyroData.gz = 0;
    imuData.pitch = 0;
    imuData.roll = 0;
    imuData.yaw = 0;
    imuData.valid = false;
    imuData.timestamp = 0;
    imuData.accelData = &accelData;
    imuData.gyroData = &gyroData;
}

bool IMU::begin()
{
    // 唤醒ICM20602（默认进入睡眠模式）
    Wire.beginTransmission(ICM20602_ADDR);
    Wire.write(PWR_MGMT_1);
    Wire.write(0);                        // 写入0唤醒设备
  if (Wire.endTransmission(true) != 0) {
    return false;
  }

    /*加速度寄存器配置*/
    Wire.beginTransmission(ICM20602_ADDR);
    Wire.write(A_ADDR);
    Wire.write(a_full_scale[AFS_SEL]);
    if (Wire.endTransmission(true) != 0) {
      return false;
    }
    factor_a = a_scale[AFS_SEL];

    /*角速度寄存器配置*/
    Wire.beginTransmission(ICM20602_ADDR);
    Wire.write(G_ADDR);
    Wire.write(g_full_scale[GFS_SEL]);
    if (Wire.endTransmission(true) != 0) {
      return false;
    }
    factor_g = g_scale[GFS_SEL];
    return true;
}

// 读取加速度计数据函数
void IMU::readAccelData() {
  Wire.beginTransmission(ICM20602_ADDR);
  Wire.write(ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) {
    return;
  }
  size_t bytes = Wire.requestFrom((uint8_t)ICM20602_ADDR, (size_t)6, true);
  if (bytes != 6 || Wire.available() < 6) {
    return;
  }

  accelData.ax = (Wire.read() << 8) | Wire.read();  // ACCEL_XOUT
  accelData.ay = (Wire.read() << 8) | Wire.read();  // ACCEL_YOUT
  accelData.az = (Wire.read() << 8) | Wire.read();  // ACCEL_ZOUT
}

// 读取陀螺仪数据函数
void IMU::readGyroData() {
  Wire.beginTransmission(ICM20602_ADDR);
  Wire.write(GYRO_XOUT_H);
  if (Wire.endTransmission(false) != 0) {
    return;
  }
  size_t bytes = Wire.requestFrom((uint8_t)ICM20602_ADDR, (size_t)6, true);
  if (bytes != 6 || Wire.available() < 6) {
    return;
  }

  gyroData.gx = (Wire.read() << 8) | Wire.read();  // GYRO_XOUT
  gyroData.gy = (Wire.read() << 8) | Wire.read();  // GYRO_YOUT
  gyroData.gz = (Wire.read() << 8) | Wire.read();  // GYRO_ZOUT
}
