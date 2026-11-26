#include "AS5600.h"
#include "Wire.h"
#include <Arduino.h>

/** @file AS5600.cpp
 *  @brief AS5600 寄存器读取、单圈角度换算、整圈累计和速度估计。
 */

// 一整圈对应的弧度数。
#define _2PI 6.28318530718f



/**
 * @brief 读取 AS5600 角度寄存器 0x0C/0x0D。
 * @return 12 位原始角度换算后的单圈角度，单位 rad。
 */
double Sensor_AS5600::getSensorAngle() {
  uint8_t angle_reg_msb = 0x0C; //!< 角度数据高字节寄存器地址

  byte readArray[2];
  uint16_t readValue = 0;

  // 先写入寄存器地址，再保持重复起始条件读取两个字节。
  wire->beginTransmission(0x36);
  wire->write(angle_reg_msb);
  wire->endTransmission(false);

  wire->requestFrom(0x36, (uint8_t)2);
  for (byte i=0; i < 2; i++) {
    readArray[i] = wire->read();
  }
  // 源实现按 12 位有效位拼接高、低字节。
  int _bit_resolution=12;
  int _bits_used_msb=11-7;
  float cpr = pow(2, _bit_resolution);
  int lsb_used = _bit_resolution - _bits_used_msb;

  uint8_t lsb_mask = (uint8_t)( (2 << lsb_used) - 1 );
  uint8_t msb_mask = (uint8_t)( (2 << _bits_used_msb) - 1 );

  readValue = ( readArray[1] &  lsb_mask );
  readValue += ( ( readArray[0] & msb_mask ) << lsb_used );
  return (readValue/ (float)cpr) * _2PI;
}

/** @brief 保存电机编号。 */
Sensor_AS5600::Sensor_AS5600(int Mot_Num) {
   _Mot_Num=Mot_Num;  //使得 Mot_Num 可以统一在该文件调用

}

/**
 * @brief 绑定 I2C 并初始化角度/速度基准。
 * @note 源工程使用多次读数配合短延时等待传感器稳定。
 */
void Sensor_AS5600::Sensor_init(TwoWire* _wire) {
    wire=_wire;
    wire->begin();   //电机Sensor
    delay(500);
    getSensorAngle();
    delayMicroseconds(1);
    vel_angle_prev = getSensorAngle();
    vel_angle_prev_ts = micros();
    delay(1);
    getSensorAngle();
    delayMicroseconds(1);
    angle_prev = getSensorAngle();
    angle_prev_ts = micros();
}
/**
 * @brief 更新单圈角度，并通过大于 0.8 圈的跳变识别跨零整圈。
 */
void Sensor_AS5600::Sensor_update() {
    float val = getSensorAngle();
    angle_prev_ts = micros();
    float d_angle = val - angle_prev;
    // 圈数检测
    if(abs(d_angle) > (0.8f*_2PI) ) full_rotations += ( d_angle > 0 ) ? -1 : 1;
    angle_prev = val;
}

/** @brief 返回最近一次更新的单圈机械角度，单位 rad。 */
float Sensor_AS5600::getMechanicalAngle() {
    return angle_prev;
}

/** @brief 返回整圈数与单圈角度之和，得到累计机械角度。 */
float Sensor_AS5600::getAngle(){
    return (float)full_rotations * _2PI + angle_prev;
}

/**
 * @brief 用相邻两次角度基准差分计算速度。
 * @return 机械角速度，单位 rad/s；同时更新下一次差分基准。
 */
float Sensor_AS5600::getVelocity() {
    // 由 micros() 时间戳计算实际采样间隔，单位秒。
    float Ts = (angle_prev_ts - vel_angle_prev_ts)*1e-6;
    // 时间间隔为 0 时使用 1 ms，避免除零。
    if(Ts <= 0) Ts = 1e-3f;
    // 整圈差值与单圈差值共同构成跨零后的总角位移。
    float vel = ( (float)(full_rotations - vel_full_rotations)*_2PI + (angle_prev - vel_angle_prev) ) / Ts;
    // 保存本次角度、整圈数和时间戳，供下一次差分使用。
    vel_angle_prev = angle_prev;
    vel_full_rotations = full_rotations;
    vel_angle_prev_ts = angle_prev_ts;
    return vel;
}
