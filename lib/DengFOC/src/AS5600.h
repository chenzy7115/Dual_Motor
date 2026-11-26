#ifndef AS5600_H
#define AS5600_H

#include <Arduino.h>
#include "Wire.h"

/**
 * @brief 单个 AS5600 编码器读取与圈数/速度估计。
 * @note Sensor_update() 更新角度基准，getVelocity() 执行差分并保存下一次计算基准。
 */
class Sensor_AS5600
{
  public:
    /** @brief 记录电机编号，当前用于区分 M0/M1 实例。 */
    Sensor_AS5600(int Mot_Num);
    /** @brief 绑定 I2C 总线并等待编码器稳定。 */
    void Sensor_init(TwoWire* _wire = &Wire);
    /** @brief 读取单圈角度并检测跨零时的整圈跳变。 */
    void Sensor_update();
    /** @brief 获取含整圈计数的累计机械角度，单位 rad。 */
    float getAngle();
    /** @brief 获取机械角速度，单位 rad/s。 */
    float getVelocity();
    /** @brief 获取最近一次更新的单圈机械角度，范围 [0, 2*PI)。 */
    float getMechanicalAngle();
    /** @brief 直接读取 AS5600 的 12 位角度寄存器并换算为 rad。 */
    double getSensorAngle();
  private:
    int _Mot_Num;                         //!< 电机编号
    float angle_prev=0;                   //!< 最近一次单圈角度，rad
    long angle_prev_ts=0;                 //!< 最近一次角度采样的 micros() 时间戳
    float vel_angle_prev=0;               //!< 上一次速度计算的单圈角度基准
    long vel_angle_prev_ts=0;             //!< 上一次速度计算的时间戳
    int32_t full_rotations=0;             //!< 累计整圈数，正负表示旋向
    int32_t vel_full_rotations=0;         //!< 速度计算使用的整圈数基准
    TwoWire* wire;                        //!< 当前编码器绑定的 I2C 总线
};

#endif
