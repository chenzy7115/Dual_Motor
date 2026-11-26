#ifndef INLINE_CURRENT_H
#define INLINE_CURRENT_H

#include <Arduino.h>

/**
 * @brief 双电机在线电流采样：ADC 零偏校准与两相电流读取。
 * @note 源硬件只连接 A/B 两相；C 相默认禁用，FOC 使用两相 Clark 变换。
 */
class CurrSense
{
  public:
    /** @brief 按电机编号选择 ADC 引脚和采样参数，Mot_Num 为 0 或 1。 */
    CurrSense(int Mot_Num);
    /** @brief 将 ADC 原始计数换算为采样电压，单位 V。 */
    float readADCVoltageInline(const int pinA);
    /** @brief 将已连接的 ADC 通道配置为输入。 */
    void configureADCInline(const int pinA,const int pinB, const int pinC);
    /** @brief 在零电流状态下采样 1000 次，计算各相电压零偏。 */
    void calibrateOffsets();
    /** @brief 设置 ADC 分辨率/衰减，配置引脚并执行零偏校准。 */
    void init();
    /** @brief 读取各相电压，扣除零偏后换算为电流，单位 A。 */
    void getPhaseCurrents();

    float current_a;      //!< A 相电流，A
    float current_b;      //!< B 相电流，A
    float current_c;      //!< C 相电流，A；未连接时固定为 0
    int pinA;             //!< A 相 ADC GPIO
    int pinB;             //!< B 相 ADC GPIO
    int pinC;             //!< C 相 ADC GPIO；NOT_SET 表示未连接
    float offset_ia;      //!< A 相零电流电压，V
    float offset_ib;      //!< B 相零电流电压，V
    float offset_ic;      //!< C 相零电流电压，V
    float _shunt_resistor; //!< 采样电阻，Ω
    float amp_gain;        //!< 电流放大器增益倍数
    float volts_to_amps_ratio; //!< 电压到电流的换算系数，A/V
    float gain_a;          //!< A 相电流换算增益
    float gain_b;          //!< B 相电流换算增益
    float gain_c;          //!< C 相电流换算增益
  private:
    int _Mot_Num;          //!< 电机编号
};

#endif
