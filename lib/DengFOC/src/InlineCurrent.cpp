#include <Arduino.h>
#include "InlineCurrent.h"
#include "board_config.h"

/** @file InlineCurrent.cpp
 *  @brief 两台电机的 ADC 采样、零偏校准和电流换算。
 */


//  - shunt_resistor  - 分流电阻值
//  - gain  - 电流检测运算放大器增益
//  - phA   - A 相 adc 引脚
//  - phB   - B 相 adc 引脚
//  - phC   - C 相 adc 引脚（可选）


// 将 ADC 计数乘以参考电压/满量程计数，得到采样电压。
#define _ADC_CONV (DENG_FOC_ADC_REFERENCE_VOLTAGE / DENG_FOC_ADC_MAX_COUNTS)

// 用特殊值表示未连接的第三相 ADC，而不是使用有效 GPIO。
#define NOT_SET -12345.0
#define _isset(a) ( (a) != (NOT_SET) )

/**
 * @brief 根据电机编号加载引脚、采样电阻和放大器增益。
 * @param Mot_Num 0 对应 M0，1 对应 M1。
 */
CurrSense::CurrSense(int Mot_Num)
{
  // 原工程仅使用两相电流，明确禁用未连接的第三相 ADC。
  pinC = NOT_SET;
  if(Mot_Num==0)
  {
    pinA = DENG_FOC_M0_CURRENT_A;
    pinB = DENG_FOC_M0_CURRENT_B;
    _shunt_resistor = DENG_FOC_CURRENT_SHUNT_RESISTOR;
    amp_gain  = DENG_FOC_CURRENT_AMPLIFIER_GAIN;

    // 电压到电流的换算：先除以采样电阻，再除以放大器增益。
    volts_to_amps_ratio = 1.0f /_shunt_resistor / amp_gain; // volts to amps

    // 当前硬件三相增益相同，沿用源工程的 V3P 配置。
     gain_a = volts_to_amps_ratio;
     gain_b = volts_to_amps_ratio;

    // 源工程保留的 V4 独立增益示例，当前未启用。
//    gain_a = volts_to_amps_ratio;
//    gain_b = volts_to_amps_ratio


    gain_c = volts_to_amps_ratio;
  }
  if(Mot_Num==1)
  {
    pinA = DENG_FOC_M1_CURRENT_A;
    pinB = DENG_FOC_M1_CURRENT_B;
    _shunt_resistor = DENG_FOC_CURRENT_SHUNT_RESISTOR;
    amp_gain  = DENG_FOC_CURRENT_AMPLIFIER_GAIN;

    // 电压到电流的换算：先除以采样电阻，再除以放大器增益。
    volts_to_amps_ratio = 1.0f /_shunt_resistor / amp_gain; // volts to amps

    // 当前硬件三相增益相同，沿用源工程的 V3P 配置。
     gain_a = volts_to_amps_ratio;
     gain_b = volts_to_amps_ratio;

    // 源工程保留的 V4 独立增益示例，当前未启用。
//    gain_a = volts_to_amps_ratio;
//    gain_b = volts_to_amps_ratio

    gain_c = volts_to_amps_ratio;
  }
}
/** @brief 读取一个 ADC 通道并返回电压，单位 V。 */
float CurrSense::readADCVoltageInline(const int pinA){
  uint32_t raw_adc = analogRead(pinA);
  return raw_adc * _ADC_CONV;
}
/** @brief 配置实际连接的 ADC 引脚为输入，跳过未连接的 C 相。 */
void CurrSense::configureADCInline(const int pinA,const int pinB, const int pinC){
  pinMode(pinA, INPUT);
  pinMode(pinB, INPUT);
  if( _isset(pinC) ) pinMode(pinC, INPUT);
}

// 在零电流状态连续采样并求平均，得到各相 ADC 零偏。
void CurrSense::calibrateOffsets(){
    const int calibration_rounds = 1000;

    // 查找0电流时候的电压
    offset_ia = 0;
    offset_ib = 0;
    offset_ic = 0;
    // 读数1000次
    for (int i = 0; i < calibration_rounds; i++) {
        offset_ia += readADCVoltageInline(pinA);
        offset_ib += readADCVoltageInline(pinB);
        if(_isset(pinC)) offset_ic += readADCVoltageInline(pinC);
        delay(1);
    }
    // 求平均，得到误差
    offset_ia = offset_ia / calibration_rounds;
    offset_ib = offset_ib / calibration_rounds;
    if(_isset(pinC)) offset_ic = offset_ic / calibration_rounds;
}

/** @brief 初始化 ADC 分辨率、衰减和引脚，然后执行零偏校准。 */
void CurrSense::init(){
    // 显式采用源工程的 12 位 ADC 和 11 dB 衰减配置。
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);
    // 配置函数
    configureADCInline(pinA,pinB,pinC);
    // 校准
    calibrateOffsets();
}


/** @brief 读取 A/B 相电流；C 相未连接时固定返回 0。 */
void CurrSense::getPhaseCurrents(){
    current_a = (readADCVoltageInline(pinA) - offset_ia)*gain_a;// amps
    current_b = (readADCVoltageInline(pinB) - offset_ib)*gain_b;// amps
    current_c = (!_isset(pinC)) ? 0 : (readADCVoltageInline(pinC) - offset_ic)*gain_c; // amps
}
