#pragma once

// lolin32_lite 引脚映射，数值保持与源工程一致。
// 电机 0：三相 PWM、两路电流采样、I2C 总线 0。
constexpr int DENG_FOC_M0_PWM_A = 32;
constexpr int DENG_FOC_M0_PWM_B = 33;
constexpr int DENG_FOC_M0_PWM_C = 25;
constexpr uint8_t DENG_FOC_M0_PWM_CHANNEL_A = 0;
constexpr uint8_t DENG_FOC_M0_PWM_CHANNEL_B = 1;
constexpr uint8_t DENG_FOC_M0_PWM_CHANNEL_C = 2;
constexpr int DENG_FOC_M0_CURRENT_A = 39;
constexpr int DENG_FOC_M0_CURRENT_B = 36;
constexpr int DENG_FOC_M0_I2C_SDA = 19;
constexpr int DENG_FOC_M0_I2C_SCL = 18;

// 电机 1：三相 PWM、两路电流采样、I2C 总线 1。
constexpr int DENG_FOC_M1_PWM_A = 26;
constexpr int DENG_FOC_M1_PWM_B = 27;
constexpr int DENG_FOC_M1_PWM_C = 14;
constexpr uint8_t DENG_FOC_M1_PWM_CHANNEL_A = 3;
constexpr uint8_t DENG_FOC_M1_PWM_CHANNEL_B = 4;
constexpr uint8_t DENG_FOC_M1_PWM_CHANNEL_C = 5;
constexpr int DENG_FOC_M1_CURRENT_A = 35;
constexpr int DENG_FOC_M1_CURRENT_B = 34;
constexpr int DENG_FOC_M1_I2C_SDA = 23;
constexpr int DENG_FOC_M1_I2C_SCL = 5;

constexpr int DENG_FOC_ENABLE = 12;
constexpr uint32_t DENG_FOC_PWM_FREQUENCY = 30000;
constexpr uint8_t DENG_FOC_PWM_RESOLUTION_BITS = 8;
constexpr uint32_t DENG_FOC_PWM_MAX_DUTY = (1UL << DENG_FOC_PWM_RESOLUTION_BITS) - 1;
constexpr uint32_t DENG_FOC_I2C_FREQUENCY = 400000UL;

// 源工程使用 12 位 ADC、3.3 V 量程、0.01 Ω 采样电阻和 50 倍放大器增益。
constexpr float DENG_FOC_ADC_REFERENCE_VOLTAGE = 3.3f;
constexpr float DENG_FOC_ADC_MAX_COUNTS = 4095.0f;
constexpr float DENG_FOC_CURRENT_SHUNT_RESISTOR = 0.01f;
constexpr float DENG_FOC_CURRENT_AMPLIFIER_GAIN = 50.0f;
