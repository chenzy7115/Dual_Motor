#include "lowpass_filter.h"

/** @file lowpass_filter.cpp
 *  @brief 根据实际调用间隔更新系数的一阶低通滤波实现。
 */

/** @brief 设置滤波时间常数，并将历史输出和时间戳初始化。 */
LowPassFilter::LowPassFilter(float time_constant)
    : Tf(time_constant)
    , y_prev(0.0f)
{
    timestamp_prev = micros();
}


/**
 * @brief 对一个新样本执行低通滤波。
 * @param x 本次输入样本。
 * @return 滤波结果；长间隔时直接采用新样本以快速恢复。
 */
float LowPassFilter::operator() (float x)
{
    // 根据实际经过时间计算滤波系数，避免假设固定控制周期。
    unsigned long timestamp = micros();
    float dt = (timestamp - timestamp_prev)*1e-6f;

    // 时间间隔异常时回退到 1 ms。
    if (dt < 0.0f ) dt = 1e-3f;
    else if(dt > 0.3f) {
        // 长时间暂停后不再沿用陈旧输出，直接跟随当前输入。
        y_prev = x;
        timestamp_prev = timestamp;
        return x;
    }

    // 一阶离散低通：alpha 越大，历史输出权重越高。
    float alpha = Tf/(Tf + dt);
    float y = alpha*y_prev + (1.0f - alpha)*x;
    y_prev = y;
    timestamp_prev = timestamp;
    return y;
}
