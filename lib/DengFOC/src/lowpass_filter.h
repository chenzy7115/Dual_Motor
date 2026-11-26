#ifndef LOWPASS_FILTER_H
#define LOWPASS_FILTER_H

#include <Arduino.h>

/**
 * @brief 时间常数可配置的一阶低通滤波器。
 * @note 根据两次调用的真实时间间隔自动调整滤波系数。
 */
class LowPassFilter
{
public:
    /**
      * @param Tf 低通时间常数，单位秒；越大响应越慢、滤波越强。
      */
    LowPassFilter(float Tf);
    ~LowPassFilter() = default;

    /** @brief 输入一个新样本并返回滤波结果。 */
    float operator() (float x);
    float Tf; //!< 低通时间常数，秒

protected:
    unsigned long timestamp_prev;  //!< 上一次滤波的 micros() 时间戳
    float y_prev; //!< 上一次滤波输出
};

#endif
