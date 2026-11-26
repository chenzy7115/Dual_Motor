#ifndef PID_H
#define PID_H

/**
 * @brief 带 trapezoidal 积分、微分、输出限幅和变化率限制的离散 PID。
 * @note 调用 operator() 时输入误差，返回经过限幅的控制量。
 */
class PIDController
{
public:
    /** @brief 设置 P/I/D、输出变化率限制 ramp 和对称输出限幅 limit。 */
    PIDController(float P, float I, float D, float ramp, float limit);
    ~PIDController() = default;

    /** @brief 根据本次误差和实际采样间隔计算一次 PID 输出。 */
    float operator() (float error);

    float P; //!< 比例增益(P环增益)
    float I; //!< 积分增益（I环增益）
    float D; //!< 微分增益（D环增益）
    float output_ramp; //!< 输出变化率限制，控制量/秒
    float limit; //!< 对称输出限幅，即 [-limit, limit]
protected:
    float error_prev; //!< 上一次误差
    float output_prev;  //!< 上一次限幅后的输出
    float integral_prev; //!< 上一次积分量
    unsigned long timestamp_prev; //!< 上一次计算的 micros() 时间戳
};

#endif
