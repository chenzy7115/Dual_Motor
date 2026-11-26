//灯哥开源，遵循GNU协议，转载请著名版权！
//GNU开源协议（GNU General Public License, GPL）是一种自由软件许可协议，保障用户能够自由地使用、研究、分享和修改软件。
//该协议的主要特点是，要求任何修改或衍生的作品必须以相同的方式公开发布，即必须开源。此外，该协议也要求在使用或分发软件时，必须保留版权信息和许可协议。GNU开源协议是自由软件基金会（FSF）制定和维护的一种协议，常用于GNU计划的各个软件中。
// 双电机 FOC 公共 API。角度使用 rad，速度使用 rad/s，电流使用 A，电压使用 V。

#ifndef DENGFOC_H
#define DENGFOC_H

#include <Arduino.h>

// ==================== 底层 PWM 与驱动器 ====================
/** @brief 将三相对地电压转换为 M0 三相 PWM 占空比。 */
void M0_setPwm(float Ua, float Ub, float Uc);
/** @brief 将三相对地电压转换为 M1 三相 PWM 占空比。 */
void M1_setPwm(float Ua, float Ub, float Uc);
/** @brief 使能驱动器，高电平有效（与源硬件一致）。 */
void DFOC_enable();
/** @brief 禁用驱动器。 */
void DFOC_disable();
/** @brief 用 Park/Clark 逆变换把 M0 的 q 轴电压指令变为三相电压。 */
void M0_setTorque(float Uq,float angle_el);
/** @brief 用 Park/Clark 逆变换把 M1 的 q 轴电压指令变为三相电压。 */
void M1_setTorque(float Uq,float angle_el);
/** @brief 将任意角度归一化到 [0, 2*PI)。 */
float _normalizeAngle(float angle);

// ==================== 硬件与编码器初始化 ====================
/** @brief 设置母线电压并初始化 PWM、两路 I2C、编码器和电流采样。 */
void DFOC_Vbus(float power_supply);
/** @brief 校准 M0 电角度零点；_PP 为极对数，_DIR 为旋向。 */
void DFOC_M0_alignSensor(int _PP,int _DIR);
/** @brief 校准 M1 电角度零点；_PP 为极对数，_DIR 为旋向。 */
void DFOC_M1_alignSensor(int _PP,int _DIR);
/** @brief 获取 M0 归一化电角度。 */
float S0_electricalAngle();
/** @brief 获取 M1 归一化电角度。 */
float S1_electricalAngle();
/** @brief 由两相电流和电角度计算 q 轴电流。 */
float cal_Iq_Id(float current_a,float current_b,float angle_el);

// ==================== 串口命令 ====================
/** @brief 获取两台电机共用的串口目标角度，单位 rad。 */
float serial_motor_target();
/** @brief 消费 UART0 上以换行结尾的命令，并返回完整命令字符串。 */
String serialReceiveUserCommand();

// ==================== 传感器读取 ====================
/** @brief 获取 M0 滤波后的速度，单位 rad/s。 */
float DFOC_M0_Velocity();
/** @brief 获取 M1 滤波后的速度，单位 rad/s。 */
float DFOC_M1_Velocity();
/** @brief 获取 M0 累计角度，已乘旋向系数，单位 rad。 */
float DFOC_M0_Angle();
/** @brief 获取 M1 累计角度，已乘旋向系数，单位 rad。 */
float DFOC_M1_Angle();
/** @brief 获取 M0 滤波后的 q 轴电流，单位 A。 */
float DFOC_M0_Current();
/** @brief 获取 M1 滤波后的 q 轴电流，单位 A。 */
float DFOC_M1_Current();

// ==================== PID 参数设置 ====================
/** @brief 设置 M0 角度环 P/I/D、输出变化率限制和输出限幅。 */
void DFOC_M0_SET_ANGLE_PID(float P,float I,float D,float ramp,float limit);
/** @brief 设置 M0 速度环 P/I/D、输出变化率限制和输出限幅。 */
void DFOC_M0_SET_VEL_PID(float P,float I,float D,float ramp,float limit);
/** @brief 设置 M0 电流环 P/I/D 和输出变化率限制，限幅沿用 12.6。 */
void DFOC_M0_SET_CURRENT_PID(float P,float I,float D,float ramp);
/** @brief 设置 M1 角度环 P/I/D、输出变化率限制和输出限幅。 */
void DFOC_M1_SET_ANGLE_PID(float P,float I,float D,float ramp,float limit);
/** @brief 设置 M1 速度环 P/I/D、输出变化率限制和输出限幅。 */
void DFOC_M1_SET_VEL_PID(float P,float I,float D,float ramp,float limit);
/** @brief 设置 M1 电流环 P/I/D 和输出变化率限制，限幅沿用 12.6。 */
void DFOC_M1_SET_CURRENT_PID(float P,float I,float D,float ramp);
/** @brief 执行 M0 速度 PID，输入为速度误差。 */
float DFOC_M0_VEL_PID(float error);
/** @brief 执行 M0 角度 PID，输入为角度误差。 */
float DFOC_M0_ANGLE_PID(float error);
/** @brief 执行 M1 速度 PID，输入为速度误差。 */
float DFOC_M1_VEL_PID(float error);
/** @brief 执行 M1 角度 PID，输入为角度误差。 */
float DFOC_M1_ANGLE_PID(float error);

// ==================== 闭环控制接口 ====================
/** @brief M0 位置—速度—电流三级闭环，Target 单位为 rad。 */
void DFOC_M0_set_Velocity_Angle(float Target);
/** @brief M0 速度—电流闭环，Target 单位为 rad/s。 */
void DFOC_M0_setVelocity(float Target);
/** @brief M0 力位闭环（角度—电流），Target 单位为 rad。 */
void DFOC_M0_set_Force_Angle(float Target);
/** @brief M1 位置—速度—电流三级闭环，Target 单位为 rad。 */
void DFOC_M1_set_Velocity_Angle(float Target);
/** @brief M1 速度—电流闭环，Target 单位为 rad/s。 */
void DFOC_M1_setVelocity(float Target);
/** @brief M1 力位闭环（角度—电流），Target 单位为 rad。 */
void DFOC_M1_set_Force_Angle(float Target);
/** @brief M0 电流闭环，Target 为 q 轴电流，单位 A。 */
void DFOC_M0_setTorque(float Target);
/** @brief M1 电流闭环，Target 为 q 轴电流，单位 A。 */
void DFOC_M1_setTorque(float Target);
/** @brief 更新两台电机的编码器和电流采样，应在每个控制周期首先调用。 */
void runFOC();

#endif
