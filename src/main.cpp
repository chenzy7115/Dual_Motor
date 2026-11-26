// DengFOC V0.2
// 灯哥开源，遵循GNU协议，转载请著名版权！
// GNU开源协议（GNU General Public License, GPL）是一种自由软件许可协议，保障用户能够自由地使用、研究、分享和修改软件。
// 该协议的主要特点是，要求任何修改或衍生的作品必须以相同的方式公开发布，即必须开源。此外，该协议也要求在使用或分发软件时，必须保留版权信息和许可协议。GNU开源协议是自由软件基金会（FSF）制定和维护的一种协议，常用于GNU计划的各个软件中。
//  双电机闭环 FOC 应用入口：初始化、传感器更新、三级闭环和串口交互。

#include <Arduino.h>
#include "DengFOC.h"

/**
 * @brief 上电初始化。
 * @note 校准时驱动器已经使能，电机会产生位移，使用前必须确保机械安全。
 */
void setup()
{
  // UART0 同时用于命令输入和状态输出。
  Serial.begin(115200);
  // 初始化六路 PWM、两路 I2C 编码器、ADC 和电流零偏。
  DFOC_Vbus(12.6); // 设定驱动器供电电压
  DFOC_enable();
  // 7 为电机极对数，-1 为编码器计数方向。
  DFOC_M0_alignSensor(7, 1);
  DFOC_M1_alignSensor(7, 1);
  // 若电机 1 的实际旋向相反，可在完成安全检查后改用下一行。
  // DFOC_M1_alignSensor(7,1);
}

// 状态打印计数器，避免每个控制周期都占用串口带宽。
int count = 0;

/**
 * @brief 主循环：先更新传感器，再执行两台电机的位置—速度—电流闭环。
 * @note 原工程使用同一个串口目标值控制两台电机，本移植保留该行为。
 */
void loop()
{
  // 读取两台编码器和四路电流采样，后续控制函数使用这些最新值。
  runFOC();
  // DFOC_M0_setTorque(1);
  // DFOC_M1_setTorque(1);

  // 以下为源工程保留的力位闭环和速度闭环参数示例，当前未启用。
  // 力位（加入电流环后）
  // DFOC_M0_SET_ANGLE_PID(0.5,0,0.003,100000,0.1);
  // DFOC_M0_SET_CURRENT_PID(1.25,50,0,100000);
  // DFOC_M0_set_Force_Angle(serial_motor_target());
  // DFOC_M1_SET_ANGLE_PID(0.5,0,0.003,100000,0.1);
  // DFOC_M1_SET_CURRENT_PID(1.25,50,0,100000);
  // DFOC_M1_set_Force_Angle(serial_motor_target());

  // 速度（加入电流环后）
  //  DFOC_M0_SET_VEL_PID(3,2,0,100000,0.5);
  //  DFOC_M0_SET_CURRENT_PID(0.5,50,0,100000);
  //  DFOC_M0_setVelocity(serial_motor_target());
  //  DFOC_M0_SET_VEL_PID(0.1,2,0,100000,0.5);
  //  DFOC_M0_SET_CURRENT_PID(0.5,50,0,100000);
  //  DFOC_M0_setVelocity(serial_motor_target());

  // 电机 0 位置—速度—电流闭环。
  // 角度环：P=1，I=0，D=0，输出变化率限制=100000，输出限幅=30。
  // 速度环：P=0.02，I=1，D=0，输出变化率限制=100000，输出限幅=0.5。
  // 电流环：P=5，I=200，D=0，输出变化率限制=100000，输出限幅沿用 12.6。
  // 目标单位为弧度，内部误差先转换为度，再交给源工程 PID
  // DFOC_M0_SET_ANGLE_PID(1, 0, 0, 100000, 30);
  // DFOC_M0_SET_VEL_PID(0.02, 1, 0, 100000, 0.5);
  // DFOC_M0_SET_CURRENT_PID(5, 200, 0, 100000);
  // DFOC_M0_set_Velocity_Angle(serial_motor_target());
  // 电机 1 使用与电机 0 相同的三级闭环参数。
  // 电机 1 速度环和电流环参数。
  // DFOC_M1_SET_ANGLE_PID(1, 0, 0, 100000, 30);
  // DFOC_M1_SET_VEL_PID(0.02, 1, 0, 100000, 0.5);
  // DFOC_M1_SET_CURRENT_PID(5, 200, 0, 100000);
  // DFOC_M1_set_Velocity_Angle(serial_motor_target());
  // 以下为源工程保留的纯电流力矩控制示例，当前未启用。
  // 电流力矩
  // DFOC_M1_SET_CURRENT_PID(5,200,0,100000);
  // DFOC_M0_SET_CURRENT_PID(5,200,0,100000);

  // DFOC_M0_setTorque(serial_motor_target());
  // DFOC_M1_setTorque(serial_motor_target());

  // 双电机角度差耦合控制：两台电机均使用纯电流环，不经过速度环和角度环。
  // M0 电流环参数：P=0.5，I=50，D=0，输出变化率限制=100000。
  DFOC_M0_SET_CURRENT_PID(0.5, 50, 0, 100000);
  // M1 电流环使用与 M0 相同的参数。
  DFOC_M1_SET_CURRENT_PID(0.5, 50, 0, 100000);

  // 耦合系数 0.2 的单位为 A/rad；角度参数均为累计机械角，单位 rad。
  // M0 的 q 轴电流目标与“M1 角度－M0 角度”成正比，用于跟随 M1。
  DFOC_M0_setTorque(0.2 * (DFOC_M1_Angle() - DFOC_M0_Angle()));
  // M1 使用相反的电流目标，使两台电机相互拉近并趋向角度同步。
  DFOC_M1_setTorque(0.2 * (DFOC_M0_Angle() - DFOC_M1_Angle()));

  count++;
  // 每 101 个主循环打印一次，降低串口输出对控制周期的影响。
  if (count > 100)
  {
    count = 0;
    // CSV 顺序：电机 0 电流(A)、累计角度(rad)、速度(rad/s)、目标角度(rad)。
    // Serial.printf("%f\n", DFOC_M0_Current());
    Serial.printf("%f,%f,%f,%f\n", DFOC_M0_Current(), DFOC_M0_Angle(), DFOC_M0_Velocity(), serial_motor_target());
    // 可选调试输出：机械/电角度或两台电机的电流。
    // Serial.printf("%f,%f,%f\n", DFOC_M0_Angle(), S0_electricalAngle(),S1_electricalAngle());
    // Serial.printf("%f,%f,%f\n", DFOC_M0_Current(), DFOC_M1_Current(),serial_motor_target());
  }
  // 读取以换行结尾的单浮点数命令，并更新两台电机的共同目标。
  serialReceiveUserCommand();
}
