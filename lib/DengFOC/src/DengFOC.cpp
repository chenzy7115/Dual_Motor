#include <Arduino.h>
#include "AS5600.h"
#include "lowpass_filter.h"
#include "pid.h"
#include "InlineCurrent.h"   //引入在线电流检测
#include "board_config.h"

/** @file DengFOC.cpp
 *  @brief 双电机 FOC 硬件适配、传感器读取和位置—速度—电流闭环实现。
 *  @note 控制结构沿用源工程；硬件参数集中在 board_config.h。
 */

// 通用数值限幅宏。
#define _constrain(amt,low,high) ((amt)<(low)?(low):((amt)>(high)?(high):(amt)))

float voltage_power_supply; //!< 驱动器母线电压，V；同时用于 PWM 占空比和电压限幅
#define _3PI_2 4.71238898038f //!< 3*PI/2，编码器对齐时施加的电角度
float S0_zero_electric_angle=0; //!< M0 电角度零点，rad
float S1_zero_electric_angle=0; //!< M1 电角度零点，rad

// M0 电机参数与硬件引脚；极对数和方向由 alignSensor() 设置。
int M0_PP=1,M0_DIR=1;
int M0_pwmA = DENG_FOC_M0_PWM_A;
int M0_pwmB = DENG_FOC_M0_PWM_B;
int M0_pwmC = DENG_FOC_M0_PWM_C;
// M1 电机参数与硬件引脚。
int M1_PP=1,M1_DIR=1;
int M1_pwmA = DENG_FOC_M1_PWM_A;
int M1_pwmB = DENG_FOC_M1_PWM_B;
int M1_pwmC = DENG_FOC_M1_PWM_C;
int enable = DENG_FOC_ENABLE; //!< 驱动器使能 GPIO，高电平有效

// 速度/电流低通滤波时间常数，单位秒，沿用源工程数值。
LowPassFilter M0_Vel_Flt = LowPassFilter(0.01);
LowPassFilter M1_Vel_Flt = LowPassFilter(0.01);
LowPassFilter M0_Curr_Flt = LowPassFilter(0.05);
LowPassFilter M1_Curr_Flt = LowPassFilter(0.05);

// 两台电机各自的 PID 控制器。母线电压在全局初始化时为 0，
// DFOC_Vbus() 会重新设置 M0 速度环限幅；主循环每次都会设置三级环参数。
PIDController vel_loop_M0 = PIDController(2, 0, 0, 100000, voltage_power_supply/2);
PIDController angle_loop_M0 = PIDController(2, 0, 0, 100000, 100);
PIDController current_loop_M0 = PIDController(1.2, 0, 0, 100000, 12.6);
PIDController vel_loop_M1 = PIDController(2, 0, 0, 100000, voltage_power_supply/2);
PIDController angle_loop_M1 = PIDController(2, 0, 0, 100000, 100);
PIDController current_loop_M1 = PIDController(1.2, 0, 0, 100000, 12.6);

// 两台 AS5600 分别绑定独立 I2C 总线，避免同地址设备冲突。
Sensor_AS5600 S0=Sensor_AS5600(0);
Sensor_AS5600 S1 = Sensor_AS5600(1);
TwoWire S0_I2C = TwoWire(0);
TwoWire S1_I2C = TwoWire(1);

// 两相 Clark 变换使用的常量。
#define _1_SQRT3 0.57735026919f
#define _2_SQRT3 1.15470053838f

// 两台电机分别使用一个在线电流采样对象，各自保存 ADC 引脚和零偏。
CurrSense CS_M0= CurrSense(0);
CurrSense CS_M1= CurrSense(1);



// ==================== PID 参数设置 ====================
/** @brief 设置 M0 速度环参数和对称输出限幅。 */
void DFOC_M0_SET_VEL_PID(float P,float I,float D,float ramp,float limit)
{
  vel_loop_M0.P=P;
  vel_loop_M0.I=I;
  vel_loop_M0.D=D;
  vel_loop_M0.output_ramp=ramp;
  vel_loop_M0.limit=limit;
}
/** @brief 设置 M0 角度环参数和对称输出限幅。 */
void DFOC_M0_SET_ANGLE_PID(float P,float I,float D,float ramp,float limit)
{
  angle_loop_M0.P=P;
  angle_loop_M0.I=I;
  angle_loop_M0.D=D;
  angle_loop_M0.output_ramp=ramp;
  angle_loop_M0.limit=limit;
}
/** @brief 设置 M0 电流环参数；输出限幅保持为 12.6。 */
void DFOC_M0_SET_CURRENT_PID(float P,float I,float D,float ramp)
{
  current_loop_M0.P=P;
  current_loop_M0.I=I;
  current_loop_M0.D=D;
  current_loop_M0.output_ramp=ramp;

}
/** @brief 设置 M1 速度环参数和对称输出限幅。 */
void DFOC_M1_SET_VEL_PID(float P,float I,float D,float ramp,float limit)
{
  vel_loop_M1.P=P;
  vel_loop_M1.I=I;
  vel_loop_M1.D=D;
  vel_loop_M1.output_ramp=ramp;
  vel_loop_M1.limit=limit;
}
/** @brief 设置 M1 角度环参数和对称输出限幅。 */
void DFOC_M1_SET_ANGLE_PID(float P,float I,float D,float ramp,float limit)
{
  angle_loop_M1.P=P;
  angle_loop_M1.I=I;
  angle_loop_M1.D=D;
  angle_loop_M1.output_ramp=ramp;
  angle_loop_M1.limit=limit;
}
/** @brief 设置 M1 电流环参数；输出限幅保持为 12.6。 */
void DFOC_M1_SET_CURRENT_PID(float P,float I,float D,float ramp)
{
  current_loop_M1.P=P;
  current_loop_M1.I=I;
  current_loop_M1.D=D;
  current_loop_M1.output_ramp=ramp;

}


/** @brief 使用 M0 速度误差执行一次速度 PID。 */
float DFOC_M0_VEL_PID(float error)
{
   return vel_loop_M0(error);

}
/** @brief 使用 M0 角度误差执行一次角度 PID。 */
float DFOC_M0_ANGLE_PID(float error)
{
  return angle_loop_M0(error);
}
/** @brief 使用 M1 速度误差执行一次速度 PID。 */
float DFOC_M1_VEL_PID(float error)
{
   return vel_loop_M1(error);

}
/** @brief 使用 M1 角度误差执行一次角度 PID。 */
float DFOC_M1_ANGLE_PID(float error)
{
  return angle_loop_M1(error);
}


/**
 * @brief 用 fmod 将任意角度归一化到 [0, 2*PI)。
 */
float _normalizeAngle(float angle){
  // 先取余数，再为负数结果加上 2*PI。
  float a = fmod(angle, 2*PI);
  return a >= 0 ? a : (a + 2*PI);
}


/**
 * @brief 将 M0 三相对地电压限幅后写入 PWM。
 * @param Ua A 相输出电压，单位 V。
 * @param Ub B 相输出电压，单位 V。
 * @param Uc C 相输出电压，单位 V。
 */
void M0_setPwm(float Ua, float Ub, float Uc) {
  // 限制上限
  Ua = _constrain(Ua, 0.0f, voltage_power_supply);
  Ub = _constrain(Ub, 0.0f, voltage_power_supply);
  Uc = _constrain(Uc, 0.0f, voltage_power_supply);
  // 计算占空比
  // 限制占空比从0到1
  float dc_a = _constrain(Ua / voltage_power_supply, 0.0f , 1.0f );
  float dc_b = _constrain(Ub / voltage_power_supply, 0.0f , 1.0f );
  float dc_c = _constrain(Uc / voltage_power_supply, 0.0f , 1.0f );

  // 新版 Arduino-ESP32 LEDC API：通道与硬件引脚在初始化时绑定。
  ledcWriteChannel(DENG_FOC_M0_PWM_CHANNEL_A, dc_a*DENG_FOC_PWM_MAX_DUTY);
  ledcWriteChannel(DENG_FOC_M0_PWM_CHANNEL_B, dc_b*DENG_FOC_PWM_MAX_DUTY);
  ledcWriteChannel(DENG_FOC_M0_PWM_CHANNEL_C, dc_c*DENG_FOC_PWM_MAX_DUTY);
}

/** @brief 将 M1 三相对地电压限幅后写入 PWM，单位 V。 */
void M1_setPwm(float Ua, float Ub, float Uc) {
  // 限制上限
  Ua = _constrain(Ua, 0.0f, voltage_power_supply);
  Ub = _constrain(Ub, 0.0f, voltage_power_supply);
  Uc = _constrain(Uc, 0.0f, voltage_power_supply);
  // 计算占空比
  // 限制占空比从0到1
  float dc_a = _constrain(Ua / voltage_power_supply, 0.0f , 1.0f );
  float dc_b = _constrain(Ub / voltage_power_supply, 0.0f , 1.0f );
  float dc_c = _constrain(Uc / voltage_power_supply, 0.0f , 1.0f );

  ledcWriteChannel(DENG_FOC_M1_PWM_CHANNEL_A, dc_a*DENG_FOC_PWM_MAX_DUTY);
  ledcWriteChannel(DENG_FOC_M1_PWM_CHANNEL_B, dc_b*DENG_FOC_PWM_MAX_DUTY);
  ledcWriteChannel(DENG_FOC_M1_PWM_CHANNEL_C, dc_c*DENG_FOC_PWM_MAX_DUTY);
}

/**
 * @brief M0 电压指令经 Park/Clark 逆变换后输出三相 PWM。
 * @param Uq q 轴电压指令，单位 V，限制在 [-Vbus/2, Vbus/2]。
 * @param angle_el 电角度，单位 rad。
 */
void M0_setTorque(float Uq,float angle_el) {
  Uq=_constrain(Uq,-(voltage_power_supply)/2,(voltage_power_supply)/2);
  // Serial.printf("M0%f\n",Uq);
  angle_el = _normalizeAngle(angle_el);
  // 帕克逆变换
  float Ualpha =  -Uq*sin(angle_el);
  float Ubeta =   Uq*cos(angle_el);

  // 克拉克逆变换
  float Ua = Ualpha + voltage_power_supply/2;
  float Ub = (sqrt(3)*Ubeta-Ualpha)/2 + voltage_power_supply/2;
  float Uc = (-Ualpha-sqrt(3)*Ubeta)/2 + voltage_power_supply/2;
  M0_setPwm(Ua,Ub,Uc);
}

/** @brief M1 电压指令经 Park/Clark 逆变换后输出三相 PWM。 */
void M1_setTorque(float Uq,float angle_el) {
  Uq=_constrain(Uq,-(voltage_power_supply)/2,(voltage_power_supply)/2);
  // Serial.printf("M1%f\n",Uq);
  angle_el = _normalizeAngle(angle_el);
  // 帕克逆变换
  float Ualpha =  -Uq*sin(angle_el);
  float Ubeta =   Uq*cos(angle_el);

  // 克拉克逆变换
  float Ua = Ualpha + voltage_power_supply/2;
  float Ub = (sqrt(3)*Ubeta-Ualpha)/2 + voltage_power_supply/2;
  float Uc = (-Ualpha-sqrt(3)*Ubeta)/2 + voltage_power_supply/2;
  M1_setPwm(Ua,Ub,Uc);
}

/** @brief 拉高使能引脚，打开驱动器。 */
void DFOC_enable(){
  digitalWrite(enable,HIGH);
}

/** @brief 拉低使能引脚，关闭驱动器。 */
void DFOC_disable(){
  digitalWrite(enable,LOW);
}

/**
 * @brief 初始化 FOC 硬件。
 * @param power_supply 实际母线电压，单位 V；必须与驱动器供电一致。
 * @note 顺序为母线参数、六路 PWM、使能 GPIO、两路 I2C/AS5600、PID、ADC 零偏。
 */
void DFOC_Vbus(float power_supply)
{
  voltage_power_supply=power_supply;
  pinMode(M0_pwmA, OUTPUT);
  pinMode(M0_pwmB, OUTPUT);
  pinMode(M0_pwmC, OUTPUT);
  pinMode(M1_pwmA, OUTPUT);
  pinMode(M1_pwmB, OUTPUT);
  pinMode(M1_pwmC, OUTPUT);
  ledcAttachChannel(M0_pwmA, DENG_FOC_PWM_FREQUENCY, DENG_FOC_PWM_RESOLUTION_BITS, DENG_FOC_M0_PWM_CHANNEL_A);
  ledcAttachChannel(M0_pwmB, DENG_FOC_PWM_FREQUENCY, DENG_FOC_PWM_RESOLUTION_BITS, DENG_FOC_M0_PWM_CHANNEL_B);
  ledcAttachChannel(M0_pwmC, DENG_FOC_PWM_FREQUENCY, DENG_FOC_PWM_RESOLUTION_BITS, DENG_FOC_M0_PWM_CHANNEL_C);
  ledcAttachChannel(M1_pwmA, DENG_FOC_PWM_FREQUENCY, DENG_FOC_PWM_RESOLUTION_BITS, DENG_FOC_M1_PWM_CHANNEL_A);
  ledcAttachChannel(M1_pwmB, DENG_FOC_PWM_FREQUENCY, DENG_FOC_PWM_RESOLUTION_BITS, DENG_FOC_M1_PWM_CHANNEL_B);
  ledcAttachChannel(M1_pwmC, DENG_FOC_PWM_FREQUENCY, DENG_FOC_PWM_RESOLUTION_BITS, DENG_FOC_M1_PWM_CHANNEL_C);
  Serial.println("完成PWM初始化设置");
  pinMode(enable,OUTPUT); // 设置使能引脚

  //AS5600
  S0_I2C.begin(DENG_FOC_M0_I2C_SDA,DENG_FOC_M0_I2C_SCL, DENG_FOC_I2C_FREQUENCY);
  S1_I2C.begin(DENG_FOC_M1_I2C_SDA,DENG_FOC_M1_I2C_SCL,DENG_FOC_I2C_FREQUENCY);

  S0.Sensor_init(&S0_I2C);   //初始化编码器0
  S1.Sensor_init(&S1_I2C);

  Serial.println("编码器加载完毕");

  //PID 加载
  vel_loop_M0 = PIDController(2, 0, 0, 100000, voltage_power_supply/2);
  //初始化电流传感器
  CS_M0.init();
  CS_M1.init();
 }


/** @brief 由 M0 机械角、极对数和旋向计算归一化电角度。 */
float S0_electricalAngle(){
  return  _normalizeAngle((float)(M0_DIR *  M0_PP) * S0.getMechanicalAngle()-S0_zero_electric_angle);
}

/** @brief 由 M1 机械角、极对数和旋向计算归一化电角度。 */
float S1_electricalAngle(){
  return  _normalizeAngle((float)(M1_DIR *  M1_PP) * S1.getMechanicalAngle()-S1_zero_electric_angle);
}


/**
 * @brief 施加固定电角度使 M0 对齐，再记录零电角度。
 * @note 校准期间输出 3 V 电压并持续 1 秒，调用前必须确保电机可安全转动。
 */
void DFOC_M0_alignSensor(int _PP,int _DIR)
{
  M0_PP=_PP;
  M0_DIR=_DIR;
  M0_setTorque(3, _3PI_2);  //起劲
  delay(1000);
  S0.Sensor_update();  //更新角度，方便下面电角度读取
  S0_zero_electric_angle=S0_electricalAngle();
  M0_setTorque(0, _3PI_2);  //松劲（解除校准）
  Serial.print("M0 0电角度：");Serial.println(S0_zero_electric_angle);
}
/** @brief 施加固定电角度使 M1 对齐，再记录零电角度。 */
void DFOC_M1_alignSensor(int _PP,int _DIR)
{
  M1_PP=_PP;
  M1_DIR=_DIR;
  M1_setTorque(3, _3PI_2);  //起劲
  delay(1000);
  S1.Sensor_update();  //更新角度，方便下面电角度读取
  S1_zero_electric_angle=S1_electricalAngle();
  M1_setTorque(0, _3PI_2);  //松劲（解除校准）
  Serial.print("M1 0电角度：");Serial.println(S1_zero_electric_angle);
}

/** @brief 获取已按电机旋向修正的 M0 累计机械角度，单位 rad。 */
float DFOC_M0_Angle()
{
   return M0_DIR*S0.getAngle();
}
/** @brief 获取已按电机旋向修正的 M1 累计机械角度，单位 rad。 */
float DFOC_M1_Angle()
{
  return M1_DIR*S1.getAngle();
}


//=========================电流读取=========================

/**
 * @brief 两相电流经 Clark/Park 变换得到 q 轴电流。
 * @param current_a A 相电流，A。
 * @param current_b B 相电流，A。
 * @param angle_el 电角度，rad。
 * @return q 轴电流，A。
 */
float cal_Iq_Id(float current_a,float current_b,float angle_el)
{
  float I_alpha=current_a;
  float I_beta = _1_SQRT3 * current_a + _2_SQRT3 * current_b;

  float ct = cos(angle_el);
  float st = sin(angle_el);
  //float I_d = I_alpha * ct + I_beta * st;
  float I_q = I_beta * ct - I_alpha * st;
  return I_q;
}
/** @brief 获取 M0 滤波后的 q 轴电流，单位 A。 */
float DFOC_M0_Current()
{
  float I_q_M0_ori=cal_Iq_Id(CS_M0.current_a,CS_M0.current_b,S0_electricalAngle());
  float I_q_M0_flit=M0_Curr_Flt(I_q_M0_ori);
  return I_q_M0_flit;
}

/** @brief 获取 M1 滤波后的 q 轴电流，单位 A。 */
float DFOC_M1_Current()
{
  float I_q_M1_ori=cal_Iq_Id(CS_M1.current_a,CS_M1.current_b,S1_electricalAngle());
  float I_q_M1_flit=M1_Curr_Flt(I_q_M1_ori);
  return I_q_M1_flit;
}

/** @brief 获取 M0 角速度并乘旋向系数、执行低通滤波，单位 rad/s。 */
float DFOC_M0_Velocity()
{
  //获取速度数据并滤波
  float vel_M0_ori=S0.getVelocity();
  float vel_M0_flit=M0_Vel_Flt(M0_DIR*vel_M0_ori);
  return vel_M0_flit;   //考虑方向
}

/** @brief 获取 M1 角速度并乘旋向系数、执行低通滤波，单位 rad/s。 */
float DFOC_M1_Velocity()
{
  //获取速度数据并滤波
  float vel_M1_ori=S1.getVelocity();
  float vel_M1_flit=M1_Vel_Flt(M1_DIR*vel_M1_ori);
  return vel_M1_flit;   //考虑方向
}

// ==================== 串口命令 ====================
float M0_target; //!< 串口解析出的共同目标角度，rad
float M1_target; //!< 源工程保留的 M1 目标变量，当前控制接口未使用
int commaPosition; //!< 换行符在命令字符串中的位置

/**
 * @brief 消费 UART0 接收缓冲区。
 * @return 本周期收到的完整命令；没有完整命令时返回空字符串。
 * @note 协议为单个浮点数加换行，例如 "1.57\n"，解析结果供两台电机共用。
 */
String serialReceiveUserCommand() {

  // 静态字符串跨控制周期保存尚未以换行结尾的输入。
  static String received_chars;

  String command = "";

  while (Serial.available()) {
    // 读取一个新字节并追加到命令缓冲区。
    char inChar = (char)Serial.read();
    received_chars += inChar;

    // 收到换行符表示一条完整命令结束。
    if (inChar == '\n') {

      // 保存完整命令，供调用方获知本周期是否收到输入。
      command = received_chars;

      // 定位换行符，截取换行前的数值并转换为 double。
      commaPosition = command.indexOf('\n');
      if(commaPosition != -1)
      {
          M0_target = command.substring(0,commaPosition).toDouble();            //电机角度
          Serial.println(M0_target);
      }
      // 清空接收缓冲，准备下一条以换行结尾的命令。
      received_chars = "";
    }
  }
  return command;
}


/** @brief 返回两台电机共用的串口目标角度，单位 rad。 */
float serial_motor_target()
{
  return M0_target;
}




// ==================== 闭环控制接口 ====================
/** @brief M0 电流环：Target 与实测 Iq 之差送入电流 PID，再输出 q 轴电压。 */
void DFOC_M0_setTorque(float Target)
{
  M0_setTorque(current_loop_M0(Target-DFOC_M0_Current()),S0_electricalAngle());
  // M0_setTorque(Target,S0_electricalAngle());// dual test
}
/** @brief M1 电流环：Target 与实测 Iq 之差送入电流 PID，再输出 q 轴电压。 */
void DFOC_M1_setTorque(float Target)
{
  M1_setTorque(current_loop_M1(Target-DFOC_M1_Current()),S1_electricalAngle());
  // M1_setTorque(Target,S1_electricalAngle());// dual test
}

/**
 * @brief M0 位置—速度—电流三级闭环。
 * @note 角度误差 rad 转度后进入角度 PID，其输出与实测速度共同形成速度 PID 输入。
 */
void DFOC_M0_set_Velocity_Angle(float Target)
{
  // 历史实现未将实测速度反馈到速度环；当前实现使用“角度环输出－实测速度”。
  DFOC_M0_setTorque(DFOC_M0_VEL_PID(DFOC_M0_ANGLE_PID((Target-DFOC_M0_Angle())*180/PI)-DFOC_M0_Velocity()));
}
/** @brief M1 位置—速度—电流三级闭环，Target 单位为 rad。 */
void DFOC_M1_set_Velocity_Angle(float Target)
{
  // 历史实现未将实测速度反馈到速度环；当前实现使用 M1 的“角度环输出－实测速度”。
  DFOC_M1_setTorque(DFOC_M1_VEL_PID(DFOC_M1_ANGLE_PID((Target-DFOC_M1_Angle())*180/PI)-DFOC_M1_Velocity()));
}


/** @brief M0 速度—电流闭环，速度误差由 rad/s 转换为度/秒后送入 PID。 */
void DFOC_M0_setVelocity(float Target)
{
  // 将速度误差从 rad/s 转换为度/秒，经速度 PID 得到 q 轴电流目标。
  DFOC_M0_setTorque(DFOC_M0_VEL_PID((Target-DFOC_M0_Velocity())*180/PI));
}
/** @brief M1 速度—电流闭环，Target 单位为 rad/s。 */
void DFOC_M1_setVelocity(float Target)
{
  // 将 M1 速度误差从 rad/s 转换为度/秒，经速度 PID 得到 q 轴电流目标。
  DFOC_M1_setTorque(DFOC_M1_VEL_PID((Target-DFOC_M1_Velocity())*180/PI));
}

/** @brief M0 力位闭环：角度 PID 输出直接作为电流环目标，Target 单位为 rad。 */
void DFOC_M0_set_Force_Angle(float Target)
{
  // 将 M0 位置误差转换为度，角度 PID 输出直接作为 q 轴电流目标。
  DFOC_M0_setTorque(DFOC_M0_ANGLE_PID((Target-DFOC_M0_Angle())*180/PI));
}
/** @brief M1 力位闭环：角度 PID 输出直接作为电流环目标，Target 单位为 rad。 */
void DFOC_M1_set_Force_Angle(float Target)
{
  // 将 M1 位置误差转换为度，角度 PID 输出直接作为 q 轴电流目标。
  DFOC_M1_setTorque(DFOC_M1_ANGLE_PID((Target-DFOC_M1_Angle())*180/PI));
}




/**
 * @brief 每个控制周期首先调用：更新两台编码器和四路电流采样。
 * @note 本函数只更新反馈值，实际 PWM 输出由后续闭环接口完成。
 */
void runFOC()
{
  // 先更新编码器角度/圈数，再读取电流采样。
  S0.Sensor_update();
  S1.Sensor_update();
  CS_M0.getPhaseCurrents();
  CS_M1.getPhaseCurrents();
}
