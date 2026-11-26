# ESP32 双电机闭环 FOC（DengFOC Lesson 10 移植）

本项目将 Arduino 版 `DengFOC_Lib_Lesson10_Dual_Motor` 迁移到 PlatformIO，使用 **WEMOS LOLIN32 Lite（ESP32）** 同时控制两台有感 FOC 电机。

当前默认运行 **双电机角度差耦合控制**：两台电机各有一个 AS5600 编码器和两路电流采样，每个控制周期根据两台电机累计机械角之差生成方向相反的 q 轴电流目标，再分别经过电流闭环和 FOC 输出六路 30 kHz PWM。位置—速度—电流三级闭环代码作为备用示例保留在 `main.cpp` 注释中。底层 FOC、校准流程和串口解析沿用源工程。

> **安全提示**：上电后程序会先使能驱动器，再在固定电角度下分别施加 3 V q 轴电压执行约 1 秒的编码器对齐，电机可能突然转动。首次烧录和校准前，请移除电源、固定机械结构并确保电机轴可自由转动。该工程仅完成编译验证，尚未进行实机安全或控制性能验证。

## 1. 环境要求

- 开发板：`lolin32_lite`，ESP32，Arduino 框架
- PlatformIO Core 6.x 或 VS Code PlatformIO IDE
- ESP32 USB 串口驱动
- 两台电机及匹配的三相驱动器
- 两个 AS5600 编码器，I2C 地址均为 `0x36`
- 每路驱动器提供 A/B 两相电流采样输出
- 电源、采样电阻和放大器参数与本工程默认配置匹配

首次构建需要联网下载 `espressif32` 平台及 Arduino-ESP32 工具链。工程固定平台版本为 `espressif32 @ 8.0.0`，验证环境使用 Arduino-ESP32 `3.3.12`。

## 2. 工程结构

```text
Dual_Motor/
├── platformio.ini                 # 板型、平台、框架、串口与上传配置
├── src/
│   └── main.cpp                   # setup/loop、校准、角度差耦合、备用闭环和串口交互
├── lib/
│   └── DengFOC/
│       ├── library.json           # 本地 PlatformIO 库描述
│       └── src/
│           ├── board_config.h     # 引脚、PWM、I2C、ADC 和电流采样参数
│           ├── DengFOC.cpp/.h     # 双电机 FOC 与公共控制 API
│           ├── AS5600.cpp/.h      # 编码器寄存器、圈数和速度处理
│           ├── InlineCurrent.cpp/.h # ADC 零偏校准和两相电流读取
│           ├── pid.cpp/.h         # PID 计算、限幅和变化率限制
│           └── lowpass_filter.cpp/.h # 一阶低通滤波
├── include/README                 # PlatformIO 默认占位说明
├── test/README                     # PlatformIO 默认测试目录说明
└── .pio/                          # 本地构建产物，不属于源代码
```

源工程中的 `.ino` 已改为 PlatformIO 的 `src/main.cpp`。其余核心实现组织为本地 `DengFOC` 库，不依赖外部第三方库；`Wire` 使用 ESP32 Arduino 核心内置实现。

## 3. 硬件连接

所有 GPIO 编号均为 ESP32 逻辑引脚号。ESP32 **不耐受 5 V GPIO 电压**，电流采样和编码器信号必须位于 3.3 V 允许范围内。

| 功能 | 电机 0（M0） | 电机 1（M1） |
| --- | --- | --- |
| PWM A | GPIO 32，LEDC 通道 0 | GPIO 26，LEDC 通道 3 |
| PWM B | GPIO 33，LEDC 通道 1 | GPIO 27，LEDC 通道 4 |
| PWM C | GPIO 25，LEDC 通道 2 | GPIO 14，LEDC 通道 5 |
| 电流 A | GPIO 39 | GPIO 35 |
| 电流 B | GPIO 36 | GPIO 34 |
| 编码器 SDA | GPIO 19，I2C0 | GPIO 23，I2C1 |
| 编码器 SCL | GPIO 18，I2C0 | GPIO 5，I2C1 |

公共参数：

| 项目 | 默认值 |
| --- | --- |
| 驱动器使能 | GPIO 12，高电平有效 |
| PWM | 30 kHz，8 位分辨率，占空比 0–255 |
| I2C | 400 kHz，AS5600 地址 `0x36` |
| ADC | 12 位，11 dB 衰减，参考电压按 3.3 V 换算 |
| 采样电阻 | 0.01 Ω |
| 电流放大器增益 | 50 倍 |
| 母线电压 | 12.6 V，需按实际供电修改 |
| 电机极对数 | 7，需按实际电机修改 |
| 电机方向系数 | M0/M1 均为 1，需按实际接线验证 |
| 串口 | UART0，115200 baud，8N1 |

电流换算关系为：

```text
I = (Vadc - Voffset) / (0.01 × 50)
Vadc = ADC_count × 3.3 / 4095
```

接线和上电检查：

1. 两个 AS5600 使用独立 I2C 总线；每路 SDA/SCL 按编码器模块要求上拉，常见为 4.7 kΩ 到 3.3 V。
2. GPIO 34–39 只能作为输入，当前用作 ADC 符合要求。
3. GPIO 12 是 ESP32 启动 Strapping 引脚。程序只在上电后将其拉高，外部电路不要在启动阶段强行拉高，否则可能导致无法启动。
4. PWM 引脚 14、25、26、27 属于 ADC2 外设相关 GPIO；本工程未使用 Wi-Fi，但若以后加入 Wi-Fi/蓝牙，需要重新核查 ADC 和外设冲突。
5. 确认驱动器使能电平、相序、母线电压和电流采样方向。若硬件不是源工程接口，必须修改 `board_config.h` 并重新校准。

## 4. 编译、烧录与监视

### VS Code PlatformIO IDE

1. 用 VS Code 打开工程根目录 `d:\ESP32\FOC\Dual_Motor`。
2. 等待 PlatformIO 导入工程并安装依赖。
3. 点击 PlatformIO 工具栏的 **Build** 编译。
4. 连接开发板，选择 `lolin32_lite` 环境，点击 **Upload** 烧录。
5. 点击 **Serial Monitor**，确认速率为 **115200 baud**。

### 命令行

如果 `pio` 已加入 PATH：

```powershell
pio run -e lolin32_lite
pio run -e lolin32_lite -t upload
pio device monitor -e lolin32_lite
```

本机 PlatformIO Core 位于用户目录时，可使用 PowerShell 显式调用：

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e lolin32_lite
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e lolin32_lite -t upload
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" device monitor -e lolin32_lite
```

如果上传失败，可按住开发板 BOOT 键再执行上传；若串口不稳定，可将 `upload_speed` 降至 `460800` 或 `115200`。

## 5. 首次上电与运行

程序初始化顺序为：

1. 启动 UART0，波特率 115200。
2. `DFOC_Vbus(12.6)` 初始化 PWM、两路 I2C、AS5600、PID 和 ADC 零偏。
3. `DFOC_enable()` 使能驱动器。
4. M0 执行 `DFOC_M0_alignSensor(7, 1)`。
5. M1 执行 `DFOC_M1_alignSensor(7, 1)`。
6. 主循环反复更新编码器与电流，执行两台电机的角度差耦合电流闭环。
7. 每 101 个主循环输出一次 M0 状态，并读取串口命令。

校准时串口会打印：

```text
完成PWM初始化设置
编码器加载完毕
M0 0电角度：...
M1 0电角度：...
```

上电后请先确认：

- 两个编码器读数稳定，没有 I2C 地址冲突或断线。
- 电流零偏在接近零电流状态下完成。
- 电机按预期方向对齐，没有撞到机械限位。
- 两台电机角度差接近 `0` 时，耦合电流目标也接近 `0`，不会出现持续大电流或异常高速。

## 6. 串口协议

串口解析协议沿用源工程，可发送单个浮点数并以换行结束，单位为 **rad**：

```text
0
1.570796
-0.5
```

串口工具应选择发送换行（LF 或 CRLF 均可）。收到完整命令后，程序会更新 `M0_target`。**当前启用的角度差耦合控制不使用该目标值控制电机**，它仅保留在串口状态输出中；启用注释中的位置—速度—电流闭环后，该值才会作为两台电机的共同位置目标。

默认状态输出为 CSV：

```text
M0电流(A),M0累计角度(rad),M0速度(rad/s),串口目标(rad)
```

例如：

```text
0.012345,6.283185,0.000000,0.000000
```

`main.cpp` 中还保留源工程的电角度、双电机电流等调试输出示例，可按需取消注释。

## 7. 控制参数与修改入口

当前默认控制参数位于 `src/main.cpp`。

### 双电机角度差耦合控制（当前启用）

该模式只使用电流环，不经过速度环和角度环。程序读取两台电机的累计机械角 \(\theta_0\)、\(\theta_1\)，生成方向相反的 q 轴电流目标：

\[
I_{q,M0}^{*}=k(\theta_1-\theta_0),\qquad
I_{q,M1}^{*}=k(\theta_0-\theta_1)
\]

其中：

- \(\theta_0\)、\(\theta_1\)：M0、M1 累计机械角，单位 rad，已按各自方向系数修正。
- \(I_{q,M0}^{*}\)、\(I_{q,M1}^{*}\)：两台电机的 q 轴电流目标，单位 A。
- \(k\)：耦合系数，当前为 `0.2`，单位 `A/rad`。

两个电流目标大小相等、方向相反，使两台电机相互拉近并趋向角度同步。该模式没有绝对位置目标，因此串口目标值不参与当前控制。

| 参数 | 当前值 | 说明 |
| --- | ---: | --- |
| M0/M1 电流环 P | 0.5 | 电流误差比例增益 |
| M0/M1 电流环 I | 50 | 电流误差积分增益 |
| M0/M1 电流环 D | 0 | 电流误差微分增益 |
| 输出变化率限制 | 100000 | 传入 `SET_CURRENT_PID` 的 ramp 参数 |
| 电流环输出限幅 | 12.6 | 沿用控制器初始化值 |
| 角度差耦合系数 | 0.2 | 单位 `A/rad`，直接修改两行 `setTorque()` 中的系数 |

`DFOC_M0_setTorque()` 和 `DFOC_M1_setTorque()` 内部会继续执行电流 PID，将上述电流目标转换为 q 轴电压指令。增大耦合系数会增强同步作用，但过大可能导致振荡或电流过大，应在机械和电气安全范围内调整。

### 备用位置—速度—电流三级闭环（当前注释）

`main.cpp` 中保留了以下三级闭环参数和调用示例，当前未启用：

| 闭环 | P | I | D | 输出变化率限制 | 输出限幅 |
| --- | ---: | ---: | ---: | ---: | ---: |
| M0/M1 角度环 | 1 | 0 | 0 | 100000 | 30 |
| M0/M1 速度环 | 0.02 | 1 | 0 | 100000 | 0.5 |
| M0/M1 电流环 | 5 | 200 | 0 | 100000 | 12.6 |

启用备用模式时，应取消对应 PID 设置和闭环调用示例的注释，并避免同时运行角度差耦合控制。

常用修改入口：

- `src/main.cpp`：母线电压、极对数、方向、控制模式、耦合系数、PID 参数和串口输出。
- `lib/DengFOC/src/board_config.h`：引脚、PWM 频率/分辨率、I2C、ADC 和采样参数。
- `lib/DengFOC/src/DengFOC.cpp`：电流/速度/角度闭环接口、Park/Clark 变换和传感器处理。
- `lib/DengFOC/src/AS5600.cpp`：编码器读数、圈数和速度估计。
- `lib/DengFOC/src/InlineCurrent.cpp`：ADC 校准和电流换算。

源工程将角度、速度、电流 API 的对外单位分别定义为 rad、rad/s、A；部分 PID 误差在内部乘以 `180/PI` 转换为度。当前角度差耦合直接使用 rad 和 A，不经过该角度误差转换。

## 8. 移植过程与适配结果

### 源工程梳理

源目录：

```text
E:\灯FOC\DengFoc相关资料\v4\2、ESP有感FOC历程资料\Dengfoc库例程\
【手把手教些FOC算法】系列课程代码 V4版本\
第十课a+b 双电机闭环FOC代码\DengFOC_Lib_Lesson10_Dual_Motor
```

源工程是单目录 Arduino 工程，共 11 个源码/头文件：

- `DengFOC_Lib_Lesson10_Dual_Motor.ino`：应用入口
- `DengFOC.cpp/.h`：双电机控制核心
- `AS5600.cpp/.h`：编码器读取
- `InlineCurrent.cpp/.h`：电流采样
- `pid.cpp/.h`：PID
- `lowpass_filter.cpp/.h`：低通滤波

未发现独立第三方库目录。硬件配置原先散落在 `DengFOC.cpp` 和 `InlineCurrent.cpp` 中。

### 文件迁移

| 源文件 | 当前位置 |
| --- | --- |
| `DengFOC_Lib_Lesson10_Dual_Motor.ino` | `src/main.cpp` |
| `DengFOC.cpp/.h` | `lib/DengFOC/src/DengFOC.cpp/.h` |
| `AS5600.cpp/.h` | `lib/DengFOC/src/AS5600.cpp/.h` |
| `InlineCurrent.cpp/.h` | `lib/DengFOC/src/InlineCurrent.cpp/.h` |
| `pid.cpp/.h` | `lib/DengFOC/src/pid.cpp/.h` |
| `lowpass_filter.cpp/.h` | `lib/DengFOC/src/lowpass_filter.cpp/.h` |

新增 `library.json` 和 `board_config.h`。没有复制源工程的构建缓存、临时文件或 IDE 配置。

### 兼容性处理

1. **LEDC API**：源工程使用旧版 `ledcSetup`、`ledcAttachPin`、`ledcWrite`。Arduino-ESP32 3.3.12 使用 `ledcAttachChannel` 绑定引脚/通道，使用 `ledcWriteChannel` 更新占空比。频率、8 位精度和 0–5 通道映射保持不变。
2. **PID 初始化**：源工程的 designated initializers 不能用于带用户构造函数的 `PIDController`，已改为参数等价的构造函数调用。
3. **ADC API**：`analogSetAttenuation` 在新版核心中采用全局单参数形式，已适配为 `analogSetAttenuation(ADC_11db)`，并显式设置 12 位分辨率。
4. **头文件**：补充 `Arduino.h`、include guard 和 API 注释，确保 PlatformIO 下可独立包含。
5. **第三相电流**：源实现只使用 A/B 两相，但 `pinC` 未显式初始化。现将其设为 `NOT_SET`，不再误配置 GPIO0，FOC 仍使用原两相变换。
6. **硬件参数**：集中到 `board_config.h`。原引脚与 `lolin32_lite` 兼容，因此没有改动引脚数值。
7. **控制逻辑**：库内 Park/Clark 变换、编码器对齐、两相电流计算、PID 级联、低通参数和串口解析保持源工程实现；应用层当前启用双电机角度差耦合控制，位置—速度—电流三级闭环作为注释示例保留。
8. **注释与版权**：为源码和头文件补充文件、类、函数、参数及单位说明；保留原版权和 GPL 声明，按要求移除两行宣传性注释。

### 编译验证

执行命令：

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e lolin32_lite
```

验证结果：**SUCCESS**。

| 项目 | 结果 |
| --- | --- |
| PlatformIO Core | 6.2.0 |
| Espressif 平台 | 8.0.0 |
| Arduino-ESP32 | 3.3.12 |
| Flash 占用 | 324,843 / 1,310,720 字节（24.8%） |
| RAM 占用 | 24,568 / 327,680 字节（7.5%） |
| 固件 | `.pio/build/lolin32_lite/firmware.bin` |
| ELF | `.pio/build/lolin32_lite/firmware.elf` |

编译和链接通过，未报告源码警告。该结果不代表已完成电机运行、电流方向、机械安全或闭环性能验证。

## 9. 常见问题

- **无法识别 `pio`**：确认 PlatformIO Core 已安装，或使用用户目录下 `penv\Scripts\pio.exe` 的完整路径。
- **编码器无读数**：检查两路 SDA/SCL、上拉电阻、供电和地址 `0x36`；确保两个编码器分别接在不同 I2C 总线。
- **电机不转或抖动**：先检查使能电平、相序、母线电压、电流零偏、极对数和方向系数。不要通过盲目增大 PID 参数处理硬件接线错误。
- **电机方向相反**：先断电核查相线和编码器安装方向。确认安全后，再修改对应 `alignSensor()` 的方向参数并重新上电校准。
- **上电无法启动**：重点检查 GPIO12 的外部电路，避免启动 Strapping 引脚被拉高。
- **编译下载失败**：首次构建需要访问 PlatformIO 包源；离线环境需提前缓存平台、框架和工具链。

## 10. 许可说明

源工程声明遵循 GNU GPL，并要求保留版权和许可信息。本工程保留相关声明；分发修改版或衍生作品时，应继续遵守 GPL 的源代码开放等要求。源目录未附带独立许可证文件，正式分发前建议补充与实际授权版本一致的 GPL 许可证文本。
