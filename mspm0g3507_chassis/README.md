# MSPM0G3507 底盘工程

本工程把当前 F103 底盘的巡线、编码器测速、双轮速度闭环、MPU6050
航向测量和 H723 v5 状态帧移植到 MSPM0G3507。循迹算法沿用当前
`imucar2` 中已经实车验证的参数，包括弯前预测制动、80 度后
`REACQUIRE`、起步和出弯速度斜坡。

## 原理图映射

| 功能 | MSPM0G3507 引脚 | 外设配置 |
| --- | --- | --- |
| 左电机 IN2 / IN1 | `PA12` / `PA13` | `TIMG0 CCP0/CCP1` 双 PWM |
| 右电机 IN2 / IN1 | `PA14` / `PA15` | `TIMG12 CCP0` + `TIMA1 CCP0` 双 PWM |
| 左编码器 A / B | `PB0` / `PB1` | GPIO 双边沿中断，四倍频 |
| 右编码器 A / B | `PB2` / `PB3` | GPIO 双边沿中断，四倍频 |
| H723 串口 TX / RX | `PA10` / `PA11` | `UART0`，115200 8N1，22 字节 v5 |
| 红外串口 TX / RX | `PB12` / `PA25` | `UART3`，115200 8N1 |
| MPU6050 SCL / SDA / INT | `PB6` / `PB7` / `PA17` | GPIO 软件 I2C / 输入 |
| OLED SCLK / MOSI / RES / DC | `PB9` / `PB8` / `PB10` / `PA7` | GPIO 软件 SPI |
| 电机使能开关 | `PA16` | 上拉输入，闭合到 GND 为使能 |

按原理图，AT8236 的 IN2 接 `PA12/PA14`，IN1 接 `PA13/PA15`。四路均
使用硬件 PWM。左电机共用 `TIMG0`；右电机的 `PA15` 使用独立 `TIMA1`。
正转时 IN1 输出 PWM、IN2=0；反转时 IN1=0、IN2 输出 PWM；零目标时
两路均为低并滑行。该底层与 F103 的双 PWM 语义一致。

右侧驱动总成相对车体机械镜像，因此右轮 PWM 和编码器方向成对翻转：
`MOTOR_RIGHT_DRIVE_SIGN=-1`、`MOTOR_RIGHT_ENC_SIGN=+1`。对外仍保持
“正目标=车体前进”，左右轮使用同一套速度 PID。

左侧驱动方向正常，但左编码器原始 A/B 相序与 F103 硬件定时器计数方向
相反，因此使用 `MOTOR_LEFT_ENC_SIGN=-1`。该符号只修正速度反馈，不改变
左轮实际转动方向。

控制节拍与 F103 对齐：SysTick 每 1 ms 触发，内部 5 分频后执行 IMU、
循迹状态机和电机速度环；OLED、H723 遥测和串口维护仍由主循环处理。
这样时间敏感控制不会因显示或通信任务被推迟。

OLED 使用 GPIO 软件 SPI，不启用 `SPI1`，因此不会由 SysConfig 自动
分配额外的 POCI 引脚。六针模块的 `PB10` 连接复位脚 `RES`，初始化后
保持高电平。状态页每 250 ms 刷新，第一行运行秒数用于确认心跳，其余
行显示传感器原始/归一化状态、轮速、左右目标与输出占空比、航向和
循迹状态。

上电状态固定为 `TRACK_STOP`。即使电机使能开关已经打开，底盘也必须
连续收到两个新的有效黑线帧后才起步。UART0 对 H723 采用 TX-only 非阻塞
发送，RX 中断关闭；22 字节底盘帧先进入 128 字节软件缓冲，再由主循环
推入硬件 FIFO，避免 H723 未上电或 RX 悬空时卡死主循环。

## 目录

```text
board.syscfg       SysConfig 引脚和外设配置
generated/         SysConfig 生成的 DriverLib 初始化代码
include/           公共头文件
src/               板级、电机、红外、IMU、OLED、通信和循迹算法
ticlang/           TI Arm Clang 启动文件与链接命令
makefile           自动生成 SysConfig、OUT、HEX 和 BIN 的构建文件
```

## CCS 导入

1. 在 CCS Resource Explorer 安装 MSPM0 SDK 2.11.00.07（本机开发时使用的
   版本），或让 CCS 识别已经放在本机的同版本 SDK。
2. `Project -> Import CCS Projects`，选择
   `mspm0g3507_chassis.projectspec`。
3. 选择 `TIXDS110_Connection.xml`。如果实际使用的是 J-Link 或其他
   XDS 调试器，在项目 Target Configuration 中改为对应连接。
4. 首次下载前确认 SWDIO=`PA19`、SWCLK=`PA20`、GND 和 3V3 正确。

如果没有安装 SDK，也可以在本目录下直接构建：

```powershell
mingw32-make -j4 all
```

构建会自动调用 CCS 自带的 SysConfig，并在以下目录生成：

```text
build/mspm0g3507_chassis.out
build/mspm0g3507_chassis.hex
build/mspm0g3507_chassis.bin
```

默认 SDK 路径是：

```text
C:/Users/lenovo/ti/mspm0_sdk_sparse
```

可在命令行覆盖：

```powershell
mingw32-make MSPM0_SDK_INSTALL_DIR=<SDK路径> all
```

## 上电和首次调试

1. 架空小车，关闭电机使能开关。
2. 打开 CCS 调试器，先检查 `HAL_GetTick()`、编码器计数和 UART 接收。
3. 合上使能开关，确认两个轮子的方向和编码器符号。
4. 若方向相反，调整 `MOTOR_LEFT_IN1` / `MOTOR_RIGHT_IN1` 的正负语义，
   或在 `motor.c` 的桥驱动函数中交换方向。
5. MPU6050 初始化时自动尝试地址 `0x68/0x69`；静止约 1 秒完成零偏校准。
6. 第一次落地测试前先检查红外模块是否输出 `$D,...,#` 帧，以及轮速闭环
   是否在低速时正常。
7. 底盘帧使用与现役 F103 一致的 `115200 8N1`。H723 对应接收口是
   `UART7`，不要按视觉链路的 921600 配置。

## ST-LINK 下载

CCS 的 Debug 按钮只配置了 XDS110，不能直接使用 ST-LINK。这里的 ST-LINK
通过标准 OpenOCD 下载；安装位置已经固定在：

```text
D:\CCSproject\tools\openocd-0.12.0-7
```

接好 `SWDIO=PA19`、`SWCLK=PA20`、`GND` 和 `3V3` 参考后，关闭电机使能，
双击：

```text
tools\flash_stlink.bat
```

脚本会使用 `Debug\mspm0g3507_chassis.hex`，执行下载、校验和复位。
下载成功不能通过 CCS 继续断点调试；需要在线调试时仍应使用 XDS110。

当前开发版本设置 `BOARD_ENABLE_WFI=0`，主循环不会进入 SLEEP0。这样可以
避免部分低价 ST-LINK 在 MCU 进入 WFI 后无法重新连接 SWD。若以后需要
降低待机功耗，可在调试完成后将该宏改为 `1`。

如果 MCU 已经运行了会进入 WFI 的版本，需要把 ST-LINK 的 `RST` 接到板子的
`NRST`，然后双击：

```text
tools\recover_stlink.bat
```

如果硬件 NRST 恢复仍无法连接，使用板上的 BSL 恢复：

1. 断开板子电源。
2. 按住板上 `BSL` 键，同时短按一次 `NRST/复位` 键。
3. 保持 ST-LINK 的 `SWDIO=PA19`、`SWCLK=PA20`、`GND` 和 `3V3` 接线。
4. 在 OpenOCD 完成连接前保持 `BSL` 按住；芯片会停留在 ROM BSL，
   不运行旧应用程序。
5. 运行 `tools\flash_stlink.bat`。
6. 下载并校验成功后松开 `BSL`。
7. 再次按 `NRST/复位` 或重新上电运行新固件。

实测该流程可以恢复首次下载后 ST-LINK 无法重新连接 SWD 的 MSPM0G3507。

恢复 BSL 跳线并重新上电后，可运行只读连接检查：

```text
tools\check_stlink.bat
```

该脚本不会写 Flash，只会连接内核并读取 PC。

## OLED 独立诊断

如果完整底盘程序运行时 OLED 不亮，可先烧录只初始化 OLED 的测试固件：

```text
tools\diagnostics\flash_oled_test_stlink.bat
```

测试固件不会运行循迹、IMU、红外或电机控制，只执行 SysConfig 的基础
GPIO/外设初始化，然后在 OLED 第一页显示 `OLED TEST OK`，第二页整行点亮。
若仍完全无显示，应优先检查 H2 的 GND/3V3、OLED 模块引脚顺序、模块是否
确为 SSD1306，以及 SPI 信号是否实际到达 PB9/PB8/PB10/PA7。

## 当前控制参数

车体尺寸、速度、轮径、巡线增益、弯前预测制动和状态机直接沿用当前
F103 版本。参数集中在 `include/motor.h` 和 `src/track.c`，后续可根据
MSPM0 和 AT8236 的实际响应单独校正，不需要改动通信协议。

电机层已移植前馈 + 编码器速度环、目标/输出斜率、短接制动、电机使能
去抖和持续 2 秒的反馈失效/堵转保护。OLED 使用目前按 SSD1306
128x64 配置；若实物控制器不同，需要替换初始化命令和显示页布局。
