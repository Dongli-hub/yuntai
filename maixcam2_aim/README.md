# MaixCAM2 瞄准相机移植

本目录用于 MaixCAM2 版本。现有 `k230_aim/` 保持原样，可随时回退。

## 目标硬件

当前迁移目标为 AX630C 平台的 MaixCAM2：

- 双核 1.2 GHz A53，运行 Linux；
- 1 GB 或 4 GB LPDDR4；
- 最高 8 MP、4K@30fps 摄像头；
- 640x480 触摸屏；
- 20 个 PMOD IO，3.3V 电平；
- Wi-Fi6/BLE、eMMC、板载 IMU。

bring-up 和正式视觉初始阶段只使用 `640x480` 单路 CSI。8 MP、4K 和双 CSI
会显著增加取图与内存延迟，不作为云台跟随的默认输入。

## 当前阶段

`Stage 1：摄像头、显示和 UART1 自检`

当前 bring-up 版本：`v0.1.1-maixcam2-bringup`。

- MaixPy `camera.Camera` 以 `640x480` 取图。
- MaixPy `display.Display` 显示画面和运行统计。
- 使用 UART1、`115200 8N1`。
- 发送与正式 K230 程序相同的 18 字段 ASCII 协议，并附加 XOR 校验。
- 默认发送安全的自稳/丢靶帧：

```text
404,404,1,<image_age>,0,...,0*HH
```

- 接收并统计 H723 USART1 返回的字节数。
- 按设备上的 OK/user 键保存一张无叠加的 JPG 原图。
- H723 代码和协议均不修改。

MaixPy 的 `time.ticks_diff(last, now)` 参数顺序与 CanMV 不同。本程序对
Linux 单调 `ticks_ms()` 直接做减法，避免发送周期和 FPS 计算因负时间差而
永远不触发。

## 接线

```text
MaixCAM2 UART1 TX  -> H723 USART1 RX
MaixCAM2 UART1 RX  <- H723 USART1 TX
MaixCAM2 GND       -> H723 GND
```

串口参数：

```text
115200 8N1
```

经典 MaixCAM / MaixCAM-Pro 的 UART1 默认引脚为：

```text
A19 = UART1_TX
A18 = UART1_RX
```

MaixCAM2 的 UART1 引脚经 MaixCDK pinmap 源码确认如下：

```text
A30 = UART1_TX
A31 = UART1_RX
```

程序启动时会先检查 A30/A31 是否确实具备 `UART1_TX/UART1_RX` 功能，再检查
经典 MaixCAM 的 A19/A18；未知板型会继续搜索 pinmap。如果仍找不到，启动会
明确报错，不会静默切换到 UART0 或其它串口。

## 运行

1. 使用 MaixVision 连接设备。
2. 打开 `main.py` 并运行。
3. 屏幕应显示画面、实际 FPS、取图耗时、UART 收发统计。
4. 按下 OK/user 键后，原图保存到：

```text
/root/maixcam2_aim/snapshots/
```

## H723 侧预期

默认 `UART_TEST_MODE = "lost"`，H723 应能：

- 收到完整的 ASCII 行；
- XOR 校验通过；
- 在日志中看到视觉链路收到数据；
- 进入或保持自稳安全状态，不会根据虚假目标驱动云台。

如果 MaixVision 中只能看到画面，但 H723 没有反应，按以下顺序检查：

1. TX/RX 是否交叉连接；
2. 是否共地；
3. MaixPy 是否使用 `/dev/ttyS1`；
4. UART1 的 TX/RX 引脚是否与当前设备版本一致；
5. 两端是否均为 `115200 8N1`。

## 测试模式

`UART_TEST_MODE = "lost"`：

- 安全默认模式；
- 发送视觉丢失帧；
- 用于验证协议、H723 接收和双向链路。

`UART_TEST_MODE = "center"`：

- 发送一个有效中心目标；
- 仅用于确认云台可以安全运动后；
- 用于验证 H723 是否能识别有效视觉帧。

## 后续阶段

Stage 1 实机通过后再进行：

1. OpenCV 矩形检测等价移植；
2. LAB 激光亮斑检测；
3. 图像方向和内参重新标定；
4. 位姿测距和激光角度标定；
5. 与 H723 联调；
6. 删除只属于 K230/CanMV 的旧接口。
