# MaixCAM2 瞄准相机移植

本目录是 MaixCAM2 独立实现，原 `k230_aim/` 保持不变，可随时回退。

## 文件

- `main.py`：OpenCV 生产视觉链。
- `bringup.py`：已验证的摄像头、显示和 UART1 自检程序。
- `tools/selftest_vision.py`：主机侧合成靶纸、位姿、激光、协议和运行链回归。
- `app.yaml`：MaixVision 应用描述。

## 目标硬件

- AX630C，双核 1.2 GHz A53，运行 Linux；
- 1 GB 或 4 GB LPDDR4；
- 最高 8 MP/4K@30fps 摄像头；
- 640x480 触摸屏；
- 20 个 PMOD IO，3.3V 电平；
- 板载 eMMC、WiFi6/BLE、IMU。

正式视觉初始阶段只使用 `640x480` 单路 CSI。4K、8 MP 和双 CSI 不作为
云台跟随输入，避免增加取图和内存延迟。

## OpenCV 控制流程

```text
Camera 640x480 BGR
  -> Grayscale + NumPy
  -> 光照统计
  -> GaussianBlur + Canny
  -> findContours + approxPolyDP
  -> 原 K230 四边形几何筛选
  -> 白纸/黑框/内外框评分
  -> SEARCH/CONFIRM/TRACK/RECAPTURE 状态机
  -> 靶面位姿测距
  -> OpenCV LAB 激光亮斑检测
  -> 靶心-激光角度误差
  -> 18 字段 ASCII+XOR -> H723 USART1
```

原 K230 的以下核心逻辑保持不变：

- 4 点轮廓、面积、长宽比、矩形度、角度和距离筛选；
- 内框优先、内框锁定、外框换层投票；
- 搜索、确认、跟踪、ROI 重捕获和全图重捕获；
- 靶心/尺寸平滑、速度外推和短时预测；
- 靶面单应矩阵位姿、距离两点校正和 Gauss-Newton 细化；
- 激光亮斑的像素数、密度、尺寸、长宽比、区域内和跨帧跳变筛选；
- 靶纸尺寸、串口字段和 H723 通信协议。

激光检测保留 K230 的连通域、候选筛选、评分和平滑流程。MaixCAM2 实测
激光是白色高亮核心加外侧红/粉色光晕，因此使用双层颜色组成同一张掩膜：

```text
红色光晕 LAB：L = 155..240, A = 137..158, B = 103..121
白色核心 LAB：L = 95..100, A/B = -15..15
仅纳入红晕附近 5×5 范围内的白色核心
最小像素 = 3
最大像素 = 500
最小密度 = 0.25
最大包围盒边长 = 30 px
最大面积比例 = 2%
长宽比 = 0.20..5.00
远/近跟踪 ROI 半径 = 56/40 px
跨帧关联门限 = 120 px
密度/像素/连续性评分权重 = 0.55/0.25/0.20
平滑静态/运动系数 = 0.35/0.80
中心死区 = 1 px
单帧最大平滑步进 = 18 px
```

当前不使用连通域闭运算、Top-Hat、附加关联门限或丢失锚点保持。

CanMV 专有部分替换如下：

| K230 / CanMV | MaixCAM2 |
| --- | --- |
| `Sensor` | `maix.camera.Camera` |
| `Display` | `maix.display.Display` |
| `cv_lite` 矩形接口 | `cv2.Canny/findContours/approxPolyDP` |
| `ulab.numpy` | `numpy` |
| `image.get_pixel` | NumPy 灰度数组 |
| `img.find_blobs` | OpenCV LAB `inRange + connectedComponentsWithStats` |

## 接线与串口

当前生产链路为单向视觉传输。H723 只接收 MaixCAM2 的视觉帧，不再向
视觉串口回发数据；H723 蓝牙调试使用独立的 UART10 通道。

```text
MaixCAM2 UART1 TX A30 -> H723 USART1 RX PA10
MaixCAM2 GND          -> H723 GND
```

`MaixCAM2 A31 <- H723 PA9` 在当前生产模式下不再需要连接。保留该方向
仅用于 `bringup.py` 双向硬件自检或回退 `GL_VISION_TX_ENABLED=1`。

```text
/dev/ttyS1
115200 8N1
```

程序会先验证 A30/A31 是否具备 `UART1_TX/UART1_RX` 功能，再兼容经典
MaixCAM 的 A19/A18；不会静默切换到 UART0/UART4。

## 当前标定状态

MaixCAM2 的摄像头和安装位置与 K230 不同，因此目前嵌入的
`fx/fy/cx/cy`、畸变、激光原点和方向仍是 K230 标定值。第一版主要用于：

- 验证 OpenCV 矩形和激光检测是否工作；
- 检查左右/上下图像方向；
- 观察内外框与跟踪状态；
- 与 K230 的检测结果做像素级对照。

在重新标定前，距离和角度只能作为调试值，不能作为最终精度结论。

## 运行

1. 用 MaixVision 打开桌面的 `maixcam2_aim/main.py`。
2. 屏幕会显示目标框、靶心、激光点、状态、FPS 和候选数。相机帧和
   显示输出均使用独立复制，不使用跨越帧生命的零拷贝缓冲区。
3. 短按 C2 Func/Boot 键保存无叠加 BGR 原图：

```text
/root/maixcam2_aim/snapshots/
```

4. 长按 C2 Func/Boot 键 2000 ms，退出当前程序并返回 MaixCAM2 主界面。
   长按不会额外触发截图。

启动会打印：

- OpenCV、NumPy 版本；
- 实际 UART1 引脚；
- 每秒一次检测耗时、位姿耗时和图像年龄。

## 首轮检查顺序

1. 红色/黄色框是否稳定套住靶纸。
2. 内框是否优先于外框。
3. 状态能否从 `SEARCH -> CONFIRM -> TRACK`。
4. 靶心十字与矩形中心是否一致。
5. 激光点是否只落在靶纸内部。
6. H723 的 `vision_ascii_lines` 是否随有效帧增长。
7. `vision_checksum_errors` 是否保持 0。

若完全无候选，首先检查图像方向、Canny 阈值和黑框在画面中的实际宽度；
若只锁定外框，检查内框黑边采样与白纸亮度；若有效帧无法进入 `TRACK`，
重点查看距离门限、长宽比和连续性筛选计数。
