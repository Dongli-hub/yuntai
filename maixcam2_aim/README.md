# MaixCAM2 瞄准相机移植

本目录是 MaixCAM2 独立实现，原 `k230_aim/` 保持不变，可随时回退。

## 文件

- `main.py`：OpenCV 生产视觉链，并内置无棋盘格三点标定模式。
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

激光检测与 K230 一样只有一组识别参数和一条处理路径，不按距离切换阈值、
面积门限、评分或候选逻辑。MaixCAM2 的激光可能表现为白核，也可能表现为
粉红小点，因此先把两类像素合成一张掩膜，再统一做一次聚类：

```text
白色核心 LAB：L = 95..100, A/B = -15..15
粉红色激光 LAB：L = 135..235, A = 140..165, B = 112..128
统一候选掩膜 = 白核 OR 粉红色激光
统一聚类半径 = 5 px
聚类最小/最大像素 = 5 / 1500
统一最小密度 = 0.03
统一最大边长 = 60 px
统一最大面积比例 = 10%
统一长宽比 = 0.20..5.00
聚类含白核 -> 白核亮度加权质心
聚类无白核 -> 粉红像素亮度加权质心
跟踪 ROI 半径 = 56 px（全距离一致）
跨帧关联门限 = 60 px（全距离一致）
激光搜索锚点保留 = 连续 11 次真实漏检内使用固定像面锚点作为激光坐标，第 12 次清除并发送 404
靶框安全区 = 向中心收缩 10%，排除靶框边缘和角落反光
小 ROI 漏检时同帧回退 = 在固定像面锚点周围搜索，允许短暂跟踪靶框外光斑
面积/亮度/密度/连续性评分权重 = 0.35/0.20/0.20/0.25
跳变守卫 = 单帧变化 >5 px 不立即接管，连续 2 帧落在 3 px 内才确认
平滑静态/运动系数 = 0.35/0.80
中心死区 = 1 px
单帧最大平滑步进 = 18 px
```

跟踪 ROI 没有候选时立即执行一次全图回退，避免目标快速移动后整块移出
窄 ROI 造成连续丢靶。靶框边缘 10% 区域不参与激光候选：实测
H723 日志中的 pitch 突降均由靶框左上/右上角落白色反光被误认为激光引起。
相机与激光器刚性安装在同一云台上，靶心可以在画面中移动，但激光像素位置
基本固定。激光锚点因此保持固定像面坐标，不再跟着靶心平移。小 ROI 搜索
失败后，同一帧立即在锚点周围执行一次受 60 px 关联门限保护的扩展搜索；
该恢复路径允许光斑短暂位于靶框外，使 H723 能继续修正并把激光拉回靶内。
真实亮点检出时输出当前帧坐标；若连续漏检，则前 11 帧使用锚点坐标维持
H723 控制，第 12 帧仍未检出就清除锚点并发送 404。

白核候选相对上一输出跳变超过 `5 px` 时，第一帧只进入
`jump_pending` 并继续输出旧锚点；下一帧候选落在上一待确认点
`3 px` 内才接受。来回跳动的边缘碎片无法连续两帧落在同一位置，因此不会
再进入 Yaw/Pitch 控制链。

激光光斑大小会随实际距离和曝光变化，但识别不再读取距离。9 张远景图和
3 张近景问题图都使用同一组阈值、同一个 5 px 聚类和同一评分路径；远景
使用粉红聚类质心，近景聚类内存在白核时使用白核质心。

在 `SEARCH/CONFIRM/TRACK/RECAPTURE_ROI/RECAPTURE_FULL` 全部状态中，当正常
Canny、全图回退、低阈值远距检测都没有生成四边形时，使用当前动态
`white_threshold` 提取完整白色纸面外轮廓，再交给原有四边形、白纸覆盖、
黑边和跟踪关联条件验证。该恢复是 Canny 全部失败后的最后一道路径，不限制
最近距离，不修改 Canny 参数，也不在正常帧使用形态学闭运算。

当前不使用连通域闭运算、Top-Hat、固定点兜底或远近两套参数；统一聚类只
连接同一光斑的相邻碎片，控制坐标始终由真实像素加权得到。

生产预览 `DISPLAY_ENABLED=False`，关闭显示复制和异步送屏以降低图像年龄。
需要现场观察时再临时改为 `True`；开启后显示最终靶框、靶心与实际激光点，
并叠加当前 `laser=` 状态。激光标注为半径 `3 px` 的单个实心红点，不再
绘制外圆和十字。短按 C2 保存原始截图的通道不受预览开关影响。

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

## 相机内参标定

MaixCAM2 的摄像头和安装位置与 K230 不同。正式重新标定前，程序仍回退到
K230 的 `fx/fy/cx/cy` 和畸变占位值，距离与角度只能作为调试值。

不使用棋盘格。`main.py` 在缺少有效 `calibration.json` 时会自动进入三点
等效标定模式，复用现有靶纸内框。标定模式不初始化 UART，也不会控制云台。

开始前用卷尺确认：

```text
镜头光心到靶面的垂直距离
0.50、1.00、1.50 m
```

保持相机光轴与靶面垂直，靶心位于画面中心附近，并确保靶纸内框实际宽高
与程序中的参数一致。

1. 用 MaixVision 运行 `maixcam2_aim/main.py`。
2. 将靶子放在 `0.50 m`，画面显示 `place target at 0.50 m`。
3. 靶框稳定为绿色后，短按一次 C2。
4. 程序提示 `1.00 m`，移动靶子后短按 C2。
5. 程序提示 `1.50 m`，移动靶子后再次短按 C2。
6. 第三次采集后，程序自动计算并写入：

```text
/root/maixcam2_aim/calibration.json
```

7. 长按 C2 `2000 ms` 退出；再次运行同一个 `main.py` 就会自动进入正常
   生产视觉模式。

`TARGET_CALIBRATION_MODE` 默认是 `"auto"`：

- 没有合格 `calibration.json`：自动进入标定
- 已有合格文件：直接运行生产视觉
- 需要强制重标：改为 `"force"`
- 完全关闭自动标定入口：改为 `"off"`

每次采集要求：

- 只接受内框
- 靶心横向、纵向都接近画面中心
- 左右两条边和上下两条边长度差不超过约 `10%`
- 三次距离必须依次为 `0.5、1.0、1.5 m`

标定界面会直接显示：

```text
target: READY
target: center target horizontally
target: camera not normal to target: yaw
target: camera not normal to target: pitch
key: C2 pressed; release to save
key: C2 released; processing
```

如果短按 C2 后仍停留在 `0.50 m`，先看 `target:` 和 `key:` 两行。`target`
不是 `READY` 时不会推进到下一个距离；如果按键状态没有变化，MaixVision
控制台还会打印 `calibration key: id=... state=...`。

程序自动计算：

- 同名靶纸宽高对应的等效 `fx/fy`
- 三点距离的一次线性修正 `scale/offset`
- `fx/fy` 一致性
- 三点拟合残差

原始图和每次测量保存在：

```text
/root/maixcam2_aim/calibration/YYYYMMDD_HHMMSS_three_distance/
  session.json
  images/
    1_0p50m.png
    2_1p00m.png
    3_1p50m.png
```

启动 `main.py` 后应看到：

```text
[GEOM] calibration.json loaded: maixcam2-target-three-distance-... method=three_distance_frontal_target range_scale=... offset=...m fx=... fy=...
calibration: maixcam2-target-three-distance-...
```

这条路线不估计完整镜头畸变，畸变固定为零；它用于修正当前最关键的等效
焦距和距离比例。若后续必须修正画面边缘畸变，再单独用画面中的靶纸直边
做径向畸变标定。

加载后的相机参数会统一用于靶面位姿测距、候选框快速距离和靶心-激光像素
角度换算，不会只在测距路径生效。

## 运行

1. 用 MaixVision 打开桌面的 `maixcam2_aim/main.py`。
2. 当前生产模式关闭实时预览 `DISPLAY_ENABLED=False`，减少显示复制和
   异步送屏造成的图像年龄；需要观察时临时改为 `True`。
3. 正常生产模式下短按 C2 Func/Boot 键，保存当前无叠加原始 BGR 画面：

```text
/root/maixcam2_aim/snapshots/snapshot_YYYYMMDD_HHMMSS_mmm.jpg
```

保存成功后控制台打印完整路径，预览画面显示
`snapshot saved: <文件名>` 1.5 秒。连续短按会生成不同时间戳文件，不会
覆盖旧图。

4. 全过程视觉诊断当前默认关闭。需要重新排查时把
   `ROUTE_DIAGNOSTICS_ENABLED` 改为 `True`。启用后只由矩形框检测触发：
   原始四边形连续缺失 `1` 帧，或检测到四边形但有效候选连续缺失 `1` 帧
   时立即保存。激光状态仅写入诊断内容，不再参与触发。同一事件冷却 `2 s`。
   保存目录：

```text
/root/maixcam2_aim/route_diagnostics/
```

每个事件一个子目录，包含 `raw.jpg`、`canny.jpg`、`debug.jpg` 和
`diagnostics.json`。`debug.jpg` 同时标出检测 ROI、原始四边形、当前候选、
上一有效目标和激光位置；JSON 记录异常原因、连续矩形/候选缺失帧数、目标
丢帧数、激光补帧数、光照/Canny 参数及完整候选拒绝计数。

5. 长按 C2 Func/Boot 键 2000 ms，退出当前程序并返回 MaixCAM2 主界面。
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
