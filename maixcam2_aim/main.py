"""MaixCAM2 OpenCV aiming vision.

The target detection, candidate filtering, tracking state machine, pose range
and serial protocol follow the proven K230 implementation. CanMV-only image
APIs and the old cv_lite detector are replaced with OpenCV + NumPy.
"""

import gc
import math
import os
import json
import threading
from datetime import datetime

import cv2
import numpy as np

from maix import app, camera, display, err, image, key, pinmap, sys, time, uart


# ---------------------------------------------------------------------------
# 用户配置
# ---------------------------------------------------------------------------

# 每次修改本文件时更新版本号，使启动日志能确认
# 板端实际运行的版本。
VISION_VERSION = "v0.4.17-maixcam2-opencv"

FRAME_WIDTH = 640
FRAME_HEIGHT = 480
REFERENCE_FRAME_WIDTH = 640
REFERENCE_FRAME_HEIGHT = 480
PIXEL_REFERENCE_WIDTH = 480
PIXEL_REFERENCE_HEIGHT = 360
REFERENCE_FOCAL_LENGTH_PX = 380.0
# 像素类常数以 480x360 为基准；320x240 的老标定值只用于换算角度基准。
PIXEL_SCALE = FRAME_WIDTH / PIXEL_REFERENCE_WIDTH
SENSOR_FPS = 60
TARGET_PROCESS_FPS = 60
FRAME_INTERVAL_MS = 1000 // TARGET_PROCESS_FPS
# 检测通道本身已经是 640x480；高分辨率通道仅保留给 IDE 预览。
# 独立高分辨率搜索不再有意义，关闭以避免重复取图和重复检测。
#
# 将间隔从 3 改回 1：即使跳过快照，ISP 仍会继续生成
# 通道 1，缓冲池也会持续轮转，而显示引擎仍在扫描上一次显示的缓冲，
# 从而出现撕裂预览。34/111 厘米测试后的截图
# 正是该现象：绿色边框只有两条完整竖边，
# 上下边只剩右半部分，即画面撕裂，而不是
# 检测错误（日志中的框在 40 多帧内稳定为 92.3x65.3 像素，比例 1.41）。
# 每帧取图并重新显示，可确保显示缓冲始终是最新一帧。
DISPLAY_EVERY_N_FRAMES = 1
# 光照统计和垃圾回收开销都较大，无需每帧执行。
PROFILE_EVERY_N_FRAMES = 15
GC_EVERY_N_FRAMES = 300

# 测试模式设置。
# 每个距离分别改成 laser_050 / laser_100 / laser_150。
TEST_CASE_NAME = "laser_150"
TEST_SAVE_ROOT = "/data/snapshot"
TEST_DISPLAY_ENABLED = False
# 标定抓图时关闭视觉指令发送，避免云台运动改变拍摄视角。
TEST_UART_ENABLED = False

# 生产联调期间按板载用户键保存一张无叠加 RGB 原图。
PRODUCTION_SNAPSHOT_ENABLED = True
PRODUCTION_SNAPSHOT_ROOT = "/root/maixcam2_aim/snapshots"
SNAPSHOT_NOTICE_MS = 1500
ROUTE_DIAGNOSTICS_ENABLED = False
ROUTE_DIAGNOSTICS_ROOT = "/root/maixcam2_aim/route_diagnostics"
ROUTE_DIAGNOSTICS_COOLDOWN_MS = 2000
ROUTE_DIAGNOSTICS_RECT_MISS_FRAMES = 1
WHITE_REGION_FALLBACK_ENABLED = True
TRACKER_DETECTION_MODES = (
    "search",
    "confirm",
    "track",
    "recapture_roi",
    "recapture_full",
)

DISPLAY_WIDTH = 640
DISPLAY_HEIGHT = 480
HIGH_RES_WIDTH = 640
HIGH_RES_HEIGHT = 480
# 高分辨率 ROI 微调未验证稳定前保持关闭。
# 640x480 通道仍只作为 IDE 预览缓冲。
HIGH_RES_VERIFY_ENABLED = False
HIGH_RES_VERIFY_EVERY_N_FRAMES = 2
HIGH_RES_VERIFY_MIN_WIDTH = 75 * PIXEL_SCALE
HIGH_RES_VERIFY_DISTANCE_M = 1.2

# 检测通道已经是 640x480，旧的 640x480 独立搜索仅保留为
# 已关闭的兼容路径，避免重复取图和重复检测。
HIGH_RES_SEARCH_ENABLED = False
HIGH_RES_SEARCH_EVERY_N_FRAMES = 3

# 首版联调打开预览。确认识别与方向后，正式测性能时可整体关闭。
DISPLAY_ENABLED = False
DISPLAY_DRAW_RAW_RECTANGLES = False
DISPLAY_DRAW_FINAL_TARGET = True
DISPLAY_DRAW_LASER_PREDICTION = True
DISPLAY_DRAW_TARGET_TEXT = True

# 这版使用旧仓库验证过的 115200；当前线束在 921600 下校验错误率过高。
UART_BAUDRATE = 115200
UART_DEVICE = "/dev/ttyS1"
UART1_TX_PIN = ""
UART1_RX_PIN = ""
VISION_LOST_VALUE = 404
VISION_LOST_SEND_INTERVAL_MS = 100
KEY_EXIT_LONG_PRESS_MS = 2000

# 几何激光射线求交开关。关闭时只接受实时亮斑检测结果。
GEOMETRY_LANDING_ENABLED = False

# MaixCAM2 renders the laser as either a saturated white core or a small pink
# cluster. Build one distance-independent mask and one clustering path. When a
# cluster contains white-core pixels use their brightness centroid; otherwise
# use the pink-cluster centroid. Thresholds and filtering stay identical at
# every distance.
LIVE_LASER_SPOT_ENABLED = True
LIVE_LASER_CORE_WHITE_THRESHOLD = (95, 100, -15, 15, -15, 15)
LIVE_LASER_PINK_LAB_THRESHOLD = (135, 235, 140, 165, 112, 128)
LIVE_LASER_CLUSTER_RADIUS_PX = 5
LIVE_LASER_MIN_PIXELS = 5
LIVE_LASER_MAX_PIXELS = 1500
LIVE_LASER_MIN_DENSITY = 0.03
LIVE_LASER_MAX_BOX_SIDE = 60
LIVE_LASER_MAX_AREA_FRACTION = 0.10
LIVE_LASER_ASPECT_RATIO_MIN = 0.20
LIVE_LASER_ASPECT_RATIO_MAX = 5.00
LIVE_LASER_ROI_MARGIN_PX = 4
LIVE_LASER_TRACK_ROI_RADIUS_PX = 56
LIVE_LASER_TRACK_GATE_PX = 60.0
LIVE_LASER_SEARCH_ANCHOR_MISSES = 12
LIVE_LASER_TARGET_INSET_FRACTION = 0.10
LIVE_LASER_RECOVERY_ROI_RADIUS_PX = 96
LIVE_LASER_SMOOTHING_ALPHA_STATIC = 0.35
LIVE_LASER_SMOOTHING_ALPHA_MOVING = 0.80
LIVE_LASER_CENTER_DEADBAND_PX = 1.0
LIVE_LASER_MAX_STEP_PX = 18.0
LIVE_LASER_JUMP_GUARD_PX = 5.0
LIVE_LASER_JUMP_CONFIRM_RADIUS_PX = 3.0
LIVE_LASER_JUMP_CONFIRM_FRAMES = 2

# 目标外框 300×210 mm，实际内框 260×170 mm，
# 因此黑胶带宽度为 (300-260)/2 = (210-170)/2 = 20 mm。
TARGET_OUTER_WIDTH_M = 0.30
TARGET_OUTER_HEIGHT_M = 0.21
BLACK_BORDER_WIDTH_M = 0.020
FOCAL_LENGTH_PX = REFERENCE_FOCAL_LENGTH_PX * FRAME_WIDTH / REFERENCE_FRAME_WIDTH
MIN_VALID_DISTANCE_M = 0.30
# 标定后的单目距离在 1.5m 靶位会因透视和边缘定位落在 1.6~1.9m 区间。
MAX_VALID_DISTANCE_M = 2.00

# 相机内参、畸变和激光相对相机的位姿。
# WARNING: these values are inherited from the K230 device. They are retained
# only until the MaixCAM2 camera/lens/laser installation is recalibrated.
CALIBRATION_PROFILE = "k230-inherited-placeholder"
CALIBRATION_JSON_PATH = "/root/maixcam2_aim/calibration.json"
TARGET_CALIBRATION_SCHEMA = "maixcam2-target-three-distance-v1"
TARGET_RANGE_CALIBRATION_SCHEMA = "maixcam2-target-range-linear-v1"
TARGET_CALIBRATION_MODE = "auto"  # auto / force / off
TARGET_CALIBRATION_ROOT = "/root/maixcam2_aim/calibration"
TARGET_CALIBRATION_DISTANCES_M = (0.5, 1.0, 1.5)
KEY_CALIBRATION_DEBOUNCE_MS = 800
TARGET_CALIBRATION_MAX_CENTER_OFFSET = 0.18
TARGET_CALIBRATION_MAX_SIDE_RATIO_ERROR = 0.10
TARGET_CALIBRATION_MAX_FOCAL_RATIO_ERROR = 0.10
TARGET_CALIBRATION_MAX_RANGE_ERROR_M = 0.030
# A schema-validated MaixCAM2 calibration is loaded automatically. Until the
# new file exists, startup falls back to the K230 placeholder above.
USE_CAMERA_JSON_CALIBRATION = True
USE_LASER_JSON_CALIBRATION = False
CAMERA_CALIBRATION = {
    # K230 placeholder, not a MaixCAM2 calibration.
    "fx": 610.783983,
    "fy": 621.307476,
    "cx": 313.270140,
    "cy": 238.263723,
    "distortion": (
        -0.0303490623,
        -0.0389638370,
        0.0,
        0.0,
        0.1146951914,
    ),
}
ACTIVE_CAMERA_CALIBRATION = CAMERA_CALIBRATION
# K230 laser placeholder, not a MaixCAM2 calibration.
LASER_ORIGIN_MM = (-1.068, 17.549, 0.0)
LASER_DIRECTION = (0.003813, -0.007213, 0.999967)
GEOMETRY_MAX_REPROJECTION_PX = 12.5
GEOMETRY_REPROJECTION_FRACTION = 0.08
GEOMETRY_MAX_REPROJECTION_CAP_PX = 16.0
GEOMETRY_MAX_TILT_DEG = 65.0
GEOMETRY_MIN_DEPTH_MM = 250.0
GEOMETRY_MAX_DEPTH_MM = 4000.0
GEOMETRY_MAX_COMMAND_DEG = 60.0
GEOMETRY_REFINE_TRIGGER_PX = 1.5
GEOMETRY_REFINE_ITERATIONS = 2
GEOMETRY_CORNER_REFINE_ENABLED = True
GEOMETRY_CORNER_SEARCH_PX = 3
GEOMETRY_CORNER_SAMPLES = 11
GEOMETRY_CORNER_MAX_SHIFT_PX = 2.0
# 2026-11-14 赛道路线实测：位姿原始距离在近/远端分别约 0.60/1.67 m，
# 对应实际 0.50/1.50 m。该两点线性校正只修正测距系统偏差，不参与识别。
POSE_RANGE_CAL_SCALE = 0.9346
POSE_RANGE_CAL_OFFSET_M = -0.0607

# 灰度光斑慢速校正。只在靶纸内部搜索，每 5 个有效跟踪帧更新一次。
SPOT_CORRECTION_ENABLED = True
SPOT_CORRECTION_EVERY = 5
SPOT_CORRECTION_ALPHA = 0.25
SPOT_MIN_PEAK = 200
SPOT_MIN_CONTRAST = 45
SPOT_CORE_DROP = 25
SPOT_WINDOW_PX = 20
SPOT_BORDER_FRACTION = 0.5
SPOT_PAPER_MARGIN_MM = 4.0
SPOT_GATE_DEG = 3.0
SPOT_MAX_CORRECTION_DEG = 4.0

# 对发送给 H723 的俯仰误差进行缓慢自学习补偿。
#
# H723 根据电机角度闭环俯仰，因此电机到达目标角后就会停止，
# 但相机仍可能未到达期望的世界角度。
# 2026-10-11 台架实测：当调试俯仰误差为 0.0045 度时，
# 相机仍偏离世界目标 1.6 度；不同姿态下
# 该偏差在 0.9 到 9.7 度之间。云台看不到这部分残余，
# 因为其自身误差已经为零。
#
# 在此累积该残差可使云台持续修正，直到图像误差
# 归零，最终让激光落到靶心。
# 这是一个慢速外环：只在目标大致静止时学习，
# 具有限幅，并且目标丢失时不清零。
# 2026-10-14 第 4 轮诊断：暂时关掉，用来分清"进入中心区后慢慢趋中被磨进去"
# 究竟是谁在做——是这个慢学习器，还是 H723 那个纯比例位置环。
# 关掉之后 trim 恒为 0，静态基准回到原始零位（残余不再被吸收），读数时注意
# 这个前提；要恢复把下一行改回 True 即可。
PITCH_TRIM_ENABLED = False
PITCH_TRIM_GAIN = 0.02
PITCH_TRIM_LIMIT_DEG = 15.0
PITCH_TRIM_STATIC_PX_PER_S = 40.0 * FRAME_WIDTH / REFERENCE_FRAME_WIDTH

# 联调只使用 H723 的蓝牙遥测，关闭 K230 的 SD 卡周期日志。
RUN_LOG_ENABLED = False
RUN_LOG_PATH = "/root/maixcam2_aim/current_run.log"
# 原间隔为 3，每 3 帧中有 1 帧额外耗时 5 到 19 毫秒（字符串格式化和文件写入）。
# 当前间隔 5，便于捕获短时几何失败；现场稳定后可改回 15。
LOG_EVERY_N_FRAMES = 5

# OpenCV 轮廓检测参数。
OPENCV_GAUSSIAN_KERNEL = 3
OPENCV_CONTOUR_RETRIEVAL = cv2.RETR_LIST

# OpenCV 轮廓与 Canny 参数。
CANNY_LOW = 100
CANNY_HIGH = 220
RED_TARGET_CANNY_GAIN = 2.0
NEAR_FIXED_CANNY_DISTANCE_M = 0.70
NEAR_FIXED_CANNY_LOW = 75
NEAR_FIXED_CANNY_HIGH = 185
APPROX_EPSILON = 0.02
AREA_MIN_RATIO = 0.001
# 国赛方案在此处使用 0.5，将真正的筛选交给
# 几何条件；0.3 会在远距离丢弃可用四边形。
MAX_ANGLE_COS = 0.5
# 新靶使用红色圆环，依赖高 Canny 阈值抑制其弱边缘。
GAUSSIAN_BLUR = 1

# 几何优先的筛选条件来自同一脚本，只保留必要的
# 形状硬门槛：远距离时 2 厘米黑框只有 2 到 3 像素宽，硬门槛仍然有效，
# 白暗覆盖率不再作为硬门槛，只作为评分项。
# 按 30x21cm 外框、380px 焦距和 1.5m 实际最远距离预留少量余量。
MIN_TARGET_BOX_AREA = int(
    0.85 * FOCAL_LENGTH_PX * FOCAL_LENGTH_PX *
    TARGET_OUTER_WIDTH_M * TARGET_OUTER_HEIGHT_M /
    (MAX_VALID_DISTANCE_M * MAX_VALID_DISTANCE_M)
)
MIN_TARGET_SIDE_PX = int(round(
    0.85 * FOCAL_LENGTH_PX * TARGET_OUTER_HEIGHT_M /
    MAX_VALID_DISTANCE_M
))
MAX_OPPOSITE_SIDE_DELTA_PX = 120.0 * PIXEL_SCALE
MAX_EDGE_ANGLE_DEG = 30.0

# 480x360 下为675像素，640x480 下为1200像素。
MIN_ABSOLUTE_AREA = int(675 * PIXEL_SCALE * PIXEL_SCALE)
ASPECT_RATIO_MIN = 0.55
ASPECT_RATIO_MAX = 1.85
MIN_RECTANGULARITY = 0.55
NEAR_GEOMETRY_MIN_LONG_PX = int(round(90 * PIXEL_SCALE))
NEAR_ASPECT_RATIO_MIN = 0.40
NEAR_ASPECT_RATIO_MAX = 2.30
NEAR_MIN_RECTANGULARITY = 0.42
NEAR_MAX_EDGE_ANGLE_DEG = 40.0
NEAR_MAX_OPPOSITE_SIDE_DELTA_PX = 160.0 * PIXEL_SCALE
# 白色覆盖率只作为评分项，不作为硬门槛：不均匀光照和反光造成的波动
# 远大于目标模型预测。
ACQUIRE_MIN_WHITE_RATIO = 0.15
TRACK_MIN_WHITE_RATIO = 0.10
# 只有几乎全黑的四边形会被直接丢弃；旧版本曾使用
# 0.05 的硬门槛，这是远距离最先导致失败的条件。
MIN_WHITE_RATIO_FLOOR = 0.02
# 胶带内边缘判据：候选边外侧应为黑胶带，内侧应为白纸。
BORDER_OUTSIDE_PX = 2
BORDER_INSIDE_PX = 3
BORDER_MIN_INSIDE_GRAY = 90
BORDER_MIN_CONTRAST = 30
MIN_INNER_EDGE_SCORE = 8
MIN_DARK_BORDER_RATIO = 0.05
# 同一目标的宽度和高度应给出相近的相机距离。
# 仅作为评分项：透视条件下，即使四边形正确，两者也可能不一致。
MIN_DISTANCE_CONSISTENCY = 0.55

# 远距离识别：约 1.2 米外的目标黑框只有 2 到 3 像素，
# 因此在空搜索帧中再执行一次低 Canny 阈值检测。
LONG_RANGE_CANNY_SCALE = 0.70

# 亮度配置采样：画面任意位置的灯曾通过全局最大值抬高
# 白色阈值，因此现在只从画面中央区域采样，
# 并使用分位数而不是最小值和最大值。
PROFILE_ROI_FRACTION = 0.60
PROFILE_LOW_PERCENTILE = 0.05
PROFILE_HIGH_PERCENTILE = 0.95

# 时序逻辑。
CONFIRM_WINDOW_FRAMES = 5
CONFIRM_HITS_REQUIRED = 3
NO_CANDIDATE_RECAPTURE_FRAMES = 3
# 快速重捕获：确认阶段落在预测框上的候选
# 直接计为完整命中，短暂闪烁一两帧的目标
# 可立即恢复，无需重新满足五帧内命中三次的条件。
CONFIRM_FAST_CENTER_FACTOR = 0.60
CONFIRM_FAST_AREA_RATIO_MIN = 0.70
CONFIRM_FAST_AREA_RATIO_MAX = 1.40
# 离开跟踪状态前允许连续漏检的帧数。远距离偶尔漏检
# 属于正常现象，而随后重捕获大约需要二十个
# 无目标帧，这期间云台完全看不到目标，因此短暂丢失
# 不应直接破坏锁定。
# 短暂丢失预测：跟踪器丢失目标时不再立即发送 404，
# 而是按目标速度外推上一个框，并在该时间内继续发送，
# 使云台在空档期继续运动，避免先停住再突然跳动。
PREDICT_SEND_MS = 250
TRACK_AREA_RATIO_MIN = 0.78
TRACK_AREA_RATIO_MAX = 1.30
TRACK_AXIS_RATIO_MIN = 0.90
TRACK_AXIS_RATIO_MAX = 1.12
TRACK_CENTER_RADIUS_FACTOR = 0.75
NEAR_TRACK_AREA_RATIO_MIN = 0.65
NEAR_TRACK_AREA_RATIO_MAX = 1.60
NEAR_TRACK_AXIS_RATIO_MIN = 0.80
NEAR_TRACK_AXIS_RATIO_MAX = 1.30
NEAR_TRACK_CENTER_RADIUS_FACTOR = 1.00
INNER_CANDIDATE_SCORE_FACTOR = 4.00
# 原值为 0.60。跟踪 ROI 是真实裁剪区域（裁剪与 OpenCV 检测），
# 因此边距直接决定开销：面积按 ((1+2m)^2) 缩放，0.60 改为 0.30 后
# 裁剪面积降至 53%，这是检测阶段最大的一项提速。
# 在 80 帧每秒下，目标每帧只移动几个像素，每侧 0.30 个框宽
# 仍然足够。若快速移动时开始频繁丢锁，
# 应先将该值调回 0.45 附近。
TRACK_DETECTION_ROI_MARGIN_FACTOR = 0.30
NEAR_TRACK_DISTANCE_M = 0.90
NEAR_TRACK_DETECTION_ROI_MARGIN_FACTOR = 0.15
# 跟踪模式中的低成本预筛选：近距离大目标会产生大量四边形，
# build_candidate（白暗采样与几何计算）每帧可能耗时 5 到 11 毫秒，
# 而跟踪器最终也会丢弃远离预测位置的候选，因此先按中心距离
# 过滤四边形。每轴 1.0 个框宽已经比较宽松，
# 即使目标一帧移动半个框宽也不会被丢弃。
TRACK_CANDIDATE_GATE_FACTOR = 1.00
# 近距离目标占画面比例很大，原 1.0 倍框宽的预筛选会让大量背景四边形
# 进入白/暗采样。近距离每帧只移动十几像素，0.35 倍框宽仍有充足余量。
NEAR_TRACK_CANDIDATE_GATE_FACTOR = 0.35
LAYER_SWITCH_SCORE_FACTOR = 0.25
LAYER_SWITCH_VOTES = 4
LAYER_ALTERNATE_AREA_RATIO_MIN = 0.55
LAYER_ALTERNATE_AREA_RATIO_MAX = 1.55
LAYER_ALTERNATE_AXIS_RATIO_MIN = 0.72
LAYER_ALTERNATE_AXIS_RATIO_MAX = 1.30
CONFIRM_OUTER_AREA_RATIO_MIN = 1.08
CONFIRM_OUTER_AREA_RATIO_MAX = 1.45
MAX_TRACK_VELOCITY_PX_PER_S = 2250.0 * PIXEL_SCALE
SMOOTH_CENTER_ALPHA_STATIC = 0.35
SMOOTH_CENTER_ALPHA_MOVING = 0.80
SMOOTH_SIZE_ALPHA = 0.30
SMOOTH_MOTION_SLOW_PX = 2.0
SMOOTH_MOTION_FAST_PX = 10.0
RECAPTURE_ROI_FRAMES = 8
RECAPTURE_FULL_FRAMES = 12
RECAPTURE_ROI_MARGIN_FACTOR = 0.30
TRACK_FULL_FALLBACK_ENABLED = True
LIGHT_FALLBACK_ENABLED = True

# 使用 None 保持传感器增益不变；后续若暗光测试显示画面过暗，
# 可使用约 16 到 24 的增益值。
SENSOR_GAIN = None

DEBUG_PRINT = False
DEBUG_PRINT_EVERY_N_FRAMES = 120


# ---------------------------------------------------------------------------
# 亮度配置。
# ---------------------------------------------------------------------------

PROFILE_DARK = {
    "canny_low": 35,
    "canny_high": 100,
    "white_threshold": 105,
}

PROFILE_NORMAL = {
    "canny_low": CANNY_LOW,
    "canny_high": CANNY_HIGH,
    "white_threshold": 165,
}

PROFILE_BRIGHT = {
    "canny_low": 70,
    "canny_high": 180,
    "white_threshold": 200,
}


def get_gray_value(img, x, y):
    xi = int(x)
    yi = int(y)
    if xi < 0 or yi < 0 or yi >= img.shape[0] or xi >= img.shape[1]:
        return 0
    return int(img[yi, xi])


def estimate_mean_brightness(img):
    return sample_image_statistics(img)["mean"]


def sample_image_statistics(img, roi=None, step=24):
    if roi is None:
        x0 = 0
        y0 = 0
        x1 = FRAME_WIDTH
        y1 = FRAME_HEIGHT
    else:
        x0 = max(0, int(roi[0]))
        y0 = max(0, int(roi[1]))
        x1 = min(FRAME_WIDTH, int(roi[0] + roi[2]))
        y1 = min(FRAME_HEIGHT, int(roi[1] + roi[3]))

    if x1 <= x0 or y1 <= y0:
        return {
            "mean": 0,
            "min": 0,
            "max": 0,
            "spread": 0,
            "median": 0,
            "count": 0,
        }

    samples = []
    total = 0

    for y in range(y0 + step // 2, y1, step):
        for x in range(x0 + step // 2, x1, step):
            value = get_gray_value(img, x, y)
            samples.append(value)
            total += value

    count = len(samples)
    if count == 0:
        return {
            "mean": 0,
            "min": 0,
            "max": 0,
            "spread": 0,
            "median": 0,
            "count": 0,
        }

    # 使用分位数代替最小值和最大值，避免单个灯具或暗物体
    # 使计算出的阈值大幅摆动。
    samples.sort()
    low_value = samples[int(count * PROFILE_LOW_PERCENTILE)]
    high_index = min(count - 1, int(count * PROFILE_HIGH_PERCENTILE))
    high_value = samples[high_index]

    return {
        "mean": total // count,
        "min": low_value,
        "max": high_value,
        "spread": high_value - low_value,
        "median": samples[count // 2],
        "count": count,
    }


def center_profile_roi():
    """画面中央区域；没有跟踪 ROI 时使用该区域。"""
    width = int(FRAME_WIDTH * PROFILE_ROI_FRACTION)
    height = int(FRAME_HEIGHT * PROFILE_ROI_FRACTION)
    return ((FRAME_WIDTH - width) // 2, (FRAME_HEIGHT - height) // 2, width, height)


def make_near_fixed_profile(previous_profile):
    """近距离复用上一帧光照参数，只固定 Canny 阈值。"""
    return {
        "level": "near_fixed",
        "mean": previous_profile.get("mean", 0),
        "min": previous_profile.get("min", 0),
        "max": previous_profile.get("max", 0),
        "spread": previous_profile.get("spread", 0),
        "canny_low": NEAR_FIXED_CANNY_LOW,
        "canny_high": NEAR_FIXED_CANNY_HIGH,
        "white_threshold": previous_profile.get(
            "white_threshold", PROFILE_NORMAL["white_threshold"]
        ),
    }


def make_dynamic_profile(
    img,
    roi=None,
    near_target=False,
    previous_profile=None,
):
    if near_target and previous_profile is not None:
        return make_near_fixed_profile(previous_profile)

    # 过去画面边缘的灯会通过全局最大值抬高白色阈值，
    # 因此搜索配置现在只从画面中央区域读取。
    if roi is None:
        roi = center_profile_roi()

    stats = sample_image_statistics(img, roi)
    mean_value = stats["mean"]
    spread = stats["spread"]

    if mean_value < 70:
        level = "dark"
    elif mean_value > 190:
        level = "bright"
    else:
        level = "normal"

    # 保留按画面亮度动态调节，并整体提高阈值，
    # 优先保留黑胶带的高对比边缘，抑制红色圆环的弱边缘。
    base_low = int(mean_value * 0.24 + 20)
    base_low = max(25, min(80, base_low))
    base_high = int(base_low * 2.6)
    base_high = max(base_low + 35, min(200, base_high))
    canny_low = int(base_low * RED_TARGET_CANNY_GAIN)
    canny_low = max(35, min(145, canny_low))
    canny_high = int(base_high * RED_TARGET_CANNY_GAIN)
    canny_high = max(canny_low + 60, min(255, canny_high))

    white_threshold = int(stats["min"] + spread * 0.52)
    white_threshold = max(85, min(215, white_threshold))

    return {
        "level": level,
        "mean": mean_value,
        "min": stats["min"],
        "max": stats["max"],
        "spread": spread,
        "canny_low": canny_low,
        "canny_high": canny_high,
        "white_threshold": white_threshold,
    }


def make_light_fallback_profile(profile):
    """为一次全图重捕获构建较低阈值的检测配置。"""
    canny_low = max(15, int(profile["canny_low"] * 0.72))
    canny_high = max(canny_low + 30, int(profile["canny_high"] * 0.78))

    return {
        "level": profile["level"] + "_fallback",
        "mean": profile["mean"],
        "min": profile["min"],
        "max": profile["max"],
        "spread": profile["spread"],
        "canny_low": canny_low,
        "canny_high": canny_high,
        "white_threshold": max(70, profile["white_threshold"] - 20),
    }


def make_long_range_profile(profile):
    """用于远距离目标的低阈值配置，此时边框仅约 2 到 3 像素宽。

    模糊核和默认 Canny 参数针对 4 到 8 像素宽的边框调整。
    超过约 1.2 米后，边框比模糊核还细，因此需要使用更低边缘阈值
    进行第二次检测才能可靠找到目标。
    """
    canny_low = max(15, int(profile["canny_low"] * LONG_RANGE_CANNY_SCALE))
    canny_high = max(canny_low + 30, int(profile["canny_high"] * 0.78))

    return {
        "level": profile["level"] + "_long",
        "mean": profile["mean"],
        "min": profile["min"],
        "max": profile["max"],
        "spread": profile["spread"],
        "canny_low": canny_low,
        "canny_high": canny_high,
        "white_threshold": max(70, profile["white_threshold"] - 10),
    }


def make_tracking_roi(last_candidate, margin_factor=0.30):
    if last_candidate is None:
        return None

    margin_x = max(20, int(last_candidate["w"] * margin_factor))
    margin_y = max(20, int(last_candidate["h"] * margin_factor))
    x = max(0, int(last_candidate["x"] - margin_x))
    y = max(0, int(last_candidate["y"] - margin_y))
    width = min(FRAME_WIDTH - x, int(last_candidate["w"] + 2 * margin_x))
    height = min(FRAME_HEIGHT - y, int(last_candidate["h"] + 2 * margin_y))
    return (x, y, width, height)


def crop_for_detection(img, roi):
    if roi is None:
        return img, 0, 0

    x = max(0, int(roi[0]))
    y = max(0, int(roi[1]))
    width = min(FRAME_WIDTH - x, int(roi[2]))
    height = min(FRAME_HEIGHT - y, int(roi[3]))

    if width < 32 or height < 32:
        return img, 0, 0

    return img[y:y + height, x:x + width], x, y


def pace_frame(last_frame_ms):
    elapsed_ms = time.ticks_ms() - last_frame_ms
    if elapsed_ms < FRAME_INTERVAL_MS:
        time.sleep_ms(FRAME_INTERVAL_MS - elapsed_ms)
    return time.ticks_ms()


# ---------------------------------------------------------------------------
# 几何辅助函数。
# ---------------------------------------------------------------------------


def polygon_area(corners):
    area = 0.0
    count = len(corners)

    for i in range(count):
        x1, y1 = corners[i]
        x2, y2 = corners[(i + 1) % count]
        area += x1 * y2 - x2 * y1

    return abs(area) * 0.5


def bounding_box(corners):
    xs = [point[0] for point in corners]
    ys = [point[1] for point in corners]
    min_x = int(min(xs))
    max_x = int(max(xs))
    min_y = int(min(ys))
    max_y = int(max(ys))
    return min_x, min_y, max_x - min_x + 1, max_y - min_y + 1


def center_of_corners(corners):
    x_sum = 0.0
    y_sum = 0.0

    for point in corners:
        x_sum += point[0]
        y_sum += point[1]

    return x_sum / len(corners), y_sum / len(corners)


def perspective_center_of_corners(corners):
    """直接按透视关系计算投影矩形的中心。

    检测到的四个角点是平面矩形的投影；目标未正对相机时会形成梯形，
    此时简单平均四个角点会偏向较近的一侧。因此改用两条对角线的交点：
    利用投影变换可以直接得到矩形中心的对应点，计算量仅为两次叉积。

    当角点未按环形顺序排列，或四边形退化、两条对角线不在两条边段
    内部相交时，回退到普通平均值。
    """
    if len(corners) != 4:
        return center_of_corners(corners)

    (x0, y0), (x1, y1), (x2, y2), (x3, y3) = corners
    diagonal_a_x = x2 - x0
    diagonal_a_y = y2 - y0
    diagonal_b_x = x3 - x1
    diagonal_b_y = y3 - y1

    denominator = diagonal_a_x * diagonal_b_y - diagonal_a_y * diagonal_b_x
    if abs(denominator) < 1e-6:
        return center_of_corners(corners)

    offset_x = x1 - x0
    offset_y = y1 - y0
    t = (offset_x * diagonal_b_y - offset_y * diagonal_b_x) / denominator
    s = (offset_x * diagonal_a_y - offset_y * diagonal_a_x) / denominator
    if t < -0.05 or t > 1.05 or s < -0.05 or s > 1.05:
        return center_of_corners(corners)

    return x0 + t * diagonal_a_x, y0 + t * diagonal_a_y


def angle_between(v1, v2):
    dot = v1[0] * v2[0] + v1[1] * v2[1]
    length_1 = math.sqrt(v1[0] * v1[0] + v1[1] * v1[1])
    length_2 = math.sqrt(v2[0] * v2[0] + v2[1] * v2[1])

    if length_1 == 0 or length_2 == 0:
        return 0.0

    cosine = dot / (length_1 * length_2)
    cosine = max(-1.0, min(1.0, cosine))
    return math.degrees(math.acos(cosine))


def edge_direction_deg(vector):
    return math.degrees(math.atan2(vector[1], vector[0]))


def line_angle_difference_deg(first, second):
    difference = abs(first - second) % 180.0
    return min(difference, 180.0 - difference)


def rectangle_shape_ok(corners, near_target=False):
    """仅依据几何关系判断目标，参考 2025 年电赛国赛方案。

    四项检查均不读取像素值：每条边足够长、对边长度接近、
    对边平行、相邻边垂直。亮度类门槛在目标最困难的场景下容易失效，
    例如 1.6 米处 2 厘米边框仅约三个像素宽；几何条件仍能稳定成立，
    因此现在由这些条件承担主要筛选。
    """
    if len(corners) != 4:
        return False

    vectors = []
    lengths = []
    for index in range(4):
        x1, y1 = corners[index]
        x2, y2 = corners[(index + 1) % 4]
        vector = (x2 - x1, y2 - y1)
        vectors.append(vector)
        lengths.append(math.sqrt(vector[0] * vector[0] + vector[1] * vector[1]))

    if min(lengths) < MIN_TARGET_SIDE_PX:
        return False

    opposite_limit = (NEAR_MAX_OPPOSITE_SIDE_DELTA_PX
                      if near_target else MAX_OPPOSITE_SIDE_DELTA_PX)
    angle_limit = (NEAR_MAX_EDGE_ANGLE_DEG
                   if near_target else MAX_EDGE_ANGLE_DEG)

    if abs(lengths[0] - lengths[2]) > opposite_limit:
        return False
    if abs(lengths[1] - lengths[3]) > opposite_limit:
        return False

    angles = [edge_direction_deg(vector) for vector in vectors]
    if line_angle_difference_deg(angles[0], angles[2]) > angle_limit:
        return False
    if line_angle_difference_deg(angles[1], angles[3]) > angle_limit:
        return False

    for index in range(4):
        perpendicular = line_angle_difference_deg(
            angles[index], angles[(index + 1) % 4]
        )
        if abs(perpendicular - 90.0) > angle_limit:
            return False

    return True


def point_in_polygon(x, y, corners):
    inside = False
    j = len(corners) - 1

    for i in range(len(corners)):
        xi, yi = corners[i]
        xj, yj = corners[j]

        if ((yi > y) != (yj > y)) and (
            x < (xj - xi) * (y - yi) / (yj - yi) + xi
        ):
            inside = not inside

        j = i

    return inside


def sample_white_ratio(img, corners, white_threshold):
    x, y, width, height = bounding_box(corners)
    if width < 3 or height < 3:
        return 0.0

    # 采样步长比整除 10 更粗：样本数受 (框尺寸/步长)^2 限制，步长越大
    # Python 开销越低。回退前已用整除 8 在 55 帧每秒下验证；
    # 若白色比例噪声增大，再改回整除 10。
    step = max(3, min(width, height) // 8)
    white_pixels = 0
    total_pixels = 0

    for sample_y in range(y + step // 2, y + height, step):
        for sample_x in range(x + step // 2, x + width, step):
            if point_in_polygon(sample_x, sample_y, corners):
                total_pixels += 1
                if get_gray_value(img, sample_x, sample_y) >= white_threshold:
                    white_pixels += 1

    if total_pixels == 0:
        return 0.0
    return white_pixels / total_pixels


def order_corners(corners):
    center_x, center_y = center_of_corners(corners)
    return sorted(
        corners,
        key=lambda point: math.atan2(
            point[1] - center_y,
            point[0] - center_x,
        ),
    )


def sample_inner_edge_score(img, corners, white_threshold):
    """统计四条边满足“外侧黑胶带、内侧白纸”的次数。"""
    ordered = order_corners(corners)
    if len(ordered) != 4:
        return 0

    center_x, center_y = center_of_corners(ordered)
    dark_threshold = max(35, min(120, int(white_threshold * 0.60)))
    inside_threshold = max(
        BORDER_MIN_INSIDE_GRAY,
        min(155, int(white_threshold * 0.72)),
    )
    score = 0

    for index in range(4):
        first_x, first_y = ordered[index]
        second_x, second_y = ordered[(index + 1) % 4]
        edge_x = second_x - first_x
        edge_y = second_y - first_y
        edge_length = math.sqrt(edge_x * edge_x + edge_y * edge_y)
        if edge_length <= 0.0:
            continue

        normal_x = edge_y / edge_length
        normal_y = -edge_x / edge_length
        midpoint_x = (first_x + second_x) * 0.5
        midpoint_y = (first_y + second_y) * 0.5
        if (normal_x * (midpoint_x - center_x) +
                normal_y * (midpoint_y - center_y)) < 0.0:
            normal_x = -normal_x
            normal_y = -normal_y

        for fraction in (0.25, 0.50, 0.75):
            edge_point_x = first_x + edge_x * fraction
            edge_point_y = first_y + edge_y * fraction
            outside_x = int(round(
                edge_point_x + normal_x * BORDER_OUTSIDE_PX
            ))
            outside_y = int(round(
                edge_point_y + normal_y * BORDER_OUTSIDE_PX
            ))
            if (
                outside_x < 0 or outside_x >= FRAME_WIDTH
                or outside_y < 0 or outside_y >= FRAME_HEIGHT
            ):
                continue
            outside = get_gray_value(img, outside_x, outside_y)

            inside_total = 0
            inside_valid = True
            for offset in range(1, BORDER_INSIDE_PX + 1):
                inside_x = int(round(
                    edge_point_x - normal_x * offset
                ))
                inside_y = int(round(
                    edge_point_y - normal_y * offset
                ))
                if (
                    inside_x < 0 or inside_x >= FRAME_WIDTH
                    or inside_y < 0 or inside_y >= FRAME_HEIGHT
                ):
                    inside_valid = False
                    break
                inside_total += get_gray_value(img, inside_x, inside_y)
            if not inside_valid:
                continue
            inside = inside_total / float(BORDER_INSIDE_PX)

            if (
                outside <= dark_threshold
                and inside >= inside_threshold
                and inside - outside >= BORDER_MIN_CONTRAST
            ):
                score += 1

    return score


def bump_diagnostic(diagnostics, name, amount=1):
    if diagnostics is None:
        return
    diagnostics[name] = diagnostics.get(name, 0) + amount


def _distance_quad_side_lengths(corners):
    """返回矩形两组对边的“宽度像素”和“高度像素”平均值。"""
    if corners is None or len(corners) != 4:
        return 0.0, 0.0

    ordered = order_corners(corners)
    lengths = []
    horizontal_ratio = []
    for index in range(4):
        x1, y1 = ordered[index]
        x2, y2 = ordered[(index + 1) % 4]
        delta_x = x2 - x1
        delta_y = y2 - y1
        length = math.sqrt(delta_x * delta_x + delta_y * delta_y)
        if length <= 0.0:
            return 0.0, 0.0
        lengths.append(length)
        horizontal_ratio.append(abs(delta_x) / length)

    # 靶纸正常横放。对边中方向更接近水平的一组作为上下边，
    # 另一组作为左右边；两组各取平均值以减小透视造成的单边误差。
    pair_0_horizontal = 0.5 * (horizontal_ratio[0] + horizontal_ratio[2])
    pair_1_horizontal = 0.5 * (horizontal_ratio[1] + horizontal_ratio[3])
    if pair_0_horizontal >= pair_1_horizontal:
        width_px = 0.5 * (lengths[0] + lengths[2])
        height_px = 0.5 * (lengths[1] + lengths[3])
    else:
        width_px = 0.5 * (lengths[1] + lengths[3])
        height_px = 0.5 * (lengths[0] + lengths[2])
    return width_px, height_px


def calculate_distance_metrics(corners, width, height, is_inner):
    width_m = TARGET_OUTER_WIDTH_M
    height_m = TARGET_OUTER_HEIGHT_M

    if is_inner:
        width_m -= 2.0 * BLACK_BORDER_WIDTH_M
        height_m -= 2.0 * BLACK_BORDER_WIDTH_M

    width_px, height_px = _distance_quad_side_lengths(corners)
    # 四边形角点异常时保留原包围框兜底，避免直接丢掉一帧有效靶框。
    if width_px <= 0.0:
        width_px = width
    if height_px <= 0.0:
        height_px = height

    # cx/cy 用于像平面坐标和位姿计算；深度只依赖 fx、fy。
    distance_width = (
        ACTIVE_CAMERA_CALIBRATION["fx"] * width_m / max(1.0, width_px)
    )
    distance_height = (
        ACTIVE_CAMERA_CALIBRATION["fy"] * height_m / max(1.0, height_px)
    )
    larger_distance = max(distance_width, distance_height)

    if larger_distance <= 0:
        distance_consistency = 0.0
    else:
        distance_consistency = min(distance_width, distance_height) / larger_distance

    return {
        "distance_m": (distance_width + distance_height) * 0.5,
        "distance_width_m": distance_width,
        "distance_height_m": distance_height,
        "distance_consistency": distance_consistency,
    }


def refresh_candidate_distance(candidate):
    metrics = calculate_distance_metrics(
        candidate.get("corners"),
        candidate["w"],
        candidate["h"],
        candidate["inner"],
    )
    candidate["distance_m"] = metrics["distance_m"]
    candidate["distance_width_m"] = metrics["distance_width_m"]
    candidate["distance_height_m"] = metrics["distance_height_m"]
    candidate["distance_consistency"] = metrics["distance_consistency"]


def build_candidate(
    img,
    raw_corners,
    profile,
    source="unknown",
    diagnostics=None,
    min_white_ratio=ACQUIRE_MIN_WHITE_RATIO,
):
    if raw_corners is None or len(raw_corners) != 4:
        return None

    corners = []
    for point in raw_corners:
        corners.append((float(point[0]), float(point[1])))

    area = polygon_area(corners)
    if area < MIN_ABSOLUTE_AREA or area < FRAME_WIDTH * FRAME_HEIGHT * AREA_MIN_RATIO:
        bump_diagnostic(diagnostics, "area_reject")
        return None

    x, y, width, height = bounding_box(corners)
    if width <= 0 or height <= 0:
        bump_diagnostic(diagnostics, "area_reject")
        return None

    near_target = max(width, height) >= NEAR_GEOMETRY_MIN_LONG_PX
    aspect_min = NEAR_ASPECT_RATIO_MIN if near_target else ASPECT_RATIO_MIN
    aspect_max = NEAR_ASPECT_RATIO_MAX if near_target else ASPECT_RATIO_MAX
    min_rectangularity = (NEAR_MIN_RECTANGULARITY
                          if near_target else MIN_RECTANGULARITY)

    aspect_ratio = width / height
    if aspect_ratio < aspect_min or aspect_ratio > aspect_max:
        bump_diagnostic(diagnostics, "aspect_reject")
        return None

    if width * height < MIN_TARGET_BOX_AREA:
        bump_diagnostic(diagnostics, "area_reject")
        return None

    if not rectangle_shape_ok(corners, near_target):
        bump_diagnostic(diagnostics, "angle_reject")
        return None

    rectangularity = area / (width * height)
    if rectangularity < min_rectangularity:
        bump_diagnostic(diagnostics, "rectangularity_reject")
        return None

    white_ratio = sample_white_ratio(img, corners, profile["white_threshold"])
    # 低于下限时，四边形完全不是白色目标；高于下限但低于
    # 名义要求时只扣分，因为反光和不均匀光照造成的覆盖率波动
    # 大于模型预测。
    if white_ratio < MIN_WHITE_RATIO_FLOOR:
        bump_diagnostic(diagnostics, "white_reject")
        return None
    if white_ratio < min_white_ratio:
        bump_diagnostic(diagnostics, "white_low")

    inner_edge_score = sample_inner_edge_score(
        img, corners, profile["white_threshold"]
    )
    dark_border_ratio = inner_edge_score / 12.0
    if inner_edge_score < MIN_INNER_EDGE_SCORE:
        bump_diagnostic(diagnostics, "dark_border_low")

    center_x, center_y = perspective_center_of_corners(corners)
    is_inner = inner_edge_score >= MIN_INNER_EDGE_SCORE
    distance_metrics = calculate_distance_metrics(
        corners, width, height, is_inner
    )
    distance_consistency = distance_metrics["distance_consistency"]

    absolute_quality = (0.4 + 0.6 * min(1.0, white_ratio))
    absolute_quality *= 0.75 + 0.25 * min(
        1.0, white_ratio / max(MIN_WHITE_RATIO_FLOOR, min_white_ratio)
    )
    absolute_quality *= 0.4 + 0.6 * min(1.0, rectangularity)
    absolute_quality *= 0.65 + 0.35 * distance_consistency
    absolute_quality *= 0.55 + 0.45 * dark_border_ratio
    score = area * absolute_quality

    return {
        "x": x,
        "y": y,
        "w": width,
        "h": height,
        "cx": center_x,
        "cy": center_y,
        "area": area,
        "white": white_ratio,
        "dark_border": dark_border_ratio,
        "inner_edge_score": inner_edge_score,
        "rect": rectangularity,
        "distance_m": distance_metrics["distance_m"],
        "distance_width_m": distance_metrics["distance_width_m"],
        "distance_height_m": distance_metrics["distance_height_m"],
        "distance_consistency": distance_consistency,
        "base_score": score,
        "score": score,
        "corners": corners,
        "source": source,
        "layer": "inner" if is_inner else "unknown",
        "alternate_layer": False,
        "inner": is_inner,
    }


def mark_nested_candidates(candidates):
    for index, candidate in enumerate(candidates):
        for other in candidates:
            if candidate is other:
                continue

            if other["area"] < candidate["area"] * 1.15:
                continue

            center_distance_x = abs(candidate["cx"] - other["cx"])
            center_distance_y = abs(candidate["cy"] - other["cy"])
            if (
                center_distance_x < other["w"] * 0.2
                and center_distance_y < other["h"] * 0.2
            ):
                candidate["inner"] = True
                candidate["layer"] = "inner"
                if other["layer"] == "unknown":
                    other["layer"] = "outer"
                refresh_candidate_distance(candidate)
                break


def candidate_in_distance_range(candidate):
    return (
        MIN_VALID_DISTANCE_M
        <= candidate["distance_m"]
        <= MAX_VALID_DISTANCE_M
    )


def candidate_center_in_roi(candidate, roi):
    if roi is None:
        return True

    return (
        roi[0] <= candidate["cx"] <= roi[0] + roi[2]
        and roi[1] <= candidate["cy"] <= roi[1] + roi[3]
    )


def center_distance(candidate_a, candidate_b):
    dx = candidate_a["cx"] - candidate_b["cx"]
    dy = candidate_a["cy"] - candidate_b["cy"]
    return math.sqrt(dx * dx + dy * dy)


def tracking_gate_limits(reference):
    near_target = (
        reference is not None
        and max(reference["w"], reference["h"]) >= NEAR_GEOMETRY_MIN_LONG_PX
    )
    if near_target:
        return (
            NEAR_TRACK_AREA_RATIO_MIN,
            NEAR_TRACK_AREA_RATIO_MAX,
            NEAR_TRACK_AXIS_RATIO_MIN,
            NEAR_TRACK_AXIS_RATIO_MAX,
            NEAR_TRACK_CENTER_RADIUS_FACTOR,
        )
    return (
        TRACK_AREA_RATIO_MIN,
        TRACK_AREA_RATIO_MAX,
        TRACK_AXIS_RATIO_MIN,
        TRACK_AXIS_RATIO_MAX,
        TRACK_CENTER_RADIUS_FACTOR,
    )


def set_best_observed_diagnostics(candidates, diagnostics):
    if diagnostics is None:
        return

    if not candidates:
        diagnostics["candidate_source"] = "none"
        diagnostics["best_distance_cm"] = 0.0
        diagnostics["lost_reason"] = "no_candidate"
        return

    observed = None
    for candidate in candidates:
        if observed is None or candidate["base_score"] > observed["base_score"]:
            observed = candidate

    diagnostics["candidate_source"] = observed["source"]
    diagnostics["best_distance_cm"] = observed["distance_m"] * 100.0


def select_best_candidate(candidates, state, last, diagnostics=None, roi=None):
    mark_nested_candidates(candidates)
    set_best_observed_diagnostics(candidates, diagnostics)

    valid_distance_candidates = []
    for candidate in candidates:
        candidate["score"] = candidate["base_score"]

        if not candidate_in_distance_range(candidate):
            bump_diagnostic(diagnostics, "distance_reject")
            continue

        valid_distance_candidates.append(candidate)

    if not valid_distance_candidates:
        if diagnostics is not None and candidates:
            diagnostics["lost_reason"] = "distance"
        return None

    pool = []
    for candidate in valid_distance_candidates:
        if candidate["inner"]:
            candidate["score"] *= INNER_CANDIDATE_SCORE_FACTOR
        pool.append(candidate)
    scored_candidates = []

    if state in ("TRACK", "RECAPTURE_ROI"):
        strict_candidates = []
        alternate_candidates = []
        area_min, area_max, axis_min, axis_max, center_factor = \
            tracking_gate_limits(last)

        for candidate in pool:
            candidate["alternate_layer"] = False

            if not candidate_center_in_roi(candidate, roi):
                bump_diagnostic(diagnostics, "roi_reject")
                continue

            if last is None:
                strict_candidates.append(candidate)
                continue

            # 一旦已经锁定内框，不允许因为远处少检到一帧就立即跳到外框。
            # 内框连续丢失达到状态机重捕获阈值后，才会重新自由选层。
            if last["layer"] == "inner" and not candidate["inner"]:
                bump_diagnostic(diagnostics, "inner_hold_reject")
                continue

            max_center_distance = max(
                25.0, last["w"] * center_factor
            )
            alternate_center_distance = max(
                30.0, last["w"] * max(1.00, center_factor)
            )
            target_center_distance = center_distance(candidate, last)
            if target_center_distance > alternate_center_distance:
                bump_diagnostic(diagnostics, "center_reject")
                continue

            area_ratio = candidate["area"] / last["area"]
            width_ratio = candidate["w"] / max(1.0, last["w"])
            height_ratio = candidate["h"] / max(1.0, last["h"])
            layer_mismatch = (
                last["layer"] != "unknown"
                and candidate["layer"] != "unknown"
                and candidate["layer"] != last["layer"]
            )
            strict_size = (
                area_min <= area_ratio <= area_max
                and axis_min <= width_ratio <= axis_max
                and axis_min <= height_ratio <= axis_max
            )

            if not layer_mismatch and strict_size:
                center_quality = 1.0 - 0.35 * (
                    target_center_distance / max_center_distance
                )
                size_error = abs(area_ratio - 1.0)
                size_error += 0.5 * abs(width_ratio - 1.0)
                size_error += 0.5 * abs(height_ratio - 1.0)
                size_quality = 1.0 / (1.0 + size_error)
                candidate["score"] = (
                    candidate["base_score"]
                    * max(0.35, center_quality)
                    * size_quality
                )
                strict_candidates.append(candidate)
                continue

            alternate_size = (
                LAYER_ALTERNATE_AREA_RATIO_MIN
                <= area_ratio
                <= LAYER_ALTERNATE_AREA_RATIO_MAX
                and LAYER_ALTERNATE_AXIS_RATIO_MIN
                <= width_ratio
                <= LAYER_ALTERNATE_AXIS_RATIO_MAX
                and LAYER_ALTERNATE_AXIS_RATIO_MIN
                <= height_ratio
                <= LAYER_ALTERNATE_AXIS_RATIO_MAX
            )
            if alternate_size:
                candidate["alternate_layer"] = True
                candidate["score"] = (
                    candidate["base_score"] * LAYER_SWITCH_SCORE_FACTOR
                )
                alternate_candidates.append(candidate)
                bump_diagnostic(diagnostics, "alternate_count")
            elif layer_mismatch:
                bump_diagnostic(diagnostics, "layer_reject")
            else:
                bump_diagnostic(diagnostics, "size_reject")

        inner_alternates = [
            candidate
            for candidate in alternate_candidates
            if candidate["inner"]
        ]
        if inner_alternates:
            scored_candidates = inner_alternates
        elif strict_candidates:
            scored_candidates = strict_candidates
        else:
            scored_candidates = alternate_candidates

        if not scored_candidates:
            if diagnostics is not None:
                if roi is not None and diagnostics.get("roi_reject", 0) > 0:
                    diagnostics["lost_reason"] = "roi"
                elif diagnostics.get("alternate_count", 0) > 0:
                    diagnostics["lost_reason"] = "layer"
                elif diagnostics.get("layer_reject", 0) > 0:
                    diagnostics["lost_reason"] = "layer"
                elif diagnostics.get("inner_hold_reject", 0) > 0:
                    diagnostics["lost_reason"] = "inner_hold"
                elif diagnostics.get("size_reject", 0) > 0:
                    diagnostics["lost_reason"] = "size"
                elif diagnostics.get("center_reject", 0) > 0:
                    diagnostics["lost_reason"] = "center"
                else:
                    diagnostics["lost_reason"] = "continuity"
            return None
    else:
        scored_candidates = pool

    best = None
    for candidate in scored_candidates:
        candidate_is_inner = candidate["inner"]
        best_is_inner = best is not None and best["inner"]
        if (
            best is None
            or (candidate_is_inner and not best_is_inner)
            or (
                candidate_is_inner == best_is_inner
                and candidate["score"] > best["score"]
            )
        ):
            best = candidate

    if best is not None and diagnostics is not None:
        diagnostics["candidate_source"] = best["source"]
        diagnostics["best_distance_cm"] = best["distance_m"] * 100.0

    return best


def _vec_dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _vec_add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _vec_sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _vec_scale(a, scale):
    return (a[0] * scale, a[1] * scale, a[2] * scale)


def _vec_cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _vec_norm(a):
    return math.sqrt(_vec_dot(a, a))


def _vec_unit(a):
    length = _vec_norm(a)
    if length < 1e-10:
        raise ValueError("degenerate vector")
    return _vec_scale(a, 1.0 / length)


def _solve_linear(matrix, rhs):
    """Small Gaussian elimination used by the 8x8 target homography."""
    count = len(rhs)
    rows = [list(matrix[i]) + [rhs[i]] for i in range(count)]
    for column in range(count):
        pivot = column
        for row in range(column + 1, count):
            if abs(rows[row][column]) > abs(rows[pivot][column]):
                pivot = row
        if abs(rows[pivot][column]) < 1e-12:
            raise ValueError("singular homography")
        rows[column], rows[pivot] = rows[pivot], rows[column]
        divisor = rows[column][column]
        for index in range(column, count + 1):
            rows[column][index] /= divisor
        for row in range(count):
            if row == column:
                continue
            factor = rows[row][column]
            for index in range(column, count + 1):
                rows[row][index] -= factor * rows[column][index]
    return tuple(rows[index][count] for index in range(count))


def _homography(source, destination):
    matrix = []
    rhs = []
    for index in range(4):
        x, y = source[index]
        u, v = destination[index]
        matrix.append((x, y, 1.0, 0.0, 0.0, 0.0, -u * x, -u * y))
        rhs.append(u)
        matrix.append((0.0, 0.0, 0.0, x, y, 1.0, -v * x, -v * y))
        rhs.append(v)
    return _solve_linear(matrix, rhs) + (1.0,)


def _transform_homography(matrix, point):
    x, y = point
    denominator = matrix[6] * x + matrix[7] * y + matrix[8]
    if abs(denominator) < 1e-10:
        raise ValueError("point at infinity")
    return (
        (matrix[0] * x + matrix[1] * y + matrix[2]) / denominator,
        (matrix[3] * x + matrix[4] * y + matrix[5]) / denominator,
    )


def _geometry_order_quad(points):
    if len(points) != 4:
        raise ValueError("four corners required")
    center_x, center_y = center_of_corners(points)
    ordered = sorted(
        [(float(p[0]), float(p[1])) for p in points],
        key=lambda p: math.atan2(p[1] - center_y, p[0] - center_x),
    )
    start = min(
        range(4),
        key=lambda index: ordered[index][0] + ordered[index][1],
    )
    ordered = ordered[start:] + ordered[:start]
    signs = []
    for index in range(4):
        a = ordered[index]
        b = ordered[(index + 1) % 4]
        c = ordered[(index + 2) % 4]
        signs.append(
            (b[0] - a[0]) * (c[1] - b[1]) -
            (b[1] - a[1]) * (c[0] - b[0])
        )
    if min(signs) <= 1e-5:
        raise ValueError("non-convex quad")
    return tuple(ordered)


class PoseCamera(object):
    def __init__(self, width, height, fx, fy, cx, cy, distortion):
        if fx <= 0.0 or fy <= 0.0 or len(distortion) != 5:
            raise ValueError("invalid camera calibration")
        self.width = width
        self.height = height
        self.fx = float(fx)
        self.fy = float(fy)
        self.cx = float(cx)
        self.cy = float(cy)
        self.distortion = tuple(float(value) for value in distortion)

    def normalized(self, pixel):
        xd = (pixel[0] - self.cx) / self.fx
        yd = (pixel[1] - self.cy) / self.fy
        x, y = xd, yd
        k1, k2, p1, p2, k3 = self.distortion
        for _ in range(12):
            r2 = x * x + y * y
            radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
            if abs(radial) < 1e-8:
                raise ValueError("invalid distortion")
            x = (xd - 2.0 * p1 * x * y - p2 * (r2 + 2.0 * x * x)) / radial
            y = (yd - p1 * (r2 + 2.0 * y * y) - 2.0 * p2 * x * y) / radial
        projected = self.project((x, y, 1.0))
        error_x = projected[0] - pixel[0]
        error_y = projected[1] - pixel[1]
        if error_x * error_x + error_y * error_y > 0.0625:
            raise ValueError("distortion did not converge")
        return x, y

    def project(self, point):
        if point[2] <= 0.0:
            raise ValueError("point behind camera")
        x = point[0] / point[2]
        y = point[1] / point[2]
        r2 = x * x + y * y
        k1, k2, p1, p2, k3 = self.distortion
        radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
        return (
            self.fx * (
                x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
            ) + self.cx,
            self.fy * (
                y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
            ) + self.cy,
        )


class TargetPlanePose(object):
    def __init__(self, r1, r2, translation):
        self.r1 = r1
        self.r2 = r2
        self.translation = translation
        self.normal = _vec_unit(_vec_cross(r1, r2))

    def camera_point(self, plane_point):
        return _vec_add(
            self.translation,
            _vec_add(
                _vec_scale(self.r1, plane_point[0]),
                _vec_scale(self.r2, plane_point[1]),
            ),
        )

    def plane_point(self, camera_point):
        relative = _vec_sub(camera_point, self.translation)
        return (
            _vec_dot(relative, self.r1),
            _vec_dot(relative, self.r2),
        )

    def intersection(self, origin, direction):
        denominator = _vec_dot(self.normal, direction)
        if abs(denominator) < 1e-8:
            raise ValueError("ray parallel to target")
        distance = (
            _vec_dot(self.normal, _vec_sub(self.translation, origin)) /
            denominator
        )
        if distance <= 0.0:
            raise ValueError("intersection behind ray")
        return _vec_add(origin, _vec_scale(direction, distance))


def _rotate_axis_angle(axis_angle, vector):
    angle = _vec_norm(axis_angle)
    if angle < 1e-12:
        return _vec_add(vector, _vec_cross(axis_angle, vector))
    axis = _vec_scale(axis_angle, 1.0 / angle)
    cosine = math.cos(angle)
    sine = math.sin(angle)
    return _vec_add(
        _vec_add(
            _vec_scale(vector, cosine),
            _vec_scale(_vec_cross(axis, vector), sine),
        ),
        _vec_scale(axis, _vec_dot(axis, vector) * (1.0 - cosine)),
    )


def _pose_with_delta(pose, delta):
    rotation = delta[:3]
    translation_delta = delta[3:]
    return TargetPlanePose(
        _rotate_axis_angle(rotation, pose.r1),
        _rotate_axis_angle(rotation, pose.r2),
        _vec_add(pose.translation, translation_delta),
    )


def _pose_normalized_residuals(pose, plane, normalized, fx, fy):
    residuals = []
    for index in range(4):
        plane_point = plane[index]
        normalized_point = normalized[index]
        camera_point = pose.camera_point(plane_point)
        if camera_point[2] <= 0.0:
            raise ValueError("point behind camera")
        residuals.append(
            fx * (
                camera_point[0] / camera_point[2] -
                normalized_point[0]
            )
        )
        residuals.append(
            fy * (
                camera_point[1] / camera_point[2] -
                normalized_point[1]
            )
        )
    return residuals


def _refine_target_pose(pose, plane, normalized, fx, fy, iterations):
    """Reference-project Gauss-Newton refinement in undistorted coordinates."""
    try:
        residuals = _pose_normalized_residuals(
            pose, plane, normalized, fx, fy
        )
    except ValueError:
        return pose
    cost = sum(value * value for value in residuals)

    for _ in range(iterations):
        jtj = [[0.0] * 6 for _ in range(6)]
        jtr = [0.0] * 6
        for index in range(4):
            plane_x, plane_y = plane[index]
            rotation_point = _vec_add(
                _vec_scale(pose.r1, plane_x),
                _vec_scale(pose.r2, plane_y),
            )
            camera_point = _vec_add(rotation_point, pose.translation)
            x_value, y_value, z_value = camera_point
            inverse_z = 1.0 / z_value
            ax = inverse_z
            az = -x_value * inverse_z * inverse_z
            by = inverse_z
            bz = -y_value * inverse_z * inverse_z

            ju = (
                fx * az * rotation_point[1],
                fx * (ax * rotation_point[2] - az * rotation_point[0]),
                -fx * ax * rotation_point[1],
                fx * ax,
                0.0,
                fx * az,
            )
            jv = (
                fy * (bz * rotation_point[1] - by * rotation_point[2]),
                -fy * bz * rotation_point[0],
                fy * by * rotation_point[0],
                0.0,
                fy * by,
                fy * bz,
            )
            for row, residual in (
                (ju, residuals[index * 2]),
                (jv, residuals[index * 2 + 1]),
            ):
                for row_index in range(6):
                    jtr[row_index] += row[row_index] * residual
                    for column_index in range(row_index, 6):
                        jtj[row_index][column_index] += (
                            row[row_index] * row[column_index]
                        )

        for row_index in range(6):
            for column_index in range(row_index):
                jtj[row_index][column_index] = jtj[column_index][row_index]

        improved = False
        damping = 0.0
        for _attempt in range(4):
            system = []
            for row_index in range(6):
                row = []
                for column_index in range(6):
                    value = jtj[row_index][column_index]
                    if row_index == column_index:
                        value += damping * jtj[row_index][row_index]
                    row.append(value)
                system.append(row)
            try:
                delta = _solve_linear(
                    system,
                    [-value for value in jtr],
                )
                candidate = _pose_with_delta(pose, delta)
                candidate_residuals = _pose_normalized_residuals(
                    candidate, plane, normalized, fx, fy
                )
            except ValueError:
                damping = damping * 10.0 if damping else 1e-3
                continue
            candidate_cost = sum(
                value * value for value in candidate_residuals
            )
            if candidate_cost < cost:
                converged = candidate_cost > cost * 0.999
                pose = candidate
                residuals = candidate_residuals
                cost = candidate_cost
                improved = True
                break
            damping = damping * 10.0 if damping else 1e-3
        if not improved or converged or cost < 1e-6:
            break
    return pose


def _estimate_target_pose(corners, camera, width_mm, height_mm):
    ordered = _geometry_order_quad(corners)
    plane = (
        (0.0, 0.0),
        (width_mm, 0.0),
        (width_mm, height_mm),
        (0.0, height_mm),
    )
    normalized = [camera.normalized(point) for point in ordered]
    matrix = _homography(plane, normalized)
    column1 = (matrix[0], matrix[3], matrix[6])
    column2 = (matrix[1], matrix[4], matrix[7])
    column3 = (matrix[2], matrix[5], matrix[8])
    norm1 = _vec_norm(column1)
    norm2 = _vec_norm(column2)
    if min(norm1, norm2) < 1e-10:
        raise ValueError("degenerate target pose")
    if abs(norm1 - norm2) / max(norm1, norm2) > 0.30:
        raise ValueError("inconsistent target dimensions")
    factor = 2.0 / (norm1 + norm2)
    if column3[2] < 0.0:
        factor = -factor
    r1 = _vec_unit(_vec_scale(column1, factor))
    raw2 = _vec_scale(column2, factor)
    r2 = _vec_unit(_vec_sub(raw2, _vec_scale(r1, _vec_dot(r1, raw2))))
    pose = TargetPlanePose(r1, r2, _vec_scale(column3, factor))
    residual = 0.0
    for plane_point, image_point in zip(plane, ordered):
        projected = camera.project(pose.camera_point(plane_point))
        dx = projected[0] - image_point[0]
        dy = projected[1] - image_point[1]
        residual = max(residual, math.sqrt(dx * dx + dy * dy))
    diagonal = max(
        math.sqrt(
            (ordered[0][0] - ordered[2][0]) ** 2 +
            (ordered[0][1] - ordered[2][1]) ** 2
        ),
        math.sqrt(
            (ordered[1][0] - ordered[3][0]) ** 2 +
            (ordered[1][1] - ordered[3][1]) ** 2
        ),
    )
    refined = False
    if residual > GEOMETRY_REFINE_TRIGGER_PX:
        pose = _refine_target_pose(
            pose,
            plane,
            normalized,
            camera.fx,
            camera.fy,
            GEOMETRY_REFINE_ITERATIONS,
        )
        residual = 0.0
        for plane_point, image_point in zip(plane, ordered):
            projected = camera.project(pose.camera_point(plane_point))
            dx = projected[0] - image_point[0]
            dy = projected[1] - image_point[1]
            residual = max(residual, math.sqrt(dx * dx + dy * dy))
        refined = True
    gate = min(
        GEOMETRY_MAX_REPROJECTION_CAP_PX,
        max(
            GEOMETRY_MAX_REPROJECTION_PX,
            GEOMETRY_REPROJECTION_FRACTION * diagonal,
        ),
    )
    if residual > gate:
        raise ValueError("pose residual {:.1f}px".format(residual))
    return pose, residual, ordered, refined


class TargetRangeEstimator(object):
    """Reference-style planar pose range without enabling laser geometry aim."""

    def __init__(self):
        self.camera, _origin, _direction = _load_calibration()

    def solve(self, target):
        corners = target.get("corners")
        if corners is None or len(corners) != 4:
            raise ValueError("target has no four corners")

        if bool(target.get("inner")):
            width_mm = (
                TARGET_OUTER_WIDTH_M - 2.0 * BLACK_BORDER_WIDTH_M
            ) * 1000.0
            height_mm = (
                TARGET_OUTER_HEIGHT_M - 2.0 * BLACK_BORDER_WIDTH_M
            ) * 1000.0
        else:
            width_mm = TARGET_OUTER_WIDTH_M * 1000.0
            height_mm = TARGET_OUTER_HEIGHT_M * 1000.0

        pose, residual, _ordered, pose_refined = _estimate_target_pose(
            corners,
            self.camera,
            width_mm,
            height_mm,
        )
        center_camera = pose.camera_point(
            (width_mm * 0.5, height_mm * 0.5)
        )
        raw_range_m = _vec_norm(center_camera) / 1000.0
        depth_m = center_camera[2] / 1000.0
        if not (
            MIN_VALID_DISTANCE_M <= raw_range_m <= MAX_VALID_DISTANCE_M
        ):
            raise ValueError("pose range out of range")
        range_m = (
            POSE_RANGE_CAL_SCALE * raw_range_m +
            POSE_RANGE_CAL_OFFSET_M
        )
        if not (
            MIN_VALID_DISTANCE_M <= range_m <= MAX_VALID_DISTANCE_M
        ):
            raise ValueError("calibrated pose range out of range")
        return {
            "raw_range_m": raw_range_m,
            "range_m": range_m,
            "depth_m": depth_m,
            "reprojection_px": residual,
            "pose_refined": bool(pose_refined),
        }


def update_target_pose_range(target, estimator, diagnostics=None):
    if target is None or estimator is None:
        return False

    try:
        solution = estimator.solve(target)
    except Exception as exc:
        target["distance_m"] = 0.0
        if diagnostics is not None:
            diagnostics["pose_range_reject"] = str(exc)
            diagnostics["distance_source"] = 0
        return False

    target["distance_side_m"] = target.get("distance_m", 0.0)
    target["distance_m"] = solution["range_m"]
    target["distance_pose_raw_m"] = solution["raw_range_m"]
    target["pose_depth_m"] = solution["depth_m"]
    target["pose_range_m"] = solution["range_m"]
    target["pose_reprojection_px"] = solution["reprojection_px"]
    target["pose_range_refined"] = 1 if solution["pose_refined"] else 0
    if diagnostics is not None:
        diagnostics["distance_source"] = 1
        diagnostics["pose_range_cm"] = solution["range_m"] * 100.0
        diagnostics["pose_depth_cm"] = solution["depth_m"] * 100.0
        diagnostics["pose_reprojection_px"] = solution["reprojection_px"]
        diagnostics["pose_range_refined"] = (
            1 if solution["pose_refined"] else 0
        )
    return True


def _aim_solution(pose, laser_origin, laser_direction, target_mm):
    direction = _vec_unit(laser_direction)
    hit = pose.intersection(laser_origin, direction)
    hit_mm = pose.plane_point(hit)
    target_camera = pose.camera_point(target_mm)
    desired = _vec_sub(target_camera, laser_origin)
    if desired[2] <= 0.0 or direction[2] <= 0.0:
        raise ValueError("target or laser behind camera")
    yaw = (
        math.atan2(desired[0], desired[2]) -
        math.atan2(direction[0], direction[2])
    )
    pitch = (
        math.atan2(
            desired[1],
            math.sqrt(desired[0] * desired[0] + desired[2] * desired[2]),
        ) -
        math.atan2(
            direction[1],
            math.sqrt(
                direction[0] * direction[0] +
                direction[2] * direction[2]
            ),
        )
    )
    return {
        "yaw_deg": math.degrees(yaw),
        "pitch_deg": math.degrees(pitch),
        "hit_mm": hit_mm,
        "target_mm": target_mm,
        "error_mm": (target_mm[0] - hit_mm[0], target_mm[1] - hit_mm[1]),
        "depth_mm": target_camera[2],
    }


def _geometry_reject_code(message):
    message = str(message)
    if "pose residual" in message:
        return 4
    if (
        "inconsistent target dimensions" in message
        or "degenerate target pose" in message
        or "singular homography" in message
        or "ray parallel" in message
        or "intersection behind" in message
        or "point behind camera" in message
    ):
        return 5
    if "distortion" in message:
        return 6
    if "tilt" in message:
        return 7
    if "depth" in message:
        return 8
    if "angular error" in message or "target or laser behind" in message:
        return 9
    if "four corners" in message or "non-convex" in message:
        return 10
    return 3


def _load_calibration():
    global CALIBRATION_PROFILE
    global ACTIVE_CAMERA_CALIBRATION
    global POSE_RANGE_CAL_SCALE
    global POSE_RANGE_CAL_OFFSET_M
    camera_values = CAMERA_CALIBRATION
    origin = LASER_ORIGIN_MM
    direction = _vec_unit(LASER_DIRECTION)
    if USE_CAMERA_JSON_CALIBRATION or USE_LASER_JSON_CALIBRATION:
        try:
            with open(CALIBRATION_JSON_PATH, "r") as stream:
                data = json.load(stream)
            camera = data["camera"]
            laser = data.get("laser", {})
            if USE_CAMERA_JSON_CALIBRATION:
                if camera.get("schema") != TARGET_CALIBRATION_SCHEMA:
                    raise ValueError("camera calibration schema mismatch")
                if camera.get("calibrated") is not True:
                    raise ValueError("camera not calibrated")
                if (camera.get("width"), camera.get("height")) != (
                    FRAME_WIDTH, FRAME_HEIGHT
                ):
                    raise ValueError("calibration resolution mismatch")
                calibration_values = (
                    float(camera["fx"]),
                    float(camera["fy"]),
                    float(camera["cx"]),
                    float(camera["cy"]),
                )
                if not all(math.isfinite(value) for value in calibration_values):
                    raise ValueError("camera calibration contains non-finite values")
                if calibration_values[0] <= 0.0 or calibration_values[1] <= 0.0:
                    raise ValueError("camera focal length must be positive")
                if not (
                    0.0 <= calibration_values[2] < FRAME_WIDTH
                    and 0.0 <= calibration_values[3] < FRAME_HEIGHT
                ):
                    raise ValueError("camera principal point is outside frame")
                distortion = tuple(
                    float(value)
                    for value in camera.get("distortion", ())
                )
                if len(distortion) != 5:
                    raise ValueError("distortion must contain five values")
                if not all(math.isfinite(value) for value in distortion):
                    raise ValueError("distortion contains non-finite values")
                if int(camera.get("image_count", 0)) != 3:
                    raise ValueError(
                        "target calibration requires three images"
                    )
                range_calibration = data.get("range_calibration", {})
                if range_calibration.get("schema") != \
                        TARGET_RANGE_CALIBRATION_SCHEMA:
                    raise ValueError("range calibration schema mismatch")
                if range_calibration.get("calibrated") is not True:
                    raise ValueError("range calibration is incomplete")
                range_scale = float(
                    range_calibration.get("scale", float("nan"))
                )
                range_offset = float(
                    range_calibration.get("offset_m", float("nan"))
                )
                range_max_error = float(
                    range_calibration.get("max_error_m", float("inf"))
                )
                if (
                    not math.isfinite(range_scale)
                    or not math.isfinite(range_offset)
                    or not math.isfinite(range_max_error)
                    or range_scale <= 0.0
                    or range_max_error > 0.03
                ):
                    raise ValueError("range calibration is invalid")
                POSE_RANGE_CAL_SCALE = range_scale
                POSE_RANGE_CAL_OFFSET_M = range_offset
                camera_values = {
                    "fx": calibration_values[0],
                    "fy": calibration_values[1],
                    "cx": calibration_values[2],
                    "cy": calibration_values[3],
                    "distortion": distortion,
                }
                CALIBRATION_PROFILE = str(
                    camera.get("profile", "maixcam2-intrinsics")
                )
            if (
                USE_LASER_JSON_CALIBRATION
                and laser.get("calibrated") is True
            ):
                origin = tuple(float(value) for value in laser["origin_mm"])
                direction = _vec_unit(tuple(
                    float(value) for value in laser["direction"]
                ))
            print(
                "[GEOM] calibration.json loaded: {} method={}{} "
                "fx={:.3f} fy={:.3f}".format(
                    CALIBRATION_PROFILE,
                    camera.get(
                        "calibration_method",
                        "three_distance_frontal_target",
                    ),
                    " range_scale={:.4f} offset={:.4f}m".format(
                        POSE_RANGE_CAL_SCALE,
                        POSE_RANGE_CAL_OFFSET_M,
                    ),
                    camera_values["fx"],
                    camera_values["fy"],
                )
            )
        except FileNotFoundError:
            print(
                "[GEOM] calibration.json not found; "
                "using K230 placeholder"
            )
        except Exception as exc:
            print("[GEOM] calibration fallback:", exc)
    ACTIVE_CAMERA_CALIBRATION = camera_values
    camera = PoseCamera(
        FRAME_WIDTH,
        FRAME_HEIGHT,
        camera_values["fx"],
        camera_values["fy"],
        camera_values["cx"],
        camera_values["cy"],
        camera_values["distortion"],
    )
    print(
        "[GEOM] laser origin=%s direction=%s" % (origin, direction)
    )
    return camera, origin, direction


def _find_laser_spot(
    gray,
    corners,
    width_mm,
    height_mm,
    inset_mm,
    search_center=None,
    search_radius_px=None,
    min_peak=None,
    min_contrast=None,
    core_drop=None,
):
    if np is None:
        return None, "spot_disabled"
    if min_peak is None:
        min_peak = SPOT_MIN_PEAK
    if min_contrast is None:
        min_contrast = SPOT_MIN_CONTRAST
    if core_drop is None:
        core_drop = SPOT_CORE_DROP
    if hasattr(gray, "to_numpy_ref"):
        gray = gray.to_numpy_ref()
    height = gray.shape[0]
    width = gray.shape[1]
    to_image = _homography(
        ((0.0, 0.0), (width_mm, 0.0),
         (width_mm, height_mm), (0.0, height_mm)),
        corners,
    )
    x_min = inset_mm
    y_min = inset_mm
    x_max = width_mm - inset_mm
    y_max = height_mm - inset_mm
    quad = [
        _transform_homography(to_image, point)
        for point in (
            (x_min, y_min), (x_max, y_min),
            (x_max, y_max), (x_min, y_max),
        )
    ]
    x0 = max(0, int(min(point[0] for point in quad)) + 1)
    x1 = min(width, int(max(point[0] for point in quad)))
    y0 = max(0, int(min(point[1] for point in quad)) + 1)
    y1 = min(height, int(max(point[1] for point in quad)))
    if (
        search_center is not None
        and search_radius_px is not None
        and search_radius_px > 0
    ):
        center_x = int(round(search_center[0]))
        center_y = int(round(search_center[1]))
        radius = int(search_radius_px)
        x0 = max(x0, center_x - radius)
        x1 = min(x1, center_x + radius + 1)
        y0 = max(y0, center_y - radius)
        y1 = min(y1, center_y + radius + 1)
    if x1 - x0 < 8 or y1 - y0 < 8:
        return None, "spot_roi_small"

    roi = gray[y0:y1, x0:x1]
    peak_index = int(np.argmax(roi))
    peak_y = peak_index // (x1 - x0)
    peak_x = peak_index % (x1 - x0)
    peak = float(roi[peak_y, peak_x])
    if peak < min_peak or peak - float(np.mean(roi)) < min_contrast:
        return None, "spot_dim"

    radius = SPOT_WINDOW_PX
    wy0 = max(0, peak_y - radius)
    wy1 = min(y1 - y0, peak_y + radius + 1)
    wx0 = max(0, peak_x - radius)
    wx1 = min(x1 - x0, peak_x + radius + 1)
    core = np.clip(
        np.array(
            roi[wy0:wy1, wx0:wx1],
            dtype=np.float32,
        ) - (peak - core_drop),
        0,
        255,
    )
    strongest = float(np.max(core))
    border = max(
        float(np.max(core[0, :])),
        float(np.max(core[-1, :])),
        float(np.max(core[:, 0])),
        float(np.max(core[:, -1])),
    )
    if strongest <= 0.0 or border > SPOT_BORDER_FRACTION * strongest:
        return None, "spot_too_large"
    rows = np.sum(core, axis=1)
    columns = np.sum(core, axis=0)
    total = float(np.sum(rows))
    if total <= 0.0:
        return None, "spot_empty"
    center_y = 0.0
    center_x = 0.0
    for index in range(len(rows)):
        center_y += index * float(rows[index])
    for index in range(len(columns)):
        center_x += index * float(columns[index])
    return (
        (
            x0 + wx0 + center_x / total,
            y0 + wy0 + center_y / total,
        ),
        "spot_ok",
    )


def _live_blob_value(blob, name, index):
    method = getattr(blob, name, None)
    if method is not None:
        return int(method())
    return int(blob[index])


def _live_blob_info(blob):
    width = _live_blob_value(blob, "w", 2)
    height = _live_blob_value(blob, "h", 3)
    pixels = _live_blob_value(blob, "pixels", 4)
    area = width * height
    return {
        "x": _live_blob_value(blob, "x", 0),
        "y": _live_blob_value(blob, "y", 1),
        "w": width,
        "h": height,
        "cx": _live_blob_value(blob, "cx", 5),
        "cy": _live_blob_value(blob, "cy", 6),
        "pixels": pixels,
        "density": pixels / float(area) if area > 0 else 0.0,
    }


def _point_in_convex_quad(point, corners):
    if len(corners) != 4:
        return False
    positive = 0
    negative = 0
    for index in range(4):
        ax, ay = corners[index]
        bx, by = corners[(index + 1) % 4]
        cross = (
            (bx - ax) * (point[1] - ay) -
            (by - ay) * (point[0] - ax)
        )
        if cross > 0:
            positive += 1
        elif cross < 0:
            negative += 1
    return positive == 4 or negative == 4


def _inset_convex_quad(corners, fraction):
    fraction = max(0.0, min(0.45, float(fraction)))
    center_x = sum(point[0] for point in corners) / len(corners)
    center_y = sum(point[1] for point in corners) / len(corners)
    scale = 1.0 - fraction
    return tuple(
        (
            center_x + (point[0] - center_x) * scale,
            center_y + (point[1] - center_y) * scale,
        )
        for point in corners
    )


def _distance_between(first, second):
    delta_x = first[0] - second[0]
    delta_y = first[1] - second[1]
    return math.sqrt(delta_x * delta_x + delta_y * delta_y)


def _make_live_laser_roi(
    target,
    previous_center=None,
    allow_outside_target=False,
):
    corners = target.get("corners")
    if corners is None or len(corners) != 4:
        return None
    if previous_center is not None and allow_outside_target:
        radius = LIVE_LASER_RECOVERY_ROI_RADIUS_PX
        left = max(0, int(previous_center[0]) - radius)
        top = max(0, int(previous_center[1]) - radius)
        right = min(FRAME_WIDTH, int(previous_center[0]) + radius)
        bottom = min(FRAME_HEIGHT, int(previous_center[1]) + radius)
        if right <= left or bottom <= top:
            return None
        return (left, top, right - left, bottom - top)
    left = int(min(point[0] for point in corners)) - LIVE_LASER_ROI_MARGIN_PX
    top = int(min(point[1] for point in corners)) - LIVE_LASER_ROI_MARGIN_PX
    right = int(max(point[0] for point in corners)) + LIVE_LASER_ROI_MARGIN_PX
    bottom = int(max(point[1] for point in corners)) + LIVE_LASER_ROI_MARGIN_PX
    left = max(0, left)
    top = max(0, top)
    right = min(FRAME_WIDTH, right)
    bottom = min(FRAME_HEIGHT, bottom)
    if right <= left or bottom <= top:
        return None
    if previous_center is not None:
        track_radius = LIVE_LASER_TRACK_ROI_RADIUS_PX
        tracked_left = max(
            left,
            int(previous_center[0]) - track_radius,
        )
        tracked_top = max(
            top,
            int(previous_center[1]) - track_radius,
        )
        tracked_right = min(
            right,
            int(previous_center[0]) + track_radius,
        )
        tracked_bottom = min(
            bottom,
            int(previous_center[1]) + track_radius,
        )
        if tracked_right > tracked_left and tracked_bottom > tracked_top:
            left = tracked_left
            top = tracked_top
            right = tracked_right
            bottom = tracked_bottom
    return (left, top, right - left, bottom - top)


def _select_live_laser_spot(
    blobs,
    target_corners,
    previous_center=None,
    allow_outside_target=False,
):
    candidates = []
    last_reason = "none"
    target_area = abs(polygon_area(target_corners))
    safe_corners = _inset_convex_quad(
        target_corners,
        LIVE_LASER_TARGET_INSET_FRACTION,
    )
    for blob in blobs:
        if isinstance(blob, dict):
            item = dict(blob)
        else:
            item = _live_blob_info(blob)
        last_reason = "ok"
        if item["pixels"] < LIVE_LASER_MIN_PIXELS:
            last_reason = "pixels"
            continue
        if item["pixels"] > LIVE_LASER_MAX_PIXELS:
            last_reason = "pixels_max"
            continue
        if (
            target_area > 0.0
            and item["pixels"] >
            LIVE_LASER_MAX_AREA_FRACTION * target_area
        ):
            last_reason = "area_ratio"
            continue
        if (
            item["w"] <= 0 or item["h"] <= 0 or
            item["w"] > LIVE_LASER_MAX_BOX_SIDE or
            item["h"] > LIVE_LASER_MAX_BOX_SIDE
        ):
            last_reason = "size"
            continue
        if item["density"] < LIVE_LASER_MIN_DENSITY:
            last_reason = "density"
            continue
        aspect = item["w"] / float(item["h"])
        if (
            aspect < LIVE_LASER_ASPECT_RATIO_MIN or
            aspect > LIVE_LASER_ASPECT_RATIO_MAX
        ):
            last_reason = "aspect"
            continue
        if not allow_outside_target:
            if not _point_in_convex_quad(
                (item["cx"], item["cy"]),
                target_corners,
            ):
                last_reason = "outside"
                continue
            if not _point_in_convex_quad(
                (item["cx"], item["cy"]),
                safe_corners,
            ):
                last_reason = "border"
                continue

        if previous_center is not None:
            distance = _distance_between(
                (item["cx"], item["cy"]),
                previous_center,
            )
            if distance > LIVE_LASER_TRACK_GATE_PX:
                last_reason = "jump"
                continue
            proximity = 1.0 - distance / LIVE_LASER_TRACK_GATE_PX
        else:
            proximity = 0.5

        item["aspect"] = aspect
        size_score = min(item["pixels"] / 20.0, 1.0)
        brightness_score = max(
            0.0,
            min(
                1.0,
                (float(item.get("luma_peak", 250.0)) - 135.0) / 115.0,
            ),
        )
        density_score = max(
            0.0,
            min(1.0, float(item["density"]) / 0.75),
        )
        item["score"] = (
            size_score * 0.35 +
            brightness_score * 0.20 +
            density_score * 0.20 +
            proximity * 0.25
        )
        item["score_components"] = (
            size_score,
            brightness_score,
            density_score,
            proximity,
        )
        item["source"] = item.get("source", "laser_cluster")
        item["reason"] = "ok"
        candidates.append(item)

    if not candidates:
        return None, last_reason
    candidates.sort(
        key=lambda item: (item["score"], item["pixels"]),
        reverse=True,
    )
    return candidates[0], "ok"


def _laser_cluster_blobs_from_masks(
    mask,
    core_mask,
    offset_x,
    offset_y,
    merge_radius,
    luma_map=None,
):
    radius = max(1, int(merge_radius))
    kernel = cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE,
        (radius * 2 + 1, radius * 2 + 1),
    )
    connected = cv2.dilate(mask, kernel)
    count, labels, stats, _centroids = cv2.connectedComponentsWithStats(
        connected,
        connectivity=8,
    )
    blobs = []
    for index in range(1, count):
        left, top, width, height, _connected_pixels = [
            int(value) for value in stats[index]
        ]
        region_labels = labels[
            top:top + height,
            left:left + width,
        ]
        region_mask = mask[
            top:top + height,
            left:left + width,
        ]
        ys, xs = np.where((region_labels == index) & (region_mask > 0))
        pixels = len(xs)
        if pixels == 0:
            continue
        xs = xs + left
        ys = ys + top
        blob_left = int(np.min(xs))
        blob_top = int(np.min(ys))
        blob_right = int(np.max(xs))
        blob_bottom = int(np.max(ys))
        width = blob_right - blob_left + 1
        height = blob_bottom - blob_top + 1
        core_pixels = core_mask[ys, xs] > 0
        pink_pixels = mask[ys, xs] > 0
        if luma_map is not None:
            values = luma_map[ys, xs].astype(np.float32)
            luma_peak = float(np.max(values))
        else:
            luma_peak = 0.0
            values = np.ones(pixels, dtype=np.float32) * 150.0
        if np.any(core_pixels):
            center_pixels = core_pixels
            weights = np.maximum(values - 240.0, 1.0)
            source = "white_core"
        else:
            center_pixels = pink_pixels
            weights = np.maximum(values - 140.0, 1.0)
            source = "pink_cluster"
        center_xs = xs[center_pixels]
        center_ys = ys[center_pixels]
        center_weights = weights[center_pixels]
        total = float(np.sum(center_weights))
        if total <= 0.0:
            continue
        center_x = float(
            np.sum(center_xs * center_weights) / total
        )
        center_y = float(
            np.sum(center_ys * center_weights) / total
        )
        blobs.append({
            "x": blob_left + offset_x,
            "y": blob_top + offset_y,
            "w": width,
            "h": height,
            "pixels": pixels,
            "cx": center_x + offset_x,
            "cy": center_y + offset_y,
            "density": pixels / float(max(1, width * height)),
            "luma_peak": luma_peak,
            "core_pixels": int(np.count_nonzero(core_pixels)),
            "pink_pixels": int(np.count_nonzero(pink_pixels)),
            "source": source,
        })
    return blobs


def _find_live_laser_spot(
    bgr,
    target,
    previous_center=None,
    recovery=False,
):
    roi = _make_live_laser_roi(
        target,
        previous_center,
        allow_outside_target=recovery,
    )
    if roi is None:
        return None, "roi"
    x0, y0, roi_w, roi_h = roi
    try:
        roi_bgr = bgr[y0:y0 + roi_h, x0:x0 + roi_w]
        if roi_bgr.size == 0:
            return None, "roi"

        lab = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2LAB)
        l_min, l_max, a_min, a_max, b_min, b_max = \
            LIVE_LASER_PINK_LAB_THRESHOLD
        pink_lower = np.array([
            max(0, min(255, int(l_min))),
            max(0, min(255, int(a_min))),
            max(0, min(255, int(b_min))),
        ], dtype=np.uint8)
        pink_upper = np.array([
            max(0, min(255, int(l_max))),
            max(0, min(255, int(a_max))),
            max(0, min(255, int(b_max))),
        ], dtype=np.uint8)
        pink_mask = cv2.inRange(lab, pink_lower, pink_upper)

        core_l_min, core_l_max, core_a_min, core_a_max, \
            core_b_min, core_b_max = LIVE_LASER_CORE_WHITE_THRESHOLD
        core_lower = np.array([
            max(0, min(255, int(round(core_l_min * 255.0 / 100.0)))),
            max(0, min(255, int(core_a_min) + 128)),
            max(0, min(255, int(core_b_min) + 128)),
        ], dtype=np.uint8)
        core_upper = np.array([
            max(0, min(255, int(round(core_l_max * 255.0 / 100.0)))),
            max(0, min(255, int(core_a_max) + 128)),
            max(0, min(255, int(core_b_max) + 128)),
        ], dtype=np.uint8)
        core_mask = cv2.inRange(lab, core_lower, core_upper)
        laser_mask = cv2.bitwise_or(core_mask, pink_mask)
        laser_blobs = _laser_cluster_blobs_from_masks(
            laser_mask,
            core_mask,
            x0,
            y0,
            LIVE_LASER_CLUSTER_RADIUS_PX,
            luma_map=lab[:, :, 0],
        )
        return _select_live_laser_spot(
            laser_blobs,
            target["corners"],
            previous_center,
            allow_outside_target=recovery,
        )
    except Exception:
        return None, "opencv"


def _smooth_live_laser_spot(previous, measured):
    result = dict(measured)
    if previous is None:
        return result
    delta_x = measured["cx"] - previous["cx"]
    delta_y = measured["cy"] - previous["cy"]
    if (
        abs(delta_x) <= LIVE_LASER_CENTER_DEADBAND_PX
        and abs(delta_y) <= LIVE_LASER_CENTER_DEADBAND_PX
    ):
        result["cx"] = previous["cx"]
        result["cy"] = previous["cy"]
        return result
    movement = math.sqrt(delta_x * delta_x + delta_y * delta_y)
    if movement <= 2.0:
        blend = 0.0
    elif movement >= 10.0:
        blend = 1.0
    else:
        blend = (movement - 2.0) / 8.0
    alpha = LIVE_LASER_SMOOTHING_ALPHA_STATIC + blend * (
        LIVE_LASER_SMOOTHING_ALPHA_MOVING -
        LIVE_LASER_SMOOTHING_ALPHA_STATIC
    )
    if movement > LIVE_LASER_MAX_STEP_PX:
        alpha *= LIVE_LASER_MAX_STEP_PX / movement
    result["cx"] = previous["cx"] + delta_x * alpha
    result["cy"] = previous["cy"] + delta_y * alpha
    return result


class LiveLaserSpotTracker(object):
    """MaixCAM2 单一只距离无关路径的白核/粉红聚类与跳变保护。"""

    def __init__(self):
        self.last = None
        self.status = "wait"
        self.search_anchor = None
        self.anchor_misses = 0
        self.pending_jump = None
        self.pending_jump_frames = 0

    def _clear_pending_jump(self):
        self.pending_jump = None
        self.pending_jump_frames = 0

    def _hold_anchor(self, target, source):
        held = dict(self.search_anchor)
        held["source"] = source
        held["held"] = True
        held["held_frames"] = self.anchor_misses
        return self._as_point(held, target)

    def _expected_anchor_center(self, target):
        if self.search_anchor is None:
            return None
        # 激光器和相机刚性安装在同一个云台上。底盘或目标移动时，激光
        # 在图像中的位置基本不变，不能把锚点按靶心位移一起移动。
        return (self.search_anchor["cx"], self.search_anchor["cy"])

    def _as_point(self, spot, target):
        point = {
            "x": spot["cx"],
            "y": spot["cy"],
            "cx": spot["cx"],
            "cy": spot["cy"],
            "distance_m": target["distance_m"],
            "source": spot.get("source", "unknown"),
            "pixels": spot.get("pixels", 0),
            "density": spot.get("density", 0.0),
            "w": spot.get("w", 0),
            "h": spot.get("h", 0),
            "luma_peak": spot.get("luma_peak", 0.0),
            "core_pixels": spot.get("core_pixels", 0),
            "pink_pixels": spot.get("pink_pixels", 0),
            "score": spot.get("score", 0.0),
        }
        if spot.get("held"):
            point["held"] = True
            point["held_frames"] = spot.get("held_frames", 0)
        return point

    def update(self, bgr, target):
        corners = target.get("corners") if target is not None else None
        if corners is None or len(corners) != 4:
            self.last = None
            self.search_anchor = None
            self.anchor_misses = 0
            self._clear_pending_jump()
            self.status = "lost:roi"
            return None, self.status

        previous_center = self._expected_anchor_center(target)

        measured, reason = _find_live_laser_spot(
            bgr,
            target,
            previous_center,
        )
        if measured is None and previous_center is not None:
            measured, fallback_reason = _find_live_laser_spot(
                bgr,
                target,
                previous_center,
                recovery=True,
            )
            reason = "recovery:" + fallback_reason
        if measured is not None and not _point_in_convex_quad(
            (measured["cx"], measured["cy"]),
            corners,
        ):
            measured = None
            reason = "target_jump"

        if measured is not None:
            if previous_center is not None:
                jump_distance = _distance_between(
                    (measured["cx"], measured["cy"]),
                    previous_center,
                )
                if jump_distance > LIVE_LASER_JUMP_GUARD_PX:
                    if self.pending_jump is not None:
                        pending_distance = _distance_between(
                            (measured["cx"], measured["cy"]),
                            (self.pending_jump["cx"], self.pending_jump["cy"]),
                        )
                    else:
                        pending_distance = None
                    if (
                        pending_distance is not None
                        and pending_distance <=
                        LIVE_LASER_JUMP_CONFIRM_RADIUS_PX
                    ):
                        self.pending_jump_frames += 1
                        self.pending_jump = dict(measured)
                    else:
                        self.pending_jump = dict(measured)
                        self.pending_jump_frames = 1
                    if self.pending_jump_frames < \
                            LIVE_LASER_JUMP_CONFIRM_FRAMES:
                        self.anchor_misses += 1
                        if self.anchor_misses >= \
                                LIVE_LASER_SEARCH_ANCHOR_MISSES:
                            self.search_anchor = None
                            self.anchor_misses = 0
                            self._clear_pending_jump()
                            self.status = (
                                "lost:hold_expired:jump_confirmation"
                            )
                            return None, self.status
                        self.status = "hold:{}:jump_pending:{}".format(
                            self.anchor_misses,
                            self.pending_jump_frames,
                        )
                        return (
                            self._hold_anchor(target, "jump_guard"),
                            self.status,
                        )
            self._clear_pending_jump()
            item = _smooth_live_laser_spot(self.last, measured)
            self.last = item
            self.search_anchor = dict(item)
            self.anchor_misses = 0
            self.status = "live:" + item.get("source", "unknown")
            return self._as_point(item, target), self.status

        self.last = None
        self._clear_pending_jump()
        self.anchor_misses += 1
        if self.anchor_misses >= LIVE_LASER_SEARCH_ANCHOR_MISSES:
            self.search_anchor = None
            self.anchor_misses = 0
            self.status = "lost:hold_expired:" + reason
            return None, self.status
        if self.search_anchor is not None:
            self.status = "hold:{}:{}".format(
                self.anchor_misses,
                reason,
            )
            return self._hold_anchor(target, "anchor_hold"), self.status
        self.status = "lost:" + reason
        return None, self.status


def _fit_line_tls(points):
    count = len(points)
    if count < 3:
        return None
    mean_x = sum(point[0] for point in points) / count
    mean_y = sum(point[1] for point in points) / count
    sxx = sum((point[0] - mean_x) ** 2 for point in points)
    syy = sum((point[1] - mean_y) ** 2 for point in points)
    sxy = sum(
        (point[0] - mean_x) * (point[1] - mean_y)
        for point in points
    )
    if sxx + syy < 1e-9:
        return None
    angle = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    return (mean_x, mean_y), (math.cos(angle), math.sin(angle))


def _intersect_fitted_lines(first, second):
    (px, py), (dx, dy) = first
    (qx, qy), (ex, ey) = second
    denominator = dx * ey - dy * ex
    if abs(denominator) < 1e-6:
        return None
    distance = ((qx - px) * ey - (qy - py) * ex) / denominator
    return (px + distance * dx, py + distance * dy)


def refine_geometry_corners(img, corners):
    """Refine only the final selected quad for pose input; tracker data stays unchanged."""
    if not GEOMETRY_CORNER_REFINE_ENABLED:
        return corners, False, 0.0
    try:
        ordered = _geometry_order_quad(corners)
    except Exception:
        return corners, False, 0.0

    fitted_sides = []
    for side_index in range(4):
        first = ordered[side_index]
        second = ordered[(side_index + 1) % 4]
        edge_x = second[0] - first[0]
        edge_y = second[1] - first[1]
        edge_length = math.sqrt(edge_x * edge_x + edge_y * edge_y)
        if edge_length < 12.0:
            return ordered, False, 0.0
        unit_x = edge_x / edge_length
        unit_y = edge_y / edge_length
        normal_x = -unit_y
        normal_y = unit_x
        samples = []
        for sample_index in range(1, GEOMETRY_CORNER_SAMPLES + 1):
            fraction = sample_index / (GEOMETRY_CORNER_SAMPLES + 1.0)
            base_x = first[0] + edge_x * fraction
            base_y = first[1] + edge_y * fraction
            best_offset = None
            best_gradient = -1.0
            for offset in range(
                -GEOMETRY_CORNER_SEARCH_PX,
                GEOMETRY_CORNER_SEARCH_PX + 1,
            ):
                center_x = int(round(base_x + normal_x * offset))
                center_y = int(round(base_y + normal_y * offset))
                before_x = int(round(
                    base_x + normal_x * (offset - 1.0)
                ))
                before_y = int(round(
                    base_y + normal_y * (offset - 1.0)
                ))
                after_x = int(round(
                    base_x + normal_x * (offset + 1.0)
                ))
                after_y = int(round(
                    base_y + normal_y * (offset + 1.0)
                ))
                if (
                    center_x < 0 or center_x >= FRAME_WIDTH or
                    center_y < 0 or center_y >= FRAME_HEIGHT or
                    before_x < 0 or before_x >= FRAME_WIDTH or
                    before_y < 0 or before_y >= FRAME_HEIGHT or
                    after_x < 0 or after_x >= FRAME_WIDTH or
                    after_y < 0 or after_y >= FRAME_HEIGHT
                ):
                    continue
                gradient = abs(
                    get_gray_value(img, after_x, after_y) -
                    get_gray_value(img, before_x, before_y)
                )
                if gradient > best_gradient:
                    best_gradient = gradient
                    best_offset = offset
            if best_offset is not None and best_gradient >= 8.0:
                samples.append((
                    base_x + normal_x * best_offset,
                    base_y + normal_y * best_offset,
                ))
        line = _fit_line_tls(samples)
        if line is None:
            line = (first, (unit_x, unit_y))
        fitted_sides.append(line)

    refined = []
    max_shift = 0.0
    for corner_index in range(4):
        corner = _intersect_fitted_lines(
            fitted_sides[(corner_index - 1) % 4],
            fitted_sides[corner_index],
        )
        original = ordered[corner_index]
        if corner is None:
            refined.append(original)
            continue
        shift = math.sqrt(
            (corner[0] - original[0]) ** 2 +
            (corner[1] - original[1]) ** 2
        )
        if shift > GEOMETRY_CORNER_MAX_SHIFT_PX:
            refined.append(original)
        else:
            refined.append(corner)
            max_shift = max(max_shift, shift)

    # Keep the same winding and reject a refinement that made the quad concave.
    signs = []
    for index in range(4):
        a = refined[index]
        b = refined[(index + 1) % 4]
        c = refined[(index + 2) % 4]
        signs.append(
            (b[0] - a[0]) * (c[1] - b[1]) -
            (b[1] - a[1]) * (c[0] - b[0])
        )
    if min(signs) <= 1e-5 or max(signs) <= 1e-5:
        return ordered, False, 0.0
    return tuple(refined), True, max_shift


class PlanarLaserAimer(object):
    def __init__(self):
        self.camera, self.origin, self.direction = _load_calibration()
        self.correction = (0.0, 0.0, 0.0)
        self.valid_frames = 0
        self.spot_status = "spot_wait"

    def corrected_direction(self):
        if self.correction == (0.0, 0.0, 0.0):
            return self.direction
        return _vec_unit(_vec_add(self.direction, self.correction))

    def correction_deg(self):
        if self.correction == (0.0, 0.0, 0.0):
            return 0.0, 0.0
        corrected = self.corrected_direction()
        return (
            math.degrees(
                math.atan2(corrected[0], corrected[2]) -
                math.atan2(self.direction[0], self.direction[2])
            ),
            math.degrees(
                math.atan2(corrected[1], corrected[2]) -
                math.atan2(self.direction[1], self.direction[2])
            ),
        )

    def _update_spot(self, gray, corners, pose, width_mm, height_mm, inset_mm):
        point, status = _find_laser_spot(
            gray, corners, width_mm, height_mm, inset_mm
        )
        if point is None:
            self.spot_status = status
            return
        normalized = self.camera.normalized(point)
        hit = pose.intersection(
            (0.0, 0.0, 0.0),
            (normalized[0], normalized[1], 1.0),
        )
        observed = _vec_unit(_vec_sub(hit, self.origin))
        current = self.corrected_direction()
        angle = math.degrees(math.acos(max(
            -1.0, min(1.0, _vec_dot(observed, current))
        )))
        if angle > SPOT_GATE_DEG:
            self.spot_status = "spot_gated"
            return
        wanted = _vec_sub(observed, self.direction)
        step = _vec_scale(
            _vec_sub(wanted, self.correction),
            SPOT_CORRECTION_ALPHA,
        )
        correction = _vec_add(self.correction, step)
        limit = math.radians(SPOT_MAX_CORRECTION_DEG)
        size = _vec_norm(correction)
        if size > limit:
            correction = _vec_scale(correction, limit / size)
        self.correction = correction
        self.spot_status = "spot_ok"

    def solve(self, target, gray):
        corners = target.get("corners")
        if corners is None or len(corners) != 4:
            return None
        is_inner = bool(target.get("inner"))
        if is_inner:
            width_mm = (
                TARGET_OUTER_WIDTH_M - 2.0 * BLACK_BORDER_WIDTH_M
            ) * 1000.0
            height_mm = (
                TARGET_OUTER_HEIGHT_M - 2.0 * BLACK_BORDER_WIDTH_M
            ) * 1000.0
            spot_inset_mm = SPOT_PAPER_MARGIN_MM
        else:
            width_mm = TARGET_OUTER_WIDTH_M * 1000.0
            height_mm = TARGET_OUTER_HEIGHT_M * 1000.0
            spot_inset_mm = BLACK_BORDER_WIDTH_M * 1000.0 + SPOT_PAPER_MARGIN_MM

        pose, residual, ordered, pose_refined = _estimate_target_pose(
            corners, self.camera, width_mm, height_mm
        )
        tilt = math.degrees(math.acos(max(
            -1.0, min(1.0, pose.normal[2])
        )))
        if tilt > GEOMETRY_MAX_TILT_DEG:
            raise ValueError("target tilt too large")
        target_mm = (width_mm * 0.5, height_mm * 0.5)
        solution = _aim_solution(
            pose, self.origin, self.corrected_direction(), target_mm
        )
        if not (
            GEOMETRY_MIN_DEPTH_MM <=
            solution["depth_mm"] <=
            GEOMETRY_MAX_DEPTH_MM
        ):
            raise ValueError("target depth out of range")
        if max(
            abs(solution["yaw_deg"]), abs(solution["pitch_deg"])
        ) > GEOMETRY_MAX_COMMAND_DEG:
            raise ValueError("angular error out of range")

        hit_camera = pose.intersection(
            self.origin, self.corrected_direction()
        )
        predicted_pixel = self.camera.project(hit_camera)
        self.valid_frames += 1
        if (
            SPOT_CORRECTION_ENABLED
            and self.valid_frames % SPOT_CORRECTION_EVERY == 0
        ):
            try:
                self._update_spot(
                    gray,
                    ordered,
                    pose,
                    width_mm,
                    height_mm,
                    spot_inset_mm,
                )
            except Exception as exc:
                self.spot_status = "spot_disabled:" + str(exc)

        correction_yaw, correction_pitch = self.correction_deg()
        solution.update({
            "laser_uv": predicted_pixel,
            "reprojection_px": residual,
            "pose_refined": pose_refined,
            "tilt_deg": tilt,
            "spot_status": self.spot_status,
            "correction_yaw_deg": correction_yaw,
            "correction_pitch_deg": correction_pitch,
        })
        return solution


# ---------------------------------------------------------------------------
# 检测器。
# ---------------------------------------------------------------------------


def _quad_dedup_key(corners):
    ordered = order_corners(corners)
    return tuple(
        (round(point[0] / 3.0), round(point[1] / 3.0))
        for point in ordered
    )


def _opencv_find_rectangles(gray, profile, roi):
    detection_img, offset_x, offset_y = crop_for_detection(gray, roi)
    if detection_img.size == 0:
        return []

    canny_low = max(1, int(profile["canny_low"]))
    canny_high = max(canny_low + 1, int(profile["canny_high"]))
    kernel = OPENCV_GAUSSIAN_KERNEL
    if kernel >= 3:
        if kernel % 2 == 0:
            kernel += 1
        blurred = cv2.GaussianBlur(detection_img, (kernel, kernel), 0)
    else:
        blurred = detection_img

    edges = cv2.Canny(blurred, canny_low, canny_high)
    contours, _hierarchy = cv2.findContours(
        edges,
        OPENCV_CONTOUR_RETRIEVAL,
        cv2.CHAIN_APPROX_SIMPLE,
    )
    min_area = max(
        16.0,
        detection_img.shape[0] * detection_img.shape[1] * AREA_MIN_RATIO,
    )

    rectangles = []
    for contour in contours:
        contour_area = cv2.contourArea(contour)
        if contour_area < min_area:
            continue
        perimeter = cv2.arcLength(contour, True)
        if perimeter < 12.0:
            continue
        approximation = cv2.approxPolyDP(
            contour,
            APPROX_EPSILON * perimeter,
            True,
        )
        if len(approximation) != 4 or not cv2.isContourConvex(approximation):
            continue

        raw = [(float(point[0][0]), float(point[0][1]))
               for point in approximation]
        ordered = order_corners(raw)
        if len(ordered) != 4:
            continue

        vectors = []
        valid = True
        for index in range(4):
            first = ordered[index]
            second = ordered[(index + 1) % 4]
            delta_x = second[0] - first[0]
            delta_y = second[1] - first[1]
            length = math.sqrt(delta_x * delta_x + delta_y * delta_y)
            if length < 5.0:
                valid = False
                break
            vectors.append((delta_x / length, delta_y / length))
        if not valid:
            continue

        # Reject extremely skewed quads before the more expensive white/black
        # sampling. The original detector used the same MAX_ANGLE_COS.
        for index in range(4):
            first = vectors[index]
            second = vectors[(index + 1) % 4]
            cosine = abs(
                first[0] * second[0] + first[1] * second[1]
            )
            if cosine > MAX_ANGLE_COS:
                valid = False
                break
        if not valid:
            continue

        rectangles.append((
            contour_area,
            [
                (point[0] + offset_x, point[1] + offset_y)
                for point in ordered
            ],
        ))

    rectangles.sort(key=lambda item: item[0], reverse=True)
    unique = []
    seen = set()
    for _area, corners in rectangles:
        key = _quad_dedup_key(corners)
        if key in seen:
            continue
        seen.add(key)
        unique.append(corners)
    return unique


def detect_with_opencv(
    gray,
    profile,
    diagnostics=None,
    detection_roi=None,
    min_white_ratio=ACQUIRE_MIN_WHITE_RATIO,
    reference=None,
    raw_rectangles=None,
):
    crop_start_ms = time.ticks_ms()
    try:
        if diagnostics is not None:
            diagnostics["crop_ms"] += float(
                time.ticks_ms() - crop_start_ms
            )
        cv_start_ms = time.ticks_ms()
        rectangles = _opencv_find_rectangles(
            gray,
            profile,
            detection_roi,
        )
        if diagnostics is not None:
            diagnostics["cv_ms"] += float(
                time.ticks_ms() - cv_start_ms
            )
    except Exception as exc:
        if diagnostics is not None:
            diagnostics["geometry_reject"] = "opencv rect: " + str(exc)
        return []

    bump_diagnostic(diagnostics, "opencv_raw", len(rectangles))
    candidates = []
    cand_start_ms = time.ticks_ms()
    for corners in rectangles:
        if raw_rectangles is not None:
            raw_rectangles.append(tuple(corners))
        # 在开销较大的 build_candidate 之前先按中心距离筛选，
        # 仅用于已经大致知道目标位置的跟踪模式。
        if reference is not None:
            reference_long = max(
                1.0, float(reference["w"]), float(reference["h"])
            )
            gate_factor = TRACK_CANDIDATE_GATE_FACTOR
            if reference_long >= NEAR_GEOMETRY_MIN_LONG_PX:
                gate_factor = NEAR_TRACK_CANDIDATE_GATE_FACTOR
            gate = gate_factor * reference_long
            quad_cx = (corners[0][0] + corners[2][0]) * 0.5
            quad_cy = (corners[0][1] + corners[2][1]) * 0.5
            if (
                abs(quad_cx - reference["cx"]) > gate
                or abs(quad_cy - reference["cy"]) > gate
            ):
                bump_diagnostic(diagnostics, "candidate_gate")
                continue
        candidate = build_candidate(
            gray,
            corners,
            profile,
            "opencv",
            diagnostics,
            min_white_ratio,
        )
        if candidate is not None:
            candidates.append(candidate)

    if diagnostics is not None:
        diagnostics["cand_ms"] += float(
            time.ticks_ms() - cand_start_ms
        )
    bump_diagnostic(diagnostics, "opencv_count", len(candidates))
    return candidates


def detect_with_white_region(
    gray,
    profile,
    diagnostics=None,
    detection_roi=None,
    min_white_ratio=TRACK_MIN_WHITE_RATIO,
    raw_rectangles=None,
):
    """Recover the inner white paper when the Canny outline is fragmented."""
    detection_img, offset_x, offset_y = crop_for_detection(gray, detection_roi)
    if detection_img.size == 0:
        return []

    threshold = int(profile.get(
        "white_threshold",
        PROFILE_NORMAL["white_threshold"],
    ))
    threshold = max(1, min(254, threshold))
    _, mask = cv2.threshold(
        detection_img,
        threshold,
        255,
        cv2.THRESH_BINARY,
    )
    contours, _hierarchy = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE,
    )
    min_area = max(float(MIN_ABSOLUTE_AREA), 16.0)
    candidates = []
    for contour in contours:
        contour_area = cv2.contourArea(contour)
        if contour_area < min_area:
            continue
        perimeter = cv2.arcLength(contour, True)
        if perimeter < 12.0:
            continue
        approximation = cv2.approxPolyDP(
            contour,
            APPROX_EPSILON * perimeter,
            True,
        )
        if len(approximation) != 4 or not cv2.isContourConvex(approximation):
            continue
        raw = [
            (
                float(point[0][0] + offset_x),
                float(point[0][1] + offset_y),
            )
            for point in approximation
        ]
        corners = order_corners(raw)
        if len(corners) != 4:
            continue
        valid = True
        vectors = []
        for index in range(4):
            first = corners[index]
            second = corners[(index + 1) % 4]
            delta_x = second[0] - first[0]
            delta_y = second[1] - first[1]
            length = math.sqrt(delta_x * delta_x + delta_y * delta_y)
            if length < 5.0:
                valid = False
                break
            vectors.append((delta_x / length, delta_y / length))
        if not valid:
            continue
        for index in range(4):
            first = vectors[index]
            second = vectors[(index + 1) % 4]
            cosine = abs(
                first[0] * second[0] + first[1] * second[1]
            )
            if cosine > MAX_ANGLE_COS:
                valid = False
                break
        if not valid:
            continue
        if raw_rectangles is not None:
            raw_rectangles.append(tuple(corners))
        candidate = build_candidate(
            gray,
            corners,
            profile,
            "white_region",
            diagnostics,
            min_white_ratio,
        )
        if candidate is not None:
            candidate["source"] = "white_region_fallback"
            candidates.append(candidate)

    bump_diagnostic(diagnostics, "white_region_raw", len(contours))
    bump_diagnostic(
        diagnostics,
        "white_region_count",
        len(candidates),
    )
    return candidates


def detect_candidates(
    gray,
    profile,
    detection_mode,
    diagnostics=None,
    detection_roi=None,
    high_res_img=None,
    frame_count=0,
    reference=None,
    raw_rectangles=None,
):
    min_white_ratio = ACQUIRE_MIN_WHITE_RATIO
    if detection_mode in ("track", "recapture_roi"):
        min_white_ratio = TRACK_MIN_WHITE_RATIO

    opencv_candidates = detect_with_opencv(
        gray,
        profile,
        diagnostics,
        detection_roi,
        min_white_ratio,
        reference if detection_mode == "track" else None,
        raw_rectangles,
    )

    candidates = opencv_candidates

    # 近距离大目标可能在一帧内移出很窄的跟踪 ROI，或在大目标情况下
    # 被低成本中心预筛选误拒。只在 ROI 检测完全失败时做一次全图回退，
    # 正常跟踪帧不承担额外开销。
    if (
        not candidates
        and detection_mode in ("track", "recapture_roi")
        and TRACK_FULL_FALLBACK_ENABLED
    ):
        bump_diagnostic(diagnostics, "track_full_fallback")
        fallback_cv = detect_with_opencv(
            gray,
            profile,
            diagnostics,
            None,
            min_white_ratio,
            None,
            raw_rectangles,
        )
        for candidate in fallback_cv:
            candidate["source"] = "opencv_track_fallback"
        candidates = fallback_cv

    # 所有检测状态统一使用 OpenCV。
    if detection_mode in ("search", "recapture_full"):
        if (
            detection_mode == "recapture_full"
            and not candidates
            and LIGHT_FALLBACK_ENABLED
        ):
            bump_diagnostic(diagnostics, "light_fallback")
            fallback_profile = make_light_fallback_profile(profile)
            fallback_cv = detect_with_opencv(
                gray,
                fallback_profile,
                diagnostics,
                detection_roi,
                min_white_ratio,
            )
            for candidate in fallback_cv:
                candidate["source"] = "opencv_fallback"
            candidates = fallback_cv

    if not candidates and detection_mode in ("search", "recapture_full"):
    # 先执行远距离检测：在当前 640x480 画面上使用较低 Canny 阈值
        # 成本较低，适合检测 2 到 3 像素宽的边框。
        if frame_count % HIGH_RES_SEARCH_EVERY_N_FRAMES == 0:
            bump_diagnostic(diagnostics, "long_range_search")
            long_profile = make_long_range_profile(profile)
            long_cv = detect_with_opencv(
                gray,
                long_profile,
                diagnostics,
                detection_roi,
                min_white_ratio,
            )
            for candidate in long_cv:
                candidate["source"] = "opencv_long"
            candidates = long_cv
            if candidates:
                bump_diagnostic(diagnostics, "long_range_hit")

    # Canny 在靶框正对相机时可能断裂，而完整白纸内框仍连续。该恢复作为
    # 所有状态的最后一道检测路径，只在前面全部 Canny 路径都没有候选时
    # 执行，不改变正常帧的检测频率和耗时。
    if (
        not candidates
        and WHITE_REGION_FALLBACK_ENABLED
        and detection_mode in TRACKER_DETECTION_MODES
    ):
        bump_diagnostic(diagnostics, "white_region_fallback", 1)
        candidates = detect_with_white_region(
            gray,
            profile,
            diagnostics,
            detection_roi,
            min_white_ratio,
            raw_rectangles,
        )

    if diagnostics is not None:
        diagnostics["candidate_count"] = len(candidates)
    return candidates


class TargetTracker:
    def __init__(self):
        self.reset()

    def reset(self):
        self.state = "SEARCH"
        self.last = None
        self.output = None
        self.confirm_hits = 0
        self.confirm_age = 0
        self.lost_count = 0
        self.recapture_count = 0
        self.layer_conflict_count = 0
        self.vx = 0.0
        self.vy = 0.0
        self.last_seen_ms = None
        self.selected_candidate = None

    def detection_mode(self):
        if self.state == "TRACK":
            return "track"
        if self.state == "CONFIRM":
            return "confirm"
        if self.state == "RECAPTURE_ROI":
            return "recapture_roi"
        if self.state == "RECAPTURE_FULL":
            return "recapture_full"
        return "search"

    def begin_recapture(self):
        self.state = "RECAPTURE_ROI"
        self.confirm_hits = 0
        self.confirm_age = 0
        self.lost_count = 0
        self.recapture_count = 0
        self.layer_conflict_count = 0

    def detection_roi(self):
        if self.state == "TRACK" and self.last is not None:
            margin_factor = TRACK_DETECTION_ROI_MARGIN_FACTOR
            if self.last.get("distance_m", NEAR_TRACK_DISTANCE_M + 1.0) <= \
                    NEAR_TRACK_DISTANCE_M:
                margin_factor = NEAR_TRACK_DETECTION_ROI_MARGIN_FACTOR
            return make_tracking_roi(
                self.last, margin_factor
            )
        if self.state == "RECAPTURE_ROI" and self.last is not None:
            return make_tracking_roi(
                self.last, RECAPTURE_ROI_MARGIN_FACTOR
            )
        return None

    def copy_candidate(self, candidate):
        copied = {}
        for field_name in candidate:
            copied[field_name] = candidate[field_name]
        return copied

    def predicted_reference(self, now_ms):
        if self.last is None:
            return None

        reference = self.copy_candidate(self.last)
        if self.state == "TRACK" and self.last_seen_ms is not None:
            elapsed_s = (now_ms - self.last_seen_ms) / 1000.0
            if 0.0 < elapsed_s < 0.5:
                reference["cx"] += self.vx * elapsed_s
                reference["cy"] += self.vy * elapsed_s
        return reference

    def predict_reference(self, now_ms):
        """根据速度外推上一个目标框，不依赖当前跟踪状态。

        用于在短暂丢靶期间继续向云台提供目标。跟踪器可能停留在确认或
        重捕获状态数帧，若这段时间冻结目标，云台会产生滞后，并在重新
        捕获时突然跳动。丢靶时间超过 PREDICT_SEND_MS 后返回 None。
        """
        if self.last is None or self.last_seen_ms is None:
            return None

        elapsed_s = (now_ms - self.last_seen_ms) / 1000.0
        if elapsed_s <= 0.0 or elapsed_s > PREDICT_SEND_MS / 1000.0:
            return None

        predicted = self.copy_candidate(self.last)
        predicted["cx"] += self.vx * elapsed_s
        predicted["cy"] += self.vy * elapsed_s
        predicted["x"] = int(predicted["cx"] - predicted["w"] * 0.5)
        predicted["y"] = int(predicted["cy"] - predicted["h"] * 0.5)
        predicted["predicted"] = True
        return predicted

    def fast_confirm_ok(self, candidate):
        """候选落在预测框上，直接接受，无需继续投票。"""
        reference = self.predicted_reference(time.ticks_ms())
        if reference is None:
            return False

        if (
            center_distance(candidate, reference)
            > reference["w"] * CONFIRM_FAST_CENTER_FACTOR
        ):
            return False

        area_ratio = candidate["area"] / max(1.0, reference["area"])
        return CONFIRM_FAST_AREA_RATIO_MIN <= area_ratio <= CONFIRM_FAST_AREA_RATIO_MAX

    def is_similar(self, candidate, reference=None):
        if reference is None:
            reference = self.last
        if reference is None:
            return False

        if (
            reference["layer"] != "unknown"
            and candidate["layer"] != "unknown"
            and candidate["layer"] != reference["layer"]
        ):
            return False

        distance = center_distance(candidate, reference)
        area_min, area_max, axis_min, axis_max, center_factor = \
            tracking_gate_limits(reference)
        max_distance = max(24.0, reference["w"] * center_factor)
        area_ratio = candidate["area"] / reference["area"]
        width_ratio = candidate["w"] / max(1.0, reference["w"])
        height_ratio = candidate["h"] / max(1.0, reference["h"])

        return (
            distance <= max_distance
            and area_min <= area_ratio <= area_max
            and axis_min <= width_ratio <= axis_max
            and axis_min <= height_ratio <= axis_max
        )

    def is_confirmation_candidate(self, candidate):
        if self.last is None:
            return True

        reference = self.last
        center_limit = max(30.0, reference["w"] * 1.00)
        if center_distance(candidate, reference) > center_limit:
            return False

        area_ratio = candidate["area"] / max(1.0, reference["area"])
        if (
            not candidate["inner"]
            and
            CONFIRM_OUTER_AREA_RATIO_MIN
            <= area_ratio
            <= CONFIRM_OUTER_AREA_RATIO_MAX
        ):
            candidate["layer"] = "outer"
            self.last = candidate
            return True

        if 0.65 <= area_ratio < 0.95:
            if candidate["layer"] == "unknown":
                candidate["inner"] = True
                candidate["layer"] = "inner"
                refresh_candidate_distance(candidate)
            return True

        if 0.95 <= area_ratio < CONFIRM_OUTER_AREA_RATIO_MIN:
            self.last = candidate
            return True

        return False

    def update_velocity(self, candidate, now_ms):
        if self.last is None or self.last_seen_ms is None:
            self.vx = 0.0
            self.vy = 0.0
            return

        elapsed_s = (now_ms - self.last_seen_ms) / 1000.0
        if elapsed_s <= 0.0 or elapsed_s > 0.5:
            return

        measured_vx = (candidate["cx"] - self.last["cx"]) / elapsed_s
        measured_vy = (candidate["cy"] - self.last["cy"]) / elapsed_s
        self.vx = self.vx * 0.35 + measured_vx * 0.65
        self.vy = self.vy * 0.35 + measured_vy * 0.65
        self.vx = max(-MAX_TRACK_VELOCITY_PX_PER_S,
                      min(MAX_TRACK_VELOCITY_PX_PER_S, self.vx))
        self.vy = max(-MAX_TRACK_VELOCITY_PX_PER_S,
                      min(MAX_TRACK_VELOCITY_PX_PER_S, self.vy))

    def smooth_candidate(self, candidate):
        if self.output is None:
            self.output = self.copy_candidate(candidate)
            return self.output

        previous = self.output
        smoothed = self.copy_candidate(candidate)
        delta_x = candidate["cx"] - previous["cx"]
        delta_y = candidate["cy"] - previous["cy"]
        movement = math.sqrt(delta_x * delta_x + delta_y * delta_y)
        if movement <= SMOOTH_MOTION_SLOW_PX:
            blend = 0.0
        elif movement >= SMOOTH_MOTION_FAST_PX:
            blend = 1.0
        else:
            blend = (
                (movement - SMOOTH_MOTION_SLOW_PX) /
                (SMOOTH_MOTION_FAST_PX - SMOOTH_MOTION_SLOW_PX)
            )
        center_alpha = SMOOTH_CENTER_ALPHA_STATIC + blend * (
            SMOOTH_CENTER_ALPHA_MOVING -
            SMOOTH_CENTER_ALPHA_STATIC
        )
        smoothed["cx"] = previous["cx"] + center_alpha * (
            candidate["cx"] - previous["cx"]
        )
        smoothed["cy"] = previous["cy"] + center_alpha * (
            candidate["cy"] - previous["cy"]
        )
        smoothed["w"] = previous["w"] + SMOOTH_SIZE_ALPHA * (
            candidate["w"] - previous["w"]
        )
        smoothed["h"] = previous["h"] + SMOOTH_SIZE_ALPHA * (
            candidate["h"] - previous["h"]
        )
        smoothed["x"] = int(smoothed["cx"] - smoothed["w"] * 0.5)
        smoothed["y"] = int(smoothed["cy"] - smoothed["h"] * 0.5)
        smoothed["area"] = smoothed["w"] * smoothed["h"] * smoothed["rect"]

        metrics = calculate_distance_metrics(
            smoothed.get("corners"),
            smoothed["w"],
            smoothed["h"],
            smoothed["inner"],
        )
        smoothed["distance_m"] = metrics["distance_m"]
        smoothed["distance_width_m"] = metrics["distance_width_m"]
        smoothed["distance_height_m"] = metrics["distance_height_m"]
        smoothed["distance_consistency"] = metrics["distance_consistency"]
        self.output = smoothed
        return smoothed

    def accept_candidate(self, candidate, now_ms):
        self.update_velocity(candidate, now_ms)
        self.last = candidate
        self.last_seen_ms = now_ms
        return self.smooth_candidate(candidate)

    def update(self, candidates, diagnostics=None):
        now_ms = time.ticks_ms()
        detection_mode = self.detection_mode()
        if diagnostics is not None:
            diagnostics["selected_mode"] = detection_mode

        reference = self.predicted_reference(now_ms)
        candidate = select_best_candidate(
            candidates,
            self.state,
            reference,
            diagnostics,
            self.detection_roi(),
        )
        self.selected_candidate = candidate

        if self.state == "TRACK":
            if candidate is not None and self.is_similar(candidate, reference):
                self.lost_count = 0
                self.layer_conflict_count = 0
                return self.accept_candidate(candidate, now_ms)

            if candidate is not None and candidate.get("alternate_layer"):
                if diagnostics is not None:
                    diagnostics["lost_reason"] = "alternate_layer"
                self.layer_conflict_count += 1
                if self.layer_conflict_count >= LAYER_SWITCH_VOTES:
                    previous = reference if reference is not None else self.last
                    if previous is not None:
                        area_ratio = candidate["area"] / max(
                            1.0, previous["area"]
                        )
                        if area_ratio > 1.08:
                            candidate["layer"] = "outer"
                        elif area_ratio < 0.92:
                            candidate["layer"] = "inner"
                    self.layer_conflict_count = 0
                    self.output = None
                    return self.accept_candidate(candidate, now_ms)
                # 内外框冲突帧不带旧框进入控制链。
                return None

            self.layer_conflict_count = 0
            self.lost_count += 1
            if diagnostics is not None:
                diagnostics["lost_reason"] = (
                    "no_candidate" if candidate is None else "association"
                )
            # 当前帧没有候选就上报404，不把旧框送入控制；只保留短暂的
            # 关联状态，避免单帧漏检后重新执行完整三帧确认。
            if self.lost_count >= NO_CANDIDATE_RECAPTURE_FRAMES:
                self.begin_recapture()
            return None

        if self.state == "SEARCH":
            if candidate is None:
                return None

            self.state = "CONFIRM"
            self.confirm_hits = 1
            self.confirm_age = 1
            self.last = candidate
            self.last_seen_ms = now_ms
            self.output = None
            return None

        if self.state == "CONFIRM":
            self.confirm_age += 1
            if candidate is not None:
                if self.is_confirmation_candidate(candidate):
                    self.confirm_hits += 1
                else:
                    self.confirm_hits = 1
                    self.last = candidate
                self.last_seen_ms = now_ms
                if self.fast_confirm_ok(candidate):
                    # 正好落在预测框上，说明是同一目标返回，
                    # 跳过后续投票。
                    self.confirm_hits = CONFIRM_HITS_REQUIRED

            if self.confirm_hits >= CONFIRM_HITS_REQUIRED:
                self.state = "TRACK"
                self.lost_count = 0
                self.layer_conflict_count = 0
                self.vx = 0.0
                self.vy = 0.0
                self.output = None
                if self.last is not None:
                    return self.accept_candidate(self.last, now_ms)
                return None

            if self.confirm_age >= CONFIRM_WINDOW_FRAMES:
                self.reset()
            return None

        if self.state in ("RECAPTURE_ROI", "RECAPTURE_FULL"):
            if candidate is not None:
                self.state = "CONFIRM"
                self.confirm_hits = 1
                self.confirm_age = 1
                self.last = candidate
                self.last_seen_ms = now_ms
                self.recapture_count = 0
                self.output = None
                return None

            self.recapture_count += 1
            if (
                self.state == "RECAPTURE_ROI"
                and self.recapture_count > RECAPTURE_ROI_FRAMES
            ):
                self.state = "RECAPTURE_FULL"
                self.recapture_count = 0
            elif (
                self.state == "RECAPTURE_FULL"
                and self.recapture_count > RECAPTURE_FULL_FRAMES
            ):
                if diagnostics is not None:
                    diagnostics["lost_reason"] = "recapture_timeout"
                self.reset()
            return None

        self.reset()
        return None


# ---------------------------------------------------------------------------
# 串口协议。
# ---------------------------------------------------------------------------


def _pin_supports(pin, function_name):
    try:
        return function_name in pinmap.get_pin_functions(pin)
    except Exception:
        return False


def _find_pin_for_function(function_name):
    try:
        for pin in pinmap.get_pins():
            if _pin_supports(pin, function_name):
                return pin
    except Exception:
        pass
    return ""


def resolve_uart1_pins():
    tx_pin = UART1_TX_PIN
    rx_pin = UART1_RX_PIN
    if not tx_pin and not rx_pin:
        for candidate_tx, candidate_rx in (("A30", "A31"), ("A19", "A18")):
            if (
                _pin_supports(candidate_tx, "UART1_TX")
                and _pin_supports(candidate_rx, "UART1_RX")
            ):
                tx_pin = candidate_tx
                rx_pin = candidate_rx
                break
    if not tx_pin:
        tx_pin = _find_pin_for_function("UART1_TX")
    if not rx_pin:
        rx_pin = _find_pin_for_function("UART1_RX")
    if not tx_pin or not rx_pin:
        raise RuntimeError("UART1 TX/RX pins not found")
    return tx_pin, rx_pin


def configure_vision_uart():
    tx_pin, rx_pin = resolve_uart1_pins()
    err.check_raise(
        pinmap.set_pin_function(tx_pin, "UART1_TX"),
        "failed to map {} to UART1_TX".format(tx_pin),
    )
    err.check_raise(
        pinmap.set_pin_function(rx_pin, "UART1_RX"),
        "failed to map {} to UART1_RX".format(rx_pin),
    )
    print(
        "UART1 {} 115200 8N1 TX={} RX={}".format(
            UART_DEVICE, tx_pin, rx_pin
        )
    )
    return uart.UART(UART_DEVICE, UART_BAUDRATE)


def _seal_vision_frame(body):
    """附加 XOR 校验：覆盖 '*' 前的全部 ASCII 字节。"""
    checksum = 0
    for byte in body:
        checksum ^= ord(byte)
    return body + "*{:02X}\n".format(checksum)


def build_vision_frame(
    yaw_deg,
    pitch_deg,
    target,
    laser_point,
    target_vx=0.0,
    target_vy=0.0,
    image_age_ms=0.0,
    geometry_state=0,
    reprojection_px=0.0,
    pose_refined=0,
    target_w=0.0,
    target_h=0.0,
    target_layer=0,
    pose_range_ms=0.0,
    distance_source=0,
):
    # 末尾：1=几何成功；2=无新鲜靶框；3~11=几何拒绝；12=K230直接角度。
    # K230 只在状态 1 时发送本帧，其余状态发送视觉无效帧。
    body = "{:.2f},{:.2f},{:.2f},{:.2f},{:.2f},{:.2f},{:.2f},{:.1f},{:.1f},{:.2f},{},{:.1f},{},{:.1f},{:.1f},{:.2f},{:.1f},{}".format(
        yaw_deg,
        pitch_deg,
        target["cx"],
        target["cy"],
        laser_point["x"],
        laser_point["y"],
        laser_point.get("distance_m", target["distance_m"]),
        target_vx,
        target_vy,
        image_age_ms / 1000.0,
        geometry_state,
        reprojection_px,
        1 if pose_refined else 0,
        target_w,
        target_h,
        target_layer / 100.0,
        pose_range_ms,
        distance_source,
    )
    return _seal_vision_frame(body)


def build_vision_lost_frame(reason_code=1, image_age_ms=0.0):
    body = "{},{},{},{:.2f},0,0,0,0,0,0,0,0,0,0,0,0,0,0".format(
        VISION_LOST_VALUE,
        VISION_LOST_VALUE,
        max(0, min(9, int(reason_code))),
        max(0.0, min(1.0, image_age_ms / 1000.0)),
    )
    return _seal_vision_frame(body)


def calculate_gimbal_error(target, laser_point):
    """用当前相机内参把靶心-光斑像素差换算成真实角度。"""
    if target is None or laser_point is None:
        return None
    fx = ACTIVE_CAMERA_CALIBRATION["fx"]
    fy = ACTIVE_CAMERA_CALIBRATION["fy"]
    return {
        "yaw_deg": math.degrees(math.atan2(
            target["cx"] - laser_point["x"],
            fx,
        )),
        "pitch_deg": math.degrees(math.atan2(
            target["cy"] - laser_point["y"],
            fy,
        )),
    }


def update_pitch_trim(trim_deg, gimbal_error, tracker):
    """缓慢学习云台自身无法消除的俯仰残差。

    仅在目标大致静止时学习，避免把跟踪滞后误认为固定偏移。
    """
    if not PITCH_TRIM_ENABLED or gimbal_error is None:
        return trim_deg

    speed_px_per_s = abs(tracker.vx) + abs(tracker.vy)
    if speed_px_per_s > PITCH_TRIM_STATIC_PX_PER_S:
        return trim_deg

    trim_deg += PITCH_TRIM_GAIN * gimbal_error["pitch_deg"]
    if trim_deg > PITCH_TRIM_LIMIT_DEG:
        trim_deg = PITCH_TRIM_LIMIT_DEG
    elif trim_deg < -PITCH_TRIM_LIMIT_DEG:
        trim_deg = -PITCH_TRIM_LIMIT_DEG
    return trim_deg


def apply_pitch_trim(gimbal_error, trim_deg):
    """返回发送给 H723 的误差，并叠加学习到的俯仰补偿。"""
    if gimbal_error is None or trim_deg == 0.0:
        return gimbal_error

    return {
        "yaw_deg": gimbal_error["yaw_deg"],
        "pitch_deg": gimbal_error["pitch_deg"] + trim_deg,
    }


def send_vision_frame(
    uart,
    target,
    laser_point,
    gimbal_error,
    diagnostics,
    last_lost_send_ms,
    target_vx=0.0,
    target_vy=0.0,
    image_age_ms=0.0,
    geometry_state=0,
    reprojection_px=0.0,
    pose_refined=0,
    target_w=0.0,
    target_h=0.0,
    target_layer=0,
    pose_range_ms=0.0,
    distance_source=0,
):
    """发送一帧串口数据，并返回更新后的丢靶帧时间戳。

    正式运行和抓图测试共用同一路径，包括目标丢失时的 404 帧。
    """
    if uart is None:
        return last_lost_send_ms

    # 没有实时亮斑或三维解算时绝不使用固定点、方向投影点或上帧旧点。
    # 404 会让 H723 进入已有的安全自稳路径。
    if target is None or gimbal_error is None:
        now_ms = time.ticks_ms()
        if now_ms - last_lost_send_ms < (
            VISION_LOST_SEND_INTERVAL_MS
        ):
            return last_lost_send_ms
        if "pose_range_reject" in diagnostics:
            lost_reason = 2
        elif target is not None and gimbal_error is None:
            lost_reason = 3
        elif diagnostics.get("lost_reason") == "no_candidate":
            lost_reason = 1
        else:
            lost_reason = 4
        frame = build_vision_lost_frame(lost_reason, image_age_ms)
        uart.write(frame.encode())
        diagnostics["tx_frame"] = frame.strip()
        return now_ms

    frame = build_vision_frame(
        gimbal_error["yaw_deg"],
        gimbal_error["pitch_deg"],
        target,
        laser_point,
        target_vx,
        target_vy,
        image_age_ms,
        geometry_state,
        reprojection_px,
        pose_refined,
        target_w,
        target_h,
        target_layer,
        pose_range_ms,
        distance_source,
    )
    uart.write(frame.encode())
    diagnostics["tx_frame"] = frame.strip()

    return last_lost_send_ms


# ---------------------------------------------------------------------------
# 测试模式辅助函数。
# ---------------------------------------------------------------------------


def ensure_dir(path):
    try:
        os.makedirs(path)
    except OSError:
        if not os.path.isdir(path):
            raise


def route_diagnostic_reason(
    raw_rectangle_count,
    candidate_count,
    rectangle_miss_frames,
    candidate_miss_frames,
):
    if rectangle_miss_frames >= ROUTE_DIAGNOSTICS_RECT_MISS_FRAMES:
        return "rectangle_miss:{}".format(
            rectangle_miss_frames,
        )
    if (
        raw_rectangle_count > 0
        and candidate_count == 0
        and candidate_miss_frames >= ROUTE_DIAGNOSTICS_RECT_MISS_FRAMES
    ):
        return "candidate_miss:{}".format(candidate_miss_frames)
    return None


def should_capture_route_diagnostic(
    enabled,
    armed,
    reason,
    now_ms,
    last_capture_ms,
    cooldown_ms=ROUTE_DIAGNOSTICS_COOLDOWN_MS,
):
    return bool(
        enabled
        and armed
        and reason
        and (now_ms - last_capture_ms) >= cooldown_ms
    )


def build_diagnostic_canny(gray, profile):
    kernel = OPENCV_GAUSSIAN_KERNEL
    if kernel >= 3:
        if kernel % 2 == 0:
            kernel += 1
        source = cv2.GaussianBlur(gray, (kernel, kernel), 0)
    else:
        source = gray
    low = max(1, int(profile.get("canny_low", CANNY_LOW)))
    high = max(low + 1, int(profile.get("canny_high", CANNY_HIGH)))
    return cv2.Canny(source, low, high)


def save_route_diagnostic(
    bgr,
    gray,
    raw_rectangles,
    candidates,
    diagnostics,
    light_profile,
    detection_roi,
    tracker,
    detection_mode,
    frame_count,
    laser_point,
    live_status,
    anomaly_reason,
    target_miss_frames,
    rectangle_miss_frames,
    candidate_miss_frames,
    laser_hold_frames,
):
    event_ms = int(time.ticks_ms())
    ensure_dir(ROUTE_DIAGNOSTICS_ROOT)
    event_dir = os.path.join(
        ROUTE_DIAGNOSTICS_ROOT,
        "route_{:010d}_{:06d}".format(event_ms, frame_count),
    )
    ensure_dir(event_dir)

    raw_path = os.path.join(event_dir, "raw.jpg")
    canny_path = os.path.join(event_dir, "canny.jpg")
    debug_path = os.path.join(event_dir, "debug.jpg")
    json_path = os.path.join(event_dir, "diagnostics.json")

    edges = build_diagnostic_canny(gray, light_profile)
    debug_bgr = bgr.copy()
    if detection_roi is not None:
        x, y, width, height = detection_roi
        cv2.rectangle(
            debug_bgr,
            (int(x), int(y)),
            (int(x + width), int(y + height)),
            (255, 255, 0),
            1,
        )
    if tracker.last is not None:
        draw_candidate(
            debug_bgr,
            tracker.last,
            False,
            color=(255, 255, 0),
        )
    for rectangle in raw_rectangles:
        draw_raw_rectangle(
            debug_bgr,
            rectangle,
            color=(255, 255, 255),
        )
    for candidate in candidates:
        draw_candidate(
            debug_bgr,
            candidate,
            False,
            color=(0, 255, 0),
        )
    draw_laser_prediction(
        debug_bgr,
        laser_point,
    )
    cv2.putText(
        debug_bgr,
        "ROUTE DIAG raw={} cand={} mode={} reason={}".format(
            len(raw_rectangles),
            len(candidates),
            detection_mode,
            anomaly_reason,
        ),
        (8, 24),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )

    if not cv2.imwrite(raw_path, bgr):
        raise RuntimeError("raw image write failed")
    if not cv2.imwrite(canny_path, edges):
        raise RuntimeError("canny image write failed")
    if not cv2.imwrite(debug_path, debug_bgr):
        raise RuntimeError("debug image write failed")

    last_distance_m = None
    last_candidate = None
    if tracker.last is not None:
        last_distance_m = tracker.last.get("distance_m")
        last_candidate = {
            "x": tracker.last.get("x"),
            "y": tracker.last.get("y"),
            "w": tracker.last.get("w"),
            "h": tracker.last.get("h"),
            "cx": tracker.last.get("cx"),
            "cy": tracker.last.get("cy"),
            "area": tracker.last.get("area"),
            "distance_m": tracker.last.get("distance_m"),
            "layer": tracker.last.get("layer"),
            "inner": tracker.last.get("inner"),
            "corners": tracker.last.get("corners"),
        }

    record = {
        "version": VISION_VERSION,
        "event_ms": event_ms,
        "frame_count": frame_count,
        "tracker_state": tracker.state,
        "detection_mode": detection_mode,
        "anomaly_reason": anomaly_reason,
        "target_miss_frames": target_miss_frames,
        "rectangle_miss_frames": rectangle_miss_frames,
        "candidate_miss_frames": candidate_miss_frames,
        "laser_hold_frames": laser_hold_frames,
        "detection_roi": detection_roi,
        "last_distance_m": last_distance_m,
        "raw_rectangle_count": len(raw_rectangles),
        "candidate_count": len(candidates),
        "raw_rectangles": raw_rectangles,
        "last_candidate": last_candidate,
        "laser_point": laser_point,
        "live_laser_status": live_status,
        "light_profile": light_profile,
        "diagnostics": diagnostics,
        "canny": {
            "low": light_profile.get("canny_low"),
            "high": light_profile.get("canny_high"),
            "kernel": OPENCV_GAUSSIAN_KERNEL,
        },
    }
    with open(json_path, "w") as output:
        json.dump(record, output, ensure_ascii=False, indent=2, default=str)
    print("route diagnostic:", event_dir)
    return event_dir


def append_capture_record(csv_path, record):
    file_exists = os.path.exists(csv_path)

    try:
        with open(csv_path, "a") as output:
            if not file_exists:
                output.write(
                    "index,file,mean,detected,tracked,x,y,w,h,cx,cy,white,"
                    "dark_border,area,distance_cm,laser_x,laser_y,fps,"
                    "gimbal_yaw_deg,"
                    "gimbal_pitch_deg,candidate_source,"
                    "candidate_count,best_distance_cm,distance_reject,size_reject,"
                    "center_reject,roi_reject,lost_reason,selected_mode,layer\n"
                )
            output.write(record)
    except Exception as error:
        print("CSV write failed:", error)


def new_frame_diagnostics(selected_mode):
    return {
        "selected_mode": selected_mode,
        "candidate_source": "none",
        "candidate_count": 0,
        "opencv_raw": 0,
        "opencv_count": 0,
        "best_distance_cm": 0.0,
        "distance_reject": 0,
        "size_reject": 0,
        "center_reject": 0,
        "roi_reject": 0,
        "area_reject": 0,
        "aspect_reject": 0,
        "angle_reject": 0,
        "rectangularity_reject": 0,
        "layer_reject": 0,
        "alternate_count": 0,
        "dark_border_low": 0,
        "high_res_refine": 0,
        "high_res_accept": 0,
        "absolute_reject": 0,
        "white_reject": 0,
        "candidate_gate": 0,
        "inner_hold_reject": 0,
        "light_fallback": 0,
        "lost_reason": "-",
        "tx_frame": "-",
        "detect_ms": 0.0,
        "display_ms": 0.0,
        "image_age_ms": 0.0,
        # 用于定位耗时来源的分项计时，反映每帧时间实际
        # 花在哪里；对应调试行中的 b= 字段。
        "crop_ms": 0.0,
        "cv_ms": 0.0,
        "cand_ms": 0.0,
        "profile_ms": 0.0,
        "log_ms": 0.0,
        "flush_ms": 0.0,
        "tx_ms": 0.0,
        "hi_res_search": 0,
        "hi_res_raw": 0,
        "hi_res_hit": 0,
        "hi_res_error": 0,
        "long_range_search": 0,
        "long_range_hit": 0,
        "white_low": 0,
        "white_region_fallback": 0,
        "white_region_raw": 0,
        "white_region_count": 0,
        "pitch_trim_deg": 0.0,
        "geometry_valid": 0,
        "geometry_state": 0,
        "geometry_reject": "-",
        "reprojection_px": 0.0,
        "pose_refined": 0,
        "corner_refined": 0,
        "corner_shift": 0.0,
        "spot_status": "-",
        "spot_correction": (0.0, 0.0),
        "live_laser_status": "-",
        "live_laser_ms": 0.0,
    }


def draw_candidate(img, candidate, valid, scale=1.0, color=None):
    if candidate is None:
        return

    if color is None:
        color = (0, 255, 0) if valid else (0, 0, 255)
    corners = candidate.get("corners")
    if corners is not None and len(corners) == 4:
        center_x, center_y = perspective_center_of_corners(corners)
    else:
        center_x = candidate["cx"]
        center_y = candidate["cy"]

    if corners is not None and len(corners) == 4:
        points = []
        for point in corners:
            points.append(
                (int(point[0] * scale + 0.5), int(point[1] * scale + 0.5))
            )
        polygon = np.array(points, dtype=np.int32).reshape((-1, 1, 2))
        cv2.polylines(img, [polygon], True, color, 2)
    else:
        cv2.rectangle(
            img,
            (
                int(candidate["x"] * scale + 0.5),
                int(candidate["y"] * scale + 0.5),
            ),
            (
                int((candidate["x"] + candidate["w"]) * scale + 0.5),
                int((candidate["y"] + candidate["h"]) * scale + 0.5),
            ),
            color,
            2,
        )

    cv2.drawMarker(
        img,
        (int(center_x * scale + 0.5), int(center_y * scale + 0.5)),
        color,
        markerType=cv2.MARKER_CROSS,
        markerSize=10,
        thickness=2,
    )


def draw_raw_rectangle(img, corners, scale=1.0, color=(255, 255, 255)):
    if corners is None or len(corners) != 4:
        return

    points = []
    for point in corners:
        points.append(
            (int(point[0] * scale + 0.5), int(point[1] * scale + 0.5))
        )
    polygon = np.array(points, dtype=np.int32).reshape((-1, 1, 2))
    cv2.polylines(img, [polygon], True, color, 2)


def draw_laser_prediction(img, laser_point, scale=1.0):
    if laser_point is None:
        return

    x = int(laser_point["x"] * scale)
    y = int(laser_point["y"] * scale)
    cv2.circle(
        img,
        (x, y),
        3,
        (0, 0, 255),
        thickness=-1,
        lineType=cv2.LINE_AA,
    )


def save_production_snapshot(bgr):
    """Save the current raw camera frame for a short C2 press."""
    if not PRODUCTION_SNAPSHOT_ENABLED or bgr is None:
        return None
    try:
        ensure_dir(PRODUCTION_SNAPSHOT_ROOT)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
        path = os.path.join(
            PRODUCTION_SNAPSHOT_ROOT,
            "snapshot_{}.jpg".format(stamp),
        )
        suffix = 1
        while os.path.exists(path):
            path = os.path.join(
                PRODUCTION_SNAPSHOT_ROOT,
                "snapshot_{}_{}.jpg".format(stamp, suffix),
            )
            suffix += 1
        if not cv2.imwrite(path, bgr):
            raise IOError("cv2.imwrite returned false")
        return path
    except Exception as exc:
        print("snapshot failed:", exc)
        return None


# ---------------------------------------------------------------------------
# 主程序。
# ---------------------------------------------------------------------------


class AimKeyHandler(object):
    """Short press snapshots; long press returns to the MaixCAM launcher."""

    def __init__(self):
        self._lock = threading.Lock()
        self._pressed = False
        self._long_handled = False
        self._snapshot_requested = False

    def on_key(self, key_id, state):
        key_ok = getattr(getattr(key, "Keys", object), "KEY_OK", 0x160)
        key_pressed = getattr(
            getattr(key, "State", object), "KEY_PRESSED", 1
        )
        key_released = getattr(
            getattr(key, "State", object), "KEY_RELEASED", 0
        )
        key_long = getattr(
            getattr(key, "State", object), "KEY_LONG_PRESSED", 2
        )
        if key_id != key_ok:
            return

        if state == key_pressed:
            with self._lock:
                self._pressed = True
                self._long_handled = False
            return

        if state == key_long:
            with self._lock:
                should_exit = self._pressed and not self._long_handled
                self._long_handled = True
            if should_exit:
                print("Func long press: return to launcher")
                app.set_exit_flag(True)
            return

        if state == key_released:
            with self._lock:
                request_snapshot = self._pressed and not self._long_handled
                self._pressed = False
                self._long_handled = False
                if request_snapshot:
                    self._snapshot_requested = True

    def take_snapshot_request(self):
        with self._lock:
            requested = self._snapshot_requested
            self._snapshot_requested = False
            return requested


class TargetCalibrationKeyHandler(AimKeyHandler):
    def __init__(self, session):
        super().__init__()
        self.session = session
        self.last_event = "waiting for C2"

    def on_key(self, key_id, state):
        key_pressed = getattr(
            getattr(key, "State", object), "KEY_PRESSED", 1
        )
        key_released = getattr(
            getattr(key, "State", object), "KEY_RELEASED", 0
        )
        key_long = getattr(
            getattr(key, "State", object), "KEY_LONG_PRESSED", 2
        )
        print("calibration key: id={} state={}".format(key_id, state))
        if state == key_pressed:
            self.last_event = "C2 pressed; release to save"
        elif state == key_released:
            self.last_event = "C2 released; processing"
        elif state == key_long:
            self.last_event = "C2 long press; exiting"
        super().on_key(key_id, state)


def _calibration_write_json(path, data):
    directory = os.path.dirname(path)
    if directory:
        ensure_dir(directory)
    temp_path = path + ".tmp"
    with open(temp_path, "w") as stream:
        json.dump(data, stream, indent=2, ensure_ascii=False)
        stream.write("\n")
    try:
        os.replace(temp_path, path)
    except Exception:
        with open(path, "w") as stream:
            json.dump(data, stream, indent=2, ensure_ascii=False)
            stream.write("\n")
        try:
            os.remove(temp_path)
        except Exception:
            pass


def _calibration_median(values):
    ordered = sorted(values)
    count = len(ordered)
    if count == 0:
        raise ValueError("median of empty list")
    middle = count // 2
    if count % 2:
        return float(ordered[middle])
    return 0.5 * (ordered[middle - 1] + ordered[middle])


def _calibration_fit_line(x_values, y_values):
    count = len(x_values)
    if count != len(y_values) or count < 2:
        raise ValueError("linear fit needs at least two pairs")
    mean_x = sum(x_values) / count
    mean_y = sum(y_values) / count
    denominator = sum(
        (value - mean_x) * (value - mean_x)
        for value in x_values
    )
    if denominator <= 1e-12:
        raise ValueError("range samples do not contain enough variation")
    scale = sum(
        (x_value - mean_x) * (y_value - mean_y)
        for x_value, y_value in zip(x_values, y_values)
    ) / denominator
    offset = mean_y - scale * mean_x
    return scale, offset


def _calibration_ordered_sides(corners):
    ordered = _geometry_order_quad(corners)
    top = math.hypot(
        ordered[1][0] - ordered[0][0],
        ordered[1][1] - ordered[0][1],
    )
    right = math.hypot(
        ordered[2][0] - ordered[1][0],
        ordered[2][1] - ordered[1][1],
    )
    bottom = math.hypot(
        ordered[3][0] - ordered[2][0],
        ordered[3][1] - ordered[2][1],
    )
    left = math.hypot(
        ordered[0][0] - ordered[3][0],
        ordered[0][1] - ordered[3][1],
    )
    return ordered, (top, right, bottom, left)


class TargetCalibrationSession(object):
    def __init__(self):
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.session_dir = os.path.join(
            TARGET_CALIBRATION_ROOT,
            "{}_three_distance".format(stamp),
        )
        self.image_dir = os.path.join(self.session_dir, "images")
        ensure_dir(self.image_dir)
        self.samples = []
        self.finished = False
        self.message = "place target at 0.50 m"

    @property
    def expected_distance(self):
        if len(self.samples) >= len(TARGET_CALIBRATION_DISTANCES_M):
            return None
        return TARGET_CALIBRATION_DISTANCES_M[len(self.samples)]

    def validate_target(self, target):
        if target is None or not target.get("inner"):
            return False, "inner target not locked"
        if (
            abs(float(target["cx"]) - FRAME_WIDTH * 0.5)
            > FRAME_WIDTH * TARGET_CALIBRATION_MAX_CENTER_OFFSET
        ):
            return False, "center target horizontally"
        if (
            abs(float(target["cy"]) - FRAME_HEIGHT * 0.5)
            > FRAME_HEIGHT * TARGET_CALIBRATION_MAX_CENTER_OFFSET
        ):
            return False, "center target vertically"
        ordered, sides = _calibration_ordered_sides(target["corners"])
        top, right, bottom, left = sides
        width_error = abs(top - bottom) / max(1.0, 0.5 * (top + bottom))
        height_error = abs(left - right) / max(1.0, 0.5 * (left + right))
        if width_error > TARGET_CALIBRATION_MAX_SIDE_RATIO_ERROR:
            return False, "camera not normal to target: yaw"
        if height_error > TARGET_CALIBRATION_MAX_SIDE_RATIO_ERROR:
            return False, "camera not normal to target: pitch"
        return True, "ready"

    def capture(self, bgr, target, diagnostics, known_distance):
        valid, reason = self.validate_target(target)
        if not valid:
            self.message = reason
            return False
        ordered, sides = _calibration_ordered_sides(target["corners"])
        width_px = 0.5 * (sides[0] + sides[2])
        height_px = 0.5 * (sides[1] + sides[3])
        index = len(self.samples) + 1
        stem = "{:.2f}m".format(known_distance).replace(".", "p")
        raw_path = os.path.join(
            self.image_dir,
            "{}_{}.png".format(index, stem),
        )
        if not cv2.imwrite(raw_path, bgr):
            self.message = "image write failed"
            return False
        sample = {
            "index": index,
            "known_plane_distance_m": float(known_distance),
            "image": os.path.relpath(raw_path, self.session_dir),
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "target_layer": "inner",
            "corners": [[float(x), float(y)] for x, y in ordered],
            "target_center_px": [
                float(target["cx"]),
                float(target["cy"]),
            ],
            "target_side_lengths_px": [float(value) for value in sides],
            "target_width_px": float(width_px),
            "target_height_px": float(height_px),
            "candidate_distance_m": float(target.get("distance_m", 0.0)),
            "vision_fps": float(diagnostics.get("vision_fps", 0.0)),
        }
        self.samples.append(sample)
        self.write_session()
        if len(self.samples) == len(TARGET_CALIBRATION_DISTANCES_M):
            self.message = "calculating calibration"
        else:
            self.message = "saved; move target to {:.2f} m".format(
                TARGET_CALIBRATION_DISTANCES_M[len(self.samples)]
            )
        print(
            "calibration capture {}: distance={:.2f}m "
            "width={:.2f}px height={:.2f}px image={}".format(
                index,
                known_distance,
                width_px,
                height_px,
                raw_path,
            )
        )
        return True

    def write_session(self):
        data = {
            "schema": TARGET_CALIBRATION_SCHEMA,
            "version": VISION_VERSION,
            "created_at": datetime.now().isoformat(timespec="seconds"),
            "device_id": _device_id(),
            "resolution": {
                "width": FRAME_WIDTH,
                "height": FRAME_HEIGHT,
            },
            "target": {
                "outer_width_m": TARGET_OUTER_WIDTH_M,
                "outer_height_m": TARGET_OUTER_HEIGHT_M,
                "black_border_m": BLACK_BORDER_WIDTH_M,
                "inner_width_m": (
                    TARGET_OUTER_WIDTH_M -
                    2.0 * BLACK_BORDER_WIDTH_M
                ),
                "inner_height_m": (
                    TARGET_OUTER_HEIGHT_M -
                    2.0 * BLACK_BORDER_WIDTH_M
                ),
            },
            "expected_distances_m": list(
                TARGET_CALIBRATION_DISTANCES_M
            ),
            "samples": self.samples,
        }
        _calibration_write_json(
            os.path.join(self.session_dir, "session.json"),
            data,
        )


def _device_id():
    try:
        return str(sys.device_id())
    except Exception:
        return "unknown"


def _calculate_target_calibration(session):
    inner_width_m = (
        TARGET_OUTER_WIDTH_M - 2.0 * BLACK_BORDER_WIDTH_M
    )
    inner_height_m = (
        TARGET_OUTER_HEIGHT_M - 2.0 * BLACK_BORDER_WIDTH_M
    )
    fx_samples = []
    fy_samples = []
    for sample in session.samples:
        distance_m = sample["known_plane_distance_m"]
        fx_samples.append(
            distance_m * sample["target_width_px"] / inner_width_m
        )
        fy_samples.append(
            distance_m * sample["target_height_px"] / inner_height_m
        )
    fx = _calibration_median(fx_samples)
    fy = _calibration_median(fy_samples)
    if fx <= 0.0 or fy <= 0.0:
        raise ValueError("effective focal length is invalid")
    focal_ratio_error = abs(fx - fy) / max(fx, fy)
    if focal_ratio_error > TARGET_CALIBRATION_MAX_FOCAL_RATIO_ERROR:
        raise ValueError(
            "fx/fy differ by {:.1f}%; check alignment".format(
                focal_ratio_error * 100.0
            )
        )

    cx = (FRAME_WIDTH - 1) * 0.5
    cy = (FRAME_HEIGHT - 1) * 0.5
    camera_model = PoseCamera(
        FRAME_WIDTH,
        FRAME_HEIGHT,
        fx,
        fy,
        cx,
        cy,
        (0.0, 0.0, 0.0, 0.0, 0.0),
    )
    actual_distances = []
    raw_ranges = []
    pose_depths = []
    pose_residuals = []
    for sample in session.samples:
        pose, residual, _ordered, _refined = _estimate_target_pose(
            sample["corners"],
            camera_model,
            inner_width_m * 1000.0,
            inner_height_m * 1000.0,
        )
        center_camera = pose.camera_point((
            inner_width_m * 500.0,
            inner_height_m * 500.0,
        ))
        raw_ranges.append(
            math.sqrt(
                center_camera[0] * center_camera[0] +
                center_camera[1] * center_camera[1] +
                center_camera[2] * center_camera[2]
            ) / 1000.0
        )
        pose_depths.append(center_camera[2] / 1000.0)
        pose_residuals.append(float(residual))
        actual_distances.append(sample["known_plane_distance_m"])

    scale, offset = _calibration_fit_line(raw_ranges, actual_distances)
    fitted = [scale * value + offset for value in raw_ranges]
    errors = [
        fitted_value - actual
        for fitted_value, actual in zip(fitted, actual_distances)
    ]
    max_error = max(abs(value) for value in errors)
    rms_error = math.sqrt(
        sum(value * value for value in errors) / len(errors)
    )
    if max_error > TARGET_CALIBRATION_MAX_RANGE_ERROR_M:
        raise ValueError(
            "range fit error is {:.1f} cm; check distances".format(
                max_error * 100.0
            )
        )

    for sample, raw_range, depth, residual in zip(
        session.samples,
        raw_ranges,
        pose_depths,
        pose_residuals,
    ):
        sample["effective_raw_range_m"] = raw_range
        sample["effective_pose_depth_m"] = depth
        sample["effective_pose_reprojection_px"] = residual

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return {
        "schema_version": 1,
        "camera": {
            "schema": TARGET_CALIBRATION_SCHEMA,
            "calibrated": True,
            "profile": "maixcam2-target-three-distance-{}".format(stamp),
            "calibration_method": "three_distance_frontal_target",
            "width": FRAME_WIDTH,
            "height": FRAME_HEIGHT,
            "fx": float(fx),
            "fy": float(fy),
            "cx": float(cx),
            "cy": float(cy),
            "distortion": [0.0, 0.0, 0.0, 0.0, 0.0],
            "focal_ratio_error": float(focal_ratio_error),
            "pose_reprojection_max_px": float(max(pose_residuals)),
            "image_count": len(session.samples),
            "created_at": datetime.now().isoformat(timespec="seconds"),
        },
        "range_calibration": {
            "schema": TARGET_RANGE_CALIBRATION_SCHEMA,
            "calibrated": True,
            "scale": float(scale),
            "offset_m": float(offset),
            "rms_error_m": float(rms_error),
            "max_error_m": float(max_error),
            "fit_points_m": actual_distances,
        },
        "laser": _load_existing_laser_calibration(),
    }


def _load_existing_laser_calibration():
    if os.path.isfile(CALIBRATION_JSON_PATH):
        try:
            with open(CALIBRATION_JSON_PATH, "r") as stream:
                data = json.load(stream)
            laser = data.get("laser")
            if isinstance(laser, dict):
                return laser
        except Exception:
            pass
    return {
        "calibrated": False,
        "origin_mm": list(LASER_ORIGIN_MM),
        "direction": list(LASER_DIRECTION),
    }


def _target_calibration_required():
    if TARGET_CALIBRATION_MODE == "force":
        return True
    if TARGET_CALIBRATION_MODE == "off":
        return False
    if not os.path.isfile(CALIBRATION_JSON_PATH):
        return True
    try:
        with open(CALIBRATION_JSON_PATH, "r") as stream:
            data = json.load(stream)
        camera = data.get("camera", {})
        range_cal = data.get("range_calibration", {})
        return not (
            camera.get("schema") == TARGET_CALIBRATION_SCHEMA
            and camera.get("calibrated") is True
            and int(camera.get("image_count", 0)) == 3
            and range_cal.get("schema") ==
            TARGET_RANGE_CALIBRATION_SCHEMA
            and range_cal.get("calibrated") is True
        )
    except Exception:
        return True


def _draw_target_calibration_overlay(
    display_bgr,
    target,
    session,
    target_ready,
    target_reason,
    key_event,
):
    if target is not None:
        draw_candidate(
            display_bgr,
            target,
            True,
            color=(0, 255, 0),
        )
    lines = (
        "{}  calibration {}/{}".format(
            VISION_VERSION,
            len(session.samples),
            len(TARGET_CALIBRATION_DISTANCES_M),
        ),
        (
            "place target at {:.2f} m".format(session.expected_distance)
            if session.expected_distance is not None
            else "calibration complete"
        ),
        "target: {}".format(
            "READY" if target_ready else target_reason
        ),
        "key: {}".format(key_event),
        "short=C2 save  hold=C2 exit",
        session.message,
    )
    y = 24
    for index, text in enumerate(lines):
        if index == 1:
            color = (0, 255, 0)
        elif index == 2:
            color = (0, 255, 0) if target_ready else (0, 165, 255)
        else:
            color = (255, 255, 255)
        cv2.putText(
            display_bgr,
            text,
            (8, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            1,
            cv2.LINE_AA,
        )
        y += 24


def target_calibration_main():
    session = TargetCalibrationSession()
    session.write_session()
    tracker = TargetTracker()
    key_handler = TargetCalibrationKeyHandler(session)
    key_object = None
    cam = None
    disp = None
    light_profile = PROFILE_NORMAL
    frame_count = 0
    last_capture_ms = 0
    target = None

    try:
        key_object = key.Key(key_handler.on_key)
        if hasattr(key_object, "long_press_time"):
            key_object.long_press_time(KEY_EXIT_LONG_PRESS_MS)
    except Exception as exc:
        print("Func key disabled:", exc)

    try:
        print("calibration mode:", TARGET_CALIBRATION_MODE)
        print("device:", _device_id())
        print("UART disabled during calibration")
        print("distances:", TARGET_CALIBRATION_DISTANCES_M)
        print("session:", session.session_dir)
        try:
            cam = camera.Camera(
                FRAME_WIDTH,
                FRAME_HEIGHT,
                image.Format.FMT_BGR888,
                fps=SENSOR_FPS,
                buff_num=1,
            )
        except TypeError:
            cam = camera.Camera(
                FRAME_WIDTH,
                FRAME_HEIGHT,
                image.Format.FMT_BGR888,
                fps=SENSOR_FPS,
            )
        cam.skip_frames(20)
        disp = display.Display()

        while not app.need_exit():
            frame = cam.read()
            bgr = image.image2cv(frame, ensure_bgr=False, copy=True)
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            if frame_count % PROFILE_EVERY_N_FRAMES == 0:
                light_profile = make_dynamic_profile(
                    gray,
                    None,
                    (
                        target is not None
                        and target.get("distance_m", 99.0) <= 0.70
                    ),
                    light_profile,
                )
            diagnostics = new_frame_diagnostics(
                tracker.detection_mode()
            )
            candidates = detect_candidates(
                gray,
                light_profile,
                tracker.detection_mode(),
                diagnostics,
                tracker.detection_roi(),
                None,
                frame_count,
                tracker.last,
                None,
            )
            target = tracker.update(candidates, diagnostics)
            target_ready, target_reason = session.validate_target(target)

            capture_requested = key_handler.take_snapshot_request()
            if capture_requested:
                print(
                    "calibration C2 request: target={} ready={} reason={}"
                    .format(
                        target is not None,
                        target_ready,
                        target_reason,
                    )
                )
                session.message = "C2 received: {}".format(target_reason)
            if capture_requested and not session.finished:
                now_ms = time.ticks_ms()
                if (
                    last_capture_ms != 0
                    and now_ms - last_capture_ms <
                    KEY_CALIBRATION_DEBOUNCE_MS
                ):
                    session.message = "key debounce"
                elif not target_ready:
                    session.message = target_reason
                else:
                    last_capture_ms = now_ms
                    captured = session.capture(
                        bgr,
                        target,
                        diagnostics,
                        session.expected_distance,
                    )
                    if (
                        captured
                        and len(session.samples) ==
                        len(TARGET_CALIBRATION_DISTANCES_M)
                    ):
                        try:
                            result = _calculate_target_calibration(session)
                            _calibration_write_json(
                                CALIBRATION_JSON_PATH,
                                result,
                            )
                            session.finished = True
                            session.message = "saved calibration.json"
                            session.write_session()
                            print(
                                "calibration complete: {} "
                                "fx={:.3f} fy={:.3f} "
                                "range_scale={:.6f} offset={:.4f}m".format(
                                    CALIBRATION_JSON_PATH,
                                    result["camera"]["fx"],
                                    result["camera"]["fy"],
                                    result["range_calibration"]["scale"],
                                    result["range_calibration"]["offset_m"],
                                )
                            )
                        except Exception as exc:
                            if session.samples:
                                session.samples.pop()
                            session.write_session()
                            session.message = "calibration failed: {}".format(
                                exc
                            )
                            print(session.message)

            display_bgr = bgr.copy()
            _draw_target_calibration_overlay(
                display_bgr,
                target,
                session,
                target_ready,
                target_reason,
                key_handler.last_event,
            )
            disp.show(
                image.cv2image(
                    display_bgr,
                    bgr=True,
                    copy=True,
                )
            )
            frame_count += 1
            time.sleep_ms(1)
    except (KeyboardInterrupt, SystemExit):
        print("calibration stopped")
    finally:
        session.write_session()
        if cam is not None:
            try:
                cam.close()
            except Exception:
                pass
        if disp is not None:
            try:
                disp.close()
            except Exception:
                pass
        print("calibration session:", session.session_dir)
        print("message:", session.message)


def maixcam2_main():
    serial = None
    cam = None
    disp = None
    key_handler = AimKeyHandler()
    _snapshot_key = None
    tracker = TargetTracker()
    live_laser_tracker = (
        LiveLaserSpotTracker() if LIVE_LASER_SPOT_ENABLED else None
    )
    pose_range_estimator = TargetRangeEstimator()

    try:
        _snapshot_key = key.Key(key_handler.on_key)
        if hasattr(_snapshot_key, "long_press_time"):
            _snapshot_key.long_press_time(KEY_EXIT_LONG_PRESS_MS)
    except Exception as exc:
        print("Func key disabled:", exc)

    frame_count = 0
    fps_frames = 0
    fps_start_ms = time.ticks_ms()
    fps = 0.0
    last_lost_send_ms = 0
    pitch_trim_deg = 0.0
    light_profile = PROFILE_NORMAL
    mean_brightness = 0
    snapshot_notice_until_ms = 0
    snapshot_notice_text = ""
    route_capture_armed = False
    last_route_capture_ms = -ROUTE_DIAGNOSTICS_COOLDOWN_MS
    route_rectangle_miss_frames = 0
    route_candidate_miss_frames = 0
    route_target_miss_frames = 0
    route_laser_hold_frames = 0
    laser_window_attempts = 0
    laser_window_hits = 0
    laser_hold_frames = 0
    laser_step_count = 0
    laser_jump_count = 0
    laser_max_step = 0.0
    previous_laser_point = None

    try:
        print("vision:", VISION_VERSION)
        print("device:", sys.device_id())
        print("calibration:", CALIBRATION_PROFILE)
        serial = configure_vision_uart()
        cam = camera.Camera(
            FRAME_WIDTH,
            FRAME_HEIGHT,
            image.Format.FMT_BGR888,
            fps=SENSOR_FPS,
            buff_num=1,
        )
        cam.skip_frames(20)
        if DISPLAY_ENABLED:
            disp = display.Display()
            ensure_dir(PRODUCTION_SNAPSHOT_ROOT)
        print("camera ready: {}x{}".format(FRAME_WIDTH, FRAME_HEIGHT))
        print(
            "opencv={} numpy={}".format(
                cv2.__version__, np.__version__
            )
        )
        print(
            "Func key: short press=snapshot, hold {}ms=return to launcher"
            .format(KEY_EXIT_LONG_PRESS_MS)
        )
        print(
            "Route diagnostics:",
            ROUTE_DIAGNOSTICS_ROOT
            if ROUTE_DIAGNOSTICS_ENABLED else "disabled",
        )

        while not app.need_exit():
            image_capture_ms = time.ticks_ms()
            try:
                frame = cam.read()
            except Exception as exc:
                print("camera read failed:", exc)
                time.sleep_ms(5)
                continue
            # 不使用 MaixPy 零拷贝视图。目标帧会继续参与检测、位姿、
            # 激光、叠加和异步显示；copy=True 让 NumPy 数组持有独立内存，
            # 避免相机下一帧回收底层缓冲后仍被 OpenCV/显示链路访问。
            bgr = image.image2cv(frame, ensure_bgr=False, copy=True)
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)

            if frame_count % PROFILE_EVERY_N_FRAMES == 0:
                profile_start_ms = time.ticks_ms()
                profile_roi = None
                if tracker.state == "TRACK":
                    profile_roi = make_tracking_roi(tracker.last)
                near_profile = (
                    tracker.last is not None
                    and tracker.last.get("distance_m", 99.0)
                    <= NEAR_FIXED_CANNY_DISTANCE_M
                )
                light_profile = make_dynamic_profile(
                    gray,
                    profile_roi,
                    near_profile,
                    light_profile,
                )
                mean_brightness = light_profile["mean"]
                profile_ms = time.ticks_ms() - profile_start_ms
            else:
                profile_ms = 0.0

            detection_mode = tracker.detection_mode()
            diagnostics = new_frame_diagnostics(detection_mode)
            diagnostics["profile_ms"] = float(profile_ms)
            detection_roi = tracker.detection_roi()
            raw_rectangles = (
                [] if ROUTE_DIAGNOSTICS_ENABLED else None
            )

            detect_start_ms = time.ticks_ms()
            candidates = detect_candidates(
                gray,
                light_profile,
                detection_mode,
                diagnostics,
                detection_roi,
                None,
                frame_count,
                tracker.last,
                raw_rectangles,
            )
            diagnostics["detect_ms"] = float(
                time.ticks_ms() - detect_start_ms
            )

            target = tracker.update(candidates, diagnostics)
            best_candidate = tracker.selected_candidate
            if target is not None:
                range_start_ms = time.ticks_ms()
                if update_target_pose_range(
                    target,
                    pose_range_estimator,
                    diagnostics,
                ):
                    tracker.output = target
                    if tracker.selected_candidate is not None:
                        tracker.selected_candidate["distance_m"] = (
                            target["distance_m"]
                        )
                    if tracker.last is not None:
                        tracker.last["distance_m"] = target["distance_m"]
                else:
                    target = None
                diagnostics["pose_range_ms"] = float(
                    time.ticks_ms() - range_start_ms
                )

            if target is not None:
                route_capture_armed = True
                route_target_miss_frames = 0
            else:
                route_target_miss_frames += 1
            if len(raw_rectangles or []) == 0:
                route_rectangle_miss_frames += 1
            else:
                route_rectangle_miss_frames = 0
            if (
                len(raw_rectangles or []) > 0
                and len(candidates) == 0
            ):
                route_candidate_miss_frames += 1
            else:
                route_candidate_miss_frames = 0

            predicted_target = None
            if target is None:
                predicted_target = tracker.predict_reference(time.ticks_ms())

            control_target = target
            laser_point = None
            gimbal_error = None
            live_status = "-"
            geometry_state = 0
            geometry_reject = "-"
            laser_start_ms = time.ticks_ms()

            laser_probe_target = (
                control_target
                if control_target is not None
                else (
                    best_candidate
                    if best_candidate is not None
                    else (
                        predicted_target
                        if predicted_target is not None
                        else (candidates[0] if candidates else None)
                    )
                )
            )
            if laser_probe_target is not None:
                laser_window_attempts += 1
                if live_laser_tracker is not None:
                    laser_point, live_status = live_laser_tracker.update(
                        bgr,
                        laser_probe_target,
                    )
                    if laser_point is not None:
                        if laser_point.get("held"):
                            laser_hold_frames += 1
                        else:
                            laser_window_hits += 1
                        if previous_laser_point is not None:
                            step = _distance_between(
                                (
                                    laser_point["x"],
                                    laser_point["y"],
                                ),
                                (
                                    previous_laser_point["x"],
                                    previous_laser_point["y"],
                                ),
                            )
                            laser_step_count += 1
                            laser_max_step = max(laser_max_step, step)
                            if step > 5.0:
                                laser_jump_count += 1
                        previous_laser_point = laser_point
                    if laser_point is not None and control_target is not None:
                        geometry_state = 12
                        geometry_reject = "live laser spot"
                        gimbal_error = calculate_gimbal_error(
                            control_target,
                            laser_point,
                        )
                    elif laser_point is None:
                        geometry_state = 13
                        geometry_reject = live_status
                else:
                    geometry_state = 13
                    geometry_reject = "live laser disabled"

            diagnostics["geometry_state"] = geometry_state
            diagnostics["geometry_reject"] = geometry_reject
            diagnostics["live_laser_status"] = live_status
            diagnostics["live_laser_ms"] = float(
                time.ticks_ms() - laser_start_ms
            )
            diagnostics["reprojection_px"] = (
                control_target.get("pose_reprojection_px", 0.0)
                if control_target is not None else 0.0
            )
            diagnostics["pose_refined"] = (
                control_target.get("pose_range_refined", 0)
                if control_target is not None else 0
            )

            pitch_trim_deg = update_pitch_trim(
                pitch_trim_deg,
                gimbal_error,
                tracker,
            )
            diagnostics["pitch_trim_deg"] = pitch_trim_deg
            sent_error = apply_pitch_trim(gimbal_error, pitch_trim_deg)

            image_age_ms = float(min(
                1000,
                max(0, time.ticks_ms() - image_capture_ms),
            ))
            diagnostics["image_age_ms"] = image_age_ms

            route_laser_hold_frames = (
                int(laser_point.get("held_frames", 0))
                if laser_point is not None and laser_point.get("held")
                else 0
            )
            diagnostic_reason = route_diagnostic_reason(
                len(raw_rectangles or []),
                len(candidates),
                route_rectangle_miss_frames,
                route_candidate_miss_frames,
            )
            capture_now_ms = int(time.ticks_ms())
            if should_capture_route_diagnostic(
                ROUTE_DIAGNOSTICS_ENABLED,
                route_capture_armed,
                diagnostic_reason,
                capture_now_ms,
                last_route_capture_ms,
            ):
                route_capture_armed = False
                last_route_capture_ms = capture_now_ms
                try:
                    save_route_diagnostic(
                        bgr,
                        gray,
                        raw_rectangles or [],
                        candidates,
                        diagnostics,
                        light_profile,
                        detection_roi,
                        tracker,
                        detection_mode,
                        frame_count,
                        laser_point,
                        live_status,
                        diagnostic_reason,
                        route_target_miss_frames,
                        route_rectangle_miss_frames,
                        route_candidate_miss_frames,
                        route_laser_hold_frames,
                    )
                except Exception as exc:
                    print("route diagnostic failed:", exc)

            tx_start_ms = time.ticks_ms()
            last_lost_send_ms = send_vision_frame(
                serial,
                control_target,
                laser_point,
                sent_error,
                diagnostics,
                last_lost_send_ms,
                tracker.vx,
                tracker.vy,
                image_age_ms,
                geometry_state,
                diagnostics["reprojection_px"],
                diagnostics["pose_refined"],
                control_target["w"] if control_target is not None else 0.0,
                control_target["h"] if control_target is not None else 0.0,
                (
                    2 if control_target is not None
                    and control_target.get("inner")
                    else (
                        1 if control_target is not None
                        and control_target.get("layer") == "outer"
                        else 0
                    )
                ),
                (
                    float(diagnostics.get("pose_range_ms", 0.0))
                    if control_target is not None else 0.0
                ),
                (
                    int(diagnostics.get("distance_source", 0))
                    if control_target is not None else 0
                ),
            )
            diagnostics["tx_ms"] = float(
                time.ticks_ms() - tx_start_ms
            )

            if key_handler.take_snapshot_request():
                path = save_production_snapshot(bgr)
                if path is not None:
                    print("snapshot:", path)
                    snapshot_notice_text = "snapshot saved: {}".format(
                        os.path.basename(path)
                    )
                    snapshot_notice_until_ms = (
                        time.ticks_ms() + SNAPSHOT_NOTICE_MS
                    )
                else:
                    snapshot_notice_text = "snapshot failed"
                    snapshot_notice_until_ms = (
                        time.ticks_ms() + SNAPSHOT_NOTICE_MS
                    )

            if disp is not None:
                display_bgr = bgr.copy()
                overlay_candidate = (
                    target
                    if target is not None
                    else (
                        predicted_target
                        if predicted_target is not None
                        else (
                            best_candidate
                            if best_candidate is not None
                            else (candidates[0] if candidates else None)
                        )
                    )
                )

                if DISPLAY_DRAW_FINAL_TARGET and overlay_candidate is not None:
                    if target is not None:
                        outline_color = (0, 255, 0)
                    elif (
                        predicted_target is not None
                        or tracker.state in (
                            "CONFIRM",
                            "RECAPTURE_ROI",
                            "RECAPTURE_FULL",
                        )
                    ):
                        outline_color = (0, 255, 255)
                    else:
                        outline_color = (0, 0, 255)
                    draw_candidate(
                        display_bgr,
                        overlay_candidate,
                        target is not None,
                        color=outline_color,
                    )

                if DISPLAY_DRAW_LASER_PREDICTION:
                    draw_laser_prediction(display_bgr, laser_point)

                if DISPLAY_DRAW_TARGET_TEXT:
                    if overlay_candidate is None:
                        target_text = "target none"
                    else:
                        target_text = "{} {} ({:.0f},{:.0f}) {:.1f}cm".format(
                            tracker.state,
                            overlay_candidate.get("layer", "?"),
                            overlay_candidate["cx"],
                            overlay_candidate["cy"],
                            overlay_candidate.get("distance_m", 0.0) * 100.0,
                        )
                    cv2.putText(
                        display_bgr,
                        target_text,
                        (8, 24),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        (255, 255, 255),
                        1,
                        cv2.LINE_AA,
                    )
                    cv2.putText(
                        display_bgr,
                        "fps={:.1f} cand={} laser={} {}".format(
                            fps,
                            len(candidates),
                            live_status,
                            (
                                "{:.0f},{:.0f} {}px".format(
                                    laser_point["x"],
                                    laser_point["y"],
                                    laser_point.get("pixels", 0),
                                )
                                if laser_point is not None else "-"
                            ),
                        ),
                        (8, 48),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.50,
                        (0, 255, 255),
                        1,
                        cv2.LINE_AA,
                    )
                    if (
                        snapshot_notice_text
                        and time.ticks_ms() <= snapshot_notice_until_ms
                    ):
                        cv2.putText(
                            display_bgr,
                            snapshot_notice_text,
                            (8, 72),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.50,
                            (0, 255, 0),
                            1,
                            cv2.LINE_AA,
                        )

                disp.show(
                    image.cv2image(
                        display_bgr,
                        bgr=True,
                        # Display 是异步消费者；复制后其底层内存不依赖
                        # 下一轮循环的局部数组或 MaixPy 帧缓存生命周期。
                        copy=True,
                    )
                )

            frame_count += 1
            fps_frames += 1
            now_ms = time.ticks_ms()
            elapsed = now_ms - fps_start_ms
            if elapsed >= 1000:
                fps = fps_frames * 1000.0 / elapsed
                fps_frames = 0
                fps_start_ms = now_ms
                laser_hit_rate = (
                    laser_window_hits * 100.0 / laser_window_attempts
                    if laser_window_attempts else 0.0
                )
                print(
                    "frame={} fps={:.1f} state={} cand={} "
                    "detect={:.1f}ms pose={:.1f}ms age={:.1f}ms "
                    "target={} live={} laser={} hit={:.1f}%({}/{}) "
                    "hold={} "
                    "jump>5={}/{} maxstep={:.1f}px".format(
                        frame_count,
                        fps,
                        tracker.state,
                        len(candidates),
                        diagnostics["detect_ms"],
                        diagnostics.get("pose_range_ms", 0.0),
                        image_age_ms,
                        (
                            "{} {:.0f}cm".format(
                                target["layer"],
                                target["distance_m"] * 100.0,
                            )
                            if target is not None else "none"
                        ),
                        live_status,
                        (
                            "({:.1f},{:.1f}) {}px dens={:.2f}".format(
                                laser_point["x"],
                                laser_point["y"],
                                laser_point.get("pixels", 0),
                                laser_point.get("density", 0.0),
                            )
                            if laser_point is not None else "-"
                        ),
                        laser_hit_rate,
                        laser_window_hits,
                        laser_window_attempts,
                        laser_hold_frames,
                        laser_jump_count,
                        laser_step_count,
                        laser_max_step,
                    )
                )
                laser_window_attempts = 0
                laser_window_hits = 0
                laser_hold_frames = 0
                laser_step_count = 0
                laser_jump_count = 0
                laser_max_step = 0.0

            if frame_count % GC_EVERY_N_FRAMES == 0:
                gc.collect()
            pace_frame(now_ms)

    except (KeyboardInterrupt, SystemExit):
        print("vision stopped")
    except BaseException as exc:
        print("vision fatal:", repr(exc))
        raise
    finally:
        if serial is not None:
            try:
                serial.close()
            except Exception:
                pass
        if cam is not None:
            try:
                cam.close()
            except Exception:
                pass
        if disp is not None:
            try:
                disp.close()
            except Exception:
                pass

if __name__ == "__main__":
    if _target_calibration_required():
        target_calibration_main()
    else:
        maixcam2_main()
