# ============================================================
# config.py
# 全项目可调参数集中管理
#
# 相机标定与运行参数均在此文件维护。
# ============================================================


# ============================================================
# 1. Debug 开关
# ============================================================

# 调试模式：
#   0 比赛：不画图，只周期打印 FPS
#   1 跟踪：画绿十字（跟踪输出）；状态 / 颜色变化实时打印；
#           周期打印 FPS、状态帧数、检测漏斗、解算输出、HINT（自动诊断瓶颈）
#   2 调参：在 1 的基础上画红 / 蓝框（通过筛选的灯条）+ 黄线（去重后候选对）；
#           额外打印最佳对各项得分（SCORE）与最后一帧每个亮斑的数值（BLOB）
#           真实灯条没被框住 = 被剔除，按坐标在 BLOB 行查原因
DEBUG_MODE = 2

# 周期打印间隔（ms）；漏斗数字是该周期内的每帧平均
DEBUG_PRINT_INTERVAL_MS = 5000

# True：把每帧发送的 MAVLink 帧以十六进制打印（通信联调专用，会刷屏）
DEBUG_PRINT_HEX_FRAME = False


# ============================================================
# 2. 颜色阈值
# ============================================================

# 灯条提取方式：
#   "GRAY"：亮度阈值提取 + 独立判色（参考华南师范，抗过曝，默认）
#   "LAB" ：旧方式，红 / 蓝 LAB 阈值直接提取（保留做对照与回退）
LIGHT_EXTRACT_MODE = "GRAY"

# GRAY 模式：亮度提取阈值（L 通道，0~100）
# 华南师范 binary_thres=160（0~255 灰度）约对应 L≈65
LIGHT_L_MIN = 25

# GRAY 模式判色：
# 采样区 = blob 外框向外扩 COLOR_ROI_PAD 像素，且只统计 L >= COLOR_SAMPLE_L_MIN 的像素
COLOR_ROI_PAD = 2
COLOR_SAMPLE_L_MIN = 25
# 红蓝通道均值差（0~255）至少这么大才判色，否则视为白光 / 杂色丢弃（参考武科）
COLOR_DIFF_MIN = 20

# LAB 模式沿用（OpenMV IDE 阈值编辑器格式：(L_min, L_max, A_min, A_max, B_min, B_max)）
# L：亮度   A：负值偏绿，正值偏红   B：负值偏蓝，正值偏黄
RED_THRESHOLD = (10, 100, 20, 127, -30, 127)
BLUE_THRESHOLD = (36, 100, -60, 80, -128, 0)


# ============================================================
# 3. 灯条粗筛参数
# ============================================================

# 远距离灯条像素很少，所以这里必须放宽
MIN_PIXELS = 3

# 灯条长边至少几个像素
MIN_LIGHT_LEN = 3

# 只用于排除特别明显的块状区域（圆形、方形光斑）
MIN_ELONGATION = 0.30

# 灯条宽长比（短边 / 长边，用 blob 旋转矩形长短轴），华南师范 0.1~0.4
# 远距离灯条只有 1~2 像素宽，上限放宽
MIN_LIGHT_RATIO = 0.08
MAX_LIGHT_RATIO = 0.50

# 灯条填充率 = blob.solidity()，华南师范 min_fill_ratio=0.8
# GRAY 模式下 blob 实心，初始 0.75，标定后向 0.8 收紧；LAB 模式需降到 0.6 左右
MIN_FILL_RATIO = 0.75

# 像素数低于此值不做宽长比 / 填充率判断（远距离量化误差太大）
SHAPE_CHECK_MIN_PIXELS = 15


# ============================================================
# 4. 灯条配对硬约束（只拦截明显不合理的组合，留足余量）
# ============================================================

# 两灯条最大允许角度差
MAX_ANGLE_DIFF_DEG = 35.0

# 两灯条最大长度差比例
MAX_LENGTH_DIFF_RATIO = 0.50

# 两灯条法线方向最小 / 最大间距（空隙 / 平均灯长）
MIN_NORMAL_RATIO = 1.0
MAX_NORMAL_RATIO = 3.0

# 最大倾斜角 = atan(沿灯条方向错位 / 两灯条法向距离)，同济 uav.yaml 为 25°
MAX_TILT_DEG = 25.0


# ============================================================
# 5. 几何评分参数（只用于红蓝二选一 / 去重排序）
#
# 各项得分 = 1 - 实测值 / 对应硬约束上限，上限处为 0
# ============================================================

# 理想情况下：两灯条间距 / 平均灯条长度
IDEAL_NORMAL_RATIO = 2.4

# 权重：(倾斜 tilt, 间距 distance, 长度 length, 角度差 angle)，内部自动归一化
PAIR_WEIGHTS = (0.35, 0.25, 0.25, 0.15)

# 平均灯长（px）低于此值时去掉角度项：像素太少，rotation() 基本是噪声
ANGLE_SCORE_MIN_LEN = 8

# 最低几何得分：硬约束已负责拦截，这里只做兜底，偶发伪对交给跟踪器 confirm_frames
MIN_PAIR_SCORE = 0.40


# ============================================================
# 6. 跟踪器参数
#
# 用法：MotionTracker(**config.TRACKER_PARAMS)
# 各参数含义见 armor_tracker.py 与
# "OpenMV装甲板独立跟踪与运动数据说明.md"
# ============================================================

TRACKER_PARAMS = {
    # 新目标连续 3 帧运动一致才正式锁定
    "confirm_frames": 3,

    # 已锁定目标最多允许连续 4 帧没有正常匹配
    "max_lost_frames": 4,

    # 初次捕获阶段（还没有可靠速度，门限放宽）
    "acquire_base_gate": 35.0,
    "acquire_size_factor": 1.20,
    "acquire_speed_factor": 0.80,
    "acquire_max_gate": 110.0,

    # 正式跟踪阶段
    "track_base_gate": 10.0,
    "track_size_factor": 0.60,
    "track_speed_factor": 0.90,
    "track_max_gate": 100.0,

    # Alpha-Beta 滤波器
    "track_alpha": 0.70,
    "track_beta": 0.20,

    # 候选速度平滑
    "pending_velocity_alpha": 0.60,

    # 丢失时速度衰减
    "lost_velocity_decay": 0.92,

    # 单次预测最大 dt
    "track_max_dt_ms": 150,
}


# ============================================================
# 7. 装甲板真实尺寸（距离解算用）
#
# !! 当前是估计值，必须用已知距离实测标定后修正 !!
#
# 标定方法：
#   把装甲板放在已知距离 D（米），读出画面中的 spacing_px，
#   则 REAL_LIGHT_SPACING_MM = spacing_px * D * 1000 / FX
# ============================================================

# 两根灯条中心之间的真实距离（mm）
REAL_LIGHT_SPACING_MM = 135.0

# 单根灯条的真实长度（mm）
REAL_LIGHT_LEN_MM = 55.0

# 距离解算方法：
#   "SPACING"：用两灯条中心距（受目标偏航影响，默认）
#   "LENGTH" ：用灯条长度（受目标俯仰影响）
DISTANCE_METHOD = "SPACING"

# 距离低通系数（0~1，越大越相信新测量）
DISTANCE_EMA_ALPHA = 0.30


# ============================================================
# 8. 镜头畸变
# ============================================================

# True：对目标中心点做单点去畸变（开销可忽略）
#       同时用中心处的径向尺度一阶修正灯条像素尺寸
UNDISTORT = True

# 迭代去畸变的迭代次数
UNDISTORT_ITERATIONS = 10


# ============================================================
# 9. 通信（MAVLink v2 over UART）
# ============================================================

# !! 需按 OpenMV Pro Plus 实际引脚排布核对 !!
UART_PORT = 3
UART_BAUD = 115200

# MAVLink 身份
MAV_SYSTEM_ID = 1
MAV_COMPONENT_ID = 100        # MAV_COMP_ID_CAMERA

# LANDING_TARGET 发送间隔下限（ms）。0 表示每帧都发
SEND_INTERVAL_MS = 0

# True：目标丢失时也发送 LANDING_TARGET（position_valid=0，
#       target_num 携带 LOST 状态），让下位机知道目标消失。
# 注意：标准 PX4 精准降落会把任何 LANDING_TARGET 当作有效检测，
#       接 PX4 原生功能时应改为 False。
SEND_WHEN_LOST = False

# True：周期性发送 HEARTBEAT，方便 QGC / Mission Planner 自动识别
SEND_HEARTBEAT = True
HEARTBEAT_INTERVAL_MS = 1000

# True：裁掉载荷末尾的 0 字节（MAVLink v2 标准截断，省带宽）
TRIM_PAYLOAD = False

# LANDING_TARGET.frame：MAV_FRAME_BODY_FRD = 12
# XYZ以机体前/右/下表达；相机下视安装外参见下面第11节。
LANDING_TARGET_FRAME = 12

# PX4 1.17原生LANDING_TARGET仅支持LOCAL_NED有效绝对位置，
# 这里没有无人机NED位置/姿态输入，故默认走angle_x/angle_y角度通道。
# 仅自定义接收器明确支持BODY_FRD时才可改True。
LANDING_TARGET_POSITION_VALID = False

# LANDING_TARGET.type：LANDING_TARGET_TYPE_VISION_OTHER = 3
LANDING_TARGET_TYPE = 3


# ============================================================
# 10. 摄像头
# ============================================================

# 关闭自动曝光后的固定曝光时间（us）
EXPOSURE_US = 2500


# ============================================================
# 11. OV7725 标定与下视安装
# ============================================================
# 标定来源：camera calibration/ov7725/calibration_output/camera_calibration.json
IMAGE_WIDTH, IMAGE_HEIGHT = 320, 240
FX = 279.379031979934
FY = 281.6769453022932
CX = 161.24739404912336
CY = 129.61683627115738
# OpenCV 畸变系数顺序为 k1、k2、p1、p2、k3。
DIST_COEFFS = (0.1943133274712895, -0.8977643403253237,
               0.0039043939084161807, -0.0030722701159781466,
               1.2404505846773004)

# 光学坐标为画面右、画面下、光轴前，机体系为前、右、下。
# 镜头正下视，机头方向对应画面右上。
CAMERA_ROTATION_BC = (
    (0.8533090237906401, -0.5214055138924643, 0.0),
    (0.5214055138924643, 0.8533090237906401, 0.0),
    (0.0, 0.0, 1.0),
)
CAMERA_ORIENTATION_CONFIRMED = False
CAMERA_POS_B_M = (0.0065, 0.0180, 0.0430)  # 机体参考点到相机光心的实测偏移 (前, 右, 下)，单位 m
