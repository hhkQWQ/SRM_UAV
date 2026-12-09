"""OV7725 USB 台架配置。长度 m，速度 m/s；姿态输入使用度。"""
BENCH_ENABLE = True
# 无飞控输入时的固定假设：roll/pitch/yaw，NED 速度。不会接收或发送 MAVLink。
BENCH_ATTITUDE_DEG = (0., 0., 0.)
BENCH_VELOCITY_NED_MPS = (0., 0., 0.)

# 两灯条中心线间距 0.135 m，上下端点间距 0.055 m。
# 点序左上、右上、右下、左下；T 的 +z 指向板内，原点为板中心。
TARGET_POINTS_T_M = (
    (-0.0675, -0.0275, 0.), (0.0675, -0.0275, 0.),
    (0.0675, 0.0275, 0.), (-0.0675, 0.0275, 0.),
)
MODEL_CONFIRMED = True
IMAGE_WIDTH, IMAGE_HEIGHT = 320, 240
# 标定来源：camera calibration/ov7725/calibration_output/camera_calibration.json
INTRINSICS = (279.379031979934, 281.6769453022932,
              161.24739404912336, 129.61683627115738)
DIST_COEFFS = (0.1943133274712895, -0.8977643403253237,
               0.0039043939084161807, -0.0030722701159781466,
               1.2404505846773004)
CALIBRATION_CONFIRMED = True

# 镜头正下视，机头方向对应画面右上。
# p_B = R_BC * p_C + T_BC_M；机体系 FRD 为前、右、下。
R_BC = (
    (0.8533090237906401, -0.5214055138924643, 0.0),
    (0.5214055138924643, 0.8533090237906401, 0.0),
    (0.0, 0.0, 1.0),
)
T_BC_M = (0.0065, 0.0180, 0.0430)  # 机体参考点到相机光心的实测偏移 (前, 右, 下)，单位 m
EXTRINSICS_CONFIRMED = True  # 仍须与实际安装方向、光心位置核对
HORIZONTAL_TARGET = True  # 水平朝上靶；法向先验来自固定台架姿态

UNDISTORT_ITERATIONS, REFINE_ITERATIONS = 8, 6
MIN_QUAD_AREA_PX2, MIN_EDGE_PX = 40., 3.
MIN_DEPTH_M, MAX_DEPTH_M = 0.10, 8.0
MAX_REPROJECTION_PX, MAX_NORMAL_TILT_DEG = 2.0, 35.0
CONFIRM_FRAMES, MAX_LOST_FRAMES = 3, 4
MAX_PREDICTION_MS = 250
TRACK_ALPHA, TRACK_BETA = 0.70, 0.20
POSITION_ALPHA, POSITION_JUMP_M = 0.65, 0.50
POSE_CONFIRM_FRAMES = 3

# 沿用原控制器参数；这些参数仍需实际系统整定。
TARGET_HEIGHT_M = 1.0
KP_XY, KP_Z = 0.45, 0.35
MAX_SPEED_XY, MAX_SPEED_Z = 0.30, 0.15
MAX_ACCEL_XY, MAX_ACCEL_Z = 0.50, 0.30
ARRIVAL_XY_M, ARRIVAL_Z_M, ARRIVAL_DWELL_MS = 0.05, 0.05, 700
DESCENT_XY_ENTER_M, DESCENT_XY_EXIT_M = 0.10, 0.16
DESCENT_IMAGE_MARGIN_PX = 12.
CONTROL_INTERVAL_MS, LOST_BRAKE_MS = 50, 800

DEBUG_MODE = 1  # 0 不画；1 中心、帧率和状态；2 增加检测框
DEBUG_PRINT_INTERVAL_MS = 500
EXPOSURE_US, CAMERA_SETTLE_MS = 2500, 1500
TARGET_COLOR = "ANY"  # ANY / RED / BLUE
LIGHT_EXTRACT_MODE = "GRAY"  # GRAY / LAB
LIGHT_L_MIN = 25
COLOR_ROI_PAD, COLOR_SAMPLE_L_MIN, COLOR_DIFF_MIN = 2, 25, 20
RED_THRESHOLD = (10, 100, 20, 127, -30, 127)
BLUE_THRESHOLD = (36, 100, -60, 80, -128, 0)
MIN_PIXELS, MIN_LIGHT_LEN, MIN_ELONGATION = 3, 3, 0.30
MIN_LIGHT_RATIO, MAX_LIGHT_RATIO, MIN_FILL_RATIO = 0.08, 0.50, 0.75
SHAPE_CHECK_MIN_PIXELS = 15
MAX_ANGLE_DIFF_DEG, MAX_LENGTH_DIFF_RATIO = 35., 0.50
MIN_NORMAL_RATIO, MAX_NORMAL_RATIO, MAX_TILT_DEG = 1., 3., 25.
IDEAL_NORMAL_RATIO = 2.4
PAIR_WEIGHTS = (0.35, 0.25, 0.25, 0.15)
ANGLE_SCORE_MIN_LEN, MIN_PAIR_SCORE = 8, 0.40


def calibration_ready():
    import math
    if not CALIBRATION_CONFIRMED:
        return False
    try:
        return (len(INTRINSICS) == 4 and len(DIST_COEFFS) == 5
                and all(math.isfinite(v) for v in tuple(INTRINSICS) + tuple(DIST_COEFFS))
                and min(INTRINSICS[:2]) > 0)
    except (TypeError, ValueError):
        return False


def readiness_errors():
    import math
    from pose_solver import rotation_valid
    errors = []
    limits = (TARGET_HEIGHT_M, KP_XY, KP_Z, MAX_SPEED_XY, MAX_SPEED_Z,
              MAX_ACCEL_XY, MAX_ACCEL_Z, ARRIVAL_XY_M, ARRIVAL_Z_M,
              DESCENT_XY_ENTER_M, DESCENT_XY_EXIT_M)
    if not all(math.isfinite(v) and v > 0 for v in limits):
        errors.append("CONTROL_LIMITS_INVALID")
    elif LOST_BRAKE_MS < 1000 * max(MAX_SPEED_XY / MAX_ACCEL_XY,
                                   MAX_SPEED_Z / MAX_ACCEL_Z):
        errors.append("BRAKE_WINDOW_TOO_SHORT")
    if (DESCENT_XY_ENTER_M > DESCENT_XY_EXIT_M
            or DESCENT_XY_ENTER_M < ARRIVAL_XY_M
            or not math.isfinite(DESCENT_IMAGE_MARGIN_PX)
            or not 0 <= DESCENT_IMAGE_MARGIN_PX < min(IMAGE_WIDTH, IMAGE_HEIGHT) * .5
            or POSE_CONFIRM_FRAMES < 2 or ARRIVAL_DWELL_MS <= 0
            or CONTROL_INTERVAL_MS <= 0 or CONTROL_INTERVAL_MS > 250):
        errors.append("CONTROL_GATES_INVALID")
    if not MODEL_CONFIRMED or TARGET_POINTS_T_M is None:
        errors.append("MODEL_UNCONFIRMED")
    if not CALIBRATION_CONFIRMED:
        errors.append("CALIBRATION_UNCONFIRMED")
    elif not calibration_ready():
        errors.append("CALIBRATION_INVALID")
    if not EXTRINSICS_CONFIRMED or T_BC_M is None:
        errors.append("EXTRINSICS_UNCONFIRMED")
    elif (not rotation_valid(R_BC) or len(T_BC_M) != 3
          or not all(math.isfinite(v) for v in T_BC_M)):
        errors.append("EXTRINSICS_INVALID")
    if (len(BENCH_ATTITUDE_DEG) != 3 or len(BENCH_VELOCITY_NED_MPS) != 3
            or not all(math.isfinite(v) for v in
                       tuple(BENCH_ATTITUDE_DEG) + tuple(BENCH_VELOCITY_NED_MPS))):
        errors.append("BENCH_INPUT_INVALID")
    return errors
