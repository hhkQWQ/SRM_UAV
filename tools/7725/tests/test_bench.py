"""电脑端回归测试；不要复制此目录到 OpenMV。"""
import ast
from collections import namedtuple
import contextlib
import importlib
import io
import math
import os
from pathlib import Path
import sys
import types
import unittest

APP = Path(__file__).resolve().parents[1] / "PnP"
REFERENCE = os.environ.get("OV7725_REFERENCE_DIR")
MODULES = tuple(path.stem for path in APP.glob("*.py"))
IDENTITY = ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))
TEST_INTRINSICS = (300., 300., 160., 120.)


class FakeTime(types.ModuleType):
    PERIOD = 1 << 30

    def __init__(self):
        super().__init__("time")
        self.us = 0

    def ticks_us(self):
        return self.us % self.PERIOD

    def ticks_diff(self, current, previous):
        return (current - previous + self.PERIOD // 2) % self.PERIOD - self.PERIOD // 2


NativeBlob = namedtuple("Blob", (
    "x y w h cx cy pixels rotation code count perimeter roundness "
    "x_hist_bins y_hist_bins corners min_corners cxf cyf elongation area density compactness rect"
))
NativeStatistics = namedtuple("Statistics", (
    "mean median mode stdev min max lq uq "
    "l_mean l_median l_mode l_stdev l_min l_max l_lq l_uq "
    "a_mean a_median a_mode a_stdev a_min a_max a_lq a_uq "
    "b_mean b_median b_mode b_stdev b_min b_max b_lq b_uq"
))
NativeLine = namedtuple("Line", "x1 y1 x2 y2")


def Blob(top, bottom, color="RED"):
    """5.0.0 的属性元组及整数角点，不提供旧版 Blob 方法。"""
    dx, dy = bottom[0] - top[0], bottom[1] - top[1]
    length = math.hypot(dx, dy)
    normal = (dy / length, -dx / length)
    corners = tuple((round(point[0] + sign * normal[0]),
                     round(point[1] + sign * normal[1]))
                    for point, sign in ((top, -1), (top, 1), (bottom, 1), (bottom, -1)))
    x, y = (min(point[axis] for point in corners) for axis in (0, 1))
    w, h = max(point[0] for point in corners) - x + 1, max(point[1] for point in corners) - y + 1
    cxf, cyf = ((top[axis] + bottom[axis]) * .5 for axis in (0, 1))
    area, pixels, perimeter = w * h, int(w * h * .95), 2 * (w + h)
    return NativeBlob(x, y, w, h, round(cxf), round(cyf), pixels,
                      math.atan2(dy, dx), 1 if color == "RED" else 2, 1,
                      perimeter, .1, (), (), corners, corners, cxf, cyf,
                      .9, area, pixels / area, pixels * 4 * math.pi / perimeter**2,
                      (x, y, w, h))


def blob_axis_lines(blob):
    # 对应 5.0.0 py_get_axis_midpoints：相邻角点中点，C 整数除法向零截断。
    corners = blob.min_corners
    midpoints = tuple(tuple(int((corners[i][axis] + corners[(i + 1) % 4][axis]) / 2)
                            for axis in (0, 1)) for i in range(4))
    first, second = NativeLine(*(midpoints[0] + midpoints[2])), NativeLine(*(midpoints[1] + midpoints[3]))
    length_first = math.hypot(first.x2 - first.x1, first.y2 - first.y1)
    length_second = math.hypot(second.x2 - second.x1, second.y2 - second.y1)
    return (first, second) if length_first >= length_second else (second, first)


def blob_solidity(blob):
    corners = blob.min_corners
    area = sum(corners[i][0] * corners[(i + 1) % 4][1]
               - corners[i][1] * corners[(i + 1) % 4][0] for i in range(4)) * .5
    return min(blob.pixels / area, 1.) if area else 0.


class FakeImage:
    def __init__(self, blobs=()):
        self.blobs = list(blobs)
        self.crosses = []
        self.strings = []
        self.rectangles = []
        self.lines = []

    def width(self):
        return 320

    def height(self):
        return 240

    def find_blobs(self, *args, **kwargs):
        return self.blobs

    def get_statistics(self, thresholds, roi):
        cx = roi[0] + roi[2] * .5
        blob = min(self.blobs, key=lambda item: abs(item.cx - cx))
        values = [0] * len(NativeStatistics._fields)
        values[0] = values[8] = 70
        values[16] = 50 if blob.code & 1 else -50
        return NativeStatistics(*values)

    @staticmethod
    def _coordinates(value, length):
        # OpenMV 5.0.0 先读取坐标元组；旧版的独立整数参数必须报错。
        if not isinstance(value, (tuple, list)):
            raise TypeError("object '%s' isn't a tuple or list" % type(value).__name__)
        if len(value) != length:
            raise ValueError("expected %d coordinates" % length)
        if not all(isinstance(item, int) for item in value):
            raise TypeError("drawing coordinates must be integers")
        return tuple(value)

    def draw_cross(self, position, *args, **kwargs):
        self.crosses.append(self._coordinates(position, 2))

    def draw_string(self, position, text, *args, **kwargs):
        position = self._coordinates(position, 2)
        if not isinstance(text, str):
            raise TypeError("text must be a string")
        self.strings.append((position, text))

    def draw_rectangle(self, rectangle, *args, **kwargs):
        self.rectangles.append(self._coordinates(rectangle, 4))

    def draw_line(self, line, *args, **kwargs):
        self.lines.append(self._coordinates(line, 4))


class FakeSensor(types.ModuleType):
    OV7725, RGB565, QVGA = 0x77, 2, 8
    IOCTL_GET_NIGHT_MODE, IOCTL_SET_NIGHT_MODE = 1, 2

    def __init__(self, clock):
        super().__init__("sensor")
        self.clock = clock
        self.period_us = 33333
        self.callback = None
        self.night_mode = True
        self.exposure = 0
        self.captures = 0
        self.stop_after = None
        self.vsync_enabled = True
        self.img = FakeImage()

    def reset(self):
        pass

    def get_id(self):
        return self.OV7725

    def set_pixformat(self, value):
        self.pixformat = value

    def get_pixformat(self):
        return self.pixformat

    def set_framesize(self, value):
        self.framesize = value

    def width(self):
        return 320

    def height(self):
        return 240

    def set_auto_gain(self, value):
        self.auto_gain = value

    def set_auto_whitebal(self, value):
        self.auto_whitebal = value

    def set_auto_exposure(self, value, exposure_us):
        self.auto_exposure = value
        self.exposure = max(24, int(exposure_us // 24) * 24)

    def get_exposure_us(self):
        return self.exposure

    def ioctl(self, operation, *args):
        if operation == self.IOCTL_SET_NIGHT_MODE:
            self.night_mode = args[0]
        return self.night_mode

    def set_vsync_callback(self, callback):
        self.callback = callback

    def skip_frames(self, count=0, time=0):
        self.clock.us += time * 1000
        for _ in range(count):
            self.snapshot()

    def snapshot(self):
        if self.stop_after is not None and self.captures >= self.stop_after:
            raise KeyboardInterrupt
        self.clock.us += self.period_us
        self.captures += 1
        if self.callback and self.vsync_enabled:
            self.callback(1)
            self.callback(0)
        return self.img


@contextlib.contextmanager
def environment():
    names = MODULES + ("time", "sensor", "image", "micropython")
    saved = {name: sys.modules.get(name) for name in names}
    for name in names:
        sys.modules.pop(name, None)
    clock = FakeTime()
    sensor = FakeSensor(clock)
    image = types.ModuleType("image")
    image.lab_to_rgb = lambda lab: (230, 30, 10) if lab[1] > 0 else (10, 30, 230)
    image.get_major_axis_line = lambda blob: blob_axis_lines(blob)[0]
    image.get_minor_axis_line = lambda blob: blob_axis_lines(blob)[1]
    image.get_solidity = blob_solidity
    micropython = types.ModuleType("micropython")
    micropython.alloc_emergency_exception_buf = lambda size: None
    sys.modules.update(time=clock, sensor=sensor, image=image, micropython=micropython)
    sys.path.insert(0, str(APP))
    try:
        yield types.SimpleNamespace(clock=clock, sensor=sensor,
                                    C=importlib.import_module("config"),
                                    main=importlib.import_module("main"),
                                    pose=importlib.import_module("pose_solver"),
                                    servo=importlib.import_module("visual_servo"),
                                    tracker=importlib.import_module("target_tracker"),
                                    detector=importlib.import_module("armor_detect"))
    finally:
        sys.path.remove(str(APP))
        for name in names:
            sys.modules.pop(name, None)
            if saved[name] is not None:
                sys.modules[name] = saved[name]


def calibrate(env):
    env.C.CALIBRATION_CONFIRMED = True
    env.C.INTRINSICS = TEST_INTRINSICS
    env.C.DIST_COEFFS = (0., 0., 0., 0., 0.)


def target_image(env, translation=(.0425, .0275, 1.5), color="RED"):
    solver = env.pose.PlanarPoseSolver(env.C.TARGET_POINTS_T_M)
    points = [solver.project(tuple(point[i] + translation[i] for i in range(3)))
              for point in env.C.TARGET_POINTS_T_M]
    return FakeImage((Blob(points[0], points[3], color),
                      Blob(points[1], points[2], color)))


def observation(now_ms, position=(.1, -.1, 1.2), state="MEASURED", generation=1,
                center=(160., 120.)):
    return {"position": position, "state": state, "generation": generation,
            "center": center, "size": 30., "measurement_ms": now_ms, "age_ms": 0}


class BenchTests(unittest.TestCase):
    def test_v5_blob_and_statistics_are_attribute_tuples(self):
        blob = Blob((40, 30), (40, 50))
        stats = FakeImage((blob,)).get_statistics([], blob.rect)
        self.assertIsInstance(blob, tuple)
        self.assertEqual(blob[6], blob.pixels)
        self.assertEqual(stats[8], stats.l_mean)
        self.assertEqual(stats[16], stats.a_mean)
        self.assertEqual(stats[24], stats.b_mean)
        for value in (blob.pixels, blob.x, blob.w, blob.cx, blob.code,
                      blob.elongation, blob.rotation, stats.l_mean, stats.a_mean, stats.b_mean):
            self.assertFalse(callable(value))
        with self.assertRaisesRegex(TypeError, "not callable"):
            blob.pixels()
        for old_method in ("major_axis_line", "minor_axis_line", "solidity"):
            self.assertFalse(hasattr(blob, old_method))

    def test_v5_geometry_helpers_and_shape_filters(self):
        with environment() as env:
            blob = Blob((40, 30), (40, 50))
            self.assertEqual(blob_axis_lines(blob), ((40, 30, 40, 50), (41, 40, 39, 40)))
            self.assertEqual(blob_solidity(blob), 1.)
            self.assertIsNone(env.detector.is_light_strip(blob))
            self.assertEqual(env.detector.is_light_strip(blob._replace(pixels=2)), "size")
            self.assertEqual(env.detector.is_light_strip(blob._replace(elongation=.1)), "size")
            self.assertAlmostEqual(blob_solidity(blob._replace(pixels=20)), .5)
            self.assertEqual(env.detector.is_light_strip(blob._replace(pixels=20)), "fill")
            square = blob._replace(min_corners=((30, 30), (40, 30), (40, 40), (30, 40)))
            self.assertEqual(env.detector.is_light_strip(square), "ratio")

    def test_v5_red_blue_pipeline_in_gray_and_lab(self):
        for mode in ("GRAY", "LAB"):
            for color in ("RED", "BLUE"):
                with self.subTest(mode=mode, color=color), environment() as env:
                    calibrate(env)
                    env.C.LIGHT_EXTRACT_MODE, env.C.DEBUG_MODE = mode, 2
                    img = target_image(env, color=color)
                    red, blue = env.detector.detect_lights(img)
                    self.assertEqual((len(red), len(blue)), (2, 0) if color == "RED" else (0, 2))
                    self.assertEqual(len(env.detector.blob_log), 2)
                    solver, _ = env.main.build_solver()
                    tracker, servo = env.tracker.TargetTracker(), env.servo.VisualServo()
                    previous = previous_color = None
                    for now in range(0, 651, 50):
                        result, previous, previous_color = env.main.process_frame(
                            img, now, solver, tracker, env.main.bench_quaternion(), True,
                            previous, previous_color)
                        output = servo.update(result["track"], now, True, 0.)
                    self.assertEqual(result["detection"]["color"], color)
                    self.assertTrue(result["pose"]["valid"])
                    self.assertEqual(result["track"]["state"], "MEASURED")
                    self.assertGreater(output["velocity"][0], 0.)
                    self.assertGreater(output["velocity"][1], 0.)

    def test_v5_lab_merged_threshold_code(self):
        with environment() as env:
            env.C.LIGHT_EXTRACT_MODE = "LAB"
            img = target_image(env)
            img.blobs = [blob._replace(code=3) for blob in img.blobs]
            red, blue = env.detector.detect_lights(img)
            self.assertEqual((len(red), len(blue)), (2, 2))

    def test_v5_drawing_rejects_scalar_coordinates(self):
        img = FakeImage()
        for draw, args in ((img.draw_string, (2, 2, "BENCH")),
                           (img.draw_cross, (160, 120)),
                           (img.draw_line, (10, 20, 30, 40)),
                           (img.draw_rectangle, (10, 20, 30, 40))):
            with self.subTest(method=draw.__name__):
                with self.assertRaisesRegex(TypeError, "isn't a tuple or list"):
                    draw(*args)
        with self.assertRaisesRegex(TypeError, "must be integers"):
            img.draw_cross((160.5, 120.))

    def test_drawing_modes_with_and_without_target(self):
        for mode in (0, 1, 2):
            for has_target in (False, True):
                for calibrated in (False, True):
                    with self.subTest(mode=mode, target=has_target, calibrated=calibrated):
                        with environment() as env:
                            env.C.DEBUG_MODE = mode
                            if calibrated:
                                calibrate(env)
                            else:
                                env.C.CALIBRATION_CONFIRMED = False
                            solver, _ = env.main.build_solver()
                            img = target_image(env) if has_target else FakeImage()
                            result, _, _ = env.main.process_frame(
                                img, 50, solver, env.tracker.TargetTracker(),
                                env.main.bench_quaternion(), calibrated)
                            env.main.draw_status(img, result, "ALIGN", 30.)
                            self.assertEqual(result["detection"] is not None, has_target)
                            self.assertEqual(len(img.strings), int(mode > 0))
                            self.assertEqual(len(img.crosses), int(mode > 0 and has_target))
                            self.assertEqual(len(img.rectangles), 2 if mode == 2 and has_target else 0)
                            self.assertEqual(len(img.lines), int(mode == 2 and has_target))
                            if img.strings:
                                self.assertEqual(img.strings[0], ((2, 2), "BENCH 30.0fps ALIGN"))

    def test_drawing_predicted_center(self):
        with environment() as env:
            img = FakeImage()
            result = {"detection": None, "pose": None,
                      "track": {"center": (133.2, 148.8)}}
            env.main.draw_status(img, result, "PREDICT", 30.)
            self.assertEqual(img.crosses, [(133, 149)])

    def test_main_entry_without_target(self):
        with environment() as env:
            env.sensor.stop_after = 45
            terminal = io.StringIO()
            with contextlib.redirect_stdout(terminal):
                env.main.run()
            self.assertIn("BENCH CONFIG=READY", terminal.getvalue())
            self.assertIn("BENCH STOPPED", terminal.getvalue())
            self.assertIn("valid=0", terminal.getvalue())
            self.assertTrue(env.sensor.img.strings)
            self.assertEqual(env.sensor.img.crosses, [])

    def test_deployment_size_and_dependencies(self):
        files = list(APP.glob("*.py"))
        self.assertEqual(len(files), 7)
        self.assertLessEqual(sum(path.stat().st_size for path in files), 60 * 1024)
        forbidden = {"machine", "pyb", "flight_link", "comm_log", "os", "json", "struct"}
        for path in files:
            tree = ast.parse(path.read_text(encoding="utf-8-sig"))
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    self.assertFalse(forbidden & {alias.name for alias in node.names}, path)
                elif isinstance(node, ast.ImportFrom):
                    self.assertNotIn(node.module, forbidden, path)
                elif isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
                    self.assertNotIn(node.func.id, ("open", "exec", "eval"), path)

    def test_camera_setup_and_vsync_cleanup(self):
        with environment() as env, contextlib.redirect_stdout(io.StringIO()):
            data = env.main.setup_camera()
            self.assertFalse(env.sensor.auto_gain)
            self.assertFalse(env.sensor.auto_whitebal)
            self.assertFalse(env.sensor.auto_exposure)
            self.assertFalse(env.sensor.night_mode)
            self.assertEqual(data["readback_exposure_us"], 2496)
            self.assertAlmostEqual(data["capture_fps"], 1000000. / 33333)
            self.assertIsNone(env.sensor.callback)

    def test_invalid_exposure_and_vsync_timeout(self):
        with environment() as env:
            env.sensor.get_exposure_us = lambda: 0
            with self.assertRaisesRegex(RuntimeError, "positive"):
                env.main.setup_camera()
            env.sensor.get_exposure_us = lambda: 2496
            env.sensor.vsync_enabled = False
            with self.assertRaisesRegex(RuntimeError, "timed out"):
                env.main.setup_camera()
            self.assertIsNone(env.sensor.callback)

    def test_calibration_gate_preserves_2d(self):
        with environment() as env:
            env.C.CALIBRATION_CONFIRMED = False
            solver, reason = env.main.build_solver()
            self.assertIsNone(solver)
            self.assertEqual(reason, "CALIBRATION_UNCONFIRMED")
            tracker = env.tracker.TargetTracker()
            img = target_image(env)
            for stamp in range(0, 200, 40):
                result, _, _ = env.main.process_frame(img, stamp, solver, tracker,
                                                      env.main.bench_quaternion(), False)
            self.assertIsNotNone(result["detection"])
            self.assertIsNotNone(result["track"]["center"])
            self.assertIsNone(result["track"]["position"])
            servo = env.servo.VisualServo()
            self.assertIsNone(servo.update(result["track"], 200, False, 0.))
            self.assertEqual(servo.state, "CONFIG_UNCONFIRMED")

    def test_calibrated_pipeline_to_velocity(self):
        with environment() as env:
            calibrate(env)
            self.assertEqual(env.C.readiness_errors(), [])
            solver, reason = env.main.build_solver()
            self.assertEqual(reason, "OK")
            tracker, servo = env.tracker.TargetTracker(), env.servo.VisualServo()
            previous = previous_color = None
            for stamp in range(0, 700, 50):
                result, previous, previous_color = env.main.process_frame(
                    target_image(env), stamp, solver, tracker,
                    env.main.bench_quaternion(), True, previous, previous_color)
                output = servo.update(result["track"], stamp, True, 0.)
            self.assertTrue(result["pose"]["valid"])
            self.assertLess(result["pose"]["reprojection_px"], 1e-6)
            self.assertEqual(result["track"]["state"], "MEASURED")
            expected_position = (0.028426982, 0.063625732, 1.543)
            for actual, expected in zip(result["track"]["position"], expected_position):
                self.assertAlmostEqual(actual, expected, places=6)
            vn, ve, vd = output["velocity"]
            self.assertGreater(vn, 0.)
            self.assertGreater(ve, 0.)
            self.assertAlmostEqual(vd, env.C.MAX_SPEED_Z)

    def test_bench_attitude_and_ned_axes(self):
        with environment() as env:
            for angles, axis, expected in (
                ((0., 0., 90.), (1., 0., 0.), (0., 1., 0.)),
                ((90., 0., 0.), (0., 1., 0.), (0., 0., 1.)),
                ((0., 90., 0.), (1., 0., 0.), (0., 0., -1.)),
            ):
                env.C.BENCH_ATTITUDE_DEG = angles
                rotation = env.pose.quaternion_rotation(env.main.bench_quaternion())
                self.assertTrue(env.pose.rotation_valid(rotation))
                for actual, target in zip(env.pose.mv(rotation, axis), expected):
                    self.assertAlmostEqual(actual, target)
            self.assertTrue(env.pose.rotation_valid(env.C.R_BC))
            for axis, expected in (
                ((1., 0., 0.), (0.8533, 0.5214, 0.)),
                ((0., 1., 0.), (-0.5214, 0.8533, 0.)),
                ((0., 0., 1.), (0., 0., 1.)),
            ):
                for actual, target in zip(env.pose.mv(env.C.R_BC, axis), expected):
                    self.assertAlmostEqual(actual, target, places=4)

    def test_velocity_and_acceleration_limits(self):
        with environment() as env:
            for position in ((10., -10., 3.), (0., 0., 3.), (.2, .1, .3)):
                servo = env.servo.VisualServo()
                previous = (0., 0., 0.)
                for now in range(0, 1500, 50):
                    output = servo.update(observation(now, position), now, True, .3)
                    current = output["velocity"]
                    self.assertLessEqual(math.hypot(*current[:2]), env.C.MAX_SPEED_XY + 1e-9)
                    self.assertLessEqual(abs(current[2]), env.C.MAX_SPEED_Z + 1e-9)
                    self.assertLessEqual(math.hypot(current[0]-previous[0], current[1]-previous[1]),
                                         env.C.MAX_ACCEL_XY * .05 + 1e-9)
                    self.assertLessEqual(abs(current[2]-previous[2]), env.C.MAX_ACCEL_Z * .05 + 1e-9)
                    previous = current
                if position[0] == 10.:
                    self.assertEqual(current[2], 0.)
                    self.assertAlmostEqual(math.hypot(*current[:2]), .3)
                elif position[0] == 0.:
                    self.assertAlmostEqual(current[2], .15)
                else:
                    self.assertLess(current[2], 0.)

    def test_descent_hysteresis_edge_and_prediction(self):
        with environment() as env:
            servo = env.servo.VisualServo()
            now = 0
            for offset, allowed in ((.09, True), (.12, True), (.17, False),
                                    (.12, False), (.09, True)):
                servo.update(observation(now, (offset, 0., 2.)), now, True, 0.)
                self.assertEqual(servo.descent_allowed, allowed)
                now += 50
            servo.update(observation(now, (0., 0., 2.), center=(5., 5.)), now, True, 0.)
            self.assertFalse(servo.descent_allowed)
            now += 50
            servo.update(observation(now, (0., 0., 2.), state="PREDICTED"), now, True, 0.)
            self.assertFalse(servo.descent_allowed)
            self.assertEqual(servo.state, "PREDICT")

    def test_loss_brakes_then_releases(self):
        with environment() as env:
            servo = env.servo.VisualServo()
            for now in range(0, 650, 50):
                servo.update(observation(now, (.8, -.6, 1.)), now, True, 0.)
            previous_speed = math.hypot(*servo.command[:2])
            self.assertAlmostEqual(previous_speed, .3)
            for now in range(650, 1501, 50):
                output = servo.update(observation(now, None, "LOST"), now, True, 0.)
                speed = math.hypot(*servo.command[:2])
                self.assertLessEqual(speed, previous_speed + 1e-9)
                previous_speed = speed
            self.assertIsNone(output)
            self.assertEqual(servo.state, "LOST_RELEASE")
            self.assertEqual(servo.command, (0., 0., 0.))

    def test_target_change_hold_and_invalid_gates(self):
        with environment() as env:
            servo = env.servo.VisualServo()
            for now in range(0, 851, 50):
                servo.update(observation(now, (0., 0., 1.)), now, True, .4)
            self.assertEqual(servo.state, "HOLD")
            servo.update(observation(900, generation=2), 900, True, .4)
            self.assertEqual(servo.state, "TARGET_CHANGED")
            self.assertIsNone(servo.update(observation(1200), 1200, True, .4))
            self.assertEqual(servo.state, "LOOP_STALE")
            self.assertIsNone(servo.update(observation(1250), 1250, True, .4, enabled=False))
            self.assertEqual(servo.state, "DISABLED")
            self.assertIsNone(servo.update(observation(1300), 1300, True, float("nan")))
            self.assertEqual(servo.state, "BENCH_INPUT_INVALID")

    def test_tracker_prediction_duplicate_and_expiry(self):
        with environment() as env:
            tracker = env.tracker.TargetTracker()
            detection = {"center": (160., 120.), "size": 40., "color": "RED"}
            for now in range(0, 251, 50):
                track = tracker.update(detection, now, (.1, .2, 1.3), (0., 0., 0.))
            self.assertEqual(track["state"], "MEASURED")
            tracker.update(detection, 250, (.2, .2, 1.3), (0., 0., 0.))
            self.assertEqual(tracker.measurement_ms, 250)
            track = tracker.update(None, 300, None, (0., 0., 0.))
            self.assertEqual(track["state"], "PREDICTED")
            self.assertEqual(track["position"], (.1, .2, 1.3))
            track = tracker.update(None, 550, None, (0., 0., 0.))
            self.assertIsNone(track["position"])

    def test_latency_compensation_and_clock_wrap(self):
        with environment() as env:
            env.C.BENCH_VELOCITY_NED_MPS = (1., -.5, .2)
            track = observation(10, (.2, .3, 1.4))
            result = env.main.control_track(track, 10000, 110000)
            for actual, expected in zip(result["position"], (.1, .35, 1.38)):
                self.assertAlmostEqual(actual, expected)
            self.assertEqual(result["measurement_ms"], 10)
            self.assertIsNone(env.main.control_track(track, 10000, 300000)["position"])
            self.assertIsNone(env.main.control_track(track, 10000, 9999)["position"])
            env.clock.us = FakeTime.PERIOD - 100
            clock = env.main.Clock()
            env.clock.us += 250
            self.assertEqual(clock.now_us(), 250)

    def test_main_entry_uncalibrated_and_calibrated(self):
        for calibrated in (False, True):
            with self.subTest(calibrated=calibrated), environment() as env:
                env.C.CALIBRATION_CONFIRMED = calibrated
                env.sensor.img = target_image(env)
                env.sensor.stop_after = 45
                terminal = io.StringIO()
                with contextlib.redirect_stdout(terminal):
                    env.main.run()
                output = terminal.getvalue()
                self.assertIn("CAMERA=OV7725", output)
                self.assertIn("BENCH STOPPED", output)
                self.assertIn("BENCH FPS=", output)
                self.assertTrue(env.sensor.img.crosses)
                if calibrated:
                    self.assertIn("BENCH CONFIG=READY", output)
                    self.assertIn("valid=1 state=ALIGN", output)
                else:
                    self.assertIn("CALIBRATION_UNCONFIRMED", output)
                    self.assertIn("valid=0", output)
                    self.assertNotIn("valid=1", output)


@unittest.skipUnless(REFERENCE, "仅实施期间使用原版临时基线进行等价检查")
class ReferenceTests(unittest.TestCase):
    def test_detector_and_solver_math_unchanged(self):
        class Clean(ast.NodeTransformer):
            def visit_Call(self, node):
                node = self.generic_visit(node)
                if (isinstance(node.func, ast.Attribute) and isinstance(node.func.value, ast.Name)
                        and not node.args and not node.keywords):
                    owner, field = node.func.value.id, node.func.attr
                    if owner == "blob":
                        if field in ("x", "y", "w", "h", "cx", "cy", "pixels", "rotation",
                                     "code", "elongation", "rect"):
                            return node.func
                        if field in ("major_axis_line", "minor_axis_line", "solidity"):
                            return ast.Call(func=ast.Attribute(value=ast.Name(id="image", ctx=ast.Load()),
                                                              attr="get_" + field, ctx=ast.Load()),
                                            args=[ast.Name(id="blob", ctx=ast.Load())], keywords=[])
                    if owner == "stats_roi" and field in ("l_mean", "a_mean", "b_mean"):
                        return node.func
                return node

            def visit_Module(self, node):
                node = self.generic_visit(node)
                node.body = [item for item in node.body if not
                             (isinstance(item, ast.FunctionDef) and
                              item.name in ("get_pair_measurements", "local_to_camera",
                                            "_draw_candidates"))]
                return node

            def visit_Expr(self, node):
                if isinstance(node.value, ast.Constant) and isinstance(node.value.value, str):
                    return None
                return self.generic_visit(node)

        for name in ("armor_detect.py", "pose_solver.py"):
            reference = (Path(REFERENCE) / "PnP" / name).read_text(encoding="utf-8-sig")
            current = (APP / name).read_text(encoding="utf-8-sig")
            self.assertEqual(ast.dump(Clean().visit(ast.parse(reference))),
                             ast.dump(Clean().visit(ast.parse(current))), name)
        self.assertEqual((Path(REFERENCE) / "PnP/target_tracker.py").read_bytes(),
                         (APP / "target_tracker.py").read_bytes())

    def test_velocity_controller_matches_original(self):
        with environment() as env:
            reference = types.ModuleType("reference_servo")
            source = Path(REFERENCE, "PnP", "visual_servo.py").read_text(encoding="utf-8-sig")
            exec(compile(source, "reference_servo", "exec"), reference.__dict__)
            old, new = reference.VisualServo(), env.servo.VisualServo()
            flight = {"ready": True, "armed": True, "offboard": True,
                      "generation": 0, "yaw": .37}
            for index in range(1000):
                now = index * 50
                state = ("LOST" if index % 100 >= 70 else
                         "PREDICTED" if index % 11 in (2, 3) else "MEASURED")
                position = (.22 * math.sin(index * .07), .2 * math.cos(index * .05),
                            1. + .6 * math.sin(index * .03)) if state != "LOST" else None
                track = observation(now, position, state, index // 200,
                                    (5., 5.) if index % 31 == 0 else (160., 120.))
                expected = old.update(track, flight, now, True, enabled=True)
                actual = new.update(track, now, True, .37, enabled=True)
                self.assertEqual(actual, expected, index)
                self.assertEqual(new.state, old.state, index)


if __name__ == "__main__":
    unittest.main()
