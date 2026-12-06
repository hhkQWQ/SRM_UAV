"""USB 台架：检测 -> PnP -> 跟踪 -> NED 候选速度；仅输出至 OpenMV IDE。"""
import math
import time
import config as C
from camera_ov7725 import setup_camera
from pose_solver import PlanarPoseSolver, camera_down_normal, relative_measurement
from target_tracker import TargetTracker
from visual_servo import VisualServo


class Clock:
    """展开 ticks_us 回绕；所有模块使用同一条本地时间线。"""
    def __init__(self):
        self.previous = time.ticks_us()
        self.value = 0

    def now_us(self):
        current = time.ticks_us()
        self.value += time.ticks_diff(current, self.previous)
        self.previous = current
        return self.value


def bench_quaternion():
    """固定 FRD -> NED 姿态，ZYX 欧拉角，返回 (w, x, y, z)。"""
    roll, pitch, yaw = (v * math.pi / 360. for v in C.BENCH_ATTITUDE_DEG)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy,
            cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy)


def build_solver():
    if not C.MODEL_CONFIRMED:
        return None, "MODEL_UNCONFIRMED"
    if not C.calibration_ready():
        reason = "CALIBRATION_INVALID" if C.CALIBRATION_CONFIRMED else "CALIBRATION_UNCONFIRMED"
        return None, reason
    try:
        return PlanarPoseSolver(C.TARGET_POINTS_T_M), "OK"
    except (TypeError, ValueError, ZeroDivisionError):
        return None, "MODEL_OR_CALIBRATION_INVALID"


def process_frame(img, stamp_ms, solver, tracker, quaternion, configured,
                  previous=None, previous_color=None):
    import armor_detect as detector
    red, blue = detector.detect_lights(img)
    debug_img = img if C.DEBUG_MODE >= 2 else None
    red_pair = detector.find_best_pair(red, debug_img) if C.TARGET_COLOR != "BLUE" else None
    blue_pair = detector.find_best_pair(blue, debug_img) if C.TARGET_COLOR != "RED" else None
    pair, color = detector.select_best_pair(red_pair, blue_pair)
    detection, pose, relative = None, None, None
    if pair is not None:
        _, _, _, _, width, height = detector.get_pair_geometry(pair)
        detection = {"center": detector.pair_center(pair), "color": color,
                     "size": float(max(width, height))}
        if solver is not None:
            normal = (camera_down_normal(quaternion, C.R_BC)
                      if C.HORIZONTAL_TARGET and configured else None)
            hint = previous if previous_color == color else None
            pose = solver.solve(detector.get_pair_points(pair), hint, normal_camera=normal)
            if pose["valid"]:
                detection["center"] = pose["center"]
                previous, previous_color = pose, color
                if configured:
                    relative = relative_measurement(pose, quaternion, C.R_BC, C.T_BC_M)
    velocity = C.BENCH_VELOCITY_NED_MPS if configured else None
    track = tracker.update(detection, stamp_ms, relative, velocity)
    return {"detection": detection, "pose": pose, "track": track}, previous, previous_color


def control_track(track, capture_us, now_us):
    """用固定台架速度补偿处理期间位移，不刷新真实观测时间。"""
    result = dict(track)
    age_us = now_us - capture_us
    if not 0 <= age_us <= C.MAX_PREDICTION_MS * 1000:
        result.update(position=None, state="LOST")
    elif result.get("position") is not None:
        result["position"] = tuple(result["position"][i]
                                   - C.BENCH_VELOCITY_NED_MPS[i] * age_us * .000001
                                   for i in range(3))
    return result


def draw_status(img, result, state, fps):
    if not C.DEBUG_MODE:
        return
    detection, pose, track = result["detection"], result["pose"], result["track"]
    center = detection["center"] if detection else track.get("center")
    if center is not None:
        color = (0, 255, 0) if pose and pose["valid"] else (255, 160, 0)
        img.draw_cross((int(center[0] + .5), int(center[1] + .5)), color=color, size=6)
    img.draw_string((2, 2), "BENCH %.1ffps %s" % (fps, state), color=(255, 255, 255))


def report(result, output, state, fps, pose_reason, yaw):
    velocity = output["velocity"] if output is not None else None
    values = ("%.3f,%.3f,%.3f" % velocity) if velocity is not None else "NA"
    pose, track = result["pose"], result["track"]
    position = track.get("position")
    position_text = ("%.3f,%.3f,%.3f" % position) if position is not None else "NA"
    reason = pose["reason"] if pose is not None else pose_reason
    reprojection = "%.2f" % pose["reprojection_px"] if pose and "reprojection_px" in pose else "NA"
    print("BENCH FPS=%.2f valid=%d state=%s vN,vE,vD_mps=%s yaw_rad=%.3f "
          "track=%s pose=%s reproj_px=%s pN,pE,pD_m=%s center_px=%s" %
          (fps, velocity is not None, state, values, yaw, track["state"],
           reason, reprojection, position_text, track.get("center")))


def run():
    import sensor
    setup_camera(C.EXPOSURE_US, C.CAMERA_SETTLE_MS)
    errors = C.readiness_errors()
    solver, solver_reason = build_solver()
    if solver is None and solver_reason not in errors:
        errors.append(solver_reason)
    configured = not errors
    quaternion = bench_quaternion() if "BENCH_INPUT_INVALID" not in errors else None
    yaw = C.BENCH_ATTITUDE_DEG[2] * math.pi / 180. if quaternion is not None else 0.
    print("BENCH ONLY attitude_deg=%s velocity_NED_mps=%s" %
          (C.BENCH_ATTITUDE_DEG, C.BENCH_VELOCITY_NED_MPS))
    print("BENCH CONFIG=%s" % (",".join(errors) if errors else "READY"))
    clock, tracker, servo = Clock(), TargetTracker(), VisualServo()
    last_report = clock.now_us()
    last_control, output = None, None
    previous, previous_color = None, None
    frames, fps = 0, 0.
    try:
        while True:
            started = clock.now_us()
            img = sensor.snapshot()
            captured = (started + clock.now_us()) // 2
            result, previous, previous_color = process_frame(
                img, captured // 1000, solver, tracker, quaternion, configured,
                previous, previous_color)
            now = clock.now_us()
            if last_control is None or now - last_control >= C.CONTROL_INTERVAL_MS * 1000:
                output = servo.update(control_track(result["track"], captured, now),
                                      now // 1000, configured, yaw)
                last_control = now
            frames += 1
            elapsed = now - last_report
            if elapsed >= C.DEBUG_PRINT_INTERVAL_MS * 1000:
                fps = frames * 1000000. / elapsed
                reason = solver_reason if solver is None else "NO_TARGET"
                report(result, output, servo.state, fps, reason, yaw)
                last_report, frames = now, 0
            draw_status(img, result, servo.state, fps)
    except KeyboardInterrupt:
        print("BENCH STOPPED")


if __name__ == "__main__":
    run()
