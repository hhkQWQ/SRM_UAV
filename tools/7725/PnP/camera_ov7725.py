"""OV7725 RGB565/QVGA 初始化，标准曝光控制及启动 VSYNC 测速。"""
import math
import time
from array import array


def _read_exposure_us(sensor):
    value = sensor.get_exposure_us()
    if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise RuntimeError("OV7725 exposure readback must be positive")
    return value


def _frame_period_us(sensor):
    # 回调只写预分配数组，浮点换算和输出在注销回调后进行。
    stamps = array("i", [0] * 7)
    count = 0

    def on_vsync(level):
        nonlocal count
        if level and count < 7:
            stamps[count] = time.ticks_us()
            count += 1

    started = time.ticks_us()
    try:
        sensor.set_vsync_callback(on_vsync)
        while count < 7:
            if time.ticks_diff(time.ticks_us(), started) >= 3000000:
                raise RuntimeError("OV7725 VSYNC measurement timed out")
            # 持续消费帧，避免接收缓冲满后停止采集。
            sensor.snapshot()
    finally:
        sensor.set_vsync_callback(None)

    periods = [time.ticks_diff(stamps[i], stamps[i - 1]) for i in range(1, 7)]
    period = sum(periods) / len(periods)
    if min(periods) <= 0 or max(periods) - min(periods) > period * 0.1:
        raise RuntimeError("OV7725 VSYNC periods are inconsistent")
    return period


def setup_camera(exposure_us=2500, settle_ms=1500):
    """返回实测采集帧率、曝光请求和驱动回读，时间单位为 us。"""
    import micropython
    import sensor

    if (
        not isinstance(exposure_us, (int, float))
        or not math.isfinite(exposure_us) or exposure_us <= 0
    ):
        raise ValueError("EXPOSURE_US must be a positive finite number")
    if not isinstance(settle_ms, int) or settle_ms < 0:
        raise ValueError("camera settle_ms must be a nonnegative integer")

    micropython.alloc_emergency_exception_buf(100)
    sensor.reset()
    if sensor.get_id() != sensor.OV7725:
        raise RuntimeError("This camera setup requires OV7725")
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.skip_frames(time=settle_ms)
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)
    requested_exposure_us = max(1, int(exposure_us + 0.5))
    sensor.set_auto_exposure(False, exposure_us=requested_exposure_us)
    initial_night_mode = bool(sensor.ioctl(sensor.IOCTL_GET_NIGHT_MODE))
    # OV7725 驱动会同时关闭自动降帧并清理 ADVFL/ADVFH。
    sensor.ioctl(sensor.IOCTL_SET_NIGHT_MODE, False)
    sensor.skip_frames(2)
    if sensor.width() != 320 or sensor.height() != 240:
        raise RuntimeError("OV7725 requires a 320x240 image")
    if sensor.get_pixformat() != sensor.RGB565:
        raise RuntimeError("OV7725 output is not RGB565")
    if sensor.ioctl(sensor.IOCTL_GET_NIGHT_MODE):
        raise RuntimeError("OV7725 night mode is still enabled")
    initial_exposure_us = _read_exposure_us(sensor)
    frame_period = _frame_period_us(sensor)
    actual_exposure_us = _read_exposure_us(sensor)
    if actual_exposure_us != initial_exposure_us:
        raise RuntimeError("OV7725 fixed exposure changed after capture")
    if sensor.ioctl(sensor.IOCTL_GET_NIGHT_MODE):
        raise RuntimeError("OV7725 night mode was reenabled during capture")

    diagnostics = {
        "sensor": "OV7725", "width": 320, "height": 240,
        "format": "RGB565", "exposure_method": "sensor_api",
        "requested_exposure_us": requested_exposure_us,
        "readback_exposure_us": actual_exposure_us,
        "frame_period_us": frame_period, "capture_fps": 1000000.0 / frame_period,
        "initial_night_mode": initial_night_mode, "night_mode": False,
    }
    print(
        "CAMERA=OV7725 RGB565 320x240 capture_fps=%.2f night_mode=OFF"
        % diagnostics["capture_fps"]
    )
    print(
        "EXPOSURE requested_us=%d readback_us=%.1f"
        % (requested_exposure_us, actual_exposure_us)
    )
    return diagnostics
