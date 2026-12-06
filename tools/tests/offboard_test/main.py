"""OpenMV / PX4 local velocity-only Offboard test.

Load this file with config.py, flight_link.py and pose_solver.py. Use the
dedicated PX4 MAVLink link in Custom mode. Take off manually in Position,
wait for the green LED and select Offboard manually. The three legs are
+X, +Y and -Y in PX4 LOCAL_NED, each one meter, followed by a hold.
"""

import time

import config as C
from flight_link import Clock, FlightLink, fresh
from pose_solver import finite, hypot2


POSITION_MODE, OFFBOARD_MODE = 3, 6
ON_GROUND, IN_AIR = 1, 2
LEGS = (("FORWARD", 1., 0.), ("RIGHT", 1., 1.), ("LEFT", 1., 0.))
ACTIVE_PHASES = ("ENTRY", "FLYING", "HOLD", "PAUSE", "BENCH")
ZERO = (0., 0., 0.)


def _bounded_xy(x, y, limit):
    length = hypot2(x, y)
    if length <= limit:
        return x, y
    scale = limit / length
    return x * scale, y * scale


def _stable(velocity):
    return hypot2(velocity[0], velocity[1]) <= C.STABLE_SPEED_XY and abs(velocity[2]) <= C.STABLE_SPEED_Z


class OffboardTest:
    def __init__(self, clock, uart=None, led=None):
        self.clock, self.led = clock, led
        self.phase, self.reason = "WAIT_POSITION", "BOOT"
        self.last_control_us = self.last_report_us = None
        self.last_report_state = None
        self.priming_ready = False
        self.stable_since = self.ready_at = self.entry_at = None
        self.origin = self.target = None
        self.leg_index = 0
        self.leg_started_us = self.arrival_sample_ms = None
        self.command = ZERO
        self._clear_pause()
        self.records = []
        self.save_pending = False
        self.link = FlightLink(uart=uart, clock=clock, on_event=self._link_event)
        self._green(False)

    def _green(self, on):
        if self.led is not None:
            if on:
                self.led.on()
            else:
                self.led.off()

    def _record(self, now, message):
        if len(self.records) >= C.OFFBOARD_LOG_LIMIT:
            self.records.pop(0)
        self.records.append("%d %s" % (now // 1000, message))

    def _link_event(self, name, now, detail):
        if name == "PX4_BOOT_RESET" and self.link.armed:
            self._abort(name, now)
        elif name == "LOCAL_POSITION_JUMP":
            if self.phase in ACTIVE_PHASES:
                self._abort(name, now)
        else:
            self._record(now, name + (" " + detail if detail else ""))
            if name == "DISARMED":
                self.save_pending = True

    def _save_log(self):
        body = "\n".join(self.records) + "\n"
        for path in ("/flash/offboard_v4.log", "offboard_v4.log"):
            try:
                with open(path, "w") as stream:
                    stream.write(body)
            except OSError:
                continue
            print("Saved", path)
            self.records.clear()
            return
        print("LOG_SAVE_FAILED")

    def _reset_prime(self):
        self.priming_ready = False
        self.stable_since = self.ready_at = None
        self.link.reset_setpoint_timing()
        self._green(False)

    def _clear_pause(self):
        self.pause_at = self.bad_since = None
        self.recover_since = self.recover_stamp = None
        self.recover_samples = 0
        self.pause_phase = None

    def _abort(self, reason, now):
        if self.phase != "ABORTED":
            self._record(now, "ABORT " + reason)
        self.phase, self.reason = "ABORTED", reason
        self._clear_pause()
        self._reset_prime()
        self.command = ZERO

    def _wait(self, reason):
        self.phase, self.reason = "WAIT_POSITION", reason
        self.origin = self.target = None
        self._clear_pause()
        self._reset_prime()
        self.command = ZERO

    def _prime(self, now, stable_state):
        self.phase, self.reason = "PRIMING", "WAIT_STABLE_AIR"
        if not self.link.send_velocity(ZERO, now, self.link.target):
            self._reset_prime()
            self.reason = "UART_WRITE_FAILED"
            return
        if self.link.estimator[2] > C.RATIO_NORMAL_MAX:
            self.stable_since = self.ready_at = None
            self.reason = "PRIMING_RATIO_HIGH"
        elif not stable_state:
            self.stable_since = None
        elif self.stable_since is None:
            self.stable_since = now
        written_at = self.clock.now_us()
        ready = (self.stable_since is not None
                 and written_at - self.stable_since >= C.PRIMING_DURATION_US
                 and self.link.continuous_setpoints(written_at))
        if ready:
            self.ready_at = written_at
            self.reason = "READY"
            if not self.priming_ready:
                self._record(written_at, "READY continuous_zero_velocity")
        self.priming_ready = ready
        self._green(ready)

    def _send(self, velocity, now):
        if self.link.send_velocity(velocity, now, self.link.target):
            return True
        self._abort("UART_WRITE_FAILED", now)
        return False

    def _start_leg(self, index, now):
        name, x, y = LEGS[index]
        self.leg_index = index
        self.leg_started_us = now
        self.arrival_sample_ms = None
        self.target = (self.origin[0] + x, self.origin[1] + y, self.origin[2])
        self._record(now, "LEG_START leg=%s target_ned_m=%s" % (name, str(self.target)))

    def _pause_for_ratio(self, now):
        stamp, flags, ratio = self.link.estimator
        if not fresh(stamp, now, C.RATIO_SAMPLE_MAX_US):
            self._abort("ESTIMATOR_RECOVERY_STALE", now)
            return
        if self.phase != "PAUSE":
            self.pause_phase, self.pause_at = self.phase, now
            self.phase = "PAUSE"
            self.arrival_sample_ms = None
            self._green(False)
            self._record(now, "PAUSE ratio=%s flags=%s" % (ratio, flags))
        if now - self.pause_at >= C.RATIO_PAUSE_MAX_US:
            self._abort("RATIO_RECOVERY_TIMEOUT", now)
            return
        if ratio > C.RATIO_NORMAL_MAX:
            if self.bad_since is None:
                self.bad_since = now
            self.recover_since = self.recover_stamp = None
            self.recover_samples = 0
            self.reason = "RATIO_HIGH"
            if now - self.bad_since >= C.RATIO_BAD_MAX_US:
                self._abort("RATIO_PERSISTENT", now)
                return
        else:
            self.bad_since = None
            self.reason = "RATIO_RECOVERING"
            if self.recover_stamp != stamp:
                self.recover_stamp = stamp
                if self.recover_since is None:
                    self.recover_since = stamp
                self.recover_samples += 1
        self.command = ZERO
        if not self._send(ZERO, now):
            return
        if (self.recover_samples >= C.RATIO_RECOVER_SAMPLES
                and stamp - self.recover_since >= C.RATIO_RECOVER_US
                and _stable(self.link.velocity)):
            previous, duration = self.pause_phase, now - self.pause_at
            if previous == "ENTRY":
                self.entry_at += duration
            if previous == "FLYING":
                self.leg_started_us += duration
            self.phase = previous
            self.reason = "PASS" if previous == "HOLD" else "OK"
            self._clear_pause()
            self._green(True)
            self._record(now, "RESUME phase=%s ratio=%s pause_ms=%d" % (previous, ratio, duration // 1000))

    def _check_arrival(self, now, error, stable):
        if (not stable or hypot2(error[0], error[1]) > C.ARRIVAL_XY_M
                or abs(error[2]) > C.ARRIVAL_Z_M):
            self.arrival_sample_ms = None
            return
        boot_ms = self.link.position_boot_ms
        if self.arrival_sample_ms is None:
            self.arrival_sample_ms = boot_ms
        if ((boot_ms - self.arrival_sample_ms) & 0xffffffff) < C.ARRIVAL_DWELL_MS:
            return
        self._record(now, "LEG_DONE leg=%s" % LEGS[self.leg_index][0])
        if self.leg_index + 1 == len(LEGS):
            self.phase, self.reason = "HOLD", "PASS"
            self._record(now, "PASS holding_ned_m=%s" % str(self.target))
        else:
            self._start_leg(self.leg_index + 1, now)

    def _move(self, now, elapsed_us, stable):
        position = self.link.position
        if self.phase == "FLYING":
            if now - self.leg_started_us >= C.LEG_TIMEOUT_US:
                self._abort("LEG_TIMEOUT", now)
                return
            error = tuple(self.target[i] - position[i] for i in range(3))
            self._check_arrival(now, error, stable)
        ex, ey, ez = (self.target[i] - position[i] for i in range(3))
        vx, vy = _bounded_xy(C.KP_XY * ex, C.KP_XY * ey, C.MAX_SPEED_XY)
        vz = max(-C.MAX_SPEED_Z, min(C.MAX_SPEED_Z, C.KP_Z * ez))
        dt = min(elapsed_us, 100000) * 1e-6
        dx, dy = _bounded_xy(vx - self.command[0], vy - self.command[1], C.MAX_ACCEL_XY * dt)
        z_step = C.MAX_ACCEL_Z * dt
        dz = max(-z_step, min(z_step, vz - self.command[2]))
        self.command = (self.command[0] + dx, self.command[1] + dy, self.command[2] + dz)
        self._send(self.command, now)

    def _control(self, now, elapsed_us):
        reason = self.link.health(now)
        if not self.link.armed and self.link.heartbeat_fresh(now):
            self._wait("DISARMED_LINK_OK" if reason == "OK" else reason)
            return
        if self.phase == "ABORTED":
            return
        active = self.phase in ACTIVE_PHASES
        mode = self.link.mode
        if reason == "OK" and not 0 <= elapsed_us < C.CONTROL_GAP_US:
            reason = "LOOP_STALE"
        if reason != "OK":
            if active or mode == OFFBOARD_MODE:
                self._abort(reason, now)
            else:
                self._wait(reason)
            return

        airborne = self.link.landed_state == IN_AIR
        bench_ground = C.BENCH_ONLY and self.link.landed_state == ON_GROUND
        if C.BENCH_ONLY and airborne:
            self._abort("BENCH_MODE_AIRBORNE", now)
            return
        stable = _stable(self.link.velocity)
        if mode == POSITION_MODE:
            if active:
                self._record(now, "ABORT MODE_EXIT")
                self._wait("MODE_EXIT")
            else:
                self._prime(now, stable and (airborne or bench_ground))
            return
        if mode != OFFBOARD_MODE:
            if active:
                self._abort("MODE_EXIT", now)
            else:
                self._wait("WAIT_POSITION")
            return
        if not (airborne or bench_ground):
            self._abort("NOT_IN_AIR", now)
            return
        if not active:
            if not self.link.continuous_setpoints(now) or not fresh(self.ready_at, now, C.ENTRY_GRACE_US):
                self._abort("OFFBOARD_WITHOUT_RECENT_READY", now)
                return
            self.phase, self.reason = "ENTRY", "WAIT_ENTRY_STABLE"
            self.entry_at = now
            self._record(now, "OFFBOARD_CONFIRMED")
        if not fresh(self.link.last_tx_us, now, C.CONTROL_GAP_US - 1):
            self._abort("SETPOINT_GAP", now)
            return
        if self.origin is not None:
            x, y, z = (self.link.position[i] - self.origin[i] for i in range(3))
            if hypot2(x, y) > C.MAX_DISTANCE_XY or abs(z) > C.MAX_DISTANCE_Z:
                self._abort("LOCAL_ENVELOPE_EXCEEDED", now)
                return
        if self.link.estimator[2] > C.RATIO_NORMAL_MAX or self.phase == "PAUSE":
            self._pause_for_ratio(now)
        elif self.phase == "ENTRY":
            if not self._send(ZERO, now):
                return
            if stable and C.BENCH_ONLY:
                self.phase, self.reason = "BENCH", "ZERO_ONLY"
                self._record(now, "BENCH_ACTIVE")
            elif stable:
                self.phase, self.reason = "FLYING", "OK"
                self.origin, self.command = self.link.position, ZERO
                self._start_leg(0, now)
            elif now - self.entry_at >= C.ENTRY_GRACE_US:
                self._abort("ENTRY_NOT_STABLE", now)
        elif self.phase == "BENCH":
            self._send(ZERO, now)
        else:
            self._move(now, elapsed_us, stable)

    def _control_due(self):
        now = self.clock.now_us()
        period = C.CONTROL_INTERVAL_MS * 1000
        elapsed_us = period if self.last_control_us is None else now - self.last_control_us
        if not 0 <= elapsed_us < period:
            self.last_control_us = now
            self._control(now, elapsed_us)

    def _report(self, now):
        status = (self.phase, self.reason, self.link.mode, self.link.armed, self.priming_ready)
        if (status == self.last_report_state and self.last_report_us is not None
                and 0 <= now - self.last_report_us < 1000000):
            return
        self.last_report_state, self.last_report_us = status, now
        ages_ms = tuple((now - self.link.received_us[mid]) // 1000 if mid in self.link.received_us else -1
                        for mid, _, _ in C.OFFBOARD_STREAMS)
        flags, ratio = (None, None) if self.link.estimator is None else self.link.estimator[1:]
        message = ("phase=%s reason=%s mode=%d armed=%d ready=%d tx84=%d gap_max_ms=%d "
                   "age_ms(pos,att,est,land)=%s flags=%s ratio=%s landed=%s crc_bad=%d") % (
            status + (self.link.written, self.link.max_tx_gap_us // 1000, str(ages_ms),
                      str(flags), str(ratio), str(self.link.landed_state), self.link.parser.bad_crc))
        self._record(now, message)
        if not self.link.armed and self.link.heartbeat_fresh(now):
            print(message)

    def poll(self):
        self.link.read(self._control_due)
        self._control_due()
        now = self.clock.now_us()
        self.link.service(now)
        self._report(now)
        if self.save_pending and not self.link.armed and self.link.heartbeat_fresh(now):
            self.save_pending = False
            self._save_log()


def run():
    if not C.LINK_ENABLE or not C.NAV_ENABLE:
        print("DISABLED Check LINK_ENABLE and NAV_ENABLE in config.py")
        return
    limits = (C.KP_XY, C.KP_Z, C.MAX_SPEED_XY, C.MAX_SPEED_Z,
              C.MAX_ACCEL_XY, C.MAX_ACCEL_Z, C.ARRIVAL_XY_M, C.ARRIVAL_Z_M,
              C.ARRIVAL_DWELL_MS, C.CONTROL_INTERVAL_MS, C.COMM_SERVICE_INTERVAL_MS)
    if not finite(limits) or not all(value > 0 for value in limits):
        raise ValueError("CONTROL_LIMITS_INVALID")

    from pyb import LED
    try:
        led = LED(2)
    except Exception:
        led = None
    test = OffboardTest(Clock(), led=led)
    print("Position hover -> green READY LED -> manually select Offboard")
    try:
        while True:
            test.poll()
            time.sleep_ms(C.COMM_SERVICE_INTERVAL_MS)
    finally:
        test._green(False)
        print("STOP: setpoints released")


if __name__ == "__main__":
    run()
