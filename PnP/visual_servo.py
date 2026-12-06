"""相对中心1m悬停外环；只产生NED速度/yaw参考，不解锁、不切换模式。"""
import config as C
from pose_solver import finite, hypot2

def _bounded_xy(x, y, limit):
    length = hypot2(x,y)
    scale = min(1.,limit/length) if length > 0 else 1.
    return x*scale,y*scale

class VisualServo:
    def __init__(self):
        self.command = (0.,0.,0.)
        self.last_ms = None
        self.yaw = None
        self.lost_since = None
        self.arrival_since = None
        self.generation = None
        self.flight_generation = None
        self.descent_allowed = False
        self.state = "DISABLED"

    def update(self, track, flight, now_ms, configured, enabled=None):
        enabled = C.NAV_ENABLE if enabled is None else enabled
        dt = 0. if self.last_ms is None else (now_ms-self.last_ms)*0.001
        self.last_ms = now_ms
        reason = None
        if not enabled:
            reason = "DISABLED"
        elif not configured:
            reason = "CONFIG_UNCONFIRMED"
        elif not flight.get("ready"):
            reason = flight.get("reason","FLIGHT_UNREADY")
        elif not flight.get("armed"):
            reason = "DISARMED"
        if reason is not None:
            self.state, self.command, self.yaw = reason,(0.,0.,0.),None
            self.lost_since = self.arrival_since = None
            self.descent_allowed = False
            if not flight.get("offboard") or not flight.get("armed"):
                self.generation = None
            return None
        if dt < 0 or dt > 0.25:
            self.command = (0.,0.,0.)
            self.state = "LOOP_STALE"
            self.lost_since = self.arrival_since = None
            self.yaw = None
            self.descent_allowed = False
            return None
        flight_generation = flight.get("generation")
        if flight_generation != self.flight_generation:
            self.flight_generation = flight_generation
            self.command, self.yaw = (0.,0.,0.),None
            self.generation = None
            self.arrival_since = self.lost_since = None
            self.descent_allowed = False
        if self.yaw is None:
            self.yaw = flight["yaw"]
        if not flight.get("offboard"):
            # Position中只发送零速度预热；不自动切Offboard。
            self.command = (0.,0.,0.)
            self.lost_since = self.arrival_since = None
            self.descent_allowed = False
            self.generation = None
            # 每次重新接管时锁定当时航向，避免使用任务开始前的旧yaw。
            self.yaw = flight["yaw"]
            if flight.get("main_mode") != 3:
                self.state = "WAIT_OFFBOARD"
                return None
            self.state = "PRIMING"
            return self._output()
        p = track.get("position")
        if p is not None and (len(p) != 3 or not finite(p)):
            p = None
        measurement_ms = track.get("measurement_ms")
        age = track.get("age_ms")
        if measurement_ms is not None:
            age = now_ms-measurement_ms
        if age is None or not 0 <= age <= C.MAX_PREDICTION_MS:
            p = None
        usable = p is not None and track.get("state") in ("MEASURED","PREDICTED")
        if usable:
            self.lost_since = None
        else:
            if self.lost_since is None:
                self.lost_since = now_ms
            self.arrival_since = None
            self.descent_allowed = False
            if now_ms-self.lost_since > C.LOST_BRAKE_MS:
                self.state, self.command = "LOST_RELEASE",(0.,0.,0.)
                return None
        if flight.get("ekf_paused"):
            self.arrival_since = None
            self.descent_allowed = False
            self.state, self.command = "EKF_PAUSED",(0.,0.,0.)
            return self._output()
        if usable:
            target_generation = track.get("generation")
            changed = self.generation is not None and target_generation != self.generation
            if changed:
                self.arrival_since = None
                self.descent_allowed = False
            self.generation = target_generation
            ex,ey,ez = p[0],p[1],p[2]-C.TARGET_HEIGHT_M
            horizontal_error = hypot2(ex,ey)
            vx,vy = _bounded_xy(C.KP_XY*ex,C.KP_XY*ey,C.MAX_SPEED_XY)
            vz = max(-C.MAX_SPEED_Z,min(C.MAX_SPEED_Z,C.KP_Z*ez))
            measured = track["state"] == "MEASURED"
            center,size = track.get("center"),track.get("size",0.)
            image_safe = True
            if center is not None:
                margin = C.DESCENT_IMAGE_MARGIN_PX+size*0.5
                image_safe = (margin <= center[0] <= C.IMAGE_WIDTH-margin and
                              margin <= center[1] <= C.IMAGE_HEIGHT-margin)
            if not measured or not image_safe or horizontal_error > C.DESCENT_XY_EXIT_M:
                self.descent_allowed = False
            elif horizontal_error <= C.DESCENT_XY_ENTER_M:
                self.descent_allowed = True
            # NED正z为下降。先对准再下降；缺测期竖直制动，不继续盲降。
            if not measured or (vz > 0 and not self.descent_allowed):
                vz = 0.
            desired = (vx,vy,vz)
            if changed:
                desired = (0.,0.,0.)
            arrived = (horizontal_error <= C.ARRIVAL_XY_M and abs(ez) <= C.ARRIVAL_Z_M)
            # 仅真实观测可建立/维持到位确认。
            if arrived and measured and not changed:
                if self.arrival_since is None:
                    self.arrival_since = now_ms
            else:
                self.arrival_since = None
            holding = self.arrival_since is not None and now_ms-self.arrival_since >= C.ARRIVAL_DWELL_MS
            if changed:
                self.state = "TARGET_CHANGED"
            elif holding:
                self.state = "HOLD"
            elif not measured:
                self.state = "PREDICT"
            elif ez > C.ARRIVAL_Z_M and not self.descent_allowed:
                self.state = "CENTERING"
            else:
                self.state = "ALIGN"
        else:
            desired = (0.,0.,0.)
            self.state = "ACQUIRING" if track.get("state") == "ACQUIRING" else "BRAKING"
        dx,dy = _bounded_xy(desired[0]-self.command[0],desired[1]-self.command[1],C.MAX_ACCEL_XY*dt)
        dz = max(-C.MAX_ACCEL_Z*dt,min(C.MAX_ACCEL_Z*dt,desired[2]-self.command[2]))
        self.command = (self.command[0]+dx,self.command[1]+dy,self.command[2]+dz)
        return self._output()

    def _output(self):
        yaw = None if self.state in ("PRIMING","EKF_PAUSED") else self.yaw
        return {"velocity":self.command,"yaw":yaw,"state":self.state}
