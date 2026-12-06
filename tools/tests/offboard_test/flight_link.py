"""MAVLink transport for the local velocity-only Offboard test."""

import struct
import time

import config as C
from pose_solver import finite, hypot2


CRC_EXTRA = {0: 50, 31: 246, 32: 185, 76: 152, 77: 143, 84: 143, 230: 163, 245: 130}

# LOCAL_NED velocity only. Ignore position, acceleration, yaw and yaw rate.
VELOCITY_MASK = 1 | 2 | 4 | 64 | 128 | 256 | 1024 | 2048
STREAM_STALE_REASON = {32: "LOCAL_POSITION_STALE", 31: "ATTITUDE_STALE",
                       230: "ESTIMATOR_STALE", 245: "LANDED_STATE_STALE"}
STARTUP_REQUEST_SYSTEM = 1  # Default destination for telemetry requests before binding.


class Clock:
    def __init__(self):
        self.value = 0
        self.previous = time.ticks_us() if hasattr(time,"ticks_us") else None
    def now_us(self):
        if self.previous is None:
            return time.monotonic_ns()//1000
        current = time.ticks_us()
        self.value += time.ticks_diff(current,self.previous)
        self.previous = current
        return self.value

def crc(data, extra):
    value = 65535
    for byte in data:
        tmp = byte^(value&255)
        tmp = (tmp^(tmp<<4))&255
        value = ((value>>8)^(tmp<<8)^(tmp<<3)^(tmp>>4))&65535
    tmp = extra^(value&255)
    tmp = (tmp^(tmp<<4))&255
    return ((value>>8)^(tmp<<8)^(tmp<<3)^(tmp>>4))&65535

def pack_message(mid, payload, seq, sysid, compid):
    payload = payload.rstrip(b"\0") or b"\0"
    head = bytes((len(payload),0,0,seq&255,sysid,compid,mid&255,(mid>>8)&255,(mid>>16)&255))
    return b"\xfd"+head+payload+struct.pack("<H",crc(head+payload,CRC_EXTRA[mid]))

def padded(p, size):
    return (p+b"\0"*size)[:size]

class Parser:
    def __init__(self):
        self.buffer = bytearray()
        self.bad_crc = self.signed_rejected = self.skipped = 0
    def feed(self, data):
        self.buffer.extend(data)
        buf, start, packets = self.buffer,0,[]
        while start < len(buf):
            if buf[start] not in (253,254):
                start += 1
                continue
            if len(buf)-start < 2:
                break
            v2 = buf[start] == 253
            header = 10 if v2 else 6
            if len(buf)-start < header:
                break
            if v2 and buf[start+2]&254:
                start += 1
                continue
            signed = v2 and buf[start+2]&1
            begin = start+header
            end = begin+buf[start+1]
            next_start = end+2+(13 if signed else 0)
            if next_start > len(buf):
                break
            if v2:
                sysid,compid = buf[start+5],buf[start+6]
                mid = buf[start+7]|(buf[start+8]<<8)|(buf[start+9]<<16)
            else:
                sysid,compid,mid = buf[start+3],buf[start+4],buf[start+5]
            if signed:
                self.signed_rejected += 1
            elif mid not in CRC_EXTRA:
                self.skipped += 1
            elif crc(buf[start+1:end],CRC_EXTRA[mid]) != (buf[end]|buf[end+1]<<8):
                self.bad_crc += 1
                start += 1
                continue
            else:
                packets.append((mid,sysid,compid,bytes(buf[begin:end])))
            start = next_start
        if start:
            self.buffer = buf[start:]
        if len(self.buffer) > 1024:
            self.buffer = bytearray()
        return packets


def fresh(stamp, now, max_age):
    return stamp is not None and 0 <= now - stamp <= max_age


class FlightLink:
    def __init__(self, uart=None, clock=None, on_event=None):
        if uart is None:
            from pyb import UART
            uart = UART(C.UART_ID, C.BAUDRATE, bits=8, parity=None, stop=1,
                        timeout=5, timeout_char=2, read_buf_len=4096)
        self.uart = uart
        self.clock = clock or Clock()
        self.on_event = on_event
        self.parser = Parser()
        self.target = None
        self.sequence = 0
        self.heartbeat_us = None
        self.armed, self.mode = False, 0
        self.position = self.velocity = self.position_boot_ms = None
        self.estimator = self.landed_state = None
        self.tilt_cos = None
        self.received_us = {}
        self.requested_us = {}
        self.last_heartbeat_tx = self.last_request = -10000000
        self.first_tx_us = self.last_tx_us = None
        self.written = self.max_tx_gap_us = 0

    def _event(self, name, now, detail=""):
        if self.on_event is not None:
            self.on_event(name, now, detail)

    def _write(self, mid, payload):
        packet = pack_message(mid, payload, self.sequence, C.SOURCE_SYSTEM, C.SOURCE_COMPONENT)
        self.sequence = (self.sequence + 1) & 255
        try:
            return self.uart.write(packet) == len(packet)
        except OSError:
            return False

    def _receive_heartbeat(self, sysid, compid, payload, now):
        custom, _, autopilot, base, _, _ = struct.unpack("<IBBBBB", padded(payload, 9))
        if autopilot != 12 or compid != C.TARGET_COMPONENT:
            return
        if C.TARGET_SYSTEM is not None and sysid != C.TARGET_SYSTEM:
            return
        if self.target is None:
            self.target = (sysid, compid)
            if C.TARGET_SYSTEM is None and sysid != STARTUP_REQUEST_SYSTEM:
                self.requested_us.clear()
        if (sysid, compid) != self.target:
            return
        was_armed, previous_mode = self.armed, self.mode
        self.heartbeat_us = now
        self.armed = bool(base & 128)
        self.mode = (custom >> 16) & 255 if base & 1 else 0
        if self.armed != was_armed:
            self._event("ARMED" if self.armed else "DISARMED", now)
        if self.mode != previous_mode:
            self._event("MODE", now, "%d -> %d" % (previous_mode, self.mode))

    def _receive_position(self, payload, now):
        boot_ms, x, y, z, vx, vy, vz = struct.unpack("<I6f", padded(payload, 28))
        position, velocity = (x, y, z), (vx, vy, vz)
        if not finite(position + velocity):
            self.position = self.velocity = None
            return
        if self.position_boot_ms is not None:
            delta_ms = ((boot_ms - self.position_boot_ms + (1 << 31)) & 0xffffffff) - (1 << 31)
            if delta_ms <= 0:
                if delta_ms < -1000:
                    self.position = self.velocity = self.position_boot_ms = None
                    self._event("PX4_BOOT_RESET", now)
                return
            if self.position is not None:
                old_x, old_y, old_z = self.position
                dt = delta_ms / 1000.
                if hypot2(x - old_x, y - old_y) > .30 + 1.5 * dt or abs(z - old_z) > .25 + dt:
                    self._event("LOCAL_POSITION_JUMP", now)
        self.position, self.velocity, self.position_boot_ms = position, velocity, boot_ms
        self.received_us[32] = now

    def _receive(self, mid, sysid, compid, payload, now):
        if mid == 0:
            self._receive_heartbeat(sysid, compid, payload, now)
            return
        if (sysid, compid) != self.target:
            return
        if mid == 32:
            self._receive_position(payload, now)
        elif mid == 31:
            _, w, x, y, z, _, _, _ = struct.unpack("<I7f", padded(payload, 32))
            size_squared = w*w + x*x + y*y + z*z
            if not .8 < size_squared < 1.2:
                self.tilt_cos = None
                return
            self.tilt_cos = 1. - 2. * (x*x + y*y) / size_squared
            self.received_us[mid] = now
        elif mid == 230:
            values = struct.unpack("<8fH", padded(payload, 42)[8:42])
            self.estimator = (now, values[-1], values[0])
            self.received_us[mid] = now
        elif mid == 245:
            self.landed_state = padded(payload, 2)[1]
            self.received_us[mid] = now
        elif mid == 77:
            command, result = struct.unpack("<HB", padded(payload, 3))
            if command == 511:
                self._event("STREAM_ACK", now, "result=%d" % result)

    def heartbeat_fresh(self, now):
        return fresh(self.heartbeat_us, now, C.OFFBOARD_HEARTBEAT_US)

    def health(self, now):
        if not self.heartbeat_fresh(now):
            return "HEARTBEAT_STALE"
        for mid, _, max_age in C.OFFBOARD_STREAMS:
            if not fresh(self.received_us.get(mid), now, max_age):
                return STREAM_STALE_REASON[mid]
        if self.position is None:
            return "LOCAL_POSITION_INVALID"
        if self.tilt_cos is None or self.tilt_cos < .70:
            return "ATTITUDE_INVALID_OR_TILT_EXCESSIVE"
        _, flags, ratio = self.estimator
        if (flags & C.REQUIRED_EKF_FLAGS) != C.REQUIRED_EKF_FLAGS or flags & C.BAD_EKF_FLAGS:
            return "ESTIMATOR_FLAGS_INVALID"
        if not 0. <= ratio <= C.RATIO_PAUSE_MAX:
            return "ESTIMATOR_RATIO_INVALID"
        return "OK"

    def read(self, control_due):
        # Bound input work and give the control loop a chance after each batch.
        budget = 1024
        while budget > 0:
            pending = self.uart.any()
            if not pending:
                break
            data = self.uart.read(min(budget, 256, pending))
            if not data:
                break
            budget -= len(data)
            for mid, sysid, compid, payload in self.parser.feed(data):
                self._receive(mid, sysid, compid, payload, self.clock.now_us())
            control_due()

    def _request_streams(self, now):
        if (not C.REQUEST_STREAMS or self.armed
                or now - self.last_request < C.STREAM_REQUEST_GAP_US
                or (self.target is not None and not self.heartbeat_fresh(now))):
            return
        for mid, hz, max_age in C.OFFBOARD_STREAMS:
            requested = self.requested_us.get(mid)
            stale = not fresh(self.received_us.get(mid), now, max_age)
            if requested is None or (stale and now - requested >= C.STREAM_REQUEST_RETRY_US):
                if self.target is None:
                    sysid = STARTUP_REQUEST_SYSTEM if C.TARGET_SYSTEM is None else C.TARGET_SYSTEM
                    compid = C.TARGET_COMPONENT
                else:
                    sysid, compid = self.target
                payload = struct.pack("<7fHBBB", float(mid), 1000000. / hz, 0., 0., 0.,
                                      0., 0., 511, sysid, compid, 0)
                if self._write(76, payload):
                    self.requested_us[mid] = now
                    self._event("REQUEST", now, "mid=%d hz=%d" % (mid, hz))
                self.last_request = now
                return

    def service(self, now):
        if now - self.last_heartbeat_tx >= 1000000:
            self.last_heartbeat_tx = now
            self._write(0, struct.pack("<IBBBBB", 0, 18, 8, 0, 4, 3))
        self._request_streams(now)

    def reset_setpoint_timing(self):
        self.first_tx_us = self.last_tx_us = None

    def continuous_setpoints(self, now):
        return (self.first_tx_us is not None
                and self.last_tx_us - self.first_tx_us >= C.PRIMING_DURATION_US
                and fresh(self.last_tx_us, now, C.CONTROL_GAP_US - 1))

    def send_velocity(self, velocity, now, target):
        if not finite(velocity):
            return False
        sysid, compid = target
        vx, vy, vz = velocity
        payload = struct.pack("<I11fHBBB", (now // 1000) & 0xffffffff, 0., 0., 0.,
                              vx, vy, vz, 0., 0., 0., 0., 0., VELOCITY_MASK, sysid, compid, 1)
        if not self._write(84, payload):
            return False
        written_at = self.clock.now_us()
        if self.last_tx_us is None:
            self.first_tx_us = written_at
        else:
            gap = written_at - self.last_tx_us
            self.max_tx_gap_us = max(self.max_tx_gap_us, gap)
            if not 0 <= gap < C.CONTROL_GAP_US:
                self.first_tx_us = written_at
        self.last_tx_us = written_at
        self.written += 1
        return True
