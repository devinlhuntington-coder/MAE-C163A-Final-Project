"""Simulated motors that speak real Protocol 2.0 bytes, so the real SDK can be tested.

This checks the program's logic and packets. It does NOT model gravity, torque,
wiring or electrical noise, so it cannot prove that the real arm is safe.
"""
import time

from dynamixel_sdk import PacketHandler, PortHandler

from driver import COUNTS_PER_DEG, MX, PROFILE_UNIT_DEG_S, XL, JOINTS

_crc = PacketHandler(2.0).updateCRC


class SimMotor:
    def __init__(self, model, dxl_id, baud, position=None):
        self.model, self.mem = model, bytearray(700)
        self.position = float(position if position is not None
                              else (2048 if model is MX else 512))
        self.stuck = self.silent = False
        self.last = time.monotonic()
        self.put((0, 2), model.MODEL)
        self.put(model.ID, dxl_id)
        self.put(model.BAUD, model.BAUDS[baud])
        self.put(model.TEMP, 30)
        if model is MX:
            for reg, value in ((MX.OP_MODE, 3), (MX.SHADOW_ID, 255), (MX.MAX_POS, 4095),
                               (MX.VOLT, 120), (MX.GOAL_PWM, 885)):
                self.put(reg, value)
        else:
            for reg, value in ((XL.MODE, 2), (XL.VOLT, 74), (XL.TORQUE_LIMIT, 1023)):
                self.put(reg, value)

    def get(self, reg):
        return int.from_bytes(self.mem[reg[0]:reg[0] + reg[1]], "little")

    def put(self, reg, value):
        self.mem[reg[0]:reg[0] + reg[1]] = int(value).to_bytes(reg[1], "little", signed=value < 0)

    @property
    def baud(self):
        return {v: k for k, v in self.model.BAUDS.items()}[self.get(self.model.BAUD)]

    def update(self):
        now = time.monotonic()
        dt, self.last = now - self.last, now
        if self.get(self.model.TORQUE) and not self.stuck:
            if self.model is MX:
                speed = (self.get(MX.PROFILE_VEL) * PROFILE_UNIT_DEG_S or 330) * COUNTS_PER_DEG
            else:
                speed = (self.get(XL.SPEED) * 0.111 * 6 or 684) / 0.29
            gap = self.get(self.model.GOAL) - self.position
            self.position += max(-speed * dt, min(speed * dt, gap))
        self.put(self.model.POS, round(self.position))

    def write(self, addr, data):
        """Return a Protocol 2.0 error number, or 0 when accepted."""
        self.update()
        value, torque = int.from_bytes(data, "little"), self.model.TORQUE[0]
        if addr < torque and self.get(self.model.TORQUE):
            return 7  # EEPROM is locked while torque is on
        if self.model is MX and addr == MX.GOAL[0]:
            if not self.get(MX.MIN_POS) <= value <= self.get(MX.MAX_POS):
                return 4
        if self.model is XL and addr == XL.GOAL[0] and value > 1023:
            return 4
        self.mem[addr:addr + len(data)] = data
        return 0


class FakeSerial:
    def __init__(self, motors, baud):
        self.motors, self.baud, self.rx = motors, baud, bytearray()

    def close(self):
        pass

    def reset_input_buffer(self):
        self.rx.clear()

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, count):
        out = bytes(self.rx[:max(0, count)])
        del self.rx[:len(out)]
        return out

    def _reply(self, motor, dxl_id, error=0, data=b""):
        if motor.silent:
            return
        if motor.model is MX and motor.get(MX.HW_ERROR):
            error |= 0x80
        body = bytes([0x55, error]) + bytes(data)
        # Byte stuffing, as required by Protocol 2.0
        body = body.replace(b"\xff\xff\xfd", b"\xff\xff\xfd\xfd")
        packet = list(b"\xff\xff\xfd\x00" + bytes([dxl_id])
                      + (len(body) + 2).to_bytes(2, "little") + body + b"\0\0")
        crc = _crc(0, packet, len(packet) - 2)
        packet[-2:] = [crc & 0xFF, crc >> 8]
        self.rx += bytes(packet)

    def write(self, packet):
        p = list(packet)
        if p[:4] != [0xFF, 0xFF, 0xFD, 0x00]:
            return len(p)  # not Protocol 2.0: these motors ignore it
        crc = _crc(0, p, len(p) - 2)
        assert p[-2:] == [crc & 0xFF, crc >> 8], "bad CRC sent"
        target, instruction = p[4], p[7]
        params = bytes(p[8:-2]).replace(b"\xff\xff\xfd\xfd", b"\xff\xff\xfd")
        live = [m for m in self.motors if m.baud == self.baud]
        for motor in live:
            motor.update()

        def word(k):
            return int.from_bytes(params[k:k + 2], "little")

        by_id = {}
        for motor in live:
            by_id.setdefault(motor.get(motor.model.ID), []).append(motor)
        if instruction == 1 and target == 254:
            for dxl_id in sorted(by_id):
                if len(by_id[dxl_id]) > 1:
                    self.rx += b"\xff\xff\xfd\x00\x01garbled-reply"  # replies collide
                else:
                    motor = by_id[dxl_id][0]
                    self._reply(motor, dxl_id, 0, bytes(motor.mem[0:2]) + b"\x2d")
        elif instruction == 0x82:  # sync read
            addr, size = word(0), word(2)
            for dxl_id in params[4:]:
                for motor in by_id.get(dxl_id, []):
                    self._reply(motor, dxl_id, 0, motor.mem[addr:addr + size])
        elif instruction == 0x83:  # sync write: no reply, even when it is rejected
            addr, size = word(0), word(2)
            for k in range(4, len(params), size + 1):
                for motor in by_id.get(params[k], []):
                    motor.write(addr, params[k + 1:k + 1 + size])
        else:
            for motor in by_id.get(target, []):
                if instruction == 1:
                    self._reply(motor, target, 0, bytes(motor.mem[0:2]) + b"\x2d")
                elif instruction == 2:
                    self._reply(motor, target, 0, motor.mem[word(0):word(0) + word(2)])
                elif instruction == 3:
                    self._reply(motor, target, motor.write(word(0), params[2:]))
        return len(p)


class SimPort(PortHandler):
    def __init__(self, motors):
        super().__init__("SIMULATED")
        self.motors = motors

    def setupPort(self, cflag_baud):
        self.ser = FakeSerial(self.motors, self.baudrate)
        self.is_open = True
        self.tx_time_per_byte = 10000.0 / self.baudrate
        return True


def demo(cfg):
    """A ready-to-use simulated arm: returns (port, calibration). Edits cfg in memory."""
    cfg["gripper"]["enabled"] = True
    for key, value in (("a2", 75.0), ("G", 50.0)):
        if cfg["geometry_mm"][key] is None:
            cfg["geometry_mm"][key] = value
    motors = [SimMotor(MX, cfg["joints"][n]["id"], cfg["baud"]) for n in JOINTS]
    motors.append(SimMotor(XL, cfg["gripper"]["id"], cfg["baud"]))
    joint = dict(zero=2048, direction=1, min_deg=-90.0, max_deg=90.0)
    calibration = dict(joints={n: dict(joint) for n in JOINTS},
                       gripper=dict(open=400, closed=600))
    return SimPort(motors), calibration
