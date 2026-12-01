"""Motor driver for the 4-DOF arm: 4x MX-28AR (firmware MX-28 2.0) + optional XL-320 gripper.

Safety rules built in here:
  * Torque is never switched off automatically, because the arm would fall.
    When something goes wrong the arm is told to hold, and the error is raised.
  * Torque is only switched on after every motor passes its checks, with the
    goal set to the present position so that nothing jumps.
  * Joint limits are checked here and also stored inside each MX-28.

Register addresses: ROBOTIS e-Manual pages for MX-28(2.0) and XL-320.
"""
import math
import signal
import time

from dynamixel_sdk import (COMM_RX_CORRUPT, COMM_SUCCESS, GroupSyncRead, GroupSyncWrite,
                           PacketHandler, PortHandler)

import kinematics as kin

JOINTS = ("joint1", "joint2", "joint3", "joint4")
COUNTS_PER_DEG = 4096 / 360.0
PROFILE_UNIT_DEG_S = 0.229 * 6  # 0.229 rev/min per unit


class ArmError(Exception):
    pass


class MX:
    """MX-28 with 2.0 firmware. Each register is (address, size in bytes)."""
    MODEL, NAME = 30, "MX-28 (2.0 firmware)"
    VOLTS = (10.0, 14.8)
    BAUDS = {9600: 0, 57600: 1, 115200: 2, 1000000: 3, 2000000: 4, 3000000: 5, 4000000: 6}
    ID, BAUD, DRIVE_MODE, OP_MODE, SHADOW_ID = (7, 1), (8, 1), (10, 1), (11, 1), (12, 1)
    HOMING, MAX_POS, MIN_POS = (20, 4), (48, 4), (52, 4)
    TORQUE, HW_ERROR = (64, 1), (70, 1)
    GOAL_PWM, PROFILE_ACC, PROFILE_VEL, GOAL = (100, 2), (108, 4), (112, 4), (116, 4)
    LOAD, POS, VOLT, TEMP = (126, 2), (132, 4), (144, 2), (146, 1)
    ERROR_BITS = {0: "input voltage", 2: "overheating", 3: "encoder",
                  4: "electrical shock / not enough power", 5: "overload"}


class XL:
    """XL-320 (gripper). Different address map, 6 to 8.4 V, TTL only."""
    MODEL, NAME = 350, "XL-320"
    VOLTS = (6.0, 8.4)
    BAUDS = {9600: 0, 57600: 1, 115200: 2, 1000000: 3}
    ID, BAUD, MODE = (3, 1), (4, 1), (11, 1)
    TORQUE, GOAL, SPEED, TORQUE_LIMIT = (24, 1), (30, 2), (32, 2), (35, 2)
    POS, VOLT, TEMP, HW_ERROR = (37, 2), (45, 1), (46, 1), (50, 1)


MODELS = {MX.MODEL: MX, XL.MODEL: XL}


def signed(value, size):
    bits = 8 * size
    return value - (1 << bits) if value >= 1 << (bits - 1) else value


def find_port(configured=None):
    if configured:
        return configured
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    ftdi = [p.device for p in ports if p.vid == 0x0403]  # the U2D2 is an FTDI device
    if len(ftdi) == 1:
        return ftdi[0]
    listing = ", ".join("%s (%s)" % (p.device, p.description) for p in ports) or "none"
    raise ArmError("Could not pick the U2D2 port automatically. Ports found: %s. "
                   "Set \"port\" in config.json, for example \"COM5\"." % listing)


class Bus:
    """Thin layer over the Dynamixel SDK that retries, and raises ArmError on failure."""

    def __init__(self, port_name, baud, port_handler=None):
        self.port = port_handler or PortHandler(port_name)
        self.p2, self.p1 = PacketHandler(2.0), PacketHandler(1.0)
        try:
            opened = self.port.setBaudRate(baud)
        except Exception as exc:
            raise ArmError("Cannot open %s: %s. Close DYNAMIXEL Wizard, and check the "
                           "USB cable." % (port_name, exc))
        if not opened:
            raise ArmError("Baud rate %s is not supported by the SDK." % baud)

    def close(self):
        self.port.closePort()

    def set_baud(self, baud):
        self.port.setBaudRate(baud)

    def _ready(self):
        # A Ctrl+C in the middle of a packet leaves the SDK's busy flag set, which
        # would block every later command. This program is single-threaded, so
        # clearing the flag between transactions is safe.
        self.port.is_using = False

    def ping(self, dxl_id, tries=3):
        for _ in range(tries):
            self._ready()
            model, result, _ = self.p2.ping(self.port, dxl_id)
            if result == COMM_SUCCESS:
                return model
        return None

    def read(self, dxl_id, reg, tries=3):
        addr, size = reg
        for _ in range(tries):
            self._ready()
            data, result, error = self.p2.readTxRx(self.port, dxl_id, addr, size)
            # Bit 7 is only the hardware alert flag; the reading itself is still valid.
            if result == COMM_SUCCESS and not error & 0x7F and len(data) == size:
                return int.from_bytes(bytes(data), "little")
        why = (self.p2.getTxRxResult(result) if result != COMM_SUCCESS
               else self.p2.getRxPacketError(error & 0x7F))
        raise ArmError("Reading motor ID %d (address %d) failed: %s" % (dxl_id, addr, why))

    def write(self, dxl_id, reg, value, tries=3):
        addr, size = reg
        data = list((value & ((1 << (8 * size)) - 1)).to_bytes(size, "little"))
        for _ in range(tries):
            self._ready()
            result, error = self.p2.writeTxRx(self.port, dxl_id, addr, size, data)
            if result == COMM_SUCCESS:
                if error & 0x7F:
                    raise ArmError("Motor ID %d rejected %d at address %d: %s" % (
                        dxl_id, value, addr, self.p2.getRxPacketError(error & 0x7F)))
                return
        raise ArmError("Writing motor ID %d (address %d) failed: %s" % (
            dxl_id, addr, self.p2.getTxRxResult(result)))

    def write_checked(self, dxl_id, reg, value):
        """Write only if different, then read back to prove it was stored."""
        want = value & ((1 << (8 * reg[1])) - 1)
        if self.read(dxl_id, reg) != want:
            self.write(dxl_id, reg, value)
            if self.read(dxl_id, reg) != want:
                raise ArmError("Motor ID %d did not store %d at address %d." % (
                    dxl_id, value, reg[0]))

    def write_unconfirmed(self, dxl_id, reg, value):
        """For ID and baud changes, whose reply can be lost. The caller must ping."""
        self._ready()
        data = list(value.to_bytes(reg[1], "little"))
        self.p2.writeTxRx(self.port, dxl_id, reg[0], reg[1], data)
        time.sleep(0.3)

    def sync_read(self, ids, addr, size, tries=3):
        """Read one block from several motors. Returns {id: bytes}."""
        group = GroupSyncRead(self.port, self.p2, addr, size)
        for dxl_id in ids:
            group.addParam(dxl_id)
        for _ in range(tries):
            self._ready()
            result = group.txRxPacket()
            if result == COMM_SUCCESS and all(len(group.data_dict[i]) == size for i in ids):
                return {i: bytes(group.data_dict[i]) for i in ids}
        raise ArmError("No complete answer from motors %s: %s" % (
            list(ids), self.p2.getTxRxResult(result)))

    def sync_write(self, values, reg):
        addr, size = reg
        group = GroupSyncWrite(self.port, self.p2, addr, size)
        for dxl_id, value in values.items():
            group.addParam(dxl_id, list(value.to_bytes(size, "little")))
        self._ready()
        result = group.txPacket()
        if result != COMM_SUCCESS:
            raise ArmError("Sending goals failed: %s" % self.p2.getTxRxResult(result))

    def scan(self, log=print):
        """Search common baud rates. Returns a list of dicts (baud, protocol, id, model)."""
        found, home = [], self.port.getBaudRate()
        try:
            for baud in sorted(MX.BAUDS):
                log("  scanning %d bps ..." % baud)
                self.set_baud(baud)
                self._ready()
                replies, result = self.p2.broadcastPing(self.port)
                for dxl_id, (model, _) in sorted(replies.items()):
                    found.append(dict(baud=baud, protocol=2, id=dxl_id, model=model))
                if result == COMM_RX_CORRUPT:
                    found.append(dict(baud=baud, protocol=2, id=None, model=None))
                if baud in (57600, 1000000):
                    for dxl_id in range(0, 21):
                        self._ready()
                        model, result, _ = self.p1.ping(self.port, dxl_id)
                        if result == COMM_SUCCESS:
                            found.append(dict(baud=baud, protocol=1, id=dxl_id, model=model))
        finally:
            self.set_baud(home)
        return found


def describe(item):
    if item["id"] is None:
        return ("%d bps: garbled reply. Two motors may share an ID, or the wiring is bad."
                % item["baud"])
    if item["protocol"] == 1:
        name = "OLD protocol 1.0 firmware, needs updating in DYNAMIXEL Wizard"
    else:
        name = MODELS[item["model"]].NAME if item["model"] in MODELS else "unexpected model"
    return "%d bps, protocol %d, ID %d, model %d (%s)" % (
        item["baud"], item["protocol"], item["id"], item["model"], name)


def check_volts(bus, dxl_id, model, label):
    volts = bus.read(dxl_id, model.VOLT) / 10.0
    low, high = model.VOLTS
    if not low <= volts <= high:
        raise ArmError("%s reads %.1f V, but a %s needs %.1f to %.1f V. Switch off the power "
                       "now and fix the supply." % (label, volts, model.NAME, low, high))
    return volts


def setup_motor(bus, cfg, name, log=print):
    """Give the ONE connected motor its ID and baud rate."""
    if name == "gripper":
        model, want_id = XL, cfg["gripper"]["id"]
    else:
        model, want_id = MX, cfg["joints"][name]["id"]
    want_baud = cfg["baud"]
    found = bus.scan(log)
    for item in found:
        log("  found: " + describe(item))
    if not found:
        raise ArmError("No motor answered. Check the motor power, cable and connector.")
    if len(found) != 1 or found[0]["id"] is None:
        raise ArmError("Connect exactly ONE motor for this step. Nothing was changed.")
    motor = found[0]
    if motor["protocol"] == 1:
        raise ArmError("This motor still has protocol 1.0 firmware. Update it to 2.0 in "
                       "DYNAMIXEL Wizard first. Nothing was changed.")
    if motor["model"] != model.MODEL:
        raise ArmError("%s should be a %s (model %d), but this is model %d. Nothing was "
                       "changed." % (name, model.NAME, model.MODEL, motor["model"]))

    current = motor["id"]
    bus.set_baud(motor["baud"])
    check_volts(bus, current, model, name)
    bus.write(current, model.TORQUE, 0)  # EEPROM can only be changed with torque off
    if model is MX:
        for reg, value in ((MX.OP_MODE, 3), (MX.DRIVE_MODE, 0), (MX.SHADOW_ID, 255),
                           (MX.HOMING, 0)):
            bus.write_checked(current, reg, value)
    else:
        bus.write_checked(current, XL.MODE, 2)
    if current != want_id:
        bus.write_unconfirmed(current, model.ID, want_id)
        if bus.ping(want_id) != model.MODEL:
            raise ArmError("The ID change could not be confirmed. Run 'scan' to check.")
    if motor["baud"] != want_baud:
        bus.write_unconfirmed(want_id, model.BAUD, model.BAUDS[want_baud])
    bus.set_baud(want_baud)
    if bus.ping(want_id) != model.MODEL:
        raise ArmError("The baud change could not be confirmed. Run 'scan' to check.")
    log("%s is ready: ID %d at %d bps. Label it." % (name, want_id, want_baud))


class Arm:
    def __init__(self, bus, cfg, calibration=None, log=print):
        self.bus, self.cfg, self.cal, self.log = bus, cfg, calibration, log
        self.ids = [cfg["joints"][n]["id"] for n in JOINTS]
        self.speed = cfg["default_speed_deg_s"]
        self.goal = None  # last commanded servo angles; None until enabled
        self.gripper_ready = False

    # ---- checks and conversions ----

    def check_motors(self):
        for name, dxl_id in zip(JOINTS, self.ids):
            model = self.bus.ping(dxl_id)
            if model is None:
                raise ArmError("%s (ID %d) did not answer. Check its power and cables, "
                               "then run 'scan'." % (name, dxl_id))
            if model != MX.MODEL:
                raise ArmError("%s (ID %d) is model %d, expected %d." % (
                    name, dxl_id, model, MX.MODEL))
            check_volts(self.bus, dxl_id, MX, name)

    def _joint_cal(self):
        if not self.cal:
            raise ArmError("The arm is not calibrated yet. Run: python arm.py calibrate")
        return [self.cal["joints"][n] for n in JOINTS]

    def limits(self):
        return [(c["min_deg"], c["max_deg"]) for c in self._joint_cal()]

    def to_raw(self, angles):
        return [int(round(c["zero"] + c["direction"] * a * COUNTS_PER_DEG))
                for a, c in zip(angles, self._joint_cal())]

    def to_deg(self, raws):
        return [c["direction"] * (r - c["zero"]) / COUNTS_PER_DEG
                for r, c in zip(raws, self._joint_cal())]

    def read_raw(self):
        data = self.bus.sync_read(self.ids, *MX.POS)
        return [signed(int.from_bytes(data[i], "little"), 4) for i in self.ids]

    def read_deg(self):
        return self.to_deg(self.read_raw())

    def check_faults(self, need_torque=True):
        # GroupSyncRead hides each motor's error byte, so read the registers instead.
        start = MX.TORQUE[0]
        data = self.bus.sync_read(self.ids, start, MX.HW_ERROR[0] - start + 1)
        for name, dxl_id in zip(JOINTS, self.ids):
            error, torque = data[dxl_id][-1], data[dxl_id][0]
            if error:
                names = [t for bit, t in MX.ERROR_BITS.items() if error >> bit & 1]
                raise ArmError("%s (ID %d) reports a hardware error: %s. Support the arm, "
                               "switch off the power, and find the cause before retrying." % (
                                   name, dxl_id, ", ".join(names) or hex(error)))
            if need_torque and not torque:
                raise ArmError("%s (ID %d) has lost torque. Support the arm, then run "
                               "'relax' and start again." % (name, dxl_id))

    def status(self):
        rows = []
        for name, dxl_id in zip(JOINTS, self.ids):
            raw = signed(self.bus.read(dxl_id, MX.POS), 4)
            rows.append(dict(
                name=name, id=dxl_id, raw=raw,
                torque=self.bus.read(dxl_id, MX.TORQUE),
                volts=self.bus.read(dxl_id, MX.VOLT) / 10.0,
                temp=self.bus.read(dxl_id, MX.TEMP),
                load=signed(self.bus.read(dxl_id, MX.LOAD), 2) / 10.0,
                error=self.bus.read(dxl_id, MX.HW_ERROR)))
        if self.cal:
            for row, angle in zip(rows, self.to_deg([r["raw"] for r in rows])):
                row["deg"] = angle
        return rows

    # ---- torque on / off ----

    def _raw_limits(self):
        pairs = []
        for c in self._joint_cal():
            ends = [c["zero"] + c["direction"] * d * COUNTS_PER_DEG
                    for d in (c["min_deg"], c["max_deg"])]
            low, high = math.floor(min(ends)), math.ceil(max(ends))
            if low < 0 or high > 4095:
                raise ArmError("The calibration is outside the motor's 0-4095 range. "
                               "Calibrate again.")
            pairs.append((low, high))
        return pairs

    def enable(self):
        """Check every motor, then switch torque on at the present position."""
        raw_limits = self._raw_limits()
        self.check_motors()
        self.check_faults(need_torque=False)
        torque = [self.bus.read(i, MX.TORQUE) for i in self.ids]

        # Pass 1: check and configure. No motor is energised in this pass.
        for name, i, on, (low, high) in zip(JOINTS, self.ids, torque, raw_limits):
            stored = ((MX.OP_MODE, 3), (MX.DRIVE_MODE, 0), (MX.MIN_POS, low), (MX.MAX_POS, high))
            if self.bus.read(i, MX.HOMING) != 0:
                raise ArmError("%s has a homing offset. Run 'setup' for it, then calibrate "
                               "again." % name)
            if on:
                if any(self.bus.read(i, reg) != value for reg, value in stored):
                    raise ArmError("%s is already holding with different settings. Support "
                                   "the arm, run 'relax', then try again." % name)
            else:
                if (self.bus.read(i, MX.MIN_POS), self.bus.read(i, MX.MAX_POS)) != (low, high):
                    # Open the range first, so min is never above max in between.
                    self.bus.write_checked(i, MX.MIN_POS, 0)
                    self.bus.write_checked(i, MX.MAX_POS, 4095)
                for reg, value in stored:
                    self.bus.write_checked(i, reg, value)
        raws = self.read_raw()
        for name, raw, (low, high), angle in zip(JOINTS, raws, raw_limits, self.to_deg(raws)):
            if not low <= raw <= high:
                raise ArmError("%s is at %.0f deg (raw %d), outside its limits. If torque is "
                               "off, move it back by hand. If the angle looks wrong, "
                               "power-cycle the motors. No torque was switched on."
                               % (name, angle, raw))
        pwm = int(885 * self.cfg["pwm_percent"] / 100)
        backstop = math.ceil(1.5 * self.cfg["max_speed_deg_s"] / PROFILE_UNIT_DEG_S)
        for i, raw, on in zip(self.ids, raws, torque):
            self.bus.write_checked(i, MX.GOAL_PWM, pwm)
            self.bus.write_checked(i, MX.PROFILE_ACC, 0)
            self.bus.write_checked(i, MX.PROFILE_VEL, backstop)
            if not on:
                self.bus.write_checked(i, MX.GOAL, raw)

        # Pass 2: everything passed, so switch on. Goals equal present positions.
        try:
            for i, on in zip(self.ids, torque):
                if not on:
                    self.bus.write_checked(i, MX.TORQUE, 1)
            goal = self.to_deg([self.bus.read(i, MX.GOAL) for i in self.ids])
            self.check_faults()
        except (ArmError, OSError) as exc:
            raise ArmError("%s Some joints may already be holding and others limp. Keep "
                           "supporting the arm and run 'relax'." % exc)
        self.goal = goal

    def relax(self):
        """Switch torque off everywhere. THE ARM FALLS: ask someone to hold it first."""
        self.goal = None
        failed = []
        for dxl_id in self.ids:
            try:
                self.bus.write(dxl_id, MX.TORQUE, 0)
            except ArmError as exc:
                failed.append(str(exc))
        if self.cfg["gripper"]["enabled"]:
            try:
                self.bus.write(self.cfg["gripper"]["id"], XL.TORQUE, 0)
            except ArmError as exc:
                failed.append(str(exc))
            self.gripper_ready = False
        if failed:
            raise ArmError("Some motors may still have torque: " + " | ".join(failed))

    # ---- planning: these only compute a path, nothing moves ----

    def geometry(self):
        g = self.cfg["geometry_mm"]
        missing = [k for k, v in g.items() if v is None]
        if missing:
            raise ArmError("Measure the arm and fill in geometry_mm in config.json first. "
                           "Missing: %s" % ", ".join(missing))
        return g

    def _clearance(self, angles):
        """Smallest height above the allowed minimum, in mm. Negative is too low."""
        j3, j4, tip = kin.forward(angles, self.cfg["geometry_mm"])
        return min(j3[2] - self.cfg["min_joint_z_mm"], j4[2] - self.cfg["min_joint_z_mm"],
                   tip[2] - self.cfg["min_tip_z_mm"])

    def _validate(self, path):
        for point in path:
            for name, angle, (low, high) in zip(JOINTS, point, self.limits()):
                # Half a degree of slack covers the rounding of a start at a limit.
                if not math.isfinite(angle) or not low - 0.5 <= angle <= high + 0.5:
                    raise ArmError("%s would reach %.1f deg; its limits are %.1f to %.1f. "
                                   "The arm was not moved." % (name, angle, low, high))
        if None not in self.cfg["geometry_mm"].values():
            floor = min(0.0, self._clearance(path[0]))  # allow moving up from a low start
            if any(self._clearance(p) < floor - 0.5 for p in path):
                raise ArmError("That path would go too close to the table. "
                               "The arm was not moved.")
        return path

    @staticmethod
    def _eased(n=100):
        return [(1 - math.cos(math.pi * k / n)) / 2 for k in range(n + 1)]

    def plan_joints(self, start, target):
        for name, angle, (low, high) in zip(JOINTS, target, self.limits()):
            if not (math.isfinite(angle) and low <= angle <= high):
                raise ArmError("%s: %.1f deg is outside its limits (%.1f to %.1f). "
                               "The arm was not moved." % (name, angle, low, high))
        return self._validate([[a + s * (b - a) for a, b in zip(start, target)]
                               for s in self._eased()])

    def _inverse(self, point, wrist, near):
        if not all(math.isfinite(v) for v in (*point, wrist)):
            raise ArmError("Positions must be ordinary numbers.")
        try:
            return kin.inverse(point, wrist, self.geometry(), near, self.limits())
        except kin.Unreachable as exc:
            raise ArmError("%s The arm was not moved." % exc)

    def plan_tip(self, start, point, wrist=0.0):
        """Joint-space move to a tip position."""
        return self.plan_joints(start, self._inverse(point, wrist, start))

    def plan_line(self, start, point, wrist=0.0):
        """Straight-line tip move."""
        p0 = kin.forward(start, self.geometry())[2]
        path = [list(start)]
        for s in self._eased()[1:]:
            p = [a + s * (b - a) for a, b in zip(p0, point)]
            path.append(self._inverse(p, start[3] + s * (wrist - start[3]), path[-1]))
            if max(abs(a - b) for a, b in zip(path[-1], path[-2])) > 8:
                raise ArmError("A straight line there would make the arm flip. "
                               "The arm was not moved.")
        return self._validate(path)

    def plan_pick_place(self):
        """Plan the whole MATLAB task up front. Returns a list of (label, path or grip)."""
        task, start = self.cfg["task"], self._need_enabled()
        tilt, hover = task["place_wrist_deg"], task["hover"]
        pick, place = task["pick"], task["place"]
        above_pick = [pick[0], pick[1], pick[2] + hover]
        above_place = [place[0], place[1], place[2] + hover]
        steps, here = [("open gripper", "open")], start
        for label, plan, point, wrist, grip in (
                ("above pick", self.plan_tip, above_pick, 0, None),
                ("down to pick", self.plan_line, pick, 0, "close"),
                ("lift", self.plan_line, above_pick, 0, None),
                ("above place", self.plan_tip, above_place, tilt, None),
                ("down to place", self.plan_line, place, tilt, "open"),
                ("back up", self.plan_line, above_place, tilt, None)):
            path = plan(here, point, wrist)
            steps.append((label, path))
            here = path[-1]
            if grip:
                steps.append((grip + " gripper", grip))
        steps.append(("home", self.plan_joints(here, [0.0] * 4)))
        return steps

    # ---- motion ----

    def _need_enabled(self):
        if self.goal is None:
            raise ArmError("Torque is off. Restart 'run' to switch it on.")
        return list(self.goal)

    def duration(self, path):
        steps = len(path) - 1
        fastest = max(abs(a - b) for p, q in zip(path, path[1:]) for a, b in zip(p, q))
        return max(0.5, fastest * steps / self.speed)

    def set_speed(self, speed):
        if not 1 <= speed <= self.cfg["max_speed_deg_s"]:
            raise ArmError("Speed must be 1 to %s deg/s." % self.cfg["max_speed_deg_s"])
        self.speed = speed

    def _send(self, angles):
        self.bus.sync_write(dict(zip(self.ids, self.to_raw(angles))), MX.GOAL)
        self.goal = list(angles)

    def hold_here(self):
        """Stop pushing: make the present position (kept inside the limits) the goal."""
        self._send([min(max(a, low), high)
                    for a, (low, high) in zip(self.read_deg(), self.limits())])

    def execute(self, path, rate=25.0, max_lag=12.0, lag_time=0.4):
        """Follow a planned path. Returns True if it finished, False after Ctrl+C."""
        start = self._need_enabled()
        if max(abs(a - b) for a, b in zip(start, path[0])) > 1.0:
            raise ArmError("This path does not start where the arm is. Plan it again.")
        self.check_faults()
        temps = self.bus.sync_read(self.ids, *MX.TEMP)
        for name, i in zip(JOINTS, self.ids):
            if temps[i][0] >= self.cfg["max_start_temp_c"]:
                raise ArmError("%s is at %d C. Let it cool before moving." % (name, temps[i][0]))

        stop_requested = []
        old_handler = signal.signal(signal.SIGINT, lambda *_: stop_requested.append(True))
        period, total, steps = 1.0 / rate, self.duration(path), len(path) - 1
        elapsed, late_since, tick, last = 0.0, None, 0, time.monotonic()
        try:
            while True:
                if stop_requested:
                    return False  # the motors keep holding the last small step
                now = time.monotonic()
                # If the computer stalls, continue slowly instead of jumping ahead.
                elapsed = min(total, elapsed + min(now - last, 2 * period))
                last = now
                place = elapsed / total * steps
                k = min(int(place), steps - 1)
                self._send([a + (place - k) * (b - a) for a, b in zip(path[k], path[k + 1])])

                # Sync writes get no reply, so prove the motors are following.
                lags = [abs(g - a) for g, a in zip(self.goal, self.read_deg())]
                if max(lags) > max_lag:
                    late_since = late_since or now
                    if now - late_since > lag_time:
                        raise ArmError("%s is %.0f deg behind its goal. It may be blocked, "
                                       "overloaded or unplugged." % (
                                           JOINTS[lags.index(max(lags))], max(lags)))
                else:
                    late_since = None
                if tick % 10 == 0:
                    self.check_faults()
                if elapsed >= total and late_since is None:
                    self.check_faults()
                    return True
                tick += 1
                time.sleep(max(0.0, period - (time.monotonic() - now)))
        except (ArmError, OSError) as exc:  # unplugging the USB raises an OSError
            try:
                self.hold_here()
                note = "The arm was told to hold where it is."
            except (ArmError, OSError):
                note = ("The stop command could not be confirmed. Motors that still have "
                        "power and torque keep holding their last goal.")
            raise ArmError("%s %s Keep clear, and support the arm before you cut the "
                           "power." % (exc, note))
        finally:
            signal.signal(signal.SIGINT, old_handler)

    # ---- gripper ----

    def enable_gripper(self):
        g = self.cfg["gripper"]
        if not g["enabled"]:
            return
        if not self.cal or "gripper" not in self.cal:
            raise ArmError("The gripper is not calibrated. Run: python arm.py calibrate-gripper")
        dxl_id = g["id"]
        if self.bus.ping(dxl_id) != XL.MODEL:
            raise ArmError("The gripper XL-320 (ID %d) did not answer." % dxl_id)
        check_volts(self.bus, dxl_id, XL, "gripper")
        if self.bus.read(dxl_id, XL.HW_ERROR):
            raise ArmError("The gripper reports a hardware error. Switch off its power.")
        position = self.bus.read(dxl_id, XL.POS)
        ends = sorted(self.cal["gripper"][k] for k in ("open", "closed"))
        if not ends[0] - 15 <= position <= ends[1] + 15:
            raise ArmError("The gripper is outside its calibrated range. Support it and "
                           "calibrate it again.")
        # Set speed and torque limits BEFORE the goal: speed 0 means full speed.
        self.bus.write_checked(dxl_id, XL.SPEED, max(1, min(300, int(g["speed"]))))
        self.bus.write_checked(dxl_id, XL.TORQUE_LIMIT,
                               int(1023 * min(60, g["torque_percent"]) / 100))
        self.bus.write(dxl_id, XL.GOAL, min(max(position, ends[0]), ends[1]))
        self.bus.write_checked(dxl_id, XL.TORQUE, 1)
        self.gripper_ready = True

    def grip(self, action, wait=3.0):
        """Open or close. Returns False if no gripper is in use."""
        if not self.gripper_ready:
            return False
        dxl_id, cal = self.cfg["gripper"]["id"], self.cal["gripper"]
        target = cal["open"] if action == "open" else cal["closed"]
        self.bus.write(dxl_id, XL.GOAL, target)
        deadline, position, still = time.monotonic() + wait, None, 0
        while time.monotonic() < deadline and still < 4:
            time.sleep(0.1)
            before, position = position, self.bus.read(dxl_id, XL.POS)
            if abs(position - target) <= 5:
                return True
            still = still + 1 if before is not None and abs(position - before) <= 1 else 0
        if self.bus.read(dxl_id, XL.HW_ERROR):
            raise ArmError("The gripper reports a hardware error. Switch off its power.")
        if action == "open":
            raise ArmError("The gripper did not open fully. Check for a jam.")
        # Closed on an object: keep only a light squeeze so the motor does not overheat.
        squeeze = min(10, abs(target - position))
        self.bus.write(dxl_id, XL.GOAL, position + (squeeze if target > position else -squeeze))
        return True


def joint_calibration(zero, negative, positive, margin=2.0):
    """Turn three hand-taught raw positions into a joint's calibration."""
    if not all(0 <= r <= 4095 for r in (zero, negative, positive)):
        raise ArmError("The movement crosses the motor's 0/4095 point (raw readings %d, %d, "
                       "%d). Power-cycle the motors and retry. If it happens again, remount "
                       "the horn so that the straight-up pose reads near 2048."
                       % (negative, zero, positive))
    direction = 1 if positive > negative else -1
    low = direction * (negative - zero) / COUNTS_PER_DEG + margin
    high = direction * (positive - zero) / COUNTS_PER_DEG - margin
    if low > -5 or high < 5:
        raise ArmError("The joint must move at least 7 deg to both sides of straight up "
                       "(after the margin, got %.1f to %.1f deg). Check the order of the "
                       "two ends." % (low, high))
    return dict(zero=zero, direction=direction,
                min_deg=round(max(low, -90.0), 2), max_deg=round(min(high, 90.0), 2))
