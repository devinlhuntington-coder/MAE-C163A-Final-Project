"""Run with: python -m pytest -q   (no hardware needed)"""
import itertools
import json
import math
import os
import signal
import threading

import pytest

import arm as cli
import kinematics as kin
import sim
from driver import JOINTS, MX, XL, Arm, ArmError, Bus, joint_calibration, setup_motor

G = dict(d1=69.76, a1=37.4, a2=110.0, a3=80.0, G=50.0)
LIMITS = [(-90, 90)] * 4
HERE = os.path.dirname(os.path.abspath(__file__))


def load_config():
    with open(os.path.join(HERE, "config.json"), encoding="utf-8") as f:
        return json.load(f)


def make(**geometry):
    cfg = load_config()
    cfg["geometry_mm"].update(dict(dict(a2=75.0, G=50.0), **geometry))
    port, cal = sim.demo(cfg)
    a = Arm(Bus("SIM", cfg["baud"], port), cfg, cal, log=lambda *_: None)
    a.speed = 45
    return a, port.motors


# ---- kinematics ----

def dh_tip(servo):
    """Independent check: multiply the DH matrices exactly as the MATLAB file does."""
    rows = [(0, 0, G["d1"]), (90, G["a1"], 0), (0, G["a2"], 0), (90, G["a3"], 0)]
    t = [[float(i == j) for j in range(4)] for i in range(4)]

    def mul(m, n):
        return [[sum(m[i][k] * n[k][j] for k in range(4)) for j in range(4)] for i in range(4)]

    for (alpha, a, d), s, o in zip(rows, servo, kin.OFFSET):
        ca, sa = math.cos(math.radians(alpha)), math.sin(math.radians(alpha))
        ct, st = math.cos(math.radians(s + o)), math.sin(math.radians(s + o))
        t = mul(t, [[ct, -st, 0, a], [st * ca, ct * ca, -sa, -sa * d],
                    [st * sa, ct * sa, ca, ca * d], [0, 0, 0, 1]])
    return [t[i][0] * G["G"] + t[i][3] for i in range(3)]


def test_forward_matches_dh_matrices():
    for servo in itertools.product((-80, -25, 0, 40), repeat=4):
        assert kin.forward(servo, G)[2] == pytest.approx(dh_tip(servo), abs=1e-9)


def test_inverse_round_trip():
    for servo in itertools.product((-60, 10, 70), (-80, -30, 20), (-70, -20, 35), (-40, 0, 30)):
        p = kin.forward(servo, G)[2]
        found = kin.inverse(p, servo[3], G, servo, LIMITS)
        assert kin.forward(found, G)[2] == pytest.approx(p, abs=1e-6)
        assert found == pytest.approx(servo, abs=1e-5)


def test_inverse_rejects_far_point():
    with pytest.raises(kin.Unreachable):
        kin.inverse((900, 0, 100), 0, G, [0] * 4, LIMITS)


def test_positive_directions_match_calibration_prompts():
    def tip(*servo):
        return kin.forward(servo, G)[2]
    assert tip(0, 0, 0, 0) == pytest.approx((37.4, 0, 69.76 + 110 + 80 + 50))
    assert tip(20, -30, 0, 0)[1] > 0    # joint 1 +: counter-clockwise (toward +y)
    assert tip(0, 20, 0, 0)[0] < 37.4   # joint 2 +: backward
    assert tip(0, 0, 20, 0)[0] < 37.4   # joint 3 +: backward
    assert tip(0, 0, 0, 20)[1] < 0      # joint 4 +: right (-y)


# ---- switching on ----

def test_enable_does_not_move_the_arm():
    a, motors = make()
    for m, raw in zip(motors, (2100, 1900, 2200, 2048)):
        m.position = raw
    a.enable()
    assert a.read_raw() == [2100, 1900, 2200, 2048]
    assert all(m.get(MX.TORQUE) for m in motors[:4])
    assert all(0 < m.get(MX.PROFILE_VEL) < 100 for m in motors[:4])
    assert motors[0].get(MX.MIN_POS) > 0 and motors[0].get(MX.MAX_POS) < 4095


@pytest.mark.parametrize("spoil", [
    lambda m: m.put(MX.VOLT, 74),
    lambda m: m.put(MX.HW_ERROR, 0x20),
    lambda m: m.put(MX.HOMING, 100),
    lambda m: setattr(m, "position", 200.0),
    lambda m: setattr(m, "silent", True),
], ids=["voltage", "hardware-error", "homing", "outside-limits", "silent"])
def test_any_failed_check_leaves_every_motor_off(spoil):
    a, motors = make()
    spoil(motors[3])
    with pytest.raises(ArmError):
        a.enable()
    assert not any(m.get(MX.TORQUE) for m in motors[:4])
    with pytest.raises(ArmError):
        a._need_enabled()


def test_reconnecting_to_a_holding_arm_keeps_its_goal():
    a, _ = make()
    a.enable()
    a.execute(a.plan_joints(a.goal, [5, -5, 5, 0]))
    again = Arm(a.bus, a.cfg, a.cal)
    again.enable()
    assert again.goal == pytest.approx([5, -5, 5, 0], abs=0.1)


def test_recalibration_to_a_separate_range():
    a, motors = make()
    motors[0].put(MX.MIN_POS, 100)
    motors[0].put(MX.MAX_POS, 500)
    a.enable()
    assert motors[0].get(MX.MIN_POS) < 2048 < motors[0].get(MX.MAX_POS)


# ---- moving ----

def test_move_reaches_target_with_reversed_joint():
    a, motors = make()
    a.cal["joints"]["joint2"]["direction"] = -1
    a.enable()
    assert a.execute(a.plan_joints(a.goal, [10, -20, 15, 5]))
    assert a.read_deg() == pytest.approx([10, -20, 15, 5], abs=1)
    assert motors[1].position > 2048  # reversed: negative angle, higher count


def test_planned_speed_never_exceeds_the_setting():
    a, _ = make()
    a.enable()
    path = a.plan_joints(a.goal, [60, 0, 0, 0])
    dt = a.duration(path) / (len(path) - 1)
    assert max(abs(q[0] - p[0]) / dt for p, q in zip(path, path[1:])) <= a.speed * 1.001
    for bad in (0, 46, float("nan")):
        with pytest.raises(ArmError):
            a.set_speed(bad)


@pytest.mark.parametrize("target", [[100, 0, 0, 0], [float("nan"), 0, 0, 0],
                                    [float("inf"), 0, 0, 0]])
def test_bad_targets_are_refused(target):
    a, _ = make()
    a.enable()
    with pytest.raises(ArmError):
        a.plan_joints(a.goal, target)
    assert a.read_raw() == [2048] * 4


def test_path_into_the_table_is_refused():
    a, _ = make()
    a.enable()
    with pytest.raises(ArmError, match="table"):
        a.plan_joints(a.goal, [0, -85, -60, 0])


def test_xyz_needs_measured_geometry():
    a, _ = make()
    a.cfg["geometry_mm"]["a2"] = None
    a.enable()
    with pytest.raises(ArmError, match="a2"):
        a.plan_tip(a.goal, (200, 0, 80))
    a.plan_joints(a.goal, [5, 0, 0, 0])  # joint moves still work


def test_blocked_joint_stops_and_holds_with_torque_on():
    a, motors = make()
    a.enable()
    motors[1].stuck = True
    with pytest.raises(ArmError, match="joint2.*behind"):
        a.execute(a.plan_joints(a.goal, [0, -60, 0, 0]))
    assert motors[1].get(MX.GOAL) == 2048
    assert all(m.get(MX.TORQUE) for m in motors[:4])


def test_fault_during_move_stops_and_keeps_torque():
    a, motors = make()
    a.enable()
    threading.Timer(0.4, lambda: motors[2].put(MX.HW_ERROR, 0x20)).start()
    with pytest.raises(ArmError, match="joint3.*overload"):
        a.execute(a.plan_joints(a.goal, [60, 0, 0, 0]))
    assert a.goal[0] < 59
    assert all(m.get(MX.TORQUE) for m in motors[:4])


def test_lost_motor_is_reported():
    a, motors = make()
    a.enable()
    path = a.plan_joints(a.goal, [40, 0, 0, 0])
    threading.Timer(0.3, lambda: setattr(motors[3], "silent", True)).start()
    with pytest.raises(ArmError, match="could not be confirmed"):
        a.execute(path)


def test_usb_unplug_is_reported():
    a, _ = make()
    a.enable()
    path = a.plan_joints(a.goal, [40, 0, 0, 0])

    def broken(*_):
        raise OSError("device disconnected")
    threading.Timer(0.3, lambda: setattr(a.bus.port.ser, "write", broken)).start()
    with pytest.raises(ArmError, match="disconnected.*could not be confirmed"):
        a.execute(path)


def test_ctrl_c_stops_and_next_move_works():
    a, motors = make()
    a.enable()
    before = signal.getsignal(signal.SIGINT)
    threading.Timer(0.5, lambda: signal.raise_signal(signal.SIGINT)).start()
    assert a.execute(a.plan_joints(a.goal, [60, 0, 0, 0])) is False
    assert signal.getsignal(signal.SIGINT) is before
    assert 0 < a.goal[0] < 59
    assert all(m.get(MX.TORQUE) for m in motors[:4])
    a.bus.port.is_using = True  # what a Ctrl+C inside an SDK call leaves behind
    assert a.execute(a.plan_joints(a.goal, [0] * 4))


def test_stale_path_is_refused():
    a, _ = make()
    a.enable()
    path = a.plan_joints([30, 0, 0, 0], [0] * 4)
    with pytest.raises(ArmError, match="does not start"):
        a.execute(path)


def test_relax_tries_every_motor_even_if_one_is_lost():
    a, motors = make()
    a.enable()
    motors[0].silent = True
    motors[0].stuck = True
    with pytest.raises(ArmError, match="may still have torque"):
        a.relax()
    assert not any(m.get(m.model.TORQUE) for m in motors[1:])


# ---- pick and place, gripper ----

@pytest.mark.parametrize("a2,task", [
    (110.0, dict(pick=[160, -160, 10], place=[160, 160, 10])),
    (75.0, dict(pick=[100, -160, 10], place=[100, 160, 10]))])
def test_both_matlab_tasks_can_be_planned(a2, task):
    a, _ = make(a2=a2)
    a.cfg["task"].update(task)
    a.enable()
    steps = a.plan_pick_place()
    ends = [s[-1] for _, s in steps if not isinstance(s, str)]
    geometry = a.cfg["geometry_mm"]
    assert kin.forward(ends[1], geometry)[2] == pytest.approx(task["pick"], abs=1e-6)
    assert kin.forward(ends[4], geometry)[2] == pytest.approx(task["place"], abs=1e-6)
    assert ends[-1] == pytest.approx([0] * 4)


def test_shipped_config_is_75_mm_and_waits_for_gripper_length():
    cfg = load_config()
    assert cfg["geometry_mm"]["a2"] == 75.0 and cfg["geometry_mm"]["G"] is None
    a, _ = make()
    a.cfg["geometry_mm"]["G"] = None
    a.enable()
    with pytest.raises(ArmError, match="Missing: G"):
        a.plan_pick_place()


def test_longer_gripper_needs_positions_further_out():
    a, _ = make(G=57.77)
    a.enable()
    with pytest.raises(ArmError, match="out of reach"):
        a.plan_pick_place()
    a.cfg["task"].update(pick=[120, -160, 10], place=[120, 160, 10])
    a.plan_pick_place()


def test_pick_place_runs_end_to_end():
    a, motors = make()
    a.enable()
    a.enable_gripper()
    for _, step in a.plan_pick_place():
        assert a.grip(step) if isinstance(step, str) else a.execute(step)
    assert a.read_deg() == pytest.approx([0] * 4, abs=1)
    assert abs(motors[4].position - 400) <= 5


def test_gripper_limits_set_and_squeeze_is_reduced():
    a, motors = make()
    g = motors[4]
    a.enable_gripper()
    assert g.get(XL.SPEED) == 100 and g.get(XL.TORQUE_LIMIT) == int(1023 * 0.35)
    a.grip("open")
    g.stuck = True  # as if it closed on an object
    assert a.grip("close")
    assert 0 < g.get(XL.GOAL) - g.position <= 11


def test_gripper_on_12_volts_is_refused():
    a, motors = make()
    motors[4].put(XL.VOLT, 120)
    with pytest.raises(ArmError, match="12.0 V"):
        a.enable_gripper()
    assert not motors[4].get(XL.TORQUE)


# ---- setup and calibration ----

def bench(monkeypatch, *motors):
    monkeypatch.setattr(MX, "BAUDS", {57600: 1, 1000000: 3})
    cfg = load_config()
    return Bus("SIM", cfg["baud"], sim.SimPort(list(motors))), cfg


def test_setup_changes_id_and_baud(monkeypatch):
    m = sim.SimMotor(MX, 1, 57600)
    m.put(MX.HOMING, 50)
    bus, cfg = bench(monkeypatch, m)
    setup_motor(bus, cfg, "joint3", log=lambda *_: None)
    assert (m.get(MX.ID), m.baud, m.get(MX.HOMING)) == (3, 1000000, 0)
    assert bus.ping(3) == MX.MODEL


def test_setup_works_for_the_gripper(monkeypatch):
    m = sim.SimMotor(XL, 1, 1000000)
    bus, cfg = bench(monkeypatch, m)
    setup_motor(bus, cfg, "gripper", log=lambda *_: None)
    assert m.get(XL.ID) == 5


@pytest.mark.parametrize("specs", [
    [(MX, 1, 57600), (MX, 2, 57600)], [(MX, 1, 57600), (MX, 1, 57600)],
    [(XL, 1, 1000000)], []], ids=["two", "same-id", "wrong-model", "none"])
def test_setup_refuses_wrong_or_multiple_motors(monkeypatch, specs):
    motors = [sim.SimMotor(*s) for s in specs]
    before = [bytes(m.mem[:13]) for m in motors]
    bus, cfg = bench(monkeypatch, *motors)
    with pytest.raises(ArmError):
        setup_motor(bus, cfg, "joint2", log=lambda *_: None)
    assert [bytes(m.mem[:13]) for m in motors] == before


def test_joint_calibration():
    c = joint_calibration(2048, 1200, 2900)
    assert c["direction"] == 1 and c["min_deg"] == pytest.approx(-72.53, abs=0.01)
    c = joint_calibration(2048, 2900, 1200)
    assert c["direction"] == -1 and c["min_deg"] == pytest.approx(-72.88, abs=0.01)
    for bad in ((300, -200, 900), (2048, 2100, 2900), (2048, 2048, 2048)):
        with pytest.raises(ArmError):
            joint_calibration(*bad)


def test_calibrate_command_by_hand(monkeypatch, tmp_path):
    a, motors = make()
    a.cal = None
    target = tmp_path / "calibration.json"
    monkeypatch.setattr(cli, "CALIBRATION", str(target))
    poses = [None]
    for k in range(4):
        ends = (2800, 1300) if k == 1 else (1300, 2800)
        poses += [(k, ends[0]), (k, ends[1]), (k, 2048)]
    poses = iter(poses)

    def fake_input(prompt=""):
        if "done" in prompt:
            return "done"
        if "Type YES" in prompt:
            return "YES"
        move = next(poses)
        if move:
            motors[move[0]].position = float(move[1])
        return ""
    monkeypatch.setattr("builtins.input", fake_input)
    cli.calibrate(a, None)
    cal = json.loads(target.read_text())
    assert [cal["joints"][n]["direction"] for n in JOINTS] == [1, -1, 1, 1]
    assert not any(m.get(MX.TORQUE) for m in motors[:4])


def test_shell_handles_commands_and_typos():
    a, _ = make()
    a.enable()
    for bad in ("j 9 10", "j 1", "pose a b c d", "xyz 900 0 50", "xyz nan 0 50"):
        with pytest.raises(ArmError):
            cli.command(a, bad)
    assert cli.command(a, "") and cli.command(a, "nonsense") and cli.command(a, "j 1 5")
    assert cli.command(a, "xyz 220 0 100")
    assert cli.command(a, "line 220 0 60") and cli.command(a, "plan")
    assert cli.command(a, "quit") is False
