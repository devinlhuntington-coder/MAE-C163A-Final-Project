"""Command-line control for the robot arm.

  python arm.py --sim run            practise with simulated motors (no hardware)
  python arm.py scan                 find connected motors (read-only)
  python arm.py setup joint1         set ID and baud rate; connect ONE motor only
  python arm.py calibrate            teach the straight-up pose and limits by hand
  python arm.py calibrate-gripper    teach gripper open and closed by hand
  python arm.py status               show the state of every joint (read-only)
  python arm.py run                  switch torque on and control the arm
  python arm.py relax                switch torque off (THE ARM FALLS: hold it)
"""
import argparse
import json
import os
import sys

from driver import (JOINTS, MX, XL, Arm, ArmError, Bus, check_volts, describe, find_port,
                    joint_calibration, setup_motor, signed)

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "config.json")
CALIBRATION = os.path.join(HERE, "calibration.json")

# What "positive" means, matching the DH table. Forward (+x) is the side of the
# base axis on which the joint 2 axis sits (the 37.4 mm offset).
POSITIVE = {
    "joint1": "the arm turns COUNTER-CLOCKWISE, seen from above",
    "joint2": "the upper arm tips BACKWARD, away from the reaching side",
    "joint3": "the forearm tips BACKWARD, away from the reaching side",
    "joint4": "the gripper tips to the arm's RIGHT, when you stand behind it facing forward",
}

HELP = """Commands (angles in degrees, 0 = straight up; positions in mm):
  j 1 10             move joint 1 to 10 deg
  pose 0 -20 -30 0   move all four joints
  home               move to straight up
  xyz 220 0 100 [w]  move the tip to x y z, with wrist angle w (needs geometry_mm)
  line 220 0 60 [w]  the same, in a straight line
  open / close       gripper
  plan               check the pick-and-place without moving
  pickplace          run the pick-and-place
  speed 10           set the speed in deg/s
  status / relax / help / quit
Ctrl+C during a move stops the arm and holds it there. It does NOT cut torque."""


def load_json(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def save_calibration(cal):
    temp = CALIBRATION + ".tmp"
    with open(temp, "w", encoding="utf-8") as f:
        json.dump(cal, f, indent=2)
    os.replace(temp, CALIBRATION)
    print("Saved " + CALIBRATION)


def confirm(message, word):
    return input("%s\nType %s to continue: " % (message, word)).strip() == word


def print_status(arm):
    print("joint    ID  torque   angle    raw   volts  temp   load   error")
    for r in arm.status():
        angle = "%6.1f" % r["deg"] if "deg" in r else "     -"
        print("%-7s %3d  %-6s  %s  %5d  %5.1f  %3dC  %5.1f%%  %s" % (
            r["name"], r["id"], "ON" if r["torque"] else "off", angle, r["raw"],
            r["volts"], r["temp"], r["load"], hex(r["error"]) if r["error"] else "none"))


def calibrate(arm, old):
    arm.check_motors()
    if any(arm.bus.read(i, MX.TORQUE) for i in arm.ids):
        raise ArmError("Torque is on. Support the arm and run 'python arm.py relax' first.")
    for name, i in zip(JOINTS, arm.ids):
        if arm.bus.read(i, MX.HOMING) or arm.bus.read(i, MX.DRIVE_MODE):
            raise ArmError("Run 'python arm.py setup %s' with only that motor connected, "
                           "then calibrate." % name)
    print("Torque is off and stays off. One person holds the arm the whole time.\n"
          "Forward is the side of the base axis where the joint 2 axis sits.")
    input("Hold ALL links straight up, with joint 1 facing forward. Press Enter: ")
    zeros = arm.read_raw()
    print("Straight-up readings: %s" % zeros)
    joints = {}
    for k, name in enumerate(JOINTS):
        print("\n%s. POSITIVE means %s." % (name, POSITIVE[name]))
        print("Stop before anything touches or a cable pulls tight.")
        while True:
            input("  Move it to its safe NEGATIVE end (the other way). Press Enter: ")
            negative = signed(arm.bus.read(arm.ids[k], MX.POS), 4)
            input("  Move it to its safe POSITIVE end. Press Enter: ")
            positive = signed(arm.bus.read(arm.ids[k], MX.POS), 4)
            try:
                joints[name] = joint_calibration(zeros[k], negative, positive)
                break
            except ArmError as exc:
                print("  " + str(exc))
                if input("  Try this joint again? (y/n): ").strip().lower() != "y":
                    raise ArmError("Calibration cancelled. Nothing was saved.")
        c = joints[name]
        print("  OK: %.1f to %.1f deg, direction %+d" % (c["min_deg"], c["max_deg"],
                                                        c["direction"]))
        input("  Return it to straight up. Press Enter: ")
    cal = dict(old or {}, joints=joints)
    print("\nMove the joints by hand to check that these angles look right:")
    arm.cal = cal
    while input("Press Enter to read the angles, or type done: ").strip().lower() != "done":
        print("  " + "  ".join("%s %.1f" % (n, a) for n, a in zip(JOINTS, arm.read_deg())))
    if not confirm("Were all the angles and their signs right?", "YES"):
        raise ArmError("Nothing was saved. Run calibrate again.")
    save_calibration(cal)


def calibrate_gripper(bus, cfg, old):
    if not old:
        raise ArmError("Calibrate the arm first.")
    dxl_id = cfg["gripper"]["id"]
    if bus.ping(dxl_id) != XL.MODEL:
        raise ArmError("The XL-320 (ID %d) did not answer." % dxl_id)
    check_volts(bus, dxl_id, XL, "gripper")
    if not confirm("The gripper will go limp and drop anything it holds.", "LIMP"):
        return
    bus.write_checked(dxl_id, XL.TORQUE, 0)
    print("Move it gently. If it does not turn easily, stop: do not force the gears.")
    input("Move the gripper to OPEN. Press Enter: ")
    opened = bus.read(dxl_id, XL.POS)
    input("Move the gripper to CLOSED, just touching. Press Enter: ")
    closed = bus.read(dxl_id, XL.POS)
    if abs(opened - closed) < 20 or not all(5 <= v <= 1018 for v in (opened, closed)):
        raise ArmError("These readings are not usable (open %d, closed %d). Remount the "
                       "gear so that the travel sits near 512." % (opened, closed))
    save_calibration(dict(old, gripper=dict(open=opened, closed=closed)))
    print("Now set \"enabled\": true for the gripper in config.json.")


def numbers(words, low, high):
    if not low <= len(words) <= high:
        raise ArmError("Wrong number of values. Type help.")
    try:
        return [float(w) for w in words]
    except ValueError:
        raise ArmError("Those are not numbers. Type help.")


def command(arm, line):
    """Run one typed command. Returns False when it is time to quit."""
    words = line.split()
    if not words:
        return True
    name, args = words[0].lower(), words[1:]
    if name in ("quit", "exit"):
        return False
    if name == "help":
        print(HELP)
    elif name == "status":
        print_status(arm)
    elif name == "speed":
        arm.set_speed(numbers(args, 1, 1)[0])
        print("Speed: %.1f deg/s" % arm.speed)
    elif name == "relax":
        if confirm("THE ARM WILL FALL. Someone must be holding it.", "HOLDING"):
            arm.relax()
            print("Torque is off.")
            return False
    elif name in ("open", "close"):
        print("Done." if arm.grip(name) else "The gripper is not in use.")
    elif name in ("plan", "pickplace"):
        steps = arm.plan_pick_place()
        for label, step in steps:
            if not isinstance(step, str):
                print("  %-14s %s  (%.1f s)" % (label, " ".join("%7.1f" % a for a in step[-1]),
                                                arm.duration(step)))
        if name == "plan":
            print("The plan is valid. Nothing moved.")
        elif confirm("Keep hands clear. The arm will run all of these steps.", "GO"):
            for label, step in steps:
                print("  " + label)
                if isinstance(step, str):
                    if not arm.grip(step):
                        print("  (skipped: the gripper is not in use)")
                elif not arm.execute(step):
                    print("Stopped. The arm is holding.")
                    break
    elif name in ("j", "pose", "home", "xyz", "line"):
        start = arm._need_enabled()
        if name == "j":
            joint, angle = numbers(args, 2, 2)
            if joint not in (1, 2, 3, 4):
                raise ArmError("The joint must be 1, 2, 3 or 4.")
            target = list(start)
            target[int(joint) - 1] = angle
            path = arm.plan_joints(start, target)
        elif name == "pose":
            path = arm.plan_joints(start, numbers(args, 4, 4))
        elif name == "home":
            path = arm.plan_joints(start, [0.0] * 4)
        else:
            values = numbers(args, 3, 4)
            wrist = values[3] if len(values) == 4 else 0.0
            plan = arm.plan_tip if name == "xyz" else arm.plan_line
            path = plan(start, values[:3], wrist)
        print("Moving for %.1f s. Ctrl+C stops and holds." % arm.duration(path))
        finished = arm.execute(path)
        print("%s Angles: %s" % ("Done." if finished else "Stopped and holding.",
                                 " ".join("%.1f" % a for a in arm.read_deg())))
    else:
        print("Unknown command. Type help.")
    return True


def run(arm):
    arm.check_motors()
    print_status(arm)
    if not confirm("Hold the arm near straight up and keep fingers out of the joints.\n"
                   "Torque will switch on at the present position.", "ON"):
        return
    arm.enable()
    print("Torque is on. You can let go slowly once the arm is holding.")
    try:
        arm.enable_gripper()
    except (ArmError, OSError) as exc:
        print("GRIPPER NOT IN USE: %s" % exc)
    print(HELP)
    while True:
        try:
            if not command(arm, input("arm> ")):
                break
        except (ArmError, OSError) as exc:
            print("ERROR: %s" % exc)
        except KeyboardInterrupt:
            print("\nThe arm is still holding. Type relax or quit.")
        except EOFError:
            break
    if arm.goal is not None:
        print("Closed with torque still ON, so the arm does not fall. The motors stay "
              "powered and can get hot.\nWhen someone is holding the arm, run: "
              "python arm.py relax")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sim", action="store_true", help="use simulated motors")
    sub = parser.add_subparsers(dest="action", required=True)
    for action in ("scan", "calibrate", "calibrate-gripper", "status", "run", "relax"):
        sub.add_parser(action)
    sub.add_parser("setup").add_argument("motor", choices=JOINTS + ("gripper",))
    args = parser.parse_args(argv)
    if args.sim and args.action not in ("scan", "status", "run"):
        parser.error("--sim works with scan, status and run")

    bus = None
    try:
        cfg = load_json(CONFIG)
        if args.sim:
            import sim
            port, cal = sim.demo(cfg)
            print("*** SIMULATION: no real motors are used ***")
            bus = Bus("SIMULATED", cfg["baud"], port)
        else:
            cal = load_json(CALIBRATION) if os.path.exists(CALIBRATION) else None
            bus = Bus(find_port(cfg["port"]), cfg["baud"])
        arm = Arm(bus, cfg, cal)
        if args.action == "scan":
            found = bus.scan()
            print("\n".join("  found: " + describe(f) for f in found) or "No motors found.")
        elif args.action == "setup":
            if confirm("Connect ONLY the %s motor. It will go limp." % args.motor, "ONE"):
                setup_motor(bus, cfg, args.motor)
        elif args.action == "calibrate":
            calibrate(arm, cal)
        elif args.action == "calibrate-gripper":
            calibrate_gripper(bus, cfg, cal)
        elif args.action == "status":
            print_status(arm)
        elif args.action == "run":
            run(arm)
        elif args.action == "relax":
            if confirm("THE ARM WILL FALL. Someone must be holding it.", "HOLDING"):
                arm.relax()
                print("Torque is off.")
    except (ArmError, OSError, ValueError) as exc:  # serial errors are OSErrors
        print("ERROR: %s" % exc)
        return 1
    except KeyboardInterrupt:
        print("\nCancelled. Any motor that had torque is still holding.")
        return 1
    finally:
        if bus:
            bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
