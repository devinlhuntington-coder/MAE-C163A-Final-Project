# Robot Arm Bring-Up Guide

**Leave the gripper motor (XL-320) unplugged until the last section.** It takes 8.4 V at most, and the arm runs on 12 V, which can destroy it.

The program passed its tests on simulated motors only. It has never run on the real arm, so do the steps in order and stop if something doesn't match.

## 1. Before you power anything

All four joint motors are MX-28AR, as confirmed by the team. The program only works with these two models:

| Motor | Where | Voltage | Connection | Motor plug |
| --- | --- | --- | --- | --- |
| [MX-28AR](https://emanual.robotis.com/docs/en/dxl/mx/mx-28-2/) | Joints 1–4 | 10–14.8 V (use 12 V) | RS-485, 4 pins | Molex |
| [XL-320](https://emanual.robotis.com/docs/en/dxl/x/xl320/) | Gripper | 6–8.4 V (use 7.4 V) | TTL, 3 pins | Small Molex |

**If a joint motor's label says anything else, stop and send a photo.** The label doesn't show the firmware version, so you'll check that with the scan in section 4.

You need:

- [ ] A 12 V DC supply. Four motors can draw 5.6 A if they all stall (1.4 A each), so use one rated for 6 A or more. Also check the hub's own current limit, which we couldn't find.
- [ ] A multimeter
- [ ] A cable from the U2D2 to the hub. [The U2D2 plug is JST](https://emanual.robotis.com/docs/en/parts/interface/u2d2/) and the MX-28AR plug is Molex, so this is usually a Molex-to-JST "convertible" 4-pin cable. Check that the hub's sockets fit. Never force a plug.
- [ ] Four 4-pin cables that fit the hub and the motors
- [ ] A second person to hold the arm
- [ ] The base clamped to the table, with clear space around the arm

Safety rules:

- **The arm falls when its power or torque is cut.** Someone must hold it first.
- Keep fingers out of the joints. Keep the supply's plug or switch within reach.
- Turn off the 12 V supply before you plug in or unplug any motor cable.
- In an emergency, keep clear and cut the power, even if the arm will fall.
- Don't use the Arduino Mega or the small RS-485 board (the one with the green terminal). A second controller on the same wires can corrupt commands.

## 2. Check the power, then wire

The U2D2 carries data only; [it doesn't power the motors](https://emanual.robotis.com/docs/en/parts/interface/u2d2/). The motors get their power from the hub.

![Arm wiring: computer to U2D2 by USB, U2D2 to the 4-pin hub, 12 V supply to the hub, hub to joints 1 to 4. The gripper is not connected.](wiring.png)

Both plug types use the same 4-pin order. Find pin 1 on each connector before you measure:

| Pin | Signal |
| --- | --- |
| 1 | GND |
| 2 | VDD (12 V) |
| 3 | DATA+ |
| 4 | DATA− |

1. With the power off, unplug everything from the hub, including the U2D2.
2. Connect the 12 V supply to **either** the round jack **or** the blue screw terminal, never both. Check the polarity marked on the hub and the supply.
3. Turn on the supply. Put the **black** probe on pin 1 and the **red** probe on pin 2 of an empty hub socket. Don't let the probes touch each other.
4. It must read about **+12 V**. If it's negative, or outside 11.5–12.6 V, turn off the power and stop.
5. Turn off the supply and wait until the meter reads close to 0 V.
6. With every plug disconnected, use continuity mode to check each 4-pin cable. Pin 1 must connect only to pin 1, pin 2 only to pin 2, and so on.
7. Connect the U2D2's **4-pin RS-485** port to any hub socket. The U2D2 also has a 4-pin **UART** port that looks similar, so check the label and don't use that one.
8. Connect the U2D2 to the computer by USB. **Don't connect the motors yet.**

## 3. Install the program

These commands are for Windows PowerShell.

1. Install Python 3 from [python.org](https://www.python.org/downloads/) and tick **Add python.exe to PATH**. We tested with Python 3.13.
2. Get the `motor_control` folder from your teammate. Open PowerShell in that folder.
3. Run these one at a time:

```powershell
python -m venv .venv
```

```powershell
.\.venv\Scripts\python -m pip install -r requirements.txt
```

4. Practise with the simulator. It doesn't use any hardware:

```powershell
.\.venv\Scripts\python arm.py --sim run
```

Type `ON`, then try `j 1 10`, `xyz 220 0 100`, `plan`, `home` and `quit`. During a longer move, press Ctrl+C to see how stopping works.

If the program can't find the U2D2, install the [FTDI driver](https://ftdichip.com/drivers/vcp-drivers/). If it lists several ports, find the U2D2 in Device Manager and set it in `config.json`, for example `"port": "COM5"`.

## 4. Give each motor its own ID

New motors all use ID 1, so **connect only one motor at a time**. If the arm is already assembled, hold it and unplug the other motors' cables. Unplug any cables that run from motor to motor too.

| Motor | ID | Command ending |
| --- | --- | --- |
| Base rotation | 1 | `setup joint1` |
| Shoulder | 2 | `setup joint2` |
| Elbow | 3 | `setup joint3` |
| Wrist | 4 | `setup joint4` |

Repeat these steps for each motor:

1. Turn off the 12 V supply and connect only that motor to the hub.
2. Turn on the 12 V supply. If you smell, see or hear anything unusual, cut the power.
3. Scan. This only reads from the motor:

```powershell
.\.venv\Scripts\python arm.py scan
```

4. It must find exactly one motor: **protocol 2, model 30**. If it finds anything else, see section 8.
5. Run setup with the ending from the table, for example:

```powershell
.\.venv\Scripts\python arm.py setup joint1
```

6. Type `ONE`. When it says the motor is ready, write the ID on the motor.
7. Turn off the 12 V supply before you change motors.

When all four are done, keep the power off and connect all four to the hub. Hold the arm, turn on the supply and run:

```powershell
.\.venv\Scripts\python arm.py status
```

All four joints must show about 12 V, torque **off** and error **none**.

## 5. Calibrate by hand

Calibration tells the program where straight up is, which way each joint turns and how far it can go. Torque stays off, so **one person must hold the arm the whole time** while the other types.

```powershell
.\.venv\Scripts\python arm.py calibrate
```

1. Point every link straight up, with joint 1 facing forward. **Forward** is the side of the base axis where the shoulder axis sits (the 37.4 mm offset).
2. For each joint, move it to its negative end, then its positive end, then back to straight up. Stop before anything touches or a cable pulls tight.
3. At the end, move each joint by hand and check its angle and sign. Type `done`, then `YES` only if they're all right.

| Joint | Positive direction |
| --- | --- |
| 1 | Counter-clockwise, seen from above |
| 2 | Upper arm tips backward |
| 3 | Forearm tips backward |
| 4 | Gripper tips to the arm's right (stand behind the arm, facing forward) |

**Reaching forward uses negative angles on joints 2 and 3.** The program keeps 2° clear of each end you set and never goes past ±90°. Calibrate again if you remove a horn, swap a motor or rebuild the arm.

## 6. First movement

Keep the gripper empty and one person ready to support the arm.

1. Hold the arm near straight up, then run:

```powershell
.\.venv\Scripts\python arm.py run
```

2. Check the status table, then type `ON`. The arm should hold without jumping. Let go slowly. If it jumps, shakes or sags, support it and stop.
3. Type these one at a time. Check that each joint moves the right way before you go on:

```text
speed 5
j 1 5
j 1 0
j 2 -5
j 2 0
j 3 -5
j 3 0
j 4 5
j 4 0
status
```

4. If a joint goes the wrong way, press Ctrl+C. Support the arm, type `relax`, then `HOLDING`, and calibrate again.
5. If everything worked, try 10° moves, then raise the speed a little at a time.

**To stop a move, press Ctrl+C.** The arm stops and holds, and torque stays on.

**To finish:** type `home`, have someone hold the arm, type `relax`, then `HOLDING`, and then turn off the 12 V supply. `quit` leaves torque on, so the motors can get hot. Don't leave the arm alone like that.

The program doesn't know about cables, the base, nearby objects or the arm hitting itself. Its table check only works after the lengths below are filled in, and it only checks the centers of joints 3 and 4 and the gripper tip.

## 7. XYZ moves and pick-and-place

Link 2 is **75 mm** (joint 2 axis to joint 3 axis), and `config.json` is already set to that. **Don't run XYZ moves or pick-and-place until you've measured `G` and the team has approved the torque and positions.** With the masses corrected, and `G` = 50 mm, the analysis gives 0.375 N·m at joint 2 with no payload. Against our 0.5 N·m limit, that's a safety factor of 1.33, or 1.26 with a 14 g payload. This only covers holding the arm still, not moving it. The team still needs to confirm the link masses and centers of mass. The program doesn't check torque.

1. Measure the assembled arm from the joint 2 axis to the joint 3 axis. If it isn't 75 mm, stop and tell the team. An older CAD version used 110 mm.
2. Measure `G` in mm, from the joint 4 axis to the gripper tip. In `config.json`, replace the `null` after `G` with that number.
3. Check `d1`, `a1` and `a3` in `config.json` too. `d1` is the height of the joint 2 axis above the table, so include anything under the base.
4. Check the `task` positions against your `G`. They're currently pick `[100, -160, 10]` and place `[100, 160, 10]`:
   - **`G` = 50 mm:** these work, but the elbow bends to 88.9°. It must be able to move to at least 91° by hand during calibration, because the program keeps 2° clear.
   - **`G` = 57.77 mm (the length in our calculation document):** the point above pick is too close to reach. Pick `[120, -160, 10]` and place `[120, 160, 10]` can be reached, with the elbow at up to 84.9°. They put slightly more load on joint 2, so ask the team before you use them.
   - **Any other length:** send it to the team and wait for new positions.
5. Start `run` again and type `plan`. It checks the whole path without moving the arm.
6. Once the team has approved the torque and positions, remove the object and set `speed 5`. Then type `pickplace` and `GO`, with someone ready at the power. With no gripper connected, it skips the gripper steps.

## 8. If something goes wrong

| What you see | What to do |
| --- | --- |
| No motors found | Check the 12 V supply, the RS-485 port, the cable and its pin order. Close DYNAMIXEL Wizard. |
| Cannot open the port | Close any other program using the U2D2, then replug its USB cable. |
| Garbled reply, or more than one motor | Turn off the power and connect only one motor. If it's still garbled, check DATA+ and DATA−. |
| Protocol 1, model 29 | The firmware is old. Connect only that motor. In [DYNAMIXEL Wizard 2](https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_wizard2/), use Firmware Recovery and choose **MX-28(2.0)**. Choosing the wrong model can damage the motor, so ask first if you're unsure. Keep the power on until it finishes, then scan again. |
| Any other model number | Stop and send a photo of the motor label. |
| Movement crosses the 0/4095 point | Support the arm, power-cycle the motors and calibrate again. If it comes back, turn off the power and remount the horn so that straight up reads near 2048. |
| Outside its limits | Support the arm and move the joint back by hand with torque off. If the angle looks wrong, power-cycle the motors. |
| Behind its goal | Keep clear and look for something blocking the arm, a loose cable or too much load. Support the arm before you type `relax`. |
| Hardware error, or the motor LED is flashing | Support the arm and cut the power. Find the cause before you try again. |
| The program closed or the USB came unplugged | Motors that still have power and torque may still be holding, so support the arm. Reconnect and run `arm.py relax`, or cut the power. |

## 9. What to send back

- [ ] A photo of the U2D2's port labels
- [ ] Photos of both sides of the hub, plus the supply's voltage and current ratings
- [ ] The voltage you measured at the hub
- [ ] The `scan` and `status` results with all four motors connected
- [ ] The `calibration.json` file
- [ ] The measured `G`, and the measured link 2 length (should be 75 mm)
- [ ] A video of the 5° tests, and the full text of any error

## 10. Gripper: only after the arm works

**Don't connect the gripper until the team has checked a wiring drawing.** It needs three things that aren't in the parts photo:

- **Its own 7.4 V supply.** It must never go above 8.4 V, and a fully charged 2-cell LiPo is already at that limit.
- **An adapter cable.** The U2D2's 3-pin TTL port is JST, and the XL-320 uses a small Molex 51065-0300 plug.
- **The right wiring**, as shown here:

| XL-320 pin | Connect to |
| --- | --- |
| 1 GND | The 7.4 V supply's negative **and** U2D2 TTL pin 1 (GND) |
| 2 VDD | The 7.4 V supply's positive **only** |
| 3 DATA | U2D2 TTL pin 3 (DATA) |

**Leave U2D2 TTL pin 2 disconnected.** We haven't confirmed whether it's connected inside the U2D2 to the 12 V pin on the RS-485 port.

Once the drawing is approved:

1. Keep the XL-320 unplugged, and hold the arm. Turn on both supplies and measure pins 1 and 2 of the gripper plug. They must read **+6 to +8.4 V**. Turn off both supplies.
2. For setup only, unplug the U2D2's 4-pin cable. Connect the XL-320, turn on only the 7.4 V supply, then run `arm.py setup gripper`.
3. Turn off the 7.4 V supply and reconnect the 4-pin cable. Hold the arm and turn on both supplies.
4. Run `arm.py calibrate-gripper`. Then change the gripper's `"enabled"` setting to `true` in `config.json`.
5. Use `run` to test `open` and `close` with nothing in the gripper.
