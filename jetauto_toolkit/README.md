# JetAuto Robot: Simple Guide

This guide explains how to drive the robot, make a map of a room, and then have
the robot find its way around that map. No robotics knowledge needed.

The more technical version (topic names, rates, etc.) is in `README_technical.md`.

---

## The big picture

There are three things you will do, always in this order:

1. **Drive** the robot by hand (Xbox controller or keyboard).
2. **Make a map**: drive the robot around a room while its laser scanner
   (the spinning "lidar" on top) draws a floor plan. Then save that map.
3. **Navigate**: load the saved map, tell the robot where it is, then click
   anywhere on the map and the robot drives there by itself.

---

## Before you start (every time)

1. **Turn the robot on** with its power switch, and make sure the battery is charged.
2. **Turn on the Xbox controller** (press the Xbox button; its light should stay on).
3. **Open a terminal** on the robot (in VS Code press **Ctrl + `**), then type:

   ```bash
   cd ~/jetauto_toolkit/scripts
   source env.sh
   ```

   `source env.sh` loads the robot software into that terminal. Do it once per
   new terminal. If you ever see `No module named ...` or `ros2: command not found`,
   you forgot this step.

### The golden rule

**Only start one thing at a time, and run `./stop_all.sh` before switching tasks.**
If two programs try to control the motors at once, the robot stops responding.
`./stop_all.sh` stops the robot and shuts everything down cleanly. It is also the
emergency stop.

---

## 1. Driving the robot

```bash
./drive_pygame.sh
```

A small window opens.

**With the Xbox controller:**

| Do this | Robot does this |
|---|---|
| **Hold LB** (the left bumper, top-left) | Nothing yet. This is the "safety" button: the robot only moves while you hold it. |
| Hold LB + **left stick** | Drives forward/backward, and slides sideways |
| Hold LB + **right stick** | Turns on the spot |
| Also hold **RB** (right bumper) | Double speed |
| Let go of LB | Robot stops |

**With the keyboard** (click on the window first):

| Key | Robot does this |
|---|---|
| **W / S** | Forward / backward |
| **A / D** | Slide left / right |
| **Q / E** | Turn left / right |
| **Shift** | Double speed |
| **Space** | Stop |
| **Esc** | Close the app (robot stops) |

The window also shows the **battery** voltage. Around 11 to 12.6 V is good;
**charge it when it drops below about 10.5 V.**

---

## 2. Making a map (SLAM)

"SLAM" just means the robot builds a map while figuring out where it is on it.

**Step 1: Stop anything that is running.**

```bash
./stop_all.sh
```

**Step 2: Start mapping.** Place the robot somewhere in the room, then:

```bash
./slam_start.sh
```

Wait about 15 seconds. A window called **RViz** opens on the robot's screen. You
will see red/colored dots (what the laser sees) and a grey-and-black map slowly
appearing. Leave this terminal running.

**Step 3: Drive around the room.** Open a **second terminal**, then:

```bash
cd ~/jetauto_toolkit/scripts
source env.sh
./drive_pygame.sh
```

Drive **slowly** around the whole room. Tips for a good map:

- Go slowly, and turn slowly. Fast turns smear the map.
- Visit every corner and doorway you want on the map.
- Finish by driving back to where you started. This lets the robot "close the
  loop" and straighten out the map.
- Watch RViz: white = open floor, black = walls, grey = not seen yet.

**Step 4: Save the map.** While mapping is still running, open a **third
terminal** (or close the drive window first), then:

```bash
cd ~/jetauto_toolkit/scripts
source env.sh
./save_map.sh my_room
```

Replace `my_room` with any name you like (no spaces). The map is saved and also
copied into the `maps/` folder.

**Step 5: Stop everything.**

```bash
./stop_all.sh
```

---

## 3. Navigating on a saved map (localization + navigation)

"Localization" means the robot works out where it is on a map you already made.
Then it can drive itself to any point you click.

**Step 1: Stop anything that is running.**

```bash
./stop_all.sh
```

**Step 2: Start navigation with your map's name.**

```bash
./nav_start.sh my_room
```

Not sure of the name? Run `./nav_start.sh nothing` and it will list the saved maps.
Wait about 20 seconds for RViz to open with your map.

**Step 3: Tell the robot where it is.** It does not know yet.

1. In RViz, click the **2D Pose Estimate** button at the top.
2. On the map, **click on the spot where the robot really is**, and while holding
   the mouse button, **drag in the direction the robot is facing**. Let go.
3. A cloud of small green arrows appears around the robot. That is the robot's
   "guess" of where it is.
4. Drive it a little (open a second terminal and run `./drive_pygame.sh`, as in
   Step 3 of mapping). The green cloud should **shrink and sit on the robot**,
   and the laser dots should line up with the walls on the map. That means it
   knows where it is. Close the drive window before the next step.

If the laser dots do not match the walls, repeat 2D Pose Estimate more carefully.

**Step 4: Send the robot somewhere.**

1. Click the **Nav2 Goal** button at the top of RViz.
2. Click where you want the robot to go, drag to choose which way it should face
   when it arrives, and let go.
3. The robot plans a path (a line appears) and drives there on its own, avoiding
   obstacles.

**To stop it at any time:** run `./stop_all.sh`.

**Step 5: When finished,** run `./stop_all.sh`.

---

## Quick cheat sheet

| I want to... | Run this |
|---|---|
| Drive the robot | `./drive_pygame.sh` |
| Start making a map | `./stop_all.sh` then `./slam_start.sh` |
| Save the map | `./save_map.sh my_room` |
| Navigate on a map | `./stop_all.sh` then `./nav_start.sh my_room` |
| Check the battery and sensors | `./topics.sh` |
| Check the laser scanner | `./check_lidar.sh` |
| **Stop everything (emergency)** | `./stop_all.sh` |

In VS Code you can also press **Ctrl + Shift + B** and pick the same tasks from a menu.

---

## When something goes wrong

| Problem | What to do |
|---|---|
| Robot will not move at all | Run `./stop_all.sh`, then start again. Check the power switch is on and the battery is above 10.5 V. |
| Keyboard works but the Xbox controller does not | Make sure you are **holding LB**. Check that the window's "controller" line shows the Xbox pad, not "none". If the controller's light is off, press the Xbox button. |
| Window says "robot base not running?" | The motor software did not start. Run `./stop_all.sh` and try again. |
| `No module named ...` or `ros2: command not found` | Run `source env.sh` in that terminal first. |
| RViz does not open | You may be connected remotely. RViz opens on the robot's own screen. |
| Map looks smeared or doubled | You drove or turned too fast. Stop, start mapping again, and go slower. |
| Robot is "lost" during navigation (laser dots do not match walls) | Do **2D Pose Estimate** again, then drive it a little. |
| Lidar error `80008004` | Run `./check_lidar.sh`. If it still fails, unplug and replug the lidar's USB cable, then try again. |
| Anything weird | `./stop_all.sh`, wait 5 seconds, start again. This fixes most problems. |
