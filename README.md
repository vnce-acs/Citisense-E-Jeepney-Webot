# E-Biyahe Line-Following Jeepney — Webots Simulation

A Webots simulation of the **E-Biyahe** jeepney prototype: a differential-drive
robot that follows a black line around a rounded-square loop, reads virtual
RFID/NFC tags to identify stations, stops and dwells at each one, avoids
obstacles, and reports its status on a simulated OLED and LEDs.

The route matches the Tkinter tracker app:

```
PARKSILICA  →  LILIM  →  THIRSTOP  →  E.S.P. CORP.  →  (back to PARKSILICA)
```

> **Tested against:** Webots R2023b API; console output from a Windows install
> of Webots R2025a also confirmed working (see [Webots warnings you can
> ignore](#9-troubleshooting)). Python controllers only use Webots' built-in
> `controller` module — no extra packages needed.

---

## Table of contents

1. [Quick start](#1-quick-start)
2. [Project layout](#2-project-layout)
3. [The world](#3-the-world)
4. [The robot](#4-the-robot)
5. [Controllers explained](#5-controllers-explained)
6. [Configuration reference](#6-configuration-reference)
7. [Calibration](#7-calibration)
8. [Testing checklist](#8-testing-checklist)
9. [Troubleshooting](#9-troubleshooting)
10. [Working with stations (moving, adding, ordering)](#10-working-with-stations)
11. [Known limitations](#11-known-limitations)
12. [Extending the project](#12-extending-the-project)
13. [Design history (what was fixed and why)](#13-design-history)
14. [Glossary](#14-glossary)

---

## 1. Quick start

1. Install Webots from the official Cyberbotics site (Help → About Webots shows
   your version).
2. Keep the folder structure from [Section 2](#2-project-layout) exactly as is.
3. **File → Open World…** → `worlds/e_biyahe_world.wbt`.
4. Press **Run** (▶). Within a second the Console should show:

   ```
   [track_builder] Track geometry inserted.
   [INIT] All devices initialized.
   ```
5. The jeepney starts on the left side of the loop heading down toward LILIM.
   Expect, roughly in order, per lap:

   ```
   [RFID] Station detected: LILIM
   [RESUME] LILIM: dwell done, line_seen=True
   [RFID] Station detected: THIRSTOP
   [RESUME] THIRSTOP: dwell done, line_seen=True
   [RFID] Station detected: ESP_CORP
   [RESUME] ESP_CORP: dwell done, line_seen=True
   [RFID] Station detected: PARKSILICA
   [RESUME] PARKSILICA: dwell done, line_seen=True
   ```

A lap is about 7.7 m of track at roughly 0.13 m/s, so about one minute plus
~1 s dwell at each station.

**What you should see in the 3D view (Checkpoint 1):** a light-gray floor, a
black rounded-square track, a small disconnected black "+" in the middle, four
small yellow marker pads *beside* the line (inside the loop), a small red
obstacle cube inside the loop, and the white/red/turquoise jeepney on the left
straight.

---

## 2. Project layout

```
e_biyahe_webots/
├── worlds/
│   └── e_biyahe_world.wbt            # floor, 4 station tags, jeepney robot, obstacle
├── controllers/
│   ├── jeepney_controller/
│   │   └── jeepney_controller.py     # robot brain: line-follow + RFID + state machine
│   ├── track_builder/
│   │   └── track_builder.py          # Supervisor: draws the black track at startup
│   └── station_tag/
│       └── station_tag.py            # one shared controller for all 4 tags
├── reference/
│   └── nfc_config.h                  # real-hardware NFC UID table (reference only)
└── README.md                         # this file
```

**Hard Webots rule:** a controller's *folder name*, its *`.py` file name* and
the Robot node's `controller "..."` field must all match. Rename one and
Webots silently finds no controller.

| Robot node (in `.wbt`) | `controller` field | Role |
|---|---|---|
| `track_builder` | `track_builder` | Supervisor, builds the track once |
| `tag_PARKSILICA`, `tag_ESP_CORP`, `tag_LILIM`, `tag_THIRSTOP` | `station_tag` | Broadcast their own station ID |
| `e_biyahe_jeepney` | `jeepney_controller` | The jeepney |

---

## 3. The world

### 3.1 Coordinate system

Webots ENU: **X** = east/right, **Y** = north/up on the top view, **Z** = up.
Units are metres, angles are radians. The floor is a 3 × 3 m plane, mid-gray
(`baseColor 0.85`), friction material `"floor"`.

### 3.2 Track geometry

Built at startup by `track_builder.py` from thin black boxes (line width
0.03 m, thickness 0.002 m).

```
                 top straight  (y = +1.0, x from -0.8 to +0.8)
        ╭──────────────────────────────────────╮
        │   corner TL                corner TR │   corner radius 0.2 m
        │                                      │   (8 chord segments each)
 left   │              ──────+──────           │   right
 (x=-1) │                    │   (decorative,  │   (x=+1)
        │                    │    not joined)  │
        │   corner BL                corner BR │
        ╰──────────────────────────────────────╯
                 bottom straight (y = -1.0)
```

| Parameter | Value | Where to change |
|---|---|---|
| Loop half-span `OUTER` | 1.0 m (corners at ±1, ±1) | `track_builder.py` |
| Corner radius `CORNER_R` | 0.2 m (straights end at ±0.8) | `track_builder.py` |
| Arc smoothness `ARC_SEGMENTS` | 8 chords per 90° | `track_builder.py` |
| Line width / thickness | 0.03 m / 0.002 m | `track_builder.py` |
| Decorative cross half-length | 0.55 m (does **not** reach the loop) | `track_builder.py` |

Loop length ≈ 4 × 1.6 m (straights) + 4 × 0.314 m (arcs) ≈ **7.66 m**.

**Direction of travel is counter-clockwise** when viewed from above: down the
left side, right along the bottom, up the right side, left along the top.

### 3.3 Station tags

Each tag is a tiny `Robot` carrying an `Emitter` (channel 1, range 0.09 m)
that continuously broadcasts its own name. The tag's `translation` is the
emitter position and sits **on the black line**. A yellow marker pad sits
**beside** the line (inside the loop) so it can never cover the line.

| Map marker | Station ID (sim) | Real name (`nfc_config.h`) | Position (x, y) | Straight | Distance to next corner |
|:-:|---|---|---|---|---|
| 1 | `THIRSTOP` | Thirstop | (0.47, −1.00) | bottom, heading +X | ≈ 0.33 m |
| 2 | `ESP_CORP` | E.S.P Corp | (1.00, 0.44) | right, heading +Y | ≈ 0.36 m |
| 3 | `PARKSILICA` | Parksilica | (−0.40, 1.00) | top, heading −X | ≈ 0.40 m |
| 4 | `LILIM` | Lilim | (−1.00, −0.38) | left, heading −Y | ≈ 0.42 m |

The marker numbers are the numbered circles on the Tkinter map, and the 1→4
order is the real hardware's station order in `nfc_config.h`. The simulated
route starts at PARKSILICA, so it visits the same cycle rotated:
PARKSILICA → LILIM → THIRSTOP → ESP_CORP.

Coordinates were scaled from the marker positions on the Tkinter map screenshot
onto the 2 × 2 m square, so they are approximate (about ±0.05 m).

**Why tags must be on straights, never in corners:** the robot stops about
0.09 m *before* a tag. If that point is mid-arc, it halts with a diagonal
heading, and when it resumes the line is no longer under its sensors. On a
straight it stops aligned with the line and resumes into the corner normally.
See [Section 10](#10-working-with-stations).

### 3.4 Starting pose and obstacle

| Object | Position | Notes |
|---|---|---|
| Jeepney | (−1.0, 0.5, 0.0475), yaw −π/2 | On the left straight, facing −Y (toward LILIM). The controller treats PARKSILICA as the current station and LILIM as next. |
| `test_obstacle` | (0.4, 0.5, 0.05) | 8 × 8 × 10 cm red cube **inside the loop, off the line**. Drag it onto the line to test obstacle stopping. |

If you move the start pose, make sure the robot's wheels sit on a segment
`track_builder.py` actually draws, with the heading along that segment.

### 3.5 Physics settings

`WorldInfo.basicTimeStep` is 16 ms and must match `TIME_STEP` in the
controllers. Contact properties: wheel↔floor friction 1.5 (grip), caster↔floor
friction 0.05 (slides freely so turning isn't resisted).

---

## 4. The robot

### 4.1 Body and mechanics

All dimensions are estimates taken from photographs of the prototype.

| Part | Model | Details |
|---|---|---|
| Chassis | white `Box` | 0.28 × 0.135 × 0.07 m (also the physics bounding box) |
| Lower skirt / roof | red `Box` / turquoise `Box` | skirt 0.02 m tall; roof 0.30 × 0.15 × 0.01 m |
| Side windows, front/rear panels, decal | black / blue boxes, yellow disc | cosmetic |
| **Drive wheels** (2, rear axle) | `HingeJoint` + `RotationalMotor` + `PositionSensor` | radius 0.0325 m, width 0.018 m, at x = −0.11, y = ±0.075 (track 0.15 m); `maxVelocity` 25 rad/s |
| **Caster wheels** (2, front) | passive `HingeJoint`, no motor | radius 0.014 m at x = +0.12, y = ±0.045 |
| Mass | 0.35 kg | centre of mass (0, 0, −0.01) |

Body origin is 0.0475 m above the floor. Forward is local **+X**.

Motor names: `left_wheel_motor`, `right_wheel_motor`. Both are put in velocity
mode (`setPosition(inf)`). Linear speed at `BASE_SPEED = 4` rad/s is
≈ 4 × 0.0325 ≈ **0.13 m/s**. Yaw rate = (v_right − v_left) × wheel radius ÷
track width.

### 4.2 Devices

| Device | Webots node / name | Local position (x, y, z) | Purpose |
|---|---|---|---|
| Left line sensor | `Camera` `ground_sensor_left` | (0.11, +0.028, −0.015) | 1×1 px, looks down, FOV 0.9 rad |
| Centre line sensor | `Camera` `ground_sensor_center` | (0.11, 0, −0.015) | |
| Right line sensor | `Camera` `ground_sensor_right` | (0.11, −0.028, −0.015) | |
| RFID reader | `Receiver` `rfid_receiver` (channel 1) | (0, 0, −0.01) | between the drive wheels, under the chassis |
| Obstacle sensor | `DistanceSensor` `ultrasonic_front` | (0.145, 0, 0.045) | HC-SR04 stand-in; lookup 0.02 m → 20, 0.4 m → 400 (≈ millimetres) |
| OLED | `Display` `oled` (128 × 64) | (0.143, 0, 0.082) | simulated SSD1306 |
| LEDs | `LED` `led_front_red`, `led_front_green`, `led_rear_red` | front L/R, rear | status indicators |

The ground sensors sit 3.25 cm above the floor, 5.6 cm apart left-to-right.
Each is a **1×1-pixel camera**, so each reads a single sample straight down.
The reading is `intensity = 255 − grayscale`, so darker = higher.

> **Do not put visible geometry under the chassis in the sensors' line of
> sight** (for example a floor plate). The cameras would see it instead of the
> line. Likewise, never place a tag marker *on* the line.

### 4.3 Why Webots has no "RFID" or "line sensor" node

Neither is a native device, so both are modelled with proximity/optics
substitutes:

* **Line sensor → downward `Camera`.** Reading its single pixel is equivalent
  to an IR reflectance sensor.
* **RFID → `Emitter`/`Receiver` pair.** `Emitter.range` is enforced by Webots,
  so the jeepney can only receive a tag's message when it is physically close.
  Detection is proximity-based, not timer- or order-based.

---

## 5. Controllers explained

### 5.1 `track_builder.py` (Supervisor)

Runs once at startup. Computes every straight and arc chord with `sin`/`cos`
and inserts them via `Field.importMFNodeFromString()`. Prints
`[track_builder] Track geometry inserted.`, then idles.

### 5.2 `station_tag.py`

One script serves all four tags. It reads its own robot name (e.g.
`tag_PARKSILICA`), strips `tag_`, and sends that string every time step on its
`Emitter`. To add a tag you only add a node to the world; no new code.

### 5.3 `jeepney_controller.py`

#### Main loop (every 16 ms step)

1. Read the RFID receiver (`read_rfid`).
2. **RFID guard:** if a station was heard *and* `rfid_guard_active()`, defer it.
3. Otherwise run duplicate filtering (`process_rfid`), then, if a genuinely
   new station results, `handle_new_station`.
4. Dispatch on the current state (below).
5. Update LEDs every step; redraw the OLED every 4th step.

#### State machine

```mermaid
stateDiagram-v2
    [*] --> INITIALIZING
    INITIALIZING --> FOLLOWING_LINE: devices ready
    FOLLOWING_LINE --> STOPPED_AT_STATION: new station in STOP_AT
    STOPPED_AT_STATION --> RESUMING: dwell done (DWELL_STEPS)
    RESUMING --> FOLLOWING_LINE: PD memory reset, sensors re-read
    FOLLOWING_LINE --> OBSTACLE_DETECTED: ultrasonic below threshold
    OBSTACLE_DETECTED --> FOLLOWING_LINE: path clear
    FOLLOWING_LINE --> LINE_LOST: no line for LOST_LINE_STEPS
    LINE_LOST --> FOLLOWING_LINE: line seen again
```

| State | Behaviour |
|---|---|
| `INITIALIZING` | Brief; devices are set up in `__init__`. |
| `FOLLOWING_LINE` | PD line following (below). Checks the ultrasonic first. |
| `STOPPED_AT_STATION` | Motors at zero; counts `DWELL_STEPS` steps. |
| `RESUMING` | One step: re-reads sensors, clears stale PD memory, prints `[RESUME]`, returns to `FOLLOWING_LINE`. |
| `OBSTACLE_DETECTED` | Stopped until the sensor clears. |
| `LINE_LOST` | Spins in place toward the side the line was last seen on; after `SEARCH_TIMEOUT_STEPS` it creeps forward at 30 % speed while still searching. |

`DETECTING_STATION` and `STATION_IDENTIFIED` are defined (and drive the LED
blink pattern) but the current logic does not enter them as separate states.

#### Line following

**Error (weighted centroid, floor-compensated):**

```
signal_i = max(0, intensity_i − FLOOR_INTENSITY)          i = left, centre, right
error    = Σ(position_i × signal_i) / Σ(signal_i)         positions = −1, 0, +1
```

`error` is −1 … +1: negative = line to the left, positive = line to the right,
0 = centred. `line_seen` is true if any single sensor exceeds
`ON_LINE_THRESHOLD`.

**Why the floor is subtracted:** bare floor reads 171 on every sensor, which
would otherwise dominate the sum. Using raw intensities, |error| could never
exceed about 0.115 even with the line fully under an outer sensor. That is far
too weak to steer a 0.2 m radius corner, so the robot drove off the line at
every corner. After subtraction the error spans the full ±1 range the gains
were written for.

**PD control:**

```
turn        = KP·error·BASE_SPEED·10  +  KD·(error − previous_error)·BASE_SPEED·10
left_speed  = BASE_SPEED + turn
right_speed = BASE_SPEED − turn           (both clamped to ±MAX_SPEED)
```

With the defaults that is `2.4·error + 10·Δerror` rad/s. At |error| = 1 the
wheel speed difference is 4.8 rad/s, i.e. about 1 rad/s of yaw, against ≈ 0.65
rad/s needed for a 0.2 m corner at 0.13 m/s.

Why PD and not ON/OFF, P or PID: bang-bang is jerky; P alone oscillates; an
integral term is rarely worth it on a short indoor loop and can wind up.

#### RFID processing

1. **Latch (`process_rfid`):** a tag still in range after it was registered is
   *not* re-registered. Only after `TAG_COOLDOWN_STEPS` steps of silence is the
   latch cleared, so the same tag can register again next lap.
2. **Repeat check (`handle_new_station`):** a detection of the station the robot
   is *already at* is ignored (prints `... already the current station`). This
   stops a second stop if a recovery manoeuvre carries the robot back over the
   tag.
3. **Stop and dwell:** if the station is in `STOP_AT`, state becomes
   `STOPPED_AT_STATION`, motors go to zero, and after `DWELL_STEPS` steps the
   state becomes `RESUMING`. Stations not in `STOP_AT` update the "current
   station" but do not stop the robot.
4. **Route bookkeeping:** `route_index` is the index of the *next expected*
   station. It starts at 1 because the robot begins parked at `ROUTE[0]`. A
   mismatch prints a `[WARN]` but never changes how the robot drives.

#### RFID guard during line recovery

A station detection is accepted only when the robot is in a stable
line-following state. `rfid_guard_active()` is true when either:

* the state is `LINE_LOST`, **or**
* the line has not been seen for `STABLE_LINE_STEPS` consecutive steps
  (counter `stable_line_steps`, reset to 0 whenever the line is lost).

While the guard is active a heard tag is **deferred, not discarded**. The
latch is untouched, so if the tag is still in range once the line is stable it
registers normally. A message is printed once per tag pass:

```
[RFID] LILIM ignored (state=LINE_LOST, stable_line_steps=0); deferred
```

The OLED shows `RFID: IGNORED` meanwhile.

#### Resuming after a dwell

`RESUMING` never replays old motor speeds. It re-reads the ground sensors,
sets `previous_error` to the *current* error (or 0 if the line is not seen,
which avoids a derivative kick), zeroes the lost-line counter, and hands over
to the normal `line_follow_step`, which computes wheel speeds from the live
readings. The tag latch is cleared later by the cooldown logic.

#### OLED and LEDs

OLED lines: `E-BIYAHE`, `At: <current>`, `Next: <next>`, `St: <state>`,
`RFID: <last heard | -- | IGNORED>`.

| State | Front green | Front red | Rear red |
|---|---|---|---|
| `FOLLOWING_LINE` | on | off | off |
| `STOPPED_AT_STATION` | off | on | on |
| `OBSTACLE_DETECTED`, `LINE_LOST` | off | blink | blink |
| `INITIALIZING`, `RESUMING` | on | on | off |

#### Console messages

| Message | Meaning |
|---|---|
| `[INIT] All devices initialized.` | Controller started. |
| `[RFID] Station detected: X` | New station registered. |
| `[RFID] X ignored (state=…, stable_line_steps=…); deferred` | Guard blocked a detection. |
| `[RFID] X is already the current station; ignored` | Repeat of the current station. |
| `[WARN] Expected A next, but saw B…` | Tag order differs from `ROUTE`; driving unaffected. |
| `[RESUME] X: dwell done, line_seen=…` | Dwell finished, resuming. |
| `[DEBUG] step=… state=… gs(L,C,R)=… error=… speeds=…` | Every 20 steps (~0.3 s). `LINE_LOST` prints its own compact variant. |

---

## 6. Configuration reference

All in `jeepney_controller.py`, top of file.

| Parameter | Default | Meaning |
|---|---|---|
| `TIME_STEP` | 16 | ms; must equal `WorldInfo.basicTimeStep` |
| `BASE_SPEED` | 4.0 | rad/s cruising wheel speed |
| `MAX_SPEED` | 8.0 | rad/s clamp on each wheel |
| `FLOOR_INTENSITY` | 171 | measured bare-floor reading (255 − gray) |
| `ON_LINE_THRESHOLD` | 210 | a sensor "sees the line" above this |
| `KP` / `KD` | 0.06 / 0.25 | PD gains (scaled by `BASE_SPEED·10`) |
| `SENSOR_POSITIONS` | (−1, 0, 1) | centroid weights, left/centre/right |
| `LOST_LINE_STEPS` | 12 | steps with no line before `LINE_LOST` (~0.19 s) |
| `SEARCH_TURN_SPEED` | 2.5 | rad/s spin while searching |
| `SEARCH_TIMEOUT_STEPS` | 300 | steps (~4.8 s) before creeping forward |
| `OBSTACLE_RAW_THRESHOLD` | 70 | raw sensor value; below this ≈ < 7 cm |
| `ROUTE` | PARKSILICA, LILIM, THIRSTOP, ESP_CORP | station order |
| `STOP_AT` | all of `ROUTE` | stations that cause a stop (subset = express service) |
| `DWELL_STEPS` | 60 | steps stopped at a station (~1 s) |
| `STABLE_LINE_STEPS` | 10 | steps of continuous line before RFID is accepted (~0.16 s) |
| `TAG_COOLDOWN_STEPS` | 20 | silent steps before a tag can register again |

Tuning hints: wobble on straights → lower `KD` (try 0.1) or `KP`; slow
corner response → raise `KP`; double registrations at high speed → raise
`TAG_COOLDOWN_STEPS`; robot stops too briefly/long → `DWELL_STEPS`.

After editing, press the **Reset** (rewind) button; Webots reloads the
controllers without restarting.

---

## 7. Calibration

Thresholds depend on your floor colour, line colour and scene lighting.

**Measured values for this scene** (from real console output):

| Reading | Intensity (255 − gray) |
|---|---|
| Bare floor | **171** |
| Black line | **≈ 237.7** |

`ON_LINE_THRESHOLD = 210` sits between them (midpoint ≈ 204). The usable
signal is only ≈ 67 units, so avoid lowering the threshold toward the floor
value.

To recalibrate after changing the floor, line colour or lights:

1. Run the sim and read the `gs(L,C,R)` values in the `[DEBUG]` lines.
2. Note the floor value (all three sensors off the line) and set
   `FLOOR_INTENSITY` to it.
3. Drag the robot so the centre sensor is on the line, pause, and read the
   centre value. Set `ON_LINE_THRESHOLD` roughly midway between floor and line.
4. Drag the robot back onto the track before resuming.

---

## 8. Testing checklist

Run top to bottom; each should pass before the next.

| # | Test | How | Expected |
|---|---|---|---|
| 1 | Initialisation | Press Run | `[track_builder] …inserted.` and `[INIT] …` with no red errors |
| 2 | Forward motion | Temporarily `KP=KD=0` | Both wheels turn forward, robot goes straight |
| 3 | Turning | Call `self.drive(-2, 2)` / `self.drive(2, -2)` temporarily | Spins in place, opposite directions |
| 4 | Line detection | Watch `gs(L,C,R)` in `[DEBUG]` | Centre ≈ 238 on the line, ≈ 171 on floor |
| 5 | Straight following | Run on a straight | Stays centred, minor wobble only, `error` near 0 |
| 6 | Corner following | Watch the first corner (BL) | `error` reaches about ±0.5…1, no `LINE_LOST`, follows the arc |
| 7 | Line lost | Nudge the robot off the track in the GUI | `LINE_LOST` triggers, spins, re-acquires the line |
| 8 | Each station ID | Run one lap | LILIM, THIRSTOP, ESP_CORP, PARKSILICA detected in that order |
| 9 | Stop alignment | Pause at a station | Robot stationary on the straight, aligned with the line, about 0.09 m before the tag |
| 10 | Resume | After dwell | `[RESUME]` line, then smooth departure |
| 11 | Corner after station | Watch the corner following each station | Navigates it, no turn-around |
| 12 | Duplicate prevention | Watch the Console while stopped on a tag | Exactly one `[RFID] Station detected:` per stop |
| 13 | RFID guard | Force a line loss near a tag (e.g. temporarily raise `ON_LINE_THRESHOLD`) | `[RFID] … ignored … deferred`; no stop during `LINE_LOST` |
| 14 | Obstacle | Drag `test_obstacle` onto the line | `OBSTACLE_DETECTED`, stops; resumes when removed |
| 15 | Full route | Several laps | Stops at all four stations each lap, OLED updates |

---

## 9. Troubleshooting

| Symptom | Likely cause | Check / fix |
|---|---|---|
| Robot doesn't move | Controller field empty or name mismatch | `controller "jeepney_controller"`; Console for Python errors |
| Track lines missing | `track_builder` didn't run | Needs `supervisor TRUE`; look for the "inserted" line |
| Wheels spin the wrong way | Motor axis/sign | Flip sign in `drive()` or the joint `axis` |
| Falls through floor | Missing `boundingObject`/`physics`, start z too low | Every physical Solid needs both |
| **Drives straight off the line at corners, then `LINE_LOST`** | Error too weak or thresholds wrong | In `[DEBUG]`, `error` at a corner should reach ±0.5 to ±1. Seeing only about ±0.115 means the floor baseline isn't being subtracted. Also check `FLOOR_INTENSITY`/`ON_LINE_THRESHOLD` against your readings. |
| **After `LINE_LOST` the robot spins about 180° and heads backwards** | The recovery spin found the line facing the wrong way | Fix the cause of the loss (previous row). Recovery is a last resort, not a steering method. |
| Robot wobbles on straights | `KD` too high for the error range | Lower `KD` (0.25 → 0.1) or `KP` |
| Line never detected at start | Start pose off the line | Wheels must sit on a drawn segment, heading along it |
| `gs=(36,…)` appears during a spin | Sensor passed over the yellow marker pad | Harmless; pads are beside the line |
| Tag never detected | Channel mismatch, or tag not within ~0.087 m of the robot centre | Both `channel 1`; tag must be on the line; raise emitter `range`/`maxRange` slightly (e.g. 0.10) |
| Station stops twice | Recovery carried the robot back over the tag | The "already the current station" check handles this; otherwise raise `TAG_COOLDOWN_STEPS` |
| Wrong station order / `[WARN] Expected…` | `ROUTE` doesn't match physical tag order | Fix the list or move the tags |
| Stuck / never leaves obstacle | Obstacle remains in front | Move or delete `test_obstacle` |
| Robot stops on the first lap but no obstacle | Another object in front of the ultrasonic | `ultrasonic` value in `[DEBUG]` should be 400 when clear |

### Webots warnings you can ignore

| Console text | Meaning |
|---|---|
| `Port 1234 is already in use. Using port 1235` | Another Webots instance is open; harmless |
| `Invalid 'byteSize' changed to 8` (each Emitter) | Webots auto-corrects the value; messages still work |
| `Missing declaration for 'TexturedBackground'… EXTERNPROTO` | Newer Webots (R2025a) wants an `EXTERNPROTO` line for the sky background. Only the background is affected, not the simulation. To silence it, add the two lines printed in the message near the top of the `.wbt`. |

---

## 10. Working with stations

### 10.1 How detection works (and the numbers behind it)

* Emitter `range` = 0.09 m is a 3-D distance.
* The receiver is about 0.0375 m above the floor, the emitter 0.015 m, so the
  vertical offset is about 0.0225 m and the **horizontal detection radius is
  ≈ 0.087 m**.
* The robot therefore stops with its centre about 0.087 m before the tag.
* The ground sensors are 0.11 m ahead of the receiver, so at the stop they are
  roughly 0.023 m *past* the tag.
* The robot's front is ~0.14 m ahead of its centre, so the nose ends up
  roughly at the tag.

### 10.2 Moving a tag

1. Choose a point **on the line, on a straight**, before the corner it
   belongs to, at least ~0.3 m from that corner and well clear of the
   previous corner so the robot is aligned.
2. Straights lie at `x = ±1` (for `|y| ≤ 0.8`) and `y = ±1` (for `|x| ≤ 0.8`).
   The tag's x or y **must equal ±1.0** (the line), the other coordinate is
   free within ±0.8.
3. Edit that tag's `translation` in `worlds/e_biyahe_world.wbt`
   (`x y 0.015`, keep z). The yellow pad is a child offset by 0.075 m toward
   the inside of the loop; leave it.
4. Keep the tag **on** the line (lateral error ≲ 1 cm), otherwise it falls
   outside the 0.087 m radius.

### 10.3 Adding a station

1. Duplicate one `DEF STATION_… Robot { … }` block in the `.wbt`.
2. Name it `tag_<ID>` (the controller uses the part after `tag_`).
3. Add `<ID>` to `ROUTE` (in the physical order) and to `STOP_AT` if it should stop.
4. Keep `emitter` channel 1, and place it per 10.2.

### 10.4 Express service

Remove stations from `STOP_AT` but keep them in `ROUTE`. They update the
"current station" but the jeepney won't stop.

---

## 11. Known limitations

* **OLED "Next:" line is off by one.** `update_oled` uses
  `ROUTE[(route_index + 1) % len]`, but `route_index` already points at the
  next expected station, so it shows the one after next. Fix: use
  `ROUTE[self.route_index % len(ROUTE)]`. This does not affect driving.
* **The central "+" is decorative.** It is not connected to the loop; there is
  no junction logic.
* **Simulated RFID ≠ real RFID.** The sim broadcasts station *names*; the real
  hardware reads UIDs and matches them in `nfc_config.h`.
* **Tag positions are approximate** (scaled from the map image).
* **Dimensions are estimates** from photographs, not CAD.
* **One sample per sensor.** The 1×1 cameras give a single reading each; fine
  for a three-sensor follower but not a full reflectance array.
* **No integral term.** It is a PD controller, deliberately.
* **Debug output is verbose** (every ~0.3 s). Remove `_debug_print` calls once tuned.

---

## 12. Extending the project

### Wire up the central intersection

1. In `track_builder.py` set `CROSS_HALF_LEN = OUTER` so the cross reaches the loop.
2. In the controller add junction logic: when all three sensors go dark at
   once (a wide intersection), hold the last heading for a fixed number of
   steps before re-engaging PD.
3. Get straight-through crossing working before adding turn decisions.

### Share logic with the real Arduino build

Keep simulated and physical paths separate. Put a small abstraction in front
of station identification, for example `get_current_station_id()`: on Webots
it reads the `Receiver`; on Arduino it uses `MFRC522::PICC_ReadCardSerial()`
and matches against `nfcList[]`. Never call SPI/Arduino functions from the
simulated code or vice versa.

### Other ideas

* Replace the yellow sun decal with an `ImageTexture` of the real artwork.
* Log station arrival times to a file to compare against the Tkinter ETA.
* Add more obstacles or a second jeepney.
* Make `BASE_SPEED` adaptive (slow near corners and tags).

---

## 13. Design history

Why the project looks the way it does, in case you meet old advice elsewhere.

| Change | Reason |
|---|---|
| Start pose set exactly on the left straight | An earlier start was ~2.7 cm off the line, so the narrow sensor never found it. |
| Sensor `fieldOfView` 0.1 → 0.9 rad | Footprint was millimetres wide; widened to centimetres. |
| `GRAY_THRESHOLD` replaced by `FLOOR_INTENSITY` + `ON_LINE_THRESHOLD` | Bare floor measured 171, above earlier guessed thresholds (55, 130), so floor looked like "line" forever. |
| **Tags moved from the corner midpoints to straights** | A robot that stops mid-arc has a diagonal heading and resumes off the line. |
| **Tag marker pad moved beside the line** | The old 7 cm disc sat on top of the line; the downward cameras saw yellow instead of black, causing `LINE_LOST` right after the dwell. |
| **Error normalised against the floor baseline** | Raw intensities capped |error| at about 0.115, too weak for corners; the robot left the line and the recovery spin turned it around. |
| RFID guard added | Detections during recovery are deferred until the line is stable. |
| `RESUMING` resets PD state | Avoids a derivative kick and resumes from live sensor readings. |
| Repeat-station check | Prevents a second stop at a station the robot is already at. |
| Obstacle moved off the track | It sat on the top straight and blocked every lap. |
| Tags placed at the Tkinter map markers 1 to 4 | Matches the real tracker layout. |

---

## 14. Glossary

| Term | Meaning |
|---|---|
| **Intensity** | `255 − grayscale`; higher means darker |
| **Error** | Normalised line offset, −1 (left) to +1 (right) |
| **PD controller** | Proportional + derivative steering correction |
| **Dwell** | Time stopped at a station (`DWELL_STEPS`) |
| **Latch** | Memory of the last registered tag to avoid double counting |
| **Guard** | Check that blocks RFID registration during unstable line following |
| **Step** | One 16 ms simulation tick |
| **Emitter / Receiver** | Webots radio-style devices; `range` limits reception |
| **Supervisor** | Robot with permission to edit the world (used by `track_builder`) |
