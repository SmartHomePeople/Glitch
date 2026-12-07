# GLITCHED · Team 190 · Robot "Pixel" — the Autonomous code, explained

This is the written companion to the video `docs/Autonomous_Explained.mp4`. It covers:

1. the challenge
2. the robot and its sensors
3. the principles the code is built on
4. every file, block by block
5. every value we tuned, and why
6. the physical things that change how the robot behaves
7. checklists
8. how we got here

The code it describes is commit **`f58638d` "winning version"** (22 Nov 2026).

**Status labels used in this guide**
- **"Worked on the robot"**: you reported it working.
- **"Not tested"**: never run, or you didn't report the result.
- **"Expected"**: general robotics reasoning, not something we measured.

---

## 1. The challenge (NRL 2026 HYPERDRIVE — Autonomous Skill Challenge)

### Arena

The arena is a schematic loop of black line on white, driven **anticlockwise** from START:

```
              P4        P3                     (top side, driven WEST)
   C3 ┌───────┴────┬────┴───────┐ C2
      │            D2           │
  P5 ─┤                         ├─ P2          (right side, driven NORTH:
      ├─ D3                D1 ─┤                P1 and P2 to the east/right,
  P6 ─┤                         ├─ P1           D1 to the west/left)
      │                         │
   C4 └──[PARK]──────[START]────┘ C1
```

- **START and PARK:** black boxes on the bottom line. START is right of centre, about 300 mm before corner C1. PARK is about 300 mm after corner C4.
- **Corners C1–C4:** plain 90° bends. The SDK turns them by itself and does not count them as junctions.
- **Pick-Up terminals P1–P6:** 500 mm side branches on the **outside** of the loop, each with a black **end bar**. A CORE waits beyond the bar. Measured at the event: the bar is 25 mm thick, and the CORE starts about 1 inch (25 mm) past it.
- **Drop terminals D1–D3:** branches on the **inside** of the loop, also with an end bar. The CORE is put down beyond that bar.

**Scoring** (as noted earlier in this project): Leave 5 · Pick 5 · Red/Blue drop 10 · Gold drop 25 · Park 30.

**Rules that shaped the code:**
- **R5.3:** no motor modification. That is why we measure each motor's floor (`minDrive`) instead of changing the motors.
- **R8.11:** INIT must not move anything. Every servo's `startAngle` is the pose you set **by hand** before INIT, and `init()` never commands a move.

**Team rules (from you):**
- no wheel encoders anywhere in autonomous
- no simulator
- extend one step at a time
- prove a step on Line Bench before believing it

### What "Pixel" does in autonomous

```
START → P1 pick → D1 drop → P2 pick → D1 drop → C2
      → P3 pick → D2 drop → P4 pick → D2 drop → C3
      → P5 pick → D3 drop → P6 pick → D3 drop → C4 → PARK
```

- **P1 to P4, then PARK:** worked on the robot (home, then at the event after a full charge and recalibration).
- **The left side (P5, D3, P6):** added at the event and committed as the "winning version". You didn't tell me whether the winning match used the full left side.

---

## 2. The robot, its sensors, and what each one depends on

| Part | Code name | What it does | Depends on |
|---|---|---|---|
| 2 DC drive motors (tank / skid-steer) | `leftMotor`, `rightMotor`, `drive` (TankDrive) | All driving and spinning | Battery voltage, wheel size and grip, weight, `minDrive` |
| Motor floor | `.minDrive = 34` (L) / `32` (R) | Any non-zero command is remapped into 34..255 (or 32..255), so small commands still turn the wheels. Measured 19 Nov (Min Drive test) | Gearbox, friction, weight, tyres. **Measure it, don't guess it** (SDK note) |
| Right motor direction | `.flipped = true` | Makes "forward" the same for both sides | Wiring |
| 8-channel IR line array | `line` (HexaLineArray) | Reads the line under the bar. Channel 0 is the left-most | Ride height, surface, lighting / ambient IR, battery (emitter brightness), **calibration** |
| Gyro (IMU on the Hub) | used inside LineActions | Turns are measured in degrees. The "grid heading" keeps the robot square to the arena | Robot placed square at START, IMU calibrated |
| Arm servo (SERVO_1) | `arm` | Lowers and raises the gripper | Servo-horn position (angles are re-measured if the horn moves) |
| Gripper servo (SERVO_2) | `gripper` | Opens and closes on a CORE | Same |
| Payload servo (SERVO_3, **teleop only**) | `payload` in Basic.cpp | Holds or releases the payload | Same, and the port is assumed |
| Battery | `power` | Everything | **Charge level**: lower voltage means a slower robot, so every timed move is shorter |

---

## 3. The principles the code is built on

### 3.1 Line following with a PID
The robot steers to keep the line centred under the 8-sensor bar.

- `line.error()` runs from −3500 to +3500, and is 0 when centred.
- The SDK's PID turns that error into a steering command.
- It also slows down when the line is off centre (`speedDrop`).

We never wrote our own follower. We only tune the SDK's (`LineTuning`).

### 3.2 Junctions vs corners (SDK rule)
A **junction** starts when an **edge pair** (ch0+ch1 or ch6+ch7) **and** a **middle** sensor (ch3 or ch4) are dark together for 2 ticks (20 ms). The robot then crosses the tape without steering and checks what is around it:
- **a branch on one side, nothing ahead:** a **corner**. The SDK turns it automatically and never counts it.
- **anything else:** a **junction**. It is counted, and stored as `lastJunction()` with flags for **L**eft, **R**ight and **S**traight.

That is why the screen shows `-RS` at P1 (a right branch with the line carrying on) and `LR-` at an end bar or a terminal's T.

### 3.3 Route memory: `markHere` / `retraceTo` (the key idea)
The SDK remembers every junction the robot crosses and which way it left it. That memory is always "the way home from here".

1. `markHere(&markP1)` saves "this junction".
2. After the U-turn, `retraceTo(&markP1)` drives back along the remembered path and stops **on** that junction.
3. It also checks the junction looks the same. If not, it reports **WRONG JUNCTION** instead of turning the wrong way.

`d` on the screen is the route depth: how many junctions are stored between the robot and the start.

Every terminal visit follows the pattern from the NRL programming guide (5.5 / 7.1):

```
junction → markHere → turn in → followToEnd → PICK/DROP → uTurn → retraceTo(mark) → turn on
```

### 3.4 Grid heading
The first step records the gyro heading as **grid 0°**, so **place the robot square** in START. Every line in the arena then runs at 0, 90, 180 or 270°. This helps in three ways:
- turns aim for the next grid direction, so a robot that came in crooked still ends square
- straight driving trims gyro drift
- our code uses it to spot a recovery that turned the robot **backwards**

### 3.5 Time, not distance (no encoders)
Every "drive a bit" is **speed × time**: the pivot roll, park, and the pick back-up. If something changes the robot's speed, every one of those distances changes with it. This includes:
- the battery
- the wheels
- the weight
- `SPEED_SCALE`

This is the single most important thing to remember when the hardware changes.

### 3.6 SPEED_SCALE keeps distances the same
When we slowed the robot to 80% (`SPEED_SCALE = 0.8`), every timed move was divided by 0.8, so the **distance** stayed the same: `slowerMs()` is `v / 0.8`.
- **Spin speeds were not scaled.** Slow spins stopped short of the line and timed out.
- **The brake pulse was made shorter** (`shorterMs`), because there is less momentum to cancel.

### 3.7 Actions
The SDK runs **actions**, and only one routine runs at a time (`runAction`). The ones we use:
- `sequential({...})`: do these in order
- `instant(fn)`: run a function once
- `wait_until(fn)`: wait until it returns true
- `sleep_ms(n)`: wait n milliseconds
- `auto_()….build()`: chain line steps
- `isActionRunning()`: is something still running?

After a fault, the remaining steps of an `auto_()` chain are skipped, so the robot never carries on blind.

### 3.8 A step table plus a "referee" loop
Instead of one giant chain, the route is a **table of 90 small steps** (`STEPS[]`).

- `beginStep(i)` starts step *i*.
- `loop()` watches each step finish. If there was no fault, it moves to the next step.
- If there was a fault, `loop()` decides whether a **fallback** can fix it, or the run stops with **FAIL**.

This structure gives us three things:
- each step's name and number on the screen
- fallbacks for one step without touching the rest
- easy extension (copy a block of steps)

### 3.9 Fix the cause on the bench, then keep the fallback as a seatbelt
1. Problems were reproduced on **Line Bench**, one button press per step, using the same tuning as the autonomous.
2. Once the real cause was found (the short turns), we fixed it **there**.
3. The fallbacks stayed as a safety net.

When we added changes based on guesses, things got worse, which is why the rule is "pinpoint on the bench first".

### 3.10 The screen is our only debugger
The Hub shows 8 telemetry lines. Every line was chosen so that one photo of a FAIL screen tells you which step failed, what the sensors saw, and which fallbacks ran (section 5.9).

---

## 4. `GlitchTuning.h` — shared tuning (used by TerminalTests AND Line Bench)

> Why it exists: Line Bench and the autonomous use the **exact same numbers**, so what works on the bench works in the run. Change numbers here, not in the OpMode files.

| Lines | Code | Meaning |
|---|---|---|
| 7–10 | `#pragma once`, `#include "NRL.h"`, `namespace glitch {` | Include once; get the SDK; keep our names separate. |
| 13 | `SPEED_SCALE = 0.8f` | The whole robot drives at 80% of the SDK defaults (20 Nov: "reduce the overall speed"). |
| 24 | `PARK_SPEED = 0.25f * SPEED_SCALE` | = 0.20. The speed for `park(ms)`, which is also used for the **pick back-up**. |
| 25 | `PARK_MS = 400 / SPEED_SCALE` | = 500 ms. The guide's 400 ms at 0.25 drives about 250 mm into a 500 mm box. At 0.20 the same distance takes 500 ms. **Tune on the mat:** wheels short of the box → raise; past it → lower. |
| 30 | `slowerMs(v)` = `v / 0.8` | Longer time at the lower speed, so the distance stays the same. |
| 31 | `shorterMs(v)` = `v × 0.8` | Shorter time (only for the brake pulse). |
| 34 | `LineTuning t;` | Start from the SDK defaults. |
| 38–40 | `followSpeed` 0.35→**0.28**, `junctionSpeed` 0.25→**0.20**, `pivotSpeed` 0.25→**0.20** | Driving speeds scaled. |
| 41–45 | (comment) | **Spin speeds NOT scaled** (turnSpeed 0.45, turnSlowSpeed 0.30, searchSpeed 0.35). At 0.36/0.24 the C4 turn spun backwards (20 Nov). |
| 46 | `startSpeed` 0.35→**0.28** | Leaving the START box. |
| 47 | `parkSpeed = PARK_SPEED` | 0.20. |
| 50 | `pivotMs` 60→**75** | Roll before a corner turn, so the chassis' middle (where it spins) is on the junction. Same distance as 60 ms at full speed. |
| 51–53 | `straightMs` 200→250, `uTurnBackupMs` 300→375, `parkMs` 300→375 | Same distances at the lower speed. (`uTurnBackupMs` is only used without the gyro; `parkMs` only for `park()` with no number.) |
| 56 | `crossMaxMs` 600→**750** | Longest time allowed to cross a tape. |
| 57 | `boxConfirmMs` 150→**188** | How long all 8 sensors must stay black to count as the PARK box. Must last longer than a tape crossing, which takes longer at the lower speed. |
| 58–62 | `turnMinMs`, `uTurnMinMs`, `leaveLineMs`, `turnTimeoutMs` 3000→**3750**, `squareMaxMs` | Turn time limits, made longer for a slower robot. |
| 63 | `startTimeoutMs` 4000→**5000** | Time limit for finding the line after leaving START. |
| 68 | `brakeMs` 80→**64** | The reverse pulse that stops the robot at a junction. Less speed means less momentum, so a shorter pulse is enough. |
| 81 | **`TURN_PIVOT_MS = 100`** | **The phantom-junction fix (21 Nov).** With 75, turns into terminals were only 44–72°. The robot sat diagonal over the main line and recorded a junction that wasn't there. At 100 the bench showed 75–81° and correct route depth. Used **only** for left()/right(); corners keep 75. (The "ESTIMATE, not yet run" comment on that line is out of date: it was proven on the bench and in the runs.) **Tune on Line Bench:** turn deg 80–100 is good; under 80 → +10; past the branch → −10. |
| 83–87 | `junctionTurnTuning()` | testTuning with pivotMs = 100. |
| 96 | `SLOW_END_SPEED = 0.20` | Follow speed inside **Pick-Up** terminals (normally 0.28), so it overshoots the end bar less. |
| 97 | `SLOW_JUNC_SPEED = 0.18` | Speed while crossing the end bar (normally 0.20). |
| 98 | `SLOW_END_CONFIRM = 2` | Ticks the line must stay gone before "the line ended" (SDK 4). Fewer ticks means it stops sooner. |
| 99 | `SLOW_END_BRAKE_MS = 80` | The full brake pulse (testTuning uses 64). |
| 101–108 | `slowEndTuning()` | testTuning plus the four values above. |
| 111–117 | `slowFollowToEnd(la)` | Switch to slow tuning → `followToEnd()` → switch back. |
| 121–127 | `junctionTurn(la, left)` | Switch to the 100 ms roll → `left()` or `right()` → switch back. **Every LEFT/RIGHT step and the W fallback use this.** |

**Tried and reverted:**
- **Slow approach at 0.15 / 0.14 (event):** the robot stalled inside P1 and picked at the junction.
- **+10% speed (`SPEED_SCALE 0.88`):** written outside this conversation, never run, not committed.

---

## 5. `AutoTerminalTests.cpp` — the autonomous OpMode "TerminalTests"

### 5.1 Header and helpers (lines 1–58)
- **Lines 1–40:** the file's history notes. Some say "NOT YET RUN", but those were written before the runs. Trust this guide's status labels instead.
- **41–42:** `#include "NRL.h"` and `#include "GlitchTuning.h"`.
- **44:** `namespace {` keeps these objects private to this file, because every OpMode has its own `leftMotor` and so on.
- **48:** `MAX_RECOVERIES = 5`. Up to 5 turn-timeout recoveries per run (it was 4 before the left side added C3 and C4 to the route).
- **51:** `BACKWARDS_DEG = 50`. After a recovery, if the robot faces within 50° of *backwards*, it caught the line it came from (seen at C4 on 20 Nov), so it U-turns and tries again.
- **53–58:** `angleDiff(a, b)` returns the difference between two headings, wrapped to −180..180. 350° vs 10° gives −20, not 340.

### 5.2 Hardware (60–104)
- **61–65:** the motors, using the values from section 2, and `drive = TankDrive(left, right)`.
- **69–74, the angles re-measured at the event (21 Nov):**
  - `ARM_STOW 60`: the start pose, full up. **Set by hand before INIT.**
  - `ARM_CARRY 60`: full up while driving.
  - `ARM_DOWN 120`: full down to a CORE.
  - `GRIP_OPEN 5`: fully open.
  - `GRIP_HOLD 75`: holding a CORE.
  - `GRIP_EMPTY 85`: fully closed with nothing in it. **This is the gripper's start pose.**
- **75–76:** `ARM_DEG_S 110` and `GRIP_DEG_S 300`, servo ramp speeds in degrees per second. The arm moves slowly so it doesn't fling the CORE.
- **92:** `PICK_NUDGE_MS = −120`.
  - **What it does:** before every pick, reverse 120 ms at 0.20.
  - **Why:** the robot always stops a little past the end bar, so the CORE was too close to the body.
  - **The value is an estimate** (about 5 cm).
  - **To tune it:** CORE still too close → −160; gripper lands short → −80.
  - **Event measurements:** bar 25 mm, CORE 25 mm past it. They are recorded in the comment but not used, because the sensor-to-gripper distance isn't known.
- **93:** `DROP_NUDGE_MS = 0`. A back-up before the drop was tried, then removed at your request.
- **99:** `USE_MECHANISM = true`. An A/B switch: `false` makes PICK and DROP a 0.5 s pause with no arm movement. It was used to prove the route without the arm.
- **103–104:** the servos, with `startAngle` = the pose before INIT (R8.11). `settleMs = 0` keeps them holding their angle.

### 5.3 Moving the servos: `moveServo`, `pickCore`, `dropCore` (106–145)
- **`moveServo(s, to, dwellMs)`** works around a quirk documented in the guide (5.3): *a servo ramp only moves forward while `setPosition()` keeps being called*.
  1. Restart the ramp clock with no move: `setPosition(getPosition())`.
  2. Call `setPosition(to)` every tick until the servo is within 0.5° of `to`.
  3. Then wait `dwellMs` more.
- **`pickCore()`:**
  1. gripper open (+150 ms)
  2. arm down (+300 ms)
  3. gripper hold (+300 ms)
  4. arm up to carry (+200 ms)

  This takes about **2.5 s** in total (expected, from the ramp speeds).
- **`dropCore()`:**
  1. arm down (+300 ms)
  2. gripper open (+300 ms)
  3. arm up (+200 ms)
  4. gripper closed while empty (+100 ms), so it can't catch anything

### 5.4 The line array and LineActions (147–151)
- `HexaLineArray line{ hexaLineConfig() }`: the 8 sensors on the board's multiplexer pins.
- `LineActions lineActions(drive, line, testTuning())`: the SDK's line engine, using our tuning.

### 5.5 The step table (153–302)
- **`enum class Op`:** the 15 step types (LEAVE_BOX, TO_JUNCTION, MARK, RETRACE, LEFT, RIGHT, UTURN, TO_END, TO_END_PICK, PAST_CORNER, PICK, DROP, TO_BOX, PARK_DRIVE, STOP).
- **Marks:** `markP1 markD1 markP3 markD2 markP5 markD3`. They are global because `markHere` writes them and a *later* `retraceTo` reads them (guide 4.3).
- **`d1Lost / d2Lost / d3Lost` and `lostFlag()`:** set when a fallback had to forget the route. The drop's mark is then meaningless, so the next P→D return finds the drop by hand.
- **`struct Step`:** `{ op, side, count, name, mark, viaP2Fallback }`. `viaP2Fallback = true` marks the three **P→D returns** (P2>D1, P4>D2, P6>D3), which have their own fallback.
- **`STEPS[]`, all 90 steps:**

| # | Step | What happens |
|---|---|---|
| 0 | leave START | `leaveBox()`: straight out until only the centre sensors see the line |
| 1–8 | **P1** | to P1 (first RIGHT junction; C1 turns by itself) · mark P1 · RIGHT in · **slow** to end bar · PICK · U-turn · back to P1 · RIGHT = north |
| 9–16 | **D1** | to D1 (first LEFT) · mark D1 · LEFT in · to end bar · DROP · U-turn · back to D1 · LEFT = north |
| 17–28 | **P2 → D1** | to P2 (next RIGHT) · RIGHT in · slow to end · PICK · U-turn · **P2>D1** (retrace to D1; route memory turns south at P2 by itself) · RIGHT into D1 · end · DROP · U-turn · back to D1 · LEFT = north |
| 29 | **past P2, C2** | `pastCorner()`: drives past P2 and turns C2 (see 5.6) |
| 30–57 | **P3, D2, P4 → D2** | the same pattern on the top side: P3 RIGHT in / RIGHT out (west) · D2 LEFT in / LEFT out · P4 RIGHT in · **P4>D2** · RIGHT into D2 · LEFT out (west) |
| 58 | **past P4, C3** | the same corner step |
| 59–86 | **P5, D3, P6 → D3** | the same pattern on the left side (driving south): P = RIGHT (west), D3 = LEFT (east) · **P6>D3** · RIGHT into D3 · LEFT out (south) |
| 87 | to PARK | `followToBox()`: drives past P6, turns C4, and brakes just inside PARK |
| 88 | park | `park(500)`: drives on into the box at 0.20 |
| 89 | stop | stop the motors |

**The rule for every turn: look at it from the robot's point of view.**
- **Pick-Ups are always on the robot's right,** because they are on the outside of an anticlockwise loop.
- **Drops are always on its left.**
- **Coming out** of a terminal, you turn the **same way** you turned in.
- **The exception is the second drop visit:** the robot arrives at D from the other direction, so D is on its **right**.

- **`N_STEPS`:** the number of steps (90), counted automatically.
- **`isFollow(op)`:** true for TO_JUNCTION, RETRACE and TO_BOX, the steps that can meet a corner. They are used by the timeout recovery.

### 5.6 `pastCorner()` (315–332) — why steps #29 and #58 exist
Getting to P3 with `followToJunction(RIGHT, 2)` failed: it stopped at P2, because one extra right junction was counted after D1. So instead of counting junctions:

1. Record `cornerStart = cornerCount()` and `headingStart = gridHeading()`.
2. `followUntil(...)` follows the line, **passing every junction**, until **all** of these are true:
   - one more corner has been turned
   - the line is centred (`|error| ≤ 500`, so the robot isn't mid-spin)
   - the heading is 90° ± 20° from the start, so the corner is finished

If the heading isn't known (the grid was reset by a fallback), the corner count is enough. The next step is then a simple "first RIGHT junction" (P3 / P5).

### 5.7 `makeAction(step, count)` (334–372) — turns a table row into a real action

| Op | Action |
|---|---|
| LEAVE_BOX | `leaveBox()` |
| TO_JUNCTION | `followToJunction(side, count)` |
| MARK | `markHere(mark)` |
| RETRACE | `retraceTo(mark)`. **If** it is a P→D return and that drop's lost flag is set: `retraceTo(mark)` → `followToJunction(RIGHT, 1)` → `markHere(mark)` (find the drop by hand and mark it again) |
| LEFT / RIGHT | `junctionTurn(...)` (the 100 ms roll) |
| UTURN | `uTurn()` (gyro: spins on the spot and ignores lines until about 150°) |
| TO_END | `followToEnd()` (Drops, normal speed) |
| TO_END_PICK | `slowFollowToEnd()` (Pick-Ups, slow) |
| PAST_CORNER | `pastCorner()` |
| PICK | (mechanism off → 0.5 s pause) else `park(−120)` → `pickCore()` |
| DROP | (mechanism off → 0.5 s pause) else `dropCore()` |
| TO_BOX | `followToBox()` |
| PARK_DRIVE | `park(500)` |
| STOP | `stop()` |

### 5.8 The OpMode class (376–609)

**`init()`:** starts the motors (stopped), sets the servo ramp rates **before** `begin()`, then begins the servos and the line array. **Nothing moves.**

**`start()`, a fresh run:**
- tuning, fault, counts and route memory all cleared
- every mark set to −1, every fallback counter set to 0, every lost flag set to false
- the run clock started, then `beginStep(0)`

**`loop()`** runs every tick (10 ms):
1. Read the fault, and keep its name for the screen.
2. While a follow step runs with the line centred, store the heading as `travelHeading`. The backwards check needs it.
3. When the current action has **finished**:
   - **No fault, after a SEARCH:** the robot is back on a line after a turn timeout.
     - **If the step was a follow step:** redo it.
     - **If it now faces backwards** (within 50° of the reverse of its old heading): U-turn first. That's the B count.
     - **If the step was a turn:** it has found the line, so go on to the next step.
   - **No fault, after a RETRACE that stopped on something that isn't a T** (not L **and** R): this is fallback **P**, below.
   - **No fault, otherwise:** `beginStep(cur + 1)`.
   - **WRONG_JUNCTION on a P→D return:** fallback **W**.
   - **WRONG_JUNCTION on any other retrace, while standing on a T (LR-):** fallback **T**.
   - **TURN_TIMEOUT, and fewer than 5 recoveries used so far:** `searchLine()` (pivot toward where the line was last seen). Mode = SEARCH, and the R count goes up.
   - **Anything else:** **FAIL**. Stop, and record how long the failed step ran.

**The three phantom-junction fallbacks:**

| Name (screen) | When | What it does | Limit |
|---|---|---|---|
| **P** | A retrace said "arrived", but the junction isn't a T. A phantom just after the U-turn (e.g. `-RS`) | Forget the route, set the mark to 0, set the drop's lost flag, `followToJunction(ANY, 1)` to the real T, and check again | 4 per run |
| **T** | A retrace said WRONG JUNCTION, but the robot **is** on the T (`LR-`). A phantom was recorded on the way in, so memory expected one more junction | Accept it: forget the route, mark = 0, lost flag, go on to the next step | 4 per run |
| **W** | A P→D return said WRONG JUNCTION at the P's T (it arrived at an angle and misread the T) | Forget the route, turn LEFT with the 100 ms roll, take the next RIGHT junction (the drop), and mark it again | 3 per run (one per return) |

**`stop()`:** cancel actions, stop the motors.

**`beginStep(i)`:** past the last step → **PARKED**. Otherwise set `cur`, remember the junction count and start time, and run the step's action.

### 5.9 Reading the screen (8 lines)

| Line | Example | Meaning |
|---|---|---|
| step | `FAIL to P2 #17` | The step's name and number. `search #n` while recovering, `PARKED` at the end |
| fault | `NO BRANCH` | The last fault this run |
| count | `J6 C1 R1 B0` | **J**unctions, **C**orners, **R**ecoveries used, **B**ackwards fixes |
| mask | `..#.....` | The 8 sensors (# = black). The left-most sensor is first |
| turn | `-1 W0T0P0` | Last turn in degrees (80–100 is good for left/right), and the W/T/P fallbacks used |
| grid deg | `-155.47` | Heading relative to the start (about 0, ±90 or 180 on a line) |
| last | `LR- d2` | The last junction's **L/R/S** branches, and route depth |
| time | `33.1 s @0.0` | Run time. On FAIL, `@` is how long the failed step had run (`@0.0` = it failed instantly) |

---

## 6. The other OpModes

### Line Bench (`LineBench.cpp`, TELEOP) — the test bench
One button runs one LineActions step, with **the same tuning** (GlitchTuning.h):

| Button | Step |
|---|---|
| X | to the next junction |
| D-pad UP | to the end bar |
| D-pad LEFT / RIGHT | junctionTurn (100 ms roll) |
| D-pad DOWN | U-turn |
| RB | mark |
| A | retrace |
| LB | to box + park |
| RT | clear the fault only |
| Y | stop and fresh start |

- **Its screen:** step (busy/done), fault, `J C M` (M = mark), last + depth, turn deg, grid deg, mask, err.
- **The arm** is held at 60, so it can't hang in front of the sensors.

### Start to Park (`AutoStartToPark.cpp`, AUTO) — the safety run
Leave the box → `followToBox()` (all corners turned, all junctions passed) → `park(600 ms at 0.22)` → stop. It uses its own tuning, which is the SDK defaults. If a turn times out, it uses `searchLine()` to recover, up to 3 times. **Worked on the robot (20 Nov).** It's a guaranteed **Leave + Park** if the full routine is in trouble.

### Basic (`Basic.cpp`, TELEOP) — driver control
- **Driving:**
  - Left stick = forward/back; right stick X = turn.
  - Three modes:
    - NORMAL: 75% speed, softened centre
    - TURBO (A): 100%, linear
    - PRECISE (LB): 30%, very soft
  - `shape()` blends the stick with its cube, so small pushes give small speeds. There's a 5% deadband, plus a ramp limit per tick.
- **The `drive(turn, fwd)` argument order** is reversed compared with the SDK's `drive(forward, turn)`. This was set on the robot, so re-check it if the wiring changes.
- **Arm:** right stick Y moves the target 1° per tick at full stick, kept within 60–120.
- **Gripper:** RB toggles between open **35** (fully open is 5) and holding a CORE at **75**.
- **Payload:** D-pad DOWN toggles **ONBOARD 170 ↔ RELEASED 110**. SERVO_3 is assumed.
- **E-stop:** D-pad UP freezes everything. Press again to release.
- **Before INIT:** arm at 60, gripper at 35, payload at 170, so INIT doesn't move anything.

---

## 7. Every value we tuned — now, why, and how to re-tune

| Value | Now | History / why | Re-tune when… |
|---|---|---|---|
| `SPEED_SCALE` | 0.8 | 20 Nov: slower is more reliable. +10% (0.88) was never run | Only with full bench re-tests, because it changes every timed distance |
| Spin speeds | 0.45 / 0.30 / 0.35 (SDK) | Slower spins (0.36/0.24) spun backwards at C4 | The chassis won't rotate at turnSlowSpeed (heavier, new tyres) |
| `pivotMs` (corners) | 75 | 60 × (1 / 0.8) | Corner turn degrees are under 80 or over 100 on the bench |
| **`TURN_PIVOT_MS`** | **100** | Fixed the phantom junctions: 44–72° → 75–81° | **Line Bench**, turn deg into a terminal: 80–100 is good |
| `brakeMs` | 64 | 80 × 0.8 | The robot rolls on past junctions → raise; it rocks back → lower |
| `PARK_MS` / `PARK_SPEED` | 500 / 0.20 | Guide: about 250 mm into the box | Wheels short of the box → raise; past it → lower |
| `SLOW_END_SPEED` / `JUNC` | 0.20 / 0.18 | Less overshoot at Pick-Up bars. **0.15/0.14 stalled** | Overshoot (raise the nudge first) or stalls (raise these) |
| `SLOW_END_CONFIRM` | 2 | Stop sooner after the bar (SDK 4) | "Line lost" inside the terminal → 3 |
| `PICK_NUDGE_MS` | −120 | CORE was too close after the overshoot | CORE too close → more negative; gripper short → less |
| `DROP_NUDGE_MS` | 0 | A back-up was tried, then removed at your request | The U-turn knocks the dropped CORE |
| `ARM_DOWN` / `GRIP_HOLD` | 120 / 75 | Re-measured at the event (was 145 / 105) | **Any servo-horn or mechanism change → Servo Test, re-measure** |
| `minDrive` | 34 / 32 | Min Drive test, 19 Nov | New motors, gearbox, wheels, or big weight changes. **Measure, don't guess** |
| `MAX_RECOVERIES` | 5 | 4 → 5 for the left side | Route changes |
| W / T / P limits | 3 / 4 / 4 | One more each for the left side | Route changes |
| `BACKWARDS_DEG` | 50 | The C4 backwards catch | Rarely |
| pastCorner checks | \|err\| ≤ 500, 90 ± 20° | Corner fully finished | Rarely |

---

## 8. Physical factors — what they change, and what to check

All of this is **expected** behaviour from how the code works (time-based moves, IR sensing, gyro turns). It's not a set of measured numbers.

| If you change… | It affects… | Check / change |
|---|---|---|
| **Sensor ride height** (distance from the floor) | IR contrast and how wide each sensor sees. Too high: weak, blurred readings and less reliable junction/end detection. Too low: scraping, saturation | Keep it fixed. **Recalibrate** (SDK: recalibrate when mounting height changes). Then on Line Bench: mask, junction stops, end-bar stops |
| **Sensor bar fore/aft position** | Where the robot stops relative to junctions and bars; the roll to the pivot point | **`pivotMs` and `TURN_PIVOT_MS`** (bench: turn deg 80–100), **`PICK_NUDGE_MS`** (gripper over the CORE) |
| **Wheel / tyre size** | Speed at the same power. Bigger wheels make the robot faster, so every timed move goes further, and it overshoots more at junctions and bars | **Everything time-based:** TURN_PIVOT_MS, pivotMs, brakeMs, PARK_MS, PICK_NUDGE_MS, the slow approach. Re-measure `minDrive`. Bench every turn |
| **Tyre wear / grip / flattening** | Skid-steer spins (grip vs slip), speed | turnSlowSpeed must still rotate the robot. Watch for turn timeouts. Bench the turns |
| **Weight** (payload, mechanism) | Acceleration, overshoot, spin speed. Added weight stalled C1 | Re-measure `minDrive`, bench the corners and turns. Remove the weight if possible |
| **Battery charge** | Motor speed, so every timed distance; the IR emitter brightness | **Fully charged for every run.** At 38% we saw a turn timeout; a full charge plus calibration then gave a full run |
| **Motors / gearbox / wiring** | Direction, floor | `flipped`, `minDrive`, Basic's drive argument order. Allowed? Check **R5.3** first |
| **Servo horn re-seated / mechanism rebuilt** | Every angle | Servo Test → update `ARM_*`/`GRIP_*` in TerminalTests, Basic, Line Bench, Start to Park |
| **Arm hangs low** | It can block or shade the sensors, or hit the floor | Keep carry/stow up; check the mask with the arm in place |
| **Gripper geometry / sensor-to-jaws distance** | Where the jaws land on the CORE | `PICK_NUDGE_MS`, `ARM_DOWN` |
| **New venue / lighting / mat** | Sensor readings | **Calibrate on that field before running** |
| **Robot not square in START** | Grid 0° is wrong, so every turn's aim is off | Place it square, with the sensors on the line |
| **End bar thickness / CORE distance** | Overshoot into the CORE | Slow approach, `PICK_NUDGE_MS`. Measure sensor-to-front |

---

## 9. Checklists

**Before every run**
1. Battery fully charged.
2. Calibrated on **this** field (white, then black).
3. Flashed with the version you mean to run.
4. Arm at **60**, gripper at **85** (TerminalTests) by hand **before INIT**.
5. Robot square in START, sensors on the line.
6. If it fails: **photograph the screen** before touching anything.

**After any hardware change**
1. Recalibrate.
2. Line Bench:
   - X stops at the right junction
   - D-pad UP stops on the end bar
   - LEFT/RIGHT turn deg 80–100
   - U-turn + A (retrace) returns to the mark with the expected `last`/`d`
3. Re-measure `minDrive` if the drive train or weight changed.
4. Re-measure the servo angles if the mechanism changed.
5. Run sides one at a time before a full run.

---

## 10. How we got here (from your messages)

| When | What happened | Cause | Fix |
|---|---|---|---|
| 20 Nov | Start to Park: turn timeouts at the corners | Spins stopped just short of the line | `searchLine()` recovery; "Start to Park" **worked** |
| 20 Nov | TerminalTests run 1 (spins at 0.36/0.24): turned backwards at C4 | Slow spin stopped short; the recovery caught the old line | Backwards check (BACKWARDS_DEG); spin speeds kept at SDK values |
| 20 Nov | Six Cores / Forward 115: NO BRANCH at D1 | Plain follow + turn back from a terminal | Adopted the guide's **markHere / retraceTo** pattern |
| 21 Nov | "back to D1": WRONG JUNCTION `LR- d3` | Phantom junction on the way in | **T** fallback |
| 21 Nov | D1>north: NO BRANCH after the U-turn (`-RS d2`) | Retrace stopped on a phantom | **P** fallback |
| 21 Nov | P2>D1: WRONG JUNCTION at the P2 T | T misread on arrival | **W** fallback |
| 21 Nov | **Bench:** turns into P2 were 44° and 72°, d4 | Robot diagonal → phantom junction (**root cause**) | **TURN_PIVOT_MS 100** → 75–81°, d3/d2 correct |
| 21 Nov | CORE too close to pick | Overshoot past the bar | PICK_NUDGE −120 |
| 21 Nov | Overshoot pushed the CORE | Speed into the bar | Slow approach (0.20/0.18/2/80) |
| 21 Nov | Payload weight → C1 stall | Heavier robot | Weight removed |
| 21 Nov | `followToJunction(RIGHT, 2)` stopped at P2 | Extra junction counted | **pastCorner** (#29) |
| 21 Nov | P1–P4 + park **worked**, about 50 s spare | — | Committed `0dc5ad3` |
| Event | Fail at "to P2", 38% battery, not calibrated; then P2 missed | Battery and calibration (likely) | Full charge + calibration → **full run worked** |
| Event | New servo angles; slow approach 0.15 stalled | — | Angles kept; slow approach reverted |
| Event | Left side added (#58–86); two practice runs: turn timeout | Unknown (no screen photo) | — |
| 22 Nov | Committed as **`f58638d` "winning version"** at SPEED_SCALE 0.8 | — | — |

---

## 11. Not verified / open questions
- **Where the two event turn timeouts happened.** No screen photo, so the step is unknown.
- **The distance from the sensor bar to the gripper jaws.** It's needed to compute `PICK_NUDGE_MS` from the end-bar measurements.
- **The match time limit.** With it, a "skip to PARK after X seconds" cutoff could protect the 30 park points.
- **The real reverse speed at 0.20.** The 5 cm per 120 ms is an estimate.
