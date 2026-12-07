# Engineering Portfolio — Problems, Decisions and Solutions
**GLITCHED · Team 190 · Robot "Pixel" · NRL 2026 HYPERDRIVE**

How to read each entry:
- **Problem:** what went wrong, or what we needed.
- **Evidence:** what we saw on the robot or the Hub screen.
- **Cause:** confirmed, or marked *suspected*.
- **Decision:** what we chose to do, and why.
- **Result:** what happened when we ran it. "Not yet run" means exactly that.

---

## Part 1 — How we work (decisions that shaped everything)

| # | Decision | Why |
|---|---|---|
| D1 | **Test one step at a time on a bench program ("Line Bench")** before running the whole autonomous | A full run can fail in 90 different steps. One button = one step shows exactly which step is not repeatable (NRL programming guide: "find the first step that isn't repeatable") |
| D2 | **No wheel encoders in the autonomous code**. Distances are driven as speed × time | Team rule. Encoders are used only in a test program (Min Drive) |
| D3 | **Fix the root cause on the bench; keep the fallback code as a seatbelt** | Fallbacks hide problems. When we found a root cause (short turns), we fixed that instead of adding more fallbacks |
| D4 | **INIT must not move anything (rule R8.11).** Every servo starts at the pose it is already in, set by hand before INIT | Competition rule |
| D5 | **No motor modification (rule R5.3).** Motor power floors are set in software (`minDrive`), never by changing the motors | Competition rule |
| D6 | **The Hub screen is our only debugger (8 lines).** Every OpMode shows step, fault, counts, sensor mask, turn degrees and grid heading | We can't plug in a laptop during a run. A photo of the screen tells us which step failed and why |
| D7 | **Every SDK call is checked against the SDK headers or manual.** Nothing is guessed | Guessed functions or hardware specs waste limited test runs |
| D8 | **Commit a working version before every big change** ("Version: works", "winning version", "125mm wheels") | We can always go back to the last version that worked on the robot. At the event, this saved us |
| D9 | **Measure, don't guess.** Motor floor, servo angles, sensor height and terminal distances are all measured | Values that depend on the physical robot change when the robot changes |
| D10 | **Use the SDK's terminal pattern:** junction → mark → turn in → follow to end bar → pick/drop → U-turn → retrace to mark → turn on | Our own versions failed (see 1.5). The NRL programming guide's pattern worked first time |

---

## Part 2 — Autonomous, before and at the event (19–22 Nov)

### 2.1 Motor power floor
- **Problem:** below a certain power the motors buzz but the wheels don't turn, so slow moves stall.
- **Decision:** built a "Min Drive" test that ramps the power up by 1 step at a time and uses the encoders to detect when each side really moves. Tested straight and both pivots.
- **Result (19 Nov):** left needed 31, right 29 (pivot was the hardest). We set `minDrive` = highest + 3 → **34 / 32**.

### 2.2 Corner turns timing out (Start to Park)
- **Evidence:** TURN_TIMEOUT at C1 and C2 on runs 1–2 (20 Nov).
- **Cause:** the spin stopped just short of the new line.
- **Decision:** a recovery: on a turn timeout, search for the line (pivot toward where it was last seen) and carry on, at most a few times.
- **Result:** "Start to Park" parked reliably (20 Nov). This became our safety run.

### 2.3 Slower spins made the robot turn backwards
- **Evidence:** TerminalTests run 1 with spin speeds lowered to 0.36 / 0.24: at C4 the robot turned back the way it came.
- **Cause:** the slow spin stopped short, and the search recovery then found the old line.
- **Decision:** kept the SDK's spin speeds (0.45 / 0.30). Added a check: if after a recovery the robot faces within 50° of backwards, it U-turns and tries again.
- **Lesson:** a spin that's too slow is worse than a spin that's too fast.

### 2.4 Overall speed
- **Decision:** `SPEED_SCALE` = 0.8, i.e. 20% slower driving for reliability. Every timed distance is divided by the same number, so slower speed × longer time = the **same distance**.
- **Why:** if we had changed only the speed, every timed move (park, pick back-up, turn roll) would have come up short.

### 2.5 Coming back out of a terminal failed (NO BRANCH)
- **Evidence:** the "Six Cores" and "Forward" programs: after a drop at D1, the robot couldn't find the turn back onto the main line.
- **What failed:**
  - a plain "follow + turn"
  - clearing route memory before every follow (made it worse)
  - our own end-bar stop with a hard brake (broke the U-turns)
- **Decision:** switched to the SDK's route memory (`markHere` / `retraceTo`) from the NRL programming guide, sections 5.5 / 7.1.
- **Result:** P1 → D1 → park worked (20 Nov), then the whole right side (21 Nov).

### 2.6 Wrong junctions and phantom junctions
- **Evidence:**
  - "back to D1" stopped with WRONG JUNCTION `LR- d3`
  - after a U-turn, NO BRANCH `-RS d2`
  - "P2>D1" stopped with WRONG JUNCTION on the P2 T
- **Cause (first guess):** an extra "phantom" junction was being recorded on the way in.
- **Decision:** three fallbacks, each shown on screen as a counter:
  - **T:** arrived on a real T but memory was off by one, so accept it.
  - **P:** stopped on a phantom inside the terminal, so follow on to the real T.
  - **W:** misread the P2 T, so do the move by hand.

### 2.7 ROOT CAUSE found on the bench: short turns into terminals
- **Evidence (Line Bench, 21 Nov):** turns into P2 measured only 44° and 72° (good is 80–100). The robot sat diagonal over the main line, and the next step counted that as a junction (route depth 4 instead of 3).
- **Decision:** a longer roll before left/right turns into terminals only (`TURN_PIVOT_MS` 100). Corners kept their own value because corners already worked.
- **Result:** turns 75–81°, route depth correct, bench clean. This fixed the cause of 2.6. The fallbacks stayed as a seatbelt.

### 2.8 Robot pushing the core at Pick-Ups
- **Evidence:** the robot always stopped a little past the end bar and pushed the core (placed 1 inch past the bar).
- **Cause:** the SDK's end-of-line detection crosses the bar, confirms the line has ended, and only then brakes.
- **Decisions:**
  - a **slow approach** into Pick-Ups only (0.20 follow, 0.18 crossing the bar, fewer confirm ticks, full brake pulse)
  - a **back-up** of 120 ms before the arm comes down
- **Measured at the event:** end bar 25 mm thick; gap to the core about 25 mm.
- **Tried and rejected:** slow approach at 0.15 / 0.14. The robot stalled inside P1, so we reverted.

### 2.9 Other problems before the event
- **Heavy payload stalled the robot at C1.** We removed the weight.
- **"Follow to the 2nd right junction" stopped at P2.** It counted an extra junction. We replaced it with "follow until one corner is turned, then take the first right" (`pastCorner`).
- **First run with the arm moving gave a WRONG JUNCTION at P2>D1; the same route without the arm ran clean.** We added an on/off switch for the mechanism (`USE_MECHANISM`) to separate the two problems. The real cause was the short turns (2.7).

### 2.10 At the event
- **Fail at "to P2".** The battery was at 38% and the line sensors weren't calibrated on that field. **Decision:** full charge, then calibrate on the event field (white, then black). **Result:** the full run worked.
- **A run went into a Drop terminal and tried to pick there.** **Decision:** we reverted to the last committed version that worked, rather than debugging on the spot. It worked.
- **Gripper and arm re-measured on the event robot.** New angles went into the code.
- **Left side added (P5, D3, P6, D3).** We copied the top side and checked that the extra "past corner" step was copied too. Two practice runs gave TURN_TIMEOUT, cause unknown. **Lesson:** always photograph the screen when a run fails. Without it we can't find the step.
- **Committed as "winning version"** (`f58638d`).

---

## Part 3 — Driver control (TELEOP "Basic") and the mechanism

### 3.1 Payload servo
- **Need:** release the payload with one button.
- **Decision:** D-pad DOWN toggles the payload servo between two measured angles. The angles were re-measured several times; now 80 onboard / 0 released.

### 3.2 Emergency stop
- **Decision:** D-pad UP freezes the robot. Motors stop instantly; arm and gripper stay where they are. Press again to release.

### 3.3 Two servos died
- **Suspected causes (not confirmed):**
  1. **Stall:** the servo holds its position all the time. Pushing against a core or a hard stop draws stall current.
  2. **Voltage:** the servos run straight off the battery rail with no regulator.
  3. **Shock loads** on the gears.
  4. **Commanding past the servo's mechanical range.**
- **Decisions:**
  - commanded angles kept inside measured limits
  - autonomous "gripper closed, empty" set to the core-holding angle, so the jaws never squeeze shut against each other
  - servo speed raised carefully (arm 240°/s, gripper and payload 500°/s) after asking where the strain limit is

### 3.4 Arm lower limit
- **Decision:** the arm's "full down" changed from 120 to **125** for the 125 mm wheels, because the chassis now sits about 15 mm higher.

### 3.5 Documentation
- **Decision:** wrote a full guide to the autonomous code (`docs/Autonomous_Code_Explained.md`) and a 26-minute narrated video. Both cover every principle, every tuned value, and what to re-check when hardware changes.

---

## Part 4 — Changing to 125 mm wheels (Dec)

### 4.1 Planning before the change
- **Decision:** before swapping, we listed what the bigger wheels would change:
  - about 1.32× faster and more momentum
  - about 15 mm higher chassis
  - less push at the floor
  - every timed distance coming out longer

  We also listed what to re-measure, in order: sensor height, sensor calibration, motor floor, ground speed, turn rolls, end-bar stops, park.

### 4.2 Robot lifted when starting and stopping (TELEOP)
- **Evidence:** on the new wheels the robot jerked hard and the front lifted when stopping, and also when accelerating.
- **Cause:**
  - the SDK's drive ramp is the same rate for speeding up and slowing down, and stops very fast
  - bigger wheels mean more momentum and a higher axle
  - the stick springing back past centre briefly asks for reverse
- **Decision:** our own limiter in `Basic.cpp`:
  - separate speed-up and slow-down rates for driving and for turning, per mode
  - on a reversal, slow to zero first
  - NORMAL top speed 75% → 85%
  - stick deadband 0.05 → 0.08
  - the emergency stop stays instant

### 4.3 Updating the autonomous for the wheels
- **Decision ("option B"):** keep the motor commands the same and multiply every timed distance by 95/125 = **0.76**. Slowing the motors down instead would have pushed them closer to their stall floor.
- **Committed** as "125mm wheels" (`aafd870`).
- **Result:** P1, D1, P2 and back to D1 worked. It failed at the turn into D1 on the second visit.

### 4.4 Pinpointing the failure on Line Bench
- **Evidence:**
  - D-pad UP (follow to end bar) climbed onto the core
  - D-pad DOWN (U-turn) then kicked it
  - D-pad RIGHT into D1 left the line under the right-most sensor (`.......#`), so the robot was parallel to the line but beside it
- **Decision 1:** Drops also use the slow approach (before, only Pick-Ups did). **Result:** it still pushes the core a little. **Still open.**
- **Decision 2:** tune the roll before the terminal turn using the sensor mask on screen. Target: line centred (`...##...`).

  | Roll | Mask | Turn deg |
  |---|---|---|
  | 76 ms | `.......#` | — |
  | 56 ms | `......##` / `.....###` | 92.8° |
  | 46 ms | more centred | 83–86°, inconsistent |

### 4.5 Line sensor sitting too high
- **Evidence:** wide, blurry line readings (`...#####`), and turns that never landed consistently.
- **Cause:** the bigger wheels raised the chassis, and the sensor with it. The SDK says readings depend on ride height and to recalibrate whenever mounting height changes.
- **Decision:** we fixed it at the source instead of changing more code. We lowered the sensor mount, kept it level and clear of the tape, and recalibrated (white, then black) on the LINE TEST screen.
- **Result:** "seems to be working well" on Line Bench.

### 4.6 Robot still too fast; wrong junction on the way back from P1
- **Evidence:** "FAIL back to P1, wrong junction, J3 C1". The team also felt the robot was still faster than before.
- **Decision:** `SPEED_SCALE` 0.8 → **0.72** for all line driving, with every timed distance stretched to stay the same. The fast part of every spin went 0.45 → 0.40, and the line search 0.35 → 0.32.
- **Why 0.72 and not lower:** at 0.72, junction crossing is 0.18, the lowest speed we had seen move the robot on the new wheels.
- **Kept:** the slow end of each spin (0.30, since 0.24 had failed) and the brake (0.30, since lower brakes less).
- **Result:** "it was doing really well, except it messes up just sometimes". The wrong-junction cause is not yet pinpointed: we need a photo of the full screen at the next failure.

### 4.7 U-turns too fast
- **Evidence:** the 180° turn at each end bar still looked fast.
- **Decision:** the SDK has no separate U-turn speed, so we lower the spin speed only during U-turns: 0.40 → **0.32**. The time limit is stretched to match. Left/right turns and corners are unchanged.
- **Result:** not yet confirmed on the robot.

### 4.8 Re-measuring the motor floor for the new wheels
- **Decision:** re-ran the Min Drive test (encoders used only in this test program), 3 rounds each of straight, pivot left and pivot right, at 11.6 V.
- **Result:**

  | Side | Highest reading | New `minDrive` | Old `minDrive` |
  |---|---|---|---|
  | Left | 27 | **30** | 34 |
  | Right | 26 | **29** | 32 |

  The floor did **not** go up with bigger wheels; it went slightly down. We had expected it to rise, which is why we measured instead of guessing. Set in every OpMode.
- **What it tells us:** our slowest line speed (0.18) is well above the floor, so there is room to slow things further if needed.

### 4.9 Driver control: small stick movements did nothing
- **Evidence:** a gentle push on the stick didn't move the robot, which made fine control hard.
- **Cause:** the driver program had never set a motor floor. A small push gave less power than the 26–27 the motors need.
- **Decision:** added the measured `minDrive` (30 / 29) to the driver program, so any push past the deadband starts just above the floor and the robot creeps.

### 4.10 Turns a little short after the motor-floor change
- **Evidence (Line Bench):**

  | Try | Turn deg | Grid deg | Result |
  |---|---|---|---|
  | 1 | 79 | 86.1 | square, centred |
  | 2 | 78 | 89.6 | square, centred |
  | 3 | 75 | 83.1 | a bit short of centre |

- **Cause (suspected):** the lower `minDrive` gives a few % less power at the roll speed, so the roll before the turn is a little shorter.
- **Decision:** roll 51 → **53 ms**, about +4%, the same as the power lost.
- **Result:** not yet run.

---

## Part 5 — Still open

- **The core is still pushed a little at Drop end bars.** Options:
  - back up after the drop, before the U-turn
  - cross the bar slower (0.16), now that the motor floor is known to be low enough
- **Stopping point for pick-up and drop.** Needs the distance from the sensor bar to the gripper jaws (arm down).
- **The occasional wrong junction on the way back from a terminal.** Needs a photo of the full screen (`step`, `fault`, `last`, `mask`) at the next failure.
- **The new gripper servo's fully-closed angle** is not measured yet.
- **Park distance on the new wheels** (422 ms) is not yet checked.

---

## Part 6 — Lessons learned

1. **Find the first step that isn't repeatable, on a bench.** Every big fix (short turns, sensor height) came from Line Bench, not from full runs.
2. **Hardware changes ripple into the software.** New wheels changed speed, momentum, sensor height and motor floor. We wrote the list of effects *before* swapping.
3. **Time-based moves depend on speed.** Whenever speed changes, every timed distance must change with it.
4. **Measure, don't assume.** We expected the motor floor to go up with bigger wheels; it went down.
5. **Fix causes at the source.** Lowering the sensor beat another round of code changes.
6. **Keep a working version committed.** At the event, reverting to the last working version got us a full run.
7. **Photograph the screen on every failure.** Two event failures still have no known cause because we have no photo.
8. **Calibrate on every new field, with a charged battery.**
