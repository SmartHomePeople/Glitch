# Engineering Portfolio — Every Decision
**GLITCHED · Team 190 · Robot "Pixel" · NRL 2026 HYPERDRIVE**

Each decision is written as **Goal → Problem → Fix → Result**.
"Not yet run" means we haven't tested it on the robot yet.

---

## A. How we work

### 1. A bench program, "Line Bench"
- **Goal:** find out exactly which step of the autonomous fails.
- **Problem:** a full run has 90 steps. When it failed, we couldn't tell which step was unreliable, and every full run used up a test.
- **Fix:** a test program where each controller button runs one line-following step: follow to junction, turn left/right, follow to end bar, U-turn, mark, retrace, park. It uses exactly the same tuning as the autonomous. Following the NRL programming guide, we repeat one step 3–5 times from the same spot.
- **Result:** every major fix we made (short turns, sensor height, Drop overshoot) was found on Line Bench, not in full runs.

### 2. No wheel encoders in the autonomous
- **Goal:** keep the autonomous simple and dependable.
- **Problem:** distances still have to be driven (turn roll, park, back-up).
- **Fix:** every distance is driven as speed × time. Encoders are used only in a separate test program (Min Drive).
- **Result:** the autonomous works without encoders. The catch is that every timed distance must be re-checked when the speed changes (see 11, 35, 39).

### 3. One tuning file shared by the bench and the autonomous
- **Goal:** what works on the bench must work in the real run.
- **Problem:** with separate copies of the values, the bench could be testing different numbers from the autonomous.
- **Fix:** all line-following values live in one file, `GlitchTuning.h`, used by both programs.
- **Result:** a value tuned on Line Bench is the value the autonomous runs with.

### 4. The Hub screen as our debugger
- **Goal:** know why a run failed.
- **Problem:** we can't connect a laptop during a run, and the screen shows only 8 lines.
- **Fix:** every program shows the most useful 8 lines: step name, fault, junction/corner/recovery counts, sensor mask, turn degrees, grid heading, last junction and time.
- **Result:** a photo of the screen tells us the failed step and its cause. Two event failures still have no known cause because no photo was taken.

### 5. A step table plus a "referee" loop
- **Goal:** an autonomous that is easy to extend and can recover from faults.
- **Problem:** one long chain of commands can't react to a fault halfway through.
- **Fix:** the route is a table of steps. The main loop starts each step, watches for faults, and decides: carry on, recover, or stop and show the fault.
- **Result:** adding the top side and the left side was mostly copying rows. Recoveries can retry just the failed step.

### 6. Commit a working version before every big change
- **Goal:** never lose a version that worked.
- **Problem:** changes made under time pressure can break a working robot.
- **Fix:** commits named after what works on the robot:
  - "P1D1 then Park works"
  - "Version: works"
  - "winning version"
  - "125mm wheels"
  - "minDrive and speed tuning"
- **Result:** at the event, going back to the last working version got us a full run (see 23).

### 7. Check every SDK call against the headers or manual
- **Goal:** no wasted test runs.
- **Problem:** a guessed function or a wrong hardware value fails only on the robot.
- **Fix:** every function, setting and pin name is checked in the SDK files before use.
- **Result:** no failures caused by wrong or invented SDK calls.

### 8. INIT moves nothing (rule R8.11)
- **Goal:** follow the competition rules.
- **Problem:** servos normally jump to a start angle when switched on.
- **Fix:** each servo's start angle is the pose it's put in by hand before INIT, and it holds that pose. Motors start stopped.
- **Result:** nothing moves at INIT, in every program.

---

## B. Autonomous, before and at the event (19–22 Nov)

### 9. Measure the motor power floor ("Min Drive" test)
- **Goal:** slow moves that don't stall.
- **Problem:** below a certain power, the motors buzz but the wheels don't turn.
- **Fix:** a test that raises the power 1 step at a time and uses the encoders to detect real movement, driving straight and pivoting both ways. The software floor (`minDrive`) is set to the highest reading + 3.
- **Result:** 34 left / 32 right (19 Nov). No rule R5.3 problem, since the motors weren't modified.

### 10. "Start to Park" as a safety run
- **Goal:** guaranteed park points.
- **Problem:** the full terminal routine was not ready yet.
- **Fix:** a simple program: leave START, follow the whole loop (corners turn automatically), park.
- **Result:** parked reliably (20 Nov).

### 11. Turn-timeout recovery
- **Goal:** don't lose the run when a corner turn misses.
- **Problem:** TURN_TIMEOUT at C1 and C2. The spin stopped just short of the new line.
- **Fix:** on a turn timeout, pivot toward where the line was last seen, then carry on, a limited number of times.
- **Result:** Start to Park completed. The same recovery is in the main autonomous.

### 12. Keep the SDK's spin speeds, and add a backwards check
- **Goal:** reliable turns.
- **Problem:** we lowered the spin speeds to 0.36 / 0.24, and at C4 the robot turned back the way it came.
- **Fix:** returned to the SDK's spin speeds (0.45 / 0.30). After any recovery, if the robot faces within 50° of backwards, it U-turns and tries again.
- **Result:** no more backwards turns. Lesson: a spin that's too slow is worse than one that's too fast.

### 13. Slow everything by 20%, keeping the same distances
- **Goal:** more reliable line following.
- **Problem:** if we lowered only the speed, every timed distance would come up short.
- **Fix:** `SPEED_SCALE` = 0.8 multiplies every driving speed, and every timed distance is divided by the same number. Slower × longer = the same distance.
- **Result:** the robot ran the full right side and top side reliably at 0.8.

### 14. Use the SDK's route memory for terminals
- **Goal:** go into a terminal and come back out onto the main line.
- **Problem:** after a drop at D1, the robot couldn't find the turn back (NO BRANCH). Our own attempts failed:
  - follow + turn
  - clearing memory before every follow
  - a custom end-bar stop
- **Fix:** the NRL programming guide's pattern: mark the junction, turn in, follow to the end bar, pick/drop, U-turn, retrace to the mark, turn on.
- **Result:** P1 → D1 → park worked (20 Nov), then the whole right side (21 Nov).

### 15. Fallbacks for misread junctions
- **Goal:** finish the run even when a junction is misread.
- **Problem:** WRONG JUNCTION and NO BRANCH faults on the way back from terminals. An extra "phantom" junction was being recorded.
- **Fix:** three fallbacks, each counted on screen:
  - **T:** accept arrival on a real T
  - **P:** follow on past a phantom
  - **W:** do the P2 move by hand
- **Result:** runs completed. We kept looking for the real cause (see 16).

### 16. Longer roll before turning into a terminal (root cause fix)
- **Goal:** stop phantom junctions at the source.
- **Problem:** Line Bench showed turns into P2 of only 44° and 72°. The robot sat diagonal over the main line, and the next step counted that as a junction.
- **Fix:** a longer roll before left/right turns into terminals only (`TURN_PIVOT_MS` 100). Corners kept their value because they already worked.
- **Result:** turns 75–81°, route memory correct, bench clean. The fallbacks stayed only as a safety net.

### 17. Slow approach into Pick-Up end bars
- **Goal:** stop at the end bar without pushing the core (placed 1 inch past it).
- **Problem:** the robot crosses the bar, confirms the line has ended, then brakes, so it stops past the bar.
- **Fix:** into Pick-Ups only: slower (0.20, 0.18 across the bar), fewer confirm checks, full brake pulse.
- **Result:** less overshoot; the core was picked.

### 18. Back up before picking
- **Goal:** the gripper lands around the core, not on it.
- **Problem:** even with the slow approach, the core was too close to the robot when the arm came down.
- **Fix:** reverse 120 ms before lowering the arm.
- **Result:** cores picked on the right side and top side.

### 19. Remove the payload weight
- **Goal:** get round corner C1.
- **Problem:** with the payload weight on, the robot stalled at C1.
- **Fix:** removed the weight.
- **Result:** C1 passed.

### 20. "Past the corner" step instead of counting junctions
- **Goal:** reach P3 after the C2 corner.
- **Problem:** "follow to the 2nd right junction" stopped at P2. An extra junction had been counted.
- **Fix:** a step that follows until one corner is fully turned, then takes the first right.
- **Result:** P3 reached correctly; the same step was reused for the left side.

### 21. An on/off switch for the mechanism
- **Goal:** separate arm problems from driving problems.
- **Problem:** the first run with the arm gave a WRONG JUNCTION. The same route without the arm ran clean.
- **Fix:** `USE_MECHANISM` true/false. With false, pick and drop are just a pause.
- **Result:** showed the driving was at fault (the short turns, see 16), not the arm.

### 22. Charge fully and calibrate on the event field
- **Goal:** a full run at the event.
- **Problem:** a run failed at "to P2" with the battery at 38% and the sensors not calibrated for that field.
- **Fix:** full charge, then calibrate the line sensors on the event field (white, then black).
- **Result:** the full run worked.

### 23. Revert to the last working version at the event
- **Goal:** a dependable run, with no time to debug.
- **Problem:** a run went into a Drop terminal and tried to pick there.
- **Fix:** went back to the committed version that had worked at home.
- **Result:** it worked.

### 24. Re-measure servo angles on the event robot
- **Goal:** the gripper and arm reach the core correctly.
- **Problem:** the old angles didn't match the mechanism.
- **Fix:** measured full up, full down, open, holding and closed with the Servo Test, and put them in the code.
- **Result:** pick and drop worked with the new angles.

### 25. Reject the even-slower approach
- **Goal:** less pushing of the core.
- **Problem:** at 0.15 / 0.14 the robot stalled inside P1.
- **Fix:** reverted to 0.20 / 0.18.
- **Result:** no stalls. Lesson: there's a floor below which the robot doesn't move.

### 26. Add the left side by copying, then checking
- **Goal:** visit all six Pick-Ups (P5, D3, P6, D3 added).
- **Problem:** limited time at the event, and every mistake costs a run.
- **Fix:** copied the top-side steps and checked that the extra "past the corner" step came with them.
- **Result:** two practice runs ended in TURN_TIMEOUT, cause unknown (no screen photo). Committed as "winning version".

---

## C. Driver control and the mechanism

### 27. Payload release on one button
- **Goal:** release the payload quickly during driver control.
- **Problem:** no control for the payload servo.
- **Fix:** D-pad DOWN toggles between two measured angles (now 80 onboard / 0 released).
- **Result:** works; the angles were re-measured several times as the mechanism changed.

### 28. Emergency stop
- **Goal:** stop the robot instantly if something goes wrong.
- **Problem:** releasing the sticks doesn't stop it immediately.
- **Fix:** D-pad UP freezes the robot: motors stop instantly, arm and gripper hold. Press again to release.
- **Result:** in the driver program.

### 29. Protect the servos, and make them faster
- **Goal:** stop losing servos (two died), while getting quicker arm and gripper moves.
- **Problem (suspected causes, not confirmed):**
  - stall current from holding against a core or hard stop
  - no voltage regulator for the servos
  - shock loads on the gears
  - commands past the mechanical range
- **Fix:**
  - all angles kept inside measured limits
  - the empty gripper closes only to the core-holding angle, so it never squeezes shut
  - speed raised step by step (arm 240°/s, gripper and payload 500°/s)
- **Result:** in use. Whether it prevents servo deaths isn't known yet.

### 30. Arm lower limit 125
- **Goal:** the arm reaches the floor on the new wheels.
- **Problem:** bigger wheels raise the chassis about 15 mm.
- **Fix:** arm "full down" 120 → 125.
- **Result:** set in driver control and the autonomous. Picking a core at 125 in the autonomous isn't confirmed yet.

### 31. Write down how the code works
- **Goal:** anyone on the team can understand and re-tune the code.
- **Problem:** the knowledge was spread across many test sessions.
- **Fix:** a written guide and a 26-minute narrated video covering every principle, every tuned value, and what to re-check when hardware changes.
- **Result:** `docs/Autonomous_Code_Explained.md` and the video.

---

## D. Changing to 125 mm wheels (Dec)

### 32. Predict the effects before swapping
- **Goal:** a planned change, not a surprise.
- **Problem:** bigger wheels change speed, momentum, height and push at the floor.
- **Fix:** before swapping, listed the expected effects and a re-measure order:
  1. sensor height
  2. sensor calibration
  3. motor floor
  4. ground speed
  5. turn rolls
  6. end-bar stops
  7. park
- **Result:** every problem that came up was on the list.

### 33. Gentle start and stop in driver control
- **Goal:** the robot shouldn't lift when starting or stopping.
- **Problem:** on the new wheels the robot jerked hard and the front lifted. The SDK's drive ramp uses the same fast rate for speeding up and slowing down.
- **Fix:**
  - our own limiter, with separate speed-up and slow-down rates for driving and turning in each mode
  - a reversal slows to zero first
  - NORMAL top speed 75% → 85%
  - stick deadband 0.05 → 0.08
  - the emergency stop stays instant
- **Result:** in use.

### 34. Scale timed distances for the wheel size
- **Goal:** the autonomous covers the same distances on bigger wheels.
- **Problem:** the same motor command now moves the robot about 1.32× further.
- **Fix:** kept the motor commands the same and multiplied every timed distance by 95/125 = 0.76. Slowing the motors instead would have pushed them toward the stall floor.
- **Result:** P1, D1, P2 and back to D1 worked; the second turn into D1 failed. Committed as "125mm wheels".

### 35. Slow approach into Drop end bars too
- **Goal:** don't push the core already dropped at D1.
- **Problem:** on Line Bench, following to the Drop end bar climbed onto the core, and the U-turn then kicked it.
- **Fix:** Drops use the same slow approach as Pick-Ups.
- **Result:** much less pushing, but it still pushes a little. **Still open.**

### 36. Tune the terminal-turn roll with the sensor mask
- **Goal:** after turning into D1, the line sits centred under the sensors (`...##...`).
- **Problem:** the robot ended parallel to the line but beside it (`.......#`): it had rolled too far before spinning.
- **Fix:** roll 76 → 56 → 46 ms, reading the mask and turn degrees each time.
- **Result:** the line moved toward the centre at each step. At 46 the turns became short and inconsistent (83–86°), which pointed to another cause (see 37).

### 37. Lower the line sensor and recalibrate
- **Goal:** clean, consistent line readings.
- **Problem:** bigger wheels lifted the sensor, giving a wide, blurry line (`...#####`) and inconsistent turns. The SDK says readings depend on ride height.
- **Fix:** we fixed it at the source instead of changing more code. Lowered the sensor mount (level, clear of the tape) and recalibrated, white then black, on the LINE TEST screen.
- **Result:** "seems to be working well" on Line Bench.

### 38. Slow the line driving by another 10%
- **Goal:** fewer mistakes; the robot still felt faster than before the wheel change.
- **Problem:** a run failed with WRONG JUNCTION on the way back from P1.
- **Fix:**
  - `SPEED_SCALE` 0.8 → 0.72, with every timed distance stretched to stay the same
  - fast part of each spin 0.45 → 0.40; line search 0.35 → 0.32
  - not lower, because junction crossing is now 0.18, the slowest speed seen to move the robot on these wheels
  - the slow end of each spin and the brake stay at 0.30
- **Result:** "doing really well, except it messes up just sometimes". The wrong-junction cause is not pinpointed yet.

### 39. Slower U-turns only
- **Goal:** a calmer 180° turn at each end bar.
- **Problem:** the U-turn still looked fast, and the SDK has no separate U-turn speed.
- **Fix:** lower the spin speed only during U-turns (0.40 → 0.32), with a longer time limit to match. Left/right turns and corners are unchanged.
- **Result:** not yet confirmed on the robot.

### 40. Re-measure the motor floor (encoders in the test only)
- **Goal:** the true floor for the new wheels, instead of guessing.
- **Problem:** we expected bigger wheels to need more power to start.
- **Fix:** re-ran Min Drive with the encoders, 3 rounds each of straight, pivot left and pivot right, at 11.6 V.
- **Result:** highest left 27, right 26, so the new floor is **30 / 29** (was 34 / 32). It went **down**, not up, which shows why we measure. Set in every program.

### 41. Motor floor in driver control
- **Goal:** fine control with small stick movements.
- **Problem:** a gentle push didn't move the robot at all, because the driver program had no motor floor.
- **Fix:** added the measured floor (30 / 29), so any push past the deadband starts just above it.
- **Result:** not yet driven.

### 42. Re-tune the turn roll after the floor change
- **Goal:** terminal turns back inside 80–100°.
- **Problem:** after the floor change, turns measured 79°, 78° and 75°. Two were centred and square; one was a bit short. The lower floor gives a few % less power.
- **Fix:** roll 51 → 53 ms, about +4%, the same as the power lost.
- **Result:** not yet run. Committed with the other changes as "minDrive and speed tuning".

---

## E. Still open
1. The core is still pushed a little at Drop end bars. Options: back up after the drop, or cross the bar slower (0.16).
2. The ideal stopping point for pick and drop. Needs the distance from the sensor bar to the gripper jaws.
3. The occasional wrong junction on the way back from a terminal. Needs a screen photo.
4. The new gripper servo's fully-closed angle.
5. The park distance on the new wheels.
