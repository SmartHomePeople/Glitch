// ============================================================
//  GlitchTuning.h — shared line-following tuning (GLITCHED, Team 190)
//  Used by "TerminalTests" (AUTO) and "Line Bench" (TELEOP), so the bench
//  tests exactly the speeds and timings the AUTO runs with.
//  Change numbers HERE, not in the OpMode files.
// ============================================================
#pragma once
#include "NRL.h"

namespace glitch {

// ── Overall speed ─────────────────────────────────────────────────────────
// 7 Dec, 125 mm wheels: "still going faster than before on the lines, reduce
// overall speed for everything" -> 0.8 to 0.72. Floor: junctionSpeed becomes
// 0.25 x 0.72 = 0.18, the slow approach's bar-crossing speed, which DID move
// the robot on these wheels (Line Bench, 6-7 Dec). 0.15 stalled on the old
// wheels, so don't go lower than 0.72 without a Min Drive check.
// Timed distances below are divided by SPEED_SCALE, so they stay the same distance.
inline constexpr float SPEED_SCALE = 0.72f;  // was 0.8 (20 Nov: "reduce the overall speed")

// ── Wheel size ────────────────────────────────────────────────────────────
// 6 Dec: wheels changed from ~95 mm to 125 mm. Same motor command = about
// 125/95 = 1.32x the ground speed, so every timed DISTANCE ("drive for X ms")
// is multiplied by 95/125 = 0.76 to cover the same ground ("option B": motor
// commands unchanged, so nothing moves closer to the motor floor).
// ESTIMATE from geometry, not measured: the real speed-up is likely a bit
// less than 1.32 (the motors slow under the extra load). Replace with the
// measured ratio once the 1 m times are in: new time / old time.
// NOT scaled: speeds, timeouts and safety limits (longer is safe), tick
// counts, brakeMs (more momentum now: bench it), kP/kD.
inline constexpr float WHEEL_SCALE = 95.0f / 125.0f;   // 0.76
inline constexpr uint16_t wheelMs(float v) { return (uint16_t)(v * WHEEL_SCALE + 0.5f); }

// ── Park ──────────────────────────────────────────────────────────────────
// Park: followToBox() brakes with the sensor bar just inside the PARK square;
// then the SDK's park(ms) drives straight on at tuning.parkSpeed for PARK_MS
// and stops. NO ENCODERS (20 Nov).
// Programming guide 4.2: park(ms) "start small (300-500) — about 250 mm takes
// the robot to the middle of a 500 mm box" (at the default parkSpeed 0.25).
// So 400 ms at 0.25; here at SPEED_SCALE: slower speed, longer time, same
// distance. Tune on the mat: all drive wheels must be on the black square ->
// wheels short of the box: raise PARK_MS; robot past it: lower.
inline constexpr float    PARK_SPEED      = 0.25f * SPEED_SCALE;
inline constexpr uint16_t PARK_MS          = wheelMs(400 / SPEED_SCALE);   // 556 -> 422 (125 mm wheels)

// ── Line-following tuning ──────────────────────────────────────────────────
// The SDK defaults ARE the Start to Park values (0.35 / 0.25 / 60 ms / 0.25 /
// 0.45 / 0.30). Here they are scaled by SPEED_SCALE.
inline uint16_t slowerMs(uint16_t v) { return (uint16_t)(v / SPEED_SCALE + 0.5f); }
inline uint16_t shorterMs(uint16_t v) { return (uint16_t)(v * SPEED_SCALE + 0.5f); }

// ── Corner roll (13 Dec) ──────────────────────────────────────────────────
// The SDK turns CORNERS by itself while following: brake, roll forward
// pivotMs, spin. Corners used testTuning()'s 63 ms, set BEFORE the line sensor
// moved 2.6 cm forward (12 Dec). Team, 13 Dec: terminals fine, but "the turns
// on the main track don't work properly, and the bot spins onto some other
// path" + FAIL "past P2, C2" NO BRANCH = corners spinning too early, the same
// problem the junction turns had (53 -> 200 ms, TURN_PIVOT_MS). Before the
// move the two rolls were close (corner 63, junction 53), so corners now use
// the junction value too. ESTIMATE, not yet run. Corners turn short / catch
// another line -> raise; robot ends past the corner / over-turns -> lower.
inline constexpr uint16_t CORNER_PIVOT_MS = 200;   // was 63 (wheelMs(slowerMs(60)))

inline LineTuning testTuning() {
    LineTuning t;                              // SDK defaults
    const float k = SPEED_SCALE;

    // Speeds
    t.followSpeed   *= k;   // 0.35 -> 0.252
    t.junctionSpeed *= k;   // 0.25 -> 0.18
    t.pivotSpeed    *= k;   // 0.25 -> 0.18
    // Turn / spin / search speeds are NOT scaled by SPEED_SCALE (Start to Park
    // values: 0.45, 0.30, 0.35). Run 1 of TerminalTests (20 Nov) at 0.36 / 0.24:
    // at C4 the robot turned back the way it came. Slow spins stop short of the
    // line (seen at C1/C2 in Start to Park too), the turn times out, and the
    // search can catch the old line. See the direction check in loop().
    // 7 Dec, 125 mm wheels ("reduce everything"): the FAST spin and the search
    // lowered 10%. Both stay well above 0.30. turnSlowSpeed stays 0.30 (0.24
    // failed, above) and brakeSpeed stays 0.30 (it is a brake: lower = stops less).
    t.turnSpeed     = 0.40f;   // was 0.45 (SDK default)
    t.searchSpeed   = 0.32f;   // was 0.35 (SDK default)
    t.startSpeed    *= k;   // 0.35 -> 0.252 (leaving the START box)
    t.parkSpeed     = PARK_SPEED;   // park(ms) speed (SDK 0.25 x SPEED_SCALE)

    // Distances driven "for X ms" — same distance at the lower speed, then
    // x0.76 for the 125 mm wheels (see WHEEL_SCALE).
    t.pivotMs       = CORNER_PIVOT_MS;   // roll before a corner turn: 200 (13 Dec; was wheelMs(slowerMs(60)) = 63)
    t.straightMs    = wheelMs(slowerMs(t.straightMs));    // 200 -> 278 -> 211
    t.uTurnBackupMs = wheelMs(slowerMs(t.uTurnBackupMs)); // 300 -> 417 -> 317 (only without the gyro)
    t.parkMs        = wheelMs(slowerMs(t.parkMs));        // 300 -> 417 -> 317 (SDK default; PARK_MS is what we use)

    // Time limits — a slower robot needs longer.
    t.crossMaxMs     = slowerMs(t.crossMaxMs);     // 600 -> 750: crossing a tape (a cap: left long)
    // boxConfirmMs is also how far the robot drives INTO the box before it
    // stops, so it is a distance too: x0.76. Tape crossings are x0.76 shorter
    // as well, so it still outlasts one.
    t.boxConfirmMs   = wheelMs(slowerMs(t.boxConfirmMs));  // 150 -> 208 -> 158
    t.turnMinMs      = slowerMs(t.turnMinMs);
    t.uTurnMinMs     = slowerMs(t.uTurnMinMs);
    t.leaveLineMs    = slowerMs(t.leaveLineMs);
    t.turnTimeoutMs  = slowerMs(t.turnTimeoutMs);  // 3000 -> 4167
    t.squareMaxMs    = slowerMs(t.squareMaxMs);
    t.startTimeoutMs = slowerMs(t.startTimeoutMs); // 4000 -> 5556

    // Junction brake pulse: less speed = less momentum to cancel. Same brake
    // speed, shorter pulse, so the stop point (and the turn) stays about the
    // same. (The turn brake pulse is unchanged: turn speeds are unchanged.)
    t.brakeMs     = shorterMs(t.brakeMs);          // 80 -> 58
    return t;
}

// ── Left / right turns at junctions (into and out of terminals) ───────────
// 21 Nov, Line Bench, turn into P2 with pivotMs 75: turn deg 44 and 72
// (good is 80-100). The robot then sat crooked over the main line and the
// next step counted it as a junction (LR- d3, an extra route entry), which
// broke the retraces. SDK (LineTuning.h): "Turns land short -> raise
// pivotMs". Only left()/right() steps use this; corners keep testTuning()'s
// 75 (corners worked in Start to Park).
// TUNE ON LINE BENCH (D-pad LEFT/RIGHT): turn deg 80-100 = good;
// under 80 -> raise by 10; turns past the branch / over 100 -> lower by 10.
// 100 worked at the event on the 95 mm wheels; x0.76 for 125 mm -> 76.
// 6 Dec, Line Bench, 125 mm wheels, heading south, D-pad RIGHT into D1 with 76:
// heading came out right (parallel to the D1 line) but the robot sat beside it,
// mask .......# (line under the right-most sensor) = the robot's middle was past
// the junction when it spun. Lowered by 20 (line was at the very edge of the bar).
// 7 Dec, same test with 56: mask ......## / .....### / ......##, turn deg 92.79
// (good angle, line still 1-2 sensors right of centre) -> lowered by 10.
// 7 Dec, 46 (sensor as before): ......## / ...##### / ...####., turn deg 86 /
// 82.91 / 83.21 -> more centred but short turns. Then the LINE SENSOR WAS
// LOWERED (it rode ~15 mm higher on the 125 mm wheels) and recalibrated in
// LINE TEST: Line Bench at 46 "seems to be working well" (team, 7 Dec).
// 7 Dec, SPEED_SCALE 0.8 -> 0.72: pivotSpeed 0.20 -> 0.18, so the time is
// stretched to roll the SAME distance as the 46 ms that worked.
// If turns land under 80 deg -> raise the 46 by 5.
// 7 Dec, after minDrive 34/32 -> 30/29 (a few % less power at 0.18), Line Bench,
// D-pad RIGHT into D1 x3 at 51: turn deg 79 / 78 / 75, grid deg 86.06 / 89.60 /
// 83.14. First two centred and square, third a bit short of centre. Turns ~5 deg
// shorter than before the minDrive change (82-86) -> base 46 -> 48 (about +4%,
// the same as the power lost), so 51 -> 53. Over 100 / line past centre -> back to 46.
// 12 Dec: LINE SENSOR MOVED 2.6 cm FORWARD (team). All turn rolls above were tuned with
// the old position: the wheels are now 2.6 cm further behind the junction when it is seen,
// so turns will likely land short. Re-tune on Line Bench (turn deg 80-100, line centred).
// 12 Dec, Line Bench, turn into P1 with 53 (new sensor position): turned a full 90 deg
// but the sensor bar ended completely to the LEFT of P1's line = spun too early.
// Base 48 -> 66 (+20 ms at 0.72, roughly the extra 2.6 cm; ESTIMATE, the robot's
// speed at 0.18 is not measured). Still beside the line -> raise the 66 by 5-10;
// line now on the other side / over 100 deg -> lower by 5-10.
// 12 Dec, Line Bench, into P1 (right turn) with 73: turn deg 55, heading looked right
// (the grid square-up straightens it), line beside the sensor bar. 55 deg = the spin
// found the line early = still SHORT of the junction (old 46-56 gave 83-93 deg).
// From the old turn-deg changes (~0.015 x sensor reach per ms), about +30 ms to reach
// ~85 deg. Base 66 -> 95 (ESTIMATE). Turn deg under 80 -> raise; over 100 -> lower.
// 13 Dec, team: after a junction the robot must roll SIGNIFICANTLY further forward
// to land centred on the new line -> base 95 -> 126 (+34 ms at 0.72). ESTIMATE.
// 13 Dec, team: "make it 160 ms" (set directly, at SPEED_SCALE 0.72).
// 13 Dec, team set 200 on the robot: Line Bench into P1 turn deg 79.4, mask ..##.... (line
// one sensor left of centre) = "works good". Still a touch short: if turns drift under 80
// or the line sits further left, try 210.
inline constexpr uint16_t TURN_PIVOT_MS = 200;   // team 13 Dec (code had 160 before; 106 and 73 too short; 53 before the sensor move)

inline LineTuning junctionTurnTuning() {
    LineTuning t = testTuning();
    t.pivotMs = TURN_PIVOT_MS;
    return t;
}

// ── Slow approach to a Pick-Up end bar ────────────────────────────────────
// 21 Nov, with COREs: followToEnd() crosses the end bar, confirms the line
// has ended, then brakes, so the robot's front ends a few cm past the bar
// and pushes the CORE. Into P terminals only: slower, fewer end-confirm
// ticks, full brake pulse = less overshoot (reduces it, cannot remove it).
// ESTIMATES, not yet run. Robot stops before the bar / "line lost" faults
// -> raise SLOW_END_SPEED a little or ENDCONFIRM back to 3.
// 13 Dec, team: "reduce the terminal speed": 0.20 -> 0.16, 0.18 -> 0.16 (not yet run).
inline constexpr float   SLOW_END_SPEED    = 0.16f;  // first 1 s on a terminal (was 0.20; main track 0.252)
inline constexpr float   SLOW_JUNC_SPEED   = 0.16f;  // crossing a bar in that first 1 s (was 0.18)
inline constexpr uint8_t SLOW_END_CONFIRM  = 2;      // SDK 4
inline constexpr uint16_t SLOW_END_BRAKE_MS = 80;    // SDK 80 (testTuning 64)

inline LineTuning slowEndTuning() {
    LineTuning t = testTuning();
    t.followSpeed     = SLOW_END_SPEED;
    t.junctionSpeed   = SLOW_JUNC_SPEED;
    t.endConfirmTicks = SLOW_END_CONFIRM;
    t.brakeMs         = SLOW_END_BRAKE_MS;
    return t;
}

// ── Crawl for the second half of a terminal line (10 Dec) ─────────────────
// Team, 10 Dec: the robot picks/drops every CORE when it starts 4.3 in past the
// end bar, but at the real 1 in it touches the CORE with its body and pushes it.
// "After 1 second travelled on it (roughly half way), reduce the speed
// drastically: well above minDrive, well below the current speed."
// So the terminal is now two parts:
//   1. SLOW_AFTER_MS of line following at slowEndTuning() (0.20, as before)
//   2. followToEnd() at CRAWL_SPEED until the end bar (the SDK's own end stop,
//      as before: a home-made end-bar stop broke U-turns on 21 Nov).
// CRAWL_SPEED 0.10 ~= PWM 52 on these motors (minDrive 30 remaps 0..1 into
// 30..255), against ~75 at 0.20 and the measured floor of 26-27: about half
// the push above the floor. ESTIMATE, not yet run. Robot stalls / LINE LOST in
// the crawl -> 0.12; still pushes the CORE -> 0.08 (not under 0.06: the SDK's
// deadband zeroes commands under 10/255 = 0.04, and steering subtracts from it).
// Brake pulse at the end bar halved with the speed (less momentum to cancel;
// the full 80 ms at half speed could kick the robot backwards).
// Part 1 also ends early if the bar is already under the sensors (6+ channels
// dark), so a short terminal can't run off the end of the line.
// 12 Dec, venue arena run (battery 12.1 V): the robot STALLED on the terminal
// lines and pushed COREs. Team: "not that slow on the junctions, but slower than
// the main track". CRAWL_SPEED 0.10 -> 0.18: the lowest speed proven to move the
// robot on the 125 mm wheels (home mat), still below the main track's 0.252.
// Not yet run at the venue. Faster crawl = more overshoot at the end bar.
inline constexpr uint16_t SLOW_AFTER_MS  = 1000;   // ms at 0.20 before the crawl
// 13 Dec, team: "reduce the terminal speed": 0.18 -> 0.14. Below the 0.18 proven
// on these wheels, above the 0.10 that stalled at the venue. Stalls (worse when
// pushing a CORE into the open jaws) -> back toward 0.16-0.18.
inline constexpr float    CRAWL_SPEED    = 0.14f;  // follow + bar-crossing speed in part 2 (was 0.18, before that 0.10)
inline constexpr uint16_t CRAWL_BRAKE_MS = 56;     // SLOW_END_BRAKE_MS x 0.14/0.20 (was 72 at 0.18, 40 at 0.10)
inline constexpr uint8_t  BAR_CHANNELS   = 6;      // this many dark = end bar under the sensors

inline LineTuning crawlEndTuning() {
    LineTuning t = slowEndTuning();
    t.followSpeed   = CRAWL_SPEED;
    t.junctionSpeed = CRAWL_SPEED;
    t.brakeMs       = CRAWL_BRAKE_MS;
    return t;
}

// Terminal approach: 1 s at the slow speed, then crawl to the end bar and stop
// there (followToEnd()), then back to normal tuning.
inline ActionPtr slowFollowToEnd(LineActions& la, HexaLineArray& line) {
    auto t0 = std::make_shared<uint32_t>(0);
    return sequential({
        instant([&la, t0] { la.setTuning(slowEndTuning()); *t0 = millis(); }),
        la.followUntil([&line, t0] {
            return millis() - *t0 >= SLOW_AFTER_MS || line.count() >= BAR_CHANNELS;
        }),
        instant([&la] { la.setTuning(crawlEndTuning()); }),
        la.followToEnd(),
        instant([&la] { la.setTuning(testTuning()); }),
    });
}

// ── TEMPORARY: slow drive back to the main line after a U-turn (10 Dec) ───
// Team, 10 Dec, P3 (short terminal on the home track): "back to P3" failed
// with UNEXPECTED END 0.2 s after the U-turn. The robot had U-turned, driven
// forward and stopped with the sensor bar PAST the main line: it crossed the
// T without counting it. Team: "temporarily make the bot approach the track
// from the end of the terminal (after the U-turn) also slowly".
// So every retraceTo() step (the drive back out of a terminal) follows at
// CRAWL_SPEED (0.10) instead of 0.252: more ticks over the main line to see
// the T. junctionSpeed and brakeMs are NOT changed: the stop on the T and the
// turn that follows (TURN_PIVOT_MS) stay as tuned.
// TEMPORARY: set SLOW_RETRACE = false for the competition (team will ask).
inline constexpr bool  SLOW_RETRACE         = false;         // 12 Dec: OFF for the venue (team asked). true = slow drive back (home track)
inline constexpr float RETRACE_FOLLOW_SPEED = 0.10f;         // only if SLOW_RETRACE (was CRAWL_SPEED when that was 0.10; normal 0.252)

inline LineTuning retraceTuning() {
    LineTuning t = testTuning();
    if (SLOW_RETRACE) t.followSpeed = RETRACE_FOLLOW_SPEED;
    return t;
}

// Runs a retrace action with retraceTuning(), then back to normal tuning.
inline ActionPtr slowRetrace(LineActions& la, ActionPtr retrace) {
    return sequential({
        instant([&la] { la.setTuning(retraceTuning()); }),
        retrace,
        instant([&la] { la.setTuning(testTuning()); }),
    });
}

// left()/right() with the longer pivot roll, then back to normal tuning.
// LineActions& is passed in: each OpMode has its own.
inline ActionPtr junctionTurn(LineActions& la, bool left) {
    return sequential({
        instant([&la] { la.setTuning(junctionTurnTuning()); }),
        left ? la.left() : la.right(),
        instant([&la] { la.setTuning(testTuning()); }),
    });
}

// ── U-turn spin speed ─────────────────────────────────────────────────────
// 7 Dec, 125 mm wheels: "the 180 deg rotate at the end of the line is still
// pretty high". With the gyro, uTurn() spins at turnSpeed until ~150 deg, then
// at turnSlowSpeed until ch3/ch4 catch the line (LineTuning.h). There is no
// separate U-turn speed in the SDK, so turnSpeed is lowered for U-turns only
// (0.40 -> 0.32). turnSlowSpeed stays 0.30: the spin floor (0.24 failed).
// ESTIMATE, not yet run. Stalls / TURN TIMEOUT on a U-turn -> back up to 0.36.
// Lower than 0.30 only after the Min Drive check says the pivot floor allows it.
inline constexpr float U_TURN_SPEED = 0.32f;

inline LineTuning uTurnTuning() {
    LineTuning t = testTuning();
    // Slower spin takes longer: stretch the time cap the same way (longer is safe).
    t.turnTimeoutMs = (uint16_t)(t.turnTimeoutMs * (t.turnSpeed / U_TURN_SPEED) + 0.5f);   // 4167 -> 5208
    t.turnSpeed     = U_TURN_SPEED;
    return t;
}

// uTurn() with the slower spin, then back to normal tuning.
inline ActionPtr slowUTurn(LineActions& la) {
    return sequential({
        instant([&la] { la.setTuning(uTurnTuning()); }),
        la.uTurn(),
        instant([&la] { la.setTuning(testTuning()); }),
    });
}
}  // namespace glitch
