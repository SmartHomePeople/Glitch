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
inline constexpr float SPEED_SCALE = 0.8f;   // 20 Nov: "reduce the overall speed"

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
inline constexpr uint16_t PARK_MS          = wheelMs(400 / SPEED_SCALE);   // 500 -> 380 (125 mm wheels)

// ── Line-following tuning ──────────────────────────────────────────────────
// The SDK defaults ARE the Start to Park values (0.35 / 0.25 / 60 ms / 0.25 /
// 0.45 / 0.30). Here they are scaled by SPEED_SCALE.
inline uint16_t slowerMs(uint16_t v) { return (uint16_t)(v / SPEED_SCALE + 0.5f); }
inline uint16_t shorterMs(uint16_t v) { return (uint16_t)(v * SPEED_SCALE + 0.5f); }

inline LineTuning testTuning() {
    LineTuning t;                              // SDK defaults
    const float k = SPEED_SCALE;

    // Speeds
    t.followSpeed   *= k;   // 0.35 -> 0.28
    t.junctionSpeed *= k;   // 0.25 -> 0.20
    t.pivotSpeed    *= k;   // 0.25 -> 0.20
    // Turn / spin / search speeds are NOT scaled (Start to Park values: 0.45,
    // 0.30, 0.35). Run 1 of TerminalTests (20 Nov) at 0.36 / 0.24: at C4 the
    // robot turned back the way it came. Slow spins stop short of the line
    // (seen at C1/C2 in Start to Park too), the turn times out, and the
    // search can catch the old line. See the direction check in loop().
    t.startSpeed    *= k;   // 0.35 -> 0.28  (leaving the START box)
    t.parkSpeed     = PARK_SPEED;   // park(ms) speed (SDK 0.25 x SPEED_SCALE)

    // Distances driven "for X ms" — same distance at the lower speed, then
    // x0.76 for the 125 mm wheels (see WHEEL_SCALE).
    t.pivotMs       = wheelMs(slowerMs(t.pivotMs));       // 60 -> 75 -> 57: roll before a corner turn
    t.straightMs    = wheelMs(slowerMs(t.straightMs));    // 200 -> 250 -> 190
    t.uTurnBackupMs = wheelMs(slowerMs(t.uTurnBackupMs)); // 300 -> 375 -> 285 (only without the gyro)
    t.parkMs        = wheelMs(slowerMs(t.parkMs));        // 300 -> 375 -> 285 (SDK default; PARK_MS is what we use)

    // Time limits — a slower robot needs longer.
    t.crossMaxMs     = slowerMs(t.crossMaxMs);     // 600 -> 750: crossing a tape (a cap: left long)
    // boxConfirmMs is also how far the robot drives INTO the box before it
    // stops, so it is a distance too: x0.76. Tape crossings are x0.76 shorter
    // as well, so it still outlasts one.
    t.boxConfirmMs   = wheelMs(slowerMs(t.boxConfirmMs));  // 150 -> 188 -> 143
    t.turnMinMs      = slowerMs(t.turnMinMs);
    t.uTurnMinMs     = slowerMs(t.uTurnMinMs);
    t.leaveLineMs    = slowerMs(t.leaveLineMs);
    t.turnTimeoutMs  = slowerMs(t.turnTimeoutMs);  // 3000 -> 3750
    t.squareMaxMs    = slowerMs(t.squareMaxMs);
    t.startTimeoutMs = slowerMs(t.startTimeoutMs); // 4000 -> 5000

    // Junction brake pulse: less speed = less momentum to cancel. Same brake
    // speed, shorter pulse, so the stop point (and the turn) stays about the
    // same. (The turn brake pulse is unchanged: turn speeds are unchanged.)
    t.brakeMs     = shorterMs(t.brakeMs);          // 80 -> 64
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
inline constexpr uint16_t TURN_PIVOT_MS = wheelMs(100);   // ESTIMATE for 125 mm wheels, not yet run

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
inline constexpr float   SLOW_END_SPEED    = 0.20f;  // followSpeed 0.28 normally
inline constexpr float   SLOW_JUNC_SPEED   = 0.18f;  // crossing the bar, 0.20 normally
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

// followToEnd() with the slow tuning, then back to normal.
inline ActionPtr slowFollowToEnd(LineActions& la) {
    return sequential({
        instant([&la] { la.setTuning(slowEndTuning()); }),
        la.followToEnd(),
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
}  // namespace glitch
