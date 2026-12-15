// ============================================================
//  AutoTerminalTests.cpp — "TerminalTests"  (AUTO)
//  GLITCHED, Team 190, robot "Pixel".  NOT YET RUN ON THE ROBOT.
//
//  Built from "Start to Park" (worked on the robot, 20 Nov), plus ONE
//  terminal visit, to get terminals right one step at a time:
//
//    START -> leave box -> follow to P1 (J1, first RIGHT junction after C1)
//          -> markHere(P1) -> right() into P1 -> followToEnd() (end bar)
//          -> uTurn() -> retraceTo(P1) (stops ON the P1 junction)
//          -> right() (= forward, north)
//          -> follow to D1 (first LEFT junction) -> markHere(D1)
//          -> left() into D1 -> followToEnd() -> uTurn() -> retraceTo(D1)
//          -> left() (= forward, north)
//          -> follow to P2 (next RIGHT junction) -> right() into P2
//          -> followToEnd() -> uTurn()
//          -> retraceTo(D1): route memory turns SOUTH at P2 by itself and
//             stops on D1 (the drop for the P2 CORE)
//          -> right() into D1 (heading south, D1 is on the right)
//          -> followToEnd() -> uTurn() -> retraceTo(D1) -> left() (= north)
//          -> follow round the loop into PARK -> park(ms) -> stop
//
//  20 Nov: P1 + D1 + park ran successfully on the robot (AUTO and Line Bench).
//  P2 -> back to D1 added after that, same pattern, NOT YET RUN.
//
//  Terminal pattern from the NRL programming guide (SDK 1.5.0), 5.5 / 7.1:
//    junction -> mark -> turn in -> followToEnd() -> action -> uTurn()
//    -> retraceTo(mark) -> turn to carry on.
//  retraceTo() uses route memory: it stops on the marked junction and checks
//  it looks like the remembered one (else WRONG JUNCTION, not a wrong turn).
//
//  21 Nov: P1, D1, P2 (+ back to D1) and park ran successfully WITHOUT the
//  mechanism. Now PICK at each Pick-Up end bar and DROP at each Drop end bar
//  (arm + gripper, angles from the Servo Test). NOT YET RUN with COREs.
//
//  SPEED_SCALE: the driving speeds (follow, junction, pivot roll, leaving
//  START, park) are multiplied by it and the SDK time limits divided by it.
//  Turn / spin / search speeds stay at the Start to Park values.
//  SPEED_SCALE = 1.0 gives exactly the Start to Park tuning.
// ============================================================
#include "NRL.h"
#include "GlitchTuning.h"

namespace {   // file-local: other OpModes have their own helpers

using namespace glitch;

constexpr int MAX_RECOVERIES = 5;   // was 4 before the left side (C3, C4 added)
// After a recovery, facing within this many degrees of BACK the way the robot
// was travelling = it caught the old line: U-turn and try again.
constexpr float BACKWARDS_DEG = 50.0f;

float angleDiff(float a, float b) {        // a - b, wrapped to -180..180
    float d = fmodf(a - b, 360.0f);
    if (d > 180.0f) d -= 360.0f;
    if (d < -180.0f) d += 360.0f;
    return d;
}

// ── Hardware (same as Start to Park) ───────────────────────────────────────
HexaDCMotor leftMotor {{ .dirPin = MOTOR_L_DIR, .pwmPin = MOTOR_L_PWM,
                         .flipped = false, .minDrive = 30 }};   // Min Drive 7 Dec, 125 mm wheels: highest 27 + 3 (was 34)
HexaDCMotor rightMotor{{ .dirPin = MOTOR_R_DIR, .pwmPin = MOTOR_R_PWM,
                         .flipped = true,  .minDrive = 29 }};   // Min Drive 7 Dec, 125 mm wheels: highest 26 + 3 (was 32)
TankDrive drive(leftMotor, rightMotor);

// ── Arm and gripper (angles from the Servo Test, handoff 19-20 Nov) ───────
// Arm: higher angle = lower. Gripper: lower angle = more open.
constexpr float ARM_STOW   =  60.0f;  // start pose = full up (re-measured 21 Nov, same as Basic). Must fit the START box
constexpr float ARM_CARRY  =  60.0f;  // full up, carrying (re-measured 21 Nov)
constexpr float ARM_DOWN   = 125.0f;  // full down to a CORE on the floor (was 120, re-measured 21 Nov; 125 on 6 Dec for the 125 mm wheels, chassis ~15 mm higher, same as Basic. Not yet tried)
constexpr float ARM_DROP   = (ARM_CARRY + ARM_DOWN) / 2.0f;  // 92.5: halfway down, where a CORE is released (12 Dec, team: no need to lower fully to drop)
// 12 Dec: team set open 55 (AUTO only; Basic opens to 65) / closed 95 (same as Basic.cpp). Before: open 11, CORE 45/55;
// old servo was 5 / 75 / 85. GRIP_EMPTY (start pose and after a drop) = closed 95 too.
constexpr float GRIP_OPEN  =  55.0f;  // open in AUTO: 12 Dec set by the team to 55 (Basic opens to 65; was 11)
constexpr float GRIP_HOLD  =  95.0f;  // closed on a CORE = Basic's GRIP_CORE (12 Dec; was 55)
constexpr float GRIP_EMPTY =  95.0f;  // closed, nothing in it (start pose and after a drop). 12 Dec: = closed 95 (was 45)
constexpr float ARM_DEG_S  = 200.0f;  // 12 Dec, team: faster to save time (was 110). Flings/drops the CORE when lifting -> lower toward 150
constexpr float GRIP_DEG_S = 500.0f;  // 12 Dec, team: faster to save time (was 300; Basic uses 500)

// ── Back-up at the end bar: a TIMED reverse (13 Dec) ──────────────────────
// Team, 10 Dec: "always move back 2.5 inches before picking up a core and move
// 2.5 inches backward after dropping a core". 10-13 Dec this was measured with
// the wheel encoders (63 counts ~1 in, 110 too far after the sensor move, then 70).
// 13 Dec, team: "sometimes it doesn't reverse" -> "instead of using encoders,
// use the same mechanism as the turn's fixed ms value". So: the SDK's own timed
// drive, park(-ms), straight back at parkSpeed (0.18 = the turn roll's
// pivotSpeed), then stop. No encoders anywhere in this OpMode again.
// How long (ESTIMATE): the junction roll at the same 0.18 from standstill needed
// +147 ms (53 -> 200) for the sensor's extra 2.6 cm, so ~57 ms per cm. 70
// counts was ~2.8 cm (63 counts ~1 in) -> ~160 ms, minus a little for the
// coasting the encoder count included -> 150.
// Gripper lands in front of the CORE (too far back) -> lower; behind it -> raise.
// The distance changes a little with the battery, like every timed roll.
// 13 Dec: used AFTER DROPS only now (picks approach with the jaws open, no back-up).
// 13 Dec, team after a run: "reverse back more at the end of the terminal after
// dropping the core, everything else was perfect" -> 150 -> 250.
constexpr uint16_t BACKUP_MS = 250;              // 13 Dec (was 150; before that BACKUP_COUNTS 70 with the encoders)
constexpr uint32_t BACKUP_SETTLE_MS = 150;       // let the robot stop rocking before the arm moves

// A/B switch. 21 Nov, first run with the arm (no COREs): WRONG JUNCTION at
// #22 (P2>D1), route depth 4 instead of 3 — one extra junction recorded. The
// same route WITHOUT the arm ran clean. false = PICK/DROP are just a 0.5 s
// pause again (arm stays stowed, gripper closed), everything else the same.
constexpr bool USE_MECHANISM = true;

// startAngle = the pose it must be in BEFORE INIT, so INIT moves nothing
// (R8.11): arm stowed (60), gripper closed (GRIP_EMPTY, 95). settleMs = 0: hold.
HexaServo arm    {{ .signalPin = SERVO_1, .startAngle = ARM_STOW,   .settleMs = 0 }};
HexaServo gripper{{ .signalPin = SERVO_2, .startAngle = GRIP_EMPTY, .settleMs = 0 }};

// Move a servo smoothly to `to`, then wait `dwellMs` more. From the NRL
// programming guide 5.3: a servo's ramp only advances while setPosition()
// keeps being called, so this keeps calling it every tick until it is there.
ActionPtr moveServo(HexaServo& s, float to, unsigned long dwellMs) {
    auto arrivedMs = std::make_shared<uint32_t>(0);
    return sequential({
        instant([&s, arrivedMs] {
            s.setPosition(s.getPosition());   // restart the ramp clock, no move
            *arrivedMs = 0;
        }),
        wait_until([&s, to, dwellMs, arrivedMs] {
            if (*arrivedMs == 0) {
                s.setPosition(to);
                if (fabsf(s.getPosition() - to) < 0.5f) *arrivedMs = millis() | 1;
                return false;
            }
            return millis() - *arrivedMs >= dwellMs;
        }),
    });
}

// Pause after each move (the last number) shortened 12 Dec to save time (team):
// pick 950 -> 450 ms, drop 900 -> 400 ms in total. These pauses let the servo
// catch up with its ramp. Misses the CORE / drops it -> raise the pause on
// the step that fails (e.g. the close on the CORE back to 300).
// Pick, 13 Dec (team's choice): open the gripper and lower the arm BEFORE the
// approach to a Pick-Up end bar, so the open jaws arrive around the CORE as
// the robot drives in; at the end bar just close and lift. No back-up before
// a pick any more. The gripper reaches past the CORE when the robot stops on
// the bar (~1.5 in since the sensor moved), so the jaws push the CORE that
// far before the stop: if it slips out of the jaws or tips, this is why.
// (Was: stop, back up, open, arm down, close, arm up.)
ActionPtr readyToGrab() {   // before the approach
    return sequential({
        moveServo(gripper, GRIP_OPEN, 50),
        moveServo(arm, ARM_DOWN, 150),
    });
}
ActionPtr grabCore() {      // at the end bar
    return sequential({
        moveServo(gripper, GRIP_HOLD, 150),
        moveServo(arm, ARM_CARRY, 100),
    });
}
// Drop at a Drop end bar: arm HALFWAY down (12 Dec, was full down), open (CORE
// stays beyond the bar), arm up, close the empty gripper so it can't catch
// anything on the way.
ActionPtr dropCore() {
    return sequential({
        moveServo(arm, ARM_DROP, 100),        // was 300
        moveServo(gripper, GRIP_OPEN, 150),   // was 300 (time for the CORE to fall clear)
        moveServo(arm, ARM_CARRY, 100),       // was 200
        moveServo(gripper, GRIP_EMPTY, 50),   // was 100
    });
}

HexaLineArray line{ hexaLineConfig() };

// Tuning: SPEED_SCALE, park and testTuning() live in GlitchTuning.h (shared
// with the Line Bench TELEOP).
LineActions lineActions(drive, line, testTuning());

// Straight back for BACKUP_MS at parkSpeed (SDK park(-ms), the same kind of
// timed drive as the turn roll), then settle.
ActionPtr backUp() {
    return sequential({
        lineActions.park(-(long)BACKUP_MS),
        sleep_ms(BACKUP_SETTLE_MS),
    });
}

// ── The route, one step at a time ──────────────────────────────────────────
enum class Op : uint8_t { LEAVE_BOX, TO_JUNCTION, MARK, RETRACE, LEFT, RIGHT,
                          UTURN, TO_END, TO_END_PICK, PAST_CORNER, PICK, DROP, TO_BOX, PARK_DRIVE, STOP };

// Route-memory marks, one per terminal junction. Must be static/global:
// markHere() writes them and retraceTo() reads them later, while the routine
// runs (guide 4.3).
int markP1 = -1;
int markD1 = -1;
int markP3 = -1;
int markD2 = -1;
int markP5 = -1;
int markD3 = -1;
// Set when a "back to D1/D2/D3" had to forget the route (see loop()): that mark
// then names nothing, so "P2>D1" / "P4>D2" / "P6>D3" find the Drop T again by hand.
bool d1Lost = false;
bool d2Lost = false;
bool d3Lost = false;
bool* lostFlag(const int* mark) {
    if (mark == &markD1) return &d1Lost;
    if (mark == &markD2) return &d2Lost;
    if (mark == &markD3) return &d3Lost;
    return nullptr;
}
struct Step {
    Op op;
    LineSide side;
    int count;
    const char* name;   // shown on the Hub screen
    int* mark;          // MARK / RETRACE: which junction mark
    // RETRACE that passes P2 on its way to D1: if it stops with WRONG
    // JUNCTION on the P2 T, do the move by hand instead (see loop()).
    bool viaP2Fallback = false;
};

const Step STEPS[] = {
    // Robot's point of view at every junction (guide 5.2).
    { Op::LEAVE_BOX,   LineSide::ANY,   1, "leave START", nullptr }, // #0  out of the black box
    // ── P1 (Pick-Up, outward = robot's RIGHT going north) — worked 20-21 Nov
    { Op::TO_JUNCTION, LineSide::RIGHT, 1, "to P1",      nullptr },  // #1  C1 corner (auto), stop
                                                                     //     past P1, last = -RS
    { Op::MARK,        LineSide::ANY,   1, "mark P1",    &markP1 },  // #2  remember this junction
    { Op::RIGHT,       LineSide::ANY,   1, "into P1",    nullptr },  // #3  branch is on the right
    { Op::TO_END_PICK, LineSide::ANY,   1, "P1 end bar", nullptr },  // #4  SLOW, stops ON the bar, LR-
    { Op::PICK,        LineSide::ANY,   1, "P1 PICK",    nullptr },  // #5  RED   (NEW)
    { Op::UTURN,       LineSide::ANY,   1, "P1 U-turn",  nullptr },  // #6  face back to the T
    { Op::RETRACE,     LineSide::ANY,   1, "back to P1", &markP1 },  // #7  route memory, stops on P1
    { Op::RIGHT,       LineSide::ANY,   1, "P1>north",   nullptr },  // #8  heading west: north is right
    // ── D1 (Drop, inward = robot's LEFT going north) — worked 21 Nov
    { Op::TO_JUNCTION, LineSide::LEFT,  1, "to D1",      nullptr },  // #9  next junction, stop past
                                                                     //     D1, last = L-S
    { Op::MARK,        LineSide::ANY,   1, "mark D1",    &markD1 },  // #10
    { Op::LEFT,        LineSide::ANY,   1, "into D1",    nullptr },  // #11 branch is on the left
    { Op::TO_END,      LineSide::ANY,   1, "D1 end bar", nullptr },  // #12 stops ON the bar, LR-
    { Op::DROP,        LineSide::ANY,   1, "D1 DROP",    nullptr },  // #13 P1's RED  (NEW)
    { Op::UTURN,       LineSide::ANY,   1, "D1 U-turn",  nullptr },  // #14
    { Op::RETRACE,     LineSide::ANY,   1, "back to D1", &markD1 },  // #15 stops on D1
    { Op::LEFT,        LineSide::ANY,   1, "D1>north",   nullptr },  // #16 heading east: north is left
    // ── P2 (Pick-Up, robot's RIGHT going north), then back to D1 to drop
    //    — worked 21 Nov. The guide's cargo example (5.3) also comes back
    //    to one junction twice with one mark, turning off the route between.
    { Op::TO_JUNCTION, LineSide::RIGHT, 1, "to P2",      nullptr },  // #17 next right junction,
                                                                     //     last = -RS
    { Op::RIGHT,       LineSide::ANY,   1, "into P2",    nullptr },  // #18
    { Op::TO_END_PICK, LineSide::ANY,   1, "P2 end bar", nullptr },  // #19 SLOW, stops ON the bar, LR-
    { Op::PICK,        LineSide::ANY,   1, "P2 PICK",    nullptr },  // #20 RED   (NEW)
    { Op::UTURN,       LineSide::ANY,   1, "P2 U-turn",  nullptr },  // #21
    { Op::RETRACE,     LineSide::ANY,   1, "P2>D1",      &markD1, true }, // #22 turns south at P2 by
                                                                     //     itself, stops on D1
    { Op::RIGHT,       LineSide::ANY,   1, "into D1 #2", nullptr },  // #23 heading south: D1 on right
    { Op::TO_END,      LineSide::ANY,   1, "D1 end #2",  nullptr },  // #24
    { Op::DROP,        LineSide::ANY,   1, "D1 DROP 2",  nullptr },  // #25 P2's RED  (NEW)
    { Op::UTURN,       LineSide::ANY,   1, "D1 U-turn2", nullptr },  // #26
    { Op::RETRACE,     LineSide::ANY,   1, "back D1 #2", &markD1 },  // #27 stops on D1
    { Op::LEFT,        LineSide::ANY,   1, "D1>north 2", nullptr },  // #28 heading east: north is left
    // ── Top side, heading WEST after C2: Pick-Ups are on the robot's RIGHT
    //    (outward = north), the Drop on its LEFT (inward = south). Same
    //    pattern as the right side. NEW 21 Nov, NOT YET RUN on the top side.
    // 21 Nov: followToJunction(RIGHT, 2) stopped at P2 (one extra right
    // junction counted after D1). So no counting past P2: follow, passing
    // every junction, until the C2 corner is turned, then the first right.
    { Op::PAST_CORNER, LineSide::ANY,   1, "past P2, C2", nullptr }, // #29 passes P2, turns C2 (auto)
    { Op::TO_JUNCTION, LineSide::RIGHT, 1, "to P3",      nullptr },  // #30 first right after C2
    { Op::MARK,        LineSide::ANY,   1, "mark P3",    &markP3 },  // #31
    { Op::RIGHT,       LineSide::ANY,   1, "into P3",    nullptr },  // #32
    { Op::TO_END_PICK, LineSide::ANY,   1, "P3 end bar", nullptr },  // #33 SLOW
    { Op::PICK,        LineSide::ANY,   1, "P3 PICK",    nullptr },  // #34 GOLD
    { Op::UTURN,       LineSide::ANY,   1, "P3 U-turn",  nullptr },  // #35
    { Op::RETRACE,     LineSide::ANY,   1, "back to P3", &markP3 },  // #36 stops on P3
    { Op::RIGHT,       LineSide::ANY,   1, "P3>west",    nullptr },  // #37 heading south: west is right
    { Op::TO_JUNCTION, LineSide::LEFT,  1, "to D2",      nullptr },  // #38
    { Op::MARK,        LineSide::ANY,   1, "mark D2",    &markD2 },  // #39
    { Op::LEFT,        LineSide::ANY,   1, "into D2",    nullptr },  // #40
    { Op::TO_END,      LineSide::ANY,   1, "D2 end bar", nullptr },  // #41
    { Op::DROP,        LineSide::ANY,   1, "D2 DROP",    nullptr },  // #42 P3's GOLD
    { Op::UTURN,       LineSide::ANY,   1, "D2 U-turn",  nullptr },  // #43
    { Op::RETRACE,     LineSide::ANY,   1, "back to D2", &markD2 },  // #44 stops on D2
    { Op::LEFT,        LineSide::ANY,   1, "D2>west",    nullptr },  // #45 heading north: west is left
    { Op::TO_JUNCTION, LineSide::RIGHT, 1, "to P4",      nullptr },  // #46
    { Op::RIGHT,       LineSide::ANY,   1, "into P4",    nullptr },  // #47
    { Op::TO_END_PICK, LineSide::ANY,   1, "P4 end bar", nullptr },  // #48 SLOW
    { Op::PICK,        LineSide::ANY,   1, "P4 PICK",    nullptr },  // #49 GOLD
    { Op::UTURN,       LineSide::ANY,   1, "P4 U-turn",  nullptr },  // #50
    { Op::RETRACE,     LineSide::ANY,   1, "P4>D2",      &markD2, true }, // #51 turns east at P4
                                                                     //     by itself, stops on D2
    { Op::RIGHT,       LineSide::ANY,   1, "into D2 #2", nullptr },  // #52 heading east: D2 on right
    { Op::TO_END,      LineSide::ANY,   1, "D2 end #2",  nullptr },  // #53
    { Op::DROP,        LineSide::ANY,   1, "D2 DROP 2",  nullptr },  // #54 P4's GOLD
    { Op::UTURN,       LineSide::ANY,   1, "D2 U-turn2", nullptr },  // #55
    { Op::RETRACE,     LineSide::ANY,   1, "back D2 #2", &markD2 },  // #56 stops on D2
    { Op::LEFT,        LineSide::ANY,   1, "D2>west 2",  nullptr },  // #57 heading north: west is left
    // ── Left side, heading SOUTH after C3: Pick-Ups on the robot's RIGHT
    //    (outward = west), the Drop on its LEFT (inward = east). Copy of the
    //    top side (#29-#57), one side further round. NEW 21 Nov, NOT YET RUN.
    { Op::PAST_CORNER, LineSide::ANY,   1, "past P4, C3", nullptr }, // #58 passes P4, turns C3 (auto)
    { Op::TO_JUNCTION, LineSide::RIGHT, 1, "to P5",      nullptr },  // #59 first right after C3
    { Op::MARK,        LineSide::ANY,   1, "mark P5",    &markP5 },  // #60
    { Op::RIGHT,       LineSide::ANY,   1, "into P5",    nullptr },  // #61
    { Op::TO_END_PICK, LineSide::ANY,   1, "P5 end bar", nullptr },  // #62 SLOW
    { Op::PICK,        LineSide::ANY,   1, "P5 PICK",    nullptr },  // #63
    { Op::UTURN,       LineSide::ANY,   1, "P5 U-turn",  nullptr },  // #64
    { Op::RETRACE,     LineSide::ANY,   1, "back to P5", &markP5 },  // #65 stops on P5
    { Op::RIGHT,       LineSide::ANY,   1, "P5>south",   nullptr },  // #66 heading east: south is right
    { Op::TO_JUNCTION, LineSide::LEFT,  1, "to D3",      nullptr },  // #67
    { Op::MARK,        LineSide::ANY,   1, "mark D3",    &markD3 },  // #68
    { Op::LEFT,        LineSide::ANY,   1, "into D3",    nullptr },  // #69
    { Op::TO_END,      LineSide::ANY,   1, "D3 end bar", nullptr },  // #70
    { Op::DROP,        LineSide::ANY,   1, "D3 DROP",    nullptr },  // #71 P5's CORE
    { Op::UTURN,       LineSide::ANY,   1, "D3 U-turn",  nullptr },  // #72
    { Op::RETRACE,     LineSide::ANY,   1, "back to D3", &markD3 },  // #73 stops on D3
    { Op::LEFT,        LineSide::ANY,   1, "D3>south",   nullptr },  // #74 heading west: south is left
    { Op::TO_JUNCTION, LineSide::RIGHT, 1, "to P6",      nullptr },  // #75
    { Op::RIGHT,       LineSide::ANY,   1, "into P6",    nullptr },  // #76
    { Op::TO_END_PICK, LineSide::ANY,   1, "P6 end bar", nullptr },  // #77 SLOW
    { Op::PICK,        LineSide::ANY,   1, "P6 PICK",    nullptr },  // #78
    { Op::UTURN,       LineSide::ANY,   1, "P6 U-turn",  nullptr },  // #79
    { Op::RETRACE,     LineSide::ANY,   1, "P6>D3",      &markD3, true }, // #80 turns north at P6
                                                                     //     by itself, stops on D3
    { Op::RIGHT,       LineSide::ANY,   1, "into D3 #2", nullptr },  // #81 heading north: D3 on right
    { Op::TO_END,      LineSide::ANY,   1, "D3 end #2",  nullptr },  // #82
    { Op::DROP,        LineSide::ANY,   1, "D3 DROP 2",  nullptr },  // #83 P6's CORE
    { Op::UTURN,       LineSide::ANY,   1, "D3 U-turn2", nullptr },  // #84
    { Op::RETRACE,     LineSide::ANY,   1, "back D3 #2", &markD3 },  // #85 stops on D3
    { Op::LEFT,        LineSide::ANY,   1, "D3>south 2", nullptr },  // #86 heading west: south is left
    // ── Park
    { Op::TO_BOX,      LineSide::ANY,   1, "to PARK",    nullptr },  // #87 passes P6, C4
    { Op::PARK_DRIVE,  LineSide::ANY,   1, "park",       nullptr },  // #88
    { Op::STOP,        LineSide::ANY,   1, "stop",       nullptr },  // #89
};
constexpr int N_STEPS = sizeof(STEPS) / sizeof(STEPS[0]);

// Steps that follow a line (and can meet a corner on the way).
bool isFollow(Op op) {
    return op == Op::TO_JUNCTION || op == Op::RETRACE || op == Op::TO_BOX;
}

// Follow (passing junctions; corners turn by themselves) until one more corner
// has been turned: a corner counted AND the heading ~90 deg from where the step
// started (so the turn is finished). Relative heading, so a grid reset by a
// fallback (clearRoute) doesn't matter. Not an isFollow() step: if the corner
// turn times out, the search recovery puts the robot on the new line and the
// routine goes on with the next step.
int   cornerStart   = 0;
float headingStart  = -999.0f;
ActionPtr pastCorner() {
    return sequential({
        instant([] {
            cornerStart  = lineActions.cornerCount();
            headingStart = lineActions.gridHeading();
        }),
        lineActions.followUntil([] {
            if (lineActions.cornerCount() <= cornerStart) return false;
            // Turn finished: line centred under the bar, not mid-spin.
            if (!line.onLine() || abs(line.error()) > 500) return false;
            float h = lineActions.gridHeading();
            if (h < -900.0f || headingStart < -900.0f) return true;   // heading unknown
            return fabsf(fabsf(angleDiff(h, headingStart)) - 90.0f) < 20.0f;
        }),
    });
}

ActionPtr makeAction(const Step& s, int count) {
    switch (s.op) {
        case Op::LEAVE_BOX:   return lineActions.leaveBox();
        case Op::TO_JUNCTION: return lineActions.followToJunction(s.side, count);
        case Op::MARK:        return lineActions.markHere(s.mark);
        case Op::RETRACE:
            if (s.viaP2Fallback && lostFlag(s.mark) && *lostFlag(s.mark)) {
                // The route was forgotten on the D1 T (markD1 = 0 = that
                // spot). retraceTo(0) leaves the P2 T toward it, i.e. turns
                // south and stops just after (seen on Line Bench, M0). Then
                // follow to D1 (branch on the right going south) and mark it.
                *lostFlag(s.mark) = false;
                return slowRetrace(lineActions, lineActions.auto_()   // TEMPORARY slow (GlitchTuning.h)
                    .retraceTo(s.mark)
                    .followToJunction(LineSide::RIGHT, 1)
                    .markHere(s.mark)
                    .build());
            }
            // 10 Dec, TEMPORARY: slow drive back to the main line (SLOW_RETRACE).
            return slowRetrace(lineActions, lineActions.retraceTo(s.mark));
        case Op::LEFT:        return junctionTurn(lineActions, true);   // longer pivot roll
        case Op::RIGHT:       return junctionTurn(lineActions, false);  // (GlitchTuning.h)
        case Op::UTURN:       return slowUTurn(lineActions);   // slower spin (7 Dec, GlitchTuning.h)
        // 6 Dec, 125 mm wheels: on Line Bench the normal followToEnd() climbed onto
        // a CORE 1 inch past a Drop end bar, and the U-turn then kicked it (the
        // first CORE dropped at D1 is there on the 2nd visit). The Pick-Ups' slow
        // approach stopped correctly at P1/P2 on these wheels, so Drops use it too.
        // 10 Dec: 1 s at 0.20, then crawl at 0.10 to the end bar (GlitchTuning.h).
        case Op::TO_END:      return slowFollowToEnd(lineActions, line);   // was followToEnd()
        case Op::TO_END_PICK:   // arm down + gripper open first (13 Dec), then the slow approach
            if (!USE_MECHANISM) return slowFollowToEnd(lineActions, line);
            return sequential({ readyToGrab(), slowFollowToEnd(lineActions, line) });
        case Op::PAST_CORNER: return pastCorner();
        // Back-up AFTER dropping only (timed since 13 Dec). Picks: no back-up
        // since 13 Dec, the jaws are already open around the CORE.
        case Op::PICK:
            if (!USE_MECHANISM) return sleep_ms(500);
            return grabCore();
        case Op::DROP:
            if (!USE_MECHANISM) return sleep_ms(500);
            return sequential({ dropCore(), backUp() });
        case Op::TO_BOX:      return lineActions.followToBox();
        case Op::PARK_DRIVE:  return lineActions.park(PARK_MS);
        case Op::STOP:        return lineActions.stop();
    }
    return lineActions.stop();
}

}  // namespace

class AutoTerminalTests : public NRLOpMode {
public:
    void init() override {
        // Nothing here moves: motors begin stopped, arm and gripper hold the
        // pose they were put in (arm stowed 60, gripper closed 95).
        leftMotor.begin();
        rightMotor.begin();
        arm.setRampRate(ARM_DEG_S);       // before begin(): ramp from the start
        gripper.setRampRate(GRIP_DEG_S);
        arm.begin();
        gripper.begin();
        line.begin();
    }

    void start() override {
        // Fresh run every START: nothing carried over from a previous run.
        lineActions.setTuning(testTuning());
        lineActions.clearFault();
        lineActions.resetCounts();
        lineActions.clearRoute();
        markP1 = -1;
        markD1 = -1;
        markP3 = -1;
        markD2 = -1;
        markP5 = -1;
        markD3 = -1;
        recoveries = 0;
        backwardsFixes = 0;
        wrongJunctionFixes = 0;
        lateFixes = 0;
        phantomStops = 0;
        d1Lost = false;
        d2Lost = false;
        d3Lost = false;
        travelHeading = -999.0f;
        headingAtFault = -999.0f;
        faultLog = "none";
        runStartMs = millis();
        mode = Mode::RUN;
        beginStep(0);
    }

    void loop() override {
        LineFault f = lineActions.fault();
        if (f != LineFault::NONE) faultLog = lineActions.faultName();

        // Travel direction: gyro grid heading while following a line steadily
        // (centred). Used to spot a recovery that turned the robot backwards.
        if (mode == Mode::RUN && f == LineFault::NONE && cur >= 0 &&
            isFollow(STEPS[cur].op) &&
            line.onLine() && abs(line.error()) < 500) {
            float h = lineActions.gridHeading();
            if (h > -900.0f) travelHeading = h;
        }

        if ((mode == Mode::RUN || mode == Mode::SEARCH) && !isActionRunning()) {
            if (f == LineFault::NONE) {
                if (mode == Mode::SEARCH) {
                    // Back on a line after a turn timeout.
                    mode = Mode::RUN;
                    Op op = STEPS[cur].op;
                    if (isFollow(op)) {
                        // Timed out at a corner inside a follow step: redo it,
                        // minus junctions it already passed (none on this route).
                        int left = STEPS[cur].count - (lineActions.junctionCount() - stepJcStart);
                        if (left < 1) left = 1;
                        float h = lineActions.gridHeading();
                        bool known = (h > -900.0f) && (headingAtFault > -900.0f);
                        if (known && fabsf(angleDiff(h, headingAtFault + 180.0f)) < BACKWARDS_DEG) {
                            // Facing back the way it came (C4, 20 Nov): turn
                            // round onto the old line, follow back to the
                            // corner and let the SDK turn it again.
                            backwardsFixes++;
                            runAction(lineActions.auto_()
                                .then(slowUTurn(lineActions))
                                .then(makeAction(STEPS[cur], left))
                                .build());
                        } else {
                            runAction(makeAction(STEPS[cur], left));
                        }
                    } else {
                        beginStep(cur + 1);   // a turn timed out but found the line
                    }
                } else if (STEPS[cur].op == Op::RETRACE && !STEPS[cur].viaP2Fallback
                           && !(lineActions.lastJunction().left && lineActions.lastJunction().right)) {
                    // 21 Nov, D1: right after the U-turn a fake junction (-RS)
                    // was taken for the D1 T, retrace stopped there "done",
                    // and the turn onto the main line failed (NO BRANCH).
                    // From inside a terminal the real T is always LR-. Not
                    // LR- = still inside the terminal: forget the route (as
                    // the T fallback does) and follow on to the real T.
                    if (phantomStops < MAX_PHANTOM_STOPS) {
                        phantomStops++;
                        lineActions.clearRoute();
                        if (STEPS[cur].mark) *STEPS[cur].mark = 0;
                        if (bool* lf = lostFlag(STEPS[cur].mark)) *lf = true;
                        runAction(lineActions.followToJunction(LineSide::ANY, 1));
                        // stays on this step: checked again when it stops
                    } else {
                        mode = Mode::FAILED;
                        failStepMs = millis() - stepStartMs;
                        drive.stop();
                    }
                } else {
                    beginStep(cur + 1);
                }
            } else if (f == LineFault::WRONG_JUNCTION && STEPS[cur].viaP2Fallback
                       && wrongJunctionFixes < 3) {   // once each for P2>D1, P4>D2, P6>D3
                // 21 Nov (twice, with and without the arm): "P2>D1" stopped
                // with WRONG JUNCTION on the P2 T, robot facing west. The T was
                // misread (-RS instead of LR-): it arrived at an angle after
                // the U-turn. We know where it is, so do the move by hand:
                // forget the misread route, turn LEFT (= south), follow to
                // D1 (first junction, branch on the right going south), and
                // mark D1 again for the retraces that follow. Then carry on
                // with the next step ("into D1 #2") as normal.
                wrongJunctionFixes++;
                lineActions.clearFault();
                lineActions.clearRoute();
                runAction(lineActions.auto_()
                    .then(junctionTurn(lineActions, true))   // same TURN_PIVOT_MS roll as every left/right
                    .followToJunction(LineSide::RIGHT, 1)
                    .markHere(STEPS[cur].mark)
                    .build());
            } else if (f == LineFault::WRONG_JUNCTION && STEPS[cur].op == Op::RETRACE
                       && !STEPS[cur].viaP2Fallback && lateFixes < 4   // 9 terminal returns now
                       && lineActions.lastJunction().left
                       && lineActions.lastJunction().right
                       && !lineActions.lastJunction().straight) {
                // 21 Nov, "back to D1" twice: LR- d3, mask white. The robot
                // IS on the terminal's T (LR- = main line both ways), but a
                // phantom junction was recorded on the way in (d3, should be
                // d2), so memory expected one more junction first. Accept
                // the arrival: forget the route (mark -> 0) and carry on with
                // the next step, the turn onto the main line.
                lateFixes++;
                lineActions.clearFault();
                lineActions.clearRoute();
                if (STEPS[cur].mark) *STEPS[cur].mark = 0;
                if (bool* lf = lostFlag(STEPS[cur].mark)) *lf = true;
                beginStep(cur + 1);
            } else if (f == LineFault::TURN_TIMEOUT && recoveries < MAX_RECOVERIES) {
                // Same recovery that saved Start to Park: pivot toward where
                // the line was last seen, then carry on.
                headingAtFault = travelHeading;   // the way it was going before
                recoveries++;
                lineActions.clearFault();
                mode = Mode::SEARCH;
                runAction(lineActions.searchLine());
            } else {
                mode = Mode::FAILED;
                failStepMs = millis() - stepStartMs;
                drive.stop();
            }
        }

        // ── Telemetry: 8 lines max ──
        static char stepStr[32], counts[32], maskStr[9], timeStr[24];
        const char* nm = (cur >= 0 && cur < N_STEPS) ? STEPS[cur].name : "-";
        if (mode == Mode::DONE)        snprintf(stepStr, sizeof(stepStr), "PARKED");
        else if (mode == Mode::FAILED) snprintf(stepStr, sizeof(stepStr), "FAIL %s #%d", nm, cur);
        else if (mode == Mode::SEARCH) snprintf(stepStr, sizeof(stepStr), "search #%d", cur);
        else                           snprintf(stepStr, sizeof(stepStr), "%s #%d", nm, cur);
        snprintf(counts, sizeof(counts), "J%d C%d R%d B%d",
                 lineActions.junctionCount(), lineActions.cornerCount(), recoveries,
                 backwardsFixes);      // B = recoveries that faced backwards
        // Turn degrees + the fallbacks used (the count line ran off the screen):
        //   W = P2 WRONG JUNCTION fallback
        //   T = arrived on a T, route forgotten
        //   P = retrace stopped on a phantom, followed on to the real T
        static char turnStr[32];
        snprintf(turnStr, sizeof(turnStr), "%.0f W%dT%dP%d",
                 lineActions.lastTurnDegrees(), wrongJunctionFixes,
                 lateFixes, phantomStops);
        uint8_t m = line.mask();
        for (int i = 0; i < 8; i++) maskStr[i] = (m & (1 << i)) ? '#' : '.';
        maskStr[8] = 0;
        float t = (mode == Mode::IDLE) ? 0.0f : (millis() - runStartMs) / 1000.0f;
        if (mode == Mode::DONE) t = (doneMs - runStartMs) / 1000.0f;
        if (mode == Mode::FAILED)   // + how long the failed step had run
            snprintf(timeStr, sizeof(timeStr), "%.1f s @%.1f", t, failStepMs / 1000.0f);
        else
            snprintf(timeStr, sizeof(timeStr), "%.1f s", t);
        // Last junction as L/R/S + route-memory depth (guide 3.3 / 5.3).
        static char lastStr[16];
        const LineJunction& j = lineActions.lastJunction();
        snprintf(lastStr, sizeof(lastStr), "%c%c%c d%d",
                 j.left ? 'L' : '-', j.right ? 'R' : '-', j.straight ? 'S' : '-',
                 lineActions.routeDepth());

        telemetry.addData("step", stepStr);
        telemetry.addData("fault", faultLog);
        telemetry.addData("count", counts);        // expect C4 R0 B0 at PARK
        telemetry.addData("mask", maskStr);        // ch0 (LEFT-most) first
        telemetry.addData("turn", turnStr);
        telemetry.addData("grid deg", lineActions.gridHeading());
        telemetry.addData("last", lastStr);        // -RS at P1, LR- on the end bar
        telemetry.addData("time", timeStr);
    }

    void stop() override {
        cancelActions();
        drive.stop();
        mode = Mode::IDLE;
    }

private:
    enum class Mode : uint8_t { IDLE, RUN, SEARCH, DONE, FAILED };
    Mode mode = Mode::IDLE;
    int cur = -1;
    int stepJcStart = 0;
    int recoveries = 0;
    int backwardsFixes = 0;
    int wrongJunctionFixes = 0;
    int lateFixes = 0;
    int phantomStops = 0;
    static constexpr int MAX_PHANTOM_STOPS = 4;   // was 3 before the left side
    uint32_t failStepMs = 0;
    uint32_t stepStartMs = 0;
    float travelHeading = -999.0f;
    float headingAtFault = -999.0f;
    const char* faultLog = "none";
    uint32_t runStartMs = 0, doneMs = 0;

    void beginStep(int i) {
        if (i >= N_STEPS) { mode = Mode::DONE; doneMs = millis(); drive.stop(); return; }
        cur = i;
        stepJcStart = lineActions.junctionCount();
        stepStartMs = millis();
        runAction(makeAction(STEPS[cur], STEPS[cur].count));
    }
};

REGISTER_OPMODE(AutoTerminalTests, "TerminalTests", AUTO);

// ── "Pick Line" (AUTO): one straight line, home table test (13 Dec) ────────
// Team, 13 Dec: one taped line with an end bar, no junction. Tests the new
// pick (arm down + gripper open on the approach) with the SAME code and
// tuning as TerminalTests:
//   arm down + open -> slow approach to the end bar (1 s + crawl) -> close
//   + lift -> U-turn -> slow approach to the other end -> stop.
// Place the robot on the line, square to it, facing the end bar, CORE 1 in
// past the bar. Arm stowed (60) and gripper closed (95) before INIT.
namespace {
const char* plStep = "-";
ActionPtr plNamed(const char* name) { return instant([name] { plStep = name; }); }
}  // namespace

class AutoPickLine : public NRLOpMode {
public:
    void init() override {
        // Nothing here moves (R8.11): same as TerminalTests.
        leftMotor.begin();
        rightMotor.begin();
        arm.setRampRate(ARM_DEG_S);
        gripper.setRampRate(GRIP_DEG_S);
        arm.begin();
        gripper.begin();
        line.begin();
    }

    void start() override {
        lineActions.setTuning(testTuning());
        lineActions.clearFault();
        lineActions.resetCounts();
        lineActions.clearRoute();
        plStep = "-";
        runStartMs = millis();
        doneMs = 0;
        // auto_(): once a line step faults, every later step is skipped.
        runAction(lineActions.auto_()
            .then(plNamed("arm down"))
            .then(readyToGrab())
            .then(plNamed("to end bar"))
            .then(slowFollowToEnd(lineActions, line))
            .then(plNamed("grab"))
            .then(grabCore())
            .then(plNamed("U-turn"))
            .then(slowUTurn(lineActions))
            .then(plNamed("to other end"))
            .then(slowFollowToEnd(lineActions, line))
            .then(plNamed("DONE"))
            .then(instant([this] { doneMs = millis(); }))
            .build());
    }

    void loop() override {
        static char stepStr[32], maskStr[9], timeStr[16];
        snprintf(stepStr, sizeof(stepStr), "%s%s", plStep,
                 isActionRunning() ? "" : (doneMs ? "" : " (stopped)"));
        uint8_t m = line.mask();
        for (int i = 0; i < 8; i++) maskStr[i] = (m & (1 << i)) ? '#' : '.';
        maskStr[8] = 0;
        const uint32_t end = doneMs ? doneMs : millis();
        snprintf(timeStr, sizeof(timeStr), "%.1f s", (end - runStartMs) / 1000.0f);
        telemetry.addData("step", stepStr);
        telemetry.addData("fault", lineActions.faultName());
        telemetry.addData("mask", maskStr);        // ch0 (LEFT-most) first
        telemetry.addData("turn deg", lineActions.lastTurnDegrees());
        telemetry.addData("grid deg", lineActions.gridHeading());
        telemetry.addData("time", timeStr);
    }

    void stop() override {
        cancelActions();
        drive.stop();
    }

private:
    uint32_t runStartMs = 0, doneMs = 0;
};

REGISTER_OPMODE(AutoPickLine, "Pick Line", AUTO);
