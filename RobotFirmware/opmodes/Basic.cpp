// =====================================================================
//  GLITCHED (Team 190) - driver-controlled OpMode
//  File: RobotFirmware/opmodes/Basic.cpp
//
//  Controller map (gamepad1):
//    Left stick up/down ... drive forward / backward
//    Right stick left/right  turn
//    Right stick up/down ... move the arm
//    A (HOME) ............. toggle TURBO mode
//    LB ................... toggle EXTREME PRECISION mode
//    RB ................... toggle the gripper open / closed on a CORE
//    D-pad UP ............. EMERGENCY STOP on / off (press again to release, see below)
//    D-pad DOWN ........... toggle the payload servo: ONBOARD (170) <-> RELEASED (110)
//    LT toggle ............ engine exit / stop (handled by the engine, not remapped here)
//
//  Drive modes (A and LB are mutually exclusive; press again to go back to NORMAL)
//    NORMAL   85% top speed, turning 45% with a softer centre, arm 120 deg/s with a soft centre
//    TURBO    100% top speed, linear response, arm 140 deg/s (linear)
//    PRECISE  30% top speed, very soft centre, arm same as NORMAL (120 deg/s, soft centre)
//  Every mode eases speed up and down with separate limits (see MODES), so the
//  robot does not lift on the 125 mm wheels when it starts or stops.
//
//  Emergency stop: D-pad UP freezes the robot. The motors stop, all other
//  inputs are ignored, and the arm and gripper stay exactly where they are.
//  Press D-pad UP again to release it; driving, arm and gripper then work as before,
//  with the arm and gripper still at the angles they were frozen at.
//
//  STATUS: acceleration limits and 85% NORMAL not yet run on the robot.
// =====================================================================
#include "NRL.h"

// minDrive (7 Dec): a small stick push used to give the motors less power than
// they need to turn at all (Min Drive test, 125 mm wheels: left 27, right 26 of
// 255), so the robot didn't move. With minDrive, any push past DEADBAND starts at
// just above that floor, so the robot creeps instead of sitting still.
// Same values as the AUTOs. Direction settings unchanged (none here).
static HexaDCMotor leftMotor{{ .dirPin = MOTOR_L_DIR, .pwmPin = MOTOR_L_PWM, .minDrive = 30 }};   // highest 27 + 3
static HexaDCMotor rightMotor{{ .dirPin = MOTOR_R_DIR, .pwmPin = MOTOR_R_PWM, .minDrive = 29 }};  // highest 26 + 3
static TankDrive drive(leftMotor, rightMotor);

// ---------------------------------------------------------------------
//  Arm and gripper angles (measured with SERVO TEST; a LOWER gripper angle is open)
// ---------------------------------------------------------------------
constexpr float ARM_START   =  60.0f;   // starts FULL UP (21 Nov re-measure). Change this if the stowed pose for the start box is different
constexpr float ARM_MIN_DEG =  60.0f;   // arm full up (re-measured 21 Nov)
constexpr float ARM_MAX_DEG = 125.0f;   // arm full down (was 120, re-measured 21 Nov; 125 set 4 Dec for the 125 mm wheels, not yet tried on the robot)
// Arm stick speed is now set per mode (armStep / armExpo in MODES below).

constexpr float GRIP_OPEN   =  11.0f;   // open for teleop (21 Nov: 35; fully open is 5): the gripper STARTS here
constexpr float GRIP_CORE   =  45.0f;   // holding a CORE (re-measured 21 Nov). Fully closed with nothing in it is 85, so keep this below 85
constexpr float GRIP_DEG_S  = 500.0f;   // closing and opening speed in degrees per second (was 300, before that 150)
constexpr float ARM_DEG_S   = 240.0f;   // arm speed cap in degrees per second (was 120). Must stay above the largest armStep x 100

// Payload servo (holds the payload). D-pad DOWN toggles between these two angles.
// PAYLOAD_PIN: SERVO_3 is assumed. If the payload servo is plugged into another port, change it here.
constexpr int   PAYLOAD_PIN      = SERVO_3;
constexpr float PAYLOAD_ONBOARD  = 80.0f;  // payload held on the robot: the servo STARTS here
constexpr float PAYLOAD_RELEASED = 0.0f;  // payload released
constexpr float PAYLOAD_DEG_S    = 500.0f;  // turning speed in degrees per second (was 300)

// settleMs = 0: the servos HOLD their angle. The gripper starts open and the arm starts
// stowed, so INIT does not sweep anything (R8.11). No setPosition() calls are needed in init().
static HexaServo arm{{ .signalPin = SERVO_1, .startAngle = ARM_START, .settleMs = 0 }};
static HexaServo gripper{{ .signalPin = SERVO_2, .startAngle = GRIP_OPEN, .settleMs = 0 }};
static HexaServo payload{{ .signalPin = PAYLOAD_PIN, .startAngle = PAYLOAD_ONBOARD, .settleMs = 0 }};

// ---------------------------------------------------------------------
//  Drive modes
// ---------------------------------------------------------------------
enum DriveMode { MODE_NORMAL, MODE_TURBO, MODE_PRECISE };

// Acceleration limits (added for the 125 mm wheels, which made the robot lift when
// starting and stopping). All four are the most the command may change in ONE 10 ms
// tick (the robot loop runs at 100 Hz), so 0.05 means 0 -> 0.85 takes about 170 ms.
//   accel / decel           forward-back axis: speeding up / slowing down
//   turnAccel / turnDecel   turning axis: speeding up / slowing down
// A reversal (stick from forward to back) first slows to zero at the decel rate, then
// speeds up the other way at the accel rate.
// These are ESTIMATES, not yet tried on the robot. Tuning:
//   still lifts/tips when STOPPING  -> lower decel     (stops further away, though)
//   still lifts/tips when STARTING  -> lower accel
//   feels sluggish / slides too far -> raise that value a little (0.01 at a time)
struct ModeSettings
{
    const char *name;
    float scale;       // forward/back top speed as a fraction of full power
    float turnScale;   // turning top speed (10 Dec: own value so NORMAL can turn slower)
    float expo;        // forward/back stick: 0 = linear, 1 = fully cubic (very soft near the centre)
    float turnExpo;    // turning stick, same idea (11 Dec: own value so NORMAL turns softer)
    float accel;       // forward/back: most the command may RISE per tick
    float decel;       // forward/back: most the command may FALL per tick
    float turnAccel;   // turning: most the command may RISE per tick
    float turnDecel;   // turning: most the command may FALL per tick
    float armStep;     // arm: degrees per 10 ms tick at full stick (2.0 = 200 deg/s)
    float armExpo;     // arm stick: 0 = linear, higher = softer near the centre
};

static const ModeSettings MODES[] = {
    //  name       scale  turnScale expo  turnExpo accel  decel  turnAccel turnDecel armStep armExpo
    // NORMAL (11 Dec, team asked for less sensitive turning and arm; estimates, not yet run on the robot):
    //   turnScale 0.575 -> 0.45, turnExpo 0.5 -> 0.7, armStep 2.0 -> 1.2 (200 -> 120 deg/s), armExpo 0 -> 0.5.
    //   Forward/back unchanged. TURBO and PRECISE drive/turn unchanged (their turnExpo = their old expo).
    // Arm in TURBO / PRECISE (11 Dec, scaled from NORMAL's 120 deg/s by each mode's drive speed vs 0.85;
    // estimates, not yet run on the robot): TURBO 120 x 1.00/0.85 = ~140 deg/s (armStep 2.0 -> 1.4, linear),
    //   PRECISE was ~45 deg/s; team asked (11 Dec) for the same arm speed as NORMAL: armStep 1.2, armExpo 0.5.
    {"NORMAL",  0.85f, 0.45f,   0.5f, 0.7f,    0.05f, 0.04f, 0.10f,    0.08f,    1.2f,   0.5f},   // scale was 0.75; turn was 0.85, then 0.575
    {"TURBO",   1.00f, 1.00f,   0.0f, 0.0f,    0.04f, 0.03f, 0.08f,    0.06f,    1.4f,   0.0f},   // armStep was 2.0
    {"PRECISE", 0.30f, 0.30f,   0.8f, 0.8f,    0.06f, 0.06f, 0.06f,    0.06f,    1.2f,   0.5f},   // arm same as NORMAL (was 0.45 / 0.8)
};

// TankDrive's own ramp (same rate up and down) is kept only as a backstop. Our limits
// above change each wheel by at most accel + turnAccel = 0.15 per tick, so 0.20 never
// gets in their way.
constexpr float DRIVE_RAMP_BACKSTOP = 0.20f;

constexpr float DEADBAND = 0.08f;   // ignore tiny stick drift / spring-back wobble (was 0.05)

// Move `cur` one tick toward `target`. Speeding up (moving away from zero) uses `up`;
// slowing down uses `down`. Crossing zero (a reversal) stops at zero first, so the
// slow-down rate always applies to the braking part.
static float stepAxis(float cur, float target, float up, float down)
{
    if (cur == target) return cur;
    const bool speedingUp = (target > cur && cur >= 0.0f) || (target < cur && cur <= 0.0f);
    if (speedingUp)
        return (target > cur) ? fminf(cur + up, target) : fmaxf(cur - up, target);
    const bool reversing = (cur > 0.0f && target < 0.0f) || (cur < 0.0f && target > 0.0f);
    const float goal = reversing ? 0.0f : target;
    return (goal > cur) ? fminf(cur + down, goal) : fmaxf(cur - down, goal);
}

// Soft centre: blends the stick with its cube, so small pushes give small speeds
// and full deflection still gives full speed.
static float shape(float x, float expo)
{
    if (fabsf(x) < DEADBAND) return 0.0f;
    return (1.0f - expo) * x + expo * x * x * x;
}

class Basic : public NRLOpMode
{
public:
    void init() override
    {
        leftMotor.begin();
        rightMotor.begin();
        arm.setRampRate(ARM_DEG_S);
        gripper.setRampRate(GRIP_DEG_S);
        payload.setRampRate(PAYLOAD_DEG_S);
        arm.begin();
        gripper.begin();
        payload.begin();
        applyMode(MODE_NORMAL);
    }

    void start() override
    {
        estop       = false;
        gripClosed  = false;      // the gripper starts OPEN
        payloadOut  = false;      // the payload starts ONBOARD
        armAngle    = ARM_START;
        cmdFwd      = 0.0f;
        cmdTurn     = 0.0f;
        applyMode(MODE_NORMAL);
    }

    void loop() override
    {
        // Emergency stop: D-pad UP toggles it. While it is on, the motors are held at zero and
        // nothing else is commanded, so the arm and gripper stay exactly where they were.
        if (gamepad1.justPressed(BTN_DPAD_UP)) estop = !estop;
        if (estop)
        {
            drive.stop();          // instant, no ramp: an E-stop must stop at once
            cmdFwd  = 0.0f;        // so driving restarts gently from zero on release
            cmdTurn = 0.0f;
            telemetry.addData("STATE", "E-STOP");
            return;
        }

        // A and LB toggle between their mode and NORMAL.
        if (gamepad1.justPressed(BTN_A)) applyMode(mode == MODE_TURBO ? MODE_NORMAL : MODE_TURBO);
        if (gamepad1.justPressed(BTN_LB)) applyMode(mode == MODE_PRECISE ? MODE_NORMAL : MODE_PRECISE);

        // Drive: left stick up/down = forward/back, right stick left/right = turn.
        //
        // NOTE: the arguments go into drive() in the opposite order to the SDK's
        // drive(forward, turn), exactly as in the original Basic.cpp. That order and these
        // signs were set from the robot: after testing, left/right was correct and forward
        // was inverted, so only the forward sign changed. If the motors are rewired or
        // `flipped` is set later, this will need re-checking.
        const ModeSettings &m = MODES[mode];
        const float turnStick = shape(gamepad1.rightX(), m.turnExpo);
        const float fwdStick  = shape(gamepad1.leftY(), m.expo);   // was -leftY; flipped to fix inverted forward

        // The mode's top speed is applied here (TankDrive's scale stays at 1.0), then the
        // command eases toward the stick with separate speed-up and slow-down limits.
        // Switching TURBO -> NORMAL at full stick also eases down instead of jumping.
        cmdFwd  = stepAxis(cmdFwd,  fwdStick  * m.scale, m.accel,     m.decel);
        cmdTurn = stepAxis(cmdTurn, turnStick * m.turnScale, m.turnAccel, m.turnDecel);
        drive.drive(cmdTurn, cmdFwd);   // same swapped order as before (see NOTE above)

        // Gripper: one press closes on the CORE, the next press opens. Calling
        // setPosition() every tick lets the ramp close it gently.
        if (gamepad1.justPressed(BTN_RB)) gripClosed = !gripClosed;
        gripper.setPosition(gripClosed ? GRIP_CORE : GRIP_OPEN);

        // Payload: D-pad DOWN toggles between ONBOARD and RELEASED.
        if (gamepad1.justPressed(BTN_DPAD_DOWN)) payloadOut = !payloadOut;
        payload.setPosition(payloadOut ? PAYLOAD_RELEASED : PAYLOAD_ONBOARD);

        // Arm: the stick moves the target angle, which is kept inside the safe range.
        // The mode sets the arm speed and its soft centre (shape() also applies DEADBAND).
        const float rightY = gamepad1.rightY();   // was -rightY; flipped because stick up moved the arm down
        armAngle += shape(rightY, m.armExpo) * m.armStep;
        if (armAngle < ARM_MIN_DEG) armAngle = ARM_MIN_DEG;
        if (armAngle > ARM_MAX_DEG) armAngle = ARM_MAX_DEG;
        arm.setPosition(armAngle);

        telemetry.addData("mode", m.name);
        telemetry.addData("grip", gripClosed ? "CLOSED" : "OPEN");
        telemetry.addData("payload", payloadOut ? "RELEASED" : "ONBOARD");
        telemetry.addData("arm", armAngle);
        telemetry.addData("fwd", cmdFwd);     // what is actually being sent (after limits)
        telemetry.addData("turn", cmdTurn);
    }

    void stop() override
    {
        rightMotor.stop();
        leftMotor.stop();
        arm.detach();
        gripper.detach();
        payload.detach();
    }

private:
    void applyMode(DriveMode m)
    {
        mode = m;
        drive.setScale(1.0f);                       // top speed is applied in loop()
        drive.setRampRate(DRIVE_RAMP_BACKSTOP);
    }

    DriveMode mode       = MODE_NORMAL;
    float     cmdFwd     = 0.0f;   // limited forward/back command actually sent
    float     cmdTurn    = 0.0f;   // limited turn command actually sent
    bool      estop      = false;
    bool      gripClosed = false;
    bool      payloadOut = false;
    float     armAngle   = ARM_START;
};

REGISTER_OPMODE(Basic, "Basic", TELEOP);