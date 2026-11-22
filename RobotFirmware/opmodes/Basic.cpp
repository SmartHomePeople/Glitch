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
//    NORMAL   75% top speed, soft centre (more precise than before)
//    TURBO    100% top speed, linear response
//    PRECISE  30% top speed, very soft centre
//
//  Emergency stop: D-pad UP freezes the robot. The motors stop, all other
//  inputs are ignored, and the arm and gripper stay exactly where they are.
//  Press D-pad UP again to release it; driving, arm and gripper then work as before,
//  with the arm and gripper still at the angles they were frozen at.
//
//  STATUS: not yet compiled or run on the robot.
// =====================================================================
#include "NRL.h"

static HexaDCMotor leftMotor{{ .dirPin = MOTOR_L_DIR, .pwmPin = MOTOR_L_PWM }};
static HexaDCMotor rightMotor{{ .dirPin = MOTOR_R_DIR, .pwmPin = MOTOR_R_PWM }};
static TankDrive drive(leftMotor, rightMotor);

// ---------------------------------------------------------------------
//  Arm and gripper angles (measured with SERVO TEST; a LOWER gripper angle is open)
// ---------------------------------------------------------------------
constexpr float ARM_START   =  60.0f;   // starts FULL UP (21 Nov re-measure). Change this if the stowed pose for the start box is different
constexpr float ARM_MIN_DEG =  60.0f;   // arm full up (re-measured 21 Nov)
constexpr float ARM_MAX_DEG = 120.0f;   // arm full down (re-measured 21 Nov)
constexpr float ARM_STEP    =   1.0f;   // degrees per 10 ms tick at full stick

constexpr float GRIP_OPEN   =  35.0f;   // open for teleop (21 Nov: 35; fully open is 5): the gripper STARTS here
constexpr float GRIP_CORE   =  75.0f;   // holding a CORE (re-measured 21 Nov). Fully closed with nothing in it is 85, so keep this below 85
constexpr float GRIP_DEG_S  = 300.0f;   // closing and opening speed in degrees per second (was 150)
constexpr float ARM_DEG_S   = 120.0f;

// Payload servo (holds the payload). D-pad DOWN toggles between these two angles.
// PAYLOAD_PIN: SERVO_3 is assumed. If the payload servo is plugged into another port, change it here.
constexpr int   PAYLOAD_PIN      = SERVO_3;
constexpr float PAYLOAD_ONBOARD  = 170.0f;  // payload held on the robot: the servo STARTS here
constexpr float PAYLOAD_RELEASED = 110.0f;  // payload released
constexpr float PAYLOAD_DEG_S    = 300.0f;  // turning speed in degrees per second

// settleMs = 0: the servos HOLD their angle. The gripper starts open and the arm starts
// stowed, so INIT does not sweep anything (R8.11). No setPosition() calls are needed in init().
static HexaServo arm{{ .signalPin = SERVO_1, .startAngle = ARM_START, .settleMs = 0 }};
static HexaServo gripper{{ .signalPin = SERVO_2, .startAngle = GRIP_OPEN, .settleMs = 0 }};
static HexaServo payload{{ .signalPin = PAYLOAD_PIN, .startAngle = PAYLOAD_ONBOARD, .settleMs = 0 }};

// ---------------------------------------------------------------------
//  Drive modes
// ---------------------------------------------------------------------
enum DriveMode { MODE_NORMAL, MODE_TURBO, MODE_PRECISE };

struct ModeSettings
{
    const char *name;
    float scale;       // top speed as a fraction of full power
    float expo;        // 0 = linear stick, 1 = fully cubic (very soft near the centre)
    float ramp;        // how fast motor commands may change per tick
};

static const ModeSettings MODES[] = {
    {"NORMAL",  0.75f, 0.5f, 0.20f},
    {"TURBO",   1.00f, 0.0f, 0.30f},
    {"PRECISE", 0.30f, 0.8f, 0.12f},
};

constexpr float DEADBAND = 0.05f;   // ignore tiny stick drift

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
        applyMode(MODE_NORMAL);
    }

    void loop() override
    {
        // Emergency stop: D-pad UP toggles it. While it is on, the motors are held at zero and
        // nothing else is commanded, so the arm and gripper stay exactly where they were.
        if (gamepad1.justPressed(BTN_DPAD_UP)) estop = !estop;
        if (estop)
        {
            drive.stop();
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
        const float turnStick = shape(gamepad1.rightX(), m.expo);
        const float fwdStick  = shape(gamepad1.leftY(), m.expo);   // was -leftY; flipped to fix inverted forward
        drive.drive(turnStick, fwdStick);

        // Gripper: one press closes on the CORE, the next press opens. Calling
        // setPosition() every tick lets the ramp close it gently.
        if (gamepad1.justPressed(BTN_RB)) gripClosed = !gripClosed;
        gripper.setPosition(gripClosed ? GRIP_CORE : GRIP_OPEN);

        // Payload: D-pad DOWN toggles between ONBOARD and RELEASED.
        if (gamepad1.justPressed(BTN_DPAD_DOWN)) payloadOut = !payloadOut;
        payload.setPosition(payloadOut ? PAYLOAD_RELEASED : PAYLOAD_ONBOARD);

        // Arm: the stick moves the target angle, which is kept inside the safe range.
        const float rightY = gamepad1.rightY();   // was -rightY; flipped because stick up moved the arm down
        if (fabsf(rightY) > DEADBAND) armAngle += rightY * ARM_STEP;
        if (armAngle < ARM_MIN_DEG) armAngle = ARM_MIN_DEG;
        if (armAngle > ARM_MAX_DEG) armAngle = ARM_MAX_DEG;
        arm.setPosition(armAngle);

        telemetry.addData("mode", m.name);
        telemetry.addData("grip", gripClosed ? "CLOSED" : "OPEN");
        telemetry.addData("payload", payloadOut ? "RELEASED" : "ONBOARD");
        telemetry.addData("arm", armAngle);
        telemetry.addData("fwd", fwdStick);
        telemetry.addData("turn", turnStick);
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
        drive.setScale(MODES[m].scale);
        drive.setRampRate(MODES[m].ramp);
    }

    DriveMode mode       = MODE_NORMAL;
    bool      estop      = false;
    bool      gripClosed = false;
    bool      payloadOut = false;
    float     armAngle   = ARM_START;
};

REGISTER_OPMODE(Basic, "Basic", TELEOP);