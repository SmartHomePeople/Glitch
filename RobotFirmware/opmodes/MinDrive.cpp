// ============================================================
//  MinDrive.cpp — "Min Drive"  (TELEOP)
//  GLITCHED, Team 190, robot "Pixel".  NOT YET RUN ON THE ROBOT (this copy).
//
//  Finds the lowest motor power (raw PWM, 0-255) at which each side of the
//  robot really turns its wheels ON THE FLOOR, for the 125 mm wheels (7 Dec).
//  Uses the WHEEL ENCODERS to see the movement. Encoders are used ONLY in this
//  test OpMode, never in the autonomous code (team rule).
//  Same method as the 19 Nov test (Archive/opmodes_2026-11-20/MinDrive.cpp),
//  which gave the current minDrive 34 (left) / 32 (right).
//
//  HexaDCMotor.h: minDrive is "a property of this motor and gearbox. Ramp the
//  command up from 0 and note where the wheels first turn." Bigger wheels need
//  more push, so the floor may now be higher.
//
//  HOW TO USE  (robot ON THE ARENA MAT, about 1 m clear around it, full battery)
//    D-pad UP     straight test: both sides ramp up forward together
//    D-pad LEFT   pivot-left test: left side backward, right side forward
//    D-pad RIGHT  pivot-right test: left side forward, right side backward
//    Y            STOP
//  Power goes up by 1 every RAMP_STEP_MS from START_PWM. A side counts as
//  moving once its encoder counts MOVE_COUNTS per step for MOVE_STEPS steps in
//  a row. The test stops once both sides moved, or at MAX_PWM.
//  Put the robot back between tests. Run each test 3 times, send all numbers.
//
//  SCREEN (8 lines): state, pwm (power right now), then each test's result
//  for the left and right side. "-" = not measured yet.
//  The minDrive to use = the highest number for that side + 3 (as on 19 Nov).
//
//  Encoders: back-left on board port D2 (DIGITAL_D3, GPIO37), back-right on
//  port D1 (DIGITAL_D2, GPIO36), as on 19 Nov (BoardPins.h). If a side never
//  shows a number and reaches MAX, check that encoder's plug first.
//
//  Motors: same directions as the AUTOs (left normal, right flipped) but
//  minDrive = 0, so the power on screen is the raw PWM.
//  INIT moves nothing (R8.11): motors begin stopped, arm holds its stowed pose
//  (stow it by hand at 60 before INIT).
// ============================================================
#include "NRL.h"

namespace {   // file-local: other OpModes have their own hardware objects

HexaDCMotor leftMotor {{ .dirPin = MOTOR_L_DIR, .pwmPin = MOTOR_L_PWM,
                         .flipped = false, .minDrive = 0 }};
HexaDCMotor rightMotor{{ .dirPin = MOTOR_R_DIR, .pwmPin = MOTOR_R_PWM,
                         .flipped = true,  .minDrive = 0 }};

// Arm held stowed so it can't sag onto the mat while the robot moves.
HexaServo arm{{ .signalPin = SERVO_1, .startAngle = 60.0f, .settleMs = 0 }};

constexpr int      LEFT_ENC_PIN  = DIGITAL_D3;   // back-left:  board port D2 (GPIO37)
constexpr int      RIGHT_ENC_PIN = DIGITAL_D2;   // back-right: board port D1 (GPIO36)
constexpr uint32_t GLITCH_US     = 50;           // ignore edges closer than this (noise)

constexpr int           START_PWM    = 15;
constexpr int           MAX_PWM      = 120;   // safety cap: well above the old 34 / 32
constexpr unsigned long RAMP_STEP_MS = 120;   // +1 PWM this often (same as 19 Nov)
constexpr uint32_t      MOVE_COUNTS  = 2;     // counts per step that mean "moving"
constexpr int           MOVE_STEPS   = 2;     // ...for this many steps in a row

volatile uint32_t encL = 0, encR = 0, lastUsL = 0, lastUsR = 0;

void IRAM_ATTR leftIsr() {
    const uint32_t now = micros();
    if (now - lastUsL > GLITCH_US) { encL = encL + 1; lastUsL = now; }
}
void IRAM_ATTR rightIsr() {
    const uint32_t now = micros();
    if (now - lastUsR > GLITCH_US) { encR = encR + 1; lastUsR = now; }
}

enum Test { NONE = -1, STRAIGHT = 0, PIVOT_L = 1, PIVOT_R = 2 };

Test          test  = NONE;
const char*   state = "idle";
int           pwm   = 0;
unsigned long tStep = 0;
uint32_t      prevL = 0, prevR = 0;
int           goodL = 0, goodR = 0;
int           resL[3] = {-1, -1, -1};   // per test: PWM at which the left side moved
int           resR[3] = {-1, -1, -1};

void allStop() {
    leftMotor.setSpeed(0);
    rightMotor.setSpeed(0);
    leftMotor.stop();
    rightMotor.stop();
}

void startTest(Test t) {
    test  = t;
    pwm   = START_PWM;
    tStep = millis();
    prevL = encL;
    prevR = encR;
    goodL = goodR = 0;
    resL[t] = -1;
    resR[t] = -1;
    state = (t == STRAIGHT) ? "straight" : (t == PIVOT_L ? "pivot left" : "pivot right");
}

void apply() {
    // Straight = both forward; pivot left = left back, right forward.
    // Both sides keep going until both have moved (a pivot needs both).
    int sl = 1, sr = 1;
    if (test == PIVOT_L) { sl = -1; sr =  1; }
    if (test == PIVOT_R) { sl =  1; sr = -1; }
    leftMotor.setSpeed(sl * pwm);
    rightMotor.setSpeed(sr * pwm);
}

void fmt(char* out, size_t n, int v) {
    if (v < 0) snprintf(out, n, "-");
    else       snprintf(out, n, "%d", v);
}

}  // namespace

class MinDrive : public NRLOpMode {
public:
    void init() override {
        leftMotor.begin();
        rightMotor.begin();
        arm.begin();
        pinMode(LEFT_ENC_PIN, INPUT_PULLUP);
        pinMode(RIGHT_ENC_PIN, INPUT_PULLUP);
        attachInterrupt(digitalPinToInterrupt(LEFT_ENC_PIN), leftIsr, RISING);
        attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_PIN), rightIsr, RISING);
    }

    void start() override {
        test  = NONE;
        state = "idle";
        pwm   = 0;
        allStop();
    }

    void loop() override {
        if (gamepad1.justPressed(BTN_Y)) {
            test = NONE; state = "stopped"; pwm = 0; allStop();
        }

        if (test == NONE) {
            if (gamepad1.justPressed(BTN_DPAD_UP))    startTest(STRAIGHT);
            if (gamepad1.justPressed(BTN_DPAD_LEFT))  startTest(PIVOT_L);
            if (gamepad1.justPressed(BTN_DPAD_RIGHT)) startTest(PIVOT_R);
        }

        if (test != NONE) {
            const unsigned long now = millis();
            if (now - tStep >= RAMP_STEP_MS) {
                tStep = now;
                const uint32_t l = encL, r = encR;
                goodL = (l - prevL >= MOVE_COUNTS) ? goodL + 1 : 0;
                goodR = (r - prevR >= MOVE_COUNTS) ? goodR + 1 : 0;
                prevL = l;
                prevR = r;
                // Moving since MOVE_STEPS - 1 steps ago: report that power.
                if (resL[test] < 0 && goodL >= MOVE_STEPS) resL[test] = pwm - (MOVE_STEPS - 1);
                if (resR[test] < 0 && goodR >= MOVE_STEPS) resR[test] = pwm - (MOVE_STEPS - 1);

                if ((resL[test] >= 0 && resR[test] >= 0) || pwm >= MAX_PWM) {
                    state = (pwm >= MAX_PWM) ? "MAX reached" : "done";
                    test  = NONE;
                    allStop();
                } else {
                    pwm++;
                }
            }
            if (test != NONE) apply();
        }

        static char b[6][8];
        fmt(b[0], sizeof(b[0]), resL[STRAIGHT]);
        fmt(b[1], sizeof(b[1]), resR[STRAIGHT]);
        fmt(b[2], sizeof(b[2]), resL[PIVOT_L]);
        fmt(b[3], sizeof(b[3]), resR[PIVOT_L]);
        fmt(b[4], sizeof(b[4]), resL[PIVOT_R]);
        fmt(b[5], sizeof(b[5]), resR[PIVOT_R]);

        telemetry.addData("state", state);
        telemetry.addData("pwm", (float)pwm);
        telemetry.addData("L straight", b[0]);
        telemetry.addData("R straight", b[1]);
        telemetry.addData("L pivot L", b[2]);
        telemetry.addData("R pivot L", b[3]);
        telemetry.addData("L pivot R", b[4]);
        telemetry.addData("R pivot R", b[5]);
    }

    void stop() override {
        allStop();
        detachInterrupt(digitalPinToInterrupt(LEFT_ENC_PIN));
        detachInterrupt(digitalPinToInterrupt(RIGHT_ENC_PIN));
    }
};

REGISTER_OPMODE(MinDrive, "Min Drive", TELEOP);
