#include "pid_controller.h"
#include "encoder_driver.h"
#include "motor_driver.h"

// ── Tuning constants ──────────────────────────────────────────────────────────
float Kp = 20.0f;
float Ki =  0.0f;
float Kd = 12.0f;

// ── PID state objects ─────────────────────────────────────────────────────────
PIDInfo motor1PID;
PIDInfo motor2PID;

// ── Implementation ────────────────────────────────────────────────────────────

void resetPID()
{
    motor1PID.target = 0;
    motor2PID.target = 0;

    // Snapshot current encoder positions so the first tick has delta = 0
    noInterrupts();
    motor1PID.encoder     = encoder1;
    motor1PID.prevEncoder = encoder1;
    motor2PID.encoder     = encoder2;
    motor2PID.prevEncoder = encoder2;
    interrupts();

    motor1PID.output    = 0;
    motor2PID.output    = 0;

    motor1PID.prevInput = 0;
    motor2PID.prevInput = 0;

    motor1PID.iTerm = 0;
    motor2PID.iTerm = 0;
}

void doPID(PIDInfo &p)
{
    // Velocity = counts moved this tick
    int input = (int)(p.encoder - p.prevEncoder);

    int error = (int)p.target - input;

    // PD + optional I term
    // Divide by 50 scales the raw sum into the PWM range
    int output = (int)(Kp * error
                     - Kd * (input - p.prevInput)
                     + p.iTerm) / 50;

    // Accumulate integral (add after output so it doesn't affect this tick)
    p.iTerm += (int)(Ki * error);

    output = constrain(output, -MAX_PWM, MAX_PWM);

    p.output      = output;
    p.prevEncoder = p.encoder;
    p.prevInput   = input;
}

void updatePID()
{
    // Atomic encoder read
    noInterrupts();
    motor1PID.encoder = encoder1;
    motor2PID.encoder = encoder2;
    interrupts();

    doPID(motor1PID);
    doPID(motor2PID);

    setMotorSpeeds(motor1PID.output, motor2PID.output);
}
