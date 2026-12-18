#pragma once

#include <Arduino.h>

// ── Tuning constants (adjust as needed) ──────────────────────────────────────
extern float Kp;
extern float Ki;
extern float Kd;

// ── Loop rate ─────────────────────────────────────────────────────────────────
#define PID_RATE      30                       // Hz
#define PID_INTERVAL  (1000 / PID_RATE)        // ms

// ── Per-motor PID state ───────────────────────────────────────────────────────
struct PIDInfo
{
    float target;       // desired velocity in encoder counts / PID tick

    long  encoder;      // current encoder snapshot
    long  prevEncoder;  // encoder snapshot from last tick

    int   prevInput;    // velocity from last tick  (for derivative)
    int   iTerm;        // accumulated integral term
    int   output;       // computed PWM (-255 … +255)
};

extern PIDInfo motor1PID;
extern PIDInfo motor2PID;

// ── Public API ────────────────────────────────────────────────────────────────

/** Zero all PID state (targets, history, integrals). */
void resetPID();

/**
 * Run one PID tick for a single motor.
 * Reads p.encoder vs p.prevEncoder, writes p.output.
 */
void doPID(PIDInfo &p);

/**
 * Snapshot encoders, call doPID() for both motors, then drive them.
 * Call this every PID_INTERVAL ms when not in raw (open-loop) mode.
 */
void updatePID();
