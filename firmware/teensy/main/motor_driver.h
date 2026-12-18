#pragma once

#include <Arduino.h>

// ── Pin definitions ──────────────────────────────────────────────────────────
#define MOTOR1_PWM  6
#define MOTOR1_DIR  7

#define MOTOR2_PWM  8
#define MOTOR2_DIR  9

#define MAX_PWM     255

// ── Public API ───────────────────────────────────────────────────────────────
void motorDriverInit();

/**
 * Drive one motor.
 * @param pwmPin  PWM output pin
 * @param dirPin  Direction output pin
 * @param speed   -255 … +255  (sign = direction)
 */
void setMotor(int pwmPin, int dirPin, int speed);

/**
 * Convenience wrapper – drives both motors and logs PWM values over Serial.
 * @param motor1  -255 … +255
 * @param motor2  -255 … +255
 */
void setMotorSpeeds(int motor1, int motor2);
