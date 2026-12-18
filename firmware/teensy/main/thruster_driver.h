// thruster_driver.h
#pragma once
#include <Arduino.h>
#include <Servo.h>          // Teensy's PWMServo or Servo lib

#define NUM_THRUSTERS 8
// thruster_driver.h
extern const uint8_t ESC_PINS[NUM_THRUSTERS];
#define ESC_STOP    1488    // µs – neutral / stopped
#define ESC_MIN     1100    // µs – full reverse
#define ESC_MAX     1900    // µs – full forward
#define ESC_ARM_US  1488    // send stop for 3s to arm BLHeli/BlueESC

void thrusterInit();
void setThruster(uint8_t idx, uint16_t us);
void setAllThrusters(uint16_t us);
void armThrusters();        // blocking 3s arm sequence