// thruster_driver.cpp
#include "thruster_driver.h"

const uint8_t ESC_PINS[NUM_THRUSTERS] = {0,1,2,3,4,5,21,22};
static Servo escs[NUM_THRUSTERS];

void thrusterInit() {
    for (int i = 0; i < NUM_THRUSTERS; i++) {
        escs[i].attach(ESC_PINS[i], ESC_MIN, ESC_MAX);
        escs[i].writeMicroseconds(ESC_STOP);
    }
}

void armThrusters() {
    Serial.println("[ESC] Arming – sending 1500us for 3s...");
    setAllThrusters(ESC_STOP);
    delay(3000);
    Serial.println("[ESC] Armed");
}

void setThruster(uint8_t idx, uint16_t us) {
    if (idx >= NUM_THRUSTERS) return;
    us = constrain(us, ESC_MIN, ESC_MAX);
    escs[idx].writeMicroseconds(us);
}

void setAllThrusters(uint16_t us) {
    for (int i = 0; i < NUM_THRUSTERS; i++)
        setThruster(i, us);
}