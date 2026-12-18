#pragma once
#include <Arduino.h>

// Input:  <CTRL:m1,m2,t0,t1,t2,t3,t4,t5,t6,t7>
// Output: <w,x,y,z|depth,pressure,temp|r1,r2|lat,lon|enc1,enc1Z,enc2,enc2Z>

#define NUM_THRUSTERS   8
#define OUTPUT_INTERVAL 100   // ms – 10 Hz telemetry

struct CtrlPacket {
    int     motor1;
    int     motor2;
    uint16_t thr[NUM_THRUSTERS];
    bool    valid;
};

void        protocolInit();
CtrlPacket  parsePacket(const String &raw);
void        sendTelemetry();        // call every loop(), non-blocking