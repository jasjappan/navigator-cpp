#include <Arduino.h>
#include "motor_driver.h"
#include "encoder_driver.h"
#include "pid_controller.h"
#include "thruster_driver.h"
#include "sensors.h"
#include "protocol.h"

static bool    rawMode    = true; //rawMode = false → PID is active    
static unsigned long lastPID = 0;  //PID_INTERVAL ms since last PID tick, deined in pid_controller.h at 1000/30 ms
static unsigned long lastCommand = 0;
static bool commandActive = false;
static const unsigned long COMMAND_TIMEOUT_MS = 500;
static String  rxBuf;           // accumulate until '>'

void setup() {  
    Serial.begin(115200);
    motorDriverInit();
    encoderDriverInit();
    resetPID();
    sensorsInit();      //  Init sensors before vehicle arming
    thrusterInit();
    armThrusters();     // blocking 3 s – sensors already up
    protocolInit();
    Serial.println("READY");
}

void loop() {
    // ── Receive packet (non-blocking, delimiter '>')  ──────────────────────
    while (Serial.available()) {
        char c = Serial.read();
        rxBuf += c;
        if (c == '>') {
            CtrlPacket pkt = parsePacket(rxBuf);
            rxBuf = "";

            if (pkt.valid) {
                // motors
                lastCommand = millis();
                commandActive = true;
                rawMode = false;
                motor1PID.target = pkt.motor1;
                motor2PID.target = pkt.motor2;

                // thrusters
                for (int i = 0; i < NUM_THRUSTERS; i++)
                    setThruster(i, pkt.thr[i]);
            }
        }
        if (rxBuf.length() > 128) rxBuf = "";   // garbage guard
    }

    if (commandActive && millis() - lastCommand > COMMAND_TIMEOUT_MS) {
        commandActive = false;
        rawMode = true;
        resetPID();
        setMotorSpeeds(0, 0);
        setAllThrusters(ESC_STOP);
    }

    // ── PID tick ──────────────────────────────────────────────────────────
    if (millis() - lastPID > PID_INTERVAL) {
        if (!rawMode) updatePID();
        lastPID = millis();
    }

    // ── Sensors ───────────────────────────────────────────────────────────
    sensorsUpdate();

    // ── Telemetry out (non-blocking, 10 Hz) ───────────────────────────────
    sendTelemetry();
}