#include "protocol.h"
#include "pid_controller.h"
#include "encoder_driver.h"
#include "thruster_driver.h"
#include "sensors.h"

static unsigned long lastTx      = 0;
static long          prevEnc1    = 0, prevEnc2 = 0;
static unsigned long prevRpmTime = 0;
static float         rpm1 = 0, rpm2 = 0;

static void updateRPM()
{
    unsigned long now = millis();
    unsigned long dt  = now - prevRpmTime;
    if (dt == 0) return;

    noInterrupts();
    long e1 = encoder1;
    long e2 = encoder2;
    interrupts();

    rpm1 = ((e1 - prevEnc1) * 60000.0f) / ((float)COUNTS_PER_REV * dt);
    rpm2 = ((e2 - prevEnc2) * 60000.0f) / ((float)COUNTS_PER_REV * dt);

    prevEnc1    = e1;
    prevEnc2    = e2;
    prevRpmTime = now;
}

// ── Parse ─────────────────────────────────────────────────────────────────────
CtrlPacket parsePacket(const String &raw)
{
    CtrlPacket pkt = {0, 0, {1500,1500,1500,1500,1500,1500,1500,1500}, false};

    if (!raw.startsWith("<CTRL:") || !raw.endsWith(">"))
        return pkt;

    String body  = raw.substring(6, raw.length() - 1);
    int    vals[10];
    int    idx   = 0;
    int    start = 0;

    for (int i = 0; i <= (int)body.length() && idx < 10; i++) {
        if (i == (int)body.length() || body[i] == ',') {
            vals[idx++] = body.substring(start, i).toInt();
            start = i + 1;
        }
    }

    if (idx < 10) return pkt;

    pkt.motor1 = vals[0];
    pkt.motor2 = vals[1];
    for (int i = 0; i < NUM_THRUSTERS; i++)
        pkt.thr[i] = (uint16_t)constrain(vals[2 + i], 1100, 1900);

    pkt.valid = true;
    return pkt;
}

// ── Telemetry out ─────────────────────────────────────────────────────────────
void sendTelemetry()
{
    if (millis() - lastTx < OUTPUT_INTERVAL) return;
    lastTx = millis();

    updateRPM();

    IMUData   imu = getIMUData();
    Bar30Data bar = getBar30Data();
    GPSData   gps = getGPSData();

    noInterrupts();
    long e1 = encoder1;
    long e2 = encoder2;
    long z1 = enc1Z;
    long z2 = enc2Z;
    interrupts();

    // <w,x,y,z|depth,pressure,temp|r1,r2|lat,lon|enc1,enc1Z,enc2,enc2Z>
    Serial.print('<');

    // IMU – sentinel if not valid
    if (imu.valid) {
        Serial.print(imu.real, 4); Serial.print(',');
        Serial.print(imu.i,    4); Serial.print(',');
        Serial.print(imu.j,    4); Serial.print(',');
        Serial.print(imu.k,    4);
    } else {
        Serial.print("9999,9999,9999,9999");
    }
    Serial.print('|');

    // Bar30 – sentinel if not valid
    if (bar.valid) {
        Serial.print(bar.depth,       2); Serial.print(',');
        Serial.print(bar.pressure,    2); Serial.print(',');
        Serial.print(bar.temperature, 2);
    } else {
        Serial.print("9999,9999,9999");
    }
    Serial.print('|');

    // RPM
    Serial.print(rpm1, 1); Serial.print(',');
    Serial.print(rpm2, 1);
    Serial.print('|');

    // GPS – sentinel if no fix
    if (gps.valid) {
        Serial.print(gps.lat, 6); Serial.print(',');
        Serial.print(gps.lon, 6);
    } else {
        Serial.print("9999,9999");
    }
    Serial.print('|');

    // Encoders + index pulses
    Serial.print(e1); Serial.print(',');
    Serial.print(z1); Serial.print(',');
    Serial.print(e2); Serial.print(',');
    Serial.print(z2);

    Serial.println('>');
}

void protocolInit()
{
    prevRpmTime = millis();
}