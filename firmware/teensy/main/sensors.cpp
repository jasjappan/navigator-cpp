#include "sensors.h"

// ── Instances ─────────────────────────────────────────────────────────────────
static MS5837          bar30;
static Adafruit_BNO08x bno08x(BNO08X_RESET);
static TinyGPSPlus     gps;

// ── Availability flags ────────────────────────────────────────────────────────
static bool imuOK = false;
static bool barOK = false;

// ── Cached data – pre-filled with sentinels ───────────────────────────────────
static Bar30Data bar30Data = {
    SENSOR_SENTINEL, SENSOR_SENTINEL, SENSOR_SENTINEL, false
};
static IMUData imuData = {
    SENSOR_SENTINEL, SENSOR_SENTINEL, SENSOR_SENTINEL, SENSOR_SENTINEL, false
};
static GPSData gpsData = { 0, 0, 0, false };

// ── Timing ────────────────────────────────────────────────────────────────────
#define BAR30_INTERVAL_MS  50
static unsigned long lastBar30Read = 0;

// ── Forward declarations ──────────────────────────────────────────────────────
static void initBar30();
static void initIMU();
static void initGPS();
static void setIMUReports();
static void updateBar30();
static void updateIMU();
static void updateGPS();

// ════════════════════════════════════════════════════════════════════════════════
// Public
// ════════════════════════════════════════════════════════════════════════════════

void sensorsInit()
{
    initBar30();
    initIMU();
    initGPS();
}

void sensorsUpdate()
{
    updateBar30();
    updateIMU();
    updateGPS();
}

Bar30Data getBar30Data() { return bar30Data; }
IMUData   getIMUData()   { return imuData;   }
GPSData   getGPSData()   { return gpsData;   }

// ════════════════════════════════════════════════════════════════════════════════
// Bar30
// ════════════════════════════════════════════════════════════════════════════════

static void initBar30()
{
    BAR_I2C.begin();
    BAR_I2C.setClock(400000);

    Serial.println("[BAR] Initialising MS5837...");

    uint8_t tries = 0;
    while (!bar30.init(BAR_I2C)) {
        Serial.println("[BAR] Not found – retrying...");
        delay(500);
        if (++tries >= 6) {           // 3 s total, then give up
            Serial.println("[BAR] FAIL – continuing without baro");
            return;
        }
    }

    bar30.setModel(MS5837::MS5837_30BA);
    bar30.setFluidDensity(BAR30_FLUID_DENSITY);
    barOK = true;
    Serial.println("[BAR] OK");
}

static void updateBar30()
{
    if (!barOK) return;
    if (millis() - lastBar30Read < BAR30_INTERVAL_MS) return;
    lastBar30Read = millis();

    bar30.read();
    bar30Data.depth       = bar30.depth();
    bar30Data.pressure    = bar30.pressure();
    bar30Data.temperature = bar30.temperature();
    bar30Data.valid       = true;
}

// ════════════════════════════════════════════════════════════════════════════════
// IMU (BNO08x)
// ════════════════════════════════════════════════════════════════════════════════

static void initIMU()
{
    IMU_I2C.begin();
    IMU_I2C.setClock(400000);

    Serial.println("[IMU] Initialising BNO08x...");

    // Try 0x4A first, then 0x4B
    if (bno08x.begin_I2C(BNO08x_I2CADDR_DEFAULT, &IMU_I2C) ||
        bno08x.begin_I2C(0x4B,                   &IMU_I2C))
    {
        setIMUReports();
        imuOK = true;
        Serial.println("[IMU] OK");
    }
    else
    {
        Serial.println("[IMU] FAIL – continuing without IMU");
        // imuData already filled with sentinels
    }
}

static void setIMUReports()
{
    if (!bno08x.enableReport(SH2_ROTATION_VECTOR))
        Serial.println("[IMU] Warning: could not enable rotation vector");
}

static void updateIMU()
{
    if (!imuOK) return;

    if (bno08x.wasReset()) {
        Serial.println("[IMU] Reset detected – re-enabling reports");
        setIMUReports();
    }

    sh2_SensorValue_t sv;
    if (!bno08x.getSensorEvent(&sv)) return;

    if (sv.sensorId == SH2_ROTATION_VECTOR) {
        imuData.real  = sv.un.rotationVector.real;
        imuData.i     = sv.un.rotationVector.i;
        imuData.j     = sv.un.rotationVector.j;
        imuData.k     = sv.un.rotationVector.k;
        imuData.valid = true;
    }
}

// ════════════════════════════════════════════════════════════════════════════════
// GPS
// ════════════════════════════════════════════════════════════════════════════════

static void initGPS()
{
    GPS_SERIAL.begin(GPS_BAUD);
    Serial.println("[GPS] Serial4 started at " + String(GPS_BAUD));
}

static void updateGPS()
{
    if (!gps.location.isValid() || gps.location.age() > 3000) gpsData.valid = false;
    while (GPS_SERIAL.available() > 0) {
        if (gps.encode(GPS_SERIAL.read())) {
            if (gps.location.isUpdated()) {
                gpsData.lat        = gps.location.lat();
                gpsData.lon        = gps.location.lng();
                gpsData.satellites = gps.satellites.value();
                gpsData.valid      = gps.location.isValid() && gps.location.age() <= 3000;
            }
        }
    }
}