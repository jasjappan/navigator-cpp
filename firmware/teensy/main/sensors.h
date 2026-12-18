#pragma once

#include <Arduino.h>
#include <Wire.h>
#include "MS5837.h"
#include <Adafruit_BNO08x.h>
#include <TinyGPS++.h>

// ── I²C bus assignments (Teensy 4.1) ─────────────────────────────────────────
//   Wire  (I2C0) – pins 18/19  → BNO08x IMU
//   Wire2 (I2C2) – pins 25/24  → Bar30
#define IMU_I2C   Wire
#define BAR_I2C   Wire2

// ── GPS ───────────────────────────────────────────────────────────────────────
#define GPS_SERIAL  Serial4
#ifndef GPS_BAUD
#define GPS_BAUD    115200 // Set to match the M10N UART baud rate.
#endif

// ── Sentinel value (sensor absent / no fix) ───────────────────────────────────
#define SENSOR_SENTINEL  9999.0f

// ── Bar30 ─────────────────────────────────────────────────────────────────────
#define BAR30_FLUID_DENSITY  997.0f

struct Bar30Data {
    float pressure;     // mbar  – SENSOR_SENTINEL if unavailable
    float depth;        // m
    float temperature;  // °C
    bool  valid;
};

// ── IMU ───────────────────────────────────────────────────────────────────────
#define BNO08X_RESET  -1

struct IMUData {
    float real, i, j, k;   // rotation vector quaternion
    bool  valid;
};

// ── GPS ───────────────────────────────────────────────────────────────────────
struct GPSData {
    double   lat;
    double   lon;
    uint32_t satellites;
    bool     valid;
};

// ── Public API ────────────────────────────────────────────────────────────────
void      sensorsInit();
void      sensorsUpdate();
Bar30Data getBar30Data();
IMUData   getIMUData();
GPSData   getGPSData();