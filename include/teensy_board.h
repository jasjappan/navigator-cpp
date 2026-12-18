#pragma once
#include <array>
#include <chrono>
#include <cstdint>
#include <string>

// USB interface to teensyFirmware/main. Call update() frequently from one thread.
struct TeensyTelemetry {
    bool orientation_valid = false, depth_valid = false, gps_valid = false;
    double qw = 0, qx = 0, qy = 0, qz = 0;
    double depth_m = 0, pressure_mbar = 0, temperature_c = 0;
    double latitude = 0, longitude = 0;
    double motor_rpm[2] = {};
    long encoder[2] = {}, encoder_index[2] = {};
};

class TeensyBoard {
public:
    TeensyBoard();
    ~TeensyBoard();
    TeensyBoard(const TeensyBoard&) = delete;
    TeensyBoard& operator=(const TeensyBoard&) = delete;
    // Opens a USB CDC serial device at 115200 baud. No movement is commanded.
    std::string connect(const std::string& device);
    void disconnect();
    bool is_connected() const;
    // Reads available telemetry and sends the current command every 100 ms.
    // Call at least every 100 ms; firmware stops outputs if commands stop.
    std::string update();
    // Returns an error until a complete frame is received, or if it is stale.
    std::string read_telemetry(TeensyTelemetry& out) const;
    // Channels 0..7, pulse width 1100..1900 us; 1488 is firmware neutral.
    std::string set_thruster(unsigned channel, unsigned pulse_us);
    // Set all eight together. These are transmitted on the next update().
    std::string set_thrusters(const std::array<unsigned, 8>& pulse_us);
    // Disabled by default. Must be refreshed by the application safety logic.
    // The Teensy independently times out this enable signal.
    void set_safety(bool enabled);
    // Neutralizes all thrusters on the next update().
    void stop();
private:
    int fd_ = -1;
    std::string rx_;
    TeensyTelemetry telemetry_;
    bool have_telemetry_ = false;
    bool safety_enabled_ = false;
    std::chrono::steady_clock::time_point last_telemetry_, last_command_;
    std::array<unsigned, 8> thrusters_;
};
