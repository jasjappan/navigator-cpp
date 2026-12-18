#include "teensy_board.h"
#include <cerrno>
#include <cmath>
#include <cstring>
#include <sstream>
#include <vector>
#if defined(__linux__) || defined(__APPLE__)
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace {
std::string error(const char* what) { return std::string(what) + ": " + std::strerror(errno); }
bool parse(const std::string& frame, TeensyTelemetry& t) {
    std::string s = frame;
    for (char& c : s) if (c == '|' || c == ',') c = ' ';
    std::istringstream in(s);
    double v[15];
    for (double& n : v) if (!(in >> n) || !std::isfinite(n)) return false;
    std::string extra; if (in >> extra) return false;
    t.orientation_valid = v[0] != 9999 && v[1] != 9999 && v[2] != 9999 && v[3] != 9999;
    t.qw=v[0]; t.qx=v[1]; t.qy=v[2]; t.qz=v[3];
    t.depth_valid = v[4] != 9999 && v[5] != 9999 && v[6] != 9999;
    t.depth_m=v[4]; t.pressure_mbar=v[5]; t.temperature_c=v[6];
    t.motor_rpm[0]=v[7]; t.motor_rpm[1]=v[8];
    t.gps_valid = v[9] != 9999 && v[10] != 9999 && std::abs(v[9]) <= 90 && std::abs(v[10]) <= 180;
    t.latitude=v[9]; t.longitude=v[10];
    for (int i=11;i<15;++i) if (v[i] < -2147483648.0 || v[i] > 2147483647.0 || std::trunc(v[i]) != v[i]) return false;
    t.encoder[0]=static_cast<long>(v[11]); t.encoder_index[0]=static_cast<long>(v[12]);
    t.encoder[1]=static_cast<long>(v[13]); t.encoder_index[1]=static_cast<long>(v[14]);
    return true;
}
}
TeensyBoard::TeensyBoard() { stop(); }
TeensyBoard::~TeensyBoard() { disconnect(); }
std::string TeensyBoard::connect(const std::string& device) {
#if defined(__linux__) || defined(__APPLE__)
    disconnect(); stop();
    fd_ = open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) return error("open serial device");
    termios cfg{};
    if (tcgetattr(fd_, &cfg) != 0) { auto e=error("tcgetattr"); disconnect(); return e; }
    cfmakeraw(&cfg); cfsetispeed(&cfg, B115200); cfsetospeed(&cfg, B115200);
    cfg.c_cflag |= CLOCAL | CREAD; cfg.c_cflag &= ~(CSTOPB | PARENB | CSIZE); cfg.c_cflag |= CS8;
    if (tcsetattr(fd_, TCSANOW, &cfg) != 0) { auto e=error("tcsetattr"); disconnect(); return e; }
    rx_.clear(); have_telemetry_=false; last_command_ = {};
    return {};
#else
    (void)device; return "USB serial is supported on Linux and macOS only";
#endif
}
void TeensyBoard::disconnect() {
#if defined(__linux__) || defined(__APPLE__)
    if (fd_ >= 0) close(fd_);
#endif
    fd_=-1; have_telemetry_=false; safety_enabled_=false; rx_.clear(); stop();
}
bool TeensyBoard::is_connected() const { return fd_ >= 0; }
void TeensyBoard::stop() { thrusters_.fill(1488); }
void TeensyBoard::set_safety(bool enabled) { if (!enabled && safety_enabled_) stop(); safety_enabled_=enabled; }
std::string TeensyBoard::set_thruster(unsigned channel, unsigned pulse_us) {
    if (channel >= 8 || pulse_us < 1100 || pulse_us > 1900) return "invalid thruster channel or pulse width";
    thrusters_[channel]=pulse_us; return {};
}
std::string TeensyBoard::set_thrusters(const std::array<unsigned,8>& values) {
    for (auto v: values) if (v < 1100 || v > 1900) return "invalid thruster pulse width";
    thrusters_=values; return {};
}
std::string TeensyBoard::read_telemetry(TeensyTelemetry& out) const {
    if (fd_ < 0) return "Teensy not connected";
    if (!have_telemetry_ || std::chrono::steady_clock::now()-last_telemetry_ > std::chrono::seconds(1)) return "Teensy telemetry unavailable or stale";
    out=telemetry_; return {};
}
std::string TeensyBoard::update() {
#if defined(__linux__) || defined(__APPLE__)
    if (fd_ < 0) return "Teensy not connected";
    char buf[512]; ssize_t n;
    while ((n=read(fd_,buf,sizeof(buf))) > 0) {
        for (ssize_t i=0;i<n;++i) {
            char c=buf[i];
            if (c=='<') rx_.clear();
            else if (c=='>') { TeensyTelemetry t; if (parse(rx_,t)) { telemetry_=t; have_telemetry_=true; last_telemetry_=std::chrono::steady_clock::now(); } rx_.clear(); }
            else if (rx_.size()<512) rx_+=c; else rx_.clear();
        }
    }
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) return error("read serial device");
    auto now=std::chrono::steady_clock::now();
    if (now-last_command_ >= std::chrono::milliseconds(100)) {
        std::ostringstream cmd; cmd << (safety_enabled_ ? "<SAFE:1>" : "<SAFE:0>"); cmd << "<CTRL:0,0"; for (auto v:thrusters_) cmd << ',' << (safety_enabled_ ? v : 1488); cmd << '>';
        auto s=cmd.str(); ssize_t written=write(fd_,s.data(),s.size());
        if (written != static_cast<ssize_t>(s.size())) return written < 0 ? error("write serial device") : "partial serial write";
        last_command_=now;
    }
    return {};
#else
    return "USB serial is supported on Linux and macOS only";
#endif
}
