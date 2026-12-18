#include <chrono>
#include <limits>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include "teensy_board.h"

using namespace std::chrono_literals;

class TeensyNavNode : public rclcpp::Node {
public:
    TeensyNavNode() : Node("teensy_nav_node") {
        port_ = declare_parameter<std::string>("serial_port", "/dev/ttyACM0");
        imu_frame_ = declare_parameter<std::string>("imu_frame_id", "imu_link");
        gps_frame_ = declare_parameter<std::string>("gps_frame_id", "gps_link");
        safety_sub_ = create_subscription<std_msgs::msg::Bool>(
            "/safety", 10, [this](const std_msgs::msg::Bool& msg) {
                safety_requested_ = msg.data;
                if (!msg.data) board_.set_safety(false);
            });
        heartbeat_sub_ = create_subscription<std_msgs::msg::Empty>(
            "/timer", 10, [this](const std_msgs::msg::Empty&) {
                heartbeat_received_ = true;
                last_heartbeat_ = std::chrono::steady_clock::now();
            });
        const auto qos = rclcpp::SensorDataQoS();
        gps_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>("/nav/gps", qos);
        imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/nav/state", qos);
        depth_pub_ = create_publisher<std_msgs::msg::Float32>("/nav/depth", qos);
        io_timer_ = create_wall_timer(20ms, [this] { poll(); });
        publish_timer_ = create_wall_timer(100ms, [this] { publish(); });
    }
private:
    void poll() {
        const auto tick = std::chrono::steady_clock::now();
        const bool heartbeat_ok = heartbeat_received_ && tick - last_heartbeat_ < 1s;
        if (!heartbeat_ok && safety_requested_) {
            safety_requested_ = false;
            RCLCPP_WARN(get_logger(), "Heartbeat missing or timed out; safety disabled. Send /safety true again after heartbeat resumes.");
        }
        board_.set_safety(safety_requested_ && heartbeat_ok);
        if (!board_.is_connected()) {
            auto now = std::chrono::steady_clock::now();
            if (now < next_connect_) return;
            next_connect_ = now + 2s;
            const auto error = board_.connect(port_);
            if (!error.empty()) { RCLCPP_WARN(get_logger(), "Cannot connect to %s: %s", port_.c_str(), error.c_str()); return; }
            RCLCPP_INFO(get_logger(), "Connected to %s", port_.c_str());
            have_received_ = false;
            safety_requested_ = false;
            board_.set_safety(false);
            connected_at_ = now;
        }
        const auto error = board_.update();
        if (!error.empty()) {
            RCLCPP_WARN(get_logger(), "Teensy serial error: %s; reconnecting", error.c_str());
            board_.disconnect();
            safety_requested_ = false;
            return;
        }
        TeensyTelemetry data;
        const auto telemetry_error = board_.read_telemetry(data);
        if (telemetry_error.empty()) have_received_ = true;
        else if (have_received_ || std::chrono::steady_clock::now() - connected_at_ > 10s) {
            RCLCPP_WARN(get_logger(), "Teensy telemetry unavailable or stale; reconnecting");
            board_.disconnect();
            safety_requested_ = false;
            have_received_ = false;
        }
    }
    void publish() {
        TeensyTelemetry t;
        if (!board_.read_telemetry(t).empty()) return;
        const auto stamp = now();
        if (t.orientation_valid) {
            sensor_msgs::msg::Imu msg;
            msg.header.stamp = stamp;
            msg.header.frame_id = imu_frame_;
            msg.orientation.w = t.qw; msg.orientation.x = t.qx;
            msg.orientation.y = t.qy; msg.orientation.z = t.qz;
            // Teensy firmware transmits orientation only.
            msg.angular_velocity_covariance[0] = -1.0;
            msg.linear_acceleration_covariance[0] = -1.0;
            imu_pub_->publish(msg);
        }
        if (t.gps_valid) {
            sensor_msgs::msg::NavSatFix msg;
            msg.header.stamp = stamp;
            msg.header.frame_id = gps_frame_;
            msg.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
            msg.status.service = 0; // Constellations used are not reported.
            msg.latitude = t.latitude; msg.longitude = t.longitude;
            msg.altitude = std::numeric_limits<double>::quiet_NaN();
            msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
            gps_pub_->publish(msg);
        }
        if (t.depth_valid) {
            std_msgs::msg::Float32 msg;
            msg.data = static_cast<float>(t.depth_m);
            depth_pub_->publish(msg);
        }
    }
    TeensyBoard board_;
    bool have_received_ = false, safety_requested_ = false, heartbeat_received_ = false;
    std::string port_, imu_frame_, gps_frame_;
    std::chrono::steady_clock::time_point next_connect_{}, connected_at_{}, last_heartbeat_{};
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr safety_sub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_sub_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr depth_pub_;
    rclcpp::TimerBase::SharedPtr io_timer_, publish_timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TeensyNavNode>());
    rclcpp::shutdown();
    return 0;
}
