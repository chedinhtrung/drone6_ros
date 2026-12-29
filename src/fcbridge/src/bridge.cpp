#include <atomic>
#include <chrono>
#include <cmath>
#include <poll.h>
#include <rclcpp/publisher.hpp>
#include <thread>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "drone6_bridge/fc_uart.h"
#include "drone6_bridge/message_helpers.h"

#include "tf2/LinearMath/Quaternion.h"

using namespace std::chrono_literals;

class BridgeNode : public rclcpp::Node {
private: 
  /// FC clock minus host clock in microseconds, modulo 2^32
  uint32_t time_offset = 0;
  bool time_synced = false;
public:
  BridgeNode() : Node("fcbridge") {
    msg_parser_ = RPiFrameParser();
    fc_odom_pub = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    imu_pub = create_publisher<sensor_msgs::msg::Imu>("/imu", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    if (uart_.works) {
      rx_thread_ = std::thread([this]() { rx_loop(); });
      sync_timer_ = create_wall_timer(1s, [this]() { send_timesync_request(); });
    }
  }

  ~BridgeNode() {
    running_ = false;
    if (rx_thread_.joinable()) {
      rx_thread_.join();
    }
  }

private:
  /// runs in its own thread: sleeps until the UART has data, then parses it
  void rx_loop() {
    pollfd pfd{uart_.fd(), POLLIN, 0};
    while (running_) {
      // the timeout is only there to check running_ regularly
      if (poll(&pfd, 1, 100) <= 0) {
        continue;
      }
      if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        RCLCPP_ERROR(get_logger(), "UART port failed, stopped reading");
        return;
      }

      // read from the UART port
      uint8_t buf[512];
      int n_read;
      while (running_ && (n_read = uart_.read_bytes(buf, sizeof(buf))) > 0) {
        const uint32_t t_arrival = static_cast<uint32_t>(host_time_us());
        for (int i = 0; i < n_read; ++i) {
          if (!msg_parser_.write(buf[i])) {
            continue; // parse until we got a valid frame
          }

          // publish the eskf state
          switch (msg_parser_.type) {

            case RPiMessageType::ESKF_STATE: {
              ESKFStatePayload pl;
              if (msg_parser_.read(pl)) {
                NominalState n = unpack(pl);
                publish(n, fc_to_host_time(pl.timestamp_us));
              }
              break;
            }

            case RPiMessageType::RAW_IMU: {
              IMUPayload imu_payload;
              if (msg_parser_.read(imu_payload)) {
                ImuData imu_data = unpack(imu_payload);
                publish(imu_data);
              }
              break;
            }

            case RPiMessageType::TIMESYNC: {
              TimeSyncPacket sync;
              if (msg_parser_.read(sync)) {
                update_time_offset(sync, t_arrival);
              }
              break;
            }
            default:
              break;
          }
        }
      }
    }
  }

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr fc_odom_pub;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  RPiFrameParser msg_parser_;
  FC_UART uart_{};
  std::atomic<bool> running_{true};
  std::thread rx_thread_;
  rclcpp::TimerBase::SharedPtr sync_timer_;
  uint32_t dropped_imu_ = 0; // IMU samples with an impossible timestamp
  int64_t last_imu_ns_ = 0;  // timestamp of the last published IMU sample

  /// CLOCK_MONOTONIC, the same clock as the V4L2 camera frame timestamps.
  int64_t host_time_us() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  /// ask the FC for its time, the reply is handled in rx_loop()
  void send_timesync_request() {
    uint8_t frame[sizeof(TimeSyncPacket) + 4];
    TimeSyncPacket sync{};
    sync.host_t_send = static_cast<uint32_t>(host_time_us());
    const size_t len = build_msg_frame(sync, RPiMessageType::TIMESYNC, frame,
                                       sizeof(frame));
    if (!uart_.write_bytes(frame, len)) {
      RCLCPP_WARN(get_logger(), "Failed to send the time sync request");
    }
  }

  /// PTP-style offset from the 4 timestamps of a sync exchange.
  /// host_t_send must be the low 32 bits of host_time_us().
  /// Unsigned arithmetic keeps this correct when either clock wraps.
  void update_time_offset(const TimeSyncPacket &sync, uint32_t host_t_recv) {
    const uint32_t d_request = sync.client_t_recv - sync.host_t_send; // offset + delay
    const uint32_t d_reply = sync.client_t_send - host_t_recv; // offset - delay

    // A slow exchange was held up on one side, so its offset is wrong. Keep the old one.
    const int32_t round_trip = static_cast<int32_t>(d_request - d_reply);
    if (round_trip > 3000) {
      RCLCPP_WARN(get_logger(), "Ignored a slow time sync, round trip %.1f ms",
                  round_trip * 1e-3);
      return;
    }

    // average the two, assuming the delay is the same both ways
    time_offset = d_request + static_cast<int32_t>(d_reply - d_request) / 2;
    time_synced = true;
  }

  /// convert an FC timestamp to host time
  rclcpp::Time fc_to_host_time(uint32_t fc_us) {
    if (!time_synced) {
      return rclcpp::Time(host_time_us() * 1000);
    }
    // only the low 32 bits are known, take the full time closest to now
    const int64_t now_us = host_time_us();
    const uint32_t host_us = fc_us - time_offset;
    const int32_t age_us =
        static_cast<int32_t>(static_cast<uint32_t>(now_us) - host_us);
    return rclcpp::Time((now_us - age_us) * 1000);
  }

  void publish(const NominalState &n, const rclcpp::Time &stamp) {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "odom";
    msg.child_frame_id = "base_link";

    // Caution: NED to ENU
    msg.pose.pose.position.x = n.p.y;
    msg.pose.pose.position.y = n.p.x;
    msg.pose.pose.position.z = -n.p.z;

    msg.twist.twist.linear.x = n.v.y;
    msg.twist.twist.linear.y = n.v.x;
    msg.twist.twist.linear.z = -n.v.z;

    tf2::Quaternion q_ned_body(n.q.x, n.q.y, n.q.z, n.q.w);

    tf2::Quaternion q_enu_ned(0.70710678118, 0.70710678118, 0.0, 0.0);

    tf2::Quaternion q_enu_body = q_enu_ned * q_ned_body;
    q_enu_body.normalize();

    msg.pose.pose.orientation.x = q_enu_body.x();
    msg.pose.pose.orientation.y = q_enu_body.y();
    msg.pose.pose.orientation.z = q_enu_body.z();
    msg.pose.pose.orientation.w = q_enu_body.w();

    geometry_msgs::msg::TransformStamped tf_msg;

    tf_msg.header.stamp = msg.header.stamp;
    tf_msg.header.frame_id = "odom";
    tf_msg.child_frame_id = "base_link";

    tf_msg.transform.translation.x = msg.pose.pose.position.x;
    tf_msg.transform.translation.y = msg.pose.pose.position.y;
    tf_msg.transform.translation.z = msg.pose.pose.position.z;

    tf_msg.transform.rotation = msg.pose.pose.orientation;

    tf_broadcaster_->sendTransform(tf_msg);

    fc_odom_pub->publish(msg);
  }

  void publish(const ImuData &imud){
    const rclcpp::Time stamp = fc_to_host_time(imud.timestamp);

    // A corrupted message can pass the checksum. One sample with a wrong
    // timestamp is enough to crash the VIO
    const int64_t age_us = host_time_us() - stamp.nanoseconds() / 1000;
    if (age_us < -20000 || age_us > 1000000) {
      ++dropped_imu_;
      RCLCPP_WARN(get_logger(), "Dropped an IMU sample, %.3f s old (%u dropped so far)",
                  age_us * 1e-6, dropped_imu_);
      return;
    }

    // A new time offset can move the timestamps back a few ms. The VIO cannot
    // handle time going backwards, so skip samples until it has caught up.
    if (stamp.nanoseconds() <= last_imu_ns_) {
      RCLCPP_WARN(get_logger(), "IMU time went back %.1f ms, skipped a sample",
                  (last_imu_ns_ - stamp.nanoseconds()) * 1e-6);
      return;
    }
    last_imu_ns_ = stamp.nanoseconds();

    sensor_msgs::msg::Imu imu_msg;

    imu_msg.header.stamp = stamp;
    /// attention: NED to ENU
    imu_msg.angular_velocity.x = imud.gyro.y;
    imu_msg.angular_velocity.y = imud.gyro.x;
    imu_msg.angular_velocity.z = -imud.gyro.z;

    constexpr double MPS2_PER_G = 9.81;
    imu_msg.linear_acceleration.x = imud.accel.y * MPS2_PER_G;
    imu_msg.linear_acceleration.y = imud.accel.x * MPS2_PER_G;
    imu_msg.linear_acceleration.z = -imud.accel.z * MPS2_PER_G;
    
    imu_pub->publish(imu_msg);
  }

};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BridgeNode>());
  rclcpp::shutdown();
  return 0;
}
