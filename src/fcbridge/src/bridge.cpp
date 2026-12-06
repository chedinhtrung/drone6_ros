#include <chrono>
#include <cmath>
#include <rclcpp/publisher.hpp>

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
public:
  BridgeNode() : Node("fcbridge") {
    msg_parser_ = RPiFrameParser();
    fc_odom_pub = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    imu_pub = create_publisher<sensor_msgs::msg::Imu>("/imu", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    timer_ = create_wall_timer(1ms, [this]() {
      // read from the UART port
      uint8_t buf[512];
      int n_read;
      while (uart_.works && (n_read = uart_.read_bytes(buf, sizeof(buf))) > 0) {
        for (int i = 0; i < n_read; ++i) {
          if (!msg_parser_.parse_byte(buf[i])) {
            continue; // parse until we got a valid frame
          }

          // publish the eskf state
          switch (msg_parser_.type) {

            case RPiMessageType::ESKF_STATE: {
              ESKFStatePayload pl;
              if (msg_parser_.unpack_payload(pl)) {
                NominalState n = unpack(pl);
                publish(n);
              }
              break;
            }

            case RPiMessageType::RAW_IMU: {
              IMUPayload imu_payload;
              if (msg_parser_.unpack_payload(imu_payload)) {
                ImuData imu_data = unpack(imu_payload);
                publish(imu_data);
              }
              break;
            }
            default:
              break;
          }
        }
      }
    });
  }

private:
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr fc_odom_pub;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
  RPiFrameParser msg_parser_;
  FC_UART uart_{};

  void publish(const NominalState &n) {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = now();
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
    sensor_msgs::msg::Imu imu_msg;

    /// attention: NED to ENU
    imu_msg.angular_velocity.x = imud.gyro.y;
    imu_msg.angular_velocity.y = imud.gyro.x;
    imu_msg.angular_velocity.z = -imud.gyro.z;

    imu_msg.linear_acceleration.x = imud.accel.y;
    imu_msg.linear_acceleration.y = imud.accel.x;
    imu_msg.linear_acceleration.z = -imud.accel.z;
    
    imu_pub->publish(imu_msg);
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BridgeNode>());
  rclcpp::shutdown();
  return 0;
}
