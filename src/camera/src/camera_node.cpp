#include <chrono>
#include <cmath>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"

// Publishes the USB camera as mono8 images for the VIO.
// The images are stamped by the kernel in CLOCK_MONOTONIC, same as /imu.

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("camera");
  auto logger = node->get_logger();

  const auto device = node->declare_parameter<std::string>("device", "/dev/video0");
  const int width = node->declare_parameter<int>("width", 1280);
  const int height = node->declare_parameter<int>("height", 960);
  const int fps = node->declare_parameter<int>("fps", 60);
  // 60 fps from the camera, every 3rd frame published: 20 Hz
  const int publish_every = node->declare_parameter<int>("publish_every", 3);
  // must match the images used for the calibration
  const bool rotate_180 = node->declare_parameter<bool>("rotate_180", true);

  auto pub = node->create_publisher<sensor_msgs::msg::Image>("/cam0/image_raw", 10);
  // the camera's own JPEGs for recording, NOT rotated. Only sent if someone listens:
  // ros2 bag record /imu /cam0/jpeg
  auto jpeg_pub =
      node->create_publisher<sensor_msgs::msg::CompressedImage>("/cam0/jpeg", 10);

  cv::VideoCapture cap(device, cv::CAP_V4L2);
  if (!cap.isOpened()) {
    RCLCPP_ERROR(logger, "Could not open %s", device.c_str());
    return 1;
  }
  cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
  cap.set(cv::CAP_PROP_FRAME_WIDTH, width);
  cap.set(cv::CAP_PROP_FRAME_HEIGHT, height);
  cap.set(cv::CAP_PROP_FPS, fps);
  cap.set(cv::CAP_PROP_CONVERT_RGB, 0); // give us the raw JPEG

  cv::Mat jpeg, gray;
  bool first = true;

  for (int64_t count = 0; rclcpp::ok(); ++count) {
    if (!cap.grab()) {
      RCLCPP_ERROR(logger, "Camera stopped delivering frames");
      return 1;
    }
    if (count % publish_every != 0) {
      continue;
    }

    // kernel timestamp of the frame we just grabbed
    const int64_t stamp_us = std::llround(cap.get(cv::CAP_PROP_POS_MSEC) * 1000.0);

    if (!cap.retrieve(jpeg)) {
      continue;
    }
    cv::imdecode(jpeg, cv::IMREAD_GRAYSCALE, &gray);
    if (gray.cols != width || gray.rows != height) {
      RCLCPP_WARN(logger, "Skipped a bad frame (%dx%d)", gray.cols, gray.rows);
      continue;
    }

    if (first) {
      const int64_t now_us = std::chrono::duration_cast<std::chrono::microseconds>(
                                 std::chrono::steady_clock::now().time_since_epoch())
                                 .count();
      const double age_ms = (now_us - stamp_us) / 1000.0;
      RCLCPP_INFO(logger, "First frame %dx%d, %.1f ms old", width, height, age_ms);
      if (age_ms < 0.0 || age_ms > 1000.0) {
        RCLCPP_ERROR(logger, "Frame timestamps are not in CLOCK_MONOTONIC!");
        return 1;
      }
      first = false;
    }

    sensor_msgs::msg::Image msg;
    msg.header.stamp = rclcpp::Time(stamp_us * 1000);
    msg.header.frame_id = "cam0";
    msg.width = width;
    msg.height = height;
    msg.encoding = "mono8";
    msg.step = width;
    msg.data.resize(static_cast<size_t>(width) * height);

    cv::Mat out(height, width, CV_8UC1, msg.data.data());
    if (rotate_180) {
      cv::flip(gray, out, -1);
    } else {
      gray.copyTo(out);
    }
    pub->publish(msg);

    if (jpeg_pub->get_subscription_count() > 0) {
      sensor_msgs::msg::CompressedImage jpeg_msg;
      jpeg_msg.header = msg.header;
      jpeg_msg.format = "jpeg";
      jpeg_msg.data.assign(jpeg.datastart, jpeg.dataend);
      jpeg_pub->publish(jpeg_msg);
    }
  }

  rclcpp::shutdown();
  return 0;
}
