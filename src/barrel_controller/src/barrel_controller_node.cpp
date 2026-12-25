#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "barrel_controller/avoidance.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

namespace barrel_controller
{

/// Steers between the barrels and stops for good when a person is close.
class BarrelControllerNode : public rclcpp::Node
{
public:
  BarrelControllerNode()
  : Node("barrel_controller"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    config_.cruise_speed = declare_parameter("cruise_speed", config_.cruise_speed);
    config_.turn_rate = declare_parameter("turn_rate", config_.turn_rate);
    config_.turn_speed_factor = declare_parameter("turn_speed_factor", config_.turn_speed_factor);
    config_.detection_radius = declare_parameter("detection_radius", config_.detection_radius);
    person_stop_area_ = declare_parameter("person_stop_area", 2500.0);

    velocity_publisher_ = create_publisher<geometry_msgs::msg::Twist>("/mirte/cmd_vel", 10);
    obstacle_subscription_ = create_subscription<vision_msgs::msg::Detection3DArray>(
      "/detections", 10,
      [this](const vision_msgs::msg::Detection3DArray::ConstSharedPtr & msg) {onObstacles(*msg);});
    person_subscription_ = create_subscription<vision_msgs::msg::Detection2DArray>(
      "/pedestrians", 10,
      [this](const vision_msgs::msg::Detection2DArray::ConstSharedPtr & msg) {onPersons(*msg);});
  }

private:
  // Moves the barrels from the camera frame to the robot frame and sends the new speed.
  // Without that transform left and right cannot be trusted, so the message is skipped.
  void onObstacles(const vision_msgs::msg::Detection3DArray & msg)
  {
    if (stopped_for_person_) {
      return;
    }

    geometry_msgs::msg::TransformStamped to_robot;
    try {
      to_robot = tf_buffer_.lookupTransform(
        "base_link", msg.header.frame_id, tf2::TimePointZero, tf2::durationFromSec(0.5));
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No robot pose: %s", error.what());
      return;
    }

    std::vector<Point> barrels;
    for (const auto & detection : msg.detections) {
      geometry_msgs::msg::PointStamped center;
      center.point = detection.bbox.center.position;
      tf2::doTransform(center, center, to_robot);
      barrels.push_back({center.point.x, center.point.y});
    }
    publish(avoidBarrels(barrels, config_));
  }

  // Stops the robot when a person is close. It never starts again by itself.
  void onPersons(const vision_msgs::msg::Detection2DArray & msg)
  {
    // The box in the image grows as the person gets closer.
    const bool person_close = std::any_of(
      msg.detections.begin(), msg.detections.end(), [this](const auto & detection) {
        return detection.bbox.size_x * detection.bbox.size_y > person_stop_area_;
      });
    if (person_close && !stopped_for_person_) {
      RCLCPP_INFO(get_logger(), "Person ahead, stopping.");
      stopped_for_person_ = true;
    }
    if (stopped_for_person_) {
      publish({});
    }
  }

  // Sends a velocity to the wheels.
  void publish(const Velocity & velocity)
  {
    geometry_msgs::msg::Twist twist;
    twist.linear.x = velocity.linear;
    twist.angular.z = velocity.angular;
    velocity_publisher_->publish(twist);
  }

  AvoidanceConfig config_;
  double person_stop_area_;  // [pixels^2]
  bool stopped_for_person_{false};
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_publisher_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr obstacle_subscription_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr person_subscription_;
};

}  // namespace barrel_controller

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<barrel_controller::BarrelControllerNode>());
  rclcpp::shutdown();
  return 0;
}
