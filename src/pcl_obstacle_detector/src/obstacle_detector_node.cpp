#include <pcl_conversions/pcl_conversions.h>

#include <memory>

#include "pcl_obstacle_detector/obstacle_extraction.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

namespace pcl_obstacle_detector
{

/// Turns every depth-camera cloud into a list of 3D boxes, one for each obstacle.
class ObstacleDetectorNode : public rclcpp::Node
{
public:
  ObstacleDetectorNode()
  : Node("obstacle_detector")
  {
    config_.max_depth = declare_parameter("max_depth", config_.max_depth);
    config_.voxel_size = declare_parameter("voxel_size", config_.voxel_size);
    config_.ground_tolerance = declare_parameter("ground_tolerance", config_.ground_tolerance);
    config_.max_ground_tilt = declare_parameter("max_ground_tilt", config_.max_ground_tilt);
    config_.cluster_tolerance = declare_parameter("cluster_tolerance", config_.cluster_tolerance);
    config_.min_cluster_size = declare_parameter("min_cluster_size", config_.min_cluster_size);

    publisher_ = create_publisher<vision_msgs::msg::Detection3DArray>("/detections", 10);
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/mirte/camera_depth/points", 1,
      [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg) {onPointCloud(*msg);});
  }

private:
  // Runs once per camera frame: convert the message, find the obstacles, publish their boxes.
  void onPointCloud(const sensor_msgs::msg::PointCloud2 & msg)
  {
    auto cloud = pcl::make_shared<Cloud>();
    pcl::fromROSMsg(msg, *cloud);

    vision_msgs::msg::Detection3DArray detections;
    detections.header = msg.header;
    for (const auto & obstacle : extractObstacles(cloud, config_)) {
      vision_msgs::msg::Detection3D detection;
      detection.header = msg.header;
      detection.bbox.center.position.x = obstacle.center.x();
      detection.bbox.center.position.y = obstacle.center.y();
      detection.bbox.center.position.z = obstacle.center.z();
      detection.bbox.size.x = obstacle.size.x();
      detection.bbox.size.y = obstacle.size.y();
      detection.bbox.size.z = obstacle.size.z();
      detections.detections.push_back(detection);
    }
    publisher_->publish(detections);
  }

  ExtractionConfig config_;
  rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};

}  // namespace pcl_obstacle_detector

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<pcl_obstacle_detector::ObstacleDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
