#ifndef PCL_OBSTACLE_DETECTOR__OBSTACLE_EXTRACTION_HPP_
#define PCL_OBSTACLE_DETECTOR__OBSTACLE_EXTRACTION_HPP_

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Core>
#include <vector>

namespace pcl_obstacle_detector
{

using Cloud = pcl::PointCloud<pcl::PointXYZ>;

/// Settings of the pipeline. Axes are those of the camera: x right, y down, z forward.
struct ExtractionConfig
{
  float max_depth{2.0F};           ///< Farthest point kept, along z [m]
  float min_lateral{-1.0F};        ///< Leftmost point kept, along x [m]
  float max_lateral{1.5F};         ///< Rightmost point kept, along x [m]
  float voxel_size{0.005F};        ///< Point spacing after downsampling [m]
  float ground_tolerance{0.01F};   ///< Distance from the plane that still counts as floor [m]
  float max_ground_tilt{0.26F};    ///< Largest angle between floor and camera axis [rad]
  int ransac_iterations{200};      ///< Fewer iterations sometimes leave strips of floor behind
  float cluster_tolerance{0.01F};  ///< Largest gap between two points of one object [m]
  int min_cluster_size{5};         ///< Smaller clusters are noise [points]
  int max_cluster_size{25000};     ///< Larger clusters are ignored [points]
};

/// Axis-aligned box around one obstacle, in the camera frame.
struct Obstacle
{
  Eigen::Vector3f center;  ///< Mean of the points [m]
  Eigen::Vector3f size;    ///< Extent along x, y and z [m]
};

/// Finds the objects standing on the floor in one depth-camera cloud.
///
/// Steps: crop, voxel grid, removal of the floor plane (RANSAC), Euclidean clustering, boxes.
std::vector<Obstacle> extractObstacles(
  const Cloud::ConstPtr & cloud, const ExtractionConfig & config = {});

}  // namespace pcl_obstacle_detector

#endif  // PCL_OBSTACLE_DETECTOR__OBSTACLE_EXTRACTION_HPP_
