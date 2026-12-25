#include "pcl_obstacle_detector/obstacle_extraction.hpp"

#include <pcl/common/centroid.h>
#include <pcl/common/common.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>

#include <cmath>

namespace pcl_obstacle_detector
{
namespace
{

// Keeps the part of the cloud that matters for driving: near enough, and inside the road.
// Points without a valid depth are dropped here as well.
Cloud::Ptr crop(const Cloud & cloud, const ExtractionConfig & config)
{
  auto cropped = pcl::make_shared<Cloud>();
  for (const auto & point : cloud) {
    const bool valid = std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
    if (valid && point.z >= 0.0F && point.z <= config.max_depth &&
      point.x >= config.min_lateral && point.x <= config.max_lateral)
    {
      cropped->push_back(point);
    }
  }
  return cropped;
}

// Keeps one point per small cube. The shapes stay the same and the next steps get much faster.
Cloud::Ptr downsample(const Cloud::ConstPtr & cloud, const ExtractionConfig & config)
{
  auto downsampled = pcl::make_shared<Cloud>();
  pcl::VoxelGrid<pcl::PointXYZ> grid;
  grid.setInputCloud(cloud);
  grid.setLeafSize(config.voxel_size, config.voxel_size, config.voxel_size);
  grid.filter(*downsampled);
  return downsampled;
}

// Finds the floor and removes it, so that only things standing on it are left.
// Only planes that are almost horizontal count as floor. A search for any plane sometimes
// misses it, and the floor left behind looks like an obstacle right in front of the robot.
Cloud::Ptr removeGround(const Cloud::ConstPtr & cloud, const ExtractionConfig & config)
{
  pcl::SACSegmentation<pcl::PointXYZ> segmentation;
  segmentation.setOptimizeCoefficients(true);
  segmentation.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
  segmentation.setAxis(Eigen::Vector3f::UnitY());  // the camera is mounted level
  segmentation.setEpsAngle(config.max_ground_tilt);
  segmentation.setMethodType(pcl::SAC_RANSAC);
  segmentation.setMaxIterations(config.ransac_iterations);
  segmentation.setDistanceThreshold(config.ground_tolerance);
  segmentation.setInputCloud(cloud);

  auto ground = pcl::make_shared<pcl::PointIndices>();
  pcl::ModelCoefficients plane;
  segmentation.segment(*ground, plane);

  auto remaining = pcl::make_shared<Cloud>();
  pcl::ExtractIndices<pcl::PointXYZ> extract;
  extract.setInputCloud(cloud);
  extract.setIndices(ground);
  extract.setNegative(true);
  extract.filter(*remaining);
  return remaining;
}

// Groups points that are close to each other. Each group is one object.
std::vector<pcl::PointIndices> cluster(
  const Cloud::ConstPtr & cloud, const ExtractionConfig & config)
{
  auto tree = pcl::make_shared<pcl::search::KdTree<pcl::PointXYZ>>();
  tree->setInputCloud(cloud);

  std::vector<pcl::PointIndices> clusters;
  pcl::EuclideanClusterExtraction<pcl::PointXYZ> extraction;
  extraction.setClusterTolerance(config.cluster_tolerance);
  extraction.setMinClusterSize(config.min_cluster_size);
  extraction.setMaxClusterSize(config.max_cluster_size);
  extraction.setSearchMethod(tree);
  extraction.setInputCloud(cloud);
  extraction.extract(clusters);
  return clusters;
}

// Describes a group of points by its centre and its size.
Obstacle boundingBox(const Cloud & cloud, const pcl::PointIndices & indices)
{
  Eigen::Vector4f mean, min, max;
  pcl::compute3DCentroid(cloud, indices, mean);
  pcl::getMinMax3D(cloud, indices, min, max);
  return {mean.head<3>(), (max - min).head<3>()};
}

}  // namespace

std::vector<Obstacle> extractObstacles(
  const Cloud::ConstPtr & cloud, const ExtractionConfig & config)
{
  const auto nearby = downsample(crop(*cloud, config), config);
  if (nearby->empty()) {
    return {};
  }
  const auto objects = removeGround(nearby, config);
  if (objects->empty()) {
    return {};
  }

  std::vector<Obstacle> obstacles;
  for (const auto & indices : cluster(objects, config)) {
    obstacles.push_back(boundingBox(*objects, indices));
  }
  return obstacles;
}

}  // namespace pcl_obstacle_detector
