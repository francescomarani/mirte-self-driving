#ifndef BARREL_CONTROLLER__AVOIDANCE_HPP_
#define BARREL_CONTROLLER__AVOIDANCE_HPP_

#include <vector>

namespace barrel_controller
{

struct AvoidanceConfig
{
  double cruise_speed{0.17};       ///< Forward speed with a free road [m/s]
  double turn_rate{0.3};           ///< Turning speed next to a barrel [rad/s]
  double turn_speed_factor{0.6};   ///< Part of the cruise speed kept while turning [-]
  double detection_radius{0.7};    ///< Barrels farther than this are ignored [m]
};

/// Position in the robot frame: x forward, y left [m].
struct Point
{
  double x;
  double y;
};

struct Velocity
{
  double linear{0.0};   ///< [m/s]
  double angular{0.0};  ///< Positive to the left [rad/s]
};

/// Drives straight on a free road and turns away from the closest barrel ahead.
Velocity avoidBarrels(const std::vector<Point> & barrels, const AvoidanceConfig & config = {});

}  // namespace barrel_controller

#endif  // BARREL_CONTROLLER__AVOIDANCE_HPP_
