#include "barrel_controller/avoidance.hpp"

#include <cmath>

namespace barrel_controller
{

// Only the closest barrel in front of the robot matters. If it is on the left the robot turns
// right, and the other way round. It slows down while turning.
Velocity avoidBarrels(const std::vector<Point> & barrels, const AvoidanceConfig & config)
{
  const Point * closest = nullptr;
  double closest_distance = config.detection_radius;
  for (const auto & barrel : barrels) {
    const double distance = std::hypot(barrel.x, barrel.y);
    if (barrel.x > 0.0 && distance <= closest_distance) {
      closest = &barrel;
      closest_distance = distance;
    }
  }

  if (closest == nullptr) {
    return {config.cruise_speed, 0.0};
  }
  const double turn_rate = closest->y > 0.0 ? -config.turn_rate : config.turn_rate;
  return {config.turn_speed_factor * config.cruise_speed, turn_rate};
}

}  // namespace barrel_controller
