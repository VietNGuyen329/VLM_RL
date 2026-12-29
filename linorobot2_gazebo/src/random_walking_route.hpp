#ifndef LINOROBOT2_GAZEBO__RANDOM_WALKING_ROUTE_HPP_
#define LINOROBOT2_GAZEBO__RANDOM_WALKING_ROUTE_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <random>
#include <vector>

namespace linorobot2_gazebo
{

// Simulation-only oval in world metres, inside the existing bookstore walking
// rectangle. Dense samples keep the plugin's linear interpolation smooth.
template<typename Waypoint>
std::vector<Waypoint> make_random_walking_route(std::mt19937 & rng)
{
  const auto uniform = [&rng](double low, double high) {
      return std::uniform_real_distribution<double>(low, high)(rng);
    };
  constexpr double minimum_duration = 900.0;  // Simulated seconds before closure.
  constexpr double acceleration = 0.3;  // m/s^2 during speed transitions.
  constexpr std::size_t samples_per_lap = 256;
  const double pi = std::acos(-1.0);
  const double phase = uniform(-pi, pi);
  const double direction = uniform(0.0, 1.0) < 0.5 ? -1.0 : 1.0;
  std::vector<Waypoint> oval;
  for (std::size_t index = 0; index < samples_per_lap; ++index) {
    const double angle = phase + direction * 2.0 * pi * index / samples_per_lap;
    // Tangent heading follows the curve; no stationary turns or reversals.
    oval.push_back({0.0, 2.5 + 1.9 * std::cos(angle), -2.5 + 3.0 * std::sin(angle),
      std::atan2(direction * 3.0 * std::cos(angle),
      -direction * 1.9 * std::sin(angle))});
  }
  oval.push_back(oval.front());

  // Two laps per level leave >=10 s at the target speed after the ramp.
  // Shuffle complete sets so every speed occurs in each sequence.
  std::array<double, 6> speed_levels{0.8, 1.0, 1.2, 1.4, 1.6, 1.8};  // m/s.
  std::shuffle(speed_levels.begin(), speed_levels.end(), rng);
  std::size_t speed_index = 0;
  const double initial_speed = speed_levels.front();
  double current_speed = initial_speed;
  double elapsed = 0.0;
  std::vector<Waypoint> waypoints{oval.front()};
  const auto append_speed_stage = [&](double target_speed) {
      for (int lap = 0; lap < 2; ++lap) {
        for (std::size_t index = 1; index < oval.size(); ++index) {
          const double distance = std::hypot(oval[index].x - oval[index - 1].x,
            oval[index].y - oval[index - 1].y);
          // v_next^2 = v^2 + 2*a*distance; average speed sets segment time.
          const double next_speed = target_speed >= current_speed ?
            std::min(target_speed,
            std::sqrt(current_speed * current_speed + 2.0 * acceleration * distance)) :
            std::max(target_speed,
            std::sqrt(std::max(0.0,
            current_speed * current_speed - 2.0 * acceleration * distance)));
          elapsed += 2.0 * distance / (current_speed + next_speed);
          current_speed = next_speed;
          auto waypoint = oval[index];
          waypoint.time = elapsed;
          waypoints.push_back(waypoint);
        }
      }
    };

  while (elapsed < minimum_duration) {
    append_speed_stage(speed_levels[speed_index]);
    ++speed_index;
    if (speed_index == speed_levels.size()) {
      std::shuffle(speed_levels.begin(), speed_levels.end(), rng);
      speed_index = 0;
    }
  }

  // Restore the initial speed as well as position/heading at the loop seam.
  append_speed_stage(initial_speed);
  return waypoints;
}

}  // namespace linorobot2_gazebo

#endif  // LINOROBOT2_GAZEBO__RANDOM_WALKING_ROUTE_HPP_
