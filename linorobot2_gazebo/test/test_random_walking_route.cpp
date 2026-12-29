#include <cassert>
#include <cmath>
#include <iostream>
#include <random>

#include "../src/random_walking_route.hpp"

struct Waypoint
{
  double time;
  double x;
  double y;
  double yaw;
};

int main()
{
  for (unsigned int seed = 0; seed < 100; ++seed) {
    std::mt19937 rng(seed);
    const auto route = linorobot2_gazebo::make_random_walking_route<Waypoint>(rng);
    assert(route.size() > 100);
    assert(route.front().time == 0.0);
    assert(route.back().time >= 900.0);
    assert(route.front().x == route.back().x);
    assert(route.front().y == route.back().y);
    assert(route.front().yaw == route.back().yaw);
    std::array<bool, 6> speeds_seen{};
    std::vector<double> speeds;
    std::vector<double> durations;
    std::vector<double> headings;
    double held_speed = 0.0;
    double held_travel_time = 0.0;
    const auto angle_difference = [](double from, double to) {
        return std::atan2(std::sin(to - from), std::cos(to - from));
      };
    for (std::size_t index = 1; index < route.size(); ++index) {
      const auto & from = route[index - 1];
      const auto & to = route[index];
      assert(std::isfinite(to.time) && std::isfinite(to.yaw));
      assert(to.time > from.time);
      assert(to.x >= 0.5 && to.x <= 4.5);
      assert(to.y >= -5.6 && to.y <= 0.6);
      const double dx = to.x - from.x;
      const double dy = to.y - from.y;
      const double distance = std::hypot(dx, dy);
      assert(distance > 1e-9);  // Never stop to turn in place.
      const double duration = to.time - from.time;
      const double speed = distance / (to.time - from.time);
      assert(speed >= 0.8 - 1e-9 && speed <= 1.8 + 1e-9);
      const int speed_bin = static_cast<int>(std::lround((speed - 0.8) / 0.2));
      assert(speed_bin >= 0 && speed_bin < 6);
      const bool at_level = std::abs(speed - (0.8 + 0.2 * speed_bin)) < 1e-9;
      if (!at_level || std::abs(speed - held_speed) > 1e-9) {
        held_travel_time = 0.0;
      }
      held_speed = speed;
      if (at_level) {
        held_travel_time += duration;
        if (held_travel_time >= 10.0) {
          speeds_seen[speed_bin] = true;
        }
      }
      const double heading = std::atan2(dy, dx);
      // Tangent yaw stays aligned with travel and changes by <3 degrees/sample.
      assert(std::abs(angle_difference(from.yaw, heading)) < 0.025);
      assert(std::abs(angle_difference(to.yaw, heading)) < 0.025);
      assert(std::abs(angle_difference(from.yaw, to.yaw)) < 0.05);
      assert(std::abs(angle_difference(from.yaw, to.yaw)) / duration < 1.6);
      speeds.push_back(speed);
      durations.push_back(duration);
      headings.push_back(heading);
    }
    assert(std::all_of(speeds_seen.begin(), speeds_seen.end(), [](bool seen) {return seen;}));
    // Include the last-to-first seam: neither velocity nor heading may jump.
    for (std::size_t index = 0; index < speeds.size(); ++index) {
      const std::size_t previous = (index + speeds.size() - 1) % speeds.size();
      const double midpoint_dt = 0.5 * (durations[index] + durations[previous]);
      assert(std::abs(speeds[index] - speeds[previous]) / midpoint_dt <= 0.3 + 1e-8);
      assert(std::abs(angle_difference(headings[previous], headings[index])) < 0.05);
    }
    // Explicit scenario seeds must reproduce the same route for debugging.
    std::mt19937 repeat_rng(seed);
    const auto repeat = linorobot2_gazebo::make_random_walking_route<Waypoint>(repeat_rng);
    assert(route.size() == repeat.size());
    for (std::size_t i = 0; i < route.size(); ++i) {
      assert(route[i].time == repeat[i].time && route[i].x == repeat[i].x &&
        route[i].y == repeat[i].y && route[i].yaw == repeat[i].yaw);
    }
  }
  std::cout << "100 seeds passed: bounds, duration, speed, turns and seamless loops\n";
}
