#pragma once

#include <rmf_traffic/DetectConflict.hpp>
#include <rmf_traffic/Profile.hpp>
#include <rmf_traffic/Trajectory.hpp>

#include <cmath>
#include <utility>
#include <optional>
#include <vector>

namespace repair_l2
{
enum class OccupancyResult
{
  incomplete,
  conflict,
  separated,
};

struct Occupancy
{
  rmf_traffic::Profile profile;
  Eigen::Vector3d position;
  bool stationary;
  // Absent only for an observed stationary participant without an executable itinerary.
  const rmf_traffic::Trajectory* planned;
};

inline std::optional<std::vector<rmf_traffic::Trajectory>> occupancy(
  const Occupancy& robot,
  rmf_traffic::Time now,
  rmf_traffic::Time end,
  double pose_tolerance)
{
  using rmf_traffic::Trajectory;
  const auto zero = Eigen::Vector3d::Zero();
  if (!robot.position.allFinite() || !robot.profile.footprint())
    return std::nullopt;

  std::vector<Trajectory> paths;
  const auto hold = [&](auto start, auto stop, const Eigen::Vector3d& position)
  {
    if (start < stop)
    {
      Trajectory stationary;
      stationary.insert(start, position, zero);
      stationary.insert(stop, position, zero);
      paths.push_back(std::move(stationary));
    }
  };

  if (!robot.planned)
  {
    if (!robot.stationary)
      return std::nullopt;
    hold(now, end, robot.position);
    return paths;
  }

  const auto& trajectory = *robot.planned;
  if (trajectory.size() < 2 || trajectory.front().time() < now
    || trajectory.back().time() > end || !robot.stationary)
    return std::nullopt;

  for (const auto& waypoint : trajectory)
    if (!waypoint.position().allFinite() || !waypoint.velocity().allFinite())
      return std::nullopt;

  const auto& first = trajectory.front();
  constexpr double tau = 6.283185307179586;
  if ((robot.position - first.position()).head<2>().norm() > pose_tolerance
    || std::abs(std::remainder(robot.position.z() - first.position().z(), tau)) > 0.12)
    return std::nullopt;

  // Include the measured start wherever departure might be delayed, plus
  // the planned motion and the stationary terminal occupation.
  hold(now, end, robot.position);
  paths.push_back(trajectory);
  hold(trajectory.back().time(), end, trajectory.back().position());
  return paths;
}

// Assess a candidate snapshot. A result is not a lease or an authorization.
inline OccupancyResult assess(
  const Occupancy& first,
  const Occupancy& second,
  rmf_traffic::Time now,
  rmf_traffic::Time end,
  double pose_tolerance)
{
  if (now >= end || !std::isfinite(pose_tolerance) || pose_tolerance < 0.0)
    return OccupancyResult::incomplete;
  const auto a = occupancy(first, now, end, pose_tolerance);
  const auto b = occupancy(second, now, end, pose_tolerance);
  if (!a || !b)
    return OccupancyResult::incomplete;
  for (const auto& x : *a)
    for (const auto& y : *b)
      if (rmf_traffic::DetectConflict::between(
          first.profile, x, nullptr, second.profile, y, nullptr))
        return OccupancyResult::conflict;
  return OccupancyResult::separated;
}
}  // namespace repair_l2
