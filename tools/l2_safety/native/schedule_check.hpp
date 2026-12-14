#pragma once

#include "occupancy.hpp"

#include <rmf_traffic/schedule/Database.hpp>

#include <array>
#include <string>

namespace repair_l2
{
struct ParticipantSample
{
  rmf_traffic::ParticipantId participant;
  std::string robot;
  rmf_traffic::PlanId plan;
  rmf_traffic::schedule::ItineraryVersion itinerary_version;
  Eigen::Vector3d position;
  bool stationary;
  rmf_traffic::Time tf_stamp;
  rmf_traffic::Time odom_stamp;
  std::chrono::steady_clock::time_point received;
};

// Call while holding the Schedule writer lock. The caller must also fence the
// Schedule identity, active negotiations and the lifetime of any issued lease.
inline OccupancyResult assess_current_schedule(
  const rmf_traffic::schedule::Database& database,
  rmf_traffic::schedule::Version expected_revision,
  const std::string& fleet,
  const std::string& map,
  const std::array<ParticipantSample, 2>& samples,
  rmf_traffic::Time now,
  std::chrono::steady_clock::time_point steady_now,
  rmf_traffic::Time horizon,
  rmf_traffic::Duration maximum_age,
  double pose_tolerance)
{
  if (database.latest_version() != expected_revision
    || database.participant_ids().size() != samples.size()
    || samples[0].participant == samples[1].participant
    || samples[0].robot == samples[1].robot)
    return OccupancyResult::incomplete;

  std::vector<Occupancy> occupancies;
  std::array<std::optional<rmf_traffic::schedule::ItineraryView>, 2> itineraries;
  for (std::size_t i = 0; i < samples.size(); ++i)
  {
    const auto& sample = samples[i];
    if (maximum_age <= rmf_traffic::Duration::zero()
      || sample.tf_stamp.time_since_epoch() <= rmf_traffic::Duration::zero()
      || sample.odom_stamp.time_since_epoch() <= rmf_traffic::Duration::zero()
      || sample.tf_stamp > now || now - sample.tf_stamp > maximum_age
      || sample.odom_stamp > now || now - sample.odom_stamp > maximum_age
      || sample.received > steady_now || steady_now - sample.received > maximum_age)
      return OccupancyResult::incomplete;
    const auto description = database.get_participant(sample.participant);
    if (!description || description->name() != sample.robot || description->owner() != fleet
      || database.get_current_plan_id(sample.participant) != sample.plan
      || database.itinerary_version(sample.participant) != sample.itinerary_version)
      return OccupancyResult::incomplete;

    itineraries[i] = database.get_itinerary(sample.participant);
    if (!itineraries[i] || itineraries[i]->size() > 1)
      return OccupancyResult::incomplete;
    const rmf_traffic::Trajectory* route = nullptr;
    if (!itineraries[i]->empty())
    {
      const auto& scheduled = itineraries[i]->front();
      if (scheduled->map() != map)
        return OccupancyResult::incomplete;
      route = &scheduled->trajectory();
    }
    occupancies.push_back({description->profile(), sample.position, sample.stationary, route});
  }
  if (!occupancies[0].planned && !occupancies[1].planned)
    return OccupancyResult::incomplete;
  return assess(occupancies[0], occupancies[1], now, horizon, pose_tolerance);
}
}  // namespace repair_l2
