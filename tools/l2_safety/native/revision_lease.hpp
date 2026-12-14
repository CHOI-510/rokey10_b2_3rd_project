#pragma once

#include "schedule_check.hpp"

#include <algorithm>
#include <unordered_map>
#include <unordered_set>

namespace repair_l2
{
enum class NegotiationState
{
  unknown,
  active,
  clear,
};

struct ScheduleEpoch
{
  std::string node_uuid;
  rmf_traffic::schedule::Version revision;

  bool operator==(const ScheduleEpoch& other) const
  {
    return node_uuid == other.node_uuid && revision == other.revision;
  }
};

struct LeaseRequest
{
  ScheduleEpoch epoch;
  std::string booking;
  std::string action_uuid;
  rmf_traffic::ParticipantId participant;
  rmf_traffic::PlanId plan;
  rmf_traffic::schedule::ItineraryVersion itinerary_version;

  bool operator==(const LeaseRequest& other) const
  {
    return epoch == other.epoch && booking == other.booking
      && action_uuid == other.action_uuid && participant == other.participant
      && plan == other.plan && itinerary_version == other.itinerary_version;
  }
};

// Use under the Schedule database mutex. Epoch changes invalidate grants but
// hold the participant slot until its executor confirms terminal and stopped.
class RevisionLeases
{
public:
  using Clock = std::chrono::steady_clock;

  explicit RevisionLeases(Clock::duration lifetime) : _lifetime(lifetime) {}

  bool issue(
    const LeaseRequest& request,
    const ScheduleEpoch& current,
    OccupancyResult result,
    NegotiationState negotiation,
    Clock::time_point now)
  {
    if (_lifetime <= Clock::duration::zero()
      || !valid(request, current, result, negotiation) || _slots.count(request.participant)
      || !_seen.insert(request.action_uuid).second)
      return false;
    _slots.emplace(request.participant, Slot{request, now + _lifetime, false});
    return true;
  }

  bool renew(
    const LeaseRequest& request,
    const ScheduleEpoch& current,
    OccupancyResult result,
    NegotiationState negotiation,
    Clock::time_point now)
  {
    const auto it = _slots.find(request.participant);
    if (it == _slots.end() || !(it->second.request == request))
      return false;
    auto& slot = it->second;
    if (slot.revoked || now >= slot.expires || !valid(request, current, result, negotiation))
    {
      slot.revoked = true;
      return false;
    }
    slot.expires = now + _lifetime;
    return true;
  }

  void invalidate(const ScheduleEpoch& current)
  {
    for (auto& entry : _slots)
      if (!(entry.second.request.epoch == current))
        entry.second.revoked = true;
  }

  bool release_after_stop(const LeaseRequest& request)
  {
    const auto it = _slots.find(request.participant);
    if (it == _slots.end() || !(it->second.request == request))
      return false;
    _slots.erase(it);
    return true;
  }

private:
  static bool valid(
    const LeaseRequest& request,
    const ScheduleEpoch& current,
    OccupancyResult result,
    NegotiationState negotiation)
  {
    return negotiation == NegotiationState::clear
      && result == OccupancyResult::separated && request.epoch == current
      && !current.node_uuid.empty() && !request.booking.empty()
      && request.action_uuid.size() == 32
      && std::all_of(request.action_uuid.begin(), request.action_uuid.end(),
        [](char c) { return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'); });
  }

  struct Slot
  {
    LeaseRequest request;
    Clock::time_point expires;
    bool revoked;
  };

  Clock::duration _lifetime;
  std::unordered_map<rmf_traffic::ParticipantId, Slot> _slots;
  std::unordered_set<std::string> _seen;
};
}  // namespace repair_l2
