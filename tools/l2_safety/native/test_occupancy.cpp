#include "revision_lease.hpp"

#include <rmf_traffic/geometry/Circle.hpp>

#include <cassert>
#include <chrono>
#include <iostream>

int main()
{
  using namespace std::chrono_literals;
  using repair_l2::Occupancy;
  using repair_l2::OccupancyResult;
  const auto shape = rmf_traffic::geometry::make_final_convex<rmf_traffic::geometry::Circle>(0.67);
  const rmf_traffic::Profile profile(shape);
  const rmf_traffic::Time now(100s);
  const auto end = now + 10s;
  rmf_traffic::Trajectory first;
  first.insert(now + 1s, {-3.0, 0.0, 0.0}, Eigen::Vector3d::Zero());
  first.insert(now + 7s, {3.0, 0.0, 0.0}, Eigen::Vector3d::Zero());
  const Occupancy moving{profile, {-3.0, 0.0, 0.0}, true, &first};
  Occupancy peer{profile, {0.0, 3.0, 0.0}, true, nullptr};
  const auto check = [&](auto start)
  {
    return repair_l2::assess(moving, peer, start, end, 0.10);
  };
  assert(check(now) == OccupancyResult::separated);
  peer.position = {0.0, 0.0, 0.0};
  assert(check(now) == OccupancyResult::conflict);
  peer.stationary = false;
  assert(check(now) == OccupancyResult::incomplete);
  peer.stationary = true;
  peer.position = {0.0, 3.0, 0.0};
  assert(check(now + 2s) == OccupancyResult::incomplete);

  rmf_traffic::Trajectory crossing;
  crossing.insert(now + 1s, {0.0, 3.0, 0.0}, Eigen::Vector3d::Zero());
  crossing.insert(now + 7s, {0.0, -3.0, 0.0}, Eigen::Vector3d::Zero());
  peer.planned = &crossing;
  assert(check(now) == OccupancyResult::conflict);
  peer.position = {0.0, 5.0, 0.0};
  assert(check(now) == OccupancyResult::incomplete);

  rmf_traffic::Trajectory parallel;
  parallel.insert(now + 1s, {-3.0, 3.0, 0.0}, Eigen::Vector3d::Zero());
  parallel.insert(now + 7s, {3.0, 3.0, 0.0}, Eigen::Vector3d::Zero());
  peer.position = {-3.0, 3.0, 0.0};
  peer.planned = &parallel;
  assert(check(now) == OccupancyResult::separated);
  using rmf_traffic::schedule::ParticipantDescription;
  rmf_traffic::schedule::Database database;
  const auto robot1 = database.register_participant(
    {"robot1", "repair", ParticipantDescription::Rx::Responsive, profile}).id();
  const auto robot2 = database.register_participant(
    {"robot2", "repair", ParticipantDescription::Rx::Responsive, profile}).id();
  database.set(robot1, 0, {rmf_traffic::Route("L1", first)}, 0, 0);
  database.set(robot2, 0, {rmf_traffic::Route("L1", parallel)}, 0, 0);
  const auto revision = database.latest_version();
  std::array<repair_l2::ParticipantSample, 2> samples{{
    {robot1, "robot1", 0, 0, {-3.0, 0.0, 0.0}, true, now, now, now},
    {robot2, "robot2", 0, 0, {-3.0, 3.0, 0.0}, true, now, now, now},
  }};
  const auto check_schedule = [&](auto version)
  {
    return repair_l2::assess_current_schedule(
      database, version, "repair", "L1", samples, now, now, end, 250ms, 0.10);
  };
  assert(check_schedule(revision) == OccupancyResult::separated);
  samples[0].plan = 1;
  assert(check_schedule(revision) == OccupancyResult::incomplete);
  samples[0].plan = 0;
  samples[0].itinerary_version = 1;
  assert(check_schedule(revision) == OccupancyResult::incomplete);
  samples[0].itinerary_version = 0;
  samples[1].odom_stamp -= 1s;
  assert(check_schedule(revision) == OccupancyResult::incomplete);
  samples[1].odom_stamp = now;
  database.delay(robot2, 50ms, 1);
  assert(check_schedule(revision) == OccupancyResult::incomplete);
  samples[1].itinerary_version = 1;
  assert(check_schedule(database.latest_version()) == OccupancyResult::separated);
  const repair_l2::ScheduleEpoch epoch{"schedule-1", database.latest_version()};
  repair_l2::RevisionLeases leases(200ms);
  const repair_l2::LeaseRequest left{epoch, "left", std::string(32, 'a'), robot1, 0, 0};
  const repair_l2::LeaseRequest right{epoch, "right", std::string(32, 'b'), robot2, 0, 1};
  using repair_l2::NegotiationState;
  const auto clear = NegotiationState::clear;
  const auto separated = check_schedule(epoch.revision);
  assert(!leases.issue(left, epoch, OccupancyResult::conflict, clear, now));
  assert(!leases.issue(left, epoch, separated, NegotiationState::unknown, now));
  assert(!leases.issue(left, epoch, separated, NegotiationState::active, now));
  assert(leases.issue(left, epoch, separated, clear, now));
  assert(leases.issue(right, epoch, separated, clear, now));
  assert(leases.renew(left, epoch, separated, clear, now + 199ms));
  assert(!leases.renew(right, epoch, separated, clear, now + 200ms));
  assert(!leases.renew(right, epoch, separated, clear, now + 201ms));
  const repair_l2::ScheduleEpoch next{"schedule-1", epoch.revision + 1};
  leases.invalidate(next);
  assert(!leases.renew(left, next, separated, clear, now + 210ms));
  auto replacement = left;
  replacement.epoch = next;
  replacement.action_uuid = std::string(32, 'c');
  assert(!leases.issue(replacement, next, separated, clear, now + 220ms));
  assert(!leases.release_after_stop(replacement));
  assert(leases.release_after_stop(left));
  assert(leases.issue(replacement, next, separated, clear, now + 230ms));
  assert(leases.release_after_stop(replacement));
  assert(!leases.issue(replacement, next, separated, clear, now + 240ms));
  std::cout << "PASS 7 occupancy, 6 database revision and 15 lease cases\n";
}
