#ifndef ACORN_ACTOR_TRAJECTORY_HH_
#define ACORN_ACTOR_TRAJECTORY_HH_

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <sdf/Actor.hh>

namespace acorn
{
/// \brief Evaluates the first SDF script trajectory of a Gazebo actor.
///
/// Gazebo does not publish the rendered trajectory as the actor's regular
/// Pose component.  Systems that need the actor's scripted pose (for example
/// the lidar proxy and the human kick state machine) evaluate the same
/// waypoint interpolation from the actor's SDF script and simulation time.
class ActorTrajectory
{
  public: void Load(const sdf::Actor &_actor)
  {
    this->loop = _actor.ScriptLoop();
    this->delay = _actor.ScriptDelayStart();
    this->waypoints.clear();

    if (_actor.TrajectoryCount() > 0)
    {
      const sdf::Trajectory *traj = _actor.TrajectoryByIndex(0);
      if (traj)
      {
        for (uint64_t i = 0; i < traj->WaypointCount(); ++i)
        {
          const sdf::Waypoint *wp = traj->WaypointByIndex(i);
          if (wp)
            this->waypoints.emplace_back(wp->Time(), wp->Pose());
        }
      }
    }

    std::sort(this->waypoints.begin(), this->waypoints.end(),
        [](const auto &_a, const auto &_b) { return _a.first < _b.first; });
  }

  public: bool Empty() const
  {
    return this->waypoints.empty();
  }

  public: gz::math::Pose3d Pose(double _simSeconds) const
  {
    const auto &wps = this->waypoints;
    if (wps.empty())
      return gz::math::Pose3d::Zero;
    if (wps.size() == 1)
      return wps.front().second;

    const double start = wps.front().first;
    const double end = wps.back().first;
    const double duration = end - start;
    if (duration <= 1e-9)
      return wps.front().second;

    double t = _simSeconds - this->delay;
    if (t <= start)
      return wps.front().second;
    if (this->loop)
      t = start + std::fmod(t - start, duration);
    else if (t >= end)
      return wps.back().second;

    auto upper = std::upper_bound(wps.begin(), wps.end(), t,
        [](double _value, const auto &_wp) { return _value < _wp.first; });
    if (upper == wps.begin())
      return wps.front().second;
    if (upper == wps.end())
      return wps.back().second;

    const auto &b = *upper;
    const auto &a = *(upper - 1);
    const double dt = b.first - a.first;
    const double u = dt > 1e-9 ? (t - a.first) / dt : 0.0;

    const gz::math::Vector3d p =
        a.second.Pos() + (b.second.Pos() - a.second.Pos()) * u;
    const gz::math::Quaterniond q = gz::math::Quaterniond::Slerp(
        u, a.second.Rot(), b.second.Rot(), true);
    return gz::math::Pose3d(p, q);
  }

  private: bool loop{true};
  private: double delay{0.0};
  private: std::vector<std::pair<double, gz::math::Pose3d>> waypoints;
};
}  // namespace acorn

#endif  // ACORN_ACTOR_TRAJECTORY_HH_
