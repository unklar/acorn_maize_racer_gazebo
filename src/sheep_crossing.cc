#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>

#include "gz_compat.hpp"
#include "track_progress.hh"

namespace acorn
{
/// \brief Sheep that cross the race track in front of the robot.
///
/// Each sheep waits hidden in the maize next to the track, grazing.  When
/// the robot approaches, the sheep walks onto the track so that it reaches
/// the middle of the track when the robot is about <trigger_distance> metres
/// away (estimated from the robot's current speed along the track).  It
/// then stands on the track for <block_time> seconds and walks on into the
/// maize on the other side.  Every sheep crosses once per run.
///
/// The actor is driven through its TrajectoryPose, AnimationName and
/// AnimationTime components (like gz-sim's FollowActor); the ActorProxy
/// system moves the sheep's lidar proxy with it.
///
/// <plugin filename="libacorn_sheep_crossing.so" name="acorn::SheepCrossing">
///   <centerline_file>/path/track_centerline.txt</centerline_file>
///   <robot_model>acorn</robot_model>
///   <robot_link>base_footprint</robot_link>
///   <progress_corridor>3.5</progress_corridor>
///   <sheep actor="sheep_00" s="150" stop="3.4" speed="0.9"
///          trigger_distance="6" block_time="5"
///          walk_cycle_time="5.79" walk_cycle_distance="0.58">
///     <path>x y z x y z ...</path>
///   </sheep>
/// </plugin>
class SheepCrossing
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
  private: enum class State { Waiting, WalkIn, Block, WalkOut, Done };

  private: struct Sheep
  {
    std::string actorName;
    gz::sim::Entity actor{gz::sim::kNullEntity};
    bool componentsReady{false};
    std::vector<gz::math::Vector3d> path;
    std::vector<double> pathS;
    double trackS{0.0};
    double stop{0.0};
    double speed{0.9};
    double triggerDistance{6.0};
    double blockTime{5.0};
    double walkRate{10.0};   // animation seconds per metre walked
    State state{State::Waiting};
    double distance{0.0};
    double timer{0.0};
    double animTime{0.0};
    std::string animation{"stand"};
  };

  public: void Configure(const gz::sim::Entity &_entity,
                         const std::shared_ptr<const sdf::Element> &_sdf,
                         gz::sim::EntityComponentManager &,
                         gz::sim::EventManager &) override
  {
    this->world = _entity;
    if (!_sdf)
      return;
    auto sdf = std::const_pointer_cast<sdf::Element>(_sdf);
    std::string centerline;
    if (sdf->HasElement("centerline_file"))
      centerline = sdf->Get<std::string>("centerline_file");
    if (sdf->HasElement("robot_model"))
      this->robotModelName = sdf->Get<std::string>("robot_model");
    if (sdf->HasElement("robot_link"))
      this->robotLinkName = sdf->Get<std::string>("robot_link");
    if (sdf->HasElement("progress_corridor"))
      this->corridor = sdf->Get<double>("progress_corridor");
    if (!this->progress.Load(centerline))
    {
      ACORN_GZ_ERR << "SheepCrossing: cannot read centerline [" << centerline
            << "]; sheep stay in the field" << std::endl;
    }

    for (auto elem = sdf->GetElement("sheep"); elem;
         elem = elem->GetNextElement("sheep"))
    {
      Sheep sheep;
      sheep.actorName = Attr(elem, "actor", std::string());
      sheep.trackS = Attr(elem, "s", 0.0);
      sheep.stop = Attr(elem, "stop", 0.0);
      sheep.speed = std::max(0.1, Attr(elem, "speed", 0.9));
      sheep.triggerDistance = Attr(elem, "trigger_distance", 6.0);
      sheep.blockTime = std::max(0.0, Attr(elem, "block_time", 5.0));
      const double cycleTime = Attr(elem, "walk_cycle_time", 5.79);
      const double cycleDistance = Attr(elem, "walk_cycle_distance", 0.58);
      sheep.walkRate = cycleDistance > 1e-6 ? cycleTime / cycleDistance : 10.0;
      if (elem->HasElement("path"))
      {
        std::istringstream iss(elem->Get<std::string>("path"));
        double x, y, z;
        while (iss >> x >> y >> z)
          sheep.path.emplace_back(x, y, z);
      }
      if (sheep.actorName.empty() || sheep.path.size() < 2)
      {
        ACORN_GZ_WARN << "SheepCrossing: ignoring sheep without actor/path"
              << std::endl;
        continue;
      }
      sheep.pathS.push_back(0.0);
      for (size_t i = 1; i < sheep.path.size(); ++i)
      {
        sheep.pathS.push_back(sheep.pathS.back() +
            (sheep.path[i] - sheep.path[i - 1]).Length());
      }
      sheep.stop = std::clamp(sheep.stop, 0.0, sheep.pathS.back());
      this->sheep.push_back(std::move(sheep));
    }
    ACORN_GZ_MSG << "SheepCrossing: " << this->sheep.size()
          << " sheep waiting next to the track" << std::endl;
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &_info,
                         gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused || this->sheep.empty())
      return;
    const double now = std::chrono::duration<double>(_info.simTime).count();
    const double dt = this->lastTime < 0.0
        ? 0.0 : std::clamp(now - this->lastTime, 0.0, 0.1);
    this->lastTime = now;

    this->UpdateRobot(_ecm, dt);

    for (auto &sheep : this->sheep)
    {
      if (sheep.actor == gz::sim::kNullEntity)
      {
        sheep.actor = _ecm.EntityByComponents(
            gz::sim::components::Name(sheep.actorName),
            gz::sim::components::ParentEntity(this->world));
        if (sheep.actor == gz::sim::kNullEntity)
          continue;
      }
      this->Step(sheep, dt);
      this->Apply(sheep, _ecm);
    }
  }

  private: template <typename T>
  static T Attr(const sdf::ElementPtr &_elem, const std::string &_name,
                const T &_default)
  {
    auto attr = _elem->GetAttribute(_name);
    if (!attr)
      return _default;
    std::istringstream iss(attr->GetAsString());
    T value = _default;
    iss >> value;
    return iss.fail() ? _default : value;
  }

  private: void UpdateRobot(gz::sim::EntityComponentManager &_ecm, double _dt)
  {
    if (this->robotLink == gz::sim::kNullEntity)
    {
      const auto model = _ecm.EntityByComponents(
          gz::sim::components::Model(),
          gz::sim::components::Name(this->robotModelName));
      if (model == gz::sim::kNullEntity)
        return;
      gz::sim::Model m(model);
      this->robotLink = m.LinkByName(_ecm, this->robotLinkName);
      if (this->robotLink == gz::sim::kNullEntity)
        this->robotLink = m.CanonicalLink(_ecm);
      if (this->robotLink == gz::sim::kNullEntity)
        return;
    }
    const auto pose = gz::sim::worldPose(this->robotLink, _ecm);
    const double before = this->progress.S();
    if (this->progress.Update(pose.Pos().X(), pose.Pos().Y(), this->corridor))
      this->robotKnown = true;
    if (_dt > 0.0)
    {
      const double v = std::max(0.0, (this->progress.S() - before) / _dt);
      // Smooth over about half a second.
      const double alpha = std::clamp(_dt / 0.5, 0.0, 1.0);
      this->robotSpeed += alpha * (v - this->robotSpeed);
    }
  }

  private: void Step(Sheep &_sheep, double _dt)
  {
    switch (_sheep.state)
    {
      case State::Waiting:
      {
        _sheep.animation = "stand";
        _sheep.animTime += _dt;
        if (!this->robotKnown)
          break;
        const double ahead = _sheep.trackS - this->progress.S();
        const double walkIn = _sheep.stop / _sheep.speed;
        if (ahead > -1.0 &&
            ahead <= _sheep.triggerDistance + this->robotSpeed * walkIn)
        {
          ACORN_GZ_MSG << "SheepCrossing: " << _sheep.actorName
                << " starts crossing (robot " << ahead << " m away, "
                << this->robotSpeed << " m/s)" << std::endl;
          _sheep.state = State::WalkIn;
          _sheep.animTime = 0.0;
        }
        break;
      }
      case State::WalkIn:
      case State::WalkOut:
      {
        _sheep.animation = "walk";
        const double step = _sheep.speed * _dt;
        _sheep.distance += step;
        _sheep.animTime += step * _sheep.walkRate;
        if (_sheep.state == State::WalkIn && _sheep.distance >= _sheep.stop)
        {
          _sheep.distance = _sheep.stop;
          _sheep.state = State::Block;
          _sheep.timer = 0.0;
          _sheep.animTime = 0.0;
          ACORN_GZ_MSG << "SheepCrossing: " << _sheep.actorName
                << " blocks the track for " << _sheep.blockTime << " s"
                << std::endl;
        }
        else if (_sheep.state == State::WalkOut &&
                 _sheep.distance >= _sheep.pathS.back())
        {
          _sheep.distance = _sheep.pathS.back();
          _sheep.state = State::Done;
          _sheep.animTime = 0.0;
        }
        break;
      }
      case State::Block:
        _sheep.animation = "stand";
        _sheep.animTime += _dt;
        _sheep.timer += _dt;
        if (_sheep.timer >= _sheep.blockTime)
        {
          _sheep.state = State::WalkOut;
          _sheep.animTime = 0.0;
        }
        break;
      case State::Done:
        _sheep.animation = "stand";
        _sheep.animTime += _dt;
        break;
    }
  }

  private: static gz::math::Pose3d PathPose(const Sheep &_sheep)
  {
    const auto &p = _sheep.path;
    const auto &s = _sheep.pathS;
    const double d = std::clamp(_sheep.distance, 0.0, s.back());
    size_t i = 0;
    while (i + 2 < s.size() && s[i + 1] < d)
      ++i;
    const double len = s[i + 1] - s[i];
    const double u = len > 1e-9 ? (d - s[i]) / len : 0.0;
    const auto pos = p[i] + (p[i + 1] - p[i]) * u;
    const auto dir = p[i + 1] - p[i];
    const double yaw = std::atan2(dir.Y(), dir.X());
    return gz::math::Pose3d(pos, gz::math::Quaterniond(0.0, 0.0, yaw));
  }

  private: void Apply(Sheep &_sheep, gz::sim::EntityComponentManager &_ecm)
  {
    namespace comps = gz::sim::components;
    const auto pose = PathPose(_sheep);
    const auto animTime =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(_sheep.animTime));
    if (!_sheep.componentsReady)
    {
      // Having a TrajectoryPose stops the actor from following its script.
      if (!_ecm.Component<comps::TrajectoryPose>(_sheep.actor))
        _ecm.CreateComponent(_sheep.actor, comps::TrajectoryPose(pose));
      if (!_ecm.Component<comps::AnimationName>(_sheep.actor))
        _ecm.CreateComponent(_sheep.actor,
                             comps::AnimationName(_sheep.animation));
      if (!_ecm.Component<comps::AnimationTime>(_sheep.actor))
        _ecm.CreateComponent(_sheep.actor, comps::AnimationTime(animTime));
      _sheep.componentsReady = true;
    }

    auto *traj = _ecm.Component<comps::TrajectoryPose>(_sheep.actor);
    *traj = comps::TrajectoryPose(pose);
    _ecm.SetChanged(_sheep.actor, comps::TrajectoryPose::typeId,
                    gz::sim::ComponentState::OneTimeChange);

    auto *name = _ecm.Component<comps::AnimationName>(_sheep.actor);
    if (name->Data() != _sheep.animation)
    {
      *name = comps::AnimationName(_sheep.animation);
      _ecm.SetChanged(_sheep.actor, comps::AnimationName::typeId,
                      gz::sim::ComponentState::OneTimeChange);
    }

    auto *time = _ecm.Component<comps::AnimationTime>(_sheep.actor);
    *time = comps::AnimationTime(animTime);
    _ecm.SetChanged(_sheep.actor, comps::AnimationTime::typeId,
                    gz::sim::ComponentState::OneTimeChange);
  }

  private: gz::sim::Entity world{gz::sim::kNullEntity};
  private: gz::sim::Entity robotLink{gz::sim::kNullEntity};
  private: std::string robotModelName{"acorn"};
  private: std::string robotLinkName{"base_footprint"};
  private: double corridor{5.0};
  private: TrackProgress progress;
  private: bool robotKnown{false};
  private: double robotSpeed{0.0};
  private: double lastTime{-1.0};
  private: std::vector<Sheep> sheep;
};
}  // namespace acorn

ACORN_GZ_ADD_PLUGIN(acorn::SheepCrossing,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)

ACORN_GZ_ADD_PLUGIN_ALIAS(acorn::SheepCrossing, "acorn::SheepCrossing")
