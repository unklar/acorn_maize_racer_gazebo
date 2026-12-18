#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Component.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>

#include "actor_trajectory.hh"
#include "gz_compat.hpp"

namespace acorn
{
/// \brief Moves invisible lidar-proxy models with Gazebo actor models.
///
/// The rmagine map system builds its scene from regular visual entities.
/// Actors use a skeleton/skin rather than a normal visual, so they are not
/// present in the lidar map.  Each actor gets a fully transparent humanoid
/// proxy that tracks the actor's world pose; rmagine includes that visual,
/// while the GUI does not show it.
///
/// Gazebo does not update an actor entity's Pose component as it follows a
/// trajectory.  The rendered pose is the actor origin pose composed with the
/// trajectory waypoint pose, so this system evaluates the same waypoint
/// interpolation from the actor's SDF script and sim time.  The generated
/// world keeps the actor origin at zero and puts absolute poses in the
/// waypoints, which keeps the rendered actor and this proxy identical.
///
/// SDF usage on the world:
/// <plugin filename="libacorn_actor_proxy.so" name="acorn::ActorProxy">
///   <proxy actor="walker_out_00" model="walker_out_00_lidar"/>
/// </plugin>
class ActorProxy
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
  private: struct Track
  {
    std::string actorName;
    std::string proxyName;
    gz::sim::Entity actor{gz::sim::kNullEntity};
    gz::sim::Entity proxy{gz::sim::kNullEntity};
    bool loaded{false};
    ActorTrajectory trajectory;
  };

  public: void Configure(const gz::sim::Entity &_entity,
                         const std::shared_ptr<const sdf::Element> &_sdf,
                         gz::sim::EntityComponentManager &_ecm,
                         gz::sim::EventManager &) override
  {
    this->world = _entity;
    if (!_sdf)
      return;

    auto sdf = std::const_pointer_cast<sdf::Element>(_sdf);
    for (auto elem = sdf->GetElement("proxy"); elem;
         elem = elem->GetNextElement("proxy"))
    {
      auto actorAttr = elem->GetAttribute("actor");
      auto modelAttr = elem->GetAttribute("model");
      if (!actorAttr || !modelAttr)
        continue;
      Track track;
      track.actorName = actorAttr->GetAsString();
      track.proxyName = modelAttr->GetAsString();
      this->tracks.push_back(std::move(track));
    }
    (void)_ecm;
    ACORN_GZ_MSG << "ActorProxy: tracking " << this->tracks.size()
          << " human(s) for the lidar map" << std::endl;
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &_info,
                         gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused || this->tracks.empty())
      return;

    const double simSeconds =
        std::chrono::duration<double>(_info.simTime).count();

    for (auto &track : this->tracks)
    {
      if (track.actor == gz::sim::kNullEntity ||
          track.proxy == gz::sim::kNullEntity)
      {
        track.actor = _ecm.EntityByComponents(
            gz::sim::components::Name(track.actorName),
            gz::sim::components::ParentEntity(this->world));
        track.proxy = _ecm.EntityByComponents(
            gz::sim::components::Name(track.proxyName),
            gz::sim::components::ParentEntity(this->world));
      }

      if (track.actor == gz::sim::kNullEntity ||
          track.proxy == gz::sim::kNullEntity)
        continue;

      if (!track.loaded && !this->LoadTrack(track, _ecm))
        continue;

      const auto originPose = gz::sim::worldPose(track.actor, _ecm);
      gz::math::Pose3d trajectoryPose;
      auto manualPose = _ecm.Component<gz::sim::components::TrajectoryPose>(
          track.actor);
      if (manualPose)
        trajectoryPose = manualPose->Data();
      else
        trajectoryPose = track.trajectory.Pose(simSeconds);
      const auto actorPose = originPose * trajectoryPose;

      auto poseComp = _ecm.Component<gz::sim::components::Pose>(track.proxy);
      if (!poseComp)
      {
        _ecm.CreateComponent(track.proxy,
                             gz::sim::components::Pose(actorPose));
      }
      else
      {
        poseComp->SetData(actorPose,
            [](const auto &, const auto &) { return false; });
      }
      _ecm.SetChanged(track.proxy,
                      gz::sim::components::Pose::typeId,
                      gz::sim::ComponentState::PeriodicChange);
    }
  }

  private: bool LoadTrack(Track &_track,
                          const gz::sim::EntityComponentManager &_ecm)
  {
    auto actorComp =
        _ecm.Component<gz::sim::components::Actor>(_track.actor);
    if (!actorComp)
      return false;

    _track.trajectory.Load(actorComp->Data());
    if (_track.trajectory.Empty())
    {
      ACORN_GZ_WARN << "ActorProxy: actor [" << _track.actorName
             << "] has no trajectory; leaving its proxy fixed." << std::endl;
    }

    _track.loaded = true;
    return true;
  }

  private: gz::sim::Entity world{gz::sim::kNullEntity};
  private: std::vector<Track> tracks;
};
}  // namespace acorn

ACORN_GZ_ADD_PLUGIN(acorn::ActorProxy,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)

ACORN_GZ_ADD_PLUGIN_ALIAS(acorn::ActorProxy, "acorn::ActorProxy")
