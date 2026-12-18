#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Component.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Visual.hh>

#include "gz_compat.hpp"

namespace acorn
{
/// \brief Lightweight reactive physics for the race-track maize border.
///
/// Border visuals live inside one static model for rendering and lidar
/// performance.  When the robot pushes against the inner border row, this
/// system bends the touched plants with a spring/damper, breaks them past the
/// configured threshold, and lets the broken stem fall over and stay down.
class RaceMaizeBorder
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
  private: struct Plant
  {
    double x{0.0}, y{0.0}, z{0.0}, yaw{0.0}, height{1.5};
    std::string visualName;
    gz::sim::Entity visual{gz::sim::kNullEntity};
    double angle{0.0};
    double velocity{0.0};
    double dirX{1.0};
    double dirY{0.0};
    bool broken{false};
    bool settled{false};
    bool active{false};
  };

  public: void Configure(const gz::sim::Entity &_entity,
                         const std::shared_ptr<const sdf::Element> &_sdf,
                         gz::sim::EntityComponentManager &,
                         gz::sim::EventManager &) override
  {
    this->world = _entity;
    if (_sdf)
    {
      if (_sdf->HasElement("plants_file"))
        this->plantsFile = _sdf->Get<std::string>("plants_file");
      if (_sdf->HasElement("robot_model"))
        this->robotModelName = _sdf->Get<std::string>("robot_model");
      if (_sdf->HasElement("robot_link"))
        this->robotLinkName = _sdf->Get<std::string>("robot_link");
      if (_sdf->HasElement("bend_threshold"))
        this->threshold = _sdf->Get<double>("bend_threshold");
      if (_sdf->HasElement("stiffness"))
        this->stiffness = _sdf->Get<double>("stiffness");
      if (_sdf->HasElement("damping"))
        this->damping = _sdf->Get<double>("damping");
      if (_sdf->HasElement("interaction_radius"))
        this->interactionRadius = _sdf->Get<double>("interaction_radius");
    }
    this->threshold = std::max(0.05, this->threshold);
    this->stiffness = std::max(0.1, this->stiffness);
    this->damping = std::max(0.0, this->damping);
    this->interactionRadius = std::max(1.0, this->interactionRadius);
    if (!this->LoadPlants())
      return;
    ACORN_GZ_MSG << "RaceMaizeBorder: loaded " << this->plants.size()
          << " border plants (threshold=" << this->threshold
          << " rad, radius=" << this->interactionRadius << " m)"
          << std::endl;
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &_info,
                         gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused || this->plants.empty())
      return;
    const double dt = std::chrono::duration<double>(_info.dt).count();
    if (dt <= 0.0)
      return;

    if (this->robotLink == gz::sim::kNullEntity)
      this->ResolveRobot(_ecm);
    if (this->borderLink == gz::sim::kNullEntity)
      this->ResolveBorder(_ecm);
    if (this->robotLink == gz::sim::kNullEntity ||
        this->borderLink == gz::sim::kNullEntity)
      return;

    const auto robotPose = gz::sim::worldPose(this->robotLink, _ecm);
    const auto forward = robotPose.Rot().RotateVector(
        gz::math::Vector3d(1.0, 0.0, 0.0));
    const double robotYaw = std::atan2(forward.Y(), forward.X());
    const double rx = robotPose.Pos().X();
    const double ry = robotPose.Pos().Y();
    double speed = 0.0;
    if (this->haveLastRobot)
    {
      speed = std::hypot(rx - this->lastRobotX, ry - this->lastRobotY) / dt;
      speed = std::clamp(speed, 0.0, 4.0);
    }
    this->lastRobotX = rx;
    this->lastRobotY = ry;
    this->haveLastRobot = true;
    const double c = std::cos(robotYaw);
    const double s = std::sin(robotYaw);
    const double halfLength = 0.36;
    const double halfWidth = 0.25;
    const double contactMargin = 0.12;

    for (auto &plant : this->plants)
    {
      if (plant.visual == gz::sim::kNullEntity)
        continue;
      if (plant.settled)
        continue;
      const double centerDist = std::hypot(plant.x - rx, plant.y - ry);
      if (!plant.active && centerDist > this->interactionRadius)
        continue;

      const double dx = plant.x - rx;
      const double dy = plant.y - ry;
      const double lx = c * dx + s * dy;
      const double ly = -s * dx + c * dy;
      const double ex = std::max(std::abs(lx) - halfLength, 0.0);
      const double ey = std::max(std::abs(ly) - halfWidth, 0.0);
      const double footprintDist = std::hypot(ex, ey);
      const bool contact = !plant.broken && footprintDist <= contactMargin;

      double target = 0.0;
      if (contact)
      {
        plant.active = true;
        double nx = dx;
        double ny = dy;
        const double norm = std::hypot(nx, ny);
        if (norm > 0.02)
        {
          nx /= norm;
          ny /= norm;
        }
        else
        {
          nx = std::cos(robotYaw + 0.5);
          ny = std::sin(robotYaw + 0.5);
        }
        plant.dirX = nx;
        plant.dirY = ny;
        target = std::min(1.15, 0.85 + 0.22 * speed);
      }

      if (!plant.broken)
      {
        const double k = this->stiffness * 4.0;
        const double d = this->damping * 2.5;
        const double acc = k * (target - plant.angle) - d * plant.velocity;
        plant.velocity += acc * dt;
        plant.angle += plant.velocity * dt;
        if (plant.angle < 0.0)
        {
          plant.angle = 0.0;
          plant.velocity = 0.0;
        }
        if (plant.angle >= this->threshold)
        {
          plant.broken = true;
          plant.velocity = std::max(plant.velocity, 0.5);
          ACORN_GZ_MSG << "RaceMaizeBorder: broke " << plant.visualName
                << " (angle=" << plant.angle << " rad)" << std::endl;
        }
        if (!contact && plant.angle <= 1e-4 && std::abs(plant.velocity) < 1e-3)
        {
          plant.angle = 0.0;
          plant.velocity = 0.0;
          if (plant.active)
          {
            plant.active = false;
            this->ApplyVisual(plant, _ecm);
          }
          continue;
        }
      }
      else
      {
        plant.active = true;
        plant.velocity += 6.5 * dt;
        plant.angle += plant.velocity * dt;
        if (plant.angle >= 1.48)
        {
          plant.angle = 1.48;
          plant.velocity = 0.0;
          plant.settled = true;
        }
      }
      this->ApplyVisual(plant, _ecm);
    }
  }

  private: bool LoadPlants()
  {
    if (this->plantsFile.empty())
    {
      ACORN_GZ_ERR << "RaceMaizeBorder: missing <plants_file>" << std::endl;
      return false;
    }
    std::ifstream stream(this->plantsFile);
    if (!stream)
    {
      ACORN_GZ_ERR << "RaceMaizeBorder: cannot open [" << this->plantsFile << "]"
            << std::endl;
      return false;
    }
    std::string line;
    while (std::getline(stream, line))
    {
      std::istringstream iss(line);
      Plant plant;
      if (iss >> plant.x >> plant.y >> plant.z >> plant.yaw >>
          plant.height >> plant.visualName)
      {
        this->plants.push_back(std::move(plant));
      }
    }
    return !this->plants.empty();
  }

  private: void ResolveRobot(gz::sim::EntityComponentManager &_ecm)
  {
    const auto modelEntity = _ecm.EntityByComponents(
        gz::sim::components::Model(),
        gz::sim::components::Name(this->robotModelName));
    if (modelEntity == gz::sim::kNullEntity)
      return;
    gz::sim::Model model(modelEntity);
    auto link = model.LinkByName(_ecm, this->robotLinkName);
    if (link == gz::sim::kNullEntity)
      link = model.CanonicalLink(_ecm);
    this->robotLink = link;
  }

  private: void ResolveBorder(gz::sim::EntityComponentManager &_ecm)
  {
    const auto modelEntity = _ecm.EntityByComponents(
        gz::sim::components::Model(),
        gz::sim::components::Name("maize_border"));
    if (modelEntity == gz::sim::kNullEntity)
      return;
    gz::sim::Model model(modelEntity);
    const auto link = model.LinkByName(_ecm, "link");
    if (link == gz::sim::kNullEntity)
      return;
    std::unordered_map<std::string, gz::sim::Entity> visuals;
    _ecm.Each<gz::sim::components::Visual,
              gz::sim::components::Name,
              gz::sim::components::ParentEntity>(
        [&](const gz::sim::Entity &_entity,
            const gz::sim::components::Visual *,
            const gz::sim::components::Name *_name,
            const gz::sim::components::ParentEntity *_parent) -> bool
        {
          if (_parent->Data() == link)
            visuals[_name->Data()] = _entity;
          return true;
        });
    size_t found = 0;
    for (auto &plant : this->plants)
    {
      const auto it = visuals.find(plant.visualName);
      if (it != visuals.end())
      {
        plant.visual = it->second;
        ++found;
      }
    }
    this->borderLink = link;
    ACORN_GZ_MSG << "RaceMaizeBorder: resolved " << found << " / "
          << this->plants.size() << " plant visuals" << std::endl;
  }

  private: void ApplyVisual(Plant &_plant,
                            gz::sim::EntityComponentManager &_ecm)
  {
    const gz::math::Vector3d axis =
        gz::math::Vector3d(-_plant.dirY, _plant.dirX, 0.0).Normalized();
    const gz::math::Quaterniond bend(axis, _plant.angle);
    const gz::math::Quaterniond yaw(0.0, 0.0, _plant.yaw);
    const gz::math::Pose3d pose(
        gz::math::Vector3d(_plant.x, _plant.y, _plant.z), bend * yaw);
    auto *poseComp = _ecm.Component<gz::sim::components::Pose>(
        _plant.visual);
    if (!poseComp)
    {
      _ecm.CreateComponent(_plant.visual,
                           gz::sim::components::Pose(pose));
    }
    else
    {
      poseComp->SetData(pose, [](const auto &, const auto &) { return false; });
    }
    _ecm.SetChanged(_plant.visual,
                    gz::sim::components::Pose::typeId,
                    gz::sim::ComponentState::PeriodicChange);
  }

  private: gz::sim::Entity world{gz::sim::kNullEntity};
  private: gz::sim::Entity robotLink{gz::sim::kNullEntity};
  private: gz::sim::Entity borderLink{gz::sim::kNullEntity};
  private: std::string plantsFile;
  private: std::string robotModelName{"acorn"};
  private: std::string robotLinkName{"base_footprint"};
  private: double threshold{0.65};
  private: double stiffness{2.5};
  private: double damping{0.9};
  private: double interactionRadius{5.0};
  private: double lastRobotX{0.0};
  private: double lastRobotY{0.0};
  private: bool haveLastRobot{false};
  private: std::vector<Plant> plants;
};
}  // namespace acorn

ACORN_GZ_ADD_PLUGIN(acorn::RaceMaizeBorder,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)

ACORN_GZ_ADD_PLUGIN_ALIAS(acorn::RaceMaizeBorder, "acorn::RaceMaizeBorder")
