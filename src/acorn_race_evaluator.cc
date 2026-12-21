#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/twist.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Visual.hh>
#include <gz/transport/Node.hh>

#include "gz_compat.hpp"
#include "track_progress.hh"

namespace acorn
{
/// \brief Evaluates a race run from the Gazebo world state.
///
/// Timing starts on the first /cmd_vel message (bridged to Gazebo transport).
/// The plugin tracks progress along the generated centerline, stem contacts
/// and fully flattened maize plants, and unique contacts with other objects
/// and with the crossing sheep.  A JSON report is written to the configured
/// file when the robot finishes or reaches the time limit.
///
/// Progress only counts while the robot is inside the track corridor
/// (<progress_corridor>, distance from the centerline) and is followed along
/// the centerline, so cutting across the field to another part of a curvy
/// track gains nothing.
class RaceEvaluator
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
  private: struct PlantInfo
  {
    double x{0.0};
    double y{0.0};
    std::string name;
    gz::sim::Entity visual{gz::sim::kNullEntity};
    bool touched{false};
    bool damaged{false};
  };

  private: struct ObjectShape
  {
    enum class Type { Circle, Box };
    Type type{Type::Circle};
    std::string name;
    std::string followModel;
    gz::sim::Entity followEntity{gz::sim::kNullEntity};
    bool followYaw{false};
    bool sheep{false};
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
    double a{0.0};
    double b{0.0};
  };

  public: void Configure(const gz::sim::Entity &_entity,
                         const std::shared_ptr<const sdf::Element> &_sdf,
                         gz::sim::EntityComponentManager &,
                         gz::sim::EventManager &) override
  {
    this->world = _entity;
    if (_sdf)
    {
      if (_sdf->HasElement("centerline_file"))
        this->centerlineFile = _sdf->Get<std::string>("centerline_file");
      if (_sdf->HasElement("plants_file"))
        this->plantsFile = _sdf->Get<std::string>("plants_file");
      if (_sdf->HasElement("objects_file"))
        this->objectsFile = _sdf->Get<std::string>("objects_file");
      if (_sdf->HasElement("robot_model"))
        this->robotModelName = _sdf->Get<std::string>("robot_model");
      if (_sdf->HasElement("robot_link"))
        this->robotLinkName = _sdf->Get<std::string>("robot_link");
      if (_sdf->HasElement("track_length"))
        this->trackLength = _sdf->Get<double>("track_length");
      if (_sdf->HasElement("time_limit"))
        this->timeLimit = _sdf->Get<double>("time_limit");
      if (_sdf->HasElement("report_file"))
        this->reportFile = _sdf->Get<std::string>("report_file");
      if (_sdf->HasElement("damage_angle"))
        this->damageAngle = _sdf->Get<double>("damage_angle");
      if (_sdf->HasElement("progress_corridor"))
        this->progressCorridor = _sdf->Get<double>("progress_corridor");
      if (_sdf->HasElement("sheep_penalty"))
        this->sheepPenalty = _sdf->Get<double>("sheep_penalty");
    }

    const std::string envTime = EnvString("ACORN_RACE_TIME_LIMIT");
    if (!envTime.empty())
    {
      const double value = std::strtod(envTime.c_str(), nullptr);
      if (value > 0.0)
        this->timeLimit = value;
    }
    const std::string envReport = EnvString("ACORN_RACE_REPORT_FILE");
    if (!envReport.empty())
      this->reportFile = envReport;
    this->sensorConfigFile = EnvString("ACORN_SENSOR_CONFIG");

    this->timeLimit = std::max(0.1, this->timeLimit);
    this->damageAngle = std::max(0.1, this->damageAngle);

    this->LoadCenterline();
    this->LoadPlants();
    this->LoadObjects();

    this->gzNode = std::make_unique<gz::transport::Node>();
    if (!this->gzNode->Subscribe(
        "/cmd_vel", &RaceEvaluator::OnCmdVel, this))
    {
      ACORN_GZ_WARN << "RaceEvaluator: failed to subscribe to /cmd_vel"
            << std::endl;
    }

    ACORN_GZ_MSG << "RaceEvaluator: ready (time_limit=" << this->timeLimit
          << " s, report=" << this->reportFile
          << ", corridor=" << this->progressCorridor
          << " m, plants=" << this->plants.size()
          << ", objects=" << this->objects.size()
          << ", sensor_config=" << (this->sensorConfigFile.empty()
              ? std::string("default") : this->sensorConfigFile) << ")"
          << std::endl;
  }

  public: ~RaceEvaluator() override
  {
    if (this->started && !this->finalized)
      this->Finalize("shutdown", this->lastElapsed);
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &_info,
                         gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused || this->finalized)
      return;

    if (!this->started)
    {
      if (!this->cmdReceived.load())
        return;
      this->started = true;
      const double now =
          std::chrono::duration<double>(_info.simTime).count();
      this->startTime = now;
      this->lastEvalTime = now;
      ACORN_GZ_MSG << "RaceEvaluator: first /cmd_vel received, timing started"
            << std::endl;
    }

    const double now = std::chrono::duration<double>(_info.simTime).count();
    this->lastElapsed = std::max(0.0, now - this->startTime);

    if (this->lastElapsed >= this->timeLimit ||
        now - this->lastEvalTime >= 0.05)
    {
      this->Evaluate(_ecm);
      this->lastEvalTime = now;
    }

    if (this->finished)
    {
      this->Finalize("finished", this->lastElapsed);
    }
    else if (this->lastElapsed >= this->timeLimit)
    {
      this->Finalize("time_limit", this->timeLimit);
    }
  }

  private: void OnCmdVel(const gz::msgs::Twist &)
  {
    this->cmdReceived.store(true);
  }

  private: static std::string EnvString(const char *_name)
  {
    const char *value = std::getenv(_name);
    return value ? std::string(value) : std::string();
  }

  private: void LoadCenterline()
  {
    if (!this->progress.Load(this->centerlineFile))
    {
      ACORN_GZ_ERR << "RaceEvaluator: cannot read centerline ["
            << this->centerlineFile << "] (needs at least two points)"
            << std::endl;
    }
  }

  private: void LoadPlants()
  {
    if (this->plantsFile.empty())
      return;
    std::ifstream stream(this->plantsFile);
    if (!stream)
    {
      ACORN_GZ_ERR << "RaceEvaluator: cannot open plants ["
            << this->plantsFile << "]" << std::endl;
      return;
    }
    std::string line;
    while (std::getline(stream, line))
    {
      std::istringstream iss(line);
      PlantInfo plant;
      double z = 0.0, yaw = 0.0, height = 0.0;
      if (iss >> plant.x >> plant.y >> z >> yaw >> height >> plant.name)
        this->plants.push_back(std::move(plant));
    }
  }

  private: void LoadObjects()
  {
    if (this->objectsFile.empty())
      return;
    std::ifstream stream(this->objectsFile);
    if (!stream)
    {
      ACORN_GZ_ERR << "RaceEvaluator: cannot open objects ["
            << this->objectsFile << "]" << std::endl;
      return;
    }
    std::string line;
    while (std::getline(stream, line))
    {
      std::istringstream iss(line);
      std::string type;
      ObjectShape shape;
      iss >> type;
      if (type == "circle")
      {
        shape.type = ObjectShape::Type::Circle;
        iss >> shape.name >> shape.followModel >> shape.x >> shape.y >> shape.a;
      }
      else if (type == "box")
      {
        shape.type = ObjectShape::Type::Box;
        iss >> shape.name >> shape.x >> shape.y >> shape.yaw >> shape.a
            >> shape.b;
      }
      else if (type == "mbox")
      {
        // Moving box: follows the position and heading of a model.
        shape.type = ObjectShape::Type::Box;
        shape.followYaw = true;
        iss >> shape.name >> shape.followModel >> shape.x >> shape.y
            >> shape.yaw >> shape.a >> shape.b;
      }
      else
      {
        continue;
      }
      if (shape.followModel == "-")
        shape.followModel.clear();
      shape.sheep = shape.name.rfind("sheep_", 0) == 0;
      this->objects.push_back(std::move(shape));
    }
  }

  private: void ResolveRobot(const gz::sim::EntityComponentManager &_ecm)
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

  private: void ResolveBorderVisuals(gz::sim::EntityComponentManager &_ecm)
  {
    if (this->borderResolved || this->plants.empty())
      return;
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
      const auto it = visuals.find(plant.name);
      if (it != visuals.end())
      {
        plant.visual = it->second;
        ++found;
      }
    }
    if (found > 0)
      this->borderResolved = true;
  }

  private: double VisualTilt(gz::sim::Entity _visual,
                             const gz::sim::EntityComponentManager &_ecm) const
  {
    if (_visual == gz::sim::kNullEntity)
      return 0.0;
    auto *poseComp = _ecm.Component<gz::sim::components::Pose>(_visual);
    if (!poseComp)
      return 0.0;
    const auto up = poseComp->Data().Rot().RotateVector(
        gz::math::Vector3d(0.0, 0.0, 1.0));
    return std::acos(std::clamp(up.Z(), -1.0, 1.0));
  }

  private: void Evaluate(gz::sim::EntityComponentManager &_ecm)
  {
    if (this->robotLink == gz::sim::kNullEntity)
      this->ResolveRobot(_ecm);
    if (this->robotLink == gz::sim::kNullEntity)
      return;

    const auto robotPose = gz::sim::worldPose(this->robotLink, _ecm);
    const double rx = robotPose.Pos().X();
    const double ry = robotPose.Pos().Y();
    const auto forward = robotPose.Rot().RotateVector(
        gz::math::Vector3d(1.0, 0.0, 0.0));
    const double robotYaw = std::atan2(forward.Y(), forward.X());

    this->UpdateProgress(rx, ry);
    this->UpdatePlants(robotPose, rx, ry, robotYaw, _ecm);
    this->UpdateObjects(rx, ry, robotYaw, _ecm);
  }

  private: void UpdateProgress(double _rx, double _ry)
  {
    if (!this->progress.Update(_rx, _ry, this->progressCorridor))
      return;
    const double s = this->progress.S();
    if (s > this->maxProgress)
      this->maxProgress = s;
    if (s >= this->trackLength)
      this->finished = true;
  }

  private: void UpdatePlants(const gz::math::Pose3d &,
                             double _rx, double _ry, double _robotYaw,
                             gz::sim::EntityComponentManager &_ecm)
  {
    if (this->plants.empty())
      return;
    this->ResolveBorderVisuals(_ecm);

    const double c = std::cos(_robotYaw);
    const double s = std::sin(_robotYaw);
    const double halfLength = 0.36;
    const double halfWidth = 0.25;
    const double contactMargin = 0.12;

    for (auto &plant : this->plants)
    {
      if (plant.touched && plant.damaged)
        continue;

      const double dx = plant.x - _rx;
      const double dy = plant.y - _ry;
      const double centerDist = std::hypot(dx, dy);
      const double lx = c * dx + s * dy;
      const double ly = -s * dx + c * dy;
      const double ex = std::max(std::abs(lx) - halfLength, 0.0);
      const double ey = std::max(std::abs(ly) - halfWidth, 0.0);
      const double footprintDist = std::hypot(ex, ey);
      const bool inContact = footprintDist <= contactMargin;

      double tilt = -1.0;
      const bool nearPlant = centerDist < 1.0;
      if (nearPlant || plant.touched)
        tilt = this->VisualTilt(plant.visual, _ecm);

      if (!plant.touched && (inContact || tilt > 0.02))
      {
        plant.touched = true;
        this->touchedPlants.push_back(plant.name);
        ACORN_GZ_MSG << "RaceEvaluator: touched maize " << plant.name
              << std::endl;
      }
      if (plant.touched && !plant.damaged && tilt >= this->damageAngle)
      {
        plant.damaged = true;
        this->damagedPlants.push_back(plant.name);
        ACORN_GZ_MSG << "RaceEvaluator: damaged maize " << plant.name
              << std::endl;
      }
    }
  }

  private: static bool CircleTouchesRobot(
      const ObjectShape &_shape, double _rx, double _ry, double _yaw)
  {
    const double c = std::cos(_yaw);
    const double s = std::sin(_yaw);
    const double dx = _shape.x - _rx;
    const double dy = _shape.y - _ry;
    const double lx = c * dx + s * dy;
    const double ly = -s * dx + c * dy;
    const double qx = std::clamp(lx, -0.36, 0.36);
    const double qy = std::clamp(ly, -0.25, 0.25);
    return std::hypot(lx - qx, ly - qy) <= _shape.a;
  }

  private: static bool BoxTouchesRobot(
      const ObjectShape &_shape, double _rx, double _ry, double _robotYaw)
  {
    const double rc = std::cos(_robotYaw);
    const double rs = std::sin(_robotYaw);
    const double oc = std::cos(_shape.yaw);
    const double os = std::sin(_shape.yaw);
    const double axes[4][2] = {
      {rc, rs}, {-rs, rc}, {oc, os}, {-os, oc}};
    const double dx = _shape.x - _rx;
    const double dy = _shape.y - _ry;
    for (const auto &axis : axes)
    {
      const double ax = axis[0];
      const double ay = axis[1];
      const double rRobot =
          0.36 * std::abs(ax * rc + ay * rs) +
          0.25 * std::abs(ax * -rs + ay * rc);
      const double rObject =
          _shape.a * std::abs(ax * oc + ay * os) +
          _shape.b * std::abs(ax * -os + ay * oc);
      if (std::abs(dx * ax + dy * ay) > rRobot + rObject + 1e-9)
        return false;
    }
    return true;
  }

  private: void UpdateObjects(double _rx, double _ry, double _robotYaw,
                              gz::sim::EntityComponentManager &_ecm)
  {
    for (auto &shape : this->objects)
    {
      if (this->touchedObjectsSet.count(shape.name))
        continue;
      if (!shape.followModel.empty())
      {
        if (shape.followEntity == gz::sim::kNullEntity)
        {
          shape.followEntity = _ecm.EntityByComponents(
              gz::sim::components::Name(shape.followModel),
              gz::sim::components::ParentEntity(this->world));
        }
        if (shape.followEntity != gz::sim::kNullEntity)
        {
          const auto followPose = gz::sim::worldPose(shape.followEntity, _ecm);
          shape.x = followPose.Pos().X();
          shape.y = followPose.Pos().Y();
          if (shape.followYaw)
            shape.yaw = followPose.Rot().Yaw();
        }
      }
      const bool touched =
          shape.type == ObjectShape::Type::Circle
              ? CircleTouchesRobot(shape, _rx, _ry, _robotYaw)
              : BoxTouchesRobot(shape, _rx, _ry, _robotYaw);
      if (touched)
      {
        this->touchedObjectsSet.insert(shape.name);
        if (shape.sheep)
          this->touchedSheep.push_back(shape.name);
        else
          this->touchedObjects.push_back(shape.name);
        ACORN_GZ_MSG << "RaceEvaluator: touched "
              << (shape.sheep ? "sheep " : "object ") << shape.name
              << std::endl;
      }
    }
  }

  private: static std::string JsonEscape(const std::string &_text)
  {
    std::string out;
    for (const char c : _text)
    {
      if (c == '"' || c == '\\')
        out.push_back('\\');
      out.push_back(c);
    }
    return out;
  }

  private: static void WriteJsonArray(std::ostream &_out,
                                      const std::vector<std::string> &_items)
  {
    _out << "[";
    for (size_t i = 0; i < _items.size(); ++i)
    {
      if (i)
        _out << ", ";
      _out << "\"" << JsonEscape(_items[i]) << "\"";
    }
    _out << "]";
  }

  private: void Finalize(const std::string &_reason, double _elapsed)
  {
    if (this->finalized)
      return;
    this->finalized = true;
    const double progress =
        std::clamp(this->maxProgress, 0.0,
                   this->trackLength > 0.0 ? this->trackLength : 0.0);
    const size_t touchedMaize = this->touchedPlants.size();
    const size_t damagedMaize = this->damagedPlants.size();
    const size_t undamagedMaize =
        touchedMaize > damagedMaize ? touchedMaize - damagedMaize : 0;
    const double penalty =
        1.0 * static_cast<double>(undamagedMaize) +
        5.0 * static_cast<double>(damagedMaize) +
        5.0 * static_cast<double>(this->touchedObjects.size()) +
        this->sheepPenalty * static_cast<double>(this->touchedSheep.size());
    const double score = std::max(0.0, progress - penalty);

    const std::string tempReport = this->reportFile + ".tmp";
    std::ofstream out(tempReport);
    if (out)
    {
      out << std::fixed << std::setprecision(3);
      out << "{\n";
      out << "  \"started\": " << (this->started ? "true" : "false") << ",\n";
      out << "  \"finished\": "
          << (this->finished ? "true" : "false") << ",\n";
      out << "  \"end_reason\": \"" << JsonEscape(_reason) << "\",\n";
      out << "  \"elapsed_time\": " << _elapsed << ",\n";
      out << "  \"time_limit\": " << this->timeLimit << ",\n";
      out << "  \"track_length\": " << this->trackLength << ",\n";
      out << "  \"progress_m\": " << progress << ",\n";
      out << "  \"maize_touched\": " << touchedMaize << ",\n";
      out << "  \"maize_damaged\": " << damagedMaize << ",\n";
      out << "  \"undamaged_maize_touches\": " << undamagedMaize << ",\n";
      out << "  \"other_objects_touched\": "
          << this->touchedObjects.size() << ",\n";
      out << "  \"sheep_touched\": " << this->touchedSheep.size() << ",\n";
      out << "  \"sheep_penalty\": " << this->sheepPenalty << ",\n";
      out << "  \"penalty\": " << penalty << ",\n";
      out << "  \"score\": " << score << ",\n";
      out << "  \"sensor_config\": \""
          << JsonEscape(this->sensorConfigFile) << "\",\n";
      out << "  \"touched_maize_plants\": ";
      WriteJsonArray(out, this->touchedPlants);
      out << ",\n  \"damaged_maize_plants\": ";
      WriteJsonArray(out, this->damagedPlants);
      out << ",\n  \"touched_other_objects\": ";
      WriteJsonArray(out, this->touchedObjects);
      out << ",\n  \"touched_sheep\": ";
      WriteJsonArray(out, this->touchedSheep);
      out << "\n}\n";
      out.close();
      if (!out)
      {
        ACORN_GZ_ERR << "RaceEvaluator: failed to write report ["
              << tempReport << "]" << std::endl;
      }
      else if (std::rename(tempReport.c_str(), this->reportFile.c_str()) != 0)
      {
        ACORN_GZ_ERR << "RaceEvaluator: failed to move report to ["
              << this->reportFile << "]" << std::endl;
      }
    }
    else
    {
      ACORN_GZ_ERR << "RaceEvaluator: cannot open report file ["
            << tempReport << "]" << std::endl;
    }

    ACORN_GZ_MSG << std::fixed << std::setprecision(2)
          << "RaceEvaluator finished (" << _reason << "): elapsed="
          << _elapsed << " s, progress=" << progress << " / "
          << this->trackLength << " m, score=" << score
          << ", penalty=" << penalty << ", maize_touched=" << touchedMaize
          << ", maize_damaged=" << damagedMaize
          << ", other_objects_touched=" << this->touchedObjects.size()
          << ", sheep_touched=" << this->touchedSheep.size()
          << ", report=" << this->reportFile << std::endl;
  }

  private: gz::sim::Entity world{gz::sim::kNullEntity};
  private: gz::sim::Entity robotLink{gz::sim::kNullEntity};
  private: bool borderResolved{false};
  private: std::string centerlineFile;
  private: std::string plantsFile;
  private: std::string objectsFile;
  private: std::string robotModelName{"acorn"};
  private: std::string robotLinkName{"base_footprint"};
  private: std::string reportFile{"/tmp/acorn_race_evaluation.json"};
  private: std::string sensorConfigFile;
  private: double trackLength{0.0};
  private: double timeLimit{180.0};
  private: double damageAngle{1.40};
  private: double progressCorridor{5.0};
  private: double sheepPenalty{25.0};
  private: double startTime{0.0};
  private: double lastEvalTime{0.0};
  private: double lastElapsed{0.0};
  private: double maxProgress{0.0};
  private: bool started{false};
  private: bool finished{false};
  private: bool finalized{false};
  private: std::atomic<bool> cmdReceived{false};
  private: std::unique_ptr<gz::transport::Node> gzNode;
  private: TrackProgress progress;
  private: std::vector<PlantInfo> plants;
  private: std::vector<ObjectShape> objects;
  private: std::vector<std::string> touchedPlants;
  private: std::vector<std::string> damagedPlants;
  private: std::vector<std::string> touchedObjects;
  private: std::vector<std::string> touchedSheep;
  private: std::unordered_set<std::string> touchedObjectsSet;
};
}  // namespace acorn

ACORN_GZ_ADD_PLUGIN(acorn::RaceEvaluator,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)

ACORN_GZ_ADD_PLUGIN_ALIAS(acorn::RaceEvaluator, "acorn::RaceEvaluator")
