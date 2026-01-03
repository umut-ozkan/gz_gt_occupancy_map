#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>

#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>

#include <gz/msgs/convert/StdTypes.hh>
#include <gz/msgs/header.pb.h>
#include <gz/msgs/occupancy_grid.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/time.pb.h>

#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Types.hh>

#include <gz/sim/components/AxisAlignedBox.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Static.hh>

#include <sdf/Element.hh>
#include <sdf/Geometry.hh>

namespace gz_gt_occupancy_map::sim::systems
{
class OccupancyMapSystem final
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPostUpdate
{
  public: void Configure(const gz::sim::Entity &,
                         const std::shared_ptr<const sdf::Element> &_sdf,
                         gz::sim::EntityComponentManager &,
                         gz::sim::EventManager &) override
  {
    if (_sdf)
    {
      this->topic_ = _sdf->Get<std::string>("topic", this->topic_).first;
      this->frameId_ = _sdf->Get<std::string>("frame_id", this->frameId_).first;
      this->resolution_ = _sdf->Get<double>("resolution", this->resolution_).first;
      this->minZ_ = _sdf->Get<double>("min_z", this->minZ_).first;
      this->maxZ_ = _sdf->Get<double>("max_z", this->maxZ_).first;
      this->updateRate_ = _sdf->Get<double>("update_rate", this->updateRate_).first;
      this->includeStaticOnly_ = _sdf->Get<bool>(
        "include_static_only", this->includeStaticOnly_).first;
      this->includePlanes_ = _sdf->Get<bool>(
        "include_planes", this->includePlanes_).first;
      this->debugStats_ = _sdf->Get<bool>(
        "debug_stats", this->debugStats_).first;
      this->debugStatsPeriodSec_ = _sdf->Get<double>(
        "debug_stats_period", this->debugStatsPeriodSec_).first;
      this->minX_ = _sdf->Get<double>("min_x", this->minX_).first;
      this->maxX_ = _sdf->Get<double>("max_x", this->maxX_).first;
      this->minY_ = _sdf->Get<double>("min_y", this->minY_).first;
      this->maxY_ = _sdf->Get<double>("max_y", this->maxY_).first;
      this->defaultValue_ = ClampCellValue(
        _sdf->Get<int>("default_value", this->defaultValue_).first);
      this->occupiedValue_ = ClampCellValue(
        _sdf->Get<int>("occupied_value", this->occupiedValue_).first);
    }

    if (this->resolution_ <= 0.0)
      this->resolution_ = 0.05;

    if (this->minZ_ > this->maxZ_)
      std::swap(this->minZ_, this->maxZ_);

    this->boundsInitialized_ =
      this->maxX_ > this->minX_ && this->maxY_ > this->minY_;

    std::cerr << "[gz_gt_occupancy_map] Occupancy map system configured. topic="
              << this->topic_ << " resolution=" << this->resolution_
              << " bounds=[" << this->minX_ << "," << this->maxX_
              << "]x[" << this->minY_ << "," << this->maxY_ << "]"
              << std::endl;

    if (this->updateRate_ > 0.0)
    {
      const auto period = std::chrono::duration<double>(1.0 / this->updateRate_);
      this->updatePeriod_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        period);
    }

    if (this->debugStatsPeriodSec_ <= 0.0)
      this->debugStatsPeriodSec_ = 1.0;
    this->debugStatsPeriod_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(this->debugStatsPeriodSec_));

    this->mapPub_ = this->node_.Advertise<gz::msgs::OccupancyGrid>(this->topic_);
  }

  public: void PostUpdate(const gz::sim::UpdateInfo &_info,
                          const gz::sim::EntityComponentManager &_ecm) override
  {
    if (this->updateRate_ <= 0.0)
    {
      if (this->publishedOnce_)
        return;
    }
    else
    {
      if ((_info.simTime - this->lastUpdate_) < this->updatePeriod_)
        return;
    }

    if (this->debugStats_ &&
        (_info.simTime - this->lastDebug_) >= this->debugStatsPeriod_)
    {
      this->DebugStats(_ecm);
      this->lastDebug_ = _info.simTime;
    }

    if (!this->boundsInitialized_)
      return;

    this->PublishMap(_info, _ecm);
    this->lastUpdate_ = _info.simTime;
    this->publishedOnce_ = true;
  }

  private: static int ClampCellValue(int value)
  {
    return std::max(-1, std::min(100, value));
  }

  private: gz::sim::Entity ParentEntity(
      const gz::sim::Entity _entity,
      const gz::sim::EntityComponentManager &_ecm) const
  {
    auto parent = _ecm.Component<gz::sim::components::ParentEntity>(_entity);
    return parent ? parent->Data() : gz::sim::kNullEntity;
  }

  private: gz::sim::Entity ModelFromCollision(
      const gz::sim::Entity _collision,
      const gz::sim::EntityComponentManager &_ecm) const
  {
    gz::sim::Entity current = _collision;
    for (int depth = 0; depth < 4; ++depth)
    {
      current = ParentEntity(current, _ecm);
      if (current == gz::sim::kNullEntity)
        break;
      if (_ecm.Component<gz::sim::components::Model>(current))
        return current;
    }

    return gz::sim::kNullEntity;
  }

  private: bool IncludeCollision(
      const gz::sim::Entity _collision,
      const gz::math::AxisAlignedBox &_box,
      const sdf::GeometryType _geomType,
      const gz::sim::EntityComponentManager &_ecm) const
  {
    if (!IsFiniteBox(_box))
      return false;
    if (!this->includePlanes_ && _geomType == sdf::GeometryType::PLANE)
      return false;

    if (_box.Max().Z() < this->minZ_ || _box.Min().Z() > this->maxZ_)
      return false;

    if (!this->includeStaticOnly_)
      return true;

    const auto model = this->ModelFromCollision(_collision, _ecm);
    if (model == gz::sim::kNullEntity)
      return false;

    auto isStatic = _ecm.Component<gz::sim::components::Static>(model);
    return isStatic && isStatic->Data();
  }

  private: static bool IsFiniteBox(const gz::math::AxisAlignedBox &_box)
  {
    const auto &min = _box.Min();
    const auto &max = _box.Max();
    return std::isfinite(min.X()) && std::isfinite(min.Y()) && std::isfinite(min.Z()) &&
           std::isfinite(max.X()) && std::isfinite(max.Y()) && std::isfinite(max.Z());
  }

  private: static gz::math::AxisAlignedBox TransformAabb(
      const gz::math::AxisAlignedBox &_box,
      const gz::math::Pose3d &_pose)
  {
    const auto &min = _box.Min();
    const auto &max = _box.Max();

    const gz::math::Vector3d corners[8] = {
      {min.X(), min.Y(), min.Z()},
      {min.X(), min.Y(), max.Z()},
      {min.X(), max.Y(), min.Z()},
      {min.X(), max.Y(), max.Z()},
      {max.X(), min.Y(), min.Z()},
      {max.X(), min.Y(), max.Z()},
      {max.X(), max.Y(), min.Z()},
      {max.X(), max.Y(), max.Z()},
    };

    gz::math::Vector3d outMin(
      std::numeric_limits<double>::max(),
      std::numeric_limits<double>::max(),
      std::numeric_limits<double>::max());
    gz::math::Vector3d outMax(
      std::numeric_limits<double>::lowest(),
      std::numeric_limits<double>::lowest(),
      std::numeric_limits<double>::lowest());

    for (const auto &corner : corners)
    {
      const auto rotated = _pose.Rot().RotateVector(corner);
      const auto world = rotated + _pose.Pos();
      outMin.Min(world);
      outMax.Max(world);
    }

    return gz::math::AxisAlignedBox(outMin, outMax);
  }

  private: std::optional<gz::math::AxisAlignedBox> MeshAabb(
      const sdf::Mesh &_mesh) const
  {
    const std::string uri = _mesh.Uri();
    if (uri.empty())
      return std::nullopt;

    auto it = this->meshAabbCache_.find(uri);
    if (it != this->meshAabbCache_.end())
      return it->second;

    auto *meshMgr = gz::common::MeshManager::Instance();
    if (!meshMgr)
      return std::nullopt;

    const auto *mesh = meshMgr->Load(uri);
    if (!mesh)
      return std::nullopt;

    gz::math::Vector3d center;
    gz::math::Vector3d min;
    gz::math::Vector3d max;
    mesh->AABB(center, min, max);

    const auto scale = _mesh.Scale();
    const gz::math::Vector3d scaledMin(
      min.X() * scale.X(),
      min.Y() * scale.Y(),
      min.Z() * scale.Z());
    const gz::math::Vector3d scaledMax(
      max.X() * scale.X(),
      max.Y() * scale.Y(),
      max.Z() * scale.Z());

    const gz::math::Vector3d finalMin(
      std::min(scaledMin.X(), scaledMax.X()),
      std::min(scaledMin.Y(), scaledMax.Y()),
      std::min(scaledMin.Z(), scaledMax.Z()));
    const gz::math::Vector3d finalMax(
      std::max(scaledMin.X(), scaledMax.X()),
      std::max(scaledMin.Y(), scaledMax.Y()),
      std::max(scaledMin.Z(), scaledMax.Z()));

    const gz::math::AxisAlignedBox box(finalMin, finalMax);
    this->meshAabbCache_.emplace(uri, box);
    return box;
  }

  private: struct CollisionInfo
  {
    gz::math::AxisAlignedBox box;
    sdf::GeometryType geomType;
  };

  private: std::optional<CollisionInfo> CollisionInfoFor(
      const gz::sim::Entity _collision,
      const gz::sim::EntityComponentManager &_ecm) const
  {
    const auto *aabbComp =
      _ecm.Component<gz::sim::components::AxisAlignedBox>(_collision);
    const auto *geomComp =
      _ecm.Component<gz::sim::components::Geometry>(_collision);
    if (aabbComp && geomComp)
      return CollisionInfo{aabbComp->Data(), geomComp->Data().Type()};

    const auto *collisionElem =
      _ecm.Component<gz::sim::components::CollisionElement>(_collision);
    if (!collisionElem)
      return std::nullopt;

    const auto *geom = collisionElem->Data().Geom();
    if (!geom)
      return std::nullopt;

    const sdf::Mesh::AxisAlignedBoxCalculator meshCalc =
      [this](const sdf::Mesh &_mesh) -> std::optional<gz::math::AxisAlignedBox>
      {
        return this->MeshAabb(_mesh);
      };

    const auto localAabb = geom->AxisAlignedBox(meshCalc);
    if (!localAabb)
      return std::nullopt;

    const auto worldPose = this->WorldPoseFor(_collision, _ecm);
    if (!worldPose)
      return std::nullopt;

    const auto worldAabb = TransformAabb(*localAabb, *worldPose);
    if (!IsFiniteBox(worldAabb))
      return std::nullopt;
    return CollisionInfo{worldAabb, geom->Type()};
  }

  private: std::optional<gz::math::Pose3d> WorldPoseFor(
      const gz::sim::Entity _entity,
      const gz::sim::EntityComponentManager &_ecm) const
  {
    const auto *worldPoseComp =
      _ecm.Component<gz::sim::components::WorldPose>(_entity);
    if (worldPoseComp)
      return worldPoseComp->Data();

    gz::math::Pose3d pose;
    bool anyPose = false;
    gz::sim::Entity current = _entity;
    for (int depth = 0; depth < 16; ++depth)
    {
      if (const auto *poseComp = _ecm.Component<gz::sim::components::Pose>(current))
      {
        pose = poseComp->Data() * pose;
        anyPose = true;
      }

      const auto parent = this->ParentEntity(current, _ecm);
      if (parent == gz::sim::kNullEntity)
        break;

      if (const auto *parentWorldPose =
            _ecm.Component<gz::sim::components::WorldPose>(parent))
      {
        pose = parentWorldPose->Data() * pose;
        return pose;
      }

      current = parent;
    }

    if (!anyPose)
      return std::nullopt;

    return pose;
  }

  private: void PublishMap(const gz::sim::UpdateInfo &_info,
                           const gz::sim::EntityComponentManager &_ecm)
  {
    const double widthMeters = this->maxX_ - this->minX_;
    const double heightMeters = this->maxY_ - this->minY_;
    if (widthMeters <= 0.0 || heightMeters <= 0.0)
      return;

    const uint32_t width = static_cast<uint32_t>(
      std::ceil(widthMeters / this->resolution_));
    const uint32_t height = static_cast<uint32_t>(
      std::ceil(heightMeters / this->resolution_));
    if (width == 0 || height == 0)
      return;

    std::string data(width * height, static_cast<char>(this->defaultValue_));
    size_t occupiedCount = 0;

    _ecm.Each<gz::sim::components::Collision>(
        [&](const gz::sim::Entity &_entity,
            const gz::sim::components::Collision *) -> bool
        {
          const auto info = this->CollisionInfoFor(_entity, _ecm);
          if (!info)
            return true;
          if (!this->IncludeCollision(_entity, info->box, info->geomType, _ecm))
            return true;

          int minXi = static_cast<int>(std::floor(
            (info->box.Min().X() - this->minX_) / this->resolution_));
          int maxXi = static_cast<int>(std::floor(
            (info->box.Max().X() - this->minX_) / this->resolution_));
          int minYi = static_cast<int>(std::floor(
            (info->box.Min().Y() - this->minY_) / this->resolution_));
          int maxYi = static_cast<int>(std::floor(
            (info->box.Max().Y() - this->minY_) / this->resolution_));

          minXi = std::max(minXi, 0);
          minYi = std::max(minYi, 0);
          maxXi = std::min(maxXi, static_cast<int>(width) - 1);
          maxYi = std::min(maxYi, static_cast<int>(height) - 1);

          if (minXi > maxXi || minYi > maxYi)
            return true;

          for (int y = minYi; y <= maxYi; ++y)
          {
            const size_t row = static_cast<size_t>(y) * width;
            for (int x = minXi; x <= maxXi; ++x)
            {
              data[row + static_cast<size_t>(x)] =
                static_cast<char>(this->occupiedValue_);
            }
          }

          return true;
        });

    if (this->debugStats_ &&
        (_info.simTime - this->lastPublishLog_) >= this->debugStatsPeriod_)
    {
      size_t unknownCount = 0;
      size_t freeCount = 0;
      const int occupiedValue = this->occupiedValue_;
      const int defaultValue = this->defaultValue_;

      for (const unsigned char cell : data)
      {
        const int value = static_cast<int8_t>(cell);
        if (value == occupiedValue)
          ++occupiedCount;
        else if (value == defaultValue)
          ++unknownCount;
        else
          ++freeCount;
      }

      std::cerr << "[gz_gt_occupancy_map] map cells: total=" << data.size()
                << " occupied=" << occupiedCount
                << " unknown=" << unknownCount
                << " free=" << freeCount
                << " bounds=[" << this->minX_ << "," << this->maxX_
                << "]x[" << this->minY_ << "," << this->maxY_
                << "]"
                << std::endl;
      this->lastPublishLog_ = _info.simTime;
    }

    gz::msgs::OccupancyGrid msg;
    auto *header = msg.mutable_header();
    gz::msgs::Set(header->mutable_stamp(), _info.simTime);
    auto *frameData = header->add_data();
    frameData->set_key("frame_id");
    frameData->add_value(this->frameId_);

    auto *info = msg.mutable_info();
    gz::msgs::Set(info->mutable_map_load_time(), _info.simTime);
    info->set_resolution(this->resolution_);
    info->set_width(width);
    info->set_height(height);

    auto *origin = info->mutable_origin();
    origin->mutable_position()->set_x(this->minX_);
    origin->mutable_position()->set_y(this->minY_);
    origin->mutable_position()->set_z(0.0);
    origin->mutable_orientation()->set_w(1.0);
    origin->mutable_orientation()->set_x(0.0);
    origin->mutable_orientation()->set_y(0.0);
    origin->mutable_orientation()->set_z(0.0);

    msg.set_data(data);

    if (this->mapPub_)
      this->mapPub_.Publish(msg);
  }

  private: void DebugStats(const gz::sim::EntityComponentManager &_ecm) const
  {
    size_t totalCollisions = 0;
    size_t withAabbGeom = 0;
    size_t withCollisionElement = 0;
    size_t withWorldPose = 0;
    size_t withPose = 0;
    size_t withParentWorldPose = 0;
    size_t withElementAabb = 0;
    size_t poseResolved = 0;
    size_t infoResolved = 0;
    size_t included = 0;
    size_t planeSkipped = 0;
    size_t zSkipped = 0;
    size_t staticSkipped = 0;
    size_t missingModel = 0;

    _ecm.Each<gz::sim::components::Collision>(
      [&](const gz::sim::Entity &,
          const gz::sim::components::Collision *) -> bool
      {
        ++totalCollisions;
        return true;
      });

    _ecm.Each<gz::sim::components::Collision,
              gz::sim::components::AxisAlignedBox,
              gz::sim::components::Geometry>(
      [&](const gz::sim::Entity &,
          const gz::sim::components::Collision *,
          const gz::sim::components::AxisAlignedBox *,
          const gz::sim::components::Geometry *) -> bool
      {
        ++withAabbGeom;
        return true;
      });

    _ecm.Each<gz::sim::components::Collision,
              gz::sim::components::CollisionElement>(
      [&](const gz::sim::Entity &,
          const gz::sim::components::Collision *,
          const gz::sim::components::CollisionElement *) -> bool
      {
        ++withCollisionElement;
        return true;
      });

    _ecm.Each<gz::sim::components::Collision,
              gz::sim::components::WorldPose>(
      [&](const gz::sim::Entity &,
          const gz::sim::components::Collision *,
          const gz::sim::components::WorldPose *) -> bool
      {
        ++withWorldPose;
        return true;
      });

    _ecm.Each<gz::sim::components::Collision,
              gz::sim::components::Pose>(
      [&](const gz::sim::Entity &,
          const gz::sim::components::Collision *,
          const gz::sim::components::Pose *) -> bool
      {
        ++withPose;
        return true;
      });

    _ecm.Each<gz::sim::components::Collision>(
      [&](const gz::sim::Entity &_entity,
          const gz::sim::components::Collision *) -> bool
      {
        const auto parent = this->ParentEntity(_entity, _ecm);
        const auto *parentWorldPose =
          _ecm.Component<gz::sim::components::WorldPose>(parent);
        if (parentWorldPose)
          ++withParentWorldPose;
        return true;
      });

    _ecm.Each<gz::sim::components::Collision>(
      [&](const gz::sim::Entity &_entity,
          const gz::sim::components::Collision *) -> bool
      {
        const auto *collisionElem =
          _ecm.Component<gz::sim::components::CollisionElement>(_entity);
        if (collisionElem && collisionElem->Data().Geom())
        {
          const sdf::Mesh::AxisAlignedBoxCalculator meshCalc =
            [this](const sdf::Mesh &_mesh)
            {
              return this->MeshAabb(_mesh);
            };
          if (collisionElem->Data().Geom()->AxisAlignedBox(meshCalc))
            ++withElementAabb;
        }

        const auto info = this->CollisionInfoFor(_entity, _ecm);
        if (info)
          ++infoResolved;

        if (this->WorldPoseFor(_entity, _ecm))
          ++poseResolved;

        if (!info)
          return true;

        if (!this->includePlanes_ &&
            info->geomType == sdf::GeometryType::PLANE)
        {
          ++planeSkipped;
          return true;
        }

        if (info->box.Max().Z() < this->minZ_ || info->box.Min().Z() > this->maxZ_)
        {
          ++zSkipped;
          return true;
        }

        if (this->includeStaticOnly_)
        {
          const auto model = this->ModelFromCollision(_entity, _ecm);
          if (model == gz::sim::kNullEntity)
          {
            ++missingModel;
            return true;
          }

          auto isStatic = _ecm.Component<gz::sim::components::Static>(model);
          if (!isStatic || !isStatic->Data())
          {
            ++staticSkipped;
            return true;
          }
        }

        ++included;
        return true;
      });

    std::cerr << "[gz_gt_occupancy_map] collisions total=" << totalCollisions
              << " with_aabb=" << withAabbGeom
              << " with_collision_elem=" << withCollisionElement
              << " with_world_pose=" << withWorldPose
              << " with_pose=" << withPose
              << " with_parent_world_pose=" << withParentWorldPose
              << " elem_aabb=" << withElementAabb
              << " pose_resolved=" << poseResolved
              << " info_ok=" << infoResolved
              << " included=" << included
              << " plane_skip=" << planeSkipped
              << " z_skip=" << zSkipped
              << " static_skip=" << staticSkipped
              << " missing_model=" << missingModel
              << std::endl;
  }

  private: gz::transport::Node node_;
  private: gz::transport::Node::Publisher mapPub_;

  private: std::string topic_{"/map_gz"};
  private: std::string frameId_{"map"};
  private: double resolution_{0.05};
  private: double minZ_{0.05};
  private: double maxZ_{2.5};
  private: double updateRate_{1.0};
  private: bool includeStaticOnly_{true};
  private: bool includePlanes_{false};

  private: double minX_{-10.0};
  private: double maxX_{10.0};
  private: double minY_{-10.0};
  private: double maxY_{10.0};

  private: int defaultValue_{0};
  private: int occupiedValue_{100};

  private: bool boundsInitialized_{false};
  private: bool publishedOnce_{false};
  private: bool debugStats_{false};
  private: double debugStatsPeriodSec_{1.0};
  private: std::chrono::steady_clock::duration debugStatsPeriod_{0};
  private: std::chrono::steady_clock::duration lastUpdate_{0};
  private: std::chrono::steady_clock::duration lastDebug_{0};
  private: std::chrono::steady_clock::duration updatePeriod_{0};
  private: std::chrono::steady_clock::duration lastPublishLog_{0};

  private: mutable std::unordered_map<std::string, gz::math::AxisAlignedBox>
    meshAabbCache_;
};

}  // namespace gz_gt_occupancy_map::sim::systems

GZ_ADD_PLUGIN(
  gz_gt_occupancy_map::sim::systems::OccupancyMapSystem,
  gz::sim::System,
  gz::sim::ISystemConfigure,
  gz::sim::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(
  gz_gt_occupancy_map::sim::systems::OccupancyMapSystem,
  "gz_gt_occupancy_map::sim::systems::OccupancyMap")
