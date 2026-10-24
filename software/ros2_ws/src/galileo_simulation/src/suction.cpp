// Copyright 2026 Équipe Galileo
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Suction cups for Gazebo: rows of cups, each row one vacuum circuit on one
// link. A row whose pump runs holds what every one of its cups sits on,
// through a fixed joint, and lets go once the pump stops. A single cup off
// the object leaks the whole row, as the cups of a circuit share one pump.
//
// A row mounted on a link other than the plugin's own (the plate's cups on
// the lift, the head's on the head) names it. A stone is held by one row at
// a time: a row that sucks and finds every cup on a stone already held
// elsewhere holds nothing, and tries again at every step. That is how a
// stone passes from the head to a plate cup: the plate's pump runs while the
// head holds, and the plate takes the stone on the step after the head lets
// go.
//
// <plugin filename="galileo_suction_system" name="galileo_simulation::Suction">
//   <link>lift</link>              the link carrying the cups of a row naming none
//   <cup_radius>0.01</cup_radius>
//   <reach>0.01</reach>            how far ahead of its lip a cup still seals
//   <row>                          one per circuit
//     <link>head</link>            optional: the link carrying this row's cups
//     <topic>/sim/actuators/vacuum_low_left</topic>   gz.msgs.Double, on from 0.5
//     <cup>x y z</cup>             lip centre in the row's link, facing +x
//   </row>
// </plugin>
//
// Only a dynamic box is held: the stones of the table. Detachable joints are
// created and removed directly, never through the DetachableJoint system,
// which attaches its child as soon as the simulation starts.

#include <gz/msgs/double.pb.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Static.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>
#include <sdf/Box.hh>
#include <sdf/Geometry.hh>

namespace galileo_simulation
{

namespace
{

// Contacts are resolved by the physics to about a millimetre.
constexpr double kSlack = 0.001;

struct Row
{
  std::string topic;
  gz::sim::Entity link{gz::sim::kNullEntity};
  std::vector<gz::math::Vector3d> cups;
  std::atomic<bool> on{false};
  std::vector<gz::sim::Entity> joints;
};

struct Box
{
  gz::sim::Entity link;
  gz::math::Pose3d pose;
  gz::math::Vector3d half;
};

gz::math::Vector3d to_world(const gz::math::Pose3d & frame, const gz::math::Vector3d & point)
{
  return frame.Pos() + frame.Rot().RotateVector(point);
}

bool inside(const Box & box, const gz::math::Vector3d & point)
{
  const auto local = box.pose.Rot().RotateVectorReverse(point - box.pose.Pos());
  return std::abs(local.X()) <= box.half.X() + kSlack &&
         std::abs(local.Y()) <= box.half.Y() + kSlack &&
         std::abs(local.Z()) <= box.half.Z() + kSlack;
}

}  // namespace

class Suction
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    model_ = gz::sim::Model(entity);
    const auto link_name = sdf->Get<std::string>("link");
    const auto plugin_link = model_.LinkByName(ecm, link_name);
    if (plugin_link == gz::sim::kNullEntity) {
      gzerr << "Suction: no link [" << link_name << "] in the model\n";
      return;
    }
    radius_ = sdf->Get<double>("cup_radius");
    reach_ = sdf->Get<double>("reach");
    auto element = sdf->Clone();
    for (auto row = element->FindElement("row"); row; row = row->GetNextElement("row")) {
      auto & added = rows_.emplace_back(std::make_unique<Row>());
      added->topic = row->Get<std::string>("topic");
      added->link = plugin_link;
      if (row->HasElement("link")) {
        const auto row_link = row->Get<std::string>("link");
        added->link = model_.LinkByName(ecm, row_link);
        if (added->link == gz::sim::kNullEntity) {
          gzerr << "Suction: no link [" << row_link << "] in the model, for the row ["
                << added->topic << "]\n";
          rows_.clear();
          return;
        }
      }
      for (auto cup = row->FindElement("cup"); cup; cup = cup->GetNextElement("cup")) {
        added->cups.push_back(cup->Get<gz::math::Vector3d>());
      }
    }
    // Listened to once every row is known good: the callbacks keep the rows.
    for (const auto & row : rows_) {
      Row * target = row.get();
      node_.Subscribe(
        target->topic, std::function<void(const gz::msgs::Double &)>(
          [target](const gz::msgs::Double & message) {target->on = message.data() >= 0.5;}));
    }
    configured_ = !rows_.empty();
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (!configured_ || info.paused) {
      return;
    }
    // The stones' boxes, read once a step and only if a row needs them.
    std::optional<std::vector<Box>> boxes;
    for (std::size_t index = 0; index < rows_.size(); ++index) {
      auto & row = *rows_[index];
      if (!row.on) {
        release(row, ecm);
      } else if (row.joints.empty()) {
        if (!boxes) {
          boxes = candidates(ecm);
        }
        grip(index, row, *boxes, ecm);
      }
    }
  }

private:
  void release(Row & row, gz::sim::EntityComponentManager & ecm)
  {
    for (const auto joint : row.joints) {
      ecm.RequestRemoveEntity(joint);
    }
    row.joints.clear();
  }

  // Seal the row if every cup sits on a stone, and hold the stones it sits on
  // that no other row holds.
  void grip(
    std::size_t index, Row & row, const std::vector<Box> & boxes,
    gz::sim::EntityComponentManager & ecm)
  {
    const auto frame = gz::sim::worldPose(row.link, ecm);
    std::vector<gz::sim::Entity> held;
    for (const auto & cup : row.cups) {
      const auto sealed = under(frame, cup, boxes);
      if (!sealed) {
        return;
      }
      if (std::find(held.begin(), held.end(), *sealed) == held.end()) {
        held.push_back(*sealed);
      }
    }
    for (const auto stone : held) {
      if (holding(stone, ecm)) {
        continue;
      }
      const auto joint = ecm.CreateEntity();
      ecm.CreateComponent(
        joint, gz::sim::components::DetachableJoint({row.link, stone, "fixed"}));
      row.joints.push_back(joint);
      gzdbg << "Suction: row " << index << " holds "
            << gz::sim::scopedName(stone, ecm) << "\n";
    }
  }

  // The stone the whole cup lies on, lip within reach of its face.
  std::optional<gz::sim::Entity> under(
    const gz::math::Pose3d & frame, const gz::math::Vector3d & lip,
    const std::vector<Box> & boxes) const
  {
    const gz::math::Vector3d ahead = lip + gz::math::Vector3d(reach_, 0.0, 0.0);
    const std::vector<gz::math::Vector3d> points{
      ahead,
      ahead + gz::math::Vector3d(0.0, radius_, 0.0),
      ahead - gz::math::Vector3d(0.0, radius_, 0.0),
      ahead + gz::math::Vector3d(0.0, 0.0, radius_),
      ahead - gz::math::Vector3d(0.0, 0.0, radius_)};
    for (const auto & box : boxes) {
      bool all = true;
      for (const auto & point : points) {
        all = all && inside(box, to_world(frame, point));
      }
      if (all) {
        return box.link;
      }
    }
    return std::nullopt;
  }

  bool holding(gz::sim::Entity stone, const gz::sim::EntityComponentManager & ecm) const
  {
    for (const auto & row : rows_) {
      for (const auto joint : row->joints) {
        const auto * info = ecm.Component<gz::sim::components::DetachableJoint>(joint);
        if (info != nullptr && info->Data().childLink == stone) {
          return true;
        }
      }
    }
    return false;
  }

  // Every box collision of a dynamic link outside this model.
  std::vector<Box> candidates(const gz::sim::EntityComponentManager & ecm) const
  {
    std::vector<Box> boxes;
    ecm.Each<gz::sim::components::Collision, gz::sim::components::Geometry,
      gz::sim::components::ParentEntity>(
      [&](const gz::sim::Entity & collision, const gz::sim::components::Collision *,
      const gz::sim::components::Geometry * geometry,
      const gz::sim::components::ParentEntity * parent) {
        if (geometry->Data().Type() != sdf::GeometryType::BOX) {
          return true;
        }
        const auto link = parent->Data();
        const auto * owner = ecm.Component<gz::sim::components::ParentEntity>(link);
        if (owner == nullptr || owner->Data() == model_.Entity()) {
          return true;
        }
        const auto * fixed = ecm.Component<gz::sim::components::Static>(owner->Data());
        if (fixed != nullptr && fixed->Data()) {
          return true;
        }
        const auto * offset = ecm.Component<gz::sim::components::Pose>(collision);
        boxes.push_back({
          link,
          gz::sim::worldPose(link, ecm) * (offset ? offset->Data() : gz::math::Pose3d::Zero),
          geometry->Data().BoxShape()->Size() / 2.0});
        return true;
      });
    return boxes;
  }

  gz::sim::Model model_{gz::sim::kNullEntity};
  double radius_{0.0};
  double reach_{0.0};
  bool configured_{false};
  std::vector<std::unique_ptr<Row>> rows_;
  gz::transport::Node node_;
};

}  // namespace galileo_simulation

GZ_ADD_PLUGIN(
  galileo_simulation::Suction, gz::sim::System,
  galileo_simulation::Suction::ISystemConfigure,
  galileo_simulation::Suction::ISystemPreUpdate)
