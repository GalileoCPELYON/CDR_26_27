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

// The pawls of the Graal bay (ADR-060), as an approximation. The real pawls
// are flaps hinged in the bay sides: the pallet lifts them on its way up,
// they fall back flat under it, and it rests on them once the lift comes
// down. At Gazebo's 20 ms step the lift moves 3 mm, as much as the pawls
// reach under the pallet's feet: the contact of a 10 g flap with the pallet
// came out a different way on every run. This system keeps the outcome and
// drops the contact: a pallet that rose clear of the pawls inside the bay is
// held where it comes back down to their top, through a fixed joint, within
// one step of travel. The pawls themselves have no collision.
//
// The operator takes the Graal off the robot between two matches: the
// service /model/<model>/pawls/release (gz.msgs.Empty -> gz.msgs.Boolean)
// removes the joint at the next step and answers once it is gone.
//
// <plugin filename="galileo_pawls_system" name="galileo_simulation::Pawls">
//   <link>base_footprint</link>   the link the bay is cut in, x forward, z up
//   <grail>grail</grail>          the model the pawls catch, its first link
//   <bay>x0 x1 half_width</bay>   the bay in the link frame, along x and across
//   <pawl_z>0.305</pawl_z>        top of the pawls above the table
//   <clearance>0.0095</clearance> how far over them the pallet must rise
// </plugin>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/empty.pb.h>

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>

namespace galileo_simulation
{

class Pawls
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
    link_name_ = sdf->Get<std::string>("link");
    grail_name_ = sdf->Get<std::string>("grail");
    const auto bay = sdf->Get<gz::math::Vector3d>("bay");
    bay_x0_ = bay.X();
    bay_x1_ = bay.Y();
    bay_half_ = bay.Z();
    pawl_z_ = sdf->Get<double>("pawl_z");
    clearance_ = sdf->Get<double>("clearance");
    link_ = model_.LinkByName(ecm, link_name_);
    if (link_ == gz::sim::kNullEntity) {
      gzerr << "Pawls: no link [" << link_name_ << "] in the model\n";
    }
    const auto service = "/model/" + model_.Name(ecm) + "/pawls/release";
    if (!node_.Advertise(service, &Pawls::OnRelease, this)) {
      gzerr << "Pawls: could not advertise [" << service << "]\n";
    }
  }

  // Served on the transport's thread: the joint goes at the next step.
  bool OnRelease(const gz::msgs::Empty &, gz::msgs::Boolean & reply)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    release_ = true;
    const bool done = released_.wait_for(
      lock, std::chrono::seconds(2), [this]() {return !release_;});
    reply.set_data(done);
    return true;
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (release_) {
        if (joint_ != gz::sim::kNullEntity) {
          ecm.RequestRemoveEntity(joint_);
          joint_ = gz::sim::kNullEntity;
          gzdbg << "Pawls: the Graal is taken off the robot\n";
        }
        cleared_ = false;
        release_ = false;
        released_.notify_all();
      }
    }
    if (info.paused || link_ == gz::sim::kNullEntity || joint_ != gz::sim::kNullEntity) {
      return;
    }
    if (pallet_ == gz::sim::kNullEntity) {
      // The Graal stands in the world only when the launch asked for it.
      const auto grail = ecm.EntityByComponents(
        gz::sim::components::Name(grail_name_), gz::sim::components::Model());
      if (grail == gz::sim::kNullEntity) {
        return;
      }
      pallet_ = gz::sim::Model(grail).Links(ecm).front();
    }
    const auto pallet = gz::sim::worldPose(pallet_, ecm);
    const auto frame = gz::sim::worldPose(link_, ecm);
    // The pallet's link sits at its bottom face; the table is at z = 0.
    const auto local = frame.Rot().RotateVectorReverse(pallet.Pos() - frame.Pos());
    const bool in_bay = local.X() > bay_x0_ && local.X() < bay_x1_ &&
      std::abs(local.Y()) < bay_half_;
    const double bottom = pallet.Pos().Z();
    if (!in_bay) {
      cleared_ = false;
      return;
    }
    if (bottom >= pawl_z_ + clearance_) {
      cleared_ = true;
    } else if (cleared_ && bottom <= pawl_z_) {
      joint_ = ecm.CreateEntity();
      ecm.CreateComponent(
        joint_, gz::sim::components::DetachableJoint({link_, pallet_, "fixed"}));
      gzdbg << "Pawls: the pallet rests on the pawls at " << bottom << " m\n";
    }
  }

private:
  gz::sim::Model model_{gz::sim::kNullEntity};
  std::string link_name_;
  std::string grail_name_;
  gz::sim::Entity link_{gz::sim::kNullEntity};
  gz::sim::Entity pallet_{gz::sim::kNullEntity};
  gz::sim::Entity joint_{gz::sim::kNullEntity};
  double bay_x0_{0.0};
  double bay_x1_{0.0};
  double bay_half_{0.0};
  double pawl_z_{0.0};
  double clearance_{0.0};
  bool cleared_{false};
  gz::transport::Node node_;
  std::mutex mutex_;
  std::condition_variable released_;
  bool release_{false};
};

}  // namespace galileo_simulation

GZ_ADD_PLUGIN(
  galileo_simulation::Pawls, gz::sim::System,
  galileo_simulation::Pawls::ISystemConfigure,
  galileo_simulation::Pawls::ISystemPreUpdate)
