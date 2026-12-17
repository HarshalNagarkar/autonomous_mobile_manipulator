// A switchable fixed joint models a secure parallel-jaw grasp in DART.
// Both proximity and measured finger travel gate the latch.
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <atomic>

using namespace gz::sim;
class PorterGrasp final : public System, public ISystemConfigure, public ISystemPreUpdate {
  gz::transport::Node bus;
  gz::transport::Node::Publisher state;
  Entity hand{}, cube{}, left{}, right{}, latch{};
  std::atomic<bool> request{false};
  int ticks=0;
  void OnCommand(const gz::msgs::Boolean &msg) { request.store(msg.data()); }
 public:
  void Configure(const Entity &id, const std::shared_ptr<const sdf::Element> &,
                 EntityComponentManager &ecm, EventManager &) override {
    Model robot(id);
    hand=robot.LinkByName(ecm,"hand");
    left=robot.JointByName(ecm,"left_finger_joint");
    right=robot.JointByName(ecm,"right_finger_joint");
    bus.Subscribe("/grasp", &PorterGrasp::OnCommand, this);
    state=bus.Advertise<gz::msgs::StringMsg>("/grasp_state");
  }
  void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override {
    if (info.paused) return;
    if (!cube) {
      Entity item=ecm.EntityByComponents(components::Model(),components::Name("parcel"));
      if (item) cube=Model(item).LinkByName(ecm,"cube");
    }
    if (!hand || !cube) return;
    auto closed=[&](Entity j) {
      auto p=ecm.Component<components::JointPosition>(j);
      return p && !p->Data().empty() && p->Data()[0]>.019;
    };
    auto rel=worldPose(hand,ecm).Inverse()*worldPose(cube,ecm);
    auto p=rel.Pos();
    bool near=std::abs(p.X())<.036 && std::abs(p.Y())<.023 && std::abs(p.Z()-.15)<.031;
    if (!latch && request && near && closed(left) && closed(right)) {
      latch=ecm.CreateEntity();
      ecm.CreateComponent(latch,components::DetachableJoint({hand,cube,"fixed"}));
    } else if (latch && !request) {
      ecm.RequestRemoveEntity(latch);
      latch=kNullEntity;
    }
    if (++ticks%40==0) {
      gz::msgs::StringMsg msg;
      msg.set_data(latch ? "held" : near ? "aligned" : "open");
      state.Publish(msg);
    }
  }
};
GZ_ADD_PLUGIN(PorterGrasp, System, PorterGrasp::ISystemConfigure, PorterGrasp::ISystemPreUpdate)
