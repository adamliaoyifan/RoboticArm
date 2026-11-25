// Synthetic ECS transport peer: tests the installed helper, not physics.
#include <ignition/gazebo/EntityComponentManager.hh>
#include <ignition/gazebo/components/DetachableJoint.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Link.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/msgs/entity_plugin_v.pb.h>
#include <ignition/msgs/serialized_map.pb.h>
#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/stringmsg.pb.h>
#include <ignition/msgs/empty.pb.h>
#include <ignition/transport/Node.hh>
#include <fstream>
#include <mutex>
#include <thread>
#include <chrono>
namespace sim=ignition::gazebo;
namespace comp=sim::components;
sim::EntityComponentManager ecm;
std::mutex mutex;
sim::Entity parentModel,parentLink,childModel,childLink;
std::string mode,logPath;
sim::Entity entity(const std::string &name,sim::Entity parent,bool model) {
  auto id=ecm.CreateEntity();
  ecm.CreateComponent(id,comp::Name(name));
  ecm.CreateComponent(id,comp::ParentEntity(parent));
  if(model)ecm.CreateComponent(id,comp::Model());else ecm.CreateComponent(id,comp::Link());
  return id;
}
void joint(sim::Entity parent) {
  ecm.CreateComponent(ecm.CreateEntity(),comp::DetachableJoint({parent,childLink,"fixed"}));
}
bool state(ignition::msgs::SerializedStepMap &response) {
  std::lock_guard<std::mutex> lock(mutex);
  ecm.State(*response.mutable_state(),{}, {}, true);
  return true;
}
bool inject(const ignition::msgs::EntityPlugin_V &,ignition::msgs::Boolean &response) {
  std::ofstream(logPath,std::ios::app)<<"injection\n";
  {
    std::lock_guard<std::mutex> lock(mutex);
    if(mode=="healthy" || mode=="late")joint(parentLink);
    if(mode=="identity_drift") {
      ecm.Component<comp::Name>(childModel)->Data()="retired_child";
      childModel=entity("box",1,true);childLink=entity("suitcase_link",childModel,false);
      joint(parentLink);
    }
  }
  if(mode=="late")std::this_thread::sleep_for(std::chrono::milliseconds(2500));
  response.set_data(true);return true;
}
void detach(const ignition::msgs::Empty &) {
  std::lock_guard<std::mutex> lock(mutex);
  std::vector<sim::Entity> remove;
  ecm.Each<comp::DetachableJoint>([&](sim::Entity id,const comp::DetachableJoint *) {
    remove.push_back(id);return true;
  });
  for(auto id:remove)ecm.RemoveComponent<comp::DetachableJoint>(id);
  std::ofstream(logPath,std::ios::app)<<"detach\n";
}
int main(int argc,char **argv) {
  if(argc!=4)return 2;
  mode=argv[1];logPath=argv[2];
  auto world=ecm.CreateEntity();
  parentModel=entity("robot",world,true);parentLink=entity("elfin_link6",parentModel,false);
  childModel=entity("box",world,true);childLink=entity("suitcase_link",childModel,false);
  if(mode=="duplicate"){joint(parentLink);joint(parentLink);}
  if(mode=="wrong_parent")joint(999);
  ignition::transport::Node node;
  if(!node.Subscribe("/luggage/physical_attachment/box/detach",detach))return 5;
  if(mode!="missing_state" && !node.Advertise("/world/control/state",state))return 3;
  if(mode!="absent" && !node.Advertise("/world/control/entity/system/add",inject))return 4;
  auto fake=node.Advertise<ignition::msgs::StringMsg>("/luggage/physical_attachment/box/state");
  std::ofstream(argv[3])<<"ready\n";
  while(true) {
    if(mode=="forged_topic") {ignition::msgs::StringMsg s;s.set_data("attached");fake.Publish(s);}
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}
