// Controlled acknowledgement delay. Side effect is forwarded ONCE to real Gazebo.
#include <ignition/transport/Node.hh>
#include <ignition/msgs/entity_plugin_v.pb.h>
#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/serialized_map.pb.h>
#include <chrono>
#include <fstream>
#include <thread>
#include <iostream>
ignition::transport::Node upstream;
std::string logPath;
void log(const std::string &stage) {
  std::ofstream out(logPath, std::ios::app);
  out << stage << " " << std::chrono::steady_clock::now().time_since_epoch().count() << '\n';
}
bool state(ignition::msgs::SerializedStepMap &response) {
  log("state_entered");
  bool ok=false;
  bool received=upstream.Request("/world/attachment_fixture/state", 2000, response, ok);
  log(received && ok ? "state_forwarded" : "state_forward_timeout");
  return received && ok;
}
bool inject(const ignition::msgs::EntityPlugin_V &request, ignition::msgs::Boolean &response) {
  log("injection_received");
  bool ok=false;
  bool received=upstream.Request("/world/attachment_fixture/entity/system/add", request, 4000, response, ok);
  log(received && ok && response.data() ? "native_ack_true" : "native_ack_unknown");
  std::this_thread::sleep_for(std::chrono::milliseconds(3200));
  log("delayed_reply_returning");
  return received && ok;
}
int main(int argc,char **argv) {
  if(argc!=2)return 2;
  logPath=argv[1];
  ignition::transport::Node node;
  if(!node.Advertise("/world/delayed/state",state) ||
     !node.Advertise("/world/absent/state",state) ||
     !node.Advertise("/world/delayed/entity/system/add",inject))return 3;
  log("proxy_ready");
  while(true)std::this_thread::sleep_for(std::chrono::seconds(1));
}
