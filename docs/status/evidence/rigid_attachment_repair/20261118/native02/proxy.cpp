// Controlled acknowledgement delay. Side effect is forwarded ONCE to real Gazebo.
#include <ignition/transport/Node.hh>
#include <ignition/msgs/entity_plugin_v.pb.h>
#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/serialized_map.pb.h>
#include <chrono>
#include <fstream>
#include <thread>
#include <iostream>
#include <mutex>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
extern char **environ;
std::mutex cacheMutex;
ignition::msgs::SerializedStepMap cache;
std::string executable;
ignition::transport::Node upstream;
std::string logPath;
void log(const std::string &stage) {
  std::ofstream out(logPath, std::ios::app);
  out << stage << " " << std::chrono::steady_clock::now().time_since_epoch().count() << '\n';
}
bool state(ignition::msgs::SerializedStepMap &response) {
  // A blocking forward in a transport callback stalls its receive worker.
  // Serve an independently sampled real-world snapshot; preserve its sim stamp.
  std::lock_guard<std::mutex> guard(cacheMutex);
  response.CopyFrom(cache);
  return response.has_state();
}
bool inject(const ignition::msgs::EntityPlugin_V &request, ignition::msgs::Boolean &response) {
  log("injection_received");
  const auto input=logPath+".request.pb";
  {std::ofstream out(input,std::ios::binary); request.SerializeToOstream(&out);}
  // Separate process: never issue a blocking native RPC from its receive callback.
  char *args[]={const_cast<char*>(executable.c_str()),const_cast<char*>("--forward"),
                const_cast<char*>(input.c_str()),nullptr};
  pid_t child; int status=1;
  bool launched=posix_spawn(&child,executable.c_str(),nullptr,nullptr,args,environ)==0;
  if(launched)waitpid(child,&status,0);
  bool ok=launched && WIFEXITED(status) && WEXITSTATUS(status)==0;
  response.set_data(ok);
  log(ok ? "native_ack_true" : "native_ack_unknown");
  std::this_thread::sleep_for(std::chrono::milliseconds(3200));
  log("delayed_reply_returning");
  return ok;
}
int main(int argc,char **argv) {
  if(argc==3 && std::string(argv[1])=="--forward") {
    ignition::msgs::EntityPlugin_V request;
    std::ifstream input(argv[2],std::ios::binary);
    if(!request.ParseFromIstream(&input))return 5;
    ignition::msgs::Boolean reply; bool ok=false;
    return upstream.Request("/world/attachment_fixture/entity/system/add",request,2000,reply,ok)
           && ok && reply.data() ? 0 : 6;
  }
  if(argc!=2)return 2;
  executable=argv[0];
  logPath=argv[1];
  ignition::transport::Node node;
  if(!node.Advertise("/world/delayed/state",state) ||
     !node.Advertise("/world/absent/state",state) ||
     !node.Advertise("/world/delayed/entity/system/add",inject))return 3;
  bool ready=false;
  while(true) {
    ignition::msgs::SerializedStepMap current; bool ok=false;
    if(upstream.Request("/world/attachment_fixture/state",1000,current,ok) && ok && current.has_state()) {
      {std::lock_guard<std::mutex> guard(cacheMutex); cache.CopyFrom(current);}
      if(!ready){log("proxy_ready");ready=true;}
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  }
}
