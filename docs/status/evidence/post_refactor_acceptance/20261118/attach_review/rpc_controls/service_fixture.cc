// Controlled ign-transport peer, not a Gazebo server or plugin implementation.
#include <ignition/transport/Node.hh>
#include <ignition/msgs/entity_plugin_v.pb.h>
#include <ignition/msgs/boolean.pb.h>
#include <atomic>
#include <chrono>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>

std::string eventPath;
int delayMs = 0;
std::atomic<bool> completed{false};

void Record(const char *stage)
{
  const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  std::ofstream out(eventPath, std::ios::app);
  out << "{\"stage\":\"" << stage << "\",\"monotonic_ns\":" << stamp << "}\n";
}

bool Handle(const ignition::msgs::EntityPlugin_V &, ignition::msgs::Boolean &reply)
{
  Record("request_received");
  // This marker is a controlled stand-in for a committed side effect.
  // No Gazebo entity, plugin, joint or ROS state exists in this fixture.
  Record("fixture_effect_committed");
  std::this_thread::sleep_for(std::chrono::milliseconds(delayMs));
  reply.set_data(true);
  Record("reply_callback_returning");
  completed = true;
  return true;
}

int main(int argc, char **argv)
{
  if (argc != 4) return 2;
  eventPath = argv[1];
  delayMs = std::stoi(argv[2]);
  ignition::transport::Node node;
  if (!node.Advertise("/world/attachment_rpc_control/entity/system/add", Handle)) return 3;
  std::ofstream ready(argv[3]);
  ready << "advertised\n";
  ready.close();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(12);
  while (!completed && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  return completed ? 0 : 4;
}
