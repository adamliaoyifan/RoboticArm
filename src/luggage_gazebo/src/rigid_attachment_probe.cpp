// One mutation, then read-only reconciliation against the actual entity graph.
// A transport timeout is an unknown outcome, never permission to inject again.
#include <ignition/gazebo/EntityComponentManager.hh>
#include <ignition/gazebo/components/DetachableJoint.hh>
#include <ignition/gazebo/components/Link.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/entity_plugin_v.pb.h>
#include <ignition/msgs/empty.pb.h>
#include <ignition/msgs/serialized_map.pb.h>
#include <ignition/transport/Node.hh>
#include <ignition/transport/NodeShared.hh>
#include <google/protobuf/struct.pb.h>
#include <google/protobuf/util/json_util.h>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>

namespace sim = ignition::gazebo;
namespace comp = sim::components;
using Clock = std::chrono::steady_clock;
using Entity = sim::Entity;

struct Identity { Entity parentModel, parentLink, childModel, childLink; };

Entity unique(sim::EntityComponentManager &ecm, const std::string &name,
              Entity parent, bool model) {
  Entity found = sim::kNullEntity;
  unsigned count = 0;
  ecm.Each<comp::Name, comp::ParentEntity>(
    [&](Entity entity, const comp::Name *n, const comp::ParentEntity *p) {
      if (n->Data() == name && (parent == sim::kNullEntity || p->Data() == parent)
          && (model ? ecm.Component<comp::Model>(entity) != nullptr
                    : ecm.Component<comp::Link>(entity) != nullptr)) {
        found = entity; ++count;
      }
      return true;
    });
  if (count != 1) throw std::runtime_error("ENTITY_IDENTITY_NOT_UNIQUE:" + name);
  return found;
}

Identity identify(sim::EntityComponentManager &ecm, const std::string &robot,
                  const std::string &link, const std::string &box) {
  auto parent = unique(ecm, robot, sim::kNullEntity, true);
  auto child = unique(ecm, box, sim::kNullEntity, true);
  return {parent, unique(ecm, link, parent, false), child,
          unique(ecm, "suitcase_link", child, false)};
}

unsigned joints(sim::EntityComponentManager &ecm, const Identity &id) {
  unsigned matches = 0;
  ecm.Each<comp::DetachableJoint>([&](Entity, const comp::DetachableJoint *joint) {
    const auto &d = joint->Data();
    if (d.childLink == id.childLink) {
      if (d.parentLink != id.parentLink || d.jointType != "fixed")
        throw std::runtime_error("CONFLICTING_CHILD_JOINT");
      ++matches;
    }
    return true;
  });
  if (matches > 1) throw std::runtime_error("DUPLICATE_CHILD_JOINT");
  return matches;
}

int run(int argc, char **argv, ignition::transport::Node &node) {
  // action world robot parent-link box budget-seconds evidence-dir [four IDs]
  if (argc != 8 && argc != 12) return 2;
  const auto start = Clock::now();
  google::protobuf::Struct result;
  auto &fields = *result.mutable_fields();
  fields["success"].set_bool_value(false);
  std::ofstream events(std::string(argv[7]) + "/native_events.jsonl");
  auto event = [&](const std::string &stage, const std::string &detail) {
    google::protobuf::Struct record;
    (*record.mutable_fields())["stage"].set_string_value(stage);
    (*record.mutable_fields())["detail"].set_string_value(detail);
    (*record.mutable_fields())["elapsed_sec"].set_number_value(
      std::chrono::duration<double>(Clock::now()-start).count());
    std::string json; google::protobuf::util::MessageToJsonString(record, &json);
    events << json << '\n'; events.flush();
  };
  try {
    if (!events) throw std::runtime_error("CAPTURE_UNAVAILABLE");
    const std::string action = argv[1], world = argv[2], robot = argv[3];
    const std::string link = argv[4], box = argv[5];
    if (action != "attach" && action != "detach") throw std::runtime_error("BAD_ACTION");
    // Names become topic/XML names; reject delimiters instead of interpolating them.
    for (const auto &name : {world, robot, link, box})
      if (name.empty() || name.find_first_not_of(
          "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-") != std::string::npos)
        throw std::runtime_error("INVALID_ENTITY_NAME");
    const auto deadline = start + std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(std::stod(argv[6])));
    auto remaining = [&]() {
      auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(deadline-Clock::now()).count();
      if (ms <= 0) throw std::runtime_error("RECONCILIATION_DEADLINE");
      return static_cast<unsigned>(ms);
    };
    auto transport = ignition::transport::NodeShared::Instance();
    fields["response_endpoint"].set_string_value(transport->myRequesterAddress);
    fields["response_identity"].set_string_value(transport->responseReceiverId.ToString());
    unsigned snapshot_attempt = 0;
    auto snapshot = [&](const std::string &label) {
      ignition::msgs::SerializedStepMap state;
      bool accepted = false;
      bool received = node.Request("/world/"+world+"/state",
          std::min(remaining(), 1000u), state, accepted);
      event("snapshot_transport", "attempt="+std::to_string(++snapshot_attempt)+
          ";received="+std::to_string(received)+";accepted="+std::to_string(accepted)+
          ";has_state="+std::to_string(state.has_state()));
      event("snapshot", received && accepted ? label : "unavailable");
      if (!received || !accepted || !state.has_state()) return std::unique_ptr<sim::EntityComponentManager>{};
      std::ofstream raw(std::string(argv[7])+"/"+label+".pb", std::ios::binary);
      if (!state.SerializeToOstream(&raw)) throw std::runtime_error("SNAPSHOT_CAPTURE_FAILED");
      auto ecm = std::make_unique<sim::EntityComponentManager>();
      ecm->SetState(state.state());
      return ecm;
    };
    auto baseline = snapshot("baseline");
    while (!baseline) {
      remaining(); std::this_thread::sleep_for(std::chrono::milliseconds(100));
      baseline = snapshot("baseline");
    }
    const auto id = identify(*baseline, robot, link, box);
    Entity ids[] = {id.parentModel, id.parentLink, id.childModel, id.childLink};
    const char *keys[] = {"parent_model_id", "parent_link_id", "child_model_id", "child_link_id"};
    for (unsigned i=0; i<4; ++i) {
      fields[keys[i]].set_string_value(std::to_string(ids[i]));
      if (action == "detach" && (argc != 12 || std::stoull(argv[8+i]) != ids[i]))
        throw std::runtime_error("RELEASE_IDENTITY_CHANGED");
    }
    auto before = joints(*baseline, id);
    if (before != (action == "attach" ? 0u : 1u))
      throw std::runtime_error("UNEXPECTED_BASELINE_JOINT");
    const std::string topic = "/luggage/physical_attachment/"+box;
    if (action == "attach") {
      ignition::msgs::EntityPlugin_V request;
      request.mutable_entity()->set_id(id.parentModel);
      auto plugin = request.add_plugins();
      plugin->set_name("ignition::gazebo::systems::DetachableJoint");
      plugin->set_filename("ignition-gazebo-detachable-joint-system");
      plugin->set_innerxml("<parent_link>"+link+"</parent_link><child_model>"+box+
        "</child_model><child_link>suitcase_link</child_link><attach_topic>"+topic+
        "/attach</attach_topic><detach_topic>"+topic+"/detach</detach_topic><output_topic>"+
        topic+"/state</output_topic>");
      std::ofstream input(std::string(argv[7])+"/injection_request.pb", std::ios::binary);
      if (!request.SerializeToOstream(&input)) throw std::runtime_error("REQUEST_CAPTURE_FAILED");
      input.close();
      ignition::msgs::Boolean response; bool accepted = false;
      event("injection_submit", "one submission; ambiguous outcome must not be retried");
      const bool received = node.Request("/world/"+world+"/entity/system/add", request,
          std::min(remaining(), 2000u), response, accepted);
      fields["rpc_received"].set_bool_value(received);
      fields["rpc_accepted"].set_bool_value(accepted);
      fields["rpc_data"].set_bool_value(response.data());
      event("injection_response", received ? response.DebugString() : "timeout_or_unavailable");
      if (received && (!accepted || !response.data())) throw std::runtime_error("PLUGIN_EXPLICITLY_REFUSED");
    } else {
      auto pub = node.Advertise<ignition::msgs::Empty>(topic+"/detach");
      while (!pub.HasConnections()) {
        remaining(); std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      remaining();
      if (!pub.Publish(ignition::msgs::Empty{})) throw std::runtime_error("DETACH_PUBLISH_FAILED");
      event("detach_submit", "one publication");
      // Publisher must live through reconciliation, not just its first send.
      while (true) {
        auto current = snapshot("latest");
        if (current) {
          auto now = identify(*current, robot, link, box);
          if (now.parentModel != id.parentModel || now.parentLink != id.parentLink ||
              now.childModel != id.childModel || now.childLink != id.childLink)
            throw std::runtime_error("ENTITY_IDENTITY_CHANGED");
          if (joints(*current, id) == 0) break;
        }
        remaining(); std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
    if (action == "attach") {
      while (true) {
        auto current = snapshot("latest");
        if (current) {
          auto now = identify(*current, robot, link, box);
          if (now.parentModel != id.parentModel || now.parentLink != id.parentLink ||
              now.childModel != id.childModel || now.childLink != id.childLink)
            throw std::runtime_error("ENTITY_IDENTITY_CHANGED");
          if (joints(*current, id) == 1) break;
        }
        remaining(); std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
    remaining();
    fields["success"].set_bool_value(true);
    fields["reason"].set_string_value("NATIVE_JOINT_"+action+"_CONFIRMED");
  } catch (const std::exception &error) {
    fields["reason"].set_string_value(error.what());
    event("refused", error.what());
  }
  fields["elapsed_sec"].set_number_value(std::chrono::duration<double>(Clock::now()-start).count());
  std::string json; google::protobuf::util::MessageToJsonString(result, &json);
  std::cout << json << std::endl;
  return fields["success"].bool_value() ? 0 : 1;
}

int main(int argc, char **argv) {
  ignition::transport::Node node;
  if (argc != 2 || std::string(argv[1]) != "--serve") return run(argc, argv, node);
  // One transport endpoint for the owner's lifetime. No command replay or
  // automatic worker restart: the Python owner preserves uncertain outcomes.
  std::string line;
  while (std::getline(std::cin, line)) {
    google::protobuf::ListValue request;
    if (!google::protobuf::util::JsonStringToMessage(line, &request).ok()) return 2;
    std::vector<std::string> args{argv[0]};
    for (const auto &value : request.values()) {
      if (value.kind_case() != google::protobuf::Value::kStringValue) return 2;
      args.push_back(value.string_value());
    }
    if (args.size() != 8 && args.size() != 12) return 2;
    std::vector<char *> pointers;
    for (auto &arg : args) pointers.push_back(arg.data());
    // A refusal terminates this worker; it never accepts a follow-up mutation
    // after an unresolved outcome. The result line is already flushed by run.
    if (run(pointers.size(), pointers.data(), node) != 0) return 1;
  }
  return 0;
}
