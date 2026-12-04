// Offline native-core replay. Clock control exists only in this standalone
// executable, never in the service request or production node parameters.
#include "luggage_planning/operation_local_phase.hpp"
#include <rclcpp/serialization.hpp>
#include <fstream>
#include <iostream>

using namespace luggage_planning::operation_local;

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    if (args.size() != 4 || (args[3] != "replay" && args[3] != "expire_after_branch"))
      throw std::invalid_argument("usage: request.cdr response.cdr replay|expire_after_branch [ROS args]");
    auto node = std::make_shared<rclcpp::Node>("grasp_local_check",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    robot_model_loader::RobotModelLoader loader(node, "robot_description", true);
    const auto model = loader.getModel();
    if (!model) throw std::runtime_error("MODEL_UNAVAILABLE");
    std::string xml, semantic;
    node->get_parameter("robot_description", xml);
    node->get_parameter("robot_description_semantic", semantic);
    std::ifstream input(args[1], std::ios::binary);
    if (!input) throw std::runtime_error("REQUEST_UNAVAILABLE");
    std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(input)), {});
    if (bytes.empty() || bytes.size() > 128*1024*1024)
      throw std::runtime_error("INVALID_REQUEST_SIZE");
    rclcpp::SerializedMessage serialized(bytes.size());
    auto& wire = serialized.get_rcl_serialized_message();
    std::copy(bytes.begin(), bytes.end(), wire.buffer);
    wire.buffer_length = bytes.size();
    PhaseService::Request request;
    rclcpp::Serialization<PhaseService::Request>().deserialize_message(&serialized, &request);
    PhaseService::Response response;
    double elapsed = 0.;
    if (args[3] == "expire_after_branch") {
      checkPhase(model, sha(xml+semantic), request, response, [&]() { return elapsed; },
          [&](unsigned, size_t branches) { if (branches) elapsed = request.budget_s; });
    } else checkPhase(model, sha(xml+semantic), request, response);
    rclcpp::SerializedMessage result;
    rclcpp::Serialization<PhaseService::Response>().serialize_message(&response, &result);
    std::ofstream output(args[2], std::ios::binary);
    const auto& result_wire = result.get_rcl_serialized_message();
    output.write(reinterpret_cast<const char*>(result_wire.buffer), result_wire.buffer_length);
    output.flush();
    if (!output) throw std::runtime_error("RESPONSE_WRITE_FAILED");
    std::cout << "{\"complete\":" << (response.complete ? "true" : "false")
              << ",\"branches\":" << response.branches.size()
              << ",\"reason\":" << std::quoted(response.reason) << "}\n";
    if (args[3] == "expire_after_branch" &&
        (response.branches.empty() || response.complete || response.reason != "DEADLINE"))
      throw std::runtime_error("PARTIAL_SUCCESS_CONTROL_FAILED: " + response.reason);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
