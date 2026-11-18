// Copyright 2026. Licensed under the Apache License, Version 2.0.
// Actual typed parameter-server controls for the production URDF reader.
#include "gz_ros2_control/urdf_parameter_reader.hpp"
#include <fstream>
#include <iostream>
#include <mutex>
#include <vector>

int main(int argc, char ** argv)
{
  std::string mode = "healthy", output;
  double total = 1.2, per_request = 0.2;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (i + 1 >= argc) {return 2;}
    if (arg == "--fixture") {mode = argv[++i];}
    else if (arg == "--fixture-file") {std::ifstream(argv[++i]) >> mode;}
    else if (arg == "--output") {output = argv[++i];}
    else if (arg == "--total-s") {total = std::stod(argv[++i]);}
    else if (arg == "--request-s") {per_request = std::stod(argv[++i]);}
    else {return 2;}
  }
  const std::vector<std::string> modes = {"healthy", "first_lost", "late_reply",
    "absent", "empty", "empty_then_healthy", "wrong_type", "invalid_xml", "shutdown"};
  if (std::find(modes.begin(), modes.end(), mode) == modes.end()) {return 2;}
  rclcpp::init(0, nullptr);
  auto client_node = std::make_shared<rclcpp::Node>("urdf_parameter_reader_control");
  rclcpp::NodeOptions options;
  options.start_parameter_services(false);
  auto server = std::make_shared<rclcpp::Node>("urdf_control_server", options);
  using Service = rcl_interfaces::srv::GetParameters;
  rclcpp::Service<Service>::SharedPtr service;
  size_t calls = 0;
  std::vector<std::thread> replies;
  if (mode != "absent" && mode != "shutdown") {
    std::function<void(std::shared_ptr<rmw_request_id_t>, std::shared_ptr<Service::Request>)> callback =
      [&](std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<Service::Request> request) {
        ++calls;
        if (mode == "first_lost" && calls == 1) {return;}
        Service::Response response;
        rcl_interfaces::msg::ParameterValue value;
        value.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
        value.string_value = "<robot name='fixture'><link name='base'/></robot>";
        if (request->names != std::vector<std::string>{"robot_description"}) {
          value.string_value.clear();
        }
        if (mode == "empty" || (mode == "empty_then_healthy" && calls == 1)) {
          value.string_value.clear();
        }
        if (mode == "wrong_type" || (mode == "late_reply" && calls == 1)) {
          value.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
        }
        if (mode == "invalid_xml") {value.string_value = "not a URDF";}
        response.values = {value};
        if (mode == "late_reply" && calls == 1) {
          replies.emplace_back([&, header, response]() mutable {
              std::this_thread::sleep_for(std::chrono::duration<double>(per_request * 1.8));
              if (rclcpp::ok()) {service->send_response(*header, response);}
            });
        } else {service->send_response(*header, response);}
      };
    service = server->create_service<Service>("/urdf_control_server/get_parameters", callback);
  }
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(client_node);
  executor.add_node(server);
  std::thread spin([&]() {executor.spin();});
  std::thread shutdown;
  if (mode == "shutdown") {
    shutdown = std::thread([]() {
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
        rclcpp::shutdown();
      });
  }
  auto result = gz_ros2_control::read_urdf_parameter(
    client_node, "/urdf_control_server", "robot_description", total, per_request);
  for (auto & reply : replies) {reply.join();}
  if (shutdown.joinable()) {shutdown.join();}
  executor.cancel();
  spin.join();
  if (rclcpp::ok()) {rclcpp::shutdown();}
  const auto record = std::string("{\"verdict\":\"") + (result.reason == "URDF_RECEIVED" ? "PASS" : "FAIL") + "\",\"fixture\":\"" + mode + "\",\"reason\":\"" + result.reason +
    "\",\"attempts\":" + std::to_string(result.attempts) + ",\"server_calls\":" +
    std::to_string(calls) + ",\"elapsed_s\":" + std::to_string(result.elapsed_s) +
    ",\"bytes\":" + std::to_string(result.xml.size()) + "}";
  std::cout << record << std::endl;
  if (!output.empty()) {std::ofstream(output) << record << std::endl;}
  return result.reason == "URDF_RECEIVED" ? 0 : 1;
}
