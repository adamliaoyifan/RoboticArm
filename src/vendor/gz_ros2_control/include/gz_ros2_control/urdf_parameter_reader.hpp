// Copyright 2026. Licensed under the Apache License, Version 2.0.
#ifndef GZ_ROS2_CONTROL__URDF_PARAMETER_READER_HPP_
#define GZ_ROS2_CONTROL__URDF_PARAMETER_READER_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <string>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <urdf_parser/urdf_parser.h>

namespace gz_ros2_control
{
struct UrdfReadResult
{
  std::string xml;
  std::string reason;
  size_t attempts{0};
  double elapsed_s{0.0};
};

// The caller spins this node on its existing executor. This is an idempotent
// parameter READ: a timed-out request may have reached the server. Remove its
// local pending future before retrying so a late reply cannot satisfy a later
// attempt or leak pending state. No controller or physics mutation occurs here.
inline UrdfReadResult read_urdf_parameter(
  const rclcpp::Node::SharedPtr & node, const std::string & remote_node,
  const std::string & parameter, double total_s = 30.0, double request_s = 5.0)
{
  using Clock = std::chrono::steady_clock;
  using namespace std::chrono_literals;
  UrdfReadResult result;
  const auto started = Clock::now();
  const auto deadline = started + std::chrono::duration<double>(total_s);
  auto finish = [&](const std::string & reason) {
      result.reason = reason;
      result.elapsed_s = std::chrono::duration<double>(Clock::now() - started).count();
      RCLCPP_INFO(node->get_logger(),
        "URDF_READ outcome=%s attempts=%zu elapsed_s=%.6f bytes=%zu",
        reason.c_str(), result.attempts, result.elapsed_s, result.xml.size());
      return result;
    };
  if (!std::isfinite(total_s) || !std::isfinite(request_s) || total_s <= 0 || request_s <= 0) {
    return finish("URDF_INVALID_BUDGET");
  }
  auto running = [&]() {return rclcpp::ok(node->get_node_base_interface()->get_context());};
  try {
  auto client = node->create_client<rcl_interfaces::srv::GetParameters>(
    remote_node + "/get_parameters");
  RCLCPP_INFO(node->get_logger(), "URDF_READ discovery remote=%s total_s=%.3f request_s=%.3f",
    remote_node.c_str(), total_s, request_s);
  while (running() && Clock::now() < deadline) {
    const auto remaining = std::max(deadline - Clock::now(), decltype(deadline - Clock::now())::zero());
    if (client->wait_for_service(std::min(
          std::chrono::duration_cast<std::chrono::nanoseconds>(remaining),
          std::chrono::duration_cast<std::chrono::nanoseconds>(100ms)))) {
      break;
    }
  }
  if (!running()) {return finish("URDF_SHUTDOWN");}
  if (!client->service_is_ready()) {return finish("URDF_SERVICE_UNAVAILABLE");}
  RCLCPP_INFO(node->get_logger(), "connected to service!! %s asking for %s",
    remote_node.c_str(), parameter.c_str());
  std::string last_reason = "URDF_RESPONSE_DEADLINE";
  while (running() && Clock::now() < deadline) {
    auto request = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
    request->names = {parameter};
    auto future = client->async_send_request(request);
    ++result.attempts;
    RCLCPP_INFO(node->get_logger(), "URDF_READ sent attempt=%zu request_id=%ld",
      result.attempts, static_cast<long>(future.request_id));
    const auto attempt_end = std::min(deadline, Clock::now() + std::chrono::duration<double>(request_s));
    bool ready = false;
    while (running() && Clock::now() < attempt_end) {
      const auto remaining = std::chrono::duration_cast<std::chrono::nanoseconds>(attempt_end - Clock::now());
      if (future.wait_for(std::min(remaining, std::chrono::duration_cast<std::chrono::nanoseconds>(50ms))) ==
        std::future_status::ready)
      {
        ready = true;
        break;
      }
    }
    if (!ready) {
      client->remove_pending_request(future);
      if (!running()) {return finish("URDF_SHUTDOWN");}
      last_reason = "URDF_RESPONSE_DEADLINE";
      RCLCPP_WARN(node->get_logger(), "URDF_READ response_timeout attempt=%zu request_id=%ld",
        result.attempts, static_cast<long>(future.request_id));
      continue;
    }
    const auto response = future.get();
    if (response->values.size() != 1) {return finish("URDF_INVALID_RESPONSE");}
    const auto & value = response->values.front();
    if (value.type != rcl_interfaces::msg::ParameterType::PARAMETER_STRING) {
      return finish("URDF_INVALID_TYPE");
    }
    if (value.string_value.empty()) {
      last_reason = "URDF_EMPTY_PARAMETER";
      std::this_thread::sleep_for(std::min(
          std::chrono::duration_cast<std::chrono::nanoseconds>(std::max(deadline - Clock::now(), decltype(deadline - Clock::now())::zero())),
          std::chrono::duration_cast<std::chrono::nanoseconds>(100ms)));
      continue;
    }
    if (!urdf::parseURDF(value.string_value)) {return finish("URDF_INVALID_XML");}
    result.xml = value.string_value;
    RCLCPP_INFO(node->get_logger(), "Received URDF from param server");
    return finish("URDF_RECEIVED");
  }
  return finish(running() ? last_reason : "URDF_SHUTDOWN");
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node->get_logger(), "URDF_READ exception=%s", error.what());
    return finish(running() ? "URDF_TRANSPORT_ERROR" : "URDF_SHUTDOWN");
  }
}
}  // namespace gz_ros2_control
#endif
