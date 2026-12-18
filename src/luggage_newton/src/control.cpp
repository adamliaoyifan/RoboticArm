#include <array>
#include <cmath>
#include <cstdlib>
#include <sys/socket.h>

#include <hardware_interface/system_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace luggage_newton {
using Axes = std::array<double, 6>;
struct Tick {
  int64_t epoch, ns;
  Axes position, velocity;
};
struct Target {
  int64_t epoch, ns;
  Axes position;
};
static_assert(sizeof(Tick) == 112 && sizeof(Target) == 64);

int control_fd() {
  const auto value = std::getenv("NEWTON_CONTROL_FD");
  return value ? std::stoi(value) : -1;
}

class Arm final : public hardware_interface::SystemInterface {
  Tick tick_{};
  Axes target_{};
  int fd_ = -1;

public:
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override {
    fd_ = control_fd();
    if (fd_ < 3 || info.joints.size() != 6) return CallbackReturn::ERROR;
    for (size_t i = 0; i < 6; ++i) {
      const auto & j = info.joints[i];
      if (j.name != "elfin_joint" + std::to_string(i+1) ||
          j.command_interfaces.size() != 1 || j.command_interfaces[0].name != "position" ||
          j.state_interfaces.size() != 2 || j.state_interfaces[0].name != "position" ||
          j.state_interfaces[1].name != "velocity") return CallbackReturn::ERROR;
      target_[i] = tick_.position[i] = std::stod(j.state_interfaces[0].initial_value);
    }
    return SystemInterface::on_init(info);
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override {
    std::vector<hardware_interface::StateInterface> states;
    for (size_t i = 0; i < 6; ++i) {
      states.emplace_back(info_.joints[i].name, "position", &tick_.position[i]);
      states.emplace_back(info_.joints[i].name, "velocity", &tick_.velocity[i]);
    }
    return states;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
    std::vector<hardware_interface::CommandInterface> commands;
    for (size_t i = 0; i < 6; ++i)
      commands.emplace_back(info_.joints[i].name, "position", &target_[i]);
    return commands;
  }

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration &) override {
    Tick frame;
    if (recv(fd_, &frame, sizeof(frame), MSG_TRUNC | MSG_DONTWAIT) != sizeof(frame) ||
        frame.epoch <= 0 || (tick_.epoch && frame.epoch != tick_.epoch) ||
        frame.ns != tick_.ns + 10000000 || frame.ns != time.nanoseconds())
      throw std::runtime_error("invalid Newton control cycle");
    for (size_t i = 0; i < 6; ++i)
      if (!std::isfinite(frame.position[i]) || !std::isfinite(frame.velocity[i]))
        throw std::runtime_error("invalid Newton state");
    tick_ = frame;
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override {
    Target out{tick_.epoch, tick_.ns, target_};
    for (double q : target_)
      if (!std::isfinite(q)) throw std::runtime_error("invalid trajectory command");
    if (send(fd_, &out, sizeof(out), MSG_NOSIGNAL) != sizeof(out))
      throw std::runtime_error("Newton bridge disconnected");
    return hardware_interface::return_type::OK;
  }
};
}

PLUGINLIB_EXPORT_CLASS(luggage_newton::Arm, hardware_interface::SystemInterface)
