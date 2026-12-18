#include <cstdlib>
#include <cstring>
#include <sys/socket.h>
#include <thread>
#include <controller_manager/controller_manager.hpp>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char ** argv) {
  const char * value = std::getenv("NEWTON_CONTROL_FD");
  if (!value) return 2;
  const int fd = std::stoi(value);
  rclcpp::init(argc, argv);
  auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  auto manager = std::make_shared<controller_manager::ControllerManager>(executor);
  if (manager->get_update_rate() != 100 || !manager->get_parameter("use_sim_time").as_bool())
    return 2;
  executor->add_node(manager);
  std::thread services([&] { executor->spin(); });
  int status = 0;
  try {
    const auto period = rclcpp::Duration::from_nanoseconds(10000000);
    int64_t header[2];
    while (rclcpp::ok()) {
      const auto size = recv(fd, header, sizeof(header), MSG_PEEK | MSG_TRUNC);
      if (size == 4 && std::memcmp(header, "STOP", 4) == 0) break;
      if (size != 112)
        throw std::runtime_error("Newton control stream interrupted");
      const rclcpp::Time now(header[1], RCL_ROS_TIME);
      manager->read(now, period);
      if (manager->update(now, period) != controller_interface::return_type::OK)
        throw std::runtime_error("controller update failed");
      manager->write(now, period);
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(manager->get_logger(), "%s", e.what());
    status = 1;
  }
  executor->cancel();
  services.join();
  if (rclcpp::ok()) rclcpp::shutdown();
  return status;
}
