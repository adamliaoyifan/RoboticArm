// Remove robot returns before O integrates rays. Each discarded endpoint
// discards its entire ray: it must never clear space behind the robot.
// Geometry is the actual robot_description, at the cloud acquisition TF.
#include <moveit/robot_model/robot_model.h>
#include <moveit/point_containment_filter/shape_mask.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <openssl/sha.h>
#include <cstring>
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <sstream>
#include "observer_payload_mask.hpp"
#include "observer_acquisition_queue.hpp"

using Cloud = sensor_msgs::msg::PointCloud2;
using Handle = point_containment_filter::ShapeHandle;
namespace {
std::string sha(const std::string& text) {
  unsigned char digest[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char*>(text.data()), text.size(), digest);
  std::string result;
  for (auto b : digest) {
    result += "0123456789abcdef"[b >> 4];
    result += "0123456789abcdef"[b & 15];
  }
  return result;
}
Eigen::Isometry3d transform(const geometry_msgs::msg::Transform& msg) {
  Eigen::Quaterniond q(msg.rotation.w, msg.rotation.x, msg.rotation.y, msg.rotation.z);
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.translation() = Eigen::Vector3d(msg.translation.x, msg.translation.y, msg.translation.z);
  if (!q.coeffs().allFinite() || std::abs(q.squaredNorm() - 1.) > 1e-5 ||
      !result.translation().allFinite())
    throw std::runtime_error("invalid acquisition transform");
  result.linear() = q.toRotationMatrix();
  return result;
}
struct Body { std::string link; Eigen::Isometry3d origin; };
class SelfMask : public rclcpp::Node {
public:
  SelfMask() : Node("observer_self_mask"), buffer_(get_clock()), listener_(buffer_) {
    // Scheduling/resource bounds, never geometric or acquisition-time tolerance.
    const auto tf_wait_s = declare_parameter<double>("tf_wait_timeout_s", .2);
    const auto tf_queue_size = declare_parameter<int64_t>("tf_queue_size", 8);
    const auto tf_queue_bytes = declare_parameter<int64_t>("tf_queue_max_bytes", 16777216);
    const auto tf_poll_s = declare_parameter<double>("tf_poll_period_s", .01);
    if (!std::isfinite(tf_wait_s) || tf_wait_s <= 0. || tf_queue_size <= 0 ||
        tf_queue_bytes <= 0 || !std::isfinite(tf_poll_s) || tf_poll_s <= 0.)
      throw std::runtime_error("positive finite acquisition TF queue bounds required");
    const auto xml = declare_parameter<std::string>("robot_description", "");
    const auto semantic_xml = declare_parameter<std::string>("robot_description_semantic", "");
    const auto urdf = urdf::parseURDF(xml);
    if (!urdf) throw std::runtime_error("actual robot_description required");
    auto semantic = std::make_shared<srdf::Model>();
    if (!semantic->initString(*urdf, semantic_xml))
      throw std::runtime_error("actual semantic description required");
    model_ = std::make_shared<moveit::core::RobotModel>(urdf, semantic);
    payload_ = std::make_unique<ObserverPayloadMask>(
        declare_parameter<bool>("require_payload_mask_barrier", false));
    payload_service_ = create_service<ObserverPayloadMask::Service>(
        "/luggage/observation/set_payload_mask",
        [this](const ObserverPayloadMask::Service::Request::SharedPtr request,
               ObserverPayloadMask::Service::Response::SharedPtr response) {
          try {
            const auto now=get_clock()->now();
            payload_->transition(*request,now.nanoseconds());
            response->accepted=true; response->reason="PAYLOAD_MASK_BARRIER_ACK";
            response->effective_stamp=now;
          } catch (const std::exception& error) { response->reason=error.what(); }
        });
    padding_ = declare_parameter<double>("self_mask_padding_m", 0.);
    if (!std::isfinite(padding_) || padding_ < 0.)
      throw std::runtime_error("finite nonnegative self-mask error bound required");
    for (const auto* link : model_->getLinkModelsWithCollisionGeometry()) {
      const auto& shapes = link->getShapes();
      const auto& origins = link->getCollisionOriginTransforms();
      for (size_t i = 0; i < shapes.size(); ++i) {
        // No hand-fitted volumes or scale. Nonzero padding requires an
        // explicit source error bound; Gazebo derives it from range resolution.
        auto handle = mask_.addShape(shapes[i], 1., padding_);
        bodies_.emplace(handle, Body{link->getName(), origins.at(i)});
      }
    }
    if (bodies_.empty()) throw std::runtime_error("robot has no collision bodies");
    model_sha_ = sha(xml + semantic_xml);
    mask_.setTransformCallback([this](Handle handle, Eigen::Isometry3d& out) {
      out = poses_.at(handle); return true;
    });
    status_ = create_publisher<std_msgs::msg::String>("/luggage/observation/self_mask_status", 10);
    for (const auto& name : {"optical", "lidar"}) {
      const auto output = std::string("/luggage/observation/") + name + "_points";
      auto publisher = create_publisher<Cloud>(output, 10);
      auto queue = std::make_shared<ObserverAcquisitionQueue>(
          tf_wait_s, size_t(tf_queue_size), size_t(tf_queue_bytes),
          [this](const Cloud& input) { return acquisition_wait_reason(input); },
          [this, publisher, name](const Cloud& input, double wait_ms) {
            update(input, publisher, name, wait_ms);
          },
          [this, name](const Cloud& input, const std::string& reason, double wait_ms) {
            publish_status(input, name, "REFUSED: " + reason, 0, 0, 0, wait_ms);
          });
      acquisition_queues_.push_back(queue);
      subscriptions_.push_back(create_subscription<Cloud>(output + "_unmasked", rclcpp::SensorDataQoS(),
          [queue](Cloud::ConstSharedPtr input) { queue->submit(std::move(input)); }));
    }
    acquisition_timer_ = create_wall_timer(std::chrono::duration<double>(tf_poll_s), [this] {
      for (const auto& queue : acquisition_queues_) queue->poll();
    });
  }
private:
  std::string acquisition_wait_reason(const Cloud& input) {
    // Preserve the original immediate validation/payload refusal reasons.
    if (input.header.frame_id.empty() ||
        (input.header.stamp.sec == 0 && input.header.stamp.nanosec == 0) ||
        input.is_bigendian || input.point_step == 0 ||
        input.row_step < input.width * input.point_step ||
        input.data.size() < size_t(input.row_step) * input.height) return "";
    try {
      const rclcpp::Time stamp(input.header.stamp);
      const auto& payload = payload_->at(stamp.nanoseconds());
      if (payload.mode == 1) return "";  // Waiting cannot resolve that past barrier.
      std::string error;
      if (payload.mode == 2 && !buffer_.canTransform(input.header.frame_id,
          payload.tool_frame, stamp, rclcpp::Duration::from_seconds(0.), &error))
        return "payload tool " + payload.tool_frame + ": " + error;
      for (const auto& entry : bodies_) {
        const auto& link = entry.second.link;
        if (!buffer_.canTransform(input.header.frame_id, link, stamp,
                                 rclcpp::Duration::from_seconds(0.), &error))
          return "robot body " + link + ": " + error;
      }
    } catch (const std::exception&) {
      return "";  // update() reports the original acquisition-state error.
    }
    return "";
  }
  void update(const Cloud& input, const rclcpp::Publisher<Cloud>::SharedPtr& publisher,
              const std::string& sensor, double wait_ms) {
    size_t removed = 0, clipped = 0, payload_removed = 0;
    std::string reason = "FILTERED";
    try {
      if (input.header.frame_id.empty() ||
          (input.header.stamp.sec == 0 && input.header.stamp.nanosec == 0))
        throw std::runtime_error("nonzero acquisition stamp and physical frame required");
      if (input.is_bigendian || input.point_step == 0 ||
          input.row_step < input.width * input.point_step ||
          input.data.size() < size_t(input.row_step) * input.height)
        throw std::runtime_error("unsupported point layout");
      // ShapeMask itself can continue after a failed transform callback.
      // Resolve EVERY body first; missing exact-stamp TF drops the whole cloud.
      std::map<std::string, Eigen::Isometry3d> links;
      const rclcpp::Time stamp(input.header.stamp);
      const auto& payload=payload_->at(stamp.nanoseconds());
      if (payload.mode==1) throw std::runtime_error("payload transition unresolved");
      Eigen::Isometry3d box_input=Eigen::Isometry3d::Identity();
      if (payload.mode==2) box_input=(transform(buffer_.lookupTransform(
          input.header.frame_id,payload.tool_frame,stamp).transform)*payload.tool_box).inverse();
      std::array<size_t,3> xyz_offsets{};
      if (payload.mode==2) {
        for (size_t axis=0; axis<3; ++axis) {
          const std::string name(1,"xyz"[axis]);
          auto field=std::find_if(input.fields.begin(),input.fields.end(),
              [&](const auto& f){return f.name==name && f.datatype==7 && f.count==1;});
          if (field==input.fields.end() || field->offset+sizeof(float)>input.point_step)
            throw std::runtime_error("payload mask requires float32 xyz");
          xyz_offsets[axis]=field->offset;
        }
      }
      for (const auto& [handle, body] : bodies_) {
        if (!links.count(body.link))
          links.emplace(body.link, transform(buffer_.lookupTransform(
              input.header.frame_id, body.link, stamp).transform));
        poses_[handle] = links.at(body.link) * body.origin;
      }
      std::vector<int> labels;
      mask_.maskContainment(input, Eigen::Vector3d::Zero(), 0.,
                            std::numeric_limits<double>::max(), labels);
      if (labels.size() != size_t(input.width) * input.height)
        throw std::runtime_error("mask size mismatch");
      Cloud output = input;
      output.height = 1; output.width = 0; output.data.clear();
      for (size_t i = 0; i < labels.size(); ++i) {
        if (labels[i] == point_containment_filter::ShapeMask::INSIDE) { ++removed; continue; }
        if (labels[i] != point_containment_filter::ShapeMask::OUTSIDE) { ++clipped; continue; }
        const auto offset = (i / input.width) * input.row_step + (i % input.width) * input.point_step;
        if (payload.mode==2) {
          Eigen::Vector3d point;
          for (size_t axis=0; axis<3; ++axis) {
            float value; std::memcpy(&value,input.data.data()+offset+xyz_offsets[axis],sizeof(float));
            point[axis]=value;
          }
          if (point.allFinite() && ((box_input*point).cwiseAbs().array() <=
              (payload.half_size.array()+padding_)).all()) { ++payload_removed; continue; }
        }
        output.data.insert(output.data.end(), input.data.begin() + offset,
                           input.data.begin() + offset + input.point_step);
        ++output.width;
      }
      output.row_step = output.width * output.point_step;
      // Empty clouds remain empty; never replace removed hits with infinity.
      publisher->publish(output);
    } catch (const std::exception& error) {
      reason = std::string("REFUSED: ") + error.what();
    }
    publish_status(input, sensor, reason, removed, clipped, payload_removed, wait_ms);
  }
  void publish_status(const Cloud& input, const std::string& sensor, const std::string& reason,
                      size_t removed, size_t clipped, size_t payload_removed, double wait_ms) {
    std::ostringstream report;
    report << "sensor=" << sensor << " stamp=" << input.header.stamp.sec << '.'
           << input.header.stamp.nanosec << " input=" << input.width * input.height
           << " robot_removed=" << removed << " clipped=" << clipped << " bodies=" << bodies_.size()
           << " payload_removed=" << payload_removed
           << " padding_m=" << padding_
           << " tf_wait_ms=" << wait_ms
           << " model_sha256=" << model_sha_ << " reason=" << reason;
    std_msgs::msg::String status; status.data = report.str(); status_->publish(status);
  }
  moveit::core::RobotModelPtr model_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  point_containment_filter::ShapeMask mask_;
  std::map<Handle, Body> bodies_;
  std::map<Handle, Eigen::Isometry3d> poses_;
  std::string model_sha_;
  std::unique_ptr<ObserverPayloadMask> payload_;
  rclcpp::Service<ObserverPayloadMask::Service>::SharedPtr payload_service_;
  double padding_ = 0.;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  std::vector<rclcpp::Subscription<Cloud>::SharedPtr> subscriptions_;
  std::vector<std::shared_ptr<ObserverAcquisitionQueue>> acquisition_queues_;
  rclcpp::TimerBase::SharedPtr acquisition_timer_;
};
}
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<SelfMask>()); }
  catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("observer_self_mask"), "%s", error.what());
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown(); return 0;
}
