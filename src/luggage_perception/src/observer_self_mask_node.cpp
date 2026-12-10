// Remove robot returns before O integrates rays. Each discarded endpoint
// discards its entire ray: it must never clear space behind the robot.
// Geometry is the actual robot_description, at the cloud acquisition TF.
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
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
#include <chrono>
#include <cmath>
#include <map>
#include <sstream>
#include "observer_payload_mask.hpp"
#include "lidar_admission_and_filter.hpp"
#include "lidar_noise_filter.hpp"
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <mutex>
#include "lidar_imu_tier1.hpp"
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
    direct_lidar_ = declare_parameter<bool>("direct_lidar_admission", false);
    lidar_topic_ = declare_parameter<std::string>("lidar_input_topic", "/luggage/observation/lidar_points_unmasked");
    luggage_lidar::AdmissionConfig admission_config;
    admission_config.point_timestamp_unit=declare_parameter<std::string>("point_timestamp_unit","ns");
    admission_config.max_future_skew_s=declare_parameter<double>("max_future_skew_s",.005);
    lidar_frame_=declare_parameter<std::string>("lidar_frame", "livox_frame");
    admission_config.frame=lidar_frame_;
    admission_config.require_settled=declare_parameter<bool>("require_settled", true);
    admission_config.max_age_s=declare_parameter<double>("max_age_s",1.);
    admission_config.min_range_m=declare_parameter<double>("min_range_m",.1);
    admission_config.max_joint_velocity_rad_s=declare_parameter<double>("max_joint_velocity_rad_s",1.5);
    admission_config.filter_livox_tag=declare_parameter<bool>("filter_livox_tag",true);
    const auto tag_mask=declare_parameter<int64_t>("livox_tag_reject_mask",15);
    if(tag_mask<0 || tag_mask>255) throw std::runtime_error("INVALID_TAG_MASK");
    admission_config.tag_reject_mask=uint8_t(tag_mask);
    admission_=std::make_unique<luggage_lidar::Admission>(admission_config);
    luggage_lidar::DeskewConfig deskew_config;
    deskew_config.enabled=declare_parameter<bool>("deskew_enabled",true);
    deskew_config.static_joint_delta_rad=declare_parameter<double>("static_joint_delta_rad",.002);
    deskew_config.max_slice_duration_ms=declare_parameter<double>("max_slice_duration_ms",25.);
    deskew_config.max_slice_origin_travel_m=declare_parameter<double>("max_slice_origin_travel_m",.005);
    noise_filter_config_.veil.enabled=declare_parameter<bool>("lidar_veil_filter_enabled",false);
    noise_filter_config_.veil.angle_bin_rad=declare_parameter<double>("lidar_veil_angle_bin_rad",0.015);
    noise_filter_config_.veil.max_ray_angle_deg=declare_parameter<double>("lidar_veil_max_ray_angle_deg",8.0);
    noise_filter_config_.veil.min_depth_jump_m=declare_parameter<double>("lidar_veil_min_depth_jump_m",0.04);
    noise_filter_config_.ror.enabled=declare_parameter<bool>("lidar_ror_enabled",false);
    noise_filter_config_.ror.voxel_size_m=declare_parameter<double>("lidar_ror_voxel_size_m",0.02);
    const auto ror_min_neighbors=declare_parameter<int64_t>("lidar_ror_min_neighbors",3);
    if(ror_min_neighbors<0) throw std::runtime_error("INVALID_ROR_MIN_NEIGHBORS");
    noise_filter_config_.ror.min_neighbors=static_cast<size_t>(ror_min_neighbors);
    luggage_lidar::validate_noise_filter_config(noise_filter_config_);
    const auto calibration=declare_parameter<std::string>("structure_calibration_file", "");
    structure_frame_=declare_parameter<std::string>("structure_frame", "container_link");
    const auto geometry=declare_parameter<std::string>("structure_geometry_hash", "");
    const auto mount=declare_parameter<std::string>("structure_sensor_mount_id", "");
    if(!calibration.empty()) structure_=std::make_unique<luggage_lidar::StructureTerminal>(calibration,structure_frame_,geometry,mount);
    luggage_lidar::Tier1Config tier1_config;
    tier1_config.enabled=declare_parameter<bool>("imu_tier1_enabled", false);
    tier1_config.gate_deg_s=declare_parameter<double>("imu_tier1_gate_deg_s", 5.);
    tier1_config.static_window_s=declare_parameter<double>("imu_tier1_static_window_s", 1.5);
    tier1_config.static_joint_delta_rad=deskew_config.static_joint_delta_rad;
    tier1_config.gravity_unhealthy_deg=declare_parameter<double>("imu_tier1_gravity_unhealthy_deg", 1.);
    tier1_=std::make_unique<luggage_lidar::ImuTier1>(tier1_config);
    joints_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions joint_options; joint_options.callback_group=joints_group_;
    joints_subscription_=create_subscription<sensor_msgs::msg::JointState>("/joint_states",rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
        try {
          luggage_lidar::JointSample sample; sample.stamp=rclcpp::Time(msg->header.stamp).seconds();
          for(size_t i=0;i<6;++i) {
            auto it=std::find(msg->name.begin(),msg->name.end(),"elfin_joint"+std::to_string(i+1));
            if(it==msg->name.end() || size_t(it-msg->name.begin())>=msg->position.size()) return;
            sample.positions[i]=msg->position[it-msg->name.begin()];
          }
          std::lock_guard<std::mutex> lock(joints_mutex_); joints_.push(sample);
          tier1_->push_joints(sample.stamp, sample.positions);
        } catch(const std::exception& error) { RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),1000,"%s",error.what()); }
      },joint_options);
    imu_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions imu_options; imu_options.callback_group=imu_group_;
    const auto imu_topic=declare_parameter<std::string>("imu_topic", "/livox/imu");
    imu_subscription_=create_subscription<sensor_msgs::msg::Imu>(imu_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
        try {
          luggage_lidar::ImuSample sample;
          sample.stamp=rclcpp::Time(msg->header.stamp).seconds();
          sample.gyro=Eigen::Vector3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
          sample.accel=Eigen::Vector3d(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
          tier1_->push_imu(sample);
        } catch(const std::exception& error) { RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),1000,"%s",error.what()); }
      }, imu_options);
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
    payload_padding_ = declare_parameter<double>("payload_mask_padding_m", 0.);
    if (!std::isfinite(payload_padding_) || payload_padding_ < 0.)
      throw std::runtime_error("finite nonnegative payload-mask error bound required");
    deskew_config.payload_padding_m=payload_padding_;
    deskew_config.padding_m=padding_;
    if(direct_lidar_) deskew_=std::make_unique<luggage_lidar::FkDeskew>(model_,admission_config.frame,deskew_config);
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
    lidar_status_=create_publisher<std_msgs::msg::String>("/luggage/observation/lidar_status",10);
    for (const auto& name : {"optical", "lidar"}) {
      const auto output = std::string("/luggage/observation/") + name + "_points";
      auto publisher = create_publisher<Cloud>(output, 10);
      auto queue = std::make_shared<ObserverAcquisitionQueue>(
          tf_wait_s, size_t(tf_queue_size), size_t(tf_queue_bytes),
          [this, name](const Cloud& input) {
            return std::string(name)=="lidar" && direct_lidar_ ? lidar_wait_reason(input) : acquisition_wait_reason(input);
          },
          [this, publisher, name](const Cloud& input, double wait_ms) {
            if(std::string(name)=="lidar" && direct_lidar_) update_lidar(input,publisher,wait_ms);
            else update(input, publisher, name, wait_ms);
          },
          [this, name](const Cloud& input, const std::string& reason, double wait_ms) {
            publish_status(input, name, "REFUSED: " + reason, 0, 0, 0, wait_ms);
          });
      acquisition_queues_.push_back(queue);
      subscriptions_.push_back(create_subscription<Cloud>(std::string(name)=="lidar"?lidar_topic_:output + "_unmasked", rclcpp::SensorDataQoS(),
          [queue](Cloud::ConstSharedPtr input) { queue->submit(std::move(input)); }));
    }
    acquisition_timer_ = create_wall_timer(std::chrono::duration<double>(tf_poll_s), [this] {
      for (const auto& queue : acquisition_queues_) queue->poll();
    });
  }
private:
  static luggage_lidar::CloudView cloud_view(const Cloud& input) {
    luggage_lidar::CloudView view{input.header.frame_id,rclcpp::Time(input.header.stamp).seconds(),input.is_bigendian,
      input.width,input.height,input.point_step,input.row_step,input.data.size(),input.data.data(),{}};
    for(const auto& f:input.fields) view.fields.push_back({f.name,f.offset,f.datatype,f.count});
    return view;
  }
  std::string lidar_wait_reason(const Cloud& input) {
    luggage_lidar::Admitted scan;
    luggage_lidar::CloudView view;
    try { view=cloud_view(input); scan=admission_->decode(view); }
    catch(const std::exception&) { return ""; } // Terminal validation is reported by consume.
    if(get_clock()->now().seconds()+admission_->max_future_skew_s()<scan.timing.end)
      return "SCAN_IN_FUTURE";
    luggage_lidar::JointHistory history;
    { std::lock_guard<std::mutex> lock(joints_mutex_); history=joints_; }
    try { history.velocity(admission_->required_begin(view.stamp,scan),scan.timing.end); }
    catch(const std::exception&) { return "JOINT_GAP"; }
    if(structure_) {
      // Bracketing stamped transforms also covers interpolated slice centers.
      for(double t:{scan.timing.begin,scan.timing.end,view.stamp}) {
        std::string error;
        if(!buffer_.canTransform(structure_frame_,input.header.frame_id,
            rclcpp::Time(int64_t(std::llround(t*1e9))),rclcpp::Duration::from_seconds(0.),&error))
          return "STRUCTURE_TF: "+error;
      }
    }
    return "";
  }
  void update_lidar(const Cloud& input,const rclcpp::Publisher<Cloud>::SharedPtr& publisher,double wait_ms) {
    try {
      luggage_lidar::JointHistory history;
      { std::lock_guard<std::mutex> lock(joints_mutex_); history=joints_; }
      const double stamp=rclcpp::Time(input.header.stamp).seconds();
      const auto view=cloud_view(input);
      const auto admitted=admission_->process(view,get_clock()->now().seconds(),history);
      // Stage 1: raw-ray veil filter BEFORE FK deskew; never alter admitted.timing.
      const auto veil_began=std::chrono::steady_clock::now();
      const auto veil=luggage_lidar::filter_veil_points(admitted.points,noise_filter_config_.veil);
      double noise_filter_ms=std::chrono::duration<double,std::milli>(
          std::chrono::steady_clock::now()-veil_began).count();
      auto result=deskew_->process(veil.points,stamp,admitted.has_timestamps,history,
        [this](double time) {
          const auto& state=payload_->at(int64_t(std::llround(time*1e9)));
          return luggage_lidar::Payload{state.mode,state.tool_frame,state.tool_box,state.half_size};
        }, &admitted.timing);
      // Stage 2: post-deskew, post-self-mask voxel-hash ROR per motion-compensated slice.
      size_t ror_removed=0;
      const auto ror_began=std::chrono::steady_clock::now();
      for(auto& slice:result.slices) {
        auto ror=luggage_lidar::filter_voxel_ror(slice.points,noise_filter_config_.ror);
        ror_removed+=ror.ror_removed;
        slice.points=std::move(ror.points);
      }
      noise_filter_ms+=std::chrono::duration<double,std::milli>(
          std::chrono::steady_clock::now()-ror_began).count();
      luggage_lidar::Tier1State tier1_state;
      size_t slices_dropped=0;
      double max_residual_deg_s=0.;
      std::vector<char> keep_slice(result.slices.size(), 1);
      if(tier1_->enabled()) {
        moveit::core::RobotState fk_state(model_);
        auto pose_at=[&](double t) {
          fk_state.setToDefaultValues();
          const auto q=history.at(t);
          for(int j=0;j<6;++j) fk_state.setVariablePosition("elfin_joint"+std::to_string(j+1), q[j]);
          fk_state.updateLinkTransforms();
          return fk_state.getGlobalLinkTransform(lidar_frame_);
        };
        const double up_stamp=admitted.timing.end;
        Eigen::Vector3d expected_up=Eigen::Vector3d::UnitZ();
        if(history.brackets(up_stamp, up_stamp))
          expected_up=pose_at(up_stamp).linear().transpose()*Eigen::Vector3d::UnitZ();
        tier1_->update_static(expected_up);
        tier1_state=tier1_->state();
        for(size_t i=0;i<result.slices.size();++i) {
          const auto& slice=result.slices[i];
          const auto omega=luggage_lidar::ImuTier1::body_omega(
              pose_at(slice.begin).linear(), pose_at(slice.end).linear(), slice.end-slice.begin);
          const auto decision=tier1_->decide(slice.begin, slice.end, omega);
          max_residual_deg_s=std::max(max_residual_deg_s, decision.residual_deg_s);
          if(decision.drop) { keep_slice[i]=0; ++slices_dropped; }
        }
      }
      // Prepare all slices before publishing: any missing calibration TF refuses the whole scan.
      std::vector<Cloud> outputs;
      for(size_t slice_index=0; slice_index<result.slices.size(); ++slice_index) {
        if(!keep_slice[slice_index]) continue;
        const auto& slice=result.slices[slice_index];
        Cloud output=input; output.height=1; output.width=slice.points.size(); output.data.clear();
        if(slice.deskewed) output.header.stamp=rclcpp::Time(int64_t(std::llround(slice.stamp*1e9)));
        Eigen::Isometry3d structure_from_input=Eigen::Isometry3d::Identity();
        if(structure_) {
          structure_from_input=transform(buffer_.lookupTransform(structure_frame_,input.header.frame_id,output.header.stamp).transform);
          for(const auto& f:input.fields) if(f.name=="structure_terminal") throw std::runtime_error("STRUCTURE_FIELD_ALREADY_PRESENT");
          sensor_msgs::msg::PointField field;field.name="structure_terminal";field.offset=output.point_step;field.datatype=2;field.count=1;
          output.fields.push_back(field);++output.point_step;
        }
        output.row_step=output.width*output.point_step; output.data.reserve(output.row_step);
        for(const auto& point:slice.points) {
          const size_t source=(point.source_index/input.width)*input.row_step+(point.source_index%input.width)*input.point_step;
          const size_t dest=output.data.size();
          output.data.insert(output.data.end(),input.data.begin()+source,input.data.begin()+source+input.point_step);
          if(slice.deskewed) for(const auto& f:input.fields) {
            if(f.name=="timestamp" && f.datatype==8) {
              const double value=slice.stamp/admission_->timestamp_scale();
              std::memcpy(output.data.data()+dest+f.offset,&value,sizeof(value));
              continue;
            }
            auto axis=std::string("xyz").find(f.name);
            if(f.name.size()!=1 || axis==std::string::npos) continue;
            if(f.datatype==7) {const float value=point.xyz[axis];std::memcpy(output.data.data()+dest+f.offset,&value,4);}
            else {const double value=point.xyz[axis];std::memcpy(output.data.data()+dest+f.offset,&value,8);}
          }
          if(structure_) output.data.push_back(structure_->classify(structure_from_input*point.xyz,structure_from_input.translation()));
        }
        outputs.push_back(std::move(output));
      }
      admission_->commit(stamp);
      for(const auto& output:outputs) publisher->publish(output);
      const auto bias_deg=tier1_state.gyro_bias*(180./3.14159265358979323846);
      std::ostringstream reason;reason<<"FILTERED slices="<<outputs.size()<<" deskewed="<<result.slices.front().deskewed
        <<" fk_buckets="<<result.fk_buckets<<" origin_shift_m="<<result.max_origin_shift_m
        <<" veil_removed="<<veil.veil_removed<<" ror_removed="<<ror_removed
        <<" noise_filter_ms="<<noise_filter_ms
        <<" imu_tier1="<<(tier1_->enabled()?1:0)
        <<" bias_ready="<<(tier1_state.bias_ready?1:0)
        <<" gyro_bias_deg_s="<<bias_deg.x()<<","<<bias_deg.y()<<","<<bias_deg.z()
        <<" gravity_tilt_deg="<<tier1_state.gravity_tilt_deg
        <<" gravity_unhealthy="<<(tier1_state.gravity_unhealthy?1:0)
        <<" slices_dropped="<<slices_dropped
        <<" max_residual_deg_s="<<max_residual_deg_s;
      publish_status(input,"lidar",reason.str(),result.robot_removed,admitted.filtered,result.payload_removed,wait_ms);
    } catch(const std::exception& error) {publish_status(input,"lidar",std::string("REFUSED: ")+error.what(),0,0,0,wait_ms);}
  }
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
              (payload.half_size.array()+payload_padding_)).all()) { ++payload_removed; continue; }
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
    if(sensor=="lidar") lidar_status_->publish(status);
  }
  bool direct_lidar_=false;
  std::string lidar_topic_,structure_frame_,lidar_frame_;
  std::unique_ptr<luggage_lidar::ImuTier1> tier1_;
  rclcpp::CallbackGroup::SharedPtr imu_group_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  std::mutex joints_mutex_;
  luggage_lidar::JointHistory joints_;
  rclcpp::CallbackGroup::SharedPtr joints_group_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_subscription_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr lidar_status_;
  std::unique_ptr<luggage_lidar::Admission> admission_;
  std::unique_ptr<luggage_lidar::FkDeskew> deskew_;
  luggage_lidar::NoiseFilterConfig noise_filter_config_;
  std::unique_ptr<luggage_lidar::StructureTerminal> structure_;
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
  double payload_padding_ = 0.;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  std::vector<rclcpp::Subscription<Cloud>::SharedPtr> subscriptions_;
  std::vector<std::shared_ptr<ObserverAcquisitionQueue>> acquisition_queues_;
  rclcpp::TimerBase::SharedPtr acquisition_timer_;
};
}
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),2);
    auto node=std::make_shared<SelfMask>();
    executor.add_node(node); executor.spin();
  }
  catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("observer_self_mask"), "%s", error.what());
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown(); return 0;
}
