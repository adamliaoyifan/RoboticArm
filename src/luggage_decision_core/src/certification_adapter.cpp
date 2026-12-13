#include "luggage_decision_core/certification_adapter.hpp"
#include "luggage_decision_core/types.hpp"
#include "luggage_decision_core/route.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rcl/client.h>
#include <rcl/graph.h>
#include <rcl/wait.h>
#include <rmw/rmw.h>
#include <rosidl_typesupport_cpp/service_type_support.hpp>
#include <rosidl_typesupport_fastrtps_cpp/service_type_support.h>
#include <filesystem>
#include <cstring>
#include <thread>

namespace luggage_decision_core {
namespace {
struct Capture {
  const message_type_support_callbacks_t* request_callbacks;
  const message_type_support_callbacks_t* response_callbacks;
  std::string request, response;
  unsigned sends=0, receives=0;
};
thread_local Capture* active_capture=nullptr;
struct CaptureScope {
  explicit CaptureScope(Capture& capture) {
    if(active_capture)throw std::logic_error("NESTED_CERTIFICATE_CAPTURE");
    active_capture=&capture;
  }
  ~CaptureScope(){active_capture=nullptr;}
};
bool capture_send(const void* message,eprosima::fastcdr::Cdr& cdr) {
  if(!active_capture)return false;
  if(!active_capture->request_callbacks->cdr_serialize(message,cdr))return false;
  // FastRTPS sets payload.length to this same cursor after this callback.
  // This is the RMW-owned output buffer, not a second serialization.
  active_capture->request.assign(cdr.getBufferPointer(),cdr.getSerializedDataLength());
  ++active_capture->sends;
  return true;
}
bool capture_receive(eprosima::fastcdr::Cdr& cdr,void* message) {
  if(!active_capture)return false;
  if(!active_capture->response_callbacks->cdr_deserialize(cdr,message))return false;
  // Deserialization advances the cursor but leaves the received bytes intact.
  // ValidateRouteV2 ends in float64, with no trailing serialized fields/padding.
  active_capture->response.assign(cdr.getBufferPointer(),cdr.getSerializedDataLength());
  ++active_capture->receives;
  return true;
}
void require_ok(rcl_ret_t code,const char* operation) {
  if(code!=RCL_RET_OK) {
    const std::string detail=rcl_get_error_string().str;
    rcl_reset_error();
    throw std::runtime_error(std::string(operation)+":"+detail);
  }
}
}

struct CertificationAdapter::Impl {
  rclcpp::Context::SharedPtr context=std::make_shared<rclcpp::Context>();
  rclcpp::Node::SharedPtr node;
  rcl_client_t client=rcl_get_zero_initialized_client();
  rcl_wait_set_t wait=rcl_get_zero_initialized_wait_set();
  message_type_support_callbacks_t request_callbacks{},response_callbacks{};
  rosidl_message_type_support_t request_type{},response_type{};
  service_type_support_callbacks_t service_callbacks{};
  rosidl_service_type_support_t service_type{};
  const message_type_support_callbacks_t* original_request=nullptr;
  const message_type_support_callbacks_t* original_response=nullptr;
  bool client_initialized=false,wait_initialized=false;

  void initialize(const std::string& service) {
    if(std::strcmp(rmw_get_implementation_identifier(),"rmw_fastrtps_cpp")!=0)
      throw std::runtime_error("RAW_CERTIFICATE_REQUIRES_RMW_FASTRTPS_CPP");
    context->init(0,nullptr);
    node=std::make_shared<rclcpp::Node>("cpp_direct_certificate_client",rclcpp::NodeOptions().context(context));
    const auto* generic=rosidl_typesupport_cpp::get_service_type_support_handle<luggage_msgs::srv::ValidateRouteV2>();
    const auto* original=get_service_typesupport_handle(generic,"rosidl_typesupport_fastrtps_cpp");
    if(!original)throw std::runtime_error("CERTIFICATE_TYPESUPPORT_UNAVAILABLE");
    service_type=*original;
    service_callbacks=*static_cast<const service_type_support_callbacks_t*>(original->data);
    request_type=*service_callbacks.request_members_;response_type=*service_callbacks.response_members_;
    original_request=static_cast<const message_type_support_callbacks_t*>(request_type.data);
    original_response=static_cast<const message_type_support_callbacks_t*>(response_type.data);
    request_callbacks=*original_request;response_callbacks=*original_response;
    request_callbacks.cdr_serialize=capture_send;response_callbacks.cdr_deserialize=capture_receive;
    request_type.data=&request_callbacks;response_type.data=&response_callbacks;
    service_callbacks.request_members_=&request_type;service_callbacks.response_members_=&response_type;
    service_type.data=&service_callbacks;
    auto options=rcl_client_get_default_options();
    require_ok(rcl_client_init(&client,node->get_node_base_interface()->get_rcl_node_handle(),
                              &service_type,service.c_str(),&options),"CERTIFICATE_CLIENT_INIT");
    client_initialized=true;
    require_ok(rcl_wait_set_init(&wait,0,0,0,1,0,0,context->get_rcl_context().get(),
                                rcl_get_default_allocator()),"CERTIFICATE_WAIT_INIT");
    wait_initialized=true;
  }
  ~Impl() {
    if(wait_initialized && rcl_wait_set_fini(&wait)!=RCL_RET_OK)rcl_reset_error();
    if(client_initialized && rcl_client_fini(&client,node->get_node_base_interface()->get_rcl_node_handle())!=RCL_RET_OK)
      rcl_reset_error();
    node.reset();
    if(context->is_valid())context->shutdown("certificate adapter closed");
  }
};
CertificationAdapter::CertificationAdapter(const std::string& service):impl_(std::make_unique<Impl>()) {
  // Once Impl is owned, its destructor also covers partial initialization.
  impl_->initialize(service);
}
CertificationAdapter::~CertificationAdapter()=default;
bool CertificationAdapter::wait_for_service(double timeout_s) {
  if(!std::isfinite(timeout_s)||timeout_s<=0.||timeout_s>60.)throw std::invalid_argument("CERTIFICATE_READINESS_BUDGET");
  const auto end=DeadlineOwner::steady_seconds()+timeout_s;
  do {
    bool ready=false;
    require_ok(rcl_service_server_is_available(impl_->node->get_node_base_interface()->get_rcl_node_handle(),
                                               &impl_->client,&ready),"CERTIFICATE_READINESS");
    if(ready)return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }while(DeadlineOwner::steady_seconds()<end);
  return false;
}
CertificationResult CertificationAdapter::certify(luggage_msgs::srv::ValidateRouteV2::Request& request,
                                                   DeadlineOwner& deadline,const std::string& capture_folder,
                                                   const std::string& expected_model_sha256) {
  CertificationResult result;
  const double began=DeadlineOwner::steady_seconds();
  const double budget=deadline.begin_certification();
  result.workers_active=deadline.worker_count();
  if(budget<=0.){result.reason="CERTIFICATION_DEADLINE";return result;}
  const auto folder=std::filesystem::absolute(capture_folder);
  if(!std::filesystem::create_directory(folder))throw std::invalid_argument("CERTIFICATE_CAPTURE_ALREADY_EXISTS");
  Capture capture{impl_->original_request,impl_->original_response,{}, {},0,0};
  CaptureScope scope(capture);
  request.budget_s=std::max(0.,deadline.begin_certification());
  const double rpc_start=DeadlineOwner::steady_seconds(),end=rpc_start+request.budget_s;
  luggage_msgs::srv::ValidateRouteV2::Response response;
  bool received=false;
  try {
    int64_t sequence=0;
    require_ok(rcl_send_request(&impl_->client,&request,&sequence),"CERTIFICATE_SEND");
    while(DeadlineOwner::steady_seconds()<end) {
      require_ok(rcl_wait_set_clear(&impl_->wait),"CERTIFICATE_WAIT_CLEAR");
      require_ok(rcl_wait_set_add_client(&impl_->wait,&impl_->client,nullptr),"CERTIFICATE_WAIT_ADD");
      const auto remaining=end-DeadlineOwner::steady_seconds();
      if(remaining<=0.)break;
      const auto waited=rcl_wait(&impl_->wait,static_cast<int64_t>(std::min(.01,remaining)*1e9));
      if(waited==RCL_RET_TIMEOUT)continue;
      require_ok(waited,"CERTIFICATE_WAIT");
      rmw_request_id_t header{};
      const auto taken=rcl_take_response(&impl_->client,&header,&response);
      if(taken==RCL_RET_CLIENT_TAKE_FAILED)continue;
      require_ok(taken,"CERTIFICATE_TAKE");
      if(header.sequence_number!=sequence) {
        capture.response.clear();capture.receives=0;
        continue;
      }
      received=true;break;
    }
    result.rpc_s=DeadlineOwner::steady_seconds()-rpc_start;
    result.native_all_valid=received && response.result==0 && response.all_valid;
    if(!received || DeadlineOwner::steady_seconds()>=end)result.reason="CERTIFICATION_DEADLINE";
    else if(response.request_id!=request.request_id || response.route_digest!=request.route_digest ||
            response.scene_digest!=request.scene_digest || expected_model_sha256.empty() ||
            response.model_sha256!=expected_model_sha256)result.reason="CERTIFICATE_IDENTITY_MISMATCH";
    else if(!result.native_all_valid)result.reason="NATIVE_CERTIFICATE_REJECTED:"+response.detail;
    else result.accepted=deadline.may_accept_certificate(true);
  }catch(const std::exception& error){result.reason=error.what();result.rpc_s=DeadlineOwner::steady_seconds()-rpc_start;}
  const double capture_start=DeadlineOwner::steady_seconds();
  if(!capture.request.empty()) {
    result.request_path=(folder/"request.cdr").string();write_new_file(result.request_path,capture.request);
    result.request_sha256=sha256(capture.request);result.request_bytes=capture.request.size();
  }
  if(received && !capture.response.empty()) {
    result.response_path=(folder/"response.cdr").string();write_new_file(result.response_path,capture.response);
    result.response_sha256=sha256(capture.response);result.response_bytes=capture.response.size();
  }
  result.capture_complete=received && capture.sends==1 && capture.receives==1 &&
      !result.request_path.empty() && !result.response_path.empty();
  if(!result.capture_complete && result.reason.empty())result.reason="RAW_CERTIFICATE_CAPTURE_INCOMPLETE";
  result.accepted=result.accepted && result.capture_complete && deadline.may_accept_certificate(true);
  if(!result.accepted && result.reason.empty())result.reason="CERTIFICATION_DEADLINE";
  result.capture_s=DeadlineOwner::steady_seconds()-capture_start;
  result.elapsed_s=DeadlineOwner::steady_seconds()-began;
  return result;
}
}  // namespace luggage_decision_core
