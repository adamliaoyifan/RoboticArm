// Test peer observes the opposite RMW boundary and writes nonzero CDR padding.
#include <luggage_msgs/srv/validate_route_v2.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl/service.h>
#include <rosidl_typesupport_cpp/service_type_support.hpp>
#include <rosidl_typesupport_fastrtps_cpp/service_type_support.h>
#include <filesystem>
#include <fstream>
#include <cstring>
#include <thread>

namespace {
std::string received,sent;
const message_type_support_callbacks_t* request_callbacks=nullptr;
const message_type_support_callbacks_t* response_callbacks=nullptr;
bool receive(eprosima::fastcdr::Cdr& cdr,void* message) {
  if(!request_callbacks->cdr_deserialize(cdr,message))return false;
  received.assign(cdr.getBufferPointer(),cdr.getSerializedDataLength());return true;
}
bool send(const void* message,eprosima::fastcdr::Cdr& cdr) {
  // Generated serializers leave alignment bytes untouched. Mark those bytes so
  // a receiver's deserialize/reserialize capture cannot accidentally pass.
  std::memset(cdr.getCurrentPosition(),0xa5,response_callbacks->get_serialized_size(message));
  if(!response_callbacks->cdr_serialize(message,cdr))return false;
  sent.assign(cdr.getBufferPointer(),cdr.getSerializedDataLength());return true;
}
void write(const std::filesystem::path& path,const std::string& raw) {
  std::ofstream out(path,std::ios::binary);out.write(raw.data(),raw.size());out.close();
}
void check(rcl_ret_t code) {if(code!=RCL_RET_OK)throw std::runtime_error(rcl_get_error_string().str);}
}
int main(int argc,char** argv) {
  if(argc!=4)return 2;
  const std::filesystem::path folder=argv[1];const std::string model=argv[2],mode=argv[3];
  rclcpp::init(0,nullptr);auto node=std::make_shared<rclcpp::Node>("direct_certificate_peer");
  auto original=get_service_typesupport_handle(
      rosidl_typesupport_cpp::get_service_type_support_handle<luggage_msgs::srv::ValidateRouteV2>(),
      "rosidl_typesupport_fastrtps_cpp");
  auto service_type=*original;
  auto callbacks=*static_cast<const service_type_support_callbacks_t*>(original->data);
  auto request_type=*callbacks.request_members_,response_type=*callbacks.response_members_;
  request_callbacks=static_cast<const message_type_support_callbacks_t*>(request_type.data);
  response_callbacks=static_cast<const message_type_support_callbacks_t*>(response_type.data);
  auto request_copy=*request_callbacks,response_copy=*response_callbacks;
  request_copy.cdr_deserialize=receive;response_copy.cdr_serialize=send;
  request_type.data=&request_copy;response_type.data=&response_copy;
  callbacks.request_members_=&request_type;callbacks.response_members_=&response_type;service_type.data=&callbacks;
  auto service=rcl_get_zero_initialized_service();auto options=rcl_service_get_default_options();
  check(rcl_service_init(&service,node->get_node_base_interface()->get_rcl_node_handle(),
                         &service_type,"/validate_route_v2",&options));
  write(folder/"ready",mode);
  unsigned count=0;
  while(rclcpp::ok()) {
    luggage_msgs::srv::ValidateRouteV2::Request request;rmw_request_id_t header{};
    auto code=rcl_take_request(&service,&header,&request);
    if(code==RCL_RET_SERVICE_TAKE_FAILED){std::this_thread::sleep_for(std::chrono::milliseconds(2));continue;}
    check(code);++count;
    write(folder/("request"+std::to_string(count)+".cdr"),received);
    write(folder/"entered",request.request_id);
    if(mode=="hang")std::this_thread::sleep_for(std::chrono::seconds(30));
    if(mode=="late" && count==1)std::this_thread::sleep_for(std::chrono::milliseconds(400));
    luggage_msgs::srv::ValidateRouteV2::Response response;
    response.request_id=request.request_id;response.route_digest=request.route_digest;response.scene_digest=request.scene_digest;
    response.model_sha256=mode=="wrong_model"?"wrong":model;response.all_valid=true;response.result=0;
    check(rcl_send_response(&service,&header,&response));
    write(folder/("response"+std::to_string(count)+".cdr"),sent);
  }
  check(rcl_service_fini(&service,node->get_node_base_interface()->get_rcl_node_handle()));
  node.reset();rclcpp::shutdown();return 0;
}
