#include "motion_socket.hpp"
#include "luggage_decision_core/json_adapter.hpp"
#include <rclcpp/serialization.hpp>
#include <arpa/inet.h>
#include <boost/locale/utf.hpp>
#include <poll.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <cerrno>
#include <charconv>
#include <cstdlib>
#include <cstring>

namespace luggage_decision_core {
namespace {
constexpr std::size_t metadata_cap=2<<20, scene_cap=32<<20, response_cap=4<<20;
constexpr std::size_t knot_cap=50000;
constexpr double endpoint_tolerance_rad=.001;

int inherited_socket() {
  const char* value=std::getenv("ELFIN_MOTION_FD");
  if(!value)throw std::invalid_argument("MOTION_SOCKET_REQUIRED");
  const auto* end=value+std::strlen(value);
  int fd=-1,type=0;
  auto parsed=std::from_chars(value,end,fd);
  socklen_t length=sizeof(type);
  sockaddr_storage peer{};
  socklen_t peer_length=sizeof(peer);
  if(parsed.ec!=std::errc{} || parsed.ptr!=end || fd<=2 ||
     getsockopt(fd,SOL_SOCKET,SO_TYPE,&type,&length) || type!=SOCK_STREAM ||
     getpeername(fd,reinterpret_cast<sockaddr*>(&peer),&peer_length) || peer.ss_family!=AF_UNIX)
    throw std::invalid_argument("INVALID_MOTION_SOCKET");
  return fd;
}

double remaining(double cutoff) {
  const double seconds=cutoff-DeadlineOwner::steady_seconds();
  if(seconds<=0.)throw MotionProtocolError("MOTION_DEADLINE");
  return seconds;
}

void transfer(int fd,short events,void* buffer,std::size_t size,double cutoff) {
  auto* bytes=static_cast<char*>(buffer);
  while(size) {
    pollfd poll_fd{fd,events,0};
    const int ready=poll(&poll_fd,1,static_cast<int>(std::ceil(remaining(cutoff)*1000.)));
    if(ready<0 && errno==EINTR)continue;
    if(!ready)throw MotionProtocolError("MOTION_DEADLINE");
    if(ready<0 || !(poll_fd.revents&events))throw MotionProtocolError("MOTION_SOCKET_CLOSED");
    remaining(cutoff);
    const auto count=events==POLLOUT ? send(fd,bytes,size,MSG_DONTWAIT|MSG_NOSIGNAL) :
                                      recv(fd,bytes,size,MSG_DONTWAIT);
    if(count<0 && (errno==EINTR || errno==EAGAIN || errno==EWOULDBLOCK))continue;
    if(count<=0)throw MotionProtocolError("MOTION_SOCKET_CLOSED");
    bytes+=count;size-=count;
  }
}

std::string query_id() {
  static const auto nonce=[] {
    std::string bytes(16,'\0');
    if(getrandom(bytes.data(),bytes.size(),GRND_NONBLOCK)!=ssize_t(bytes.size()))
      throw MotionProtocolError("MOTION_NONCE_UNAVAILABLE");
    return sha256(bytes);
  }();
  static std::uint64_t sequence=0;
  return nonce+"-"+std::to_string(++sequence);
}

Json::Value joint_names() {
  Json::Value result(Json::arrayValue);
  for(int i=1;i<=6;++i)result.append("elfin_joint"+std::to_string(i));
  return result;
}

std::string metadata(const LegQuery& query,const std::string& binding,const std::string& scene) {
  Json::Value data;
  data["version"]=1;data["request_id"]=query.request_id;data["query_id"]=query_id();
  data["phase"]=query.phase==FreeLeg::align ? "align" : "carry";
  data["start"]=write_joints(query.start);data["goal"]=write_joints(query.goal);
  data["guides"]=Json::arrayValue;
  for(const auto& q : query.guides)data["guides"].append(write_joints(q));
  data["joint_names"]=joint_names();data["model_sha256"]=query.scene.model_sha();
  data["motion_binding_sha256"]=binding;data["scene_sha256"]=sha256(scene);
  data["deadline_monotonic"]=query.deadline_monotonic;
  auto& opening=data["opening"];
  opening["world_from_opening"]=write_pose(query.opening.world_from_opening);
  for(int i=0;i<2;++i) {
    opening["lower_uv"].append(query.opening.lower_uv[i]);
    opening["upper_uv"].append(query.opening.upper_uv[i]);
  }
  Json::StreamWriterBuilder writer;writer["indentation"]="";writer["precision"]=17;
  return Json::writeString(writer,data);
}

MotionPath decode(const std::string& bytes,const std::string& identity,const LegQuery& query) {
  Json::CharReaderBuilder builder;
  Json::CharReaderBuilder::strictMode(&builder.settings_);
  builder["stackLimit"]=8;builder["rejectDupKeys"]=true;builder["failIfExtra"]=true;
  std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
  Json::Value data;std::string errors;
  if(!reader->parse(bytes.data(),bytes.data()+bytes.size(),&data,&errors) ||
     !data.isObject() || data.size()!=5 || !data["identity"].isString() ||
     data["identity"].asString()!=identity || !data["success"].isBool() ||
     !data["reason"].isString() || data["reason"].asString().size()>4096 ||
     data["joint_names"]!=joint_names() || !data["positions"].isArray())
    throw MotionProtocolError("MOTION_RESPONSE_INVALID");
  MotionPath path;
  path.reason=data["reason"].asString();
  namespace utf=boost::locale::utf;
  for(auto it=path.reason.cbegin();it!=path.reason.cend();) {
    const auto codepoint=utf::utf_traits<char>::decode(it,path.reason.cend());
    if(codepoint==utf::illegal || codepoint==utf::incomplete)
      throw MotionProtocolError("MOTION_REASON_UTF8");
  }
  const auto& rows=data["positions"];
  if(!data["success"].asBool()) {
    if(!rows.empty())throw MotionProtocolError("MOTION_DENIAL_HAS_PATH");
    return path;
  }
  if(rows.size()<2 || rows.size()>knot_cap)throw MotionProtocolError("MOTION_KNOT_COUNT");
  path.knots.reserve(rows.size());
  for(const auto& row : rows) {
    const auto q=read_joints(row);
    if(!query.scene.in_bounds(q))throw MotionProtocolError("MOTION_RAW_BOUNDS");
    path.knots.push_back(q);
  }
  for(std::size_t j=0;j<6;++j)
    if(std::abs(path.knots.front()[j]-query.start[j])>endpoint_tolerance_rad ||
       std::abs(path.knots.back()[j]-query.goal[j])>endpoint_tolerance_rad)
      throw MotionProtocolError("MOTION_RAW_ENDPOINT_MISMATCH");
  path.knots.front()=query.start;
  path.knots.back()=query.goal;
  path.complete=true;
  return path;
}

class SocketMotion final : public MotionPort {
 public:
  SocketMotion(std::string binding,Json::Value& log)
      : fd_(inherited_socket()), binding_(std::move(binding)), log_(log) {}
  MotionPath propose(const LegQuery& query) override {
    auto& record=log_.append(Json::objectValue);
    record["phase"]=query.phase==FreeLeg::align ? "align" : "carry";
    record["success"]=false;record["identity"]="";
    const double cutoff=query.deadline_monotonic;
    try {
      remaining(cutoff);
      if(query.request_id.size()>metadata_cap)throw MotionProtocolError("MOTION_METADATA_SIZE");
      const auto message=query.scene.message();
      if((query.phase==FreeLeg::align && !message.robot_state.attached_collision_objects.empty()) ||
         (query.phase==FreeLeg::carry && message.robot_state.attached_collision_objects.size()!=1))
        throw MotionProtocolError("MOTION_PAYLOAD_PHASE");
      rclcpp::SerializedMessage serialized;
      rclcpp::Serialization<moveit_msgs::msg::PlanningScene>().serialize_message(&message,&serialized);
      const auto& raw=serialized.get_rcl_serialized_message();
      if(!raw.buffer_length || raw.buffer_length>scene_cap)throw MotionProtocolError("MOTION_SCENE_SIZE");
      std::string scene(reinterpret_cast<const char*>(raw.buffer),raw.buffer_length);
      auto header=metadata(query,binding_,scene);
      if(header.size()>metadata_cap)throw MotionProtocolError("MOTION_METADATA_SIZE");
      const auto identity=sha256(header+scene);
      record["identity"]=identity;
      std::uint32_t sizes[]={htonl(header.size()),htonl(scene.size())};
      transfer(fd_,POLLOUT,sizes,sizeof(sizes),cutoff);
      transfer(fd_,POLLOUT,header.data(),header.size(),cutoff);
      transfer(fd_,POLLOUT,scene.data(),scene.size(),cutoff);
      std::uint32_t reply_size=0;
      transfer(fd_,POLLIN,&reply_size,sizeof(reply_size),cutoff);
      reply_size=ntohl(reply_size);
      if(!reply_size || reply_size>response_cap)throw MotionProtocolError("MOTION_RESPONSE_SIZE");
      std::string response(reply_size,'\0');
      transfer(fd_,POLLIN,response.data(),response.size(),cutoff);
      remaining(cutoff);
      auto path=decode(response,identity,query);
      remaining(cutoff);
      record["success"]=path.complete;record["reason"]=path.reason;
      return path;
    } catch(const std::exception& error) {
      shutdown(fd_,SHUT_RDWR);
      record["reason"]=error.what();
      throw MotionProtocolError(error.what());
    }
  }
 private:
  int fd_;
  std::string binding_;
  Json::Value& log_;
};
}  // namespace

std::unique_ptr<MotionPort> configure_motion(const Json::Value& request,Json::Value& result) {
  const auto& backend=request["motion_backend"];
  if(backend!="traditional" && backend!="curobo")throw std::invalid_argument("UNKNOWN_MOTION_BACKEND");
  result["motion_backend"]=backend;
  const auto& value=request["motion_binding_sha256"];
  if(backend=="curobo" || request.isMember("motion_binding_sha256")) {
    if(!value.isString() || value.asString().size()!=64 ||
       value.asString().find_first_not_of("0123456789abcdef")!=std::string::npos)
      throw std::invalid_argument("INVALID_MOTION_BINDING");
    result["motion_binding_sha256"]=value;
  }
  result["motion_queries"]=Json::arrayValue;
  if(backend=="traditional")return nullptr;
  return std::make_unique<SocketMotion>(value.asString(),result["motion_queries"]);
}
}  // namespace luggage_decision_core
