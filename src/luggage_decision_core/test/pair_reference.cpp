#include "luggage_decision_core/route.hpp"
#include <luggage_planning/tool_arm_acm_policy.hpp>
#include <moveit/collision_detection_fcl/collision_env_fcl.h>
#include <json/json.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <fstream>
#include <iostream>
#include <set>

namespace core = luggage_decision_core;
namespace cd = collision_detection;
namespace {
using Clock = std::chrono::steady_clock;
using Objects = std::vector<cd::FCLCollisionObjectPtr>;
using Names = std::pair<std::string,std::string>;

void require(bool ok,const char* why) {
  if (!ok) throw std::runtime_error(why);
}
std::string load(const std::string& path) {
  std::ifstream in(path,std::ios::binary);
  require(bool(in),"MISSING_AUDIT_INPUT");
  return {std::istreambuf_iterator<char>(in),std::istreambuf_iterator<char>()};
}
double elapsed(Clock::time_point start) {
  return std::chrono::duration<double>(Clock::now()-start).count();
}
class Environment : public cd::CollisionEnvFCL {
 public:
  using cd::CollisionEnvFCL::CollisionEnvFCL;
  using cd::CollisionEnvFCL::constructFCLObjectRobot;
};
const cd::CollisionGeometryData& body(const cd::FCLCollisionObjectPtr& object) {
  const auto* data=object->collisionGeometry()->getUserData();
  require(data!=nullptr,"FCL_GEOMETRY_ID_MISSING");
  return *static_cast<const cd::CollisionGeometryData*>(data);
}
std::string key(const cd::CollisionGeometryData& shape) {
  return shape.getID()+"#"+std::to_string(shape.shape_index);
}
Names ordered(std::string first,std::string second) {
  return first<second ? Names{first,second} : Names{second,first};
}
const moveit::core::LinkModel* link(const cd::CollisionGeometryData& item) {
  return item.type==cd::BodyTypes::ROBOT_LINK ? item.ptr.link : item.ptr.ab->getAttachedLink();
}
bool touches(const cd::CollisionGeometryData& a,const cd::CollisionGeometryData& b) {
  return a.type==cd::BodyTypes::ROBOT_ATTACHED && b.type==cd::BodyTypes::ROBOT_LINK &&
         a.ptr.ab->getTouchLinks().count(b.getID())>0;
}
bool exempt(const cd::AllowedCollisionMatrix& matrix,const Names& pair) {
  cd::AllowedCollision::Type type;
  return matrix.getAllowedCollision(pair.first,pair.second,type) && type==cd::AllowedCollision::ALWAYS;
}
cd::AllowedCollisionMatrix audit_matrix(const moveit::core::RobotModel& model) {
  cd::AllowedCollisionMatrix matrix(model.getLinkModelNamesWithCollisionGeometry(),true);
  for (auto* tool : luggage_planning::kToolCollisionLinks)
    for (auto* arm : luggage_planning::kMovingArmCollisionLinks) matrix.setEntry(tool,arm,false);
  return matrix;
}
bool protected_pair(const Names& names) {
  for (auto* tool : luggage_planning::kToolCollisionLinks)
    for (auto* arm : luggage_planning::kMovingArmCollisionLinks)
      if (ordered(tool,arm)==names) return true;
  return false;
}
struct ShapePair {
  size_t a,b;
  Names names,shapes;
  bool raw,boolean,protected_links;
};
std::vector<ShapePair> enumerate(const Objects& objects,const cd::DistanceRequest& req,
                                 const cd::AllowedCollisionMatrix& scene) {
  std::vector<ShapePair> pairs;
  std::set<Names> protected_names;
  std::set<std::string> identifiers;
  for (size_t i=0;i<objects.size();++i) {
    const auto& a=body(objects[i]);
    require(identifiers.insert(key(a)).second,"DUPLICATE_COLLISION_GEOMETRY_ID");
    for (size_t j=0;j<i;++j) {
      const auto& b=body(objects[j]);
      if (a.sameObject(b)) continue;
      auto names=ordered(a.getID(),b.getID());
      const auto* active=req.active_components_only;
      bool selected=!active || active->count(link(a)) || active->count(link(b));
      bool allowed=touches(a,b) || touches(b,a);
      bool raw=selected && !allowed && !exempt(*req.acm,names);
      bool boolean=selected && !allowed && !exempt(scene,names);
      bool required=protected_pair(names);
      if (required) {
        require(raw && boolean,"PROTECTED_PAIR_EXCLUDED");
        protected_names.insert(names);
      }
      pairs.push_back({i,j,names,ordered(key(a),key(b)),raw,boolean,required});
    }
  }
  require(protected_names.size()==24,"INCOMPLETE_TOOL_ARM_COVERAGE");
  return pairs;
}
double distance(const cd::DistanceRequest& req,const Objects& objects,const ShapePair& pair) {
  cd::DistanceResult result;
  cd::DistanceData data(&req,&result);
  double limit=std::numeric_limits<double>::max();
  cd::distanceCallback(objects[pair.a].get(),objects[pair.b].get(),&data,limit);
  return result.minimum_distance.distance;
}
Json::Value describe(const ShapePair& pair) {
  Json::Value entry;
  entry["a"]=pair.shapes.first;
  entry["b"]=pair.shapes.second;
  entry["distance"]=pair.raw;
  entry["boolean_self"]=pair.boolean;
  entry["tool_arm"]=pair.protected_links;
  return entry;
}
void write(std::ostream& out,const Json::Value& result) {
  Json::StreamWriterBuilder builder;
  builder["indentation"]="";
  out<<Json::writeString(builder,result)<<'\n';
  require(bool(out),"AUDIT_TRACE_WRITE");
}
}

int main(int argc,char** argv) try {
  require(argc==6,"EXPECTED_URDF_SRDF_REQUEST_POSES_TRACE");
  core::SceneOwner owner(load(argv[1]),load(argv[2]));
  const auto model=owner.model();
  const auto route=core::deserialize_route(load(argv[3]));
  const auto matrix=audit_matrix(*model);
  cd::DistanceRequest request;
  request.acm=&matrix;
  request.group_name="elfin_arm";
  request.enableGroup(model);
  request.enable_signed_distance=true;
  Environment environment(model);
  std::ifstream input(argv[4]);
  std::ofstream trace(argv[5]);
  std::unique_ptr<planning_scene::PlanningScene> scene;
  std::vector<ShapePair> pairs;
  size_t phase=SIZE_MAX,next,index=0;
  while (input>>next) {
    core::Joints q;
    for (auto& x:q) require(bool(input>>x) && std::isfinite(x),"BAD_COORDINATE");
    bool reset=next!=phase;
    if (reset) {
      phase=next;
      owner.phase(route.load_state_scenes.at(phase),"pair-replay-"+std::to_string(phase));
      scene=std::make_unique<planning_scene::PlanningScene>(model);
      require(scene->setPlanningSceneMsg(route.load_state_scenes.at(phase)),"SCENE_LOAD");
      luggage_planning::requireToolArmSelfCollisionChecked(*scene);
      pairs.clear();
    }
    auto& state=scene->getCurrentStateNonConst();
    state.setJointGroupPositions(request.group_name,q.data());
    state.update();
    cd::FCLObject objects;
    environment.constructFCLObjectRobot(state,objects);
    const auto& shapes=objects.collision_objects_;
    Json::Value record;
    record["index"]=Json::UInt64(index++);
    record["phase"]=Json::UInt64(phase);
    if (reset) {
      pairs=enumerate(shapes,request,scene->getAllowedCollisionMatrix());
      for (const auto& pair:pairs) record["inventory"].append(describe(pair));
    }
    const auto global_start=Clock::now();
    cd::DistanceResult global;
    environment.distanceSelf(request,global,state);
    record["global_s"]=elapsed(global_start);
    const auto& nearest=global.minimum_distance;
    auto closest=ordered(nearest.link_names[0],nearest.link_names[1]);
    record["native_a"]=closest.first;
    record["native_b"]=closest.second;
    record["native"]=nearest.distance;
    double minimum=INFINITY;
    std::vector<double> distances;
    const auto exact_start=Clock::now();
    std::vector<double> results(pairs.size());
    #pragma omp parallel for schedule(dynamic,1) num_threads(2)
    for (std::size_t n=0;n<pairs.size();++n) {
      results[n]=distance(request,shapes,pairs[n]);
    }
    for (std::size_t n=0;n<pairs.size();++n) {
      const auto& pair=pairs[n];
      double d=results[n];
      if (pair.raw!=(d<std::numeric_limits<double>::max())) {
        std::cerr<<"shape filter "<<pair.shapes.first<<" "<<pair.shapes.second<<" expected "<<pair.raw<<" got "<<d<<'\n';
        throw std::runtime_error("PAIR_SET_MISMATCH");
      }
      if (!pair.raw) continue;
      require(std::isfinite(d),"UNDEFINED_DISTANCE");
      minimum=std::min(minimum,d);
      distances.push_back(d);
    }
    record["exact_s"]=elapsed(exact_start);
    record["minimum"]=minimum;
    bool matches=false;
    size_t k=0;
    for (const auto& pair:pairs) {
      if (!pair.raw) continue;
      auto d=distances[k];
      if (std::abs(d-minimum)<=1e-9) {
        matches |= pair.names==closest;
        record["ties"].append(Json::UInt64(k));
      }
      record["distances"].append(d);
      ++k;
    }
    record["same_minimum"]=std::abs(minimum-nearest.distance)<=1e-9 && matches;
    record["same_verdict"]=(minimum>=.002)==(nearest.distance>=.002);
    write(trace,record);
    require(record["same_verdict"].asBool(),"RAW_CLEARANCE_DISAGREEMENT");
    if (minimum>=0.) require(record["same_minimum"].asBool(),"SEPARATED_MINIMUM_DISAGREEMENT");
  }
  require(index>0 && input.eof(),"EMPTY_OR_TRUNCATED_POSES");
  return 0;
} catch(const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 1;
}
