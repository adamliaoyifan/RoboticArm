#include "luggage_decision_core/clearance_bounds.hpp"
#include <luggage_planning/tool_arm_acm_policy_links.hpp>
#include <fcl/fcl.h>
#include "luggage_decision_core/route.hpp"
#include <json/json.h>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>

namespace core=luggage_decision_core;
namespace bounds=core::clearance;
namespace {
using core::Vector3;
using core::Joints;
using core::Pose;

void require(bool value,const char* error) {
  if (!value) throw std::runtime_error(error);
}

bounds::Identity identity() {
  return {"scene","model","carry","attached","matrix",{"j1","j2","j3","j4","j5","j6"},.002};
}
double fcl_distance(const Vector3& a,const Vector3& b,const Pose& lhs,const Pose& rhs) {
  fcl::CollisionObjectd first(std::make_shared<fcl::Boxd>(a),lhs);
  fcl::CollisionObjectd second(std::make_shared<fcl::Boxd>(b),rhs);
  fcl::DistanceRequestd request;
  fcl::DistanceResultd result;
  fcl::distance(&first,&second,request,result);
  return result.min_distance;
}
void thresholds() {
  unsigned index=0,checks=0;
  for (auto* tool:luggage_planning::kToolCollisionLinks) {
    for (auto* arm:luggage_planning::kMovingArmCollisionLinks) {
      const double scale=.025+index++*.001;
      const Vector3 a(scale,.021,.022), b(.05,.06,scale);
      auto u=bounds::enclose(shapes::Box(a.x(),a.y(),a.z()));
      auto v=bounds::enclose(shapes::Box(b.x(),b.y(),b.z()));
      for (double gap:{.25,.0019,.002,.0021,0.,-.001}) {
        Pose x=Pose::Identity(),y=Pose::Identity();
        y.translation().x()=(a.x()+b.x())*.5+gap;
        const double exact=fcl_distance(a,b,x,y);
        double bound=bounds::separation(u,x,v,y);
        auto proof=bounds::lower_bound(bound,identity(),Joints{},Joints{},nullptr);
        if (gap>0.) {
          require(std::abs(exact-gap)<1.e-10,"FCL_ORACLE");
          require(bound<=exact && bound>gap-1.e-7,"SEPARATION_ERROR");
        } else {
          require(exact<=1.e-10 && !std::isfinite(bound),"OVERLAPPING_BOX_PROOF");
        }
        require(proof.sufficient(.002)==(gap>.002),"UNSAFE_ACCEPT_OR_MISSING_PROOF");
        std::cout<<tool<<' '<<arm<<' '<<gap<<' '<<exact<<' '<<bound<<' '<<proof.sufficient(.002)<<'\n';
        ++checks;
      }
    }
  }
  require(checks==144,"MISSING_THRESHOLD_CASE");
}
void adversarial_shapes() {
  const auto thin=bounds::enclose(shapes::Box(2.,.01,.01));
  auto a=Pose::Identity();
  a.linear()=Eigen::AngleAxisd(.71,Vector3::UnitZ()).toRotationMatrix();
  Pose b=a;
  b.translation()=a.linear()*Vector3(0.,.013,0.);
  const auto gap=bounds::separation(thin,a,thin,b);
  const Vector3 size(2.,.01,.01);
  require(gap>.002 && gap<=fcl_distance(size,size,a,b),"ROTATED_THIN_BOX");
  auto wall=bounds::enclose(shapes::Box(.004,2.,2.));
  b.setIdentity();
  b.translation().x()=1.0039;
  require(bounds::separation(thin,Pose::Identity(),wall,b)<.002,"NEAR_WALL");
  require(!std::isfinite(bounds::separation(thin,a,bounds::enclose(shapes::Plane(1,0,0,0)),b)),
          "UNBOUNDED_SHAPE_PROOF");
  const auto spheres=bounds::enclose(shapes::Sphere(.1));
  b.translation()=Vector3(.15,.15,0.);
  require(b.translation().norm()>.202 &&
          !std::isfinite(bounds::separation(spheres,Pose::Identity(),spheres,b)),"OVERLAP_NEEDS_FCL");
  auto mesh=std::make_unique<shapes::Mesh>(4,2);
  const double vertices[]={-1.,0.,0., 1.,0.,0., 1.,1.,0., -1.,1.,0.};
  const unsigned triangles[]={0,1,2,0,2,3};
  std::copy_n(vertices,12,mesh->vertices);
  std::copy_n(triangles,6,mesh->triangles);
  const auto split=bounds::enclose(*mesh,1);
  require(split.boxes.size()==2 && split.triangles==2,"SPLIT_COVERAGE");
  for (unsigned i=0;i<2;++i) {
    bool whole=false;
    for (const auto& part:split.boxes) {
      bool inside=true;
      for (unsigned j=0;j<3;++j) {
        Eigen::Map<const Vector3> point(mesh->vertices+3*triangles[3*i+j]);
        inside&=((point-part.centre).cwiseAbs().array()<=part.half.array()).all();
      }
      whole|=inside;
    }
    require(whole,"SPLIT_TRIANGLE_CLIPPED");
  }
}
void motion() {
  auto key=identity();
  bounds::Knot knot{key,{},.1};
  Joints q{},rates{};
  rates[0]=1.;
  q[0]=.01;
  auto proven=[&](const bounds::Identity& k){return bounds::lower_bound(-INFINITY,k,q,rates,&knot);};
  require(proven(key).source==bounds::Source::motion && proven(key).lower<=.09,"MOTION_LOSS");
  for (auto member:{&bounds::Identity::model,&bounds::Identity::scene,&bounds::Identity::attachment,
                    &bounds::Identity::phase,&bounds::Identity::acm}) {
    auto other=key;
    other.*member+="2";
    require(!proven(other).sufficient(.002),"STALE_IDENTITY");
  }
  auto other=key;
  std::swap(other.variables[0],other.variables[1]);
  require(!proven(other).sufficient(.002),"JOINT_ORDER");
  other=key;
  other.margin=.003;
  require(!proven(other).sufficient(.003),"THRESHOLD_CHANGED");
  knot.q[0]=-core::pi+.001;
  q[0]=core::pi-.001;
  require(!proven(key).sufficient(.002),"RAW_WRAP");
  knot.minimum=std::numeric_limits<double>::quiet_NaN();
  require(!proven(key).sufficient(.002),"CORRUPT_KNOT");
}
}

namespace {
using Clock=std::chrono::steady_clock;
double elapsed(Clock::time_point from) {
  return std::chrono::duration<double>(Clock::now()-from).count();
}
std::string file(const char* path) {
  std::ifstream in(path,std::ios::binary);
  require(bool(in),"FILE_NOT_READABLE");
  return {std::istreambuf_iterator<char>(in),std::istreambuf_iterator<char>()};
}
double common_axes(moveit::core::RobotState& state,const Joints& q) {
  auto relative=[&](const Joints& test)->Pose {
    state.setJointGroupPositions("elfin_arm",test.data());
    state.update();
    return state.getGlobalLinkTransform("elfin_link3").inverse()*
           state.getGlobalLinkTransform("eef_mount_adapter");
  };
  Pose initial=relative(q);
  double error=0.;
  for (double a:{-.25,0.,.25}) for (double b:{-.17,0.,.17}) for (double c:{-.31,0.,.31}) {
    auto trial=q;
    trial[0]+=a;trial[1]+=b;trial[2]+=c;
    error=std::max(error,(relative(trial).matrix()-initial.matrix()).norm());
  }
  relative(q);
  require(error<1.e-10,"COMMON_AXIS_DRIFT");
  return error;
}
Json::Value number(double x) {
  return std::isfinite(x)?Json::Value(x):Json::Value(Json::nullValue);
}
void evaluate(bounds::StateBounds& cache,const moveit::core::RobotState& state,
              const bounds::Identity& key,const Joints& q,double exact,bool init,Json::Value& row) {
  auto start=Clock::now();
  double lower=cache.evaluate(state,key,q);
  const bool skip=lower>=key.margin;
  row["elapsed_s"]=elapsed(start);
  row["lower_m"]=number(lower);
  row["skip"]=skip;
  row["pairs"]=Json::UInt64(cache.pair_count());
  std::vector<bounds::PairProof> values;
  require(cache.evaluate(state,key,q,&values)==lower,"INSTRUMENTATION_DRIFT");
  require(values.size()==cache.pair_count(),"PROOF_COVERAGE");
  std::string sources;
  for (const auto& item:values) {
    if (init) row["keys"].append(item.first+" / "+item.second);
    row["lower"].append(number(item.proof.lower));
    row["separation"].append(number(item.geometric));
    if (item.proof.source==bounds::Source::geometry) sources+='G';
    else if (item.proof.source==bounds::Source::motion) sources+='M';
    else sources+=item.supported?'U':'X';
  }
  row["sources"]=sources;
  if (!skip) {
    start=Clock::now();
    cache.remember_exact(q,exact);
    row["elapsed_s"]=row["elapsed_s"].asDouble()+elapsed(start);
  }
}
void replay(char** argv) {
  core::SceneOwner owner(file(argv[1]),file(argv[2]));
  const auto model=owner.model();
  auto bytes=file(argv[3]);
  auto digest=core::sha256(bytes);
  const auto route=core::deserialize_route(bytes);
  collision_detection::AllowedCollisionMatrix matrix(model->getLinkModelNamesWithCollisionGeometry(),true);
  for (const auto* a:luggage_planning::kToolCollisionLinks)
    for (const auto* b:luggage_planning::kMovingArmCollisionLinks) matrix.setEntry(a,b,false);
  collision_detection::DistanceRequest req;
  req.acm=&matrix;
  req.group_name="elfin_arm";
  req.enableGroup(model);
  req.enable_signed_distance=true;
  auto names=model->getJointModelGroup(req.group_name)->getVariableNames();
  bounds::Identity key;
  key.model=owner.model_sha();
  key.margin=.002;
  std::copy_n(names.begin(),6,key.variables.begin());
  std::unique_ptr<planning_scene::PlanningScene> scene;
  std::array<std::unique_ptr<bounds::StateBounds>,2> strategy;
  std::ifstream input(argv[4]);
  std::ofstream output(argv[5]);
  Json::StreamWriterBuilder json;
  json["indentation"]="";
  std::size_t previous=SIZE_MAX,phase,index=0;
  while (input>>phase) {
    Joints q;
    for (auto& x:q) require(bool(input>>x) && std::isfinite(x),"RAW_COORDINATE");
    const bool init=phase!=previous;
    Json::Value row;
    row["phase"]=Json::UInt64(phase);
    row["index"]=Json::UInt64(index);
    if (init) {
      previous=phase;
      const auto& message=route.load_state_scenes.at(phase);
      key.phase=std::to_string(phase);
      auto checked=owner.phase(message,digest+"/"+key.phase);
      key.scene=checked->identity();
      key.attachment=key.acm=key.scene;
      row["phase_identity"]=key.scene;
      scene=std::make_unique<planning_scene::PlanningScene>(model);
      require(scene->setPlanningSceneMsg(message),"SCENE_LOAD");
    }
    auto& state=scene->getCurrentStateNonConst();
    state.setJointGroupPositions(req.group_name,q.data());
    state.update();
    if (init) {
      row["relative_error"]=common_axes(state,q);
      for (unsigned n=0;n<2;++n) {
        const auto start=Clock::now();
        strategy[n]=std::make_unique<bounds::StateBounds>(state,key,n==0?0:3);
        auto& v=row[n==0?"plain":"split"];
        v["setup_s"]=elapsed(start);
        v["triangles"]=Json::UInt64(strategy[n]->covered_triangles());
      }
      require(strategy[0]->covered_triangles()==strategy[1]->covered_triangles(),"TRIANGLE_COUNT_CHANGED");
    }
    collision_detection::DistanceResult result;
    const auto& environment=scene->getCollisionEnvUnpadded();
    auto start=Clock::now();
    environment->distanceSelf(req,result,state);
    row["global_s"]=elapsed(start);
    double exact=result.minimum_distance.distance;
    require(std::isfinite(exact) && exact<std::numeric_limits<double>::max(),"NO_DISTANCE");
    row["global"]=exact;
    for (unsigned i=0;i<2;++i) {
      auto n=(index+i)%2;
      evaluate(*strategy[n],state,key,q,exact,init,row[n==0?"plain":"split"]);
    }
    output<<Json::writeString(json,row)<<'\n';
    require(bool(output),"TRACE_WRITE");
    ++index;
  }
  require(index>0 && input.eof(),"NO_VALID_POSES");
}
}

int main(int argc,char** argv) try {
  if (argc==6) {
    replay(argv);
    return 0;
  }
  require(argc==1,"EXPECTED_URDF_SRDF_REQUEST_POSES_TRACE");
  thresholds();
  adversarial_shapes();
  motion();
  std::cout<<"PASS synthetic 144 thresholds and adversarial controls\n";
  return 0;
} catch(const std::exception& error) {
  std::cerr<<error.what()<<'\n';
  return 1;
}
