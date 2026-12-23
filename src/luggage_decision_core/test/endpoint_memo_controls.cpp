#include "../src/endpoint_memo.hpp"
#include "luggage_decision_core/json_adapter.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>

namespace core=luggage_decision_core;
using Memo=core::EndpointMemo;
using Probe=core::EndpointProbe;
void require(bool value,const char* reason) {if(!value) throw std::runtime_error(reason);}
bool more() {return true;}

void check_keys(core::DeadlineOwner& owner) {
  Memo memo(owner);
  core::Joints start{};
  Probe failed;
  failed.endpoint="opening_or_place_entry";
  failed.seed[0]=4.051264841945894;
  failed.reason="ITERATION_LIMIT";
  auto key=[&](const Probe& p){return Memo::key("loaded",1,3,p,start,.002,false);};
  const auto original=key(failed);
  memo.remember(original,failed,[]{return false;});
  require(!memo.find(original),"expired query");
  auto interrupted=failed;interrupted.reason="ENDPOINT_DEADLINE";
  memo.remember(original,interrupted,more);
  require(!memo.find(original),"interrupted query");
  memo.remember(original,failed,more);
  require(memo.find(original) && !memo.find(original)->valid,"completed negative hit");
  auto direct=failed;direct.seed[0]=1.773519753701983;
  require(!memo.find(key(direct)),"R05 overflight failure must not prune direct");
  direct=failed;direct.seed[1]=-0.;
  require(!memo.find(key(direct)),"exact seed bits");
  direct=failed;direct.target.translation().x()=std::nextafter(0.,1.);
  require(!memo.find(key(direct)),"exact target bits");
  require(!memo.find(Memo::key("placed",1,3,failed,start,.002,false)) &&
          !memo.find(Memo::key("loaded",2,3,failed,start,.002,false)) &&
          !memo.find(Memo::key("loaded",1,4,failed,start,.002,false)) &&
          !memo.find(Memo::key("loaded",1,3,failed,start,.003,false)) &&
          !memo.find(Memo::key("loaded",1,3,failed,start,.002,true)),"scene, leg, margin or precision changed");
  start[5]=2.*core::pi;
  require(!memo.find(key(failed)) && owner.memory_bytes()>0,"fallback winding and storage");
}

// The installed test supplies Wave 1 R05's terminal decision bundle. Exercise
// both actual IK branches using the recorded seeds and the same loaded owner.
void check_r05(core::DeadlineOwner& owner,const std::filesystem::path& dir) {
  Json::Value input,result;
  std::ifstream(dir/"input.json")>>input;
  std::ifstream(dir/"result.json")>>result;
  core::SceneOwner base(core::read_file(dir.parent_path()/"robot.urdf"),
                        core::read_file(dir.parent_path()/"robot.srdf"));
  base.acquire(core::read_file(dir/"scene.cdr"),input["scene_sha256"].asString(),
               input["model_sha256"].asString(),input["observation_identity"].asString());
  const auto box=core::read_box(input["boxes"][0]);
  const auto start=core::read_joints(input["start"]);
  const double margin=input["tool_arm_planning_margin_m"].asDouble();
  const auto scenes=core::build_pickup_scenes(base,box,box.contacts.at(5),margin);
  const auto& attempts=result["attempts"];
  const auto& over=attempts[64]["endpoint_probes"][4];
  const auto& direct=attempts[65]["endpoint_probes"][3];
  require(over["target"]==direct["target"] && over["seed"]!=direct["seed"],"R05 witness");
  Memo memo(owner);
  auto query=[&](const Json::Value& row,const std::function<bool()>& allowed,std::size_t calls) {
    Probe probe;
    probe.endpoint=row["endpoint"].asString();
    probe.seed=core::read_joints(row["seed"]);
    probe.target=core::read_pose(row["target"]);
    require(core::probe_endpoint(*scenes.loaded,3,start,allowed,margin,true,&memo,probe)==calls,
            "unexpected IK work");
    return probe;
  };
  int ticks=0;
  const auto partial=query(direct,[&]{return ++ticks<5;},1);
  require(!partial.valid && partial.reason=="ENDPOINT_DEADLINE" && !owner.memory_bytes(),"partial query");
  const auto failed=query(over,more,2);
  const auto passed=query(direct,more,2);
  require(!failed.valid && failed.reason=="ITERATION_LIMIT" && passed.valid,"seed-dependent opening IK");
  const auto before=scenes.loaded->check_counters().boolean_queries;
  for(const auto& row : {over,direct}) {
    const auto& real=row==over ? failed : passed;
    const auto hit=query(row,more,0);
    require(hit.valid==real.valid && hit.reason==real.reason && hit.endpoint==real.endpoint &&
            hit.target.matrix()==real.target.matrix() && hit.seed==real.seed && hit.seeds==real.seeds &&
            hit.iterations==real.iterations && hit.solution==real.solution &&
            hit.position_error_m==real.position_error_m && hit.orientation_error_rad==real.orientation_error_rad &&
            hit.raw_branch_distance_rad==real.raw_branch_distance_rad,"complete endpoint evidence");
  }
  require(scenes.loaded->check_counters().boolean_queries==before,"repeated endpoint collision work");
}

int main(int argc,char** argv) try {
  core::DeadlineOwner deadline(4.,.05);
  check_keys(deadline);
  require(!deadline.memory_bytes(),"released memo");
  if(argc==2) check_r05(deadline,argv[1]);
  return 0;
} catch(const std::exception& error) {
  std::cerr<<error.what()<<'\n';
  return 1;
}
