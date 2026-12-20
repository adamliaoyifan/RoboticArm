#include "luggage_decision_core/route.hpp"
#include "luggage_decision_core/branch_graph.hpp"
#include "luggage_decision_core/binding_rounds.hpp"
#include "luggage_decision_core/joint_planner.hpp"
#include "luggage_decision_core/runtime_limits.hpp"
#include "luggage_decision_core/selection_key.hpp"
#include <limits>
#include "luggage_decision_core/motion_port.hpp"
#include "luggage_decision_core/deadline.hpp"
#include "luggage_decision_core/carry_guide.hpp"
#include <iostream>
#include <fstream>
#include <atomic>
#include <thread>

namespace core=luggage_decision_core;
void require(bool value, const char* reason) { if (!value) throw std::runtime_error(reason); }
void check_pedestal_guide() {
  core::Bounds base{{-.2,-.2,0.},{.2,.2,1.}};
  core::Contact contact;
  contact.collision_dimensions_wdh={.4,.2,.2};
  contact.tool_from_collision_box.translation().z()=-.1;
  auto lift=core::Pose::Identity(),outside=core::Pose::Identity();
  lift.translation()=core::Vector3(-.7,.37,1.5);
  outside.translation()=core::Vector3(.7,.37,.8);
  auto guide=[&]{return core::pedestal_overflight(base,contact,lift,outside);};
  require(!guide(),"clear footprint should keep straight guide");
  contact.tool_from_collision_box.translation().y()=-.1;
  require(guide().has_value(),"off-centre attachment hits pedestal despite clear TCP");
  contact.tool_from_collision_box.translation().y()=0.;
  outside.linear()=Eigen::AngleAxisd(core::pi,core::Vector3::UnitZ()).toRotationMatrix();
  require(guide().has_value(),"turning payload sweeps pedestal between clear endpoints");
  outside.translation().z()=1.4;
  require(!guide(),"high direct passage");
  outside.translation()=core::Vector3(.15,0.,.8);
  require(!guide(),"no vertical descent onto the pedestal");
}
void check_shortcut() {
  core::MotionPath path;
  path.complete=true;
  for(int i=0;i<=20;++i) {
    core::Joints q{};
    q[0]=.01*i;
    q[5]=6.+(i%2)*.006;
    path.knots.push_back(q);
  }
  const auto shortcut=core::shorter_carry(path,[]{return true;});
  require(shortcut && shortcut->knots.size()==2 && shortcut->knots.front()==path.knots.front() &&
          shortcut->knots.back()==path.knots.back(),"shorten without changing raw endpoints");
  require(!core::shorter_carry(path,[]{return false;}),"shortcut deadline");
}
void check_branch_graph() {
  core::Joints a{},b{},c{},d{};
  a[5]=6.; b[5]=6.1; c[5]=6.1-2.*core::pi; d[5]=5.9;
  const std::vector<core::BranchLayer> layers{{c,b},{d}};
  const auto free=[](const auto&,const auto&){return true;};
  const auto more=[]{return true;};
  auto route=core::continuous_branches(a,layers,free,more);
  require(route==core::BranchLayer{a,b,d},"respect raw winding");
  route=core::continuous_branches(a,layers,[&](const auto& x,const auto& y){
    return !(x==b && y==d);
  },more);
  require(route==core::BranchLayer{a,c,d},"backtrack blocked branch");
  require(core::continuous_branches(a,layers,free,[]{return false;}).empty(),"graph deadline");
  require(core::continuous_branches(a,{{b},{}},free,more).empty(),"disconnected layer");
}
void check_height_bands() {
  core::SceneGeometry scene;
  scene.placed.push_back({"fixed",{{0.,0.,0.},{.4,.4,.5}}});
  scene.blocked={{{.1,.1,1.},{.2,.2,1.1}},{{.1,.1,1.25},{.2,.2,1.4}},{{1.,1.,0.},{2.,2.,2.}}};
  core::Bounds sweep{{0.,0.,-.2},{.4,.4,0.}};
  auto bands=core::passage_bands(scene,sweep,{0.,2.});
  require(bands.size()==2 && std::abs(bands[0].lower-.7)<1e-12 && bands[0].upper==1. &&
          std::abs(bands[1].lower-1.6)<1e-12 && bands[1].upper==2.,"disconnected gaps, overhang, offset");
  scene.blocked.push_back({{0.,0.,0.},{.5,.5,2.}});
  require(core::passage_bands(scene,sweep,{0.,2.}).empty(),"unknown blocks both gaps");
}
void check_side_passage() {
  const core::Pose gate=core::Pose::Identity();
  core::Contact contact;
  contact.collision_dimensions_wdh={.4,.25,.2};
  contact.tool_from_collision_box.translation().y()=.1;
  core::Pose lift=gate;
  lift.translation().z()=1.1;
  std::vector<core::Pose> path(4,gate);
  path.front().translation()=core::Vector3(-.3,0.,.6);
  path.back().translation()=core::Vector3(.8,.1,.5);
  const auto original=path;
  auto propose=[&](double side,double top) {
    path=original;
    core::Bounds pedestal{{-.6,side-.45,0.},{-.1,side+.45,.86}};
    return core::try_side_passage(pedestal,contact,gate,{-.65,.4},{.65,top},lift,path);
  };
  for (double side : {-.15,.15}) {
    require(propose(side,1.5),"side passage available");
    const auto center=path.front()*contact.tool_from_collision_box.translation();
    require(center.y()*side<0. && std::abs(std::abs(center.y())-.475)<1e-10,
            "payload keeps the opening inset opposite the pedestal");
    require(path.back().matrix()==original.back().matrix() && path[2].translation().z()==1.1,
            "descend above entry without moving entry");
  }
  require(!propose(.15,1.15) && path.front().matrix()==original.front().matrix(),"low lintel");
  require(!propose(2.,1.5),"unobstructed direct guide");
}
void check_carry_opening() {
  core::WorldOpening opening{core::Pose::Identity(),{-.3,-.3},{.3,.3}};
  opening.world_from_opening.translation()=core::Vector3(1.,-1.,2.);
  opening.world_from_opening.linear()=Eigen::AngleAxisd(.5,core::Vector3::UnitZ()).toRotationMatrix();
  core::Contact contact;
  contact.collision_dimensions_wdh={.2,.4,.2};
  auto fk=[&](const core::Joints& q) {
    core::Pose tcp=opening.world_from_opening;
    tcp.translate(core::Vector3(q[0],0.,0.));
    return tcp;
  };
  std::vector<double> samples(18,0.);
  samples.front()=-.5;samples[12]=.5;
  auto check=[&]{return core::check_opening_crossing(opening,contact,samples,fk,[]{return true;});};
  require(check().failure.empty() && check().intersecting_samples==1,"projected box fits");
  contact.tool_from_collision_box.translation().y()=.1001;
  require(check().failure=="CARRY_OPENING_PAYLOAD_FIT","offset collision box clips edge");
  contact.tool_from_collision_box.translation().y()=0.;
  samples[6]=.4;
  require(check().failure=="CARRY_OPENING_NOT_TRAVERSED","missing intersecting sample");
  samples[6]=0.;samples[12]=-.5;
  require(check().failure=="CARRY_OPENING_NOT_TRAVERSED","returned outside");
}
void check_forecast_surface() {
  core::SceneGeometry g;
  g.surface_pitch_m=.02;
  g.surface_origin_xy={-.745,-.985};
  g.supports={{{{-.745,-.985,.53},{.745,.985,.53}},.53,true,"floor"},
              {{{-.145,-.185,1.2},{.055,.015,1.2}},1.2,true,"higher"}};
  core::Binding b;
  b.placement.box_id="future";
  b.placement.envelope={{-.171,-.247,.53},{.199,.333,.78}};
  core::forecast_placement(g,b);
  for (int x=0;x<74;++x) for (int y=0;y<98;++y) {
    const double u=-.745+x*.02,v=-.985+y*.02;
    const bool covered=u>-.145-1e-10 && u<.055-1e-10 && v>-.185-1e-10 && v<.015-1e-10;
    const bool whole=u>=-.171 && v>=-.247 && u+.02<=.199 && v+.02<=.333;
    const bool touched=u<.199 && u+.02>-.171 && v<.333 && v+.02>-.247;
    bool predicted=false,floor=false;
    for (const auto& patch:g.supports) {
      const auto& a=patch.bounds;
      if (u+.01<a.lower.x() || u+.01>a.upper.x() || v+.01<a.lower.y() || v+.01>a.upper.y()) continue;
      predicted|=patch.predicted && !patch.observed && patch.z_container==.78;
      floor|=patch.observed && patch.z_container==.53;
    }
    require(predicted==(whole && !covered) && floor==!touched,"forecast raster mismatch");
  }
}

void check_score_order() {
  core::Selection a;
  a.exposed_support_proxy_m2=.2856;
  auto b=a;
  b.exposed_support_proxy_m2=std::nextafter(.2856,0.);
  require(core::selection_key(a)==core::selection_key(b),"area roundoff tie");
  auto big=a;
  big.first.placement.envelope.upper=core::Vector3(.4,.5,.3);
  auto stack=a;
  stack.first.placement.envelope={{0.,0.,.3},{.3,.4,.5}};
  core::SceneGeometry grid;
  grid.surface_pitch_m=.02;
  core::Box next;
  next.id="next";
  next.dimensions_wdh={.32,.4,.22};
  const auto usable=[&]{return core::potential_base(grid,big.first.placement,{next});};
  require(usable(),"same-grid potential support");
  big.first.placement.envelope.upper.z()=.31;
  require(usable(),"exact top independent of voxel z");
  next.dimensions_wdh={.4,.5,.3};
  require(usable(),"equal sizes on complete cells");
  grid.surface_origin_xy.x()=.01;
  require(!usable(),"partial columns cannot support equal widths");
  grid.supports.push_back({{{0.,0.,0.},{1.,1.,0.}},0.,true,"floor"});
  core::forecast_placement(grid,big.first);
  const auto& top=grid.supports.back();
  require(top.predicted && !top.observed && top.bounds.lower.isApprox(core::Vector3(.01,0.,.31)) &&
          top.bounds.upper.isApprox(core::Vector3(.39,.5,.31)),"complete hypothetical cells only");
  for (const auto& patch : grid.supports)
    require(!patch.observed || patch.bounds.lower.x()>=.41-1e-12 || patch.bounds.lower.y()>=.5,
            "boundary cells lose old floor");
  require(core::selection_key(stack)<core::selection_key(big,0.,true) &&
          core::selection_key(big,0.,true)<core::selection_key(a),"use upper support and preserve floor");
  big.predicted_volume_m3+=.01;
  require(core::selection_key(big)<core::selection_key(stack),"forecast volume stays primary");
  auto closer=a;
  closer.first_motion_proxy_m=1.;
  closer.first.placement.directed_yaw_deg=180;
  auto farther=a;
  farther.first_motion_proxy_m=std::nextafter(1.,2.);
  require(core::selection_key(farther)<core::selection_key(closer),"ignore one ULP before yaw");
  closer.first.placement.container_from_box.linear()=Eigen::AngleAxisd(core::pi,core::Vector3::UnitZ()).toRotationMatrix();
  require(core::selection_key(closer)<core::selection_key(farther),"outward tool before yaw");
  closer.first_motion_proxy_m+=.001;
  require(core::selection_key(farther)<core::selection_key(closer),"real TCP difference before heading");
  b.entrance_volume_m3=.01;
  auto c=b;
  c.peak_z_container=.02;
  const auto x=core::selection_key(a), y=core::selection_key(b), z=core::selection_key(c);
  require(x<y && y<z && x<z && !(x<x),"score order");
  require(core::score_bin(-.5,1.)==-1 && core::score_bin(.5,1.)==1,"score halfway");
  for (double value : {std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity(),0x1p63,-0x1p63}) {
    try { core::score_bin(value,1.); }
    catch (const std::invalid_argument&) { continue; }
    throw std::runtime_error("bad score admitted");
  }
}
void check_binding_rounds() {
  core::Box a;
  a.id="a";a.dimensions_wdh={.4,.5,.3};
  for (const auto* label : {"center","left","right"}) {
    core::Contact contact;
    contact.observation_id=label;
    contact.offset_box_m={0.,0.,.15};
    contact.box_from_tool.translation()=contact.offset_box_m;
    a.contacts.push_back(contact);
  }
  auto b=a;
  b.id="b";b.contacts.resize(1);
  core::Selection first;
  first.first.placement.box_id=a.id;
  first.predicted_volume_m3=.2;
  auto duplicate=first;
  duplicate.predicted_volume_m3=.1;
  auto second=first;
  second.first.placement.box_id=b.id;
  auto third=first;
  third.first.placement.container_from_box.translation().x()=.01;
  const std::vector<core::Selection> selections{first,duplicate,second,third};
  const auto rounds=core::binding_rounds({}, {b,a}, selections, []{return true;});
  require(rounds.size()==3 && rounds[0].size()==3 && rounds[1].size()==2 &&
          rounds[2].size()==2,"one binding per unique first step per round");
  require(rounds[0][0].box_index==1 && rounds[0][1].box_index==0 &&
          rounds[0][2].binding.placement.container_from_box.translation().x()==.01,
          "rank and placement order");
  for (std::size_t i=0;i<rounds.size();++i)
    for (const auto& job : rounds[i])
      require(job.predicted_volume_m3==.2 &&
              job.binding.contact.observation_id==a.contacts[i].observation_id,
              "first score and contact order");
  auto x=rounds.front().front().binding;
  auto y=rounds.front()[1].binding;
  const auto equal=[&]{return core::identical_motion(a,x,b,y);};
  require(!equal(),"implicit distinct payload identities");
  a.pickup_object_id=b.pickup_object_id="pickup_box";
  require(equal(),"identical physical query");
  y.contact.observation_id="other-authorized-contact";
  require(equal(),"identity does not change geometry");
  y.contact.offset_box_m.x()=1e-12;
  require(!equal(),"grip offset changed");
  y.contact=x.contact;
  y.contact.tool_from_collision_box.translation().z()=1e-12;
  require(!equal(),"attachment changed");
  y.contact=x.contact;
  y.contact.collision_dimensions_wdh.x()+=1e-12;
  require(!equal(),"envelope changed");
  y.contact=x.contact;
  y.world_from_release_tool.translation().x()+=1e-12;
  require(!equal(),"release changed");
  y.world_from_release_tool=x.world_from_release_tool;
  b.world_from_pick_box.translation().x()+=1e-12;
  require(!equal(),"pick changed");
  b.world_from_pick_box=a.world_from_pick_box;
  b.pickup_object_id="other";
  require(!equal(),"collision object changed");
  auto rotated=first;
  rotated.first.placement.container_from_box.linear()=
      Eigen::AngleAxisd(core::pi,core::Vector3::UnitZ()).toRotationMatrix();
  auto yaw=core::binding_rounds({}, {a,b}, {first,rotated}, []{return true;});
  require(yaw.size()==3 && yaw.front().size()==2,"same centre distinct rotations");
  rotated.first.placement.directed_yaw_deg=180;
  core::PlacementCounts counts;
  counts.record(first.first.placement);
  counts.record(rotated.first.placement);
  counts.record(first.first.placement);
  require(counts.xy.size()==1 && counts.by_layer_yaw.size()==2,
          "directed poses at one XY must not merge");
  core::VerticalPolicy adaptive;
  adaptive.adaptive=true;
  for(auto* selection : {&first,&rotated})
    selection->first.placement.admissible_gaps_m={.05,.015,.01};
  const auto gaps=core::binding_rounds({}, {a}, {first,rotated}, []{return true;},adaptive);
  require(gaps.size()==3,"all contact ranks");
  for(const auto& round : gaps) {
    require(round.size()==6,"all directed placements and admissible gaps");
    for(std::size_t i=0;i<round.size();++i) {
      const auto& job=round[i];
      const auto& eligible=job.binding.placement.admissible_gaps_m;
      require(job.gap_slot==i/2 && job.binding.release_gap_m==eligible[(i/2+i%2)%3],
              "gap slot follows placement rotation at every contact rank");
    }
  }
  int remaining=1;
  const auto prefix=core::binding_rounds({}, {a,b}, selections, [&]{return remaining-- > 0;});
  require(prefix.size()==3 && prefix.front().size()==1,"no new first steps past cutoff");
  bool refused=false;
  try { core::binding_rounds({}, {a}, {second}, []{return true;}); }
  catch (const std::logic_error& e) { refused=std::string(e.what())=="SELECTED_BOX_NOT_VISIBLE"; }
  require(refused,"invisible box must fail closed");
  require(core::binding_rounds({}, {a,b}, selections, []{return false;}).empty(),
          "expired search may not schedule a binding");
}
// The installed fixture supplies the R01 model and scene. A small synthetic
// floor keeps placement independent of the archived packing result.
void check_interrupted_pickup(const char* urdf,const char* srdf,const char* scene) {
  const auto read=[](const char* file) {
    std::ifstream stream(file,std::ios::binary);
    require(stream.good(),"missing pickup fixture");
    return std::string(std::istreambuf_iterator<char>(stream),{});
  };
  core::SceneOwner base(read(urdf),read(srdf));
  const auto raw=read(scene);
  base.acquire(raw,core::sha256(raw),base.model_sha(),"pickup interruption");
  core::SceneGeometry geometry;
  geometry.identity="control";
  geometry.hull={{-.6,-.6,.53},{.6,.6,1.8}};
  geometry.supports.push_back({geometry.hull,.53,true,"control"});
  core::Opening opening;
  opening.lower_uv={-1.,0.};
  opening.upper_uv={1.,2.};
  core::Box box;
  box.id="pickup_box";
  box.dimensions_wdh={.55,.4,.25};
  box.world_from_pick_box.translation()=core::Vector3(1.,0.,.984);
  auto& contact=box.contacts.emplace_back();
  contact.observation_id="center";
  contact.offset_box_m={0.,0.,.125};
  contact.box_from_tool.translation()=contact.offset_box_m;
  contact.box_from_tool.linear().diagonal()<<1.,-1.,-1.;
  contact.tool_from_collision_box=contact.box_from_tool.inverse();
  contact.collision_dimensions_wdh=box.dimensions_wdh;
  core::SearchConfig config;
  config.vertical.adaptive=true;
  config.vertical.release_gap_candidates_m={.05,.015};
  config.vertical.profiles={{.01,.02,.02}};
  const core::Joints start{1.875,-1.781,-1.059,4.444,1.764,1.853};
  core::CheckBreakdown checks;
  unsigned ticks=0;
  core::DeadlineOwner deadline(core::certification_reserve_s,core::response_reserve_s,[&] {
    // Expire inside pick IK after the approach passed its collision check.
    return checks.endpoint.checks && ++ticks>=6 ? 6. : 0.;
  });
  const auto result=core::decide(base,geometry,{box},opening,start,"interrupt",deadline,false,{},config);
  require(result.reason=="SEARCH_DEADLINE" && result.search.deadline_phase=="prescreen" &&
          result.attempts.size()==1,"interrupted pickup stops search");
  const auto& probes=result.attempts.front().endpoints;
  require(probes.size()==2 && probes.front().valid && probes.back().endpoint=="pick" &&
          probes.back().iterations>0 && probes.back().reason=="ENDPOINT_DEADLINE" &&
          !probes.back().valid,"partial IK is not a selected branch");
  require(!result.search.prefix_hits && !result.search.prefix_failures &&
          !result.search.ik_calls_saved && !result.search.checks_saved,"no incomplete prefix reuse");
}

int main(int argc,char** argv) {
  try {
    if(argc==4) check_interrupted_pickup(argv[1],argv[2],argv[3]);
    require(core::SearchConfig{}.tool_arm_planning_margin_m==.002 &&
            core::SearchConfig{}.timing.velocity==.3,"search config compatibility defaults");
    check_binding_rounds();
    check_forecast_surface();
    check_score_order();
    check_pedestal_guide();
    check_carry_opening();
    check_shortcut();
    check_branch_graph();
    check_height_bands();
    check_side_passage();
    require(core::vertical_alternatives(.30).empty(),"normal headroom keeps defaults");
    require(core::vertical_alternatives(.019).empty(),"no subfloor proposal");
    const auto tight=core::vertical_alternatives(.036);
    require(tight.size()==6 && tight[0].entry_m==.035 && tight[2].retreat_m==.02 &&
            tight[3].entry_m==.02 && tight[3].retreat_m==.035 &&
            tight.back().entry_m==.02 && tight.back().retreat_m==.02,"independent terminal heights");
    core::Joints zero{};
    for (double degrees : {9.9,10.,10.1}) {
      auto fk=[=](const core::Joints&) {
        core::Pose pose=core::Pose::Identity();
        pose.linear()=Eigen::AngleAxisd(degrees*core::pi/180.,core::Vector3::UnitX()).toRotationMatrix();
        return pose;
      };
      const auto result=core::prove_tilt_interval(zero,zero,core::Pose::Identity(),fk,[]{return true;});
      require(result.certified==(degrees<=10.),"M4 threshold");
    }
    // Endpoints both upright; a physically Lipschitz-compatible interior excursion.
    core::Joints end{};end[0]=core::pi;
    auto curved=[](const core::Joints& q) {
      core::Pose pose=core::Pose::Identity();
      pose.linear()=Eigen::AngleAxisd(.3*std::sin(q[0]),core::Vector3::UnitX()).toRotationMatrix();return pose;
    };
    require(!core::prove_tilt_interval(zero,end,core::Pose::Identity(),curved,[]{return true;}).certified,"M4 interior violation");
    core::Pose binding=core::Pose::Identity();binding.linear()=Eigen::AngleAxisd(.7,core::Vector3::UnitX()).toRotationMatrix();
    binding.translation()=core::Vector3(.1,.02,.3);
    require(core::prove_tilt_interval(zero,zero,binding,[&](const core::Joints&){return binding;},[]{return true;}).certified,"M4 box rather than TCP");
    require(!core::prove_tilt_interval(zero,zero,binding,[](const core::Joints&){return core::Pose::Identity();},[]{return true;}).certified,"M4 inverse binding");
    require(!core::prove_tilt_interval(zero,end,core::Pose::Identity(),curved,[]{return false;}).certified,"M4 timeout fails closed");
    double clock=100.;core::DeadlineOwner deadline(4.119728615507483,.05,[&]{return clock;});
    require(deadline.search_allowed(),"M7 search starts");deadline.charge(123);
    std::atomic<bool> exited{false};
    deadline.add_worker([&](const std::atomic<bool>& stop) {while(!stop.load()) std::this_thread::yield();exited=true;});
    clock+=6.;require(!deadline.search_allowed(),"M7 reserve consumed");
    require(deadline.begin_certification()>3.9 && deadline.worker_count()==0 && exited,"M7 workers joined before cert");
    require(!deadline.may_accept_certificate(false),"M7 no certificate");
    require(deadline.may_accept_certificate(true),"M7 valid before deadline");
    clock=110.01;require(!deadline.may_accept_certificate(true) && !deadline.may_return_ready(true),"M7 late certificate");
    deadline.release(123);require(deadline.memory_bytes()==0,"M7 memory released");
    bool cap=false;try{deadline.charge(2147483649ULL);}catch(const std::runtime_error&){cap=true;}
    require(cap && deadline.memory_bytes()==0,"M7 memory cap atomic");
    std::cout<<"{\"pass\":true,\"controls\":[\"M4_interval_bound\",\"M7_controlled_clock_workers_memory\"]}"<<std::endl;
    return 0;
  } catch(const std::exception& error) {std::cerr<<error.what()<<std::endl;return 1;}
}
