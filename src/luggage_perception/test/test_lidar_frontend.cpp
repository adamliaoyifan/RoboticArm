#include "lidar_admission_and_filter.hpp"
#include <gtest/gtest.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <moveit/robot_state/robot_state.h>
#include <geometric_shapes/body_operations.h>
#include <fstream>
#include <sstream>
#include <chrono>
#include <cstring>
#include <iostream>
#include <algorithm>
using namespace luggage_lidar;
namespace {
std::string read(const std::string& path) {std::ifstream f(path);std::stringstream s;s<<f.rdbuf();return s.str();}
moveit::core::RobotModelPtr model() {
  static auto m=[] {
    const auto u=urdf::parseURDF(read(LIDAR_TEST_URDF));
    if(!u) throw std::runtime_error("test URDF unavailable");
    auto s=std::make_shared<srdf::Model>();
    if(!s->initString(*u,read(LIDAR_TEST_SRDF))) throw std::runtime_error("test SRDF unavailable");
    return std::make_shared<moveit::core::RobotModel>(u,s);
  }();return m;
}
Joints q(double time) {
  static const double elbow=[] {
    moveit::core::RobotState state(model());state.setToDefaultValues();
    state.setVariablePosition("elfin_joint2",-.5);state.setVariablePosition("elfin_joint4",-.5);
    double low=1.5,high=1.75;
    for(int i=0;i<50;++i) {
      const double mid=(low+high)/2.;state.setVariablePosition("elfin_joint3",mid);state.update();
      if(state.getGlobalLinkTransform("livox_frame").translation().head<2>().norm()>.8) low=mid;else high=mid;
    }
    return (low+high)/2.;
  }();
  Joints initial{0.,-.5,elbow,-.5,0.,0.},rates{.31,.005,-.004,.003,-.002,.001};
  for(size_t i=0;i<6;++i) initial[i]+=rates[i]*(time-10.);
  return initial;
}
JointHistory trajectory(bool stationary=false,double speed=1.) {
  JointHistory h;
  for(int i=0;i<=100;++i) {const double t=9.2+.01*i;auto positions=q(10.+(t-10.)*speed);if(stationary)positions=q(10.);h.push({t,positions});}
  return h;
}
void set(moveit::core::RobotState& state,double time) {
  const auto values=q(time);for(int j=0;j<6;++j) state.setVariablePosition("elfin_joint"+std::to_string(j+1),values[j]);state.update();
}
struct Packed {
  std::vector<uint8_t> data;
  CloudView view;
  explicit Packed(const std::vector<Point>& points):data(points.size()*33),view{"livox_frame",10.,false,points.size(),1,33,points.size()*33,data.size(),data.data(),
      {{"x",0,8,1},{"y",8,8,1},{"z",16,8,1},{"timestamp",24,8,1},{"tag",32,2,1}}} {
    for(size_t i=0;i<points.size();++i) {
      for(int a=0;a<3;++a) std::memcpy(data.data()+i*33+a*8,&points[i].xyz[a],8);
      std::memcpy(data.data()+i*33+24,&points[i].stamp,8);data[i*33+32]=points[i].tag;
    }
  }
};
AdmissionConfig moving_config() {AdmissionConfig c;c.require_settled=false;return c;}
Payload empty(double) {return {};}
Payload carried(double) {
  Payload p;p.mode=2;p.tool_frame="elfin_end_link";
  p.tool_box.translation()=Eigen::Vector3d(0,0,.6);p.half_size=Eigen::Vector3d(.05,.05,.05);
  return p;
}
std::vector<Point> plane() {
  moveit::core::RobotState state(model());state.setToDefaultValues();set(state,10.);
  const auto sensor=state.getGlobalLinkTransform("livox_frame");
  // Plane 0.8 m along the initial sensor X axis; independent world-space truth.
  std::vector<Point> points;points.reserve(20000);
  for(size_t i=0;i<20000;++i) {
    const double t=10.+.1*i/19999;set(state,t);
    Eigen::Vector3d world=sensor*Eigen::Vector3d(.8,(int(i%100)-50)*.003,(int(i/100)-100)*.003);
    points.push_back({state.getGlobalLinkTransform("livox_frame").inverse()*world,t,i,0});
  }return points;
}
}
TEST(Joints, BoundariesMonotonicAndInternalGap) {
  auto h=trajectory();
  EXPECT_THROW(h.at(9.19),std::runtime_error);
  EXPECT_THROW(h.at(10.21),std::runtime_error);
  EXPECT_THROW(h.push({10.2,q(10.)}),std::runtime_error);
  EXPECT_NEAR(h.velocity(10.,10.1),.31,1e-10);
  EXPECT_NEAR(h.delta(10.,10.1),.031,1e-10);
  JointHistory gap;gap.push({10.,q(10.)});gap.push({10.1,q(10.1)});
  EXPECT_THROW(gap.at(10.05),std::runtime_error);
  EXPECT_THROW(gap.velocity(10.,10.1),std::runtime_error);
}
TEST(Admission, GatesLayoutsAndFilters) {
  std::vector<Point> p{{{.5,0,0},10.,0,0},{{.5,0,0},10.,1,1},{{.099,0,0},10.,2,0},{{0,0,0},10.,3,0},{{NAN,0,0},10.,4,0}};
  Packed cloud(p);auto h=trajectory();Admission a(moving_config());
  auto out=a.process(cloud.view,10.2,h);
  EXPECT_EQ(out.points.size(),1u);
  EXPECT_EQ(out.filtered,4u);
  EXPECT_THROW(a.process(cloud.view,10.2,h),std::runtime_error);
  auto rejects=[&](const std::string& expected,const JointHistory& joints,AdmissionConfig cfg) {
    try {Admission(cfg).process(cloud.view,10.2,joints);FAIL()<<"accepted";}catch(const std::runtime_error& e){EXPECT_EQ(e.what(),expected);}
  };
  rejects("ROBOT_NOT_SETTLED",h,AdmissionConfig{});
  rejects("ROBOT_VELOCITY_EXCEEDED",trajectory(false,10.),moving_config());
  EXPECT_NO_THROW(Admission().process(cloud.view,10.2,trajectory(true)));
  auto changed=cloud.view;changed.frame="wrong";
  EXPECT_THROW(Admission(moving_config()).process(changed,10.2,h),std::runtime_error);
  EXPECT_THROW(Admission(moving_config()).process(cloud.view,12.,h),std::runtime_error);
  changed=cloud.view;changed.fields[0].offset=100;
  EXPECT_THROW(Admission(moving_config()).process(changed,10.2,h),std::runtime_error);
  changed=cloud.view;changed.fields.pop_back();
  EXPECT_EQ(Admission(moving_config()).process(changed,10.2,h).points.size(),2u);
  changed=cloud.view;changed.fields[3].datatype=7;
  EXPECT_THROW(Admission(moving_config()).process(changed,10.2,h),std::runtime_error);
}
TEST(Deskew, PlaneAccuracyAndReleaseLatency) {
  auto points=plane();Packed cloud(points);auto h=trajectory();FkDeskew deskew(model(),"livox_frame");
  const auto admitted=Admission(moving_config()).process(cloud.view,10.2,h);
  const auto result=deskew.process(admitted.points,10.,true,h,carried);
  ASSERT_EQ(result.slices.size(),4u);
  EXPECT_EQ(result.fk_buckets,100u);
  moveit::core::RobotState state(model());state.setToDefaultValues();set(state,10.);
  const Eigen::Isometry3d original=state.getGlobalLinkTransform("livox_frame");
  EXPECT_NEAR(original.translation().head<2>().norm(),.8,1e-9);
  std::vector<double> residual;size_t retained=0;double previous=0.,exact_shift=0.;
  for(const auto& slice:result.slices) {
    EXPECT_GT(slice.stamp,previous);previous=slice.stamp;set(state,slice.stamp);
    const Eigen::Isometry3d reference=state.getGlobalLinkTransform("livox_frame");
    for(const auto& p:slice.points) {
      set(state,p.stamp);
      exact_shift=std::max(exact_shift,(state.getGlobalLinkTransform("livox_frame").translation()-reference.translation()).norm());
      const Eigen::Vector3d recovered=original.inverse()*reference*p.xyz;
      residual.push_back(std::abs(recovered.x()-.8));++retained;
    }
  }
  ASSERT_EQ(retained,20000u);std::sort(residual.begin(),residual.end());
  const double p99=residual[size_t(.99*(residual.size()-1))]*1000;
  EXPECT_LE(p99,3.);
  EXPECT_LE(result.max_origin_shift_m*1000,5.);
  EXPECT_LE(exact_shift*1000,5.);
  std::vector<double> times;
  for(int i=0;i<220;++i) {
    const auto start=std::chrono::steady_clock::now();
    auto input=Admission(moving_config()).process(cloud.view,10.2,h);
    auto output=deskew.process(input.points,10.,true,h,carried);
    const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    ASSERT_EQ(output.slices.size(),4u);if(i>=20)times.push_back(ms);
  }
  double mean=0.;for(double ms:times)mean+=ms/times.size();std::sort(times.begin(),times.end());const double latency99=times[197];
  std::cout<<"G3A points=20000 duration_ms=100 joints=6 max_velocity_rad_s=0.31 joint1_sensor_lever_m=0.8 plane_distance_m=0.8 samples=200 residual_p99_mm="<<p99
    <<" exact_origin_shift_mm="<<exact_shift*1000<<" bucket_origin_shift_mm="<<result.max_origin_shift_m*1000<<" slices=4 fk_buckets=100 mean_ms="<<mean<<" p99_ms="<<latency99<<" background_removed="<<20000-retained<<std::endl;
  EXPECT_LE(mean,5.);
  EXPECT_LE(latency99,8.);
}
TEST(Deskew, MovingBodiesPayloadAndFailClosed) {
  auto h=trajectory();FkDeskew deskew(model(),"livox_frame");moveit::core::RobotState state(model());state.setToDefaultValues();
  std::vector<Point> hits;
  for(const std::string link:{"elfin_link3","elfin_link4","elfin_link5"}) {
    const auto* body=model()->getLinkModel(link);
  ASSERT_FALSE(body->getShapes().empty());
    std::unique_ptr<bodies::Body> shape(bodies::createBodyFromShape(body->getShapes()[0].get()));
    bodies::BoundingSphere sphere;shape->computeBoundingSphere(sphere);
    Eigen::Vector3d interior=sphere.center;
  ASSERT_TRUE(shape->containsPoint(interior))<<link;
    for(int i=0;i<100;++i) {
      const double t=10.+(i+.5)*.001;set(state,t);
      hits.push_back({state.getGlobalLinkTransform("livox_frame").inverse()*state.getCollisionBodyTransform(body,0)*interior,t,hits.size()});
    }
  }
  auto payload=[](double) {Payload p;p.mode=2;p.tool_frame="elfin_end_link";p.tool_box.translation()=Eigen::Vector3d(0,0,.6);p.half_size=Eigen::Vector3d(.05,.05,.05);return p;};
  for(int i=0;i<100;++i) {const double t=10.+(i+.5)*.001;set(state,t);hits.push_back({state.getGlobalLinkTransform("livox_frame").inverse()*state.getGlobalLinkTransform("elfin_end_link")*payload(t).tool_box.translation(),t,hits.size()});}
  const auto result=deskew.process(hits,10.,true,h,payload);
  EXPECT_EQ(result.robot_removed,300u);
  EXPECT_EQ(result.payload_removed,100u);
  for(const auto& slice:result.slices) EXPECT_TRUE(slice.points.empty());
  auto pending=[](double){Payload p;p.mode=1;return p;};
  EXPECT_THROW(deskew.process(hits,10.,true,h,pending),std::runtime_error);
  EXPECT_THROW(deskew.process(hits,10.,true,JointHistory{},payload),std::runtime_error);
  auto background=plane();const auto raster=deskew.process(background,10.,false,h,empty);
  ASSERT_EQ(raster.slices.size(),1u);
  EXPECT_DOUBLE_EQ(raster.slices[0].stamp,10.);
  EXPECT_FALSE(raster.slices[0].deskewed);
  EXPECT_EQ(raster.fk_buckets,1u);
  const auto stationary=deskew.process(background,10.,true,trajectory(true),empty);
  EXPECT_DOUBLE_EQ(stationary.slices[0].stamp,10.);
  EXPECT_FALSE(stationary.slices[0].deskewed);
  DeskewConfig disabled;disabled.enabled=false;FkDeskew off(model(),"livox_frame",disabled);
  EXPECT_FALSE(off.process(background,10.,true,h,empty).slices[0].deskewed);
  std::cout<<"G3A robot_hits=300 robot_removed="<<result.robot_removed<<" payload_hits=100 payload_removed="<<result.payload_removed<<" pending_refused=1/1 joint_gap_refused=1/1 static_stamp_preserved=true\n";
}
TEST(Admission, Float32RasterAndStrictThresholds) {
  std::array<float,6> xyz{.1f,0.f,0.f,.01f,0.f,0.f};
  CloudView view{"livox_frame",10.,false,2,1,12,24,24,reinterpret_cast<const uint8_t*>(xyz.data()),{{"x",0,7,1},{"y",4,7,1},{"z",8,7,1}}};
  const auto result=Admission().process(view,10.2,trajectory(true));
  EXPECT_EQ(result.points.size(),1u);
  EXPECT_FALSE(result.has_timestamps);
  AdmissionConfig invalid;invalid.max_age_s=NAN;
  EXPECT_THROW({Admission a(invalid);},std::invalid_argument);
  view.bigendian=true;
  EXPECT_THROW(Admission().process(view,10.2,trajectory(true)),std::runtime_error);
  JointHistory oscillating;
  for(int i=0;i<=100;++i) {Joints p{};p[0]=(i==75?.01:0.);oscillating.push({9.2+i*.01,p});}
  view.bigendian=false;
  EXPECT_THROW(Admission().process(view,10.2,oscillating),std::runtime_error);
  std::cout<<"G3A overspeed_refused=1/1 tag_filtered=1/1 near_filtered=2/2 nonfinite_filtered=1/1 zero_filtered=1/1\n";
}
TEST(Deskew, PartialPendingGapAndUnsatisfiableSlices) {
  auto points=plane();FkDeskew deskew(model(),"livox_frame");const auto h=trajectory();
  EXPECT_THROW(deskew.process(points,10.,true,h,[](double t) {Payload p;p.mode=(t>10.04 && t<10.06)?1:0;return p;}),std::runtime_error);
  JointHistory gap;gap.push({10.,q(10.)});gap.push({10.1,q(10.1)});
  EXPECT_THROW(deskew.process(points,10.,true,gap,empty),std::runtime_error);
  DeskewConfig limited;limited.max_slice_origin_travel_m=1e-5;FkDeskew strict(model(),"livox_frame",limited);
  EXPECT_THROW(strict.process(points,10.,true,h,empty),std::runtime_error);
}
TEST(Structure, ReviewedBoundMultiPlaneCalibration) {
  const auto path=std::string(LIDAR_TEST_URDF)+".calibration.json";
  std::ofstream(path)<<R"({"schema":2,"reviewed":true,"calibration_id":"test-review","geometry_hash":"g","sensor_mount_id":"m","frame":"container_link","planes":[
    {"normal":[1,0,0],"offset_m":-1,"bounds_min":[0.99,-1,-1],"bounds_max":[1.01,1,1],"residual_min_m":-0.01,"residual_max_m":0.01,"range_m":[0.1,2]},
    {"normal":[0,1,0],"offset_m":-1,"bounds_min":[-1,0.99,-1],"bounds_max":[1,1.01,1],"residual_min_m":-0.01,"residual_max_m":0.01,"range_m":[0.1,2]}]})";
  StructureTerminal labels(path,"container_link","g","m");
  EXPECT_TRUE(labels.classify({1,0,0},{0,0,0}));
  EXPECT_TRUE(labels.classify({0,1,0},{0,0,0}));
  EXPECT_FALSE(labels.classify({.5,.5,0},{0,0,0}));
  EXPECT_FALSE(labels.classify({1,0,0},{10,0,0}));
  EXPECT_THROW(StructureTerminal(path,"world","g","m"),std::runtime_error);
  std::remove(path.c_str());
}
