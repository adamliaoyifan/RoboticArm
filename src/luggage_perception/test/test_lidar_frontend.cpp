#include "lidar_admission_and_filter.hpp"
#include "lidar_imu_tier1.hpp"
#include "lidar_noise_filter.hpp"
#include <gtest/gtest.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <moveit/robot_state/robot_state.h>
#include <geometric_shapes/body_operations.h>
#include <fstream>
#include <functional>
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
    auto xml=read(LIDAR_TEST_URDF);
    // These installed description assets live in luggage_gazebo in the source tree.
    for(const auto& paths:std::vector<std::pair<std::string,std::string>>{
        {"/luggage_description/meshes/suction_panel/","/luggage_gazebo/models/suction_panel/collision/"},
        {"/luggage_description/meshes/arm_realsense/","/luggage_gazebo/models/arm_realsense/"}}) {
      size_t pos=0;
      while((pos=xml.find(paths.first,pos))!=std::string::npos) {
        xml.replace(pos,paths.first.size(),paths.second);pos+=paths.second.size();
      }
    }
    const auto u=urdf::parseURDF(xml);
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
AdmissionConfig moving_config() {AdmissionConfig c;c.require_settled=false;c.point_timestamp_unit="s";return c;}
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
  EXPECT_NO_THROW(a.process(cloud.view,10.2,h));
  a.commit(cloud.view.stamp);
  EXPECT_THROW(a.process(cloud.view,10.2,h),std::runtime_error);
  auto rejects=[&](const std::string& expected,const JointHistory& joints,AdmissionConfig cfg) {
    try {Admission(cfg).process(cloud.view,10.2,joints);FAIL()<<"accepted";}catch(const std::runtime_error& e){EXPECT_EQ(e.what(),expected);}
  };
  rejects("ROBOT_NOT_SETTLED",h,[] { AdmissionConfig c;c.point_timestamp_unit="s";return c; }());
  rejects("ROBOT_VELOCITY_EXCEEDED",trajectory(false,10.),moving_config());
  EXPECT_NO_THROW(Admission([] { AdmissionConfig c;c.point_timestamp_unit="s";return c; }()).process(cloud.view,10.2,trajectory(true)));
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
    <<" exact_origin_shift_mm="<<exact_shift*1000<<" bucket_origin_shift_mm="<<result.max_origin_shift_m*1000<<" slices=4 fk_buckets=100 mean_ms="<<mean<<" p95_ms="<<times[189]<<" p99_ms="<<latency99<<" background_removed="<<20000-retained<<std::endl;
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
TEST(AdmissionG2, RealLivoxNanosecondsAndPlane) {
  const double epoch=1790000000., offset=epoch-10.;
  auto points=plane();
  std::vector<uint8_t> bytes(points.size()*26);
  for(size_t i=0;i<points.size();++i) {
    for(int axis=0;axis<3;++axis) {
      const float value=points[i].xyz[axis];std::memcpy(bytes.data()+i*26+axis*4,&value,4);
    }
    const double ns=(points[i].stamp+offset)*1e9;
    std::memcpy(bytes.data()+i*26+18,&ns,8);
    bytes[i*26+16]=(i%100==0)?1:0;
  }
  CloudView view{"livox_frame",epoch,false,points.size(),1,26,bytes.size(),bytes.size(),bytes.data(),
    {{"x",0,7,1},{"y",4,7,1},{"z",8,7,1},{"intensity",12,7,1},{"tag",16,2,1},{"line",17,2,1},{"timestamp",18,8,1}}};
  JointHistory joints;
  for(int i=0;i<=100;++i) joints.push({epoch-.8+i*.01,q(9.2+i*.01)});
  AdmissionConfig config;config.require_settled=false;
  Admission admission(config);
  const auto scan=admission.process(view,epoch+.2,joints);
  EXPECT_EQ(scan.filtered,200u);
  ASSERT_EQ(scan.points.size(),19800u);
  EXPECT_NEAR(scan.timing.end,epoch+.1,1e-6);
  FkDeskew deskew(model(),"livox_frame");
  const auto result=deskew.process(scan.points,epoch,true,joints,empty,&scan.timing);
  ASSERT_EQ(result.slices.size(),4u);
  moveit::core::RobotState state(model());state.setToDefaultValues();set(state,10.);
  const Eigen::Isometry3d original=state.getGlobalLinkTransform("livox_frame");
  double max_residual=0., previous=0.;size_t retained=0;
  for(const auto& slice:result.slices) {
    EXPECT_TRUE(slice.deskewed);EXPECT_GT(slice.stamp,previous);previous=slice.stamp;
    set(state,slice.stamp-offset);
    for(const auto& p:slice.points) {
      const Eigen::Vector3d recovered=original.inverse()*state.getGlobalLinkTransform("livox_frame")*p.xyz;
      max_residual=std::max(max_residual,std::abs(recovered.x()-.8));++retained;
    }
  }
  EXPECT_EQ(retained,19800u);EXPECT_LE(max_residual,.003);
  std::cout<<"G2 PointXYZRTLT bytes=26 unit=ns epoch_ns=1.79e18 filtered=200 slices=4 max_plane_residual_mm="<<max_residual*1000<<std::endl;
}
TEST(AdmissionG2, UnitsFutureToleranceAndDeferredCommit) {
  auto h=trajectory();Packed cloud({{{.5,0,0},10.001,0,0}});
  auto config=moving_config();Admission a(config);
  EXPECT_NO_THROW(a.process(cloud.view,10.,h));
  EXPECT_NO_THROW(a.process(cloud.view,10.,h)); // A failed downstream stage has not committed.
  a.commit(10.);
  EXPECT_THROW(a.process(cloud.view,10.,h),std::runtime_error);
  config.point_timestamp_unit="guess";
  EXPECT_THROW({Admission invalid(config);},std::invalid_argument);
  config=moving_config();config.max_future_skew_s=-1.;
  EXPECT_THROW({Admission invalid(config);},std::invalid_argument);
  config.max_future_skew_s=NAN;
  EXPECT_THROW({Admission invalid(config);},std::invalid_argument);
  config=moving_config();config.max_future_skew_s=0.;
  EXPECT_THROW(Admission(config).process(cloud.view,10.,h),std::runtime_error);
  Packed future({{{.5,0,0},10.006,0,0}});
  EXPECT_THROW(Admission(moving_config()).process(future.view,10.,h),std::runtime_error);
  cloud.view.stamp=10.006;
  EXPECT_THROW(Admission(moving_config()).process(cloud.view,10.,h),std::runtime_error);
}
TEST(DeskewG2, SingleJointAndFilteredPendingInterval) {
  JointHistory one;one.push({10.,q(10.)});
  EXPECT_THROW(one.velocity(10.,10.),std::runtime_error);
  Packed cloud({{{.01,0,0},10.,0,0},{{.5,0,0},10.1,1,1}});
  auto history=trajectory();const auto scan=Admission(moving_config()).process(cloud.view,10.2,history);
  ASSERT_TRUE(scan.points.empty());
  FkDeskew deskew(model(),"livox_frame");
  EXPECT_THROW(deskew.process(scan.points,10.,true,history,[](double t) {
    Payload p;p.mode=(t>10.04 && t<10.06)?1:0;return p;
  },&scan.timing),std::runtime_error);
  EXPECT_THROW(deskew.process({},10.,false,history,[](double) {Payload p;p.mode=1;return p;}),std::runtime_error);
}

namespace {
struct ReferenceBody {
  const moveit::core::LinkModel* link;
  size_t index;
  std::unique_ptr<bodies::Body> shape;
  double padding = 0.;
  bool is_convex_mesh = false;
  Eigen::Vector3d sphere_center = Eigen::Vector3d::Zero();
  double padded_radius_sq = 0.;
  Eigen::Vector3d aabb_min = Eigen::Vector3d::Zero();
  Eigen::Vector3d aabb_max = Eigen::Vector3d::Zero();
  bool contains_local(const Eigen::Vector3d& local) const {
    if (!is_convex_mesh) return shape->containsPoint(local);
    if ((local - sphere_center).squaredNorm() > padded_radius_sq) return false;
    if ((local.array() < aabb_min.array()).any() || (local.array() > aabb_max.array()).any()) return false;
    const auto* mesh = dynamic_cast<const bodies::ConvexMesh*>(shape.get());
    for (const auto& plane : mesh->getPlanes()) {
      const Eigen::Vector3d n = plane.head<3>();
      const double norm = n.norm();
      if (!(norm > 0.) || !std::isfinite(norm)) continue;
      if ((n / norm).dot(local) > -plane[3] / norm + padding + 1e-9) return false;
    }
    return true;
  }
};
std::vector<ReferenceBody> reference_bodies(double padding) {
  std::vector<ReferenceBody> result;
  for(const auto* link:model()->getLinkModelsWithCollisionGeometry())
    for(size_t i=0;i<link->getShapes().size();++i) {
      std::unique_ptr<bodies::Body> body(bodies::createBodyFromShape(link->getShapes()[i].get()));
      body->setPose(Eigen::Isometry3d::Identity());
      ReferenceBody item{link, i, std::move(body), padding, false};
      if (const auto* mesh = dynamic_cast<const bodies::ConvexMesh*>(item.shape.get());
          mesh && !mesh->getPlanes().empty()) {
        item.is_convex_mesh = true;
        item.shape->setPadding(0.);
        bodies::BoundingSphere sphere;
        item.shape->computeBoundingSphere(sphere);
        item.sphere_center = sphere.center;
        const double r = sphere.radius + padding;
        item.padded_radius_sq = r * r;
        bodies::AABB aabb;
        item.shape->computeBoundingBox(aabb);
        item.aabb_min = aabb.min().array() - padding - 1e-6;
        item.aabb_max = aabb.max().array() + padding + 1e-6;
      } else {
        item.shape->setPadding(padding);
      }
      result.push_back(std::move(item));
    }
  return result;
}
Eigen::Vector3d ref_body_sample(const ReferenceBody& body, size_t i, bool hits_only) {
  bodies::BoundingSphere sphere;
  body.shape->computeBoundingSphere(sphere);
  const Eigen::Vector3d direction = Eigen::Vector3d(
      std::sin(i*1.7+.3), std::cos(i*2.3+.7), std::sin(i*.9+1.)).normalized();
  double low = 0., high = 2*(sphere.radius + body.padding) + .1;
  for (int k = 0; k < 45; ++k) {
    const double mid = (low + high) / 2;
    if (body.contains_local(sphere.center + mid * direction)) low = mid; else high = mid;
  }
  const double distance = (i%3==0) ? low*.5 : low + (hits_only ? -.001 : (i%3==1 ? -.005 : .005));
  return sphere.center + distance * direction;
}
}
TEST(Deskew, NativeBodyEquivalenceBothPaddings) {
  for(double padding:{0.,.02}) {
    auto bodies=reference_bodies(padding);ASSERT_EQ(bodies.size(),15u);
    DeskewConfig config;config.padding_m=padding;FkDeskew deskew(model(),"livox_frame",config);
    size_t mismatches=0,total=0;
    for(bool moving:{false,true}) {
      const auto history=trajectory(!moving);
      moveit::core::RobotState state(model());state.setToDefaultValues();
      std::vector<Point> points;
      for(auto& body:bodies) {
        body.shape->setPose(Eigen::Isometry3d::Identity());
        for(size_t i=0;i<180;++i) {
          const double t=moving ? 10.+(i%100+.5)*.001 : 10.;
          set(state,t);
          const Eigen::Vector3d local=ref_body_sample(body,i,false);
          points.push_back({state.getGlobalLinkTransform("livox_frame").inverse()*
              state.getCollisionBodyTransform(body.link,body.index)*local,t,points.size()});
        }
      }
      for(size_t i=0;i<1000;++i)
        points.push_back({Eigen::Vector3d(3.+i*.001,2.,1.),moving ? 10.+(i%100+.5)*.001 : 10.,points.size()});
      std::vector<bool> expected(points.size(),false),removed(points.size(),true);
      for(const auto& point:points) {
        set(state,point.stamp);
        const Eigen::Vector3d world=state.getGlobalLinkTransform("livox_frame")*point.xyz;
        for(auto& body:bodies) {
          const Eigen::Vector3d local = state.getCollisionBodyTransform(body.link,body.index).inverse()*world;
          const bool hit = body.contains_local(local);
          if (padding == 0.) EXPECT_EQ(hit, body.shape->containsPoint(local));
          if(hit) {expected[point.source_index]=true;break;}
        }
      }
      ScanTiming timing;timing.begin=10.;timing.end=moving ? 10.1 : 10.;
      const auto result=deskew.process(points,10.,moving,history,empty,&timing);
      for(const auto& slice:result.slices)for(const auto& point:slice.points)removed[point.source_index]=false;
      for(size_t i=0;i<points.size();++i) {
        if(expected[i]!=removed[i]) {
          ++mismatches;
          ADD_FAILURE()<<"padding="<<padding<<" moving="<<moving<<" index="<<i
            <<" sensor_xyz="<<points[i].xyz.transpose()<<" stamp="<<points[i].stamp
            <<" reference_removed="<<expected[i]<<" actual_removed="<<removed[i];
        }
      }
      total+=points.size();
    }
    std::cout<<"G3 KR2 padding_m="<<padding<<" bodies=15 static_and_moving points="<<total<<" mismatches="<<mismatches<<std::endl;
    EXPECT_EQ(mismatches,0u);EXPECT_GE(total,5000u);
  }
}
TEST(Deskew, FaceNormalPaddingMasksElongatedLinkReturns) {
  // Regression for 2026-12-11 three-box smoke: a 0.724 mm elfin_link3 self-return
  // leaked through geometric_shapes radial padding (which shrank 5 mm to 0.626 mm).
  auto robot = model();
  moveit::core::RobotState state(robot);
  state.setToDefaultValues();
  set(state, 10.);
  const auto history = trajectory(true);
  const auto* link3 = robot->getLinkModel("elfin_link3");
  ASSERT_NE(link3, nullptr);
  const Eigen::Isometry3d sensor_from_link3 =
      state.getGlobalLinkTransform("livox_frame").inverse() * state.getCollisionBodyTransform(link3, 0);
  const Eigen::Vector3d leaked_local(0.07627, 0.02186, -0.04900);
  const Eigen::Vector3d face_normal(-0.0479307, 0.427228, -0.902873);
  const Eigen::Vector3d beyond_5mm_local = leaked_local + face_normal.normalized() * 0.006;

  auto run_point = [&](double padding, const Eigen::Vector3d& local_pt) {
    DeskewConfig cfg;
    cfg.enabled = false;
    cfg.padding_m = padding;
    FkDeskew deskew(robot, "livox_frame", cfg);
    std::vector<Point> pts{{sensor_from_link3 * local_pt, 10., 0}};
    return deskew.process(pts, 10., false, history, empty).robot_removed;
  };
  EXPECT_EQ(run_point(0.0, leaked_local), 0u);
  EXPECT_EQ(run_point(0.005, leaked_local), 1u);
  EXPECT_EQ(run_point(0.005, beyond_5mm_local), 0u);
  EXPECT_EQ(run_point(0.020, leaked_local), 1u);

  // Verify full normal-direction padding on the worst radially-shrunk side face
  // of both elongated arm links (elfin_link2 and elfin_link3).
  for (const std::string link_name : {"elfin_link2", "elfin_link3"}) {
    const auto* link = robot->getLinkModel(link_name);
    ASSERT_NE(link, nullptr);
    std::unique_ptr<bodies::Body> raw(bodies::createBodyFromShape(link->getShapes()[0].get()));
    raw->setPadding(0.);
    raw->setPose(Eigen::Isometry3d::Identity());
    const auto* mesh = dynamic_cast<const bodies::ConvexMesh*>(raw.get());
    ASSERT_NE(mesh, nullptr);
    const auto& verts = mesh->getVertices();
    const auto& tris = mesh->getTriangles();
    const auto& planes = mesh->getPlanes();
    // Pick a side face near the link mid-span (away from adjacent joint collars)
    // whose normal is nearly orthogonal to the link's long X axis.
    bodies::AABB raw_aabb;
    raw->computeBoundingBox(raw_aabb);
    const double mid_x = 0.5 * (raw_aabb.min().x() + raw_aabb.max().x());
    const double span_x = raw_aabb.max().x() - raw_aabb.min().x();
    Eigen::Vector3d n = Eigen::Vector3d::Zero();
    Eigen::Vector3d face_pt = Eigen::Vector3d::Zero();
    double best_abs_nx = 2.0;
    bool found_tri = false;
    for (size_t i = 0; i < planes.size(); ++i) {
      const double ax = std::abs(planes[i][0]);
      if (ax >= best_abs_nx) continue;
      const Eigen::Vector3d cand_n = planes[i].head<3>().normalized();
      for (size_t t = 0; t < tris.size(); t += 3) {
        if (std::abs(cand_n.dot(verts[tris[t]]) + planes[i][3]) < 1e-6 &&
            std::abs(cand_n.dot(verts[tris[t+1]]) + planes[i][3]) < 1e-6 &&
            std::abs(cand_n.dot(verts[tris[t+2]]) + planes[i][3]) < 1e-6) {
          const Eigen::Vector3d pt = (verts[tris[t]] + verts[tris[t+1]] + verts[tris[t+2]]) / 3.0;
          if (std::abs(pt.x() - mid_x) <= 0.25 * span_x) {
            best_abs_nx = ax;
            n = cand_n;
            face_pt = pt;
            found_tri = true;
            break;
          }
        }
      }
    }
    ASSERT_TRUE(found_tri) << link_name;
    const Eigen::Isometry3d sensor_from_link =
        state.getGlobalLinkTransform("livox_frame").inverse() * state.getCollisionBodyTransform(link, 0);
    for (double pad : {0.005, 0.020}) {
      DeskewConfig cfg;
      cfg.enabled = false;
      cfg.padding_m = pad;
      FkDeskew deskew(robot, "livox_frame", cfg);
      const std::vector<Point> inside_pad{{sensor_from_link * (face_pt + n * (0.85 * pad)), 10., 0}};
      const std::vector<Point> outside_pad{{sensor_from_link * (face_pt + n * (1.25 * pad)), 10., 0}};
      EXPECT_EQ(deskew.process(inside_pad, 10., false, history, empty).robot_removed, 1u)
          << link_name << " pad=" << pad;
      EXPECT_EQ(deskew.process(outside_pad, 10., false, history, empty).robot_removed, 0u)
          << link_name << " pad=" << pad;
    }
  }
}
TEST(Deskew, HeavySelfMaskReleaseLatencyBothPaddings) {
  for(double padding:{0.,.02}) {
    auto bodies=reference_bodies(padding);
    moveit::core::RobotState state(model());state.setToDefaultValues();set(state,10.);
    std::vector<Point> points;
    for(const auto& body:bodies) {
      const auto& name=body.link->getName();
      size_t count=0;
      if(name=="elfin_link3")count=800;
      else if(name=="elfin_link2" || name=="elfin_link4" || name=="elfin_link5" ||
              name=="elfin_link6" || name=="eef_mount_adapter")count=200;
      else if(name=="suction_panel" && body.index==0)count=400;
      for(size_t i=0;i<count;++i) {
        const auto local=ref_body_sample(body,i,true);
        ASSERT_TRUE(body.contains_local(local))<<name;
        points.push_back({state.getGlobalLinkTransform("livox_frame").inverse()*
            state.getCollisionBodyTransform(body.link,body.index)*local,10.,points.size()});
      }
    }
    ASSERT_EQ(points.size(),2200u);
    for(size_t i=0;i<10000;++i)points.push_back({Eigen::Vector3d(3.+i*.001,2.,1.),10.,points.size()});
    DeskewConfig config;config.padding_m=padding;FkDeskew deskew(model(),"livox_frame",config);
    const auto history=trajectory(true);std::vector<double> times;
    for(int run=0;run<220;++run) {
      const auto start=std::chrono::steady_clock::now();
      const auto result=deskew.process(points,10.,false,history,empty);
      const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
      ASSERT_EQ(result.robot_removed,2200u);
      if(run>=20)times.push_back(ms);
    }
    double mean=0.;for(double ms:times)mean+=ms/times.size();
    std::sort(times.begin(),times.end());
    std::cout<<"G3 KR1 padding_m="<<padding<<" hits=2200 link3=800 background=10000 warmup=20 samples=200 mean_ms="
      <<mean<<" p99_ms="<<times[197]<<std::endl;
    EXPECT_LE(mean,3.);EXPECT_LE(times[197],5.);
  }
}

TEST(Deskew, PayloadPaddingIsIndependentOfRobotPadding) {
  auto robot=model(); moveit::core::RobotState state(robot);state.setToDefaultValues();set(state,10.);
  const auto sensor_from_tool=state.getGlobalLinkTransform("livox_frame").inverse()*state.getGlobalLinkTransform("elfin_end_link");
  auto payload=[](double) {Payload p;p.mode=2;p.tool_frame="elfin_end_link";p.tool_box.translation()=Eigen::Vector3d(0,0,.6);p.half_size=Eigen::Vector3d(.05,.05,.05);return p;};
  std::vector<Point> points;
  for(double y:{.065,.088}) points.push_back({sensor_from_tool*Eigen::Vector3d(0,y,.6),10.,points.size()});
  DeskewConfig config;config.enabled=false;config.padding_m=.005;
  FkDeskew baseline(robot,"livox_frame",config);
  auto before=baseline.process(points,10.,false,trajectory(),payload);
  EXPECT_EQ(before.payload_removed,0u);
  config.payload_padding_m=.035;
  FkDeskew padded(robot,"livox_frame",config);
  auto after=padded.process(points,10.,false,trajectory(),payload);
  EXPECT_EQ(after.payload_removed,1u);
  EXPECT_EQ(after.robot_removed,before.robot_removed);
  EXPECT_EQ(padded.process(points,10.,false,trajectory(),empty).payload_removed,0u);
}

TEST(NoiseFilter, ConfigValidationAndDisabledParity) {
  VeilFilterConfig bad_veil;
  bad_veil.angle_bin_rad = 0.;
  EXPECT_THROW(validate_veil_config(bad_veil), std::invalid_argument);
  bad_veil = {};
  bad_veil.max_ray_angle_deg = 90.;
  EXPECT_THROW(validate_veil_config(bad_veil), std::invalid_argument);
  bad_veil = {};
  bad_veil.min_depth_jump_m = -0.01;
  EXPECT_THROW(validate_veil_config(bad_veil), std::invalid_argument);

  VoxelRorConfig bad_ror;
  bad_ror.voxel_size_m = 0.;
  EXPECT_THROW(validate_ror_config(bad_ror), std::invalid_argument);

  std::vector<Point> pts{{{.8, 0., 0.}, 10., 0, 0}, {{1.2, 0.5, 0.2}, 10., 1, 0}};
  VeilFilterConfig disabled_veil;
  disabled_veil.enabled = false;
  auto vr = filter_veil_points(pts, disabled_veil);
  EXPECT_EQ(vr.veil_removed, 0u);
  ASSERT_EQ(vr.points.size(), pts.size());
  EXPECT_EQ(vr.points[0].xyz, pts[0].xyz);
  EXPECT_EQ(vr.points[1].xyz, pts[1].xyz);

  VoxelRorConfig disabled_ror;
  disabled_ror.enabled = false;
  auto rr = filter_voxel_ror(pts, disabled_ror);
  EXPECT_EQ(rr.ror_removed, 0u);
  ASSERT_EQ(rr.points.size(), pts.size());
  EXPECT_EQ(rr.points[0].xyz, pts[0].xyz);
  EXPECT_EQ(rr.points[1].xyz, pts[1].xyz);
}

TEST(NoiseFilter, VeilRemovesEdgeFlyingPixelsPreservesPlanes) {
  std::vector<Point> points;
  size_t plane_count = 0;
  // Foreground box face at x=0.80 m (y in [-0.30, -0.005], z in [-0.20, 0.20], 5 mm pitch).
  for (int iy = -60; iy <= -1; ++iy) {
    for (int iz = -40; iz <= 40; ++iz) {
      points.push_back({Eigen::Vector3d(0.80, iy * 0.005, iz * 0.005), 10., points.size(), 0});
      ++plane_count;
    }
  }
  // Background surface at x=1.40 m (y in [0.005, 0.30], z in [-0.20, 0.20], 5 mm pitch).
  for (int iy = 1; iy <= 60; ++iy) {
    for (int iz = -40; iz <= 40; ++iz) {
      points.push_back({Eigen::Vector3d(1.40, iy * 0.005, iz * 0.005), 10., points.size(), 0});
      ++plane_count;
    }
  }
  // Synthetic flying pixels suspended along edge rays (y=0) between 0.90 m and 1.30 m,
  // including both isolated veil points and multi-point streaks along the same ray.
  size_t veil_count = 0;
  for (int k = 0; k < 20; ++k) {
    const double z_dir = (-0.16 + 0.016 * k) / 0.80;
    const Eigen::Vector3d ray = Eigen::Vector3d(1.0, 0.0, z_dir).normalized();
    for (double range : {0.95, 1.12}) {
      points.push_back({ray * range, 10., points.size(), 0});
      ++veil_count;
    }
  }

  VeilFilterConfig cfg;
  cfg.enabled = true;
  const auto out = filter_veil_points(points, cfg);

  size_t plane_kept = 0, veil_kept = 0;
  for (const auto& p : out.points) {
    if (p.source_index < plane_count) ++plane_kept;
    else ++veil_kept;
  }
  const double veil_removal_rate = double(veil_count - veil_kept) / double(veil_count);
  const double plane_fp_rate = double(plane_count - plane_kept) / double(plane_count);
  std::cout << "P0 Veil test: veil_removal_rate=" << veil_removal_rate
            << " plane_fp_rate=" << plane_fp_rate
            << " removed=" << out.veil_removed << std::endl;
  EXPECT_GE(veil_removal_rate, 0.95);
  EXPECT_LE(plane_fp_rate, 0.01);
  EXPECT_EQ(out.veil_removed, (veil_count - veil_kept) + (plane_count - plane_kept));
}

TEST(NoiseFilter, VoxelRorRemovesIsolatedSpecksPreservesThinBoxEdge) {
  std::vector<Point> points;
  // Real thin 3 cm x 12 cm box edge strip (1 cm spacing -> 4 x 13 = 52 points).
  size_t edge_count = 0;
  for (int ix = 0; ix < 4; ++ix) {
    for (int iy = 0; iy < 13; ++iy) {
      points.push_back({Eigen::Vector3d(1.0 + ix * 0.01, -0.06 + iy * 0.01, 0.20), 10., points.size(), 0});
      ++edge_count;
    }
  }
  // 20 isolated 1-point and 2-point noise specks spaced >= 10 cm apart.
  size_t speck_count = 0;
  for (int s = 0; s < 10; ++s) {
    points.push_back({Eigen::Vector3d(0.30 + s * 0.12, 0.60, 0.50), 10., points.size(), 0});
    ++speck_count;
  }
  for (int s = 0; s < 5; ++s) {
    points.push_back({Eigen::Vector3d(0.30 + s * 0.15, -0.60, 0.50), 10., points.size(), 0});
    points.push_back({Eigen::Vector3d(0.305 + s * 0.15, -0.60, 0.50), 10., points.size(), 0});
    speck_count += 2;
  }

  VoxelRorConfig cfg;
  cfg.enabled = true;
  cfg.voxel_size_m = 0.02;
  cfg.min_neighbors = 3;
  const auto out = filter_voxel_ror(points, cfg);

  size_t edge_kept = 0, speck_kept = 0;
  for (const auto& p : out.points) {
    if (p.source_index < edge_count) ++edge_kept;
    else ++speck_kept;
  }
  const double edge_retention = double(edge_kept) / double(edge_count);
  EXPECT_EQ(speck_kept, 0u);
  EXPECT_GE(edge_retention, 0.95);
  EXPECT_EQ(out.ror_removed, speck_count + (edge_count - edge_kept));
}

TEST(NoiseFilter, FullFilterOutPreservesScanTimingAndPayloadBarrier) {
  // Two isolated points spanning [10.0, 10.08] s; ROR removes both, yet raw ScanTiming
  // must still trigger PAYLOAD_PENDING inside FkDeskew::process.
  std::vector<Point> raw{{{.8, 0., 0.}, 10.00, 0, 0}, {{1.5, 0.5, 0.5}, 10.08, 1, 0}};
  Packed cloud(raw);
  auto h = trajectory();
  Admission admission(moving_config());
  const auto admitted = admission.process(cloud.view, 10.2, h);

  VoxelRorConfig ror_cfg;
  ror_cfg.enabled = true;
  ror_cfg.voxel_size_m = 0.02;
  ror_cfg.min_neighbors = 3;
  const auto filtered = filter_voxel_ror(admitted.points, ror_cfg);
  ASSERT_TRUE(filtered.points.empty());
  EXPECT_DOUBLE_EQ(admitted.timing.begin, 10.00);
  EXPECT_DOUBLE_EQ(admitted.timing.end, 10.08);

  FkDeskew deskew(model(), "livox_frame");
  auto pending_mid_scan = [](double t) {
    Payload p;
    if (t >= 10.04 && t <= 10.05) p.mode = 1;
    return p;
  };
  EXPECT_THROW(
      deskew.process(filtered.points, 10.0, admitted.has_timestamps, h, pending_mid_scan, &admitted.timing),
      std::runtime_error);
}

TEST(NoiseFilter, ReleaseLatency20kPoints) {
  auto pts = plane();
  ASSERT_EQ(pts.size(), 20000u);
  VeilFilterConfig veil_cfg;
  veil_cfg.enabled = true;
  VoxelRorConfig ror_cfg;
  ror_cfg.enabled = true;

  std::vector<double> times;
  times.reserve(200);
  for (int run = 0; run < 220; ++run) {
    const auto start = std::chrono::steady_clock::now();
    const auto v = filter_veil_points(pts, veil_cfg);
    const auto r = filter_voxel_ror(v.points, ror_cfg);
    const double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();
    ASSERT_GT(r.points.size(), 19500u);
    if (run >= 20) times.push_back(ms);
  }
  double mean = 0.;
  for (double ms : times) mean += ms / times.size();
  std::sort(times.begin(), times.end());
  std::cout << "P0 NoiseFilter 20k benchmark: warmup=20 samples=200 mean_ms="
            << mean << " p99_ms=" << times[197] << std::endl;
  EXPECT_LE(mean, 2.0);
  EXPECT_LE(times[197], 4.0);
}

namespace {
constexpr double kDeg = 180. / 3.14159265358979323846;
ImuSample imu_at(double stamp, const Eigen::Vector3d& gyro, const Eigen::Vector3d& accel) {
  return {stamp, gyro, accel};
}
void fill_still(ImuTier1& tier1, double t0, double hz, const Eigen::Vector3d& gyro,
    const std::function<Eigen::Vector3d(int)>& accel_at) {
  std::array<double, 6> q{};
  const double dt = 1. / hz;
  const int n = static_cast<int>(std::ceil(1.5 * hz)) + 1;
  for (int i = 0; i < n; ++i) tier1.push_joints(t0 + i * dt, q);
  for (int i = 0; i < n; ++i) tier1.push_imu(imu_at(t0 + i * dt, gyro, accel_at(i)));
}
} // namespace

TEST(ImuTier1, StaticMeanLatchesBiasAndIgnoresOneAccelSpike) {
  Tier1Config cfg;
  cfg.enabled = true;
  ImuTier1 tier1(cfg);
  const double bias_z = -1.13 / kDeg;
  const int spike = 150;
  fill_still(tier1, 10., 200., Eigen::Vector3d(0., 0., bias_z), [&](int i) {
    return i == spike ? Eigen::Vector3d(1., 0., 0.) : Eigen::Vector3d(0., 0., 1.);
  });
  tier1.update_static(Eigen::Vector3d::UnitZ());
  const auto state = tier1.state();
  ASSERT_TRUE(state.bias_ready);
  EXPECT_NEAR(state.gyro_bias.z() * kDeg, -1.13, 1e-9);
  EXPECT_LT(state.gravity_tilt_deg, 1.);
  EXPECT_FALSE(state.gravity_unhealthy);
}

TEST(ImuTier1, MeanGravityAboveOneDegreeIsUnhealthyWithoutDropping) {
  Tier1Config cfg;
  cfg.enabled = true;
  ImuTier1 tier1(cfg);
  fill_still(tier1, 10., 200., Eigen::Vector3d::Zero(), [](int) {
    return Eigen::Vector3d::UnitX();
  });
  tier1.update_static(Eigen::Vector3d::UnitZ());
  const auto state = tier1.state();
  ASSERT_TRUE(state.bias_ready);
  EXPECT_NEAR(state.gravity_tilt_deg, 90., 1e-6);
  EXPECT_TRUE(state.gravity_unhealthy);
  const auto kept = tier1.decide(11.4, 11.425, Eigen::Vector3d::Zero());
  EXPECT_FALSE(kept.drop);
  EXPECT_STREQ(kept.reason, "ok");
}

TEST(ImuTier1, DropsOnlyTheSliceAboveFiveDegPerSec) {
  Tier1Config cfg;
  cfg.enabled = true;
  ImuTier1 tier1(cfg);
  fill_still(tier1, 10., 200., Eigen::Vector3d::Zero(), [](int) {
    return Eigen::Vector3d::UnitZ();
  });
  tier1.update_static(Eigen::Vector3d::UnitZ());
  ASSERT_TRUE(tier1.state().bias_ready);
  int dropped = 0;
  for (int slice = 0; slice < 4; ++slice) {
    const double begin = 12. + slice * 0.025;
    const double rate = (slice == 1 ? 6. : 1.) / kDeg;
    for (int k = 0; k < 5; ++k)
      tier1.push_imu(imu_at(begin + k * 0.005, Eigen::Vector3d(0., 0., rate), Eigen::Vector3d::UnitZ()));
    const auto decision = tier1.decide(begin, begin + 0.025, Eigen::Vector3d::Zero());
    if (slice == 1) {
      EXPECT_TRUE(decision.drop);
      EXPECT_STREQ(decision.reason, "rate");
      EXPECT_GT(decision.residual_deg_s, 5.);
    } else {
      EXPECT_FALSE(decision.drop);
      EXPECT_STREQ(decision.reason, "ok");
    }
    dropped += decision.drop ? 1 : 0;
  }
  EXPECT_EQ(dropped, 1);
}

TEST(ImuTier1, DisabledAndPendingKeepTheSlice) {
  const auto off = ImuTier1().decide(1., 1.025, Eigen::Vector3d(1., 0., 0.));
  EXPECT_FALSE(off.drop);
  EXPECT_STREQ(off.reason, "disabled");
  Tier1Config cfg;
  cfg.enabled = true;
  ImuTier1 pending(cfg);
  pending.push_imu(imu_at(20., Eigen::Vector3d(0., 0., 6. / kDeg), Eigen::Vector3d::UnitZ()));
  pending.push_imu(imu_at(20.005, Eigen::Vector3d(0., 0., 6. / kDeg), Eigen::Vector3d::UnitZ()));
  const auto waiting = pending.decide(20., 20.025, Eigen::Vector3d::Zero());
  EXPECT_FALSE(waiting.drop);
  EXPECT_STREQ(waiting.reason, "bias_pending");
  fill_still(pending, 30., 200., Eigen::Vector3d::Zero(), [](int) {
    return Eigen::Vector3d::UnitZ();
  });
  pending.update_static(Eigen::Vector3d::UnitZ());
  const auto gap = pending.decide(40., 40.025, Eigen::Vector3d::Zero());
  EXPECT_TRUE(gap.drop);
  EXPECT_STREQ(gap.reason, "imu_gap");
}

TEST(ImuTier1, BodyOmegaIsTheSliceRotationRate) {
  Eigen::Matrix3d begin = Eigen::Matrix3d::Identity();
  Eigen::AngleAxisd turn(M_PI / 2., Eigen::Vector3d::UnitZ());
  const auto omega = ImuTier1::body_omega(begin, turn.toRotationMatrix(), 1.);
  EXPECT_NEAR(omega.z(), M_PI / 2., 1e-9);
  EXPECT_NEAR(omega.head<2>().norm(), 0., 1e-9);
}
