#include "luggage_decision_core/route.hpp"
#include <unsupported/Eigen/Polynomials>
#include <algorithm>
#include <iostream>
#include <fstream>
#include <sstream>

namespace core=luggage_decision_core;
using Leg=luggage_msgs::msg::RouteLegV2;
using Point=trajectory_msgs::msg::JointTrajectoryPoint;
void require(bool value,const char* reason) {if (!value) throw std::runtime_error(reason);}
void check_route_encoding(const Leg& leg) {
  luggage_msgs::srv::ValidateRouteV2::Request request;
  request.request_id="prefix";
  request.legs={leg};
  request.legs.front().spatial_check_link="suction_contact_frame";
  const auto raw=core::serialize_route(request);
  const auto last=request.legs.front().spatial_check_link+'\0';
  require(raw.size()>=last.size() && raw.compare(raw.size()-last.size(),last.size(),last)==0,
          "draft ends at the last serialized field");
  // Four encapsulation bytes, four length bytes and "prefix" including its NUL
  // leave one alignment byte before the next string.
  require(raw.at(15)=='\0',"zero CDR alignment padding");
  auto legacy=raw;
  legacy[15]='\xa5';
  legacy.append(24,'\xbf');
  const auto restored=core::deserialize_route(legacy);
  require(restored==request && core::serialize_route(restored)==raw,"legacy padded draft roundtrip");
  for (int i=0;i<4;++i) {
    const auto again=core::serialize_route(request);
    require(again==raw && core::deserialize_route(again)==request,"repeatable local draft bytes");
  }
  auto changed=request;
  changed.legs.front().sample_positions_flat.at(0)+=.125;
  const auto moved=core::serialize_route(changed);
  require(moved!=raw && core::deserialize_route(moved)==changed,"sample change retained");
  changed=request;
  changed.legs.front().spatial_check_link.clear();
  const auto shorter=core::serialize_route(changed);
  require(shorter!=raw && core::deserialize_route(shorter)==changed,"final field change retained");
}
std::int64_t ns(const Point& point) {
  return std::int64_t(point.time_from_start.sec)*1000000000+point.time_from_start.nanosec;
}
using Polynomial=std::vector<double>;
double value(const Polynomial& coefficients,double u) {
  double result=0.;
  for (auto i=coefficients.rbegin();i!=coefficients.rend();++i) result=result*u+*i;
  return result;
}
Polynomial derivative(const Polynomial& coefficients) {
  Polynomial result;
  for (std::size_t i=1;i<coefficients.size();++i) result.push_back(i*coefficients[i]);
  return result;
}
double extremum(const Polynomial& coefficients) {
  double maximum=std::max(std::abs(value(coefficients,0.)),std::abs(value(coefficients,1.)));
  auto stationary=derivative(coefficients);
  while (!stationary.empty() && stationary.back()==0.) stationary.pop_back();
  if (stationary.size()==2) {
    const double u=-stationary[0]/stationary[1];
    if (u>0. && u<1.) maximum=std::max(maximum,std::abs(value(coefficients,u)));
  } else if (stationary.size()>2) {
    Eigen::VectorXd polynomial(stationary.size());
    for (std::size_t i=0;i<stationary.size();++i) polynomial[i]=stationary[i];
    Eigen::PolynomialSolver<double,Eigen::Dynamic> solver(polynomial);
    for (const auto& root : solver.roots())
      if (std::abs(root.imag())<1e-9 && root.real()>0. && root.real()<1.)
        maximum=std::max(maximum,std::abs(value(coefficients,root.real())));
  }
  return maximum;
}
Polynomial coefficients(const Point& a,const Point& b,std::size_t j) {
  const double h=double(ns(b)-ns(a))*1e-9,d=b.positions[j]-a.positions[j];
  const double v=a.velocities[j]*h,w=b.velocities[j]*h;
  const double x=a.accelerations[j]*h*h,y=b.accelerations[j]*h*h;
  return {a.positions[j],v,x/2.,10*d-6*v-4*w-1.5*x+.5*y,
      -15*d+8*v+7*w+1.5*x-y,6*d-3*v-3*w-.5*x+.5*y};
}
// Independent power-basis evaluation of the validator's Hermite dialect.
double position(const Point& a,const Point& b,std::size_t j,double u) {
  return value(coefficients(a,b,j),u);
}
void check(const Leg& leg,const core::MotionPath& path,core::TimingLimits limits={}) {
  const auto& points=leg.knots.points;
  require(points.size()>=2 && ns(points.front())==0,"timing endpoint contract");
  require(points.front().positions==std::vector<double>(path.knots.front().begin(),path.knots.front().end()),"exact raw start");
  require(points.back().positions==std::vector<double>(path.knots.back().begin(),path.knots.back().end()),"exact raw end");
  require(leg.n_samples==leg.sample_times_ns.size() && leg.sample_positions_flat.size()==6*leg.n_samples,"sample shape");
  require(leg.sample_times_ns.front()==0. && leg.sample_times_ns.back()==ns(points.back()),"complete sample coverage");
  for (const auto* endpoint : {&points.front(),&points.back()})
    require(endpoint->velocities==std::vector<double>(6,0.) && endpoint->accelerations==std::vector<double>(6,0.),"stop at leg endpoints");
  for (std::size_t i=1;i<points.size();++i) {
    const auto& a=points[i-1];const auto& b=points[i];
    require(ns(b)>ns(a),"strict knot times");
    for (std::size_t j=0;j<6;++j) {
      const double h=double(ns(b)-ns(a))*1e-9;
      auto velocity=derivative(coefficients(a,b,j));for (double& v : velocity) v/=h;
      auto acceleration=derivative(velocity);for (double& v : acceleration) v/=h;
      require(extremum(velocity)<=limits.velocity*(1.+1e-9) && extremum(acceleration)<=limits.acceleration*(1.+1e-9),"independent continuous derivative extrema");
    }
  }
  std::size_t interval=0;
  for (std::size_t sample=0;sample<leg.n_samples;++sample) {
    const double t=leg.sample_times_ns[sample];
    if (sample) require(t>leg.sample_times_ns[sample-1] && t-leg.sample_times_ns[sample-1]<=10000000.,"actual <=10 ms spacing");
    while (interval+2<points.size() && t>ns(points[interval+1])) ++interval;
    const auto& a=points[interval];const auto& b=points[interval+1];
    const double u=(t-ns(a))/double(ns(b)-ns(a));
    double projection=0.,length_squared=0.;
    for (std::size_t j=0;j<6;++j) {
      const double chord=b.positions[j]-a.positions[j];
      projection+=(leg.sample_positions_flat[6*sample+j]-a.positions[j])*chord;
      length_squared+=chord*chord;
    }
    const double chord_fraction=length_squared>0.?std::clamp(projection/length_squared,0.,1.):0.;
    for (std::size_t j=0;j<6;++j) {
      const double q=leg.sample_positions_flat[6*sample+j];
      require(std::abs(q-position(a,b,j,u))<1e-10,"sample follows actual Hermite curve");
      require(q>=std::min(a.positions[j],b.positions[j])-1e-12 &&
              q<=std::max(a.positions[j],b.positions[j])+1e-12,"shape-preserving interval");
      require(std::abs(q-a.positions[j]-chord_fraction*(b.positions[j]-a.positions[j]))<=.001+1e-12,
              "bounded geometric departure from raw chord");
    }
  }
  for (const auto& point : points) {
    const auto count=std::count(leg.sample_times_ns.begin(),leg.sample_times_ns.end(),double(ns(point)));
    require(count==1,"every original timed knot sampled exactly once");
  }
}
int main(int argc,char** argv) {
  try {
    core::MotionPath smooth;
    core::MotionPath opening;
    for (double x : {0., .1, .2}) {
      core::Joints q{};
      q[0]=x;
      opening.knots.push_back(q);
    }
    require(core::time_parameterize(opening,3).knots.points.size()==2,
            "unconstrained chord simplified");
    opening.opening_knot=1;
    const auto preserved=core::time_parameterize(opening,3);
    require(preserved.knots.points.size()==3 && preserved.knots.points[1].positions[0]==.1,
            "opening witness must remain a controller knot");
    check(preserved,opening);
    double old_duration=0.;
    for (std::size_t i=0;i<=40;++i) {
      core::Joints q{};q[0]=.015*i;q[1]=.002*i+.03*std::sin(.13*i);q[3]=4.2+.007*i;
      if (i) {
        double delta=0.;for (std::size_t j=0;j<6;++j) delta=std::max(delta,std::abs(q[j]-smooth.knots.back()[j]));
        old_duration+=std::max({.01,1.875*delta/.3,std::sqrt(5.774*delta/.5)});
      }
      smooth.knots.push_back(q);
    }
    const auto leg=core::time_parameterize(smooth,0);check(leg,smooth);
    const core::TimingLimits live{.25,.314};
    check(core::time_parameterize(smooth,0,{},live),smooth,live);
    bool rejected=false;
    try {core::time_parameterize(smooth,0,{},{.3,0.});}
    catch (const std::invalid_argument&) {rejected=true;}
    require(rejected,"nonpositive acceleration must fail");
    bool continuous=false;
    for (std::size_t i=1;i+1<leg.knots.points.size();++i)
      for (double v : leg.knots.points[i].velocities) continuous=continuous || v!=0.;
    require(continuous,"interior velocity must survive dense path timing");
    require(double(ns(leg.knots.points.back()))*1e-9<old_duration*.5,"dense path duration reduction");
    for (std::size_t variant=0;variant<12;++variant) {
      core::MotionPath path;
      for (std::size_t i=0;i<18;++i) {
        core::Joints q{};
        for (std::size_t j=0;j<6;++j)
          q[j]=.11*std::sin((i+variant)*(.12+.05*j))+.003*i*(j+1);
        path.knots.push_back(q);
      }
      check(core::time_parameterize(path,variant%6),path);
    }
    core::MotionPath sharp;
    for (const auto& xy : std::array<std::array<double,2>,7>{{{0.,0.},{1.,.05},{1.1,1.1},
         {1.8,1.2},{2.4,.1},{3.1,.7},{3.2,1.7}}}) {
      core::Joints q{};q[0]=xy[0];q[1]=xy[1];q[3]=4.2+.3*xy[0];sharp.knots.push_back(q);
    }
    check(core::time_parameterize(sharp,3),sharp);
    core::Joints winding{};winding[5]=2.*core::pi;
    core::MotionPath raw;raw.knots={core::Joints{},winding,core::Joints{}};
    const auto raw_leg=core::time_parameterize(raw,0);check(raw_leg,raw);
    require(std::any_of(raw_leg.knots.points.begin(),raw_leg.knots.points.end(),
        [&](const Point& p){return p.positions[5]==2.*core::pi;}),"raw 2pi excursion retained");
    core::MotionPath stationary;stationary.knots={core::Joints{}};
    const auto still=core::time_parameterize(stationary,3);check(still,stationary);
    check_route_encoding(still);
    for (double degrees : {9.9,10.,10.1}) {
      const auto proof=core::prove_timed_leg_tilt(still,core::Pose::Identity(),[=](const core::Joints&) {
        core::Pose pose=core::Pose::Identity();
        pose.linear()=Eigen::AngleAxisd(degrees*core::pi/180.,core::Vector3::UnitX()).toRotationMatrix();return pose;
      },[]{return true;});
      require(proof.certified==(degrees<=10.),"actual polynomial threshold");
    }
    auto excursion=still;
    excursion.knots.points.back().time_from_start.sec=1;
    excursion.knots.points.back().time_from_start.nanosec=0;
    excursion.knots.points.front().velocities[0]=1.6;
    excursion.knots.points.back().velocities[0]=-1.6;
    auto fk=[](const core::Joints& q) {
      core::Pose pose=core::Pose::Identity();
      pose.linear()=Eigen::AngleAxisd(q[0],core::Vector3::UnitX()).toRotationMatrix();return pose;
    };
    require(core::prove_tilt_interval(core::Joints{},core::Joints{},core::Pose::Identity(),fk,[]{return true;}).certified,
        "linear endpoint proof misses polynomial excursion control");
    const auto failed=core::prove_timed_leg_tilt(excursion,core::Pose::Identity(),fk,[]{return true;});
    require(!failed.certified && failed.maximum_observed_rad>10.*core::pi/180.,"actual polynomial interior tilt rejected");
    core::Pose binding=core::Pose::Identity();
    binding.linear()=Eigen::AngleAxisd(.7,core::Vector3::UnitX()).toRotationMatrix();
    require(core::prove_timed_leg_tilt(still,binding,[&](const core::Joints&){return binding;},[]{return true;}).certified,
        "actual curve box normal uses inverse binding");
    require(!core::prove_timed_leg_tilt(still,binding,fk,[]{return false;}).certified,"tilt deadline fails closed");
    bool interrupted=false;
    try {core::time_parameterize(smooth,0,[]{return false;});}
    catch (const std::runtime_error& error) {interrupted=std::string(error.what())=="ROUTE_DEADLINE";}
    require(interrupted,"timing shares search deadline");
    if (argc==2) {
      std::ifstream input(argv[1],std::ios::binary);std::ostringstream bytes;bytes<<input.rdbuf();
      require(input.good(),"archived witness readable");
      const auto raw=bytes.str();const auto request=core::deserialize_route(raw);
      require(request.legs.size()==6,"archived six-leg witness");
      for (std::size_t i=0;i<request.legs.size();++i) {
        core::MotionPath path;
        for (const auto& point : request.legs[i].knots.points) {
          require(point.positions.size()==6,"archived raw joint count");
          core::Joints q;std::copy_n(point.positions.begin(),6,q.begin());path.knots.push_back(q);
        }
        check(core::time_parameterize(path,i),path);
      }
      std::cout<<"{\"archived_geometry_control\":true,\"request_sha256\":\""<<core::sha256(raw)<<"\"}"<<std::endl;
    }
    std::cout<<"{\"pass\":true,\"controls\":[\"independent_extrema\",\"raw_2pi\",\"10ms\",\"actual_polynomial_tilt\"],"
        <<"\"dense_old_duration_s\":"<<old_duration<<",\"dense_new_duration_s\":"<<double(ns(leg.knots.points.back()))*1e-9
        <<",\"dense_new_samples\":"<<leg.n_samples<<"}"<<std::endl;
    return 0;
  } catch (const std::exception& error) {std::cerr<<error.what()<<std::endl;return 1;}
}
