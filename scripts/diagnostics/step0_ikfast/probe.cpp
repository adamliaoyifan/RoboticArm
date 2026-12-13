// Diagnostic only: actual MoveIt FK, unmodified historical IKFast source.
#include <moveit/robot_state/robot_state.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <Eigen/Geometry>
#include <ikfast.h>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <array>
#include <cmath>
void ComputeFk(const double*,double*,double*);
bool ComputeIk(const double*,const double*,const double*,ikfast::IkSolutionListBase<double>&);
std::string read(const char* p){std::ifstream f(p);if(!f)throw std::runtime_error("missing input");return {std::istreambuf_iterator<char>(f),{}};}
int main(int argc,char** argv){
 try {
  if(argc!=5)throw std::runtime_error("URDF SRDF samples.tsv output.tsv required");
  auto urdf=urdf::parseURDF(read(argv[1]));auto srdf=std::make_shared<srdf::Model>();
  if(!urdf || !srdf->initString(*urdf,read(argv[2])))throw std::runtime_error("model invalid");
  auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);
  auto group=model->getJointModelGroup("elfin_arm");
  if(!group || group->getVariableCount()!=6)throw std::runtime_error("joint order invalid");
  for(int j=0;j<6;++j)if(group->getVariableNames()[j]!="elfin_joint"+std::to_string(j+1))throw std::runtime_error("joint name invalid");
  moveit::core::RobotState state(model);state.setToDefaultValues();
  std::ifstream in(argv[3]);std::ofstream out(argv[4]);out<<std::setprecision(17);
  std::string id;std::array<double,6> q{};
  while(in>>id){
   for(auto& v:q)if(!(in>>v))throw std::runtime_error("sample invalid");
   state.setJointGroupPositions(group,q.data());state.update();
   Eigen::Isometry3d target=state.getGlobalLinkTransform("elfin_base_link").inverse()*state.getGlobalLinkTransform("suction_contact_frame");
   double p[3],r[9],tp[3],tr[9];ComputeFk(q.data(),p,r);
   Eigen::Matrix3d rotation;for(int i=0;i<3;++i){tp[i]=target.translation()[i];for(int j=0;j<3;++j){rotation(i,j)=r[3*i+j];tr[3*i+j]=target.rotation()(i,j);}}
   double pe=(Eigen::Vector3d(p[0],p[1],p[2])-target.translation()).norm();
   double re=Eigen::AngleAxisd(rotation.transpose()*target.rotation()).angle();
   ikfast::IkSolutionList<double> solutions;ComputeIk(tp,tr,nullptr,solutions);
   size_t accepted=0;double branch_error=1e100,maxpe=0,maxre=0;
   for(size_t k=0;k<solutions.GetNumSolutions();++k){
    const auto& s=solutions.GetSolution(k);std::vector<double> free(s.GetFree().size());std::array<double,6> solved;
    s.GetSolution(solved.data(),free.data());
    // Recover the winding nearest this positive-control branch, then bounds-check.
    for(int j=0;j<6;++j)solved[j]+=2*M_PI*std::round((q[j]-solved[j])/(2*M_PI));
    state.setJointGroupPositions(group,solved.data());
    if(!state.satisfiesBounds(group,0.))continue;
    ++accepted;state.update();
    auto recovered=state.getGlobalLinkTransform("elfin_base_link").inverse()*state.getGlobalLinkTransform("suction_contact_frame");
    maxpe=std::max(maxpe,(recovered.translation()-target.translation()).norm());
    maxre=std::max(maxre,Eigen::AngleAxisd(recovered.rotation().transpose()*target.rotation()).angle());
    double e=0;for(int j=0;j<6;++j)e=std::max(e,std::abs(solved[j]-q[j]));branch_error=std::min(branch_error,e);
   }
   out<<id<<'\t'<<pe<<'\t'<<re<<'\t'<<solutions.GetNumSolutions()<<'\t'<<accepted<<'\t'<<branch_error<<'\t'<<maxpe<<'\t'<<maxre<<'\n';
  }
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
