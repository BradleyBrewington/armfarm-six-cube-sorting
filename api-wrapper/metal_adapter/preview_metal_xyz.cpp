// Offline only: instantiates the vendor kinematics solver, never a CAN manager.
// Usage: preview-metal-xyz URDF q1..q6 [x y z roll pitch yaw]
// Joint angles and RPY in radians; XYZ in metres, base_link -> Link6.
#include "kinodynamic/kdl_solver.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using A = std::array<double, 6>;
using Clock = std::chrono::steady_clock;
constexpr A kMinDeg = {-160,-180,0,-123,-85,-145};
constexpr A kMaxDeg = {160,0,180,81,85,145};
double number(const char* s) {
  size_t n; double v=std::stod(s,&n);
  if(s[n] || !std::isfinite(v)) throw std::runtime_error("Nonfinite/invalid number");
  return v;
}
bool limits(const A& q) {
  for(int i=0;i<6;i++) if(!std::isfinite(q[i]) || q[i]*180/M_PI<kMinDeg[i]-1e-7 || q[i]*180/M_PI>kMaxDeg[i]+1e-7) return false;
  return true;
}
void print(const char* label,const A& a) {
  std::cout<<label<<" [";
  for(int i=0;i<6;i++)std::cout<<(i?", ":"")<<a[i];
  std::cout<<"]\n";
}
KDL::Frame frame(const A& p) {
  return KDL::Frame(KDL::Rotation::RPY(p[3],p[4],p[5]), KDL::Vector(p[0],p[1],p[2]));
}
bool quality_ik(const char* urdf, const A& seed, const A& target, A& result) {
  KDL::Tree tree;
  KDL::Chain chain;
  if(!kdl_parser::treeFromFile(urdf, tree) ||
     !tree.getChain("base_link", "Link6", chain) || chain.getNrOfJoints()!=6) {
    throw std::runtime_error("Cannot load the six-joint SDK chain");
  }
  KDL::JntArray lo(6), hi(6), initial(6), solved(6);
  for (int i=0;i<6;i++) {
    lo(i)=kMinDeg[i]*M_PI/180;
    hi(i)=kMaxDeg[i]*M_PI/180;
    initial(i)=seed[i];
  }
  TRAC_IK::TRAC_IK ik(chain, lo, hi, .25, 1e-7, TRAC_IK::Distance);
  if(ik.CartToJnt(initial, frame(target), solved) < 0) return false;
  for(int i=0;i<6;i++) result[i]=solved(i);
  return true;
}

void bench_dynamics(makermods::metal::KdlSolver& solver, const A& initial) {
  constexpr int runs = 10000;
  std::vector<double> q(initial.begin(),initial.end()), dq(6,.1), torque, samples;
  samples.reserve(runs);
  const auto cpu_start=std::clock();
  for(int i=0;i<runs;i++) {
    q[1]=initial[1]+.02*std::sin(i*.01);
    const auto start=Clock::now();
    if(!solver.FeedforwardTorqueCompensation(q,dq,torque) ||
       torque.size()!=6 || !std::all_of(torque.begin(),torque.end(),[](double v){return std::isfinite(v);})) {
      throw std::runtime_error("Invalid full feedforward result");
    }
    samples.push_back(std::chrono::duration<double,std::micro>(Clock::now()-start).count());
  }
  std::sort(samples.begin(),samples.end());
  std::cout<<"dynamics_samples "<<runs<<" median_us "<<samples[runs/2]
           <<" p95_us "<<samples[runs*95/100]<<" max_us "<<samples.back()
           <<" cpu_ms "<<1000.*(std::clock()-cpu_start)/CLOCKS_PER_SEC<<"\n";
}
int main(int argc,char** argv) { try {
  const bool dynamics=argc==9 && std::string(argv[8])=="--bench-dynamics";
  const bool fast=argc==15 && std::string(argv[14])=="--fast";
  if(argc!=8 && argc!=14 && !dynamics && !fast)
    throw std::runtime_error("Usage: preview-metal-xyz URDF q1..q6 [--bench-dynamics | x y z roll pitch yaw [--fast]]");
  A q{}, pose{}, target{}, result{}, check{};
  for(int i=0;i<6;i++)q[i]=number(argv[i+2]);
  if(!limits(q))throw std::runtime_error("Seed outside SDK command limits");
  makermods::metal::KdlSolver solver(argv[1],1);
  if(!solver.Init() || !solver.FkSolver(q,pose))throw std::runtime_error("FK/init failed");
  std::cout<<std::setprecision(12);print("seed_Link6_pose_m_rad",pose);
  if(dynamics){bench_dynamics(solver,q);return 0;}
  if(argc==8)return 0;
  for(int i=0;i<6;i++)target[i]=number(argv[i+8]);
  const auto started=Clock::now();
  const bool solved=fast ? solver.IkSolverWithTracIK(target,q,result) : quality_ik(argv[1],q,target,result);
  if(!solved)throw std::runtime_error("No IK solution within solver timeout");
  if(!limits(result))throw std::runtime_error("IK rejected: outside SDK command limits (would be clamped)");
  if(!solver.FkSolver(result,check))throw std::runtime_error("Verification FK failed");
  // GetRPY -> RPY loses orientation precision at pitch +/-pi/2. Downward
  // gripper poses land exactly there; verify the full FK frame instead.
  KDL::Tree verification_tree;
  KDL::Chain verification_chain;
  if(!kdl_parser::treeFromFile(argv[1], verification_tree) ||
     !verification_tree.getChain("base_link", "Link6", verification_chain) ||
     verification_chain.getNrOfJoints()!=6)
    throw std::runtime_error("Cannot load verification chain");
  KDL::ChainFkSolverPos_recursive verification_fk(verification_chain);
  KDL::JntArray verification_q(6);
  for(int i=0;i<6;i++) verification_q(i)=result[i];
  KDL::Frame verified_frame;
  if(verification_fk.JntToCart(verification_q,verified_frame)<0)
    throw std::runtime_error("Verification FK failed");
  auto error=KDL::diff(verified_frame,frame(target));
  if(error.vel.Norm()>(fast ? .0001 : .00001) || error.rot.Norm()>(fast ? .001 : .00001))
    throw std::runtime_error("IK residual exceeds verification tolerance");
  std::cout<<"ik_ms "<<std::chrono::duration<double,std::milli>(Clock::now()-started).count()
           <<" position_residual_m "<<error.vel.Norm()<<" angular_residual_rad "<<error.rot.Norm()<<"\n";
  print("solution_joint_rad",result);print("verified_Link6_pose_m_rad",check);
  A delta{};for(int i=0;i<6;i++)delta[i]=(result[i]-q[i])*180/M_PI;
  print("joint_change_deg",delta);
  std::cout<<"OFFLINE ONLY: endpoint kinematics checked; path/collisions/tool offset NOT checked.\n";
  return 0;
}catch(const std::exception& e){std::cerr<<"REJECTED: "<<e.what()<<"\n";return 2;}}
