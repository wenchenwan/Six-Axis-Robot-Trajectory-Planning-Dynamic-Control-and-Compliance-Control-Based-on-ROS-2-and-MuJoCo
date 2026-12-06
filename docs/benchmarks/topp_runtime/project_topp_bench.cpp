#include "lite6_studio_planner/topp_jerk_solver.hpp"
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

using namespace lite6_studio_planner;
class AnalyticPath final : public JointPath {
 public:
  explicit AnalyticPath(bool curved) : curved_(curved) {}
  void eval(double u, Vec6& q, Vec6& q1, Vec6& q2, Vec6& q3) const override {
    const double pi = 3.14159265358979323846;
    const double w = 2.0 * pi;
    const double b[6] = {0, .35, 1, 0, .65, 0};
    const double d[6] = {1, .5, -.4, .6, -.3, .4};
    const double amps[6] = {.12, -.08, .10, -.05, .06, -.04};
    for (int k = 0; k < 6; ++k) {
      const double c = curved_ ? amps[k] : 0.0;
      q[k] = b[k] + d[k]*u + c*std::sin(w*u);
      q1[k] = d[k] + c*w*std::cos(w*u);
      q2[k] = -c*w*w*std::sin(w*u);
      q3[k] = -c*w*w*w*std::cos(w*u);
    }
  }
 private:
  bool curved_;
};
int main(int argc, char** argv) {
  const int reps = argc > 1 ? std::stoi(argv[1]) : 3;
  const int warmup = argc > 2 ? std::stoi(argv[2]) : 0;
  const std::string only = argc > 3 ? argv[3] : "all";
  std::array<lite6_kinematics::JointLimit,6> limits;
  const double acc[6] = {8,6,10,16,18,20};
  const double posmin[6] = {-6.28319,-2.617994,0,-6.28319,-1.62316,-6.28319};
  const double posmax[6] = {6.28319,2.617994,4.97419,6.28319,1.62316,6.28319};
  for (int k=0;k<6;++k) {
    limits[k].min_pos=posmin[k]; limits[k].max_pos=posmax[k];
    limits[k].max_vel=3.14; limits[k].max_acc=acc[k]; limits[k].max_jerk=200;
  }
  lite6_kinematics::CartesianLimit cart;
  cart.max_trans_vel=1; cart.max_trans_acc=3; cart.max_rot_vel=2.5; cart.max_rot_acc=5;
  SourceLocation loc;
  std::cout << "fixture\tphase\trun\tok\twarnings\tms\tduration_sec\tsamples\tdetail\n";
  std::cout << std::setprecision(10);
  for (const std::string fixture : {"linear","curved"}) {
    if (only != "all" && only != fixture) continue;
    AnalyticPath path(fixture=="curved");
    for (int r=-warmup;r<reps;++r) {
      SampledTrajectory1kHz trajectory;
      std::string error;
      std::vector<std::string> warnings;
      const auto start=std::chrono::steady_clock::now();
      const bool ok=TOPPJerkSolver::solve(path,nullptr,limits,cart,.5,.5,1.0,loc,trajectory,error,&warnings);
      const auto end=std::chrono::steady_clock::now();
      const double ms=std::chrono::duration<double,std::milli>(end-start).count();
      std::string detail=ok ? "" : error;
      for(const auto& warning:warnings) { if(!detail.empty())detail+=" | "; detail+=warning; }
      for(char& c:detail) if(c=='\t'||c=='\n'||c=='\r')c=' ';
      std::cout << fixture << '\t' << (r<0?"warmup":"measured") << '\t' << r << '\t' << ok << '\t' << warnings.size() << '\t' << ms << '\t' << trajectory.duration_sec << '\t' << trajectory.samples.size() << '\t' << detail << std::endl;
    }
  }
}
