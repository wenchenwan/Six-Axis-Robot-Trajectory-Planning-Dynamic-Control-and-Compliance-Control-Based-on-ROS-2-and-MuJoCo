#include <toppra/algorithm/toppra.hpp>
#include <toppra/constraint/linear_joint_acceleration.hpp>
#include <toppra/constraint/linear_joint_velocity.hpp>
#include <toppra/geometric_path.hpp>
#include <toppra/parametrizer/const_accel.hpp>
#include <toppra/solver/seidel.hpp>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
using Clock = std::chrono::steady_clock;
using toppra::Vector;
class AnalyticPath final : public toppra::GeometricPath {
 public:
  Vector b, d, c;
  explicit AnalyticPath(bool curved) : toppra::GeometricPath(6),b(6),d(6),c(6) {
    b << 0,.35,1,0,.65,0; d << 1,.5,-.4,.6,-.3,.4;
    c << .12,-.08,.10,-.05,.06,-.04;
    if (!curved) c.setZero();
  }
  Vector eval_single(double u, int order=0) const override {
    const double w=2*3.14159265358979323846;
    if(order==0) return b+d*u+c*std::sin(w*u);
    if(order==1) return d+c*(w*std::cos(w*u));
    if(order==2) return c*(-w*w*std::sin(w*u));
    return c*(-w*w*w*std::cos(w*u));
  }
  toppra::Bound pathInterval() const override {return {0,1};}
};
volatile double benchmark_sink = 0;
int main(int argc, char**argv) {
  const int runs = argc>1?std::stoi(argv[1]):20;
  const int warmups = argc>2?std::stoi(argv[2]):3;
  Vector vmax=Vector::Constant(6,1.57*.996), amax(6);
  amax << 4,3,5,8,9,10; amax*=.996;
  std::cout << "path,intervals,run,ok,setup_ms,core_ms,total_with_sampling_ms,duration,samples,max_v_ratio,max_a_ratio,max_discrete_jerk_ratio,error\n";
  std::cout << std::setprecision(12);
  for(bool curved : {false,true}) for(int n : {64,256,1000}) {
    auto path = std::make_shared<AnalyticPath>(curved);
    for(int run=-warmups;run<runs;++run) {
      bool ok=false; std::string error; double duration=0,rv=0,ra=0,rj=0;int samples=0;
      auto t0=Clock::now();
      toppra::LinearConstraintPtr v=std::make_shared<toppra::constraint::LinearJointVelocity>(-vmax,vmax);
      toppra::LinearConstraintPtr a=std::make_shared<toppra::constraint::LinearJointAcceleration>(-amax,amax);
      a->discretizationType(toppra::DiscretizationType::Interpolation);
      toppra::algorithm::TOPPRA algo({v,a},path);
      algo.setGridpoints(Vector::LinSpaced(n+1,0,1));
      algo.solver(std::make_shared<toppra::solver::Seidel>());
      auto t1=Clock::now();
      auto rc=algo.computePathParametrization(0,0);
      auto t2=Clock::now();
      ok=(rc==toppra::ReturnCode::OK);
      if(ok) {
        auto& pd=algo.getParameterizationData();
        toppra::parametrizer::ConstAccel output(path,pd.gridpoints,pd.parametrization);
        ok=output.validate();
        if(ok) {
          duration=output.getTimes().tail(1)[0];
          samples=std::max(2,static_cast<int>(std::ceil(duration*1000)))+1;
          Vector times(samples);
          for(int k=0;k<samples;++k) times[k]=std::min(k*.001,duration);
          auto q=output.eval(times,0),dq=output.eval(times,1),ddq=output.eval(times,2);
          for(int k=0;k<samples;++k) {
            rv=std::max(rv,(dq[k].cwiseAbs().array()/vmax.array()).maxCoeff());
            ra=std::max(ra,(ddq[k].cwiseAbs().array()/amax.array()).maxCoeff());
            if(k>0) { const double step=times[k]-times[k-1]; if(step>1e-12)rj=std::max(rj,((ddq[k]-ddq[k-1]).cwiseAbs()/(200.0*step)).maxCoeff()); }
            if(!q[k].allFinite() || !dq[k].allFinite() || !ddq[k].allFinite())ok=false;
            benchmark_sink+=q[k][0]+dq[k][0]+ddq[k][0];
          }
        }
      } else error=algo.getErrorMessage();
      auto t3=Clock::now();
      auto ms=[](auto x,auto y){return std::chrono::duration<double,std::milli>(y-x).count();};
      if(run>=0) std::cout<<(curved?"curved":"linear")<<','<<n<<','<<run<<','<<ok<<','<<ms(t0,t1)<<','<<ms(t1,t2)<<','<<ms(t0,t3)<<','<<duration<<','<<samples<<','<<rv<<','<<ra<<','<<rj<<','<<error<<'\n';
    }
  }
}
