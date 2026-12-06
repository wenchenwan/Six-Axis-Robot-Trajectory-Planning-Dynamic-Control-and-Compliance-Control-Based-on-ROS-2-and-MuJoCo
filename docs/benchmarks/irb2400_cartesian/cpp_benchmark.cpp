#include "lite6_studio_planner/topp_jerk_solver.hpp"
#include <toppra/algorithm/toppra.hpp>
#include <toppra/constraint/linear_joint_acceleration.hpp>
#include <toppra/constraint/linear_joint_velocity.hpp>
#include <toppra/parametrizer/const_accel.hpp>
#include <toppra/solver/seidel.hpp>
#include <boost/property_tree/json_parser.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>

namespace fs = std::filesystem;
namespace lp = lite6_studio_planner;
using Clock = std::chrono::steady_clock;
constexpr double kMargin = .996;
constexpr double kPi = 3.14159265358979323846;
double milliseconds(Clock::time_point a, Clock::time_point b) {
  return std::chrono::duration<double, std::milli>(b-a).count();
}

struct Timing {
  std::vector<double> u, v, a, dt, t, j;
  void rebuild() {
    t.assign(u.size(),0);
    for (size_t i=0;i<dt.size();++i) t[i+1]=t[i]+dt[i];
  }
  void eval(double time, double& progress, double& speed, double& acc, double& jerk,
            bool project) const {
    if (project && (time<=0 || time>=t.back())) {
      progress=time<=0?0:1; speed=acc=jerk=0; return;
    }
    auto it=std::upper_bound(t.begin()+1,t.end()-1,time);
    size_t i=std::min(static_cast<size_t>(it-t.begin()-1),dt.size()-1);
    double d=std::clamp(time-t[i],0.,dt[i]);
    jerk=j[i]; acc=a[i]+jerk*d;
    speed=std::max(0.,v[i]+a[i]*d+.5*jerk*d*d);
    progress=std::clamp(u[i]+v[i]*d+.5*a[i]*d*d+jerk*d*d*d/6.,u[i],u[i+1]);
  }
};

// Called only by the optional, separately built observational source copy.
// The production benchmark links the repository source without this call.
namespace irb2400_bench {
Timing captured;
void capture_timing(const std::vector<double>& u,const std::vector<double>& v,
                    const std::vector<double>& a,const std::vector<double>& dt) {
  captured.u=u; captured.v=v; captured.a=a; captured.dt=dt;
  captured.j.resize(dt.size());
  for(size_t i=0;i<dt.size();++i) captured.j[i]=(a[i+1]-a[i])/dt[i];
  captured.rebuild();
}
}

struct Table {
  std::map<std::string,size_t> columns;
  std::vector<std::vector<double>> rows;
  explicit Table(const fs::path& path) {
    std::ifstream in(path); if(!in)throw std::runtime_error("Cannot read "+path.string());
    std::string line,item; std::getline(in,line); std::stringstream header(line);
    size_t index=0;
    while(std::getline(header,item,',')) { if(!item.empty()&&item.back()=='\r')item.pop_back(); columns[item]=index++; }
    while(std::getline(in,line)) {
      if(line.empty())continue;
      std::stringstream stream(line); std::vector<double> row;
      while(std::getline(stream,item,',')) { double x=std::stod(item); if(!std::isfinite(x))throw std::runtime_error("Nonfinite CSV input");row.push_back(x); }
      if(row.size()!=columns.size())throw std::runtime_error("CSV column count mismatch");
      rows.push_back(std::move(row));
    }
    if(rows.size()<2)throw std::runtime_error("Need at least two path knots");
  }
  double get(const std::vector<double>& row,const std::string& key) const {
    return row.at(columns.at(key));
  }
};

void load_spline(const fs::path& file,const std::string& prefix,int dims,lp::C3JointSpline& spline) {
  Table table(file); std::vector<double> u;
  std::vector<lp::Vec6> q,m1,m2,m3;
  for(const auto& row:table.rows) {
    double x=table.get(row,"u");
    if(!u.empty()&&x<=u.back())throw std::runtime_error("Path u must increase strictly");
    u.push_back(x);
    lp::Vec6 values[4]={lp::Vec6::Zero(),lp::Vec6::Zero(),lp::Vec6::Zero(),lp::Vec6::Zero()};
    const std::string suffix[4]={"","u","uu","uuu"};
    for(int order=0;order<4;++order)for(int k=0;k<dims;++k)
      values[order][k]=table.get(row,prefix+suffix[order]+std::to_string(k));
    q.push_back(values[0]);m1.push_back(values[1]);m2.push_back(values[2]);m3.push_back(values[3]);
  }
  if(std::abs(u.front())>1e-12||std::abs(u.back()-1)>1e-12)throw std::runtime_error("Expected u endpoints 0 and 1");
  spline.build_hermite(q,m1,m2,m3,u);
}

struct Limits {
  std::array<lite6_kinematics::JointLimit,6> joint;
  lite6_kinematics::CartesianLimit cart;
  double vs=1,as=1,js=1;
  explicit Limits(const fs::path& file) {
    boost::property_tree::ptree tree;boost::property_tree::read_json(file.string(),tree);
    auto array=[&](const std::string& key) {
      std::vector<double> result;for(const auto& value:tree.get_child(key))result.push_back(value.second.get_value<double>());
      if(result.size()!=6)throw std::runtime_error(key+" must contain six values");return result;
    };
    auto lo=array("joint.min_position"),hi=array("joint.max_position"),v=array("joint.max_velocity"),a=array("joint.max_acceleration"),j=array("joint.max_jerk");
    for(int k=0;k<6;++k) {
      joint[k].min_pos=lo[k];joint[k].max_pos=hi[k];joint[k].max_vel=v[k];joint[k].max_acc=a[k];joint[k].max_jerk=j[k];
      if(!(v[k]>0&&a[k]>0&&j[k]>0&&lo[k]<hi[k]))throw std::runtime_error("Invalid joint limits");
    }
    cart.max_trans_vel=tree.get<double>("cartesian.max_trans_vel");
    cart.max_trans_acc=tree.get<double>("cartesian.max_trans_acc");
    cart.max_rot_vel=tree.get<double>("cartesian.max_rot_vel");
    cart.max_rot_acc=tree.get<double>("cartesian.max_rot_acc");
    vs=tree.get<double>("scales.velocity",1);as=tree.get<double>("scales.acceleration",1);js=tree.get<double>("scales.jerk",1);
    if(!(vs>0&&as>0&&js>0&&cart.max_trans_vel>0&&cart.max_trans_acc>0&&cart.max_rot_vel>0&&cart.max_rot_acc>0))throw std::runtime_error("Nonpositive motion limits");
  }
};

class CartesianData final:public lp::CartesianPath {
public:
  const lp::C3JointSpline& spline;const Limits& limits;
  CartesianData(const lp::C3JointSpline& p,const Limits& lim):spline(p),limits(lim){}
  double total_length()const override{return 1.;}
  std::vector<double> piece_boundaries()const override{return {};}
  lp::CartesianSample eval_normalized(double u)const override {
    lp::Vec6 p,p1,p2,p3;spline.eval(u,p,p1,p2,p3);lp::CartesianSample result;
    result.pose.topRightCorner<3,1>()=p.head<3>();
    result.p_s=p1.head<3>();result.p_ss=p2.head<3>();result.p_sss=p3.head<3>();
    result.vel_scale=limits.vs;result.acc_scale=limits.as;result.jerk_scale=limits.js;
    return result;
  }
};

class OfficialPath final:public toppra::GeometricPath {
public:
  const lp::C3JointSpline& spline;
  explicit OfficialPath(const lp::C3JointSpline& s):toppra::GeometricPath(6),spline(s){}
  toppra::Vector eval_single(double u,int order=0)const override {
    lp::Vec6 q,q1,q2,q3;spline.eval(u,q,q1,q2,q3);
    if(order==0)return q;if(order==1)return q1;if(order==2)return q2;if(order==3)return q3;
    throw std::runtime_error("Unsupported path derivative");
  }
  toppra::Bound pathInterval()const override{return {0,1};}
};

// Exact TCP velocity caps in x=udot^2 and conservative 16-sided acceleration
// polygons in span(p_u,p_uu), matching the project's RA warm-start convention.
// The project's final third-order NLP instead uses the exact Euclidean norm.
class CartesianSecondOrder final:public toppra::LinearConstraint {
  const CartesianData& path;const Limits& limits;
public:
  CartesianSecondOrder(const CartesianData& p,const Limits& l)
    :toppra::LinearConstraint(32,2,false,false,true),path(p),limits(l){}
protected:
  void computeParams_impl(const toppra::GeometricPath&,const toppra::Vector& grid,
      toppra::Vectors& a,toppra::Vectors& b,toppra::Vectors& c,toppra::Matrices& F,
      toppra::Vectors& g,toppra::Bounds&,toppra::Bounds& xbound)override {
    for(Eigen::Index i=0;i<grid.size();++i) {
      auto sample=path.eval_normalized(grid[i]);
      a[i]<<1,0;b[i]<<0,1;c[i].setZero();F[i].setZero();
      double cap=1e12;
      if(sample.p_s.norm()>1e-12)cap=std::min(cap,std::pow(limits.vs*limits.cart.max_trans_vel*kMargin/sample.p_s.norm(),2));
      if(sample.w_s.norm()>1e-12)cap=std::min(cap,std::pow(limits.vs*limits.cart.max_rot_vel*kMargin/sample.w_s.norm(),2));
      xbound[i]={0,cap};
      auto polygon=[&](const Eigen::Vector3d& d1,const Eigen::Vector3d& d2,double bound,int offset) {
        g[i].segment(offset,16).setConstant(bound);
        const double norm=d1.norm();
        if(norm<1e-12) {F[i](offset,1)=d2.norm();return;}
        const Eigen::Vector3d e=d1/norm;
        const double b1=d2.dot(e),b2=(d2-b1*e).norm();
        g[i].segment(offset,16).setConstant(bound*std::cos(kPi/16));
        for(int k=0;k<16;++k) {
          double phi=2*kPi*k/16;
          F[i](offset+k,0)=std::cos(phi)*norm;
          F[i](offset+k,1)=std::cos(phi)*b1+std::sin(phi)*b2;
        }
      };
      polygon(sample.p_s,sample.p_ss,limits.as*limits.cart.max_trans_acc*kMargin,0);
      polygon(sample.w_s,sample.w_ss,limits.as*limits.cart.max_rot_acc*kMargin,16);
    }
  }
};

struct Row {
  double time=0,u=0,v=0,a=0,j=0;
  lp::Vec6 q,dq,ddq,jerk;
  Eigen::Vector3d p,p1,p2,p3;
};
std::string quoted(const std::string& value) {
  std::string out="\"";for(char c:value){if(c=='\"')out+='\"';out+=c;}return out+'\"';
}
void native_csv(const fs::path& file,const lp::SampledTrajectory1kHz& trajectory) {
  std::ofstream out(file);out<<std::setprecision(17)<<"time,u";
  for(auto prefix:{"q","dq","ddq"})for(int k=0;k<6;++k)out<<','<<prefix<<k;out<<'\n';
  for(const auto& sample:trajectory.samples) {
    out<<sample.time_sec<<','<<sample.path_u;
    for(const auto* values:{&sample.q,&sample.dq,&sample.ddq})for(double x:*values)out<<','<<x;out<<'\n';
  }
}
void rows_csv(const fs::path& file,const std::vector<Row>& rows) {
  std::ofstream out(file);out<<std::setprecision(17)<<"time,u,scalar_v,scalar_a,scalar_j";
  for(auto prefix:{"q","dq","ddq","jerk"})for(int k=0;k<6;++k)out<<','<<prefix<<k;
  for(auto prefix:{"p","pu","puu","puuu"})for(int k=0;k<3;++k)out<<','<<prefix<<k;out<<'\n';
  for(const auto& row:rows) {
    out<<row.time<<','<<row.u<<','<<row.v<<','<<row.a<<','<<row.j;
    for(const auto* x:{&row.q,&row.dq,&row.ddq,&row.jerk})for(int k=0;k<6;++k)out<<','<<(*x)[k];
    for(const auto* x:{&row.p,&row.p1,&row.p2,&row.p3})for(int k=0;k<3;++k)out<<','<<(*x)[k];out<<'\n';
  }
}
void knots_csv(const fs::path& file,const Timing& timing,const lp::C3JointSpline& joint,const lp::C3JointSpline& cart,bool project) {
  std::ofstream out(file);out<<std::setprecision(17)<<"time,u,scalar_v,scalar_a_left,scalar_a_right,scalar_j_left,scalar_j_right";
  for(int k=0;k<6;++k)out<<",qprime"<<k;for(int k=0;k<3;++k)out<<",pu"<<k;out<<'\n';
  for(size_t i=0;i<timing.u.size();++i) {
    double al=i==0?0:(project?timing.a[i]:timing.a[i-1]);
    double ar=i+1==timing.u.size()?0:timing.a[i];
    double jl=i==0?0:timing.j[i-1],jr=i+1==timing.u.size()?0:timing.j[i];
    out<<timing.t[i]<<','<<timing.u[i]<<','<<timing.v[i]<<','<<al<<','<<ar<<','<<jl<<','<<jr;
    lp::Vec6 q,q1,q2,q3,p,p1,p2,p3;joint.eval(timing.u[i],q,q1,q2,q3);cart.eval(timing.u[i],p,p1,p2,p3);
    for(int k=0;k<6;++k)out<<','<<q1[k];for(int k=0;k<3;++k)out<<','<<p1[k];out<<'\n';
  }
}
volatile double sink=0;
std::vector<Row> sample_timing(const Timing& timing,const lp::C3JointSpline& joint,const lp::C3JointSpline& cart,
                             bool project,const lp::SampledTrajectory1kHz* native) {
  int ticks=std::max(2,static_cast<int>(std::ceil(timing.t.back()*1000-(project?1e-9:0))));
  std::vector<Row> rows;rows.reserve(ticks+1);
  for(int tick=0;tick<=ticks;++tick) {
    Row row;row.time=project?tick*.001:std::min(tick*.001,timing.t.back());
    timing.eval(row.time,row.u,row.v,row.a,row.j,project);
    lp::Vec6 q1,q2,q3,p,p1,p2,p3;joint.eval(row.u,row.q,q1,q2,q3);
    row.dq=q1*row.v;row.ddq=q2*row.v*row.v+q1*row.a;
    row.jerk=q3*row.v*row.v*row.v+3*q2*row.v*row.a+q1*row.j;
    if(native) {
      const auto& s=native->samples.at(tick);
      for(int k=0;k<6;++k) {row.q[k]=s.q[k];row.dq[k]=s.dq[k];row.ddq[k]=s.ddq[k];}
      row.u=s.path_u;
    }
    cart.eval(row.u,p,p1,p2,p3);row.p=p.head<3>();row.p1=p1.head<3>();row.p2=p2.head<3>();row.p3=p3.head<3>();
    if(!row.q.allFinite()||!row.dq.allFinite()||!row.ddq.allFinite()||!row.jerk.allFinite())throw std::runtime_error("Nonfinite output");
    sink+=row.q[0]+row.dq[0]+row.ddq[0]+row.jerk[0];rows.push_back(row);
  }
  return rows;
}

struct Options {
  fs::path input,output;std::string solver="both";int warmups=2,repetitions=10,nodes=1001;bool capture=false;
  Options(int argc,char** argv) {
    for(int i=1;i<argc;++i) {
      std::string key=argv[i];
      if(key=="--capture-export"){capture=true;continue;}
      if(key=="--help") {std::cout<<"--input DIR --output DIR [--solver project|toppra|both] [--warmups 2] [--repetitions 10] [--nodes 1001 | --intervals 1000] [--capture-export]\n";std::exit(0);}
      if(i+1==argc)throw std::runtime_error("Missing value for "+key);std::string value=argv[++i];
      if(key=="--input")input=value;else if(key=="--output")output=value;else if(key=="--solver")solver=value;
      else if(key=="--warmups")warmups=std::stoi(value);else if(key=="--repetitions")repetitions=std::stoi(value);
      else if(key=="--nodes")nodes=std::stoi(value);else if(key=="--intervals")nodes=std::stoi(value)+1;
      else throw std::runtime_error("Unknown option "+key);
    }
    if(input.empty()||output.empty()||nodes<3||warmups<0||repetitions<1||(solver!="project"&&solver!="toppra"&&solver!="both"))throw std::runtime_error("Invalid benchmark options; use --help");
    if(capture&&solver!="project")throw std::runtime_error("Capture export is project-only");
    fs::create_directories(output);
  }
};

int main(int argc,char** argv)try {
  Options options(argc,argv);auto input_start=Clock::now();
  lp::C3JointSpline joint,cart;load_spline(options.input/"joint_path.csv","q",6,joint);load_spline(options.input/"cart_path.csv","p",3,cart);
  fs::path limits_path=options.input/"limits.json";
  if(!fs::exists(limits_path))limits_path=options.input.parent_path().parent_path()/"limits.json";
  Limits limits(limits_path);CartesianData cart_path(cart,limits);
  const double preparation_ms=milliseconds(input_start,Clock::now());
  std::ofstream timings(options.output/(options.capture?"probe_timings.csv":"timings.csv"));
  timings<<std::setprecision(17)<<"curve,solver,phase,run,setup_ms,core_ms,sampling_ms,total_ms,ok,warnings,duration_sec,samples,nodes,detail\n";
  const std::string curve=options.input.filename().string();
  for(const std::string solver:{"project","toppra"}) {
    if(options.solver!="both"&&options.solver!=solver)continue;
    for(int run=-options.warmups;run<options.repetitions;++run) {
      auto start=Clock::now();bool ok=false;size_t warning_count=0;double duration=0;size_t samples=0,nodes=0;
      std::string detail;std::vector<Row> rows;Timing timing;lp::SampledTrajectory1kHz native;
      auto core_start=start,core_end=start,end=start;
      if(solver=="project") {
        std::vector<std::string> warnings;lp::SourceLocation loc;irb2400_bench::captured=Timing{};
        core_start=Clock::now();
        ok=lp::TOPPJerkSolver::solve(joint,&cart_path,limits.joint,limits.cart,limits.vs,limits.as,limits.js,loc,native,detail,&warnings);
        core_end=Clock::now();warning_count=warnings.size();for(const auto& w:warnings)detail+=(detail.empty()?"":" | ")+w;
        if(ok) {
          duration=native.duration_sec;samples=native.samples.size();
          if(options.capture) {
            timing=irb2400_bench::captured;
            if(timing.u.empty())throw std::runtime_error("Capture executable must link the observational source copy");
            rows=sample_timing(timing,joint,cart,true,&native);nodes=timing.u.size();
          } else {
            // Native solve already evaluates all samples. This extra pass is a
            // common output/statistics cost, deliberately reported separately.
            for(const auto& sample:native.samples) {
              lp::Vec6 q,q1,q2,q3,p,p1,p2,p3;joint.eval(sample.path_u,q,q1,q2,q3);cart.eval(sample.path_u,p,p1,p2,p3);
              lp::Vec6 dq,ddq;for(int k=0;k<6;++k){dq[k]=sample.dq[k];ddq[k]=sample.ddq[k];}
              double v=q1.squaredNorm()>1e-24?q1.dot(dq)/q1.squaredNorm():0;
              double a=q1.squaredNorm()>1e-24?q1.dot(ddq-q2*v*v)/q1.squaredNorm():0;
              sink+=q.norm()+dq.norm()+ddq.norm()+(p1.head<3>()*v).norm()+(p2.head<3>()*v*v+p1.head<3>()*a).norm();
            }
          }
        }
        end=Clock::now();
      } else {
        auto path=std::make_shared<OfficialPath>(joint);
        toppra::Vector vmax(6),amax(6);for(int k=0;k<6;++k){vmax[k]=limits.vs*limits.joint[k].max_vel*kMargin;amax[k]=limits.as*limits.joint[k].max_acc*kMargin;}
        auto velocity=std::make_shared<toppra::constraint::LinearJointVelocity>(-vmax,vmax);
        auto acceleration=std::make_shared<toppra::constraint::LinearJointAcceleration>(-amax,amax);
        auto tcp=std::make_shared<CartesianSecondOrder>(cart_path,limits);
        acceleration->discretizationType(toppra::Interpolation);tcp->discretizationType(toppra::Interpolation);
        toppra::algorithm::TOPPRA algorithm({velocity,acceleration,tcp},path);
        algorithm.setGridpoints(toppra::Vector::LinSpaced(options.nodes,0,1));algorithm.solver(std::make_shared<toppra::solver::Seidel>());
        core_start=Clock::now();auto code=algorithm.computePathParametrization(0,0);core_end=Clock::now();
        ok=code==toppra::ReturnCode::OK;
        if(!ok)detail=algorithm.getErrorMessage();
        if(ok) {
          const auto& result=algorithm.getParameterizationData();
          toppra::parametrizer::ConstAccel output(path,result.gridpoints,result.parametrization);ok=output.validate();
          if(!ok)detail="Official ConstAccel validation failed";
          if(ok) {
            nodes=result.gridpoints.size();timing.u.resize(nodes);timing.v.resize(nodes);timing.a.assign(nodes,0);timing.dt.resize(nodes-1);timing.j.assign(nodes-1,0);
            for(size_t i=0;i<nodes;++i){timing.u[i]=result.gridpoints[i];timing.v[i]=std::sqrt(std::max(0.,result.parametrization[i]));}
            for(size_t i=0;i+1<nodes;++i){double du=timing.u[i+1]-timing.u[i];timing.a[i]=(result.parametrization[i+1]-result.parametrization[i])/(2*du);timing.dt[i]=2*du/(timing.v[i]+timing.v[i+1]);}
            timing.rebuild();duration=timing.t.back();rows=sample_timing(timing,joint,cart,false,nullptr);samples=rows.size();
          }
        }
        end=Clock::now();
      }
      timings<<quoted(curve)<<','<<solver<<','<<(run<0?"warmup":"measured")<<','<<run<<','<<milliseconds(start,core_start)<<','<<milliseconds(core_start,core_end)<<','<<milliseconds(core_end,end)<<','<<milliseconds(start,end)<<','<<ok<<','<<warning_count<<','<<duration<<','<<samples<<','<<nodes<<','<<quoted(detail)<<'\n';timings.flush();
      std::cout<<curve<<' '<<solver<<' '<<run<<" ok="<<ok<<" core_ms="<<milliseconds(core_start,core_end)<<" duration="<<duration<<" warnings="<<warning_count<<std::endl;
      if(run+1==options.repetitions&&ok) {
        if(solver=="project"&&!options.capture)native_csv(options.output/"project_native_samples.csv",native);
        else {rows_csv(options.output/(solver+"_trajectory.csv"),rows);knots_csv(options.output/(solver+"_timing_knots.csv"),timing,joint,cart,solver=="project");}
        if(options.capture) {
          Table reference(options.output/"project_native_samples.csv");bool exact=reference.rows.size()==native.samples.size();double max_error=0;
          if(!exact)throw std::runtime_error("Capture/reference sample counts differ");
          for(size_t i=0;i<reference.rows.size();++i) {
            const auto& r=reference.rows[i];const auto& s=native.samples[i];
            auto compare=[&](double x,double y){exact=exact&&(x==y);max_error=std::max(max_error,std::abs(x-y));};
            compare(reference.get(r,"time"),s.time_sec);compare(reference.get(r,"u"),s.path_u);
            for(int k=0;k<6;++k){compare(reference.get(r,"q"+std::to_string(k)),s.q[k]);compare(reference.get(r,"dq"+std::to_string(k)),s.dq[k]);compare(reference.get(r,"ddq"+std::to_string(k)),s.ddq[k]);}
          }
          std::ofstream validation(options.output/"project_capture_validation.json");validation<<std::setprecision(17)<<"{\"samples\":"<<native.samples.size()<<",\"exact_numeric_match\":"<<(exact?"true":"false")<<",\"max_abs_difference\":"<<max_error<<"}\n";
          if(!exact)throw std::runtime_error("Observational capture differs from original solve output");
        }
      }
    }
  }
  if(!options.capture) {
    std::ofstream metadata(options.output/"benchmark_metadata.json");metadata<<std::setprecision(17)<<"{\"input_preparation_ms\":"<<preparation_ms<<",\"toppra_nodes\":"<<options.nodes<<",\"toppra_intervals\":"<<options.nodes-1<<",\"project_core_includes_internal_sampling\":true,\"tcp_acceleration_toppra_polygon_sides\":16,\"tcp_orientation_fixed\":true,\"formal_timing_source\":\"unmodified repository source\",\"toppra_analytic_jerk_is_piecewise_regular_only\":true}\n";
  }
  return 0;
}catch(const std::exception& error){std::cerr<<error.what()<<std::endl;return 1;}
