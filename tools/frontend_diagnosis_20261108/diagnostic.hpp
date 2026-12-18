#pragma once
#include <fstream>
#include <iomanip>
#include <vector>
#include <string>
#include <algorithm>
#include <stdexcept>
#include <cstdint>
#include <Eigen/Dense>

// Observes copies/const views only. Never writes estimator state or matching flags.
class FrontendDiagnostic {
 public:
  bool enabled=false, detail=false;
  std::vector<int> reason;
  std::vector<Eigen::Vector4d> planes;
  std::vector<double> fitted;
  std::ofstream frames, obs, points;
  uint64_t scan=0; unsigned call=0;
  double begin=0,end=0,relative=0, first=0;
  int pre=0,undistorted=0,down=0;
  bool haveFirst=false,havePred=false;
  Eigen::Vector3d pp,vp; Eigen::Quaterniond qp; Eigen::Matrix3d Cp;

  void open(const std::string& dir) {
    for(const auto& n:{"frames.csv","observations.csv","correspondences.csv"}) {
      std::ifstream exists(dir+"/"+n); if(exists.good()) throw std::runtime_error(std::string("Diagnostic output exists: ")+n);
    }
    frames.open(dir+"/frames.csv"); obs.open(dir+"/observations.csv"); points.open(dir+"/correspondences.csv");
    if(!frames||!obs||!points) throw std::runtime_error("Cannot open diagnostic outputs");
    for(auto* f:{&frames,&obs,&points}) *f<<std::setprecision(17);
    frames<<"scan_id,begin_ns,end_ns,relative_s,status,preprocessed,deskewed,downsampled,observation_calls,update_ms";
    for(const auto& prefix:{"pred","post"}) {
      for(const auto& field:{"px","py","pz","qx","qy","qz","qw","vx","vy","vz"}) frames<<","<<prefix<<"_"<<field;
      for(int i=0;i<3;i++) for(int j=0;j<3;j++) frames<<","<<prefix<<"_P"<<i<<j;
    }
    frames<<"\n";
    obs<<"scan_id,call,begin_ns,end_ns,relative_s,rematch,valid,downsampled,neighbor_short,neighbor_far,cached_rejected,plane_failed,residual_rejected,accepted,fit_abs_p50,fit_abs_p95,accepted_abs_p50,accepted_abs_p95,R,px,py,pz,qx,qy,qz,qw";
    for(int i=0;i<6;i++) for(int j=i;j<6;j++) obs<<",G"<<i<<j;
    for(int i=0;i<6;i++) obs<<",g"<<i;
    obs<<"\n";
    points<<"scan_id,call,relative_s,index,reason,bx,by,bz,wx,wy,wz,nx,ny,nz,d,residual,neighbor_index,qx,qy,qz\n";
    enabled=true;
  }
  static int64_t ns(double t) {return int64_t(std::llround(t*1e9));}
  void start(double b,double e,int n) {
    if(!enabled)return;
    scan++;call=0; begin=b;end=e;pre=n;undistorted=down=0;havePred=false;
    if(!haveFirst){first=b;haveFirst=true;} relative=b-first;
    detail=(relative>=152 && relative<=157);
  }
  template<class S,class P> void prediction(const S& s,const P& p,int n) {
    if(!enabled)return; pp=s.pos;vp=s.vel;qp=s.rot;Cp=p.template block<3,3>(0,0);havePred=true;undistorted=n;
  }
  void reset(int n) {
    if(!enabled)return;call++;down=n;reason.assign(n,0);
    planes.assign(n,Eigen::Vector4d::Constant(NAN));fitted.assign(n,NAN);
  }
  static double quantile(std::vector<double> a,double q) {
    if(a.empty())return NAN;
    std::sort(a.begin(),a.end());double ix=q*(a.size()-1);size_t lo=size_t(ix),hi=std::min(lo+1,a.size()-1);
    return a[lo]+(a[hi]-a[lo])*(ix-lo);
  }
  template<class S,class Cloud,class Near> void observation(const S& s,bool rematch,
      const Eigen::MatrixXd& H,const Eigen::VectorXd& residual,double R,const Cloud& body,
      const Cloud& world,const Near& near) {
    if(!enabled)return;
    int counts[7]={};std::vector<double> fit,accepted;
    for(size_t i=0;i<reason.size();i++) {
      counts[reason[i]]++;
      if(std::isfinite(fitted[i]))fit.push_back(std::abs(fitted[i]));
      if(reason[i]==6)accepted.push_back(std::abs(fitted[i]));
      if(detail) {
        const auto& b=body.points[i];const auto& w=world.points[i];const auto& p=planes[i];
        const size_t N=near[i].size();
        for(size_t j=0;j<std::max(size_t(1),N);j++) {
          points<<scan<<","<<call<<","<<relative<<","<<i<<","<<reason[i]<<","<<b.x<<","<<b.y<<","<<b.z<<","<<w.x<<","<<w.y<<","<<w.z;
          for(int k=0;k<4;k++)points<<","<<p(k);
          points<<","<<fitted[i]<<",";
          if(N) {const auto& q=near[i][j];points<<j<<","<<q.x<<","<<q.y<<","<<q.z;}
          else points<<"-1,nan,nan,nan";
          points<<"\n";
        }
      }
    }
    if(counts[0] || counts[6]!=H.rows())throw std::runtime_error("Diagnostic accounting mismatch");
    const Eigen::Matrix<double,6,6> G=H.transpose()*H/R;
    const Eigen::Matrix<double,6,1> g=H.transpose()*residual/R;
    Eigen::Quaterniond q=s.rot;
    obs<<scan<<","<<call<<","<<ns(begin)<<","<<ns(end)<<","<<relative<<","<<rematch<<","<<(H.rows()>0)<<","<<down;
    for(int i=1;i<=6;i++)obs<<","<<counts[i];
    obs<<","<<quantile(fit,.5)<<","<<quantile(fit,.95)<<","<<quantile(accepted,.5)<<","<<quantile(accepted,.95)<<","<<R;
    for(int i=0;i<3;i++)obs<<","<<s.pos(i);
    obs<<","<<q.x()<<","<<q.y()<<","<<q.z()<<","<<q.w();
    for(int i=0;i<6;i++)for(int j=i;j<6;j++)obs<<","<<G(i,j);
    for(int i=0;i<6;i++)obs<<","<<g(i);
    obs<<"\n";
  }
  template<class S,class P> void finish(const std::string& status,const S& s,const P& p,double ms=0) {
    if(!enabled)return;Eigen::Quaterniond q=s.rot;
    frames<<scan<<","<<ns(begin)<<","<<ns(end)<<","<<relative<<","<<status<<","<<pre<<","<<undistorted<<","<<down<<","<<call<<","<<ms;
    for(int i=0;i<3;i++)frames<<","<<(havePred?pp(i):NAN);
    frames<<","<<(havePred?qp.x():NAN)<<","<<(havePred?qp.y():NAN)<<","<<(havePred?qp.z():NAN)<<","<<(havePred?qp.w():NAN);
    for(int i=0;i<3;i++)frames<<","<<(havePred?vp(i):NAN);
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)frames<<","<<(havePred?Cp(i,j):NAN);
    for(int i=0;i<3;i++)frames<<","<<s.pos(i);
    frames<<","<<q.x()<<","<<q.y()<<","<<q.z()<<","<<q.w();
    for(int i=0;i<3;i++)frames<<","<<s.vel(i);
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)frames<<","<<p(i,j);
    frames<<"\n";frames.flush();obs.flush();points.flush();
  }
};
