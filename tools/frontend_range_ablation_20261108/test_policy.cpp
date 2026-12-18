#include "range_policy.hpp"
#include "diagnostic.hpp"
#include <cassert>
#include <limits>
#include <iostream>
struct Point {double x=0,y=0,z=0;};
struct Cloud {std::vector<Point> points;};
struct State {Eigen::Vector3d pos=Eigen::Vector3d::Zero(),vel=Eigen::Vector3d::Zero();Eigen::Quaterniond rot=Eigen::Quaterniond::Identity();};
int main(int argc,char**argv) {
 ObservationRangePolicy p;p.configure(0,1000000000000LL);assert(!p.reject(1e6,0,0,1000));
 p.configure(50,1000000000000LL);assert(p.active(1000));assert(!p.active(999.9));assert(!p.active(1000.1));
 assert(!p.reject(50,0,0,1000));assert(p.reject(50.001,0,0,1000));assert(p.reject(0,30,41,1000));
 p.configure(50,0);assert(p.active(999));
 for(double bad:{-1.,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
  bool threw=false;try{p.configure(bad,0);}catch(const std::invalid_argument&){threw=true;}assert(threw);
 }
 FrontendDiagnostic d;d.open(argv[1]);State s;Eigen::Matrix<double,23,23>P=Eigen::Matrix<double,23,23>::Identity();
 Cloud body,world;body.points.resize(2);world.points.resize(2);std::vector<std::vector<Point>>near(2,std::vector<Point>(5));
 body.points[0].x=10;body.points[1].x=60;world=body;
 for(int scan=0;scan<2;scan++) {
  d.start(1000+.1*scan,1000.09+.1*scan,2);d.prediction(s,P,2);d.reset(2);
  Eigen::MatrixXd H(scan?0:1,6);H.setZero();Eigen::VectorXd h(scan?0:1);h.setZero();
  d.reason[0]=scan?7:6;d.reason[1]=7;
  if(!scan){H(0,0)=1;d.planes[0]<<1,0,0,0;d.fitted[0]=0;}
  d.observation(s,true,H,h,.001,body,world,near);d.finish("updated",s,P);
 }
 std::cout<<"PASS: disabled, global/target activation, exact boundary, 3D range, invalid config, range reason accounting and all-excluded observation\n";
}
