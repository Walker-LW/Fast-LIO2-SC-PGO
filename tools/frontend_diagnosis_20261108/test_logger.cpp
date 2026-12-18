#include "diagnostic.hpp"
#include <sys/stat.h>
struct Point {double x=0,y=0,z=0;};
struct Cloud {std::vector<Point> points;};
struct State {Eigen::Vector3d pos=Eigen::Vector3d::Zero(),vel=Eigen::Vector3d::Zero();Eigen::Quaterniond rot=Eigen::Quaterniond::Identity();};
int main(int argc,char**argv) {
 FrontendDiagnostic d;d.open(argv[1]);State s;Eigen::Matrix<double,23,23>P=Eigen::Matrix<double,23,23>::Identity();
 Cloud body,world;body.points.resize(6);world.points.resize(6);std::vector<std::vector<Point>>near(6,std::vector<Point>(5));
 for(int i=0;i<6;i++){body.points[i].x=world.points[i].x=i;body.points[i].y=world.points[i].y=i%2;}
 d.start(1000,1000.09,8);d.prediction(s,P,8);d.down=6;d.finish("map_initialization",s,P);
 for(int k=0;k<3;k++) {
  d.start(1154.4+.1*k,1154.49+.1*k,8);d.prediction(s,P,8);d.reset(6);
  bool valid=k!=1;
  Eigen::MatrixXd H(valid?6:0,6);H.setZero();Eigen::VectorXd h(valid?6:0);h.setConstant(.1);
  for(int i=0;i<6;i++) {
   d.reason[i]=valid?6:3;
   if(valid){H(i,i%3)=1;d.fitted[i]=.1;d.planes[i]<<H(i,0),H(i,1),H(i,2),0;}
  }
  d.observation(s,k!=1,H,h,.001,body,world,near);s.pos.x()+=valid?.01:0;d.finish("updated",s,P,.2);
 }
}
