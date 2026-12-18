#include "range_policy.hpp"
#include "diagnostic.hpp"
struct Point {double x=0,y=0,z=0;};
struct Cloud {std::vector<Point> points;};
struct State {Eigen::Vector3d pos=Eigen::Vector3d::Zero(),vel=Eigen::Vector3d::Zero();Eigen::Quaterniond rot=Eigen::Quaterniond::Identity();};
int main(int argc,char**argv) {
 FrontendDiagnostic d;d.open(argv[1]);ObservationRangePolicy policy;policy.configure(std::stod(argv[2]),1000100000000LL);
 State s;Eigen::Matrix<double,23,23>P=Eigen::Matrix<double,23,23>::Identity();Cloud b,w;b.points.resize(2);b.points[0].x=10;b.points[1].x=60;w=b;
 std::vector<std::vector<Point>>near(2,std::vector<Point>(5));
 for(int k=0;k<3;k++) {
  double t=1000.+.1*k;d.start(t,t+.09,2);d.prediction(s,P,2);d.reset(2);d.detail=true;
  int N=0;for(int j=0;j<2;j++) {d.reason[j]=policy.reject(b.points[j].x,0,0,t)?7:6;if(d.reason[j]==6)N++;}
  Eigen::MatrixXd H(N,6);H.setZero();Eigen::VectorXd h(N);h.setConstant(.1);int row=0;
  for(int j=0;j<2;j++)if(d.reason[j]==6){H(row,j)=1;d.fitted[j]=-.1;d.planes[j]<<(j==0),(j==1),0,0;row++;}
  d.observation(s,true,H,h,.001,b,w,near);
  // Synthetic output fixture, not a simulated filter improvement experiment.
  s.pos.x()+=k==1?(policy.max_m>0?.005:.02):.01;d.finish("updated",s,P,.1);
 }
}
