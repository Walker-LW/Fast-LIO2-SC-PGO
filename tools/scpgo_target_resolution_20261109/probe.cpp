#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <pcl/registration/icp.h>
#include <pcl/filters/voxel_grid.h>
#include <fstream>
#include <iomanip>
#include <iostream>
using Point=pcl::PointXYZI;using Cloud=pcl::PointCloud<Point>;
class ICP:public pcl::IterativeClosestPoint<Point,Point>{public:int iterations(){return nr_iterations_;}};
Cloud::Ptr read(std::string p){Cloud::Ptr a(new Cloud);if(pcl::io::loadPCDFile(p,*a)<0)throw std::runtime_error(p);return a;}
Cloud::Ptr voxel(Cloud::Ptr a,float size){Cloud::Ptr b(new Cloud);pcl::VoxelGrid<Point> f;f.setLeafSize(size,size,size);f.setInputCloud(a);f.filter(*b);return b;}
void run(std::ofstream& f,std::string tag,std::string mode,Cloud::Ptr s,Cloud::Ptr t,double gate,int init){
 Eigen::Matrix4f guess=Eigen::Matrix4f::Identity();
 if(init>0){int a=(init-1)/2;float sign=(init%2)?1.f:-1.f;
  if(a<3)guess(a,3)=sign*.5f;else guess.block<3,3>(0,0)=Eigen::AngleAxisf(sign*float(M_PI/36),Eigen::Vector3f::Unit(a-3)).toRotationMatrix();}
 ICP icp;icp.setInputSource(s);icp.setInputTarget(t);icp.setMaxCorrespondenceDistance(gate);icp.setMaximumIterations(100);
 icp.setTransformationEpsilon(1e-6);icp.setEuclideanFitnessEpsilon(1e-6);icp.setRANSACIterations(0);Cloud aligned;icp.align(aligned,guess);
 auto T=icp.getFinalTransformation();double score=icp.getFitnessScore();if(!T.allFinite()||!std::isfinite(score))throw std::runtime_error("nonfinite");
 f<<"{\"pair\":\""<<tag<<"\",\"mode\":\""<<mode<<"\",\"gate_m\":"<<gate<<",\"initial_id\":"<<init<<",\"converged\":"<<(icp.hasConverged()?"true":"false")<<",\"iterations\":"<<icp.iterations()<<",\"convergence_state\":"<<int(icp.getConvergeCriteria()->getConvergenceState())<<",\"source_n\":"<<s->size()<<",\"full_fitness_m2\":"<<score<<",\"matrix\":[";
 for(int i=0;i<16;++i){if(i)f<<",";f<<T(i/4,i%4);}f<<"]}"<<std::endl;
 if(false)pcl::io::savePCDFileBinary("/out/results/"+tag+"-"+mode+"-gate"+std::to_string(int(gate))+"-aligned.pcd",aligned);
}
int main(){try{
 std::ofstream out("/out/results/runs.jsonl");out<<std::setprecision(15);std::ifstream pairs("/out/pairs.txt");int p,c;
 while(pairs>>p>>c){std::string tag=std::to_string(p)+"-"+std::to_string(c);
 auto dense=read("/out/inputs/target"+std::to_string(p)+"-dense.pcd");
 for(auto setting:{std::string("archived"),std::string("r04"),std::string("r02")}){
 auto target=setting=="archived"?read("/previous/"+tag+"-target.pcd"):voxel(dense,setting=="r04"?.4f:.2f);
 if(setting!="archived")pcl::io::savePCDFileBinary("/out/inputs/target"+std::to_string(p)+"-"+setting+".pcd",*target);
 for(auto mode:{std::string("single"),std::string("window")}){
 auto source=read("/prior/inputs/"+tag+"-"+mode+".pcd");
 for(int init=0;init<13;++init)run(out,tag,mode+"_"+setting,source,target,5.,init);
 }}std::cout<<tag<<" complete"<<std::endl;
 }}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}}
