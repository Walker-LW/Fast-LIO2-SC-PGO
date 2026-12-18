#include "indoor_support.hpp"
#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <pcl/registration/icp.h>
#include <gtsam/geometry/Pose3.h>
#include <fstream>
#include <map>
#include <iostream>
using Point=pcl::PointXYZI;using Cloud=pcl::PointCloud<Point>;
class ICP:public pcl::IterativeClosestPoint<Point,Point>{public:int iterations() const{return nr_iterations_;}};
Cloud::Ptr voxel(Cloud::Ptr in) {Cloud::Ptr out(new Cloud);pcl::VoxelGrid<Point> v;v.setLeafSize(.2,.2,.2);indoor::checkedVoxel<Point>(v,in,*out,"offline");return out;}
std::vector<gtsam::Pose3> readPoses(const std::string& name){
 std::ifstream f(name);std::vector<gtsam::Pose3> out;double v;
 while(f>>v){gtsam::Matrix4 m=gtsam::Matrix4::Identity();m(0,0)=v;for(int i=1;i<12;++i)f>>m(i/4,i%4);
  // Saved decimal rotations are quantized; re-orthogonalize before rigid transforms.
  Eigen::Quaterniond q(m.block<3,3>(0,0));q.normalize();out.emplace_back(gtsam::Rot3(q),m.block<3,1>(0,3));
 }return out;
}
Eigen::Affine3f affine(const gtsam::Pose3& pose){auto t=pose.translation();auto r=pose.rotation().rpy();return pcl::getTransformation(t.x(),t.y(),t.z(),r.x(),r.y(),r.z());}
int main(){
 auto updated=readPoses("/original/backend/optimized_poses.txt"),odom=readPoses("/original/backend/odom_poses.txt");
 if(updated.size()!=281||odom.size()!=281)return 2;
 std::vector<Cloud::Ptr> scans;
 for(int i=0;i<281;++i){Cloud::Ptr c(new Cloud);std::ostringstream s;s<<"/original/backend/Scans/"<<std::setfill('0')<<std::setw(6)<<i<<".pcd";if(pcl::io::loadPCDFile<Point>(s.str(),*c)<0)return 3;scans.push_back(voxel(c));}
 std::map<std::pair<int,int>,Cloud::Ptr> targets;
 std::ifstream pairs("/out/pairs.txt");std::ofstream f("/out/measurement.jsonl");f<<std::setprecision(17);int p,c,half,group;int n=0;
 while(pairs>>p>>c>>half>>group){
  auto key=std::make_pair(p,half);if(!targets.count(key)){
   Cloud::Ptr joined(new Cloud);
   for(int i=std::max(0,p-half);i<=std::min(280,p+half);++i){Cloud transformed;pcl::transformPointCloud(*scans[i],transformed,affine(updated[p].between(updated[i])));*joined+=transformed;}
   targets[key]=voxel(joined);
  }
  auto source=voxel(scans[c]),target=targets[key];auto ref=odom[p].between(odom[c]);
  for(double gate: (group==1? std::vector<double>{2,5,10,20}:std::vector<double>{2})){
   for(int seed=0;seed<((group==1||group==2)?2:1);++seed){
    ICP icp;icp.setMaxCorrespondenceDistance(gate);icp.setMaximumIterations(100);icp.setTransformationEpsilon(1e-6);icp.setEuclideanFitnessEpsilon(1e-6);icp.setRANSACIterations(0);
    icp.setInputSource(source);icp.setInputTarget(target);Cloud::Ptr aligned(new Cloud);
    Eigen::Matrix4f guess=Eigen::Matrix4f::Identity();if(seed)guess=affine(ref).matrix();icp.align(*aligned,guess);
    const auto matrix=icp.getFinalTransformation();double full=icp.getFitnessScore();auto scores=indoor::scores<Point>(aligned,target,2.0);
    Eigen::Matrix4d e=ref.matrix().inverse()*matrix.cast<double>();double ang=std::acos(std::max(-1.,std::min(1.,(e.block<3,3>(0,0).trace()-1)/2)));
    f<<"{\"previous\":"<<p<<",\"current\":"<<c<<",\"half_frames\":"<<half<<",\"group\":"<<group<<",\"gate_m\":"<<gate<<",\"seed\":"<<seed<<",\"source_n\":"<<source->size()<<",\"target_n\":"<<target->size()<<",\"full_mse\":"<<indoor::number(full)<<",\"accepted_original_rule\":"<<((icp.hasConverged()&&full<=float(.3))?"true":"false")<<",\"iterations\":"<<icp.iterations()<<",\"stop_reason\":"<<int(icp.getConvergeCriteria()->getConvergenceState())<<",\"fixed2_n\":"<<scores.gate_n<<",\"fixed2_mse\":"<<indoor::number(scores.gate_mse)<<",\"reciprocal2_n\":"<<scores.reciprocal_gate<<",\"odom_disagreement_translation_m\":"<<e.block<3,1>(0,3).norm()<<",\"odom_disagreement_rotation_rad\":"<<ang<<",\"matrix\":"<<indoor::matrixArray(matrix)<<"}"<<std::endl;
    ++n;
   }
  }
 }
 std::cout<<"OFFLINE_ICP_RUNS="<<n<<std::endl;return n==152?0:4;
}
