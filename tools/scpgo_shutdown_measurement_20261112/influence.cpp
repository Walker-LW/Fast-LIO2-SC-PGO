#define main measurement_main
#include "measurement.cpp"
#undef main
#include <algorithm>
int main(){
 auto poses=readPoses("/original/backend/optimized_poses.txt");std::vector<Cloud::Ptr> scans;
 for(int i=0;i<281;++i){Cloud::Ptr c(new Cloud);std::ostringstream s;s<<"/original/backend/Scans/"<<std::setfill('0')<<std::setw(6)<<i<<".pcd";if(pcl::io::loadPCDFile<Point>(s.str(),*c)<0)return 2;scans.push_back(voxel(c));}
 std::map<std::pair<int,int>,Cloud::Ptr> targets;
 std::ifstream input("/out/transforms.txt");std::ofstream out("/out/influence.jsonl");out<<std::setprecision(17);
 int p,c,half,group,seed;double gate;
 while(input>>p>>c>>half>>group>>gate>>seed){
  Eigen::Matrix4f matrix;for(int i=0;i<16;++i)input>>matrix(i/4,i%4);
  auto key=std::make_pair(p,half);
  if(!targets.count(key)) {Cloud::Ptr joined(new Cloud);for(int i=std::max(0,p-half);i<=std::min(280,p+half);++i){Cloud part;pcl::transformPointCloud(*scans[i],part,affine(poses[p].between(poses[i])));*joined+=part;}targets[key]=voxel(joined);}
  auto source=voxel(scans[c]);Cloud aligned;pcl::transformPointCloud(*source,aligned,matrix);
  pcl::KdTreeFLANN<Point> tree;tree.setInputCloud(targets[key]);std::vector<int> id(1);std::vector<float> d(1);std::vector<double> ds,ranges;double sum=0,farSum=0;int far=0;
  for(size_t i=0;i<source->size();++i){tree.nearestKSearch(aligned[i],1,id,d);ds.push_back(d[0]);sum+=d[0];auto q=(*source)[i];double r=std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z);ranges.push_back(r);if(r>100){++far;farSum+=d[0];}}
  std::sort(ds.begin(),ds.end());std::sort(ranges.begin(),ranges.end());int n=ds.size();double trim=0;int kept=std::max(1,int(std::floor(.95*n)));for(int i=0;i<kept;++i)trim+=ds[i];
  out<<"{\"previous\":"<<p<<",\"current\":"<<c<<",\"group\":"<<group<<",\"gate_m\":"<<gate<<",\"seed\":"<<seed<<",\"source_n\":"<<n<<",\"full_mse\":"<<sum/n<<",\"largest_one_error_share\":"<<ds.back()/sum<<",\"largest_five_percent_error_share\":"<<1-trim/sum<<",\"trim95_mse_diagnostic_only\":"<<trim/kept<<",\"nn_median_m\":"<<std::sqrt(ds[n/2])<<",\"nn_p95_m\":"<<std::sqrt(ds[int(.95*(n-1))])<<",\"range_median_m\":"<<ranges[n/2]<<",\"range_max_m\":"<<ranges.back()<<",\"over100m_points\":"<<far<<",\"over100m_error_share\":"<<farSum/sum<<"}"<<std::endl;
 }
}
