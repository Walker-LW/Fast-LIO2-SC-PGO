#include <pcl/kdtree/kdtree_flann.h>
struct Tree {pcl::PointCloud<pcl::PointXYZ>::Ptr cloud; pcl::KdTreeFLANN<pcl::PointXYZ> tree;};
extern "C" {
void* make_tree(const float* a,int n){auto t=new Tree;t->cloud.reset(new pcl::PointCloud<pcl::PointXYZ>);for(int i=0;i<n;++i)t->cloud->push_back(pcl::PointXYZ(a[3*i],a[3*i+1],a[3*i+2]));t->tree.setInputCloud(t->cloud);return t;}
int query_tree(void* handle,const float* a,int n,int k,float* ds,int* ids){auto t=static_cast<Tree*>(handle);std::vector<int> ii(k);std::vector<float> dd(k);for(int i=0;i<n;++i){if(t->tree.nearestKSearch(pcl::PointXYZ(a[3*i],a[3*i+1],a[3*i+2]),k,ii,dd)!=k)return 1;for(int j=0;j<k;++j){ds[i*k+j]=dd[j];ids[i*k+j]=ii[j];}}return 0;}
void free_tree(void* handle){delete static_cast<Tree*>(handle);}
}
