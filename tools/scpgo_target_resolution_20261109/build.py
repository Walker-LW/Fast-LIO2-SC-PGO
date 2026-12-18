from pathlib import Path
src=Path('/prior/probe.cpp').read_text();cut=src.index('int main()')
src=src[:cut]
src=src.replace('Cloud::Ptr voxel(Cloud::Ptr a)','Cloud::Ptr voxel(Cloud::Ptr a,float size)').replace('f.setLeafSize(.4f,.4f,.4f)','f.setLeafSize(size,size,size)')
src=src.replace('if(init==0)pcl::io::savePCDFileBinary','if(false)pcl::io::savePCDFileBinary')
src+='''int main(){try{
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
'''
Path('/out/probe.cpp').write_text(src)
