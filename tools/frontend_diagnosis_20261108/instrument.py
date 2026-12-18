"""Generate a separate source file. Refuse an unreviewed upstream version."""
from pathlib import Path
import hashlib,sys,json
src,out=map(Path,sys.argv[1:3]);out.mkdir(parents=True,exist_ok=False)
p=src/'src/laserMapping.cpp';raw=p.read_bytes()
assert hashlib.sha256(raw).hexdigest()=='edba2d22e98507c86c61126dcca6c2c3ad369e418d0b82f2be9e19f3ee757ac8'
s=raw.decode(); changes=[]
def replace(a,b):
 global s
 assert s.count(a)==1,(a[:100],s.count(a));s=s.replace(a,b);changes.append((a,b))
replace('void h_share_model(state_ikfom &s,', '#include "diagnostic.hpp"\nFrontendDiagnostic diagnostic;\n\nvoid h_share_model(state_ikfom &s,')
replace('    double match_start = omp_get_wtime();', '    const bool diagnostic_rematch = ekfom_data.converge;\n    diagnostic.reset(feats_down_size);\n    double match_start = omp_get_wtime();')
replace('        if (!point_selected_surf[i]) continue;', '''        if (!point_selected_surf[i]) {
            if(diagnostic.enabled) diagnostic.reason[i] = !diagnostic_rematch ? 3 : (points_near.size()<NUM_MATCH_POINTS ? 1 : 2);
            continue;
        }
        if(diagnostic.enabled) diagnostic.reason[i]=4;''')
replace('            float s = 1 - 0.9', '''            if(diagnostic.enabled) {diagnostic.reason[i]=5;diagnostic.fitted[i]=pd2;
                diagnostic.planes[i]=pabcd.cast<double>();}
            float s = 1 - 0.9''')
replace('                point_selected_surf[i] = true;', '                point_selected_surf[i] = true;\n                if(diagnostic.enabled)diagnostic.reason[i]=6;')
replace('        ekfom_data.valid = false;', '''        if(diagnostic.enabled)diagnostic.observation(s,diagnostic_rematch,Eigen::MatrixXd(0,6),Eigen::VectorXd(0),LASER_POINT_COV,*feats_down_body,*feats_down_world,Nearest_Points);
        ekfom_data.valid = false;''')
replace('    solve_time += omp_get_wtime() - solve_start_;', '''    solve_time += omp_get_wtime() - solve_start_;
    if(diagnostic.enabled)diagnostic.observation(s,diagnostic_rematch,ekfom_data.h_x.leftCols(6),ekfom_data.h,LASER_POINT_COV,*feats_down_body,*feats_down_world,Nearest_Points);''')
replace('    nh.param<bool>("publish/path_en",path_en, true);', '''    std::string diagnostic_dir;
    nh.param<std::string>("diagnostic/output_directory",diagnostic_dir,"");
    if(!diagnostic_dir.empty())diagnostic.open(diagnostic_dir);
    nh.param<bool>("publish/path_en",path_en, true);''')
replace('            p_imu->Process(Measures, kf, feats_undistort);', '''            diagnostic.start(Measures.lidar_beg_time,Measures.lidar_end_time,Measures.lidar->size());
            p_imu->Process(Measures, kf, feats_undistort);
            diagnostic.prediction(kf.get_x(),kf.get_P(),feats_undistort->size());''')
replace('            if (feats_undistort->empty() || (feats_undistort == NULL))\n            {\n                ROS_WARN("No point, skip this scan!\\n");\n                continue;', '            if (feats_undistort->empty() || (feats_undistort == NULL))\n            {\n                ROS_WARN("No point, skip this scan!\\n");\n                diagnostic.finish("empty_deskew",kf.get_x(),kf.get_P());\n                continue;')
# The second skip has a different indentation/blank line in upstream; handled explicitly below.
replace('            feats_down_size = feats_down_body->points.size();','            feats_down_size = feats_down_body->points.size();\n            if(diagnostic.enabled)diagnostic.down=feats_down_size;')
replace('                    ikdtree.Build(feats_down_world->points);\n                }\n                continue;', '                    ikdtree.Build(feats_down_world->points);\n                }\n                diagnostic.finish("map_initialization",kf.get_x(),kf.get_P());\n                continue;')
replace('            if (feats_down_size < 5)\n            {\n                ROS_WARN("No point, skip this scan!\\n");\n                continue;', '            if (feats_down_size < 5)\n            {\n                ROS_WARN("No point, skip this scan!\\n");\n                diagnostic.finish("too_few_downsampled",kf.get_x(),kf.get_P());\n                continue;')
replace('            double t_update_end = omp_get_wtime();','            double t_update_end = omp_get_wtime();\n            diagnostic.finish("updated",kf.get_x(),kf.get_P(),1000*(t_update_end-t_update_start));')
# Prove every alteration is an insertion/instrumentation wrapper around unchanged source.
restored=s
for a,b in reversed(changes):assert restored.count(b)==1;restored=restored.replace(b,a)
assert restored==raw.decode()
(out/'laserMapping.cpp').write_text(s)
(out/'instrumentation.json').write_text(json.dumps({'base_sha256':hashlib.sha256(raw).hexdigest(),'generated_sha256':hashlib.sha256(s.encode()).hexdigest(),'reversible_insertions':len(changes),'original_restored_exactly':True},indent=2))
print('Generated isolated source:',out)
