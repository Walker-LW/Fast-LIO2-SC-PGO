from pathlib import Path
import hashlib,json,shutil
base=Path('/home/lw/slam-research');here=Path(__file__).resolve().parent
old=base/'frontend_diagnostics/20261108-001/source';dest=base/'frontend_diagnostics/range-20261108-001/source'
dest.mkdir(parents=True,exist_ok=False)
raw=(old/'laserMapping.cpp').read_text()
assert hashlib.sha256(raw.encode()).hexdigest()=='4a66f0119ba9d26474d6bb42ec1e890bf08651b61eff2e2115bcb6d03336a49e'
s=raw;changes=[]
def replace(a,b):
 global s
 assert s.count(a)==1,(a[:60],s.count(a));s=s.replace(a,b);changes.append((a,b))
replace('FrontendDiagnostic diagnostic;', '#include "range_policy.hpp"\nFrontendDiagnostic diagnostic;\nObservationRangePolicy observation_range;')
replace('        if (!point_selected_surf[i]) {', '''        // Keep the original search and Nearest_Points for map maintenance.
        // Only observation eligibility is changed, including cached iterations.
        if(observation_range.reject(p_body.x(),p_body.y(),p_body.z(),Measures.lidar_beg_time)) {
            point_selected_surf[i]=false;
            if(diagnostic.enabled)diagnostic.reason[i]=7;
            continue;
        }
        if (!point_selected_surf[i]) {''')
replace('    std::string diagnostic_dir;', '''    double observation_max_range_m=0;
    std::string observation_target_ns;
    nh.param<double>("observation/max_range_m",observation_max_range_m,0.0);
    nh.param<std::string>("experiment/range_target_begin_ns",observation_target_ns,"0");
    observation_range.configure(observation_max_range_m,std::stoll(observation_target_ns));
    std::string diagnostic_dir;''')
restored=s
for a,b in reversed(changes):assert restored.count(b)==1;restored=restored.replace(b,a)
assert restored==raw
(dest/'laserMapping.cpp').write_text(s)
header=(here.parent/'frontend_diagnosis_20261108/diagnostic.hpp').read_text()
header=header.replace('residual_rejected,accepted,fit_abs_p50','residual_rejected,accepted,range_rejected,fit_abs_p50').replace('int counts[7]={}','int counts[8]={}').replace('for(int i=1;i<=6;i++)obs','for(int i=1;i<=7;i++)obs')
(dest/'diagnostic.hpp').write_text(header)
for n in ['range_policy.hpp']:shutil.copy2(here/n,dest/n)
shutil.copy2(here.parent/'frontend_diagnosis_20261108/CMakeLists.txt',dest/'CMakeLists.txt')
shutil.copy2(old/'package.xml',dest/'package.xml')
for n in ['scripts','Log','PCD']:(dest/n).mkdir()
(dest/'instrumentation.json').write_text(json.dumps({'parent_source_sha256':hashlib.sha256(raw.encode()).hexdigest(),'range_source_sha256':hashlib.sha256(s.encode()).hexdigest(),'range_sites':len(changes),'removing_range_sites_restores_previous_diagnostic_source':True,'scope':'After original neighbor search; observation acceptance only; reason 7','default_max_range_m':0,'target_mode':'0 means all scans; otherwise within 1000ns of configured double-reconstructed begin time'},indent=2))
print('Generated',dest)
