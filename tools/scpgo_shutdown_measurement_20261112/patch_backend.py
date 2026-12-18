"""One-time isolated candidate + identical canonical lifecycle patch. No old candidate edits."""
from pathlib import Path
import shutil, hashlib, json, difflib
H=Path('/mnt/d/projects/fast-lio2-learning/tools/scpgo_shutdown_measurement_20261112')
old=Path('/home/lw/slam-research/indoor_candidates/corridor02-b-20261111-001')
new=old.parent/'shutdown-20261112-001'
canonical=Path('/home/lw/slam-research/fast_lio_ws/src/M3DGR/baseline_systems/Fast_LIO2_M3DGR/src/SC-PGO/src/laserPosegraphOptimization.cpp')
assert not new.exists(), new
new.mkdir()
for name in ['backend','common']:
    shutil.copytree(old/name,new/name)
shutil.copy2(old/'CMakeLists.txt',new/'CMakeLists.txt')
(new/'checks').mkdir()

def patch(s):
    s=s.replace('#include <fstream>','#include <fstream>\n#include <atomic>\n#include <std_srvs/Trigger.h>')
    s=s.replace('std::mutex mBuf;', '''// Admission and stop are serialized with SC detection; queues use mBuf.
std::atomic<bool> stopping{false}, lcdStopped{false};
std::mutex admissionMutex;
// Preserve ROS-time scheduling, but allow termination when /clock is frozen.
bool waitForTick(double hz) {
    const ros::Time begin=ros::Time::now();
    const ros::Time deadline=begin+ros::Duration(1.0/hz);
    while (!stopping && ros::ok()) {
        const auto now=ros::Time::now();
        if(now>=deadline || now<begin) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
}
std::mutex mBuf;''')
    s=s.replace('bool gtSAMgraphMade = false;', 'std::atomic<bool> gtSAMgraphMade{false};')
    s=s.replace('int recentIdxUpdated = 0;', 'std::atomic<int> recentIdxUpdated{0};')
    s=s.replace('// ref from gtsam\'s original code "dataset.cpp"\n    std::fstream stream(_filename.c_str(), std::fstream::out);\n    for(const auto& _pose6d: keyframePoses)', '// ref from gtsam\'s original code "dataset.cpp"\n    std::lock_guard<std::mutex> lock(mKF);\n    std::fstream stream(_filename.c_str(), std::fstream::out);\n    for(const auto& _pose6d: keyframePoses)')
    s=s.replace('odometryBuf.push(_laserOdometry);', 'if(!stopping) odometryBuf.push(_laserOdometry);')
    s=s.replace('fullResBuf.push(_laserCloudFullRes);', 'if(!stopping) fullResBuf.push(_laserCloudFullRes);')
    s=s.replace('gpsBuf.push(_gps);', 'if(!stopping) gpsBuf.push(_gps);')
    s=s.replace('while ( !odometryBuf.empty() && !fullResBuf.empty() )', 'while (true)')
    anchor='while (!odometryBuf.empty() && odometryBuf.front()->header.stamp.toSec() < fullResBuf.front()->header.stamp.toSec())'
    s=s.replace(anchor, 'if(odometryBuf.empty() || fullResBuf.empty()) { mBuf.unlock(); break; }\n            '+anchor)
    s=s.replace('} // process_pg', '} // process_pg',1)
    a=s.index('void process_pg('); b=s.index('} // process_pg',a)
    pg=s[a:b]
    pg=pg.replace('std::chrono::milliseconds dura(backendParameters.worker_sleep_ms);', 'if(stopping) break; // All available odom/cloud pairs have been drained.\n        std::chrono::milliseconds dura(backendParameters.worker_sleep_ms);')
    s=s[:a]+pg+s[b:]
    a=s.index('void performSCLoopClosure(');b=s.index('} // performSCLoopClosure',a)
    part=s[a:b]
    part=part.replace('{\n', '{\n    std::lock_guard<std::mutex> admission(admissionMutex);\n    if(stopping || !ros::ok()) return;\n    std::lock_guard<std::mutex> keyframes(mKF);\n',1)
    part=part.replace('mBuf.lock();', 'mBuf.lock();\n        if(stopping || !ros::ok()) { mBuf.unlock(); return; }')
    s=s[:a]+part+s[b:]
    s=s.replace('rate.sleep();', 'if(!waitForTick(rate.expectedCycleTime().toSec()>0 ? 1.0/rate.expectedCycleTime().toSec() : 1.0)) break;')
    # ICP worker drains only after detector has stopped producing.
    s=s.replace('while ( !scLoopICPBuf.empty() )', 'while (true)')
    a=s.index('void process_icp(');b=s.index('void process_viz_path(',a)
    part=s[a:b]
    warn=part.index('            if( scLoopICPBuf.size()')
    lock=part.index('            mBuf.lock();',warn)
    part=part[:warn]+part[lock:]
    part=part.replace('mBuf.lock();', 'mBuf.lock();\n            if(scLoopICPBuf.empty()) { mBuf.unlock(); break; }',1)
    part=part.replace('std::chrono::milliseconds dura(backendParameters.worker_sleep_ms);', 'if(stopping && lcdStopped) break;\n        std::chrono::milliseconds dura(backendParameters.worker_sleep_ms);')
    s=s[:a]+part+s[b:]
    end='\tros::spin();\n\n\treturn 0;'
    assert end in s
    s=s.replace(end, '''    bool quiesced=false;
    auto quiesce=[&]() {
        if(quiesced) return;
        {
            std::lock_guard<std::mutex> admission(admissionMutex);
            std::lock_guard<std::mutex> queues(mBuf);
            stopping=true;
            ROS_INFO("SCPGO_STOP_ADMISSION: no subsequent input or loop candidates admitted");
        }
        subLaserCloudFullRes.shutdown(); subLaserOdometry.shutdown(); subGPS.shutdown();
        lc_detection.join(); lcdStopped=true;
        isam_update.join(); viz_map.join(); viz_path.join();
        posegraph_slam.join(); icp_calculation.join();
        {
            std::lock_guard<std::mutex> graph(mtxPosegraph);
            // Consume remaining factors once; do not optimize an already-drained graph again.
            if(!gtSAMgraph.empty() || !initialEstimate.empty()) runISAM2opt();
            if(!isamCurrentEstimate.empty()) {
                saveOptimizedVerticesKITTIformat(isamCurrentEstimate, pgKITTIformat);
                saveOdometryVerticesKITTIformat(odomKITTIformat);
            }
        }
        pgTimeSaveStream.flush(); pgTimeSaveStream.close();
        {
            std::lock_guard<std::mutex> queues(mBuf);
            ROS_INFO_STREAM("SCPGO_QUIESCED: joined=6 remaining_odom=" << odometryBuf.size()
                << " remaining_cloud=" << fullResBuf.size() << " remaining_icp=" << scLoopICPBuf.size()
                << " vertices=" << isamCurrentEstimate.size());
        }
        quiesced=true;
    };
    auto serviceCallback=boost::function<bool(std_srvs::Trigger::Request&,std_srvs::Trigger::Response&)>(
        [&](std_srvs::Trigger::Request&,std_srvs::Trigger::Response& response) {
            quiesce(); response.success=true; response.message="Six workers joined; graph saved. Input admission is closed."; return true;
        });
    ros::ServiceServer quiesceService=nh.advertiseService("quiesce",serviceCallback);
    ros::spin();
    quiesce();
    delete isam;
    return 0;''')
    return s

manifest={}
for name,path in [('canonical',canonical),('diagnostic',new/'backend/src/laserPosegraphOptimization.cpp')]:
    before=path.read_text();after=patch(before)
    (H/(name+'-before.cpp')).write_text(before)
    (H/(name+'.patch')).write_text(''.join(difflib.unified_diff(before.splitlines(True),after.splitlines(True),fromfile=str(path),tofile=str(path))))
    path.write_text(after)
    manifest[name]={'path':str(path),'before_sha256':hashlib.sha256(before.encode()).hexdigest(),'after_sha256':hashlib.sha256(after.encode()).hexdigest()}
manifest['candidate']=str(new)
(H/'patch-manifest.json').write_text(json.dumps(manifest,indent=2))
print(json.dumps(manifest,indent=2))
