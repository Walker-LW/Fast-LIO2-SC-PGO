from pathlib import Path
paths=[Path('/home/lw/slam-research/indoor_candidates/shutdown-20261112-001/backend/src/laserPosegraphOptimization.cpp'),Path('/home/lw/slam-research/fast_lio_ws/src/M3DGR/baseline_systems/Fast_LIO2_M3DGR/src/SC-PGO/src/laserPosegraphOptimization.cpp')]
for p in paths:
 s=p.read_text();a=s.index('bool waitForTick(');b=s.index('std::mutex mBuf;',a)
 s=s[:a]+'''class InterruptibleRate {
    ros::Time start_;
    ros::Duration period_;
public:
    explicit InterruptibleRate(double hz):start_(ros::Time::now()),period_(1.0/hz) {}
    bool sleep() {
        auto now=ros::Time::now();
        auto end=start_+period_;
        if(now<start_) end=now+period_;
        start_=end;
        if(now>end+period_) start_=now;
        while(!stopping && ros::ok()) {
            const auto current=ros::Time::now();
            if(current>=end || current<now) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return false;
    }
};
'''+s[b:]
 s=s.replace('ros::Rate rate(', 'InterruptibleRate rate(')
 s=s.replace('if(!waitForTick(rate.expectedCycleTime().toSec()>0 ? 1.0/rate.expectedCycleTime().toSec() : 1.0)) break;', 'if(!rate.sleep()) break;')
 s=s.replace('ROS_INFO("SCPGO_STOP_ADMISSION: no subsequent input or loop candidates admitted");','std::cout << "SCPGO_STOP_ADMISSION: no subsequent input or loop candidates admitted" << std::endl;')
 s=s.replace('ROS_INFO_STREAM("SCPGO_QUIESCED: joined=6 remaining_odom="', 'std::cout << "SCPGO_QUIESCED: joined=6 remaining_odom="').replace('<< " vertices=" << isamCurrentEstimate.size());','<< " vertices=" << isamCurrentEstimate.size() << std::endl;')
 p.write_text(s)
