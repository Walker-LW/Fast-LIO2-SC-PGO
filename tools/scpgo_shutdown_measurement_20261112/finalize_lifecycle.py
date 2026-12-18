from pathlib import Path
paths=[Path('/home/lw/slam-research/indoor_candidates/shutdown-20261112-001/backend/src/laserPosegraphOptimization.cpp'),Path('/home/lw/slam-research/fast_lio_ws/src/M3DGR/baseline_systems/Fast_LIO2_M3DGR/src/SC-PGO/src/laserPosegraphOptimization.cpp')]
for p in paths:
 raw=p.read_bytes();s=raw.decode().replace('\r\n','\n')
 s=s.replace('bool quiesced=false;', 'bool quiesced=false, queuesDrained=false;')
 s=s.replace('std::cout << "SCPGO_STOP_ADMISSION: no subsequent input or loop candidates admitted" << std::endl;', 'std::cout << "SCPGO_STOP_ADMISSION wall_ns=" << std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count() << std::endl;')
 s=s.replace('std::cout << "SCPGO_QUIESCED: joined=6 remaining_odom="', 'queuesDrained=odometryBuf.empty() && fullResBuf.empty() && scLoopICPBuf.empty();\n            std::cout << "SCPGO_QUIESCED: joined=6 remaining_odom="')
 s=s.replace('quiesce(); response.success=true; response.message="Six workers joined; graph saved. Input admission is closed."; return true;', 'quiesce(); response.success=queuesDrained; response.message=queuesDrained ? "Six workers joined; queues drained; graph saved. Input admission is closed." : "Six workers joined and available pairs saved, but unmatched odometry/cloud messages remain. Inspect remaining queue counts; do not mark input/output complete."; return true;')
 s=s.replace('"corridor02-indoor-B"','"shutdown-validation-20261112"')
 p.write_bytes(s.replace('\n','\r\n').encode() if b'\r\n' in raw else s.encode())
