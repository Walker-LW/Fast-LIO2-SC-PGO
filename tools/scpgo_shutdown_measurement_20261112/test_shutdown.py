"""Real ROS/backend lifecycle tests; synthetic clouds test control flow only."""
import os, time, json, signal, subprocess, hashlib, math, re
from pathlib import Path
import rospy, rosnode, rosparam
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointField
from sensor_msgs import point_cloud2
from std_msgs.msg import Header
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger
O=Path('/candidate/checks')/('lifecycle-'+str(time.time_ns()));O.mkdir()
master=subprocess.Popen(['roscore'],stdout=(O/'master.log').open('w'),stderr=subprocess.STDOUT)
def wait(fn, timeout=20):
    until=time.monotonic()+timeout
    while time.monotonic()<until:
        if fn():return
        time.sleep(.02)
    raise TimeoutError(str(fn))
def ready():
    try:return '/rosout' in rosnode.get_node_names()
    except Exception:return False
try:
    wait(ready)
    rospy.set_param('/use_sim_time',True)
    rospy.init_node('shutdown_probe',disable_signals=True)
    clock=rospy.Publisher('/clock',Clock,queue_size=10,latch=True)
    fields=[PointField(k,4*i,PointField.FLOAT32,1) for i,k in enumerate(['x','y','z','intensity'])]
    points=[(8*math.cos(i*.17)+.01*(i%11),8*math.sin(i*.17),.05*(i%57),float(i%255)) for i in range(1600)]
    reports=[]
    modes=['idle_frozen_kill','pending_graph_frozen_quiesce','already_drained_quiesce','unmatched_input_quiesce','active_icp_kill','active_icp_quiesce']
    for mode in modes:
        d=O/mode;d.mkdir();(d/'backend').mkdir();(d/'diagnostics').mkdir()
        if rospy.has_param('/scpgo'):rospy.delete_param('/scpgo')
        for params,ns in rosparam.load_file('/original/config/backend-expanded.yaml'):
            rosparam.upload_params(ns,params)
        rospy.set_param('/scpgo/save_directory',str(d/'backend')+'/')
        rospy.set_param('/indoor/diagnostic_directory',str(d/'diagnostics'))
        clock.publish(Clock(rospy.Time(100)))
        log=(d/'console.log').open('w')
        odom=rospy.Publisher('/aft_mapped_to_init',Odometry,queue_size=1000,tcp_nodelay=True)
        cloud=rospy.Publisher('/velodyne_cloud_registered_local',point_cloud2.PointCloud2,queue_size=1000,tcp_nodelay=True)
        p=subprocess.Popen(['/candidate/build_backend/pgo_indoor','__ns:=/scpgo','__name:=alaserPGO'],stdout=log,stderr=subprocess.STDOUT)
        wait(lambda: '/scpgo/alaserPGO' in rosnode.get_node_names())
        rospy.wait_for_service('/scpgo/quiesce',timeout=10)
        wait(lambda: odom.get_num_connections()==1 and cloud.get_num_connections()==1)
        clock.publish(Clock(rospy.Time(100)))
        time.sleep(.15)
        def events():
            f=d/'diagnostics/backend.jsonl'
            return [json.loads(s) for s in f.read_text().splitlines()] if f.exists() else []
        count=0
        if mode!='idle_frozen_kill':
            count=65 if mode.startswith('active_icp') else 8
            for i in range(count):
                stamp=rospy.Time(100+i,1000)
                a=Odometry();a.header.stamp=stamp;a.pose.pose.orientation.w=1.;a.pose.pose.position.x=i*1.1
                odom.publish(a);cloud.publish(point_cloud2.create_cloud(Header(stamp=stamp,frame_id='body'),fields,points))
                time.sleep(.006)
            wait(lambda:len([e for e in events() if e['event']=='pg_pair'])==count,40)
        if mode=='unmatched_input_quiesce':
            a=Odometry();a.header.stamp=rospy.Time(300);a.pose.pose.orientation.w=1.;odom.publish(a);time.sleep(.1)
        if mode=='already_drained_quiesce':
            clock.publish(Clock(rospy.Time(101)))
            wait(lambda:any(e['event']=='isam_update' for e in events()))
            wait(lambda:(d/'backend/optimized_poses.txt').exists())
            time.sleep(.05)
            updates_before=sum(e['event']=='isam_update' for e in events())
        if mode.startswith('active_icp'):
            # Run one normal simulated-time tick, then request stop with ICP admitted.
            for i in range(1,12):
                clock.publish(Clock(rospy.Time(100+i)))
                time.sleep(.04)
                if any(e['event']=='loop_enqueued' for e in events()):break
            wait(lambda:any(e['event']=='loop_enqueued' for e in events()),10)
        started=time.monotonic()
        stop_request_wall_ns=time.time_ns()
        if mode.endswith('quiesce'):
            rospy.wait_for_service('/scpgo/quiesce',timeout=10)
            response=rospy.ServiceProxy('/scpgo/quiesce',Trigger)();assert response.success==(mode!='unmatched_input_quiesce')
            before=[(e.get('previous'),e.get('current')) for e in events() if e['event']=='loop_enqueued']
            sha=lambda:{f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in (d/'backend').glob('*.txt')}
            saved=sha()
            # Quiesce is idempotent; advancing clock and late input must admit nothing.
            clock.publish(Clock(rospy.Time(200)));odom.publish(Odometry());time.sleep(.15)
            assert rospy.ServiceProxy('/scpgo/quiesce',Trigger)().success==(mode!='unmatched_input_quiesce')
            assert saved==sha()
            assert before==[(e.get('previous'),e.get('current')) for e in events() if e['event']=='loop_enqueued']
        rosnode.kill_nodes(['/scpgo/alaserPGO'])
        code=p.wait(timeout=30);log.close();assert code==0,code
        es=events();counts={k:sum(e['event']==k for e in es) for k in ['pg_pair','loop_enqueued','loop_dequeued','icp','loop_factor_added','loop_factor_consumed']}
        assert counts['pg_pair']==count,counts
        assert counts['loop_enqueued']==counts['loop_dequeued']==counts['icp'],counts
        assert counts['loop_factor_added']==counts['loop_factor_consumed'],counts
        if mode=='already_drained_quiesce':assert sum(e['event']=='isam_update' for e in es)==updates_before
        if mode.startswith('active_icp'):assert any(e['event']=='icp' and e['wall_ns']>stop_request_wall_ns for e in es),'ICP must actually be in-flight at the stop request'
        if count:
            assert len((d/'backend/optimized_poses.txt').read_text().splitlines())==count
            assert len((d/'backend/times.txt').read_text().splitlines())==count
            assert len(list((d/'backend/Scans').glob('*.pcd')))==count
        txt=(d/'console.log').read_text()
        assert 'SCPGO_QUIESCED: joined=6' in txt and 'terminate called' not in txt
        assert 'remaining_icp=0' in txt
        barrier=int(re.search(r'SCPGO_STOP_ADMISSION wall_ns=(\d+)',txt)[1])
        assert all(e['wall_ns']<barrier for e in es if e['event']=='loop_enqueued')
        if mode=='unmatched_input_quiesce':assert 'remaining_odom=1 remaining_cloud=0' in txt
        reports.append(dict(case=mode,exit_code=code,counts=counts,stop_request_wall_ns=stop_request_wall_ns,admission_barrier_wall_ns=barrier,stop_wall_seconds=time.monotonic()-started,pass_=True))
        (O/'report.json').write_text(json.dumps(reports,indent=2))
        print(mode,'PASS',counts,flush=True)
        odom.unregister();cloud.unregister()
        time.sleep(.1)
finally:
    master.send_signal(signal.SIGINT)
    try:master.wait(timeout=10)
    except subprocess.TimeoutExpired:master.kill();master.wait()
