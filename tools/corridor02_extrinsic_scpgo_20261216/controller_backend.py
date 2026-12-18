"""Isolated SC-PGO backend controller replaying frozen extrinsic-on frontend bags."""
from pathlib import Path
import json
import signal
import subprocess
import sys
import time
import rosbag
import rosgraph
import rospy
import yaml
from rosgraph_msgs.msg import Clock


def main():
    R = Path("/run/scpgo")
    raw_in = Path("/frontend_raw")
    bags = sorted(str(p) for p in raw_in.glob("interfaces*.bag"))
    assert bags, "No frontend interface bags found"

    processes = []
    handles = []

    def save(name, obj):
        (R / "checks" / name).write_text(json.dumps(obj, indent=2) + "\n")

    def spawn(name, args):
        f = (R / "checks" / f"{name}.log").open("wb")
        handles.append(f)
        p = subprocess.Popen(args, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append((name, p))
        return p

    def stop(p, timeout=30):
        if p.poll() is not None:
            return p.returncode
        p.send_signal(signal.SIGINT)
        try:
            return p.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            p.send_signal(signal.SIGTERM)
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
            raise RuntimeError("Process needed shutdown escalation")

    # Inspect input bags
    first_t, last_t = None, None
    counts = {"/Odometry": 0, "/cloud_registered_body": 0}
    for bp in bags:
        with rosbag.Bag(bp, "r") as b:
            st, et = b.get_start_time(), b.get_end_time()
            first_t = st if first_t is None else min(first_t, st)
            last_t = et if last_t is None else max(last_t, et)
            info = b.get_type_and_topic_info().topics
            for k in counts:
                if k in info:
                    counts[k] += info[k].message_count
    save("expected-frontend-input.json", {"bags": bags, "counts": counts, "start_s": first_t, "end_s": last_t})

    master = spawn("master", ["roscore"])
    for _ in range(100):
        try:
            rosgraph.Master("/scpgo_setup").getPid()
            break
        except Exception:
            time.sleep(0.1)
    else:
        raise RuntimeError("Master unavailable")

    rospy.init_node("scpgo_controller", anonymous=False, disable_signals=True)
    rospy.set_param("/use_sim_time", True)
    params = yaml.safe_load((R / "config/backend-expanded.yaml").read_text())
    for k, v in params.items():
        rospy.set_param(k, v)
    save("actual-backend-parameters.json", {k: rospy.get_param(k) for k in params})

    clock_val = [None]
    rospy.Subscriber("/clock", Clock, lambda m: clock_val.__setitem__(0, m.clock.to_sec()), queue_size=100)

    backend = spawn(
        "backend",
        [
            "/backend_candidate/build_backend/pgo_indoor",
            "__name:=alaserPGO",
            "__ns:=/scpgo",
            "/velodyne_cloud_registered_local:=/cloud_registered_body",
            "/aft_mapped_to_init:=/Odometry",
            "/gps/fix:=/scpgo/unused_gps",
        ],
    )
    record = spawn(
        "record",
        [
            "/opt/ros/noetic/lib/rosbag/record",
            "--buffsize", "128",
            "-O", "/run/scpgo/raw/backend_outputs.bag",
            "/aft_pgo_odom", "/aft_pgo_path", "/aft_pgo_map", "/clock",
            "__name:=pgo_record",
        ],
    )

    try:
        for _ in range(200):
            _, subs, _ = rosgraph.Master("/scpgo_setup").getSystemState()
            subs = dict(subs)
            if "/scpgo/alaserPGO" in subs.get("/Odometry", []) and "/scpgo/alaserPGO" in subs.get("/cloud_registered_body", []):
                break
            assert backend.poll() is None and record.poll() is None, "Process exited during startup"
            time.sleep(0.1)
        else:
            raise RuntimeError("Backend subscription readiness failed")

        time.sleep(1.0)
        play = spawn(
            "player",
            [
                "/opt/ros/noetic/lib/rosbag/play",
                "--clock", "--hz", "100", "--delay", "2", "--keep-alive",
                "--queue", "10000", "-r", "1.0",
                *bags,
                "--topics", "/Odometry", "/cloud_registered_body",
                "__name:=pgo_input",
            ],
        )

        started = time.monotonic()
        max_wall = (last_t - first_t) + 150.0
        while True:
            assert backend.poll() is None and record.poll() is None and play.poll() is None, "Process exited unexpectedly"
            if clock_val[0] is not None and clock_val[0] >= last_t + 15.0:
                break
            assert time.monotonic() - started < max_wall, "Backend replay timeout"
            time.sleep(2.0)

        # Clean shutdown: backend first (with shutdown fix), then recorder and player
        backend_code = stop(backend, timeout=45)
        assert backend_code == 0, f"Backend exit code: {backend_code}"
        time.sleep(1.0)
        record_code = stop(record, timeout=20)
        play_code = stop(play, timeout=20)
        assert record_code == 0, f"Recorder exit code: {record_code}"
        assert not list((R / "raw").glob("*.active")), "Active bag remains"

        save(
            "closed.json",
            {
                "status": "CLOSED_CLEAN_PENDING_AUDIT",
                "backend_exit": backend_code,
                "recorder_exit": record_code,
                "player_exit": play_code,
                "elapsed_s": time.monotonic() - started,
                "clock_before_stop": clock_val[0],
                "bag_end_s": last_t,
                "tail_margin_s": clock_val[0] - last_t,
            },
        )
        print("SCPGO_EXTRINSIC_ON_CLOSED", flush=True)
    except Exception as e:
        save("failure.json", {"exception": repr(e), "wall_ns": time.time_ns()})
        raise
    finally:
        for name, p in reversed(processes):
            try:
                stop(p, 30 if name == "backend" else 10)
            except Exception as e:
                print("CLEANUP_FAILURE", name, repr(e), flush=True)
        for f in handles:
            f.close()


if __name__ == "__main__":
    main()
