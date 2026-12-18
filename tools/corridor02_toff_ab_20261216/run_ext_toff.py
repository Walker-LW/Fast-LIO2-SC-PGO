"""Host launcher for Plan B: Corridor02 B (extrinsic_est_en=true) + sub-frame time offset.

Single-factor change from corridor02-b-extrinsic-on-20261216-001:
  /common/time_offset_lidar_to_imu: 0.0 -> 0.0075 (+7.5 ms)

Sign derivation from laserMapping.cpp:342:
  msg->header.stamp = msg_in->header.stamp - time_diff_lidar_to_imu
  Observed regression: obs_dz = +0.07429 * imu_dwz (r=+0.3139) => delta = +7.43 ms.
  Matching lidar at t_L to raw IMU at t_L + delta requires time_offset_lidar_to_imu = +0.0075 s.
  (Falsifiable check: post-run obs_dz vs imu_dwz slope should drop toward 0.)
"""
from pathlib import Path
import difflib
import hashlib
import json
import shutil
import subprocess
import sys


def sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    here = Path(__file__).resolve().parent
    ref_tools = here.parent / "b_direction_diagnosis_20261117"
    base = Path("/home/lw/slam-research")
    candidate = base / "frontend_diagnostics/b-direction-20261117-02-001"
    ref_run = base / "results/diagnosis/corridor02-b-extrinsic-on-20261216-001"
    run = base / "results/diagnosis/corridor02-b-ext-toff-20261216-001"
    image = "sha256:f306a0ec73450db1aa499376f84c0aa56d1046069ceb435087bd46b54e7e6db5"
    queue = 10000
    mode = "record"

    assert not run.exists(), f"Preserve occupied result directory: {run}"
    assert (candidate / "build/fastlio_indoor").is_file()
    ref_yaml = ref_run / "config/frontend-expanded.yaml"
    assert ref_yaml.is_file()

    run.mkdir(parents=True)
    for d in ["config", "checks", "raw", "diagnostics/direction", "Log", "PCD"]:
        (run / d).mkdir(parents=True, exist_ok=True)

    shutil.copyfile(ref_tools / "controller.py", run / "controller.py")

    orig_text = ref_yaml.read_text(encoding="utf-8")
    target = "/common/time_offset_lidar_to_imu: 0.0\n"
    repl = "/common/time_offset_lidar_to_imu: 0.0075\n"
    assert orig_text.count(target) == 1
    new_text = orig_text.replace(target, repl, 1)

    new_yaml = run / "config/frontend-expanded.yaml"
    new_yaml.write_text(new_text, encoding="utf-8")

    diff_text = "".join(
        difflib.unified_diff(
            orig_text.splitlines(keepends=True),
            new_text.splitlines(keepends=True),
            fromfile="corridor02-b-extrinsic-on-20261216-001/config/frontend-expanded.yaml",
            tofile="corridor02-b-ext-toff-20261216-001/config/frontend-expanded.yaml",
            n=2,
        )
    )
    (run / "config/config-diff.txt").write_text(diff_text, encoding="utf-8")
    print("=== Plan B YAML diff ===", flush=True)
    print(diff_text, flush=True)

    ref_expected = ref_run / "config/expected-from-first-attempt.json"
    if ref_expected.exists():
        shutil.copyfile(ref_expected, run / "config/expected-from-first-attempt.json")

    manifest = {
        "experiment": "corridor02-b-ext-toff-20261216-001",
        "single_factor_change": "/common/time_offset_lidar_to_imu: 0.0 -> 0.0075",
        "reference_run": str(ref_run),
        "candidate": str(candidate),
        "run": str(run),
        "image": image,
        "binary_sha256": sha(candidate / "build/fastlio_indoor"),
        "new_yaml_sha256": sha(new_yaml),
        "controller_sha256": sha(run / "controller.py"),
        "direction_recording": mode,
        "player_outgoing_queue": queue,
    }
    (run / "config/manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")

    args = [
        "docker", "run",
        "--name", "corridor02-b-ext-toff-20261216-001",
        "--network", "none",
        "--user", "1000:1000",
        "--read-only",
        "--tmpfs", "/tmp:rw,size=1g",
        "-e", "HOME=/tmp",
        "-e", "ROS_HOME=/tmp/ros",
        "-e", "ROS_MASTER_URI=http://127.0.0.1:11311",
        "-e", "ROS_HOSTNAME=127.0.0.1",
    ]
    for source, target_dir, readonly in [
        (base / "fast_lio_ws", "/ws", True),
        (candidate, "/candidate", True),
        (run, "/run/scpgo", False),
        (run / "Log", "/candidate/frontend/Log", False),
        (run / "PCD", "/candidate/frontend/PCD", False),
        (base / "datasets", "/datasets", True),
    ]:
        args += ["--mount", f"type=bind,source={source},target={target_dir}" + (",readonly" if readonly else "")]

    args += [
        "--entrypoint", "/bin/bash", image, "-c",
        f"source /opt/ros/noetic/setup.bash && source /ws/devel/setup.bash && python3 /run/scpgo/controller.py 02 {queue} {mode}",
    ]
    (run / "checks/command.json").write_text(json.dumps(args, indent=2) + "\n")
    print(f"Launching Plan B isolated Docker replay into {run} ...", flush=True)
    with (run / "checks/container.log").open("w") as f:
        p = subprocess.run(args, stdout=f, stderr=subprocess.STDOUT)
    print(json.dumps({"run": str(run), "returncode": p.returncode}), flush=True)
    sys.exit(p.returncode)


if __name__ == "__main__":
    main()
