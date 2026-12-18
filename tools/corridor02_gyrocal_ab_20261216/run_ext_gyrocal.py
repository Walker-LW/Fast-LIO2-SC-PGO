"""Host launcher for Plan A: Corridor02 B (extrinsic_est_en=true) + gyro covariance calibration.

Single-group change from corridor02-b-extrinsic-on-20261216-001:
  /mapping/gyr_cov:   0.1    -> 0.001    (~20x safety margin over measured static var 4.8e-5)
  /mapping/b_gyr_cov: 0.0001 -> 0.000001 (prevents 1s bg_z collapse during wall-facing turns)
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
    run = base / "results/diagnosis/corridor02-b-ext-gyrocal-20261216-001"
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
    assert orig_text.count("/mapping/gyr_cov: 0.1\n") == 1
    assert orig_text.count("/mapping/b_gyr_cov: 0.0001\n") == 1
    new_text = orig_text.replace("/mapping/gyr_cov: 0.1\n", "/mapping/gyr_cov: 0.001\n", 1)
    new_text = new_text.replace("/mapping/b_gyr_cov: 0.0001\n", "/mapping/b_gyr_cov: 1.0e-06\n", 1)

    new_yaml = run / "config/frontend-expanded.yaml"
    new_yaml.write_text(new_text, encoding="utf-8")

    diff_text = "".join(
        difflib.unified_diff(
            orig_text.splitlines(keepends=True),
            new_text.splitlines(keepends=True),
            fromfile="corridor02-b-extrinsic-on-20261216-001/config/frontend-expanded.yaml",
            tofile="corridor02-b-ext-gyrocal-20261216-001/config/frontend-expanded.yaml",
            n=2,
        )
    )
    (run / "config/config-diff.txt").write_text(diff_text, encoding="utf-8")
    print("=== Plan A YAML diff ===", flush=True)
    print(diff_text, flush=True)

    ref_expected = ref_run / "config/expected-from-first-attempt.json"
    if ref_expected.exists():
        shutil.copyfile(ref_expected, run / "config/expected-from-first-attempt.json")

    manifest = {
        "experiment": "corridor02-b-ext-gyrocal-20261216-001",
        "changes_from_extrinsic_on": {
            "/mapping/gyr_cov": "0.1 -> 0.001",
            "/mapping/b_gyr_cov": "0.0001 -> 1.0e-06",
        },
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
        "--name", "corridor02-b-ext-gyrocal-20261216-001",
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
    print(f"Launching Plan A isolated Docker replay into {run} ...", flush=True)
    with (run / "checks/container.log").open("w") as f:
        p = subprocess.run(args, stdout=f, stderr=subprocess.STDOUT)
    print(json.dumps({"run": str(run), "returncode": p.returncode}), flush=True)
    sys.exit(p.returncode)


if __name__ == "__main__":
    main()
