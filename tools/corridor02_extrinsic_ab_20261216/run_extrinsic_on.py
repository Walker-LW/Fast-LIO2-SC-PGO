"""Host launcher for Corridor02 B single-factor frontend test: extrinsic_est_en=true.

Reuses the immutable frozen b-direction-20261117-02-001 binary and controller.py
without modifying any C++ code or historical experiment directories.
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
    ref_run = base / "results/diagnosis/corridor02-b-direction-20261117-001"
    run = base / "results/diagnosis/corridor02-b-extrinsic-on-20261216-001"
    image = "sha256:f306a0ec73450db1aa499376f84c0aa56d1046069ceb435087bd46b54e7e6db5"
    queue = 10000
    mode = "record"

    assert not run.exists(), f"Preserve occupied result directory: {run}"
    assert (candidate / "build/fastlio_indoor").is_file(), "Missing frozen frontend binary"
    ref_yaml_path = ref_run / "config/frontend-expanded.yaml"
    assert ref_yaml_path.is_file(), "Missing reference frontend-expanded.yaml"

    run.mkdir(parents=True)
    for name in ["config", "checks", "raw", "diagnostics/direction", "Log", "PCD"]:
        (run / name).mkdir(parents=True, exist_ok=True)

    # Copy proven controller.py unchanged
    shutil.copyfile(ref_tools / "controller.py", run / "controller.py")

    # Single-factor YAML modification: ONLY /mapping/extrinsic_est_en: false -> true
    orig_text = ref_yaml_path.read_text(encoding="utf-8")
    target = "/mapping/extrinsic_est_en: false"
    replacement = "/mapping/extrinsic_est_en: true"
    assert orig_text.count(target) == 1, "Expected exactly one extrinsic_est_en: false line"
    new_text = orig_text.replace(target, replacement, 1)
    new_yaml_path = run / "config/frontend-expanded.yaml"
    new_yaml_path.write_text(new_text, encoding="utf-8")

    diff_lines = list(
        difflib.unified_diff(
            orig_text.splitlines(keepends=True),
            new_text.splitlines(keepends=True),
            fromfile="corridor02-b-direction-20261117-001/config/frontend-expanded.yaml",
            tofile="corridor02-b-extrinsic-on-20261216-001/config/frontend-expanded.yaml",
            n=2,
        )
    )
    (run / "config/config-diff.txt").write_text("".join(diff_lines), encoding="utf-8")
    print("=== Single-factor YAML diff ===", flush=True)
    print("".join(diff_lines), flush=True)

    # Copy reference expected-input.json for parser cross-check
    ref_expected = ref_run / "checks/expected-input.json"
    if ref_expected.exists():
        shutil.copyfile(ref_expected, run / "config/expected-from-first-attempt.json")

    manifest = {
        "experiment": "corridor02-b-extrinsic-on-20261216-001",
        "single_factor_change": "/mapping/extrinsic_est_en: false -> true",
        "reference_baseline_run": str(ref_run),
        "candidate": str(candidate),
        "run": str(run),
        "image": image,
        "binary_sha256": sha(candidate / "build/fastlio_indoor"),
        "reference_yaml_sha256": sha(ref_yaml_path),
        "new_yaml_sha256": sha(new_yaml_path),
        "controller_sha256": sha(run / "controller.py"),
        "backend_reused_not_rerun": True,
        "direction_recording": mode,
        "player_outgoing_queue": queue,
    }
    (run / "config/manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

    args = [
        "docker", "run",
        "--name", "corridor02-b-extrinsic-on-20261216-001",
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
    (run / "checks/command.json").write_text(json.dumps(args, indent=2) + "\n", encoding="utf-8")
    print(f"Launching isolated Docker replay into {run} ...", flush=True)
    with (run / "checks/container.log").open("w", encoding="utf-8") as f:
        p = subprocess.run(args, stdout=f, stderr=subprocess.STDOUT)
    print(json.dumps({"run": str(run), "returncode": p.returncode}), flush=True)
    sys.exit(p.returncode)


if __name__ == "__main__":
    main()
