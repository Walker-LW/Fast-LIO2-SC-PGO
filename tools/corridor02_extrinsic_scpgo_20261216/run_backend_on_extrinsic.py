"""Host launcher for SC-PGO backend linked to extrinsic_est_en=true frontend output."""
from pathlib import Path
import hashlib
import json
import shutil
import subprocess
import sys


def sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    here = Path(__file__).resolve().parent
    base = Path("/home/lw/slam-research")
    backend_cand = base / "indoor_candidates/shutdown-20261112-001"
    ref_b = base / "results/scpgo/scpgo-corridor02-indoor-b-20261111-001"
    frontend_run = base / "results/diagnosis/corridor02-b-extrinsic-on-20261216-001"
    run = base / "results/scpgo/scpgo-corridor02-extrinsic-on-20261216-001"
    image = "sha256:f306a0ec73450db1aa499376f84c0aa56d1046069ceb435087bd46b54e7e6db5"

    assert not run.exists(), f"Preserve occupied result directory: {run}"
    assert (backend_cand / "build_backend/pgo_indoor").is_file()
    assert (ref_b / "config/backend-expanded.yaml").is_file()
    assert (frontend_run / "raw/interfaces_0.bag").is_file()

    run.mkdir(parents=True)
    for d in ["config", "checks", "raw", "diagnostics", "backend/Scans"]:
        (run / d).mkdir(parents=True, exist_ok=True)

    shutil.copyfile(here / "controller_backend.py", run / "controller_backend.py")
    shutil.copyfile(ref_b / "config/backend-expanded.yaml", run / "config/backend-expanded.yaml")

    manifest = {
        "experiment": "scpgo-corridor02-extrinsic-on-20261216-001",
        "frontend_source": str(frontend_run),
        "backend_candidate": str(backend_cand),
        "backend_binary_sha256": sha(backend_cand / "build_backend/pgo_indoor"),
        "backend_config_sha256": sha(run / "config/backend-expanded.yaml"),
        "backend_config_source": str(ref_b / "config/backend-expanded.yaml"),
        "image": image,
    }
    (run / "config/manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")

    args = [
        "docker", "run",
        "--name", "scpgo-corridor02-extrinsic-on-20261216-001",
        "--network", "none",
        "--user", "1000:1000",
        "--read-only",
        "--tmpfs", "/tmp:rw,size=1g",
        "-e", "HOME=/tmp",
        "-e", "ROS_HOME=/tmp/ros",
        "-e", "ROS_MASTER_URI=http://127.0.0.1:11311",
        "-e", "ROS_HOSTNAME=127.0.0.1",
        "--mount", f"type=bind,source={base / 'fast_lio_ws'},target=/ws,readonly",
        "--mount", f"type=bind,source={backend_cand},target=/backend_candidate,readonly",
        "--mount", f"type=bind,source={frontend_run / 'raw'},target=/frontend_raw,readonly",
        "--mount", f"type=bind,source={run},target=/run/scpgo",
        "--entrypoint", "/bin/bash", image, "-c",
        "source /opt/ros/noetic/setup.bash && source /ws/devel/setup.bash && python3 /run/scpgo/controller_backend.py",
    ]
    (run / "checks/command.json").write_text(json.dumps(args, indent=2) + "\n")
    print(f"Launching SC-PGO backend replay into {run} ...", flush=True)
    with (run / "checks/container.log").open("w") as f:
        p = subprocess.run(args, stdout=f, stderr=subprocess.STDOUT)
    print(json.dumps({"run": str(run), "returncode": p.returncode}), flush=True)
    sys.exit(p.returncode)


if __name__ == "__main__":
    main()
