"""Đối chiếu result.json và manifest của đúng lượt ROS vừa chạy."""
import argparse
import hashlib
import json
from pathlib import Path

PHASES=["APPROACH","GRASP","LIFT","TRANSFER","PLACE","RETREAT"]
ROOT=Path(__file__).resolve().parents[1]


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("log",type=Path)
    cli.add_argument("--seed",type=int,default=5000)
    cli.add_argument("--plot-motion", action="store_true", help="Xuất đồ thị khớp từ lượt demo đã kiểm")
    a=cli.parse_args()
    lines=a.log.read_text(errors="replace").splitlines()
    completed=[s.split("DEMO success ",1)[1].strip() for s in lines if "DEMO success " in s]
    if len(completed)!=1:
        raise ValueError("Log cần có đúng một dòng DEMO success của lượt mới")
    run=Path(completed[0]).resolve()
    if run.parent!=ROOT/"results/ros_demo":
        raise ValueError(f"Thư mục kết quả ngoài bản đang kiểm: {run}")
    result=json.loads((run/"result.json").read_text())
    manifest=json.loads((run/"manifest.json").read_text())
    model=ROOT/"runs/ppo_dr_256_a/policy.zip"
    if (result["status"]!="success" or result["seed"]!=a.seed or
        result["fault_test"]!="none" or [d["phase"] for d in result["decisions"]]!=PHASES or
        not result.get("final") or Path(manifest["model"]).resolve()!=model or
        manifest["model_sha256"]!=hashlib.sha256(model.read_bytes()).hexdigest() or
        Path(manifest["assets"]).resolve()!=ROOT/f".runtime/ppo_dr_{a.seed}/assets"):
        raise ValueError("Kết quả, seed, pha, model hoặc assets khác lượt cần kiểm")
    if a.plot_motion:
        from types import SimpleNamespace
        import sys
        sys.path.insert(0, str(ROOT))
        from scripts.plot_results import motion_plots
        row = SimpleNamespace(raw=result["joint_logs"], method="ppo_dr", seed=a.seed)
        motion_plots(row, Path(manifest["assets"]) / "robot_metadata.json", run)
        print("Đồ thị chuyển động:", run / "03_motion.png", run / "04_jerk_limits.png")
    print("DEMO_CHECK_OK", "seed", a.seed, "6 pha", "final",result["final"])


if __name__=="__main__":
    try:
        main()
    except (OSError,ValueError,KeyError) as e:
        raise SystemExit(f"DEMO_CHECK_FAILED: {e}") from e
