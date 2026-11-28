import argparse
import hashlib
import json
import os
from pathlib import Path
from time import monotonic
from uuid import uuid4

import numpy as np


def write_json(path, value):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(value, ensure_ascii=False, indent=2,
                               allow_nan=False), encoding="utf-8")
    temp.replace(path)


def run_episode(env, model, seed):
    from aubo_course.policy_node import choose_action

    start = monotonic()
    obs, reset_info = env.reset(seed=seed)
    phases = []
    while True:
        if model is None:
            action = np.array([0, 0, -1], dtype=np.float32)
        else:
            action = choose_action(model, obs)

        obs_in = obs.tolist()
        obs, reward, ended, truncated, info = env.step(action)
        phases.append(dict(phase=info["phase"], obs_in=obs_in, action=action.tolist(),
                           scale=info["duration_scale"], reward=float(reward),
                           sim_s=info["seconds"], jerk_cost=info["jerk_cost"],
                           limit_cost=info["limit_cost"]))
        if ended or truncated:
            break

    run_dir = Path(info["run_dir"])
    final = json.loads((run_dir / "summary.json").read_text()) if (run_dir / "summary.json").exists() else {}
    return dict(seed=seed, success=bool(info["is_success"]), error=info["error"],
                reward=sum(p["reward"] for p in phases),
                sim_s=sum(p["sim_s"] for p in phases), wall_s=monotonic() - start,
                final=final.get("final"), domain=reset_info["domain"],
                sensor_seed=reset_info["sensor_seed"], run_dir=str(run_dir),
                phases=phases)


def validation_seeds(first, count, mode):
    from aubo_course.domain import sample_domain

    selected = []
    seed = first
    while len(selected) < count:
        if mode == "stress":
            domain = sample_domain(np.random.default_rng(seed), "train")
            if domain["mass"] < 0.155 or domain["delay"] < 0.060:
                seed += 1
                continue
        selected.append(seed)
        seed += 1
    return selected


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--source", type=Path, default=(Path.cwd() / ".runtime/source"))
    p.add_argument("--nominal", type=Path, default=Path("runs/pilot_256_a/policy.zip"))
    p.add_argument("--dr", type=Path, default=Path("runs/ppo_dr_256_a/policy.zip"))
    p.add_argument("--mode", choices=["randomized", "nominal", "stress"], default="randomized")
    p.add_argument("--seed", type=int, default=5000)
    p.add_argument("--episodes", type=int, default=1, help="Số seed cho mỗi phương án")
    p.add_argument("--out", type=Path, default=Path("runs/validation/validation_set"))
    args = p.parse_args()
    if args.episodes < 1 or args.seed < 0:
        p.error("Cần episodes >= 1 và seed >= 0")

    os.environ["ROS_DOMAIN_ID"] = "73"
    os.environ["GZ_PARTITION"] = "aubo_eval_" + uuid4().hex
    from aubo_course.gazebo_backend import GazeboBackend
    from aubo_course.gazebo_env import GazeboEnv
    from aubo_course.policy_node import load_policy

    paths = {"ppo_nominal": args.nominal, "ppo_dr": args.dr}
    args.out.mkdir(parents=True, exist_ok=True)
    manifest = dict(mode=args.mode, first_seed=args.seed, source=str(args.source.resolve()),
                    models={k: hashlib.sha256(v.read_bytes()).hexdigest()
                            for k, v in paths.items()})
    cfg = args.out / "manifest.json"
    if cfg.exists() and json.loads(cfg.read_text()) != manifest:
        p.error("Model, mode, source hoặc seed đầu đã đổi. Hãy chọn --out mới.")
    write_json(cfg, manifest)

    models = {"baseline": None, **{k: load_policy(v) for k, v in paths.items()}}
    gym_mode = "nominal" if args.mode == "nominal" else "train"
    env = GazeboEnv(GazeboBackend(args.source, gui=False), mode=gym_mode)
    scores = {k: 0 for k in models}
    try:
        for seed in validation_seeds(args.seed, args.episodes, args.mode):
            reference = None
            for name, model in models.items():
                path = args.out / f"{name}_{seed}.json"
                if path.exists():
                    row = json.loads(path.read_text())
                else:
                    print(f"Đang chạy {name}, seed {seed}", flush=True)
                    row = run_episode(env, model, seed)
                    write_json(path, row)
                scenario = (row["domain"], row["sensor_seed"])
                if reference is not None and reference != scenario:
                    raise RuntimeError(f"Ba phương án nhận điều kiện khác nhau ở seed {seed}")
                reference = scenario
                scores[name] += int(row["success"])
                print(name, seed, "success =", row["success"], row["error"], flush=True)
    finally:
        env.close()
    for name, wins in scores.items():
        print(f"{name}: {wins}/{args.episodes} thành công")


if __name__ == "__main__":
    main()