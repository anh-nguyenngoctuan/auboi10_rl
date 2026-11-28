"""Chạy từ thư mục gốc bằng python -m scripts.train."""
import argparse
import json
import os
import subprocess
import sys
import uuid
from pathlib import Path
from time import perf_counter

import gymnasium as gym
import numpy as np
import torch
import yaml
from stable_baselines3 import PPO
from stable_baselines3.common.monitor import Monitor


class Timing(gym.Wrapper):
    """Đo thời gian đồng hồ thật cho reset và cho từng pha."""
    def __init__(self, env, directory):
        super().__init__(env)
        self.path = directory / "timing.jsonl"
        self.last_obs = None

    def log(self, **row):
        with self.path.open("a", encoding="utf-8") as stream:
            print(json.dumps(row, ensure_ascii=False), file=stream)

    def reset(self, **kwargs):
        start = perf_counter()
        obs, info = self.env.reset(**kwargs)
        self.last_obs = obs.copy()
        self.log(kind="reset", wall_s=perf_counter() - start)
        return obs, info

    def step(self, action):
        start = perf_counter()
        obs, reward, ended, truncated, info = self.env.step(action)
        if not np.isfinite(reward):
            raise ValueError("Reward không hữu hạn")
        self.last_obs = obs.copy()
        self.log(kind="step", wall_s=perf_counter() - start,
                 sim_s=info["seconds"], phase=info["phase"], reward=reward,
                 episode_dir=info["run_dir"], error=info["error"])
        return obs, reward, ended, truncated, info


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["nominal", "train"], required=True)
    parser.add_argument("--steps", type=int, required=True)
    parser.add_argument("--seed", type=int, default=13000)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--source", type=Path, default=(Path.cwd() / ".runtime/source"))
    parser.add_argument("--config", type=Path, default=Path("config/train.yaml"))
    parser.add_argument("--resume", type=Path)
    parser.add_argument("--small", action="store_true")
    args = parser.parse_args()
    cfg = yaml.safe_load(args.config.read_text())
    if args.small:
        cfg.update(n_steps=16, batch_size=8)
    n = cfg["n_steps"]
    if n < 2 or not 1 < cfg["batch_size"] <= n or n % cfg["batch_size"]:
        parser.error("batch_size phải > 1 và chia hết số bước trong rollout")
    if args.steps < n or args.steps % n:
        parser.error(f"--steps phải là bội dương của {n}")
    source = args.source.expanduser().resolve()
    for name in ["aubo_i10_sim.urdf", "pick_place_world.sdf", "robot_metadata.json"]:
        if not (source / name).is_file():
            parser.error(f"Thiếu asset: {source / name}")

    os.environ["ROS_DOMAIN_ID"] = "73"
    os.environ["GZ_PARTITION"] = "aubo_ppo_" + uuid.uuid4().hex
    from aubo_course.gazebo_backend import GazeboBackend
    from aubo_course.gazebo_env import GazeboEnv

    torch.set_num_threads(cfg["torch_threads"])
    out = args.out.expanduser().resolve()
    out.mkdir(parents=True, exist_ok=False)
    manifest = dict(mode=args.mode, seed=args.seed, steps_requested=args.steps,
                    source=str(source), resume=str(args.resume) if args.resume else None,
                    config=cfg, obs_size=34, action_size=3, python=sys.version)
    (out / "config.json").write_text(json.dumps(manifest, indent=2))
    with (out / "packages.txt").open("w") as stream:
        subprocess.run([sys.executable, "-m", "pip", "freeze"], stdout=stream, check=True)

    timed = Timing(GazeboEnv(GazeboBackend(source, gui=False), mode=args.mode), out)
    env = Monitor(timed, str(out / "episodes.monitor.csv"),
                  info_keywords=("is_success", "error"))
    try:
        if args.resume:
            model = PPO.load(args.resume, env=env, device="cpu")
            if model.n_steps != n or model.batch_size != cfg["batch_size"]:
                raise ValueError("Dùng lại cấu hình rollout/batch của checkpoint")
            model.set_random_seed(args.seed)
        else:
            model = PPO("MlpPolicy", env, device="cpu", verbose=1, seed=args.seed,
                        n_steps=n, batch_size=cfg["batch_size"],
                        learning_rate=cfg["learning_rate"], gamma=cfg["gamma"],
                        policy_kwargs={"net_arch": cfg["net_arch"]})

        initial = [p.detach().clone() for p in model.policy.parameters()]
        start = perf_counter()
        for _ in range(args.steps // n):
            model.learn(total_timesteps=n, reset_num_timesteps=False)
            path = out / f"ppo_{model.num_timesteps}_steps.zip"
            model.save(path)
            print("SAVED", path, flush=True)

        train_wall = perf_counter() - start
        final = out / "policy.zip"
        model.save(final)
        restored = PPO.load(final, device="cpu")
        obs = timed.last_obs
        action, _ = model.predict(obs, deterministic=True)
        t0 = perf_counter()
        for _ in range(50):
            reloaded_action, _ = restored.predict(obs, deterministic=True)
        avg_predict_ms = (perf_counter() - t0) * 1000 / 50
        if not env.action_space.contains(reloaded_action) or not np.allclose(action, reloaded_action):
            raise RuntimeError("Action sau nạp lại không hợp lệ hoặc khác trước khi lưu")
        delta = sum((p.detach() - old).square().sum().item()
                    for p, old in zip(model.policy.parameters(), initial)) ** 0.5
        result = dict(parameter_change_l2=delta, steps_added=args.steps, steps_total=model.num_timesteps,
                      train_wall_s=train_wall, wall_s_per_step=train_wall / args.steps,
                      predict_ms_mean=avg_predict_ms, load_ok=True)
        (out / "result.json").write_text(json.dumps(result, indent=2))
        print("PASS SAVE/LOAD", result, flush=True)
    finally:
        env.close()


if __name__ == "__main__":
    main()