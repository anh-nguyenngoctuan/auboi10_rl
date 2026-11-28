"""Tổng hợp test độc lập. Chạy từ thư mục gốc bằng python -m scripts.plot_results."""
from pathlib import Path
import json
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from aubo_course.kinematics import JOINT_NAMES, read_joint_limits

root = Path("runs/test/held_out")
tables = Path("results")
figs = Path("docs/figures/evaluation")
methods = ("baseline", "ppo_nominal", "ppo_dr")


def wilson(k, n):
    p, z = k / n, 1.96
    center = p + z*z/(2*n)
    radius = z * np.sqrt(p*(1-p)/n + z*z/(4*n*n))
    return 100 * np.array([center-radius, center+radius]) / (1+z*z/n)


def six(frame, key):
    return frame[[f"{key}_{i}" for i in range(6)]].to_numpy(float)


def trace(folder, metadata=None):
    path = folder / "joints.csv"
    if not path.exists():
        return []
    df = pd.read_csv(path)
    if df.empty:
        return []
    if metadata is None:
        metadata = folder / "assets" / "robot_metadata.json"
    if not metadata.is_file():
        # Older recorded traces can use a different metadata filename.
        candidates = list((folder / "assets").glob("*_metadata.json"))
        if len(candidates) != 1:
            raise ValueError(f"Cần đúng một tệp metadata của lượt {folder}")
        metadata = candidates[0]
    meta = json.loads(metadata.read_text())
    lo, hi = read_joint_limits(meta["source_urdf"])
    parts = []
    # Tách tại mỗi đoạn mới để không lấy đạo hàm qua chỗ dừng/đổi waypoint.
    for _, block in df.groupby(df.segment.ne(df.segment.shift()).cumsum(), sort=False):
        t = block.sim_time.to_numpy(float)
        if not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
            raise ValueError(f"Timestamp không hợp lệ: {path}, {block.segment.iloc[0]}")
        q, v = six(block, "q"), six(block, "v")
        a = np.full_like(v, np.nan)
        j = np.full_like(v, np.nan)
        if len(t) >= 5:
            raw_a = np.gradient(v, t, axis=0, edge_order=2)
            a[2:-2] = raw_a[2:-2]
            j[2:-2] = np.gradient(raw_a, t, axis=0, edge_order=2)[2:-2]
        parts.append(dict(t=t, q=q, v=v, a=a, j=j, qref=six(block,"q_ref"),
                          vref=six(block,"v_ref"), aref=six(block,"a_ref"),
                          jref=six(block,"j_ref"), margin=np.minimum(q-lo, hi-q)))
    return parts


def trace_metrics(parts):
    if not parts:
        return {}
    m = np.concatenate([p["margin"] for p in parts])
    err = np.concatenate([p["q"]-p["qref"] for p in parts])
    metrics = dict(tracking_rms_rad=np.sqrt(np.mean(err**2)),
                   margin_min_rad=m.min(), outside_joint_samples=int((m<0).sum()))
    for key in ("v","a","j"):
        vals = np.concatenate([p[key] for p in parts])
        vals = vals[np.isfinite(vals)]
        if vals.size:
            metrics[key+"_peak_abs"] = np.abs(vals).max()
            metrics[key+"_rms"] = np.sqrt(np.mean(vals**2))
    return metrics


def episode_table():
    rows = []
    for method in methods:
        for path in sorted(root.glob(method+"_*.json")):
            if not re.fullmatch(method+r"_\d+", path.stem):
                continue
            r = json.loads(path.read_text())
            final = r["final"] or {}
            parts = trace(Path(r["run_dir"]))
            rows.append(dict(method=method, seed=r["seed"], ok=r["success"],
                             last_phase=r["phases"][-1]["phase"] if r["phases"] else "",
                             error=r["error"], sim_s=r["sim_s"], wall_s=r["wall_s"],
                             xy_mm=1000*final.get("xy_error_m", np.nan),
                             z_mm=1000*final.get("z_error_m", np.nan),
                             raw=r["run_dir"], trace_ok=bool(parts), **trace_metrics(parts)))
    if not rows:
        raise SystemExit("Chưa có JSON episode trong runs/test/held_out")
    return pd.DataFrame(rows)


def summary_table(df):
    rows = []
    for method, g in df.groupby("method", sort=False):
        good = g[g.ok]
        n, k = len(g), len(good)
        low, high = wilson(k,n)
        row = dict(method=method, n=n, success=k, failed=n-k, success_pct=100*k/n,
                   low95=low, high95=high, success_sim_s=good.sim_s.mean(),
                   success_xy_mm=good.xy_mm.mean(), success_z_mm=good.z_mm.mean(),
                   n_trace=int(g.trace_ok.sum()))
        for key in ("tracking_rms_rad","v_rms","a_rms","j_rms"):
            row["mean_episode_"+key] = g[key].mean() if key in g else np.nan
        for key in ("v_peak_abs","a_peak_abs","j_peak_abs"):
            row[key] = g[key].max() if key in g else np.nan
        if "outside_joint_samples" in g:
            row["outside_joint_samples"] = g.outside_joint_samples.sum(min_count=1)
        rows.append(row)
    return pd.DataFrame(rows)


def finish(fig, name, output_dir=None):
    fig.tight_layout()
    fig.savefig((output_dir or figs)/name, dpi=150)
    plt.close(fig)


def group_plots(table):
    fig, ax = plt.subplots()
    for run in ("pilot_256_a", "ppo_dr_256_a"):
        mon = pd.read_csv(Path("runs")/run/"episodes.monitor.csv", comment="#")
        ax.plot(mon.l.cumsum(), mon.r, marker=".", label=run)
    ax.set(xlabel="PPO steps (cumulative)", ylabel="Episode reward")
    ax.legend()
    finish(fig,"01_reward.png")

    fig, ax = plt.subplots()
    xs=np.arange(len(table))
    ax.bar(xs,table.success_pct)
    ax.vlines(xs, table.low95, table.high95, color="black", label="Wilson 95%")
    ax.set_xticks(xs, [f"{r.method}\n{r.success}/{r.n}" for r in table.itertuples()])
    ax.set(ylabel="Success (%)", ylim=(0,105))
    ax.legend()
    finish(fig,"02_success.png")


def motion_plots(row, metadata=None, output_dir=None):
    parts = trace(Path(row.raw), metadata)
    if not parts:
        raise ValueError(f"Thiếu trace chuyển động: {row.raw}")
    origin = parts[0]["t"][0]
    dt = np.concatenate([np.diff(p["t"]) for p in parts])
    hz = 1/np.median(dt) if len(dt) else np.nan
    for name, keys, units in [
        ("03_motion.png", ("q","v","a"), ("rad","rad/s","rad/s²")),
        ("04_jerk_limits.png", ("j","margin"), ("rad/s³","rad"))
    ]:
        fig, axes = plt.subplots(6,len(keys),figsize=(5*len(keys),13),sharex=True)
        for i, joint in enumerate(JOINT_NAMES):
            for col, (key, unit) in enumerate(zip(keys,units)):
                ax = axes[i,col]
                for p in parts:
                    ax.plot(p["t"]-origin,p[key][:,i],color="C0",lw=.8)
                    if key != "margin":
                        ax.plot(p["t"]-origin,p[key+"ref"][:,i],"--",color="C1",lw=.8)
                if key == "margin":
                    ax.axhline(0,color="gray",ls=":")
                if i == 0:
                    ax.set_title(f"{key} [{unit}]")
                if col == 0:
                    ax.set_ylabel(joint)
                if i == 5:
                    ax.set_xlabel("Simulation time [s]")
        fig.suptitle(f"{row.method}, seed {row.seed}, 1/median(dt)={hz:.1f} Hz\n"
                     "Blue: measured or derived; orange dashed: command; margin: measured",fontsize=11)
        finish(fig,name,output_dir)


def main():
    tables.mkdir(exist_ok=True)
    figs.mkdir(parents=True,exist_ok=True)
    df = episode_table()
    df.to_csv(tables/"episodes.csv",index=False)
    summary = summary_table(df)
    summary.to_csv(tables/"summary.csv",index=False)
    print(summary[["method","n","success","failed","success_pct","low95","high95"]].to_string(index=False))
    sets = [set(df.loc[df.method==m, "seed"]) for m in methods]
    if not all(s==sets[0] for s in sets):
        print("Chưa đủ cùng bộ seed ở ba nhóm. Chỉ dùng bảng để theo dõi tiến độ.")
    group_plots(summary)
    good = df[(df.method=="ppo_dr") & df.ok & df.trace_ok].sort_values(["sim_s","seed"])
    if good.empty:
        good = df[df.trace_ok].sort_values(["method","seed"])
        if good.empty:
            print("Chưa có trace để vẽ hình 3 và 4."); return
        row = good.iloc[0]
        print("Không có trace PPO DR thành công. Đồ thị dùng trace khả dụng đầu tiên theo phương pháp và seed.")
    else:
        row = good.iloc[(len(good)-1)//2]
    motion_plots(row)
    print("Trace minh họa:",row.method,row.seed,"success =",row.ok,row.raw)
    print("Hình:",figs)


if __name__ == "__main__":
    main()
