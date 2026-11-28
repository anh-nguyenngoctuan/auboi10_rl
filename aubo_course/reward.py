"""Reward dùng log thật; tách riêng từng hạng để kiểm tra."""
import numpy as np


def trace_cost(rows, lower, upper):
    if not rows:
        return 0.0, 0.0
    # Layout joints.csv: label,t,elapsed,q_ref(6),q(6),v_ref(6),v(6),a_ref(6),j_ref(6).
    stamps = np.array([r[1] for r in rows], dtype=float)
    q = np.array([r[9:15] for r in rows], dtype=float)
    j = np.array([r[33:39] for r in rows], dtype=float)
    if not np.isfinite(q).all() or not np.isfinite(j).all():
        raise ValueError('Log có NaN/Inf')
    margin = np.minimum(q - lower, upper - q)
    limit_samples = np.mean(np.maximum(0, (.30 - margin) / .30)**2, axis=1)
    jerk_samples = np.mean((j / 2.0)**2, axis=1)
    # Tích phân theo thời gian, chỉ trên các cặp mẫu cùng đoạn.
    weights = np.zeros(len(rows))
    for i in range(1, len(rows)):
        if rows[i][0] == rows[i-1][0]:
            weights[i] = max(0.0, stamps[i] - stamps[i-1])
    if weights.sum() == 0:
        return float(jerk_samples.mean()), float(limit_samples.mean())
    return (float(np.average(jerk_samples, weights=weights)),
            float(np.average(limit_samples, weights=weights)))


def calculate_reward(before, after, seconds, jerk_cost, limit_cost, action,
                     bonus=0.0, failed=False):
    terms = {
        'progress': 0.0 if failed and before is None else 10.0 * (before - after),
        'time': -.1 * seconds,
        'jerk': -2.0 * jerk_cost,
        'joint_limit': -2.0 * limit_cost,
        'action': -.05 * float(np.mean(np.asarray(action)**2)),
        'event': float(bonus),
        'failure': -20.0 if failed else 0.0,
    }
    if not np.isfinite(list(terms.values())).all():
        raise ValueError('Reward không hữu hạn')
    return float(sum(terms.values())), terms
