"""Nhánh quan sát có noise/delay; không sửa dữ liệu gốc của RobotIO."""
from collections import deque
import numpy as np

PHASES = ('APPROACH', 'GRASP', 'LIFT', 'TRANSFER', 'PLACE', 'RETREAT')


class SensorBuffer:
    def __init__(self, rng, domain):
        self.rng = rng
        self.domain = domain
        self.queue = deque()
        self.last = None
        self.last_source = -float('inf')

    def push(self, sample):
        stamp = float(sample['stamp'])
        if stamp < self.last_source:
            raise RuntimeError('Thời gian cảm biến lùi; cần reset buffer')
        if stamp == self.last_source:
            return
        self.last_source = stamp
        value = dict(sample)
        for key, sigma in [('q', 'sigma_q'), ('v', 'sigma_v'), ('p', 'sigma_p')]:
            raw = np.asarray(sample[key], dtype=float)
            value[key] = raw.copy() + self.rng.normal(0, self.domain[sigma], raw.shape)
        self.queue.append((stamp + self.domain['delay'], value))
        if len(self.queue) > 500:
            raise RuntimeError('Buffer không được đọc; kiểm clock/consumer')

    def read(self, now):
        while self.queue and self.queue[0][0] <= now:
            _, self.last = self.queue.popleft()
        if self.last is None:
            return None  # Chưa có mẫu đủ tuổi; không bịa observation bằng 0.
        age = now - self.last['stamp']
        if not 0 <= age <= .25:
            raise RuntimeError('Quan sát policy quá cũ')
        return dict(self.last, age=float(age))


def make_observation(sample, goal, phase, previous_action, initial_z):
    one_hot = np.zeros(6)
    one_hot[phase] = 1
    goal = np.asarray(goal, dtype=float)
    p = sample['p']
    # Cờ nâng của policy lấy từ pose đã qua sensor adapter.
    lifted = float(p[2] - initial_z >= .10)
    obs = np.concatenate([
        sample['q'] / np.pi, sample['v'] / .25,
        p, goal, goal - p, one_hot,
        [float(sample['attached'])], previous_action,
        [sample['age'] / .25, lifted, 1.0],
    ]).astype(np.float32)
    if obs.shape != (34,) or not np.isfinite(obs).all():
        raise ValueError('Observation phải có 34 số hữu hạn')
    return obs
