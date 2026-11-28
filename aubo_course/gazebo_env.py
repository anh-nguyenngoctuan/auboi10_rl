"""Gymnasium gọi backend Gazebo thật; backend giả chỉ dùng unit test."""
import gymnasium as gym
from gymnasium import spaces
import numpy as np
from aubo_course.domain import sample_domain
from aubo_course.observation import make_observation
from aubo_course.reward import calculate_reward


class GazeboEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, backend, mode='nominal'):
        super().__init__()
        self.backend = backend
        self.mode = mode
        self.action_space = spaces.Box(-1., 1., shape=(3,), dtype=np.float32)
        # Gaussian noise không bị chặn; kiểm hữu hạn riêng trong make_observation.
        self.observation_space = spaces.Box(-np.inf, np.inf, shape=(34,), dtype=np.float32)
        self.done = True

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.done = True
        domain = sample_domain(self.np_random, self.mode)
        sensor_seed = int(self.np_random.integers(0, 2**31))
        sample, self.goal = self.backend.reset(domain, sensor_seed)
        self.initial_z = float(sample['p'][2])
        self.phase = 0
        self.previous_action = np.zeros(3, dtype=np.float32)
        self.done = False
        obs = make_observation(sample, self.goal, self.phase, self.previous_action, self.initial_z)
        return obs, {'domain': domain, 'sensor_seed': sensor_seed}

    def step(self, action):
        if self.done:
            raise RuntimeError('Cần reset() trước step() hoặc sau khi episode kết thúc')
        action = np.asarray(action, dtype=np.float32)
        if not self.action_space.contains(action):
            raise ValueError('Action phải có shape (3,), hữu hạn và nằm trong [-1,1]')
        result = self.backend.execute(self.phase, action)
        reward, terms = calculate_reward(
            result['before'], result['after'], result['seconds'],
            result['jerk_cost'], result['limit_cost'], action,
            result['bonus'], result['failed'],
        )
        terminated = bool(result['failed'] or self.phase == 5)
        truncated = False  # Mỗi lỗi chuyển động là thất bại nhiệm vụ trong phiên bản này.
        self.previous_action = action.copy()
        self.done = terminated or truncated
        if not self.done:
            self.phase += 1
        obs = make_observation(result['sample'], self.goal, self.phase,
                               self.previous_action, self.initial_z)
        info = {k: v for k, v in result.items() if k != 'sample'}
        info['reward_terms'] = terms
        info['is_success'] = bool(terminated and not result['failed'] and self.phase == 5)
        self.backend.record(action, reward, terms, info)
        return obs, reward, terminated, truncated, info

    def close(self):
        self.backend.close()
        self.done = True
