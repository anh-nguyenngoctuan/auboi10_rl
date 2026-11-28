"""Phần suy luận dùng chung cho validation và node ROS suy luận."""
import numpy as np
from rclpy.node import Node
from stable_baselines3 import PPO


def load_policy(path):
    model = PPO.load(str(path), device="cpu")
    if model.observation_space.shape != (34,) or model.action_space.shape != (3,):
        raise ValueError("Checkpoint khác kích thước observation/action của môi trường Gym")
    return model


def choose_action(model, obs):
    obs = np.asarray(obs, dtype=np.float32)
    if obs.shape != (34,) or not np.isfinite(obs).all():
        raise ValueError("Cần đúng 34 giá trị quan sát hữu hạn")
    action, _ = model.predict(obs, deterministic=True)
    action = np.asarray(action, dtype=np.float32)
    if (action.shape != (3,) or not np.isfinite(action).all()
            or np.any(np.abs(action) > 1)):
        raise ValueError("Action phải gồm 3 số hữu hạn trong [-1, 1]")
    return action


class PolicyNode(Node):
    def __init__(self):
        super().__init__("aubo_policy")
        path = self.declare_parameter("model_path", "").value
        self.model = load_policy(path)

    def infer(self, obs):
        return choose_action(self.model, obs)
def main():
    from aubo_course.policy_runner import main as run_demo
    run_demo()