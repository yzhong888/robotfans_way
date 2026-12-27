# -*- coding: utf-8 -*-
"""
play.py  --  roll out a trained PPO checkpoint (Isaac Sim 5.1.0 + Isaac Lab 2.3.x).

Usage:
    isaaclab.bat -p play.py --checkpoint logs/rsl_rl/micro_wheeled_leg/<run>/exported/policy.pt
    isaaclab.bat -p play.py --checkpoint ... --num_envs 4 --video
"""

from __future__ import annotations

import argparse
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

parser = argparse.ArgumentParser(description="Play a trained micro wheeled-leg policy.")
parser.add_argument("--checkpoint", type=str, required=True, help="Path to a model_*.pt checkpoint.")
parser.add_argument("--num_envs", type=int, default=8)
parser.add_argument("--steps", type=int, default=1000, help="Number of policy steps to run.")
parser.add_argument("--seed", type=int, default=0)
parser.add_argument("--video", action="store_true", default=False)
parser.add_argument("--video_folder", type=str, default=os.path.join(_HERE, "logs", "play"))

from isaaclab.app import AppLauncher

AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
if args_cli.video:
    args_cli.enable_cameras = True

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import gymnasium as gym  # noqa: E402
import torch  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402

from agent_cfg import MicroWheeledLegPPORunnerCfg  # noqa: E402
from micro_wheeled_leg_env import MicroWheeledLegEnvCfg  # noqa: E402


def main():
    env_cfg = MicroWheeledLegEnvCfg()
    env_cfg.seed = args_cli.seed
    env_cfg.scene.num_envs = args_cli.num_envs
    if args_cli.device is not None:
        env_cfg.sim.device = args_cli.device
    # no random command / pose during the play-out
    env_cfg.cmd_vx_range = (0.0, 0.0)

    agent_cfg = MicroWheeledLegPPORunnerCfg()

    env = gym.make("MicroWheeledLeg-v0", cfg=env_cfg, render_mode="rgb_array" if args_cli.video else None)
    if args_cli.video:
        os.makedirs(args_cli.video_folder, exist_ok=True)
        env = gym.wrappers.RecordVideo(
            env, video_folder=args_cli.video_folder, name_prefix="micro_wheeled_leg", disable_logger=True
        )
    env = RslRlVecEnvWrapper(env)

    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    print(f"[INFO] loading checkpoint: {args_cli.checkpoint}")
    runner.load(args_cli.checkpoint)
    policy = runner.get_inference_policy(device=agent_cfg.device)

    obs = env.reset()
    if isinstance(obs, tuple):
        obs = obs[0]

    total_reward = 0.0
    with torch.inference_mode():
        for _ in range(args_cli.steps):
            actions = policy(obs)
            step_out = env.step(actions)
            obs, rewards = step_out[0], step_out[1]
            total_reward += float(rewards.mean())
    print(f"[INFO] mean reward per step: {total_reward / max(1, args_cli.steps):.4f}")
    if args_cli.video:
        print(f"[INFO] video written to {args_cli.video_folder}")
    env.close()


if __name__ == "__main__":
    try:
        main()
    finally:
        simulation_app.close()
