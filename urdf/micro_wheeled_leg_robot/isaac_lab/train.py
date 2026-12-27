# -*- coding: utf-8 -*-
"""
train.py  --  PPO training with rsl_rl for the micro wheeled-leg balancing task.
Target stack: Isaac Sim 5.1.0 + Isaac Lab 2.3.x (rsl-rl-lib >= 3.0.1).

Usage (from the isaac_lab folder, inside the Isaac Lab environment):
    isaaclab.bat -p train.py --num_envs 4096 --max_iterations 1500 --headless
    isaaclab.sh -p train.py --num_envs 4096 --max_iterations 1500 --headless
    isaaclab.bat -p train.py --num_envs 16 --max_iterations 0          (quick smoke run, GUI)

Logs:  <this folder>/logs/rsl_rl/micro_wheeled_leg/<timestamp>/   (tensorboard + checkpoints)
"""

from __future__ import annotations

import argparse
import datetime
import os
import sys

# make the local modules importable no matter where the script is launched from
_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

parser = argparse.ArgumentParser(description="Train PPO on the micro wheeled-leg robot (Isaac Sim 5.1 + Isaac Lab 2.3).")
parser.add_argument("--num_envs", type=int, default=4096, help="Number of parallel environments.")
parser.add_argument("--max_iterations", type=int, default=1500, help="PPO iterations.")
parser.add_argument("--seed", type=int, default=42, help="Random seed.")
parser.add_argument("--resume", action="store_true", default=False, help="Resume from the latest checkpoint.")
parser.add_argument("--run_name", type=str, default="", help="Suffix appended to the log folder name.")
parser.add_argument("--video", action="store_true", default=False, help="Record a training video.")
parser.add_argument("--video_length", type=int, default=200, help="Video length in steps.")
parser.add_argument("--video_interval", type=int, default=2000, help="Video interval in steps.")

# AppLauncher adds --headless, --device, --enable_cameras, ...
from isaaclab.app import AppLauncher

AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
if args_cli.video:
    args_cli.enable_cameras = True

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

# ---------------------------------------------------------------- after Kit start
import gymnasium as gym  # noqa: E402
import torch  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from isaaclab.envs import DirectRLEnvCfg  # noqa: E402
from isaaclab.utils.io import dump_yaml  # noqa: E402
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402

from agent_cfg import MicroWheeledLegPPORunnerCfg  # noqa: E402
from micro_wheeled_leg_env import MicroWheeledLegEnvCfg  # noqa: E402  (also registers the gym id)


def main():
    torch.backends.cuda.matmul.allow_tf32 = True
    torch.backends.cudnn.allow_tf32 = True

    env_cfg: DirectRLEnvCfg = MicroWheeledLegEnvCfg()
    env_cfg.seed = args_cli.seed
    env_cfg.scene.num_envs = args_cli.num_envs
    if args_cli.device is not None:
        env_cfg.sim.device = args_cli.device

    agent_cfg = MicroWheeledLegPPORunnerCfg()
    agent_cfg.seed = args_cli.seed
    agent_cfg.max_iterations = args_cli.max_iterations
    agent_cfg.run_name = args_cli.run_name

    log_root = os.path.join(_HERE, "logs", "rsl_rl", agent_cfg.experiment_name)
    stamp = datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    log_dir = os.path.join(log_root, stamp + (f"_{agent_cfg.run_name}" if agent_cfg.run_name else ""))
    env_cfg.log_dir = log_dir
    os.makedirs(os.path.join(log_dir, "params"), exist_ok=True)

    # ---- environment
    render_mode = "rgb_array" if args_cli.video else None
    env = gym.make("MicroWheeledLeg-v0", cfg=env_cfg, render_mode=render_mode)
    if args_cli.video:
        video_kwargs = {
            "video_folder": os.path.join(log_dir, "videos", "train"),
            "step_trigger": lambda step: step % args_cli.video_interval == 0,
            "video_length": args_cli.video_length,
            "disable_logger": True,
        }
        env = gym.wrappers.RecordVideo(env, **video_kwargs)

    # ---- rsl_rl wrapper (calls env.reset() once)
    env = RslRlVecEnvWrapper(env)

    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=log_dir, device=agent_cfg.device)
    try:
        runner.add_git_repo_to_log(__file__)
    except Exception:
        pass

    if args_cli.resume:
        from isaaclab_tasks.utils import get_checkpoint_path

        resume_path = get_checkpoint_path(log_root, agent_cfg.load_run, agent_cfg.load_checkpoint)
        print(f"[INFO] resuming from {resume_path}")
        runner.load(resume_path)

    dump_yaml(os.path.join(log_dir, "params", "env.yaml"), env_cfg)
    dump_yaml(os.path.join(log_dir, "params", "agent.yaml"), agent_cfg)
    print(f"[INFO] logging to {log_dir}")

    runner.learn(num_learning_iterations=agent_cfg.max_iterations, init_at_random_ep_len=True)
    env.close()
    print(f"[INFO] training finished, checkpoints in {os.path.join(log_dir, 'params')}")


if __name__ == "__main__":
    try:
        main()
    finally:
        simulation_app.close()
