# -*- coding: utf-8 -*-
"""
micro_wheeled_leg_env.py  --  Isaac Lab 2.3.x (Isaac Sim 5.1.0) direct RL environment.

Task: balance the two-wheeled leg robot and track a commanded forward/backward speed.

Action space (4):
    a[0] -> left  hip joint position target  [rad]  = hip_action_scale * a[0]
    a[1] -> right hip joint position target  [rad]
    a[2] -> left  wheel joint velocity target [rad/s] = wheel_action_scale * a[2]
    a[3] -> right wheel joint velocity target [rad/s]

The real robot couples knee / pushrod to the hip with a 4-bar linkage.  The URDF for
Isaac Lab has no <mimic> tags (see micro_wheeled_leg_robot_rl.urdf), so the coupling is
reproduced here by writing derived PD targets every physics step:
    knee_target    = -2.145960 * hip_target
    pushrod_target =  0.949862 * hip_target
which matches the true 4-bar solution to < 1.3 mm at the pin / < 2 deg over the whole
hip range, and avoids PhysX tendon replication across thousands of envs.

Observation (27):
    projected gravity (3) | body angular velocity (3) | body linear velocity (3) |
    leg joint pos [hips, knees, pushrods] (6) | leg joint vel (6) |
    wheel joint vel (2) | last actions (4)
"""

from __future__ import annotations

import math
from collections.abc import Sequence

import gymnasium as gym
import torch

import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim import PhysxCfg, SimulationCfg
from isaaclab.utils import configclass
from isaaclab.utils.math import quat_apply_inverse, quat_from_euler_xyz, sample_uniform

from robot_cfg import MICRO_WHEELED_LEG_CFG, require_usd

require_usd()  # fail early with a clear message if import_isaac.py has not been run

KNEE_RATIO = -2.145960  # knee = KNEE_RATIO * hip        (URDF <mimic multiplier>)
PUSHROD_RATIO = 0.949862  # pushrod = PUSHROD_RATIO * hip  (URDF <mimic multiplier>)


@configclass
class MicroWheeledLegEnvCfg(DirectRLEnvCfg):
    # --- env
    decimation: int = 4
    episode_length_s: float = 20.0
    observation_space: int = 27
    action_space: int = 4
    state_space: int = 0

    # --- simulation: 200 Hz physics, 50 Hz policy
    sim: SimulationCfg = SimulationCfg(
        dt=1.0 / 200.0,
        render_interval=4,
        physx=PhysxCfg(
            solver_type=1,  # 1 = TGS
            min_position_iteration_count=8,
            max_position_iteration_count=8,
            min_velocity_iteration_count=2,
            max_velocity_iteration_count=2,
            bounce_threshold_velocity=0.05,  # 0.5 m/s default is larger than the wheel speed here
            friction_offset_threshold=0.002,  # 0.04 m default is 2x the wheel radius
            friction_correlation_distance=0.002,  # 0.025 m default merges the whole wheel contact
        ),
    )

    # --- scene
    scene: InteractiveSceneCfg = InteractiveSceneCfg(
        num_envs=4096,
        env_spacing=2.0,
        replicate_physics=True,
        clone_in_fabric=True,
    )
    robot_cfg: ArticulationCfg = MICRO_WHEELED_LEG_CFG.replace(prim_path="/World/envs/env_.*/Robot")

    # --- action scaling
    # The hip joint is asymmetric: [-0.6136, +0.0175] rad, with 0 rad being the nominal
    # standing pose. So a = 0 must map to hip = 0 and the two directions get their own scale.
    hip_action_pos_scale: float = 0.0174  # rad, a = +1 -> hip = +0.0174 (limit +0.017453)
    hip_action_neg_scale: float = 0.610  # rad, a = -1 -> hip = -0.610  (limit -0.613592)
    wheel_action_scale: float = 12.0  # rad/s  (~0.22 m/s of ground speed)

    # --- reset randomization
    init_hip_pos_range: tuple[float, float] = (-0.10, 0.0)  # rad (0 = standing, 0 </> upper limit)
    init_roll_pitch_range: float = 0.03  # rad
    init_yaw_range: tuple[float, float] = (-math.pi, math.pi)
    init_wheel_vel_range: tuple[float, float] = (-2.0, 2.0)  # rad/s
    cmd_vx_range: tuple[float, float] = (-0.30, 0.30)  # m/s

    # --- termination
    tilt_limit_rad: float = 0.8  # ~46 deg
    max_radius: float = 0.8  # m, half of env_spacing -> envs can never touch each other

    # --- reward scales
    rew_scale_alive: float = 1.0
    rew_scale_upright: float = 0.5
    rew_scale_track_vel: float = 1.0
    rew_scale_hip: float = -0.05
    rew_scale_ang_vel: float = -0.02
    rew_scale_yaw_rate: float = -0.05
    rew_scale_action_rate: float = -0.01
    rew_scale_terminated: float = -5.0


class MicroWheeledLegEnv(DirectRLEnv):
    cfg: MicroWheeledLegEnvCfg

    def __init__(self, cfg: MicroWheeledLegEnvCfg, render_mode: str | None = None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)

        # self.robot was created in _setup_scene()
        self._hip_idx, _ = self.robot.find_joints(["left_hip_joint", "right_hip_joint"], preserve_order=True)
        self._knee_idx, _ = self.robot.find_joints(["left_knee_joint", "right_knee_joint"], preserve_order=True)
        self._pushrod_idx, _ = self.robot.find_joints(["left_pushrod_joint", "right_pushrod_joint"], preserve_order=True)
        self._wheel_idx, _ = self.robot.find_joints(["left_wheel_joint", "right_wheel_joint"], preserve_order=True)
        self._leg_idx = self._hip_idx + self._knee_idx + self._pushrod_idx
        print(f"[MicroWheeledLegEnv] joint index map: hip={self._hip_idx} knee={self._knee_idx} "
              f"pushrod={self._pushrod_idx} wheel={self._wheel_idx}")

        num_envs = self.num_envs
        self._gravity_vec = torch.tensor([0.0, 0.0, -1.0], device=self.device).repeat(num_envs, 1)
        self._actions = torch.zeros((num_envs, 4), device=self.device)
        self._prev_actions = torch.zeros((num_envs, 4), device=self.device)
        self._cmd_vx = torch.zeros(num_envs, device=self.device)

    # ------------------------------------------------------------------ kinematics
    @staticmethod
    def _standing_base_z(hip: torch.Tensor) -> torch.Tensor:
        """Base-origin height above the ground when the wheels rest on the ground.

        Exact URDF forward kinematics in the sagittal plane with knee = KNEE_RATIO * hip:
            z_wheel_centre = 0.054914 + 0.048638 sin(hip) - 0.018640 cos(hip)
                             - 0.046734 sin((1 + KNEE_RATIO) hip) - 0.017774 cos((1 + KNEE_RATIO) hip)
            z_base = wheel_radius - z_wheel_centre
        At hip = 0 the base origin is exactly on the ground (z_base = 0); a crouch lifts it
        (up to +0.0506 m at hip = -0.6136), so the base collider never touches the ground.
        """
        c = hip * (1.0 + KNEE_RATIO)
        z_wc = (
            0.054914
            + 0.048638 * torch.sin(hip)
            - 0.018640 * torch.cos(hip)
            - 0.046734 * torch.sin(c)
            - 0.017774 * torch.cos(c)
        )
        return 0.0185 - z_wc

    # ------------------------------------------------------------------ scene
    def _setup_scene(self):
        self.robot = Articulation(self.cfg.robot_cfg)

        # One large static slab instead of a plane: the ground contact offset must be
        # 0.5 mm (a plane defaults to 20 mm, which is larger than the wheel radius).
        n = int(self.cfg.scene.num_envs)
        cols = int(math.ceil(math.sqrt(n)))
        span = (cols - 1) * self.cfg.scene.env_spacing
        size = span + 4.0 * self.cfg.scene.env_spacing
        center = 0.5 * span
        ground = sim_utils.CuboidCfg(
            size=(size, size, 0.1),
            collision_props=sim_utils.CollisionPropertiesCfg(contact_offset=0.0005, rest_offset=0.0),
            physics_material=sim_utils.RigidBodyMaterialCfg(
                static_friction=1.0, dynamic_friction=1.0, restitution=0.0
            ),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.18, 0.19, 0.21)),
        )
        ground.func("/World/ground", ground, translation=(center, center, -0.05))

        # clone envs, then register the articulation with the scene
        self.scene.clone_environments(copy_from_source=False)
        if self.device == "cpu":
            self.scene.filter_collisions(global_prim_paths=[])
        self.scene.articulations["robot"] = self.robot

        light_cfg = sim_utils.DomeLightCfg(intensity=2000.0, color=(0.75, 0.75, 0.75))
        light_cfg.func("/World/Light", light_cfg)

    # ------------------------------------------------------------------ actions
    def _pre_physics_step(self, actions: torch.Tensor) -> None:
        actions = actions.clone().clamp(-1.0, 1.0)
        self._prev_actions = self._actions
        self._actions = actions

    def _apply_action(self) -> None:
        a = self._actions
        # asymmetric hip mapping: a = 0 -> hip = 0 (nominal standing pose)
        hip_target = torch.where(
            a[:, 0:2] >= 0.0,
            self.cfg.hip_action_pos_scale * a[:, 0:2],
            self.cfg.hip_action_neg_scale * a[:, 0:2],
        )
        wheel_target = self.cfg.wheel_action_scale * a[:, 2:4]

        self.robot.set_joint_position_target(hip_target, joint_ids=self._hip_idx)
        self.robot.set_joint_position_target(KNEE_RATIO * hip_target, joint_ids=self._knee_idx)
        self.robot.set_joint_position_target(PUSHROD_RATIO * hip_target, joint_ids=self._pushrod_idx)
        self.robot.set_joint_velocity_target(wheel_target, joint_ids=self._wheel_idx)

    # ------------------------------------------------------------------ step
    def _get_observations(self) -> dict:
        robot = self.robot
        quat = robot.data.root_quat_w
        proj_g = quat_apply_inverse(quat, self._gravity_vec)
        lin_vel_b = quat_apply_inverse(quat, robot.data.root_lin_vel_w)
        ang_vel_b = quat_apply_inverse(quat, robot.data.root_ang_vel_w)

        leg_pos = robot.data.joint_pos[:, self._leg_idx]
        leg_vel = robot.data.joint_vel[:, self._leg_idx]
        wheel_vel = robot.data.joint_vel[:, self._wheel_idx]

        obs = torch.cat([proj_g, ang_vel_b, lin_vel_b, leg_pos, leg_vel, wheel_vel, self._actions], dim=-1)
        return {"policy": obs}

    def _get_rewards(self) -> torch.Tensor:
        robot = self.robot
        quat = robot.data.root_quat_w
        proj_g = quat_apply_inverse(quat, self._gravity_vec)
        lin_vel_b = quat_apply_inverse(quat, robot.data.root_lin_vel_w)
        ang_vel_b = quat_apply_inverse(quat, robot.data.root_ang_vel_w)

        reward = torch.zeros(self.num_envs, device=self.device)

        # alive
        reward += self.cfg.rew_scale_alive * (1.0 - self.reset_terminated.float())
        # upright: body z axis aligned with world z (projected gravity xy == 0)
        reward += self.cfg.rew_scale_upright * torch.exp(-4.0 * (proj_g[:, 0] ** 2 + proj_g[:, 1] ** 2))
        # forward speed tracking (body x)
        reward += self.cfg.rew_scale_track_vel * torch.exp(-3.0 * (lin_vel_b[:, 0] - self._cmd_vx) ** 2)
        # keep the hip near 0 rad (upright posture)
        hip = robot.data.joint_pos[:, self._hip_idx]
        reward += self.cfg.rew_scale_hip * torch.sum(hip**2, dim=1)
        # penalise roll / pitch rate and yaw rate
        reward += self.cfg.rew_scale_ang_vel * torch.sum(ang_vel_b[:, :2] ** 2, dim=1)
        reward += self.cfg.rew_scale_yaw_rate * ang_vel_b[:, 2] ** 2
        # smooth actions
        reward += self.cfg.rew_scale_action_rate * torch.sum((self._actions - self._prev_actions) ** 2, dim=1)
        # terminal
        reward += self.cfg.rew_scale_terminated * self.reset_terminated.float()
        return reward

    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        quat = self.robot.data.root_quat_w
        proj_g = quat_apply_inverse(quat, self._gravity_vec)
        # proj_g[:, 2] = -cos(tilt);  tilt > limit  <=>  proj_g_z > -cos(limit)
        tilted = proj_g[:, 2] > -math.cos(self.cfg.tilt_limit_rad)

        pos_xy = self.robot.data.root_pos_w[:, :2] - self.scene.env_origins[:, :2]
        too_far = torch.linalg.norm(pos_xy, dim=1) > self.cfg.max_radius

        terminated = tilted | too_far
        time_out = self.episode_length_buf >= self.max_episode_length - 1
        return terminated, time_out

    def _reset_idx(self, env_ids: Sequence[int]):
        if env_ids is None:
            env_ids = self.robot._ALL_INDICES
        super()._reset_idx(env_ids)
        n = len(env_ids)

        # root: env origin + random yaw + small roll/pitch, at the standing height of the hip pose
        root_pose = self.robot.data.default_root_state[env_ids].clone()
        root_pose[:, :3] += self.scene.env_origins[env_ids]
        roll = sample_uniform(-self.cfg.init_roll_pitch_range, self.cfg.init_roll_pitch_range, n, self.device)
        pitch = sample_uniform(-self.cfg.init_roll_pitch_range, self.cfg.init_roll_pitch_range, n, self.device)
        yaw = sample_uniform(self.cfg.init_yaw_range[0], self.cfg.init_yaw_range[1], n, self.device)
        root_pose[:, 3:7] = quat_from_euler_xyz(roll, pitch, yaw)
        root_vel = torch.zeros((n, 6), device=self.device)

        # joints: small hip offset, knee / pushrod follow the 4-bar mimic ratios
        joint_pos = self.robot.data.default_joint_pos[env_ids].clone()
        joint_vel = torch.zeros_like(joint_pos)
        joint_pos[:, self._hip_idx] = sample_uniform(
            self.cfg.init_hip_pos_range[0], self.cfg.init_hip_pos_range[1], (n, 2), self.device
        )
        hip = joint_pos[:, self._hip_idx]
        joint_pos[:, self._knee_idx] = KNEE_RATIO * hip
        joint_pos[:, self._pushrod_idx] = PUSHROD_RATIO * hip
        joint_vel[:, self._wheel_idx] = sample_uniform(
            self.cfg.init_wheel_vel_range[0], self.cfg.init_wheel_vel_range[1], (n, 2), self.device
        )
        # wheel bottom just on the ground (0.5 mm clearance) so there is no drop at reset
        root_pose[:, 2] = self.scene.env_origins[env_ids, 2] + self._standing_base_z(hip.mean(dim=1)) + 0.0005

        self.robot.write_root_pose_to_sim(root_pose, env_ids)
        self.robot.write_root_velocity_to_sim(root_vel, env_ids)
        self.robot.write_joint_state_to_sim(joint_pos, joint_vel, None, env_ids)

        # new velocity command and clean action history
        self._cmd_vx[env_ids] = sample_uniform(
            self.cfg.cmd_vx_range[0], self.cfg.cmd_vx_range[1], n, self.device
        )
        self._actions[env_ids] = 0.0
        self._prev_actions[env_ids] = 0.0


gym.register(
    id="MicroWheeledLeg-v0",
    entry_point=f"{__name__}:MicroWheeledLegEnv",
    disable_env_checker=True,
)
