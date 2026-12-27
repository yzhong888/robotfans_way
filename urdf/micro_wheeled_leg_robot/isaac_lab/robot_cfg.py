# -*- coding: utf-8 -*-
"""
robot_cfg.py  --  Isaac Lab 2.3.x (Isaac Sim 5.1.0) articulation config for the
micro wheeled-leg robot.

Requires the USD produced by ../import_isaac.py:
    micro_wheeled_leg_robot_rl.usd

Gain rationale (all derived from the URDF inertias, see import_isaac.py):
    hip      Kp 0.32    Kd 0.0107   max 0.4413 N m   (servo spec, gravity torque is 0.012 N m)
    knee     Kp 0.45    Kd 0.0151   max 0.5 N m      (not actuated in the real robot, follows hip)
    pushrod  Kp 0.06    Kd 0.0010   max 0.1 N m      (not actuated in the real robot, follows hip)
    wheel    Kp 0.0     Kd 0.0100   max 0.2 N m      (velocity servo, tau ~ 11 ms)
"""

from __future__ import annotations

import os

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO = os.path.abspath(os.path.join(_HERE, os.pardir))
USD_PATH = os.path.join(_REPO, "micro_wheeled_leg_robot_rl.usd")


def require_usd() -> str:
    if not os.path.isfile(USD_PATH):
        raise FileNotFoundError(
            f"USD asset not found: {USD_PATH}\n"
            "Run import_isaac.py inside Isaac Sim 5.1.0 first (it writes the .usd next to the .urdf)."
        )
    return USD_PATH


MICRO_WHEELED_LEG_CFG = ArticulationCfg(
    prim_path="/World/envs/env_.*/Robot",
    spawn=sim_utils.UsdFileCfg(
        usd_path=USD_PATH,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            retain_accelerations=False,
            linear_damping=0.0,
            angular_damping=0.0,
            max_linear_velocity=100.0,      # m/s
            max_angular_velocity=4000.0,    # deg/s (wheels spin at up to 50 rad/s = 2865 deg/s)
            max_depenetration_velocity=0.1,  # m/s, PhysX default 3.0 would launch this 0.32 kg robot
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False,   # adjacent colliders overlap by 2.15..5.73 mm at zero pose
            solver_position_iteration_count=12,
            solver_velocity_iteration_count=2,
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.0),               # base_link origin is on the ground below the wheel axle
        rot=(1.0, 0.0, 0.0, 0.0),
        lin_vel=(0.0, 0.0, 0.0),
        ang_vel=(0.0, 0.0, 0.0),
        joint_pos={".*": 0.0},
        joint_vel={".*": 0.0},
    ),
    actuators={
        "hips": ImplicitActuatorCfg(
            joint_names_expr=[".*_hip_joint"],
            stiffness=0.32,
            damping=0.0107,
            effort_limit_sim=0.4413,
            velocity_limit_sim=11.635,
        ),
        "knees": ImplicitActuatorCfg(
            joint_names_expr=[".*_knee_joint"],
            stiffness=0.45,
            damping=0.0151,
            effort_limit_sim=0.5,
            velocity_limit_sim=11.635,
        ),
        "pushrods": ImplicitActuatorCfg(
            joint_names_expr=[".*_pushrod_joint"],
            stiffness=0.06,
            damping=0.0010,
            effort_limit_sim=0.1,
            velocity_limit_sim=11.635,
        ),
        "wheels": ImplicitActuatorCfg(
            joint_names_expr=[".*_wheel_joint"],
            stiffness=0.0,
            damping=0.0100,
            effort_limit_sim=0.2,
            velocity_limit_sim=50.0,
        ),
    },
)
