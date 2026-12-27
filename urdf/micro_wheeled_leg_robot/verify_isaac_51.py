# -*- coding: utf-8 -*-
"""
verify_isaac_51.py  --  headless smoke test of the imported robot in Isaac Sim 5.1.0.

Run from the Isaac Sim 5.1.0 install folder (after import_isaac.py):
    python.bat <path to this file>

What it checks
--------------
Phase A (in the air, 0.25 s): hip / knee / pushrod / wheel drives respond to targets,
        knee and pushrod follow the 4-bar mimic ratios (-2.145960 / 0.949862),
        no NaN, no launch.
Phase B (on the ground, 0.10 s): the robot stays at the right height, does not
        explode on the first wheel-ground contacts.
Phase C (on the ground, 2.50 s, all targets zero): it is allowed to tip over, but the
        velocities and height must stay bounded (no depenetration launch).

Exit code 0 = all checks passed.
"""

from __future__ import annotations

import math
import os

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True, "width": 1280, "height": 720})

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.api.articulations import Articulation  # noqa: E402
from pxr import Gf, PhysicsSchemaTools, UsdGeom  # noqa: E402

try:
    HERE = os.path.dirname(os.path.abspath(__file__))
except NameError:
    HERE = r"C:\Users\Administrator\WorkBuddy\2026-12-26-17-25-42\output\micro_wheeled_leg_robot"

USD_PATH = os.path.join(HERE, "micro_wheeled_leg_robot_rl.usd")
DT = 1.0 / 200.0
KNEE_RATIO = -2.145960
PUSHROD_RATIO = 0.949862

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok), detail))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {detail}")


def tilt_of(quat):
    """Angle between body +Z and world +Z, quat = (w, x, y, z)."""
    w, x, y, z = [float(v) for v in quat]
    cos_t = 1.0 - 2.0 * (x * x + y * y)
    return math.acos(max(-1.0, min(1.0, cos_t)))


def main():
    if not os.path.isfile(USD_PATH):
        print(f"USD not found: {USD_PATH}\nRun import_isaac.py first.")
        return 2

    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=DT)
    stage = omni.usd.get_context().get_stage()
    if not stage.GetPrimAtPath("/World").IsValid():
        UsdGeom.Xform.Define(stage, "/World")
    # ground plane at z = 0 (default contact offset of a plane is 0.02 m - fine for a smoke test)
    PhysicsSchemaTools.addGroundPlane(stage, "/World/ground", "Z", 4.0, Gf.Vec3f(0.0, 0.0, 0.0), Gf.Vec3f(0.5, 0.5, 0.5))

    robot = world.scene.add(Articulation(prim_path="/World/Robot", name="robot", usd_path=USD_PATH))
    world.reset()

    dof_names = list(robot.dof_names)
    n_dof = int(robot.num_dof)
    print(f"dof ({n_dof}): {dof_names}")
    idx = {n: i for i, n in enumerate(dof_names)}
    i_hip = [idx["left_hip_joint"], idx["right_hip_joint"]]
    i_knee = [idx["left_knee_joint"], idx["right_knee_joint"]]
    i_push = [idx["left_pushrod_joint"], idx["right_pushrod_joint"]]
    i_wheel = [idx["left_wheel_joint"], idx["right_wheel_joint"]]

    check("articulation has 8 dof", n_dof == 8, f"num_dof={n_dof}")

    # ---------------------------------------------------------------- Phase A
    # Free-fall for 0.25 s while commanding a hip step and a wheel spin.
    robot.set_world_pose(position=np.array([0.0, 0.0, 0.25]))
    robot.set_joint_positions(np.zeros(n_dof))
    robot.set_joint_velocities(np.zeros(n_dof))
    world.step(render=False)

    hip_cmd = np.array([0.05, 0.05])
    pos_target = np.zeros(n_dof)
    pos_target[i_hip] = hip_cmd
    pos_target[i_knee] = KNEE_RATIO * hip_cmd
    pos_target[i_push] = PUSHROD_RATIO * hip_cmd
    wheel_cmd = np.array([10.0, 10.0])  # rad/s

    max_abs_vel = 0.0
    for _ in range(50):
        robot.set_joint_position_targets(pos_target)
        robot.set_joint_velocity_targets(wheel_cmd, joint_indices=np.array(i_wheel))
        world.step(render=False)
        q = np.asarray(robot.get_joint_positions(), dtype=float)
        dq = np.asarray(robot.get_joint_velocities(), dtype=float)
        max_abs_vel = max(max_abs_vel, float(np.max(np.abs(dq))))

    q = np.asarray(robot.get_joint_positions(), dtype=float)
    dq = np.asarray(robot.get_joint_velocities(), dtype=float)
    pos, quat = robot.get_world_pose()
    print(f"Phase A: hip={q[i_hip]} knee={q[i_knee]} pushrod={q[i_push]} wheel_vel={dq[i_wheel]} z={float(pos[2]):.4f}")

    check("no NaN after phase A", np.all(np.isfinite(q)) and np.all(np.isfinite(dq)))
    check("hip tracks +0.05 rad", np.allclose(q[i_hip], 0.05, atol=0.015), f"hip={np.round(q[i_hip], 4)}")
    check(
        "knee mimics hip (x -2.145960)",
        np.allclose(q[i_knee], KNEE_RATIO * hip_cmd, atol=0.02),
        f"knee={np.round(q[i_knee], 4)} target={np.round(KNEE_RATIO * hip_cmd, 4)}",
    )
    check(
        "pushrod mimics hip (x 0.949862)",
        np.allclose(q[i_push], PUSHROD_RATIO * hip_cmd, atol=0.02),
        f"pushrod={np.round(q[i_push], 4)} target={np.round(PUSHROD_RATIO * hip_cmd, 4)}",
    )
    check("wheel velocity tracks 10 rad/s", np.allclose(dq[i_wheel], 10.0, atol=1.5), f"wheel_vel={np.round(dq[i_wheel], 3)}")
    check("did not fly away in the air", 0.15 < float(pos[2]) < 0.26, f"z={float(pos[2]):.4f}")

    # ---------------------------------------------------------------- Phase B
    robot.set_world_pose(position=np.array([0.0, 0.0, 0.0]))
    robot.set_joint_positions(np.zeros(n_dof))
    robot.set_joint_velocities(np.zeros(n_dof))
    robot.set_joint_position_targets(np.zeros(n_dof))
    robot.set_joint_velocity_targets(np.zeros(2), joint_indices=np.array(i_wheel))
    world.step(render=False)

    max_tilt = 0.0
    for _ in range(20):  # 0.10 s
        robot.set_joint_position_targets(np.zeros(n_dof))
        robot.set_joint_velocity_targets(np.zeros(2), joint_indices=np.array(i_wheel))
        world.step(render=False)
        _, quat = robot.get_world_pose()
        max_tilt = max(max_tilt, tilt_of(quat))
    pos, quat = robot.get_world_pose()
    print(f"Phase B: z={float(pos[2]):.4f} tilt={math.degrees(tilt_of(quat)):.2f} deg (max {math.degrees(max_tilt):.2f})")
    check("no NaN after ground contact", np.all(np.isfinite(np.asarray(robot.get_joint_positions()))))
    check("upright for the first 0.10 s on the ground", max_tilt < math.radians(40.0), f"max_tilt={math.degrees(max_tilt):.2f} deg")
    check("ground contact does not launch the robot", abs(float(pos[2])) < 0.05, f"z={float(pos[2]):.4f}")

    # ---------------------------------------------------------------- Phase C
    # All targets zero: the robot is allowed to fall over, we only watch for explosions.
    prev_pos, _ = robot.get_world_pose()
    max_speed = 0.0
    z_min, z_max = 1e9, -1e9
    for _ in range(500):  # 2.5 s
        robot.set_joint_position_targets(np.zeros(n_dof))
        robot.set_joint_velocity_targets(np.zeros(2), joint_indices=np.array(i_wheel))
        world.step(render=False)
        p, quat = robot.get_world_pose()
        p = np.asarray(p, dtype=float)
        max_speed = max(max_speed, float(np.linalg.norm(p - np.asarray(prev_pos, dtype=float))) / DT)
        prev_pos = p
        z_min, z_max = min(z_min, float(p[2])), max(z_max, float(p[2]))
    q = np.asarray(robot.get_joint_positions(), dtype=float)
    pos, quat = robot.get_world_pose()
    print(f"Phase C: final z={float(pos[2]):.4f} tilt={math.degrees(tilt_of(quat)):.1f} deg "
          f"z_range=[{z_min:.4f}, {z_max:.4f}] max_base_speed={max_speed:.3f} m/s")
    check("no NaN after 2.5 s of settling", np.all(np.isfinite(q)))
    check("base speed stays bounded (no explosion)", max_speed < 3.0, f"max_base_speed={max_speed:.3f} m/s")
    check("base height stays bounded", -0.05 < z_min and z_max < 0.20, f"z_range=[{z_min:.4f}, {z_max:.4f}]")

    n_fail = sum(1 for _, ok, _ in RESULTS if not ok)
    print("=" * 78)
    print(f"SMOKE TEST: {len(RESULTS) - n_fail}/{len(RESULTS)} passed")
    if n_fail:
        for name, ok, detail in RESULTS:
            if not ok:
                print(f"  FAILED: {name}  {detail}")
    print("=" * 78)
    return 0 if n_fail == 0 else 1


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    finally:
        simulation_app.close()
    raise SystemExit(code)
