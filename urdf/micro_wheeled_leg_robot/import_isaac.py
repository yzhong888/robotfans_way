# -*- coding: utf-8 -*-
"""
Isaac Sim URDF import script for micro_wheeled_leg_robot.

Run inside Isaac Sim's Script Editor, or headless:
    ./python.sh isaac_sim_python import_isaac.py

What this script does that the GUI importer does NOT do for you:
  1. fix_base = False          -> the wheeled-leg robot must float (README default).
  2. allow_self_collision=False-> adjacent-link colliders overlap by up to 5.73 mm at
                                  zero pose (thigh/calf, calf/wheel, base/thigh), which
                                  would launch the robot on the first step.
  3. Per-joint drive stiffness / damping chosen from the reflected inertia of each
                                  joint, instead of the importer default 1e3 / 1e2 that
                                  is 3-4 orders of magnitude too stiff for this robot.
  4. Physics scene tuned for a 60 mm / 0.32 kg robot: small contact offsets, 240 Hz,
                                  limited depenetration velocity.

Tested API shape: Isaac Sim 6.x  isaacsim.asset.importer.urdf.URDFImporterConfig
For Isaac Sim 4.x/5.x use the legacy URDFCreateImportConfig / URDFParseAndImportFile
path and copy the same numbers into ImportConfig.
"""

import os

from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

# --------------------------------------------------------------------------- paths
HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "micro_wheeled_leg_robot_isaac.urdf")
USD_OUT = os.path.join(HERE, "usd")          # keep generated USD out of the source tree

# ------------------------------------------------------- per-joint drive settings
# Reflected inertia about each joint axis at zero pose (kg*m^2), measured from the URDF:
#   hip      8.93e-05    knee  1.26e-04    pushrod 7.85e-07    wheel 3.57e-06
# Position drive gains are Kp = I*wn^2, Kd = 2*zeta*I*wn with zeta = 1 (critical).
#   hip   : wn = 60 rad/s  -> Kp 0.32   Kd 0.0107
#   knee  : wn = 60 rad/s  -> Kp 0.45   Kd 0.0151
#   pushrod: wn = 60 rad/s -> Kp 0.0028 Kd 9.4e-05   (mimic joint, drive mostly unused)
#   wheel : velocity drive -> stiffness 0, damping = 2*zeta*I*wn with wn = 60
#                                -> Kd 4.3e-04
STIFFNESS = {
    "left_hip_joint": 0.32,
    "right_hip_joint": 0.32,
    "left_knee_joint": 0.45,
    "right_knee_joint": 0.45,
    "left_pushrod_joint": 0.0028,
    "right_pushrod_joint": 0.0028,
    "left_wheel_joint": 0.0,          # velocity drive
    "right_wheel_joint": 0.0,
}
DAMPING = {
    "left_hip_joint": 0.0107,
    "right_hip_joint": 0.0107,
    "left_knee_joint": 0.0151,
    "right_knee_joint": 0.0151,
    "left_pushrod_joint": 9.4e-05,
    "right_pushrod_joint": 9.4e-05,
    "left_wheel_joint": 4.3e-04,
    "right_wheel_joint": 4.3e-04,
}
DRIVE_TYPE = {
    "left_hip_joint": "force",
    "right_hip_joint": "force",
    "left_knee_joint": "force",
    "right_knee_joint": "force",
    "left_pushrod_joint": "force",
    "right_pushrod_joint": "force",
    "left_wheel_joint": "force",
    "right_wheel_joint": "force",
}
TARGET_TYPE = {
    "left_hip_joint": "position",
    "right_hip_joint": "position",
    "left_knee_joint": "position",   # ignored: joint carries a mimic constraint
    "right_knee_joint": "position",
    "left_pushrod_joint": "position",
    "right_pushrod_joint": "position",
    "left_wheel_joint": "velocity",
    "right_wheel_joint": "velocity",
}

# ------------------------------------------------------------------- import config
config = URDFImporterConfig(
    urdf_path=URDF,
    usd_path=USD_OUT,
    fix_base=False,                 # floating base: it is a wheeled-leg balancing robot
    merge_fixed_joints=False,       # there are no fixed joints anyway
    merge_mesh=False,
    collision_from_visuals=False,   # URDF already ships box/cylinder primitives
    collision_type="Convex Hull",
    allow_self_collision=False,     # adjacent colliders interpenetrate at zero pose
    link_density=None,              # every link has explicit mass/inertia
    joint_drive_type=DRIVE_TYPE,
    joint_target_type=TARGET_TYPE,
    override_joint_stiffness=STIFFNESS,
    override_joint_damping=DAMPING,
)

usd_path = URDFImporter(config).import_urdf()
print("imported to", usd_path)


# ------------------------------------------- physics scene tuning (run after import)
def tune_physics_scene(stage):
    """
    Call this once the USD stage is open. Scales contact parameters down to the
    robot's size. PhysX defaults (contact offset 0.02 m, 60 Hz) are 1/3 of this
    robot's body length and will produce phantom contacts and jitter.
    """
    from pxr import UsdPhysics

    scene_prim = None
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.Scene):
            scene_prim = prim
            break
    if scene_prim is None:
        print("no PhysicsScene found; add one and re-run")
        return

    # 240 Hz: the leg links carry inertia down to ~1e-6 kg*m^2, 60 Hz is too coarse.
    scene_prim.GetAttribute("physics:timeStepsPerSecond").Set(240)
    # More solver iterations because the base/pushrod mass ratio is 96:1 (232:1 before patch).
    for attr, val in (
        ("physxScene:solverType", "TGS"),
        ("physxScene:minPositionIterationCount", 8),
        ("physxScene:minVelocityIterationCount", 2),
    ):
        a = scene_prim.GetAttribute(attr)
        if a:
            a.Set(val)

    # Per-collider contact offsets. Without this, non-adjacent pairs separated by
    # only 1.39 mm (thigh/pushrod) are already "in contact" at the default 20 mm offset.
    for prim in stage.Traverse():
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        prim.GetAttribute("physics:contactOffset").Set(0.0005)   # 0.5 mm
        prim.GetAttribute("physics:restOffset").Set(0.0)
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            # limits how fast an initial overlap is pushed apart
            prim.GetAttribute("physxRigidBody:maxDepenetrationVelocity").Set(0.1)
            prim.GetAttribute("physxRigidBody:linearDamping").Set(0.0)
            prim.GetAttribute("physxRigidBody:angularDamping").Set(0.0)
    print("physics scene tuned")
