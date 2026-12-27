# -*- coding: utf-8 -*-
"""
import_isaac.py  --  URDF -> USD import + physics tuning for the micro wheeled-leg robot.
Target: Isaac Sim 5.1.0 (Kit 107.3, isaacsim.asset.importer.urdf 2.x, legacy command API).

How to run
----------
A) Inside Isaac Sim 5.1.0, in the Script Editor: open this file, press Run.
   (The robot is imported as a standalone .usd; the open stage is left untouched
    as long as the importer can write the file directly. If it cannot, the robot is
    imported into the open stage and the stage is exported - use an empty stage then.)
B) Headless / standalone from the Isaac Sim install folder:
       python.bat <path to this file>
   (uses SimulationApp and closes it again; --headless is implicit)

What it produces
----------------
    micro_wheeled_leg_robot_rl.usd     (same folder as this script)

Why the legacy command API and not URDFImporterConfig
-----------------------------------------------------
Isaac Sim 6.0 replaced URDFCreateImportConfig / URDFParseAndImportFile with
URDFImporter / URDFImporterConfig. Isaac Sim 5.1.0 only has the legacy commands
(isaacsim.asset.importer.urdf._urdf.ImportConfig), so this script uses:
    URDFCreateImportConfig  ->  URDFParseAndImportFile
and then edits the USD directly with pxr for everything the importer does not expose
(per-joint drive gains, per-collider contact offsets, articulation solver settings).

Import settings that matter for this robot
------------------------------------------
  fix_base = False               floating base (it is a 2-wheel balancing robot)
  merge_fixed_joints = False     there are no fixed joints
  collision_from_visuals = False URDF already ships box / cylinder colliders
  convex_decomp = False          no mesh colliders at all -> nothing to decompose
  self_collision = False         thigh/calf/wheel/base colliders interpenetrate by
                                 2.15 .. 5.73 mm at the zero pose
  parse_mimic = False            RL variant has no <mimic> tags; knee/pushrod are
                                 coordinated in the RL env, not by a PhysX tendon
  replace_cylinders_with_capsules = False   the wheel has to stay a cylinder
  make_default_prim = True       so the .usd can be referenced / spawned directly
  create_physics_scene = False   the RL env creates its own /physicsScene
"""

from __future__ import annotations

import glob
import os
import shutil
import time

# --------------------------------------------------------------------------- paths
try:
    HERE = os.path.dirname(os.path.abspath(__file__))
except NameError:  # code pasted into the Script Editor: __file__ may be undefined
    HERE = r"C:\Users\Administrator\WorkBuddy\2026-12-26-17-25-42\output\micro_wheeled_leg_robot"

URDF_PATH = os.path.join(HERE, "micro_wheeled_leg_robot_rl.urdf")
USD_PATH = os.path.join(HERE, "micro_wheeled_leg_robot_rl.usd")
HEADLESS = True  # only used when this script has to launch its own SimulationApp

# ------------------------------------------------------- per-joint drive settings
# Gains are derived from the reflected inertia of each joint (URDF inertias +
# parallel axis theorem) with  Kp = I * wn^2 , Kd = 2 * zeta * I * wn  (zeta = 1):
#   hip     I = 8.93e-5 kg m^2  wn =  60 rad/s -> Kp 0.32    Kd 0.0107
#   knee    I = 1.26e-4 kg m^2  wn =  60 rad/s -> Kp 0.45    Kd 0.0151
#   pushrod I = 4.2e-6  kg m^2  wn = 120 rad/s -> Kp 0.06    Kd 0.0010
#   wheel   I = 3.57e-6 kg m^2  (own)  + robot 1.1e-4 (rolling) -> velocity servo,
#           stiffness 0, damping 0.01 -> time constant ~ 11 ms
# max_force: URDF <limit effort> (hip 0.4413 / wheel 0.2) or a safe value for the
# passive links (knee 0.5 N m, pushrod 0.1 N m: they only carry their own mass).
JOINT_DRIVE_TUNE = {
    "hip_joint": dict(stiffness=0.32, damping=0.0107, max_force=0.4413),
    "knee_joint": dict(stiffness=0.45, damping=0.0151, max_force=0.5),
    "pushrod_joint": dict(stiffness=0.06, damping=0.0010, max_force=0.1),
    "wheel_joint": dict(stiffness=0.0, damping=0.0100, max_force=0.2),
}

# PhysX contact tuning for a 60 mm / 0.32 kg robot. Overwritten at runtime by the
# Isaac Lab SimulationCfg / ArticulationRootPropertiesCfg, but needed for a plain
# Isaac Sim import and for anything that does not go through Isaac Lab.
CONTACT_OFFSET = 0.0005  # 0.5 mm. Non-adjacent colliders are 1.39 mm apart at worst.
REST_OFFSET = 0.0
MAX_DEPENETRATION_VELOCITY = 0.1  # m/s (PhysX default 3.0 -> 30x too violent here)
ARTICULATION_SOLVER_POS_ITERS = 12
ARTICULATION_SOLVER_VEL_ITERS = 2


# --------------------------------------------------------------------------- utils
def _set_config(cfg, setter_name, prop_name, value):
    """Set an ImportConfig field through the setter if present, else the property."""
    setter = getattr(cfg, setter_name, None)
    if callable(setter):
        try:
            setter(value)
            return
        except Exception:
            pass
    try:
        setattr(cfg, prop_name, value)
    except Exception as exc:  # pragma: no cover - only on a changed API
        print(f"[import_isaac] could not set {prop_name}={value!r}: {exc}")


def _apply_api(prim, api_name):
    """Apply a (single- or multi-apply) API schema without importing the schema classes."""
    try:
        if api_name in prim.GetAppliedSchemas():
            return
        prim.AddAppliedSchema(api_name)
    except Exception:
        try:
            prim.ApplyAPI(api_name)
        except Exception as exc:  # pragma: no cover
            print(f"[import_isaac] could not apply {api_name} on {prim.GetPath()}: {exc}")


def _set_attr(prim, name, value, type_name_kind="float"):
    from pxr import Sdf

    types = {
        "float": Sdf.ValueTypeNames.Float,
        "int": Sdf.ValueTypeNames.Int,
        "bool": Sdf.ValueTypeNames.Bool,
        "double": Sdf.ValueTypeNames.Double,
    }
    attr = prim.GetAttribute(name)
    if not attr or not attr.IsValid():
        attr = prim.CreateAttribute(name, types[type_name_kind])
    attr.Set(value)


def _set_drive_attr(prim, drive_name, attr_name, value):
    """Author drive:<drive_name>:physics:<attr_name> (UsdPhysics PhysicsDriveAPI naming)."""
    from pxr import Sdf

    full = f"drive:{drive_name}:physics:{attr_name}"
    attr = prim.GetAttribute(full)
    if not attr or not attr.IsValid():
        attr = prim.CreateAttribute(full, Sdf.ValueTypeNames.Float)
    attr.Set(float(value))


def _is_joint_prim(prim):
    t = prim.GetTypeName()
    if t in (
        "PhysicsRevoluteJoint",
        "PhysicsPrismaticJoint",
        "PhysicsFixedJoint",
        "PhysicsSphericalJoint",
        "PhysicsD6Joint",
        "PhysicsJoint",
    ):
        return True
    try:
        from pxr import UsdPhysics

        return prim.HasAPI(UsdPhysics.Joint)
    except Exception:
        return False


# ------------------------------------------------------------------- USD tuning
def tune_stage(stage, root_prim_path=None, verbose=True):
    """Edit the imported stage in place. Returns a dict with counts (for checks)."""
    from pxr import Usd, UsdPhysics

    iterator = stage.Traverse()
    if root_prim_path:
        root = stage.GetPrimAtPath(root_prim_path)
        if root and root.IsValid():
            iterator = iter(Usd.PrimRange(root))

    joints, colliders, bodies, art_roots = [], [], [], []
    for prim in iterator:
        if _is_joint_prim(prim):
            joints.append(prim)
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            colliders.append(prim)
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            bodies.append(prim)
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            art_roots.append(prim)

    # ---- 1) joint drives -------------------------------------------------------
    tuned_joints = []
    for prim in joints:
        name = prim.GetName()
        match = next((k for k in JOINT_DRIVE_TUNE if name.endswith(k)), None)
        if match is None:
            if verbose:
                print(f"[import_isaac] joint {name}: no tuning rule, left as imported")
            continue
        tune = JOINT_DRIVE_TUNE[match]
        drive_name = "linear" if "Prismatic" in prim.GetTypeName() else "angular"
        try:
            UsdPhysics.DriveAPI.Apply(prim, drive_name)  # make sure the schema token exists
        except Exception:
            pass
        _set_drive_attr(prim, drive_name, "stiffness", tune["stiffness"])
        _set_drive_attr(prim, drive_name, "damping", tune["damping"])
        _set_drive_attr(prim, drive_name, "maxForce", tune["max_force"])
        tuned_joints.append(name)

    # ---- 2) collision shapes: contact offsets ---------------------------------
    for prim in colliders:
        _apply_api(prim, "PhysxCollisionAPI")
        _set_attr(prim, "physxCollision:contactOffset", CONTACT_OFFSET, "float")
        _set_attr(prim, "physxCollision:restOffset", REST_OFFSET, "float")

    # ---- 3) rigid bodies: depenetration / damping ------------------------------
    for prim in bodies:
        _apply_api(prim, "PhysxRigidBodyAPI")
        _set_attr(prim, "physxRigidBody:maxDepenetrationVelocity", MAX_DEPENETRATION_VELOCITY, "float")
        _set_attr(prim, "physxRigidBody:linearDamping", 0.0, "float")
        _set_attr(prim, "physxRigidBody:angularDamping", 0.0, "float")

    # ---- 4) articulation root: self collision off, solver iterations -----------
    for prim in art_roots:
        _apply_api(prim, "PhysxArticulationAPI")
        _set_attr(prim, "physxArticulation:enabledSelfCollisions", False, "bool")
        _set_attr(prim, "physxArticulation:articulationEnabled", True, "bool")
        _set_attr(prim, "physxArticulation:solverPositionIterationCount", ARTICULATION_SOLVER_POS_ITERS, "int")
        _set_attr(prim, "physxArticulation:solverVelocityIterationCount", ARTICULATION_SOLVER_VEL_ITERS, "int")

    counts = dict(joints=len(joints), tuned_joints=len(tuned_joints), colliders=len(colliders),
                  bodies=len(bodies), articulation_roots=len(art_roots))
    if verbose:
        print(f"[import_isaac] tuned: {counts}")
        print(f"[import_isaac] joint drives: {tuned_joints}")
    if len(art_roots) != 1:
        print(f"[import_isaac] WARNING: expected exactly 1 articulation root, found {len(art_roots)}")
    if len(colliders) < 5:
        print("[import_isaac] WARNING: fewer than 5 colliders found - was collision_from_visuals used?")
    return counts


# ------------------------------------------------------------------- import
def _usd_snapshot():
    return set(glob.glob(os.path.join(HERE, "**", "*.usd"), recursive=True))


def _cleanup_target():
    if os.path.isdir(USD_PATH):  # importer treated the .usd path as a directory
        shutil.rmtree(USD_PATH, ignore_errors=True)
    elif os.path.isfile(USD_PATH):
        os.remove(USD_PATH)


def _try_import_to_file(import_config):
    """Preferred path: let the importer write a standalone .usd file."""
    import omni.kit.app
    import omni.kit.commands

    t0 = time.time() - 1.0
    before = _usd_snapshot()
    try:
        omni.kit.commands.execute(
            "URDFParseAndImportFile",
            urdf_path=URDF_PATH,
            import_config=import_config,
            dest_path=USD_PATH,
        )
    except Exception as exc:
        print(f"[import_isaac] URDFParseAndImportFile(dest_path=...) failed: {exc}")
        return None
    app = omni.kit.app.get_app()
    for _ in range(20):
        app.update()
    if os.path.isfile(USD_PATH):
        return USD_PATH
    # the importer may have treated dest_path as a directory and nested the file
    new = [p for p in (_usd_snapshot() - before) if os.path.isfile(p) and os.path.getmtime(p) >= t0]
    if new:
        return sorted(new, key=os.path.getmtime)[-1]
    return None


def import_and_tune():
    """Convert URDF -> USD (Isaac Sim 5.1.0) and apply the physics tuning."""
    import omni.kit.commands
    from pxr import Usd

    if not os.path.isfile(URDF_PATH):
        raise FileNotFoundError(f"URDF not found: {URDF_PATH}")

    status, import_config = omni.kit.commands.execute("URDFCreateImportConfig")
    if not status or import_config is None:
        raise RuntimeError("URDFCreateImportConfig failed - is isaacsim.asset.importer.urdf enabled?")

    settings = [
        ("set_merge_fixed_joints", "merge_fixed_joints", False),
        ("set_fix_base", "fix_base", False),
        ("set_convex_decomp", "convex_decomp", False),
        ("set_collision_from_visuals", "collision_from_visuals", False),
        ("set_self_collision", "self_collision", False),
        ("set_parse_mimic", "parse_mimic", False),
        ("set_replace_cylinders_with_capsules", "replace_cylinders_with_capsules", False),
        ("set_import_inertia_tensor", "import_inertia_tensor", True),
        ("set_density", "density", 0.0),
        ("set_distance_scale", "distance_scale", 1.0),
        ("set_create_physics_scene", "create_physics_scene", False),
        ("set_make_default_prim", "make_default_prim", True),
        ("set_default_drive_strength", "default_drive_strength", 0.32),
        ("set_default_position_drive_damping", "default_position_drive_damping", 0.0107),
    ]
    for setter, prop, value in settings:
        _set_config(import_config, setter, prop, value)

    _cleanup_target()
    imported = _try_import_to_file(import_config)

    if imported is not None:
        stage = Usd.Stage.Open(imported)
        if stage is None:
            raise RuntimeError(f"could not open the imported USD: {imported}")
        counts = tune_stage(stage)
        if os.path.normcase(os.path.abspath(imported)) != os.path.normcase(os.path.abspath(USD_PATH)):
            if os.path.isdir(USD_PATH):  # nested-directory case: stage is already loaded, drop the dir
                shutil.rmtree(USD_PATH, ignore_errors=True)
            stage.GetRootLayer().Export(USD_PATH)
        else:
            stage.GetRootLayer().Save()
        print(f"[import_isaac] wrote {USD_PATH}")
        return USD_PATH, counts

    # ---- fallback: the importer cannot write a file in this build -> use the stage
    print("[import_isaac] falling back to in-stage import + stage export")
    status, prim_path = omni.kit.commands.execute(
        "URDFParseAndImportFile", urdf_path=URDF_PATH, import_config=import_config
    )
    if not status:
        raise RuntimeError("URDFParseAndImportFile failed")
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    counts = tune_stage(stage, root_prim_path=prim_path if isinstance(prim_path, str) else None)
    _cleanup_target()
    ok = stage.Export(USD_PATH)
    if not ok:
        raise RuntimeError(f"stage.Export failed -> {USD_PATH}")
    print(f"[import_isaac] wrote {USD_PATH} (exported from the open stage, robot prim {prim_path})")
    return USD_PATH, counts


# ------------------------------------------------------------------- entry point
def _bootstrap():
    """Launch a SimulationApp iff we are not already inside a running Kit app."""
    try:
        import omni.kit.app

        if omni.kit.app.get_app() is not None:
            return None
    except Exception:
        pass
    from isaacsim import SimulationApp

    return SimulationApp({"headless": HEADLESS, "width": 1280, "height": 720})


def main():
    app = _bootstrap()
    try:
        usd_path, counts = import_and_tune()
        print("=" * 78)
        print("SUMMARY")
        print(f"  urdf            : {URDF_PATH}")
        print(f"  usd             : {usd_path}")
        print(f"  joints / drive  : {counts['joints']} / {counts['tuned_joints']}")
        print(f"  colliders       : {counts['colliders']}")
        print(f"  rigid bodies    : {counts['bodies']}")
        print(f"  articulation    : {counts['articulation_roots']}")
        print("  next            : run verify_isaac_51.py (smoke test), then isaac_lab/train.py")
        print("=" * 78)
    finally:
        if app is not None:
            app.close()


if __name__ == "__main__":
    main()
