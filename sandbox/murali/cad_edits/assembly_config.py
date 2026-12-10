"""Shared assembly transforms, hardware dimensions, and geometry helpers for GatorGrasp CAD edits."""

import os
import numpy as np
import trimesh
import manifold3d as mf

REPO_ROOT = r"d:\My_Projects\GitHub_Projects\GatorGrasp"
CAD_DIR = os.path.join(REPO_ROOT, "cad")
ORIG_CAD_DIR = os.path.join(CAD_DIR, "original_hand_model")
NEW_CAD_DIR = os.path.join(CAD_DIR, "new_hand_model")
EDITS_DIR = os.path.join(REPO_ROOT, "sandbox", "murali", "cad_edits")
OUT_DIR = os.path.join(EDITS_DIR, "newCadFiles")
FOREARM_KIT_DIR = os.path.join(OUT_DIR, "forearm_servo_bed")
OPTIONAL_DIR = os.path.join(FOREARM_KIT_DIR, "optional_shell_mounts")
NEW_PALM_DIR = os.path.join(OUT_DIR, "newServoPalm")

NEW_PALM_SUBDIRS = {
    "robpart2V4.stl": "01_forearm_and_myoware",
    "robpart3V4.stl": "01_forearm_and_myoware",
    "robpart4V4.stl": "01_forearm_and_myoware",
    "robpart5V4.stl": "01_forearm_and_myoware",
    "ForearmElectronicsCaddy.stl": "01_forearm_and_myoware",
    "i2_WristLargeV2.stl": "02_palm_and_wrist_core",
    "i2_PalmPDI6225V3.stl": "02_palm_and_wrist_core",
    "i2_PulleyX5V1.stl": "02_palm_and_wrist_core",
    "i2_WristGearV1.stl": "02_palm_and_wrist_core",
    "RotaWrist1V4.stl": "02_palm_and_wrist_core",
    "RotaWrist2V3.stl": "02_palm_and_wrist_core",
    "RotaWrist3V3.stl": "02_palm_and_wrist_core",
    "WristGearsV5.stl": "02_palm_and_wrist_core",
    "i2_HandPDI6225V2.stl": "03_dorsal_covers_pick_one",
    "i2_HandPDI6225V2_team.stl": "03_dorsal_covers_pick_one",
    "i2_FingersX5V2.stl": "04_fingers_and_molds",
    "i2_FingersTipX5V2.stl": "04_fingers_and_molds",
    "i2_CoverFingerV3.stl": "04_fingers_and_molds",
    "i2_FingersMoldX5V3.stl": "04_fingers_and_molds",
}


def new_palm_path(filename: str, ensure_dir: bool = False) -> str:
    """Return organized subfolder path for a file inside newCadFiles/newServoPalm/."""
    subdir = NEW_PALM_SUBDIRS.get(filename, "")
    folder = os.path.join(NEW_PALM_DIR, subdir) if subdir else NEW_PALM_DIR
    if ensure_dir:
        os.makedirs(folder, exist_ok=True)
    return os.path.join(folder, filename)


RENDERS_DIR = os.path.join(EDITS_DIR, "verification_renders")
RENDERS_FOREARM_DIR = os.path.join(RENDERS_DIR, "forearm_servo_bed")
RENDERS_NSP_DIR = os.path.join(RENDERS_DIR, "newServoPalm")
RENDERS_NSP_DIAG_DIR = os.path.join(RENDERS_NSP_DIR, "diagnostics")
RENDERS_NSP_VIEWS_DIR = os.path.join(RENDERS_NSP_DIR, "multiview_turntable")

# Forearm shell assembly transforms into global forearm frame:
# Origin frame = robpart4V4.stl native frame (Z=0 elbow opening, Z=198 wrist cap, +Y dorsal, -Y palmar).
DX_P5, DY_P5, DZ_P5 = -0.30, 40.74, 0.0
DX_P2, DY_P2, DZ_P2 = -2.95, 43.23, 100.49
DX_P3, DY_P3, DZ_P3 = DX_P2 + 0.62, DY_P2 - 40.17, 100.49

# Shifted inward servo bed global layout (y_top = 44.2 flat backplate on Z_bed=0 in print frame):
Y_BED_TOP = 44.2
FLANGE_Y_DEPTH = 28.0  # servo flange rests at Y_global = 44.2 - 28.0 = 16.2

# 5 MG995 servos: (cx, y_top, cz, pulley_dir)
# Back 2 grouped on left so PCB fits beside them on right; Front 3 contoured in distal taper.
# Alternating pulley_dir (+1 / -1) keeps 27mm circular pulleys non-overlapping between adjacent bays.
SERVOS = [
    {"name": "BackL",  "cx": -29.0, "y_top": Y_BED_TOP, "cz":  61.0, "pulley_dir": +1},
    {"name": "BackR",  "cx":  -7.0, "y_top": Y_BED_TOP, "cz":  61.0, "pulley_dir": -1},
    {"name": "FrontL", "cx": -24.8, "y_top": Y_BED_TOP, "cz": 137.3, "pulley_dir": -1},
    {"name": "FrontM", "cx":  -4.5, "y_top": Y_BED_TOP, "cz": 137.3, "pulley_dir": +1},
    {"name": "FrontR", "cx": +15.6, "y_top": Y_BED_TOP, "cz": 137.3, "pulley_dir": -1},
]

# Custom PCB nominal (55 x 45 x 14 mm) and keepout (15 x 55 x 46 mm):
PCB_DIMS = (14.0, 55.0, 45.0)
PCB_KEEPOUT = (15.0, 55.0, 46.0)
PCB_CENTER = (14.5, 22.0, 65.0)   # X=[7.0, 22.0], Y=[-5.5, 49.5], Z=[42.0, 88.0]

# 2S Battery pack nominal (70 x 37 x 20 mm) and keepout (71 x 38 x 21 mm):
BATT_DIMS = (70.0, 37.0, 20.0)
BATT_KEEPOUT = (71.0, 38.0, 21.0)
BATT_CENTER = (-4.0, 26.0, 99.4)  # X=[-39.5, 31.5], Y=[7.0, 45.0], Z=[88.9, 109.9]

# Cable routing global Z positions:
CB_Z_RANGE = (94.8, 102.0)    # RobCableBackV3 sits cleanly beneath Battery cradle
CF_Z_RANGE = (164.8, 170.5)   # RobCableFrontV3 mounts directly onto shifted bed front wall


def load_cad(name: str) -> trimesh.Trimesh:
    for root in (CAD_DIR, ORIG_CAD_DIR, NEW_CAD_DIR):
        cand = os.path.join(root, name)
        if os.path.exists(cand):
            return trimesh.load(cand, force="mesh")
    raise FileNotFoundError(f"CAD file '{name}' not found under {CAD_DIR}")


def to_mf(mesh: trimesh.Trimesh) -> mf.Manifold:
    return mf.Manifold(
        mf.Mesh(
            vert_properties=np.asarray(mesh.vertices, dtype=np.float32),
            tri_verts=np.asarray(mesh.faces, dtype=np.uint32),
        )
    )


def from_mf(m: mf.Manifold) -> trimesh.Trimesh:
    mm = m.to_mesh()
    verts = np.asarray(mm.vert_properties[:, :3], dtype=np.float64)
    faces = np.asarray(mm.tri_verts, dtype=np.int64)
    out = trimesh.Trimesh(vertices=verts, faces=faces, process=False)
    return out


def load_assembled_shells():
    """Return dict of forearm shell meshes in global assembly coordinates."""
    p4 = load_cad("robpart4V4.stl")
    p5 = load_cad("robpart5V4.stl")
    p5.apply_translation([DX_P5, DY_P5, DZ_P5])
    p2 = load_cad("robpart2V4.stl")
    p2.apply_translation([DX_P2, DY_P2, DZ_P2])
    p3 = load_cad("robpart3V4.stl")
    p3.apply_translation([DX_P3, DY_P3, DZ_P3])
    return {"robpart4V4": p4, "robpart5V4": p5, "robpart2V4": p2, "robpart3V4": p3}


def make_servo_keepout(cx: float, y_top: float, cz: float, pulley_dir: int) -> trimesh.Trimesh:
    """Create conservative MG995 + flange + pulley keepout mesh in global frame."""
    case_top = y_top - 2.7
    case_bot = y_top - FLANGE_Y_DEPTH - 9.5
    b1 = trimesh.creation.box([19.8, case_top - case_bot, 40.7])
    b1.apply_translation([cx, 0.5 * (case_top + case_bot), cz])
    flange = trimesh.creation.box([19.8, 2.5, 54.0])
    flange.apply_translation([cx, y_top - FLANGE_Y_DEPTH + 1.25, cz])
    p_cyl = trimesh.creation.cylinder(radius=13.5, height=5.0, sections=24)
    p_cyl.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    p_cyl.apply_translation([cx, case_bot - 2.5, cz + pulley_dir * 10.0])
    return trimesh.util.concatenate([b1, flange, p_cyl])
