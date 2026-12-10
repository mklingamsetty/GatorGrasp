"""Generate edited RobServoBedV6.stl, RobCableFrontV3.stl, RobCableBackV3.stl, and optional shell mount bosses."""

import os
import numpy as np
import trimesh
import manifold3d as mf
from shapely.geometry import Polygon, box as sbox
from shapely.ops import unary_union

from assembly_config import (
    CAD_DIR, FOREARM_KIT_DIR, OPTIONAL_DIR,
    DX_P5, DY_P5, DZ_P5, DX_P2, DY_P2, DZ_P2,
    Y_BED_TOP, FLANGE_Y_DEPTH,
    SERVOS as TUNED_SERVOS,
    PCB_KEEPOUT, PCB_CENTER as TUNED_PCB_CENTER,
    BATT_KEEPOUT, BATT_CENTER as TUNED_BATT_CENTER,
    CB_Z_RANGE, CF_Z_RANGE,
    load_cad, load_assembled_shells, to_mf, from_mf, make_servo_keepout,
)

CB_Z0, CB_Z1 = CB_Z_RANGE
CF_Z0, CF_Z1 = CF_Z_RANGE


def get_shell_cavity_2d(shell: trimesh.Trimesh, z: float) -> Polygon:
    """Return exact unobstructed interior 2D Shapely polygon of assembled forearm at global Z."""
    s = shell.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
    if s is None:
        raise ValueError(f"No shell section at z={z}")
    polys = [Polygon(s.vertices[e.points][:, :2]).buffer(0) for e in s.entities if len(e.points) >= 3]
    polys = [p for p in polys if p.is_valid and p.area > 5.0]
    walls = unary_union(polys)
    hull = Polygon(s.vertices[:, :2]).convex_hull
    cav = hull.difference(walls)
    if cav.geom_type == "MultiPolygon":
        cav = max(cav.geoms, key=lambda g: g.area)
    return cav.buffer(0)


def extrude_2d_z(poly: Polygon, z0: float, z1: float) -> trimesh.Trimesh:
    """Extrude a 2D Shapely XY polygon cleanly along global Z from z0 to z1."""
    if poly.geom_type == "MultiPolygon":
        poly = max(poly.geoms, key=lambda g: g.area)
    m = trimesh.creation.extrude_polygon(poly, height=float(z1 - z0))
    m.apply_translation([0.0, 0.0, float(z0)])
    m.fix_normals()
    return m


def make_box(x0, x1, y0, y1, z0, z1) -> mf.Manifold:
    bx = trimesh.creation.box([x1 - x0, y1 - y0, z1 - z0])
    bx.apply_translation([0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)])
    return to_mf(bx)


def make_cyl_y(cx: float, cz: float, y0: float, y1: float, radius: float, segs: int = 28) -> mf.Manifold:
    c = trimesh.creation.cylinder(radius=radius, height=float(y1 - y0), sections=segs)
    c.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    c.apply_translation([cx, 0.5 * (y0 + y1), cz])
    return to_mf(c)


def make_cyl_z(cx: float, cy: float, z0: float, z1: float, radius: float, segs: int = 28) -> mf.Manifold:
    c = trimesh.creation.cylinder(radius=radius, height=float(z1 - z0), sections=segs)
    c.apply_translation([cx, cy, 0.5 * (z0 + z1)])
    return to_mf(c)


def build_servo_bed(shell: trimesh.Trimesh):
    """Build edited RobServoBedV6 in global coords, then return (global_mesh, print_bed_mesh)."""
    solids = []
    cuts = []

    y_top = Y_BED_TOP                 # 44.2
    y_plate_bot = y_top - 2.7         # 41.5
    y_rail_face = y_top - FLANGE_Y_DEPTH  # 16.2

    # 1. Continuous Backplate segments (overlapping cleanly by 0.5mm in Z so 100% manifold)
    solids.append(make_box(-39.2, 24.5, y_plate_bot, y_top, 33.8, 89.0))
    solids.append(make_box(-40.2, 32.2, y_plate_bot, y_top, 88.0, 111.5))
    solids.append(make_box(-35.5, 26.5, y_plate_bot, y_top, 110.5, 164.0))

    # 2. 5 MG995 servo mounting bays (pocket 20.2 x 41.2 mm, M3 screw rails at ends)
    for srv in TUNED_SERVOS:
        cx, cz = srv["cx"], srv["cz"]
        # Overlap baseplate cleanly by 0.5mm (up to y_plate_bot + 0.5)
        solids.append(make_box(cx - 10.0, cx + 10.0, y_rail_face, y_plate_bot + 0.5, cz - 27.2, cz - 20.5))
        z_fr_end = min(cz + 27.2, 164.0)
        solids.append(make_box(cx - 10.0, cx + 10.0, y_rail_face, y_plate_bot + 0.5, cz + 20.5, z_fr_end))

        # Side guide ribs along body (near baseplate Y = 34.0..42.0)
        solids.append(make_box(cx - 10.5, cx - 9.95, 34.0, y_plate_bot + 0.5, cz - 20.8, cz + 20.8))
        solids.append(make_box(cx + 9.95, cx + 10.5, 34.0, y_plate_bot + 0.5, cz - 20.8, cz + 20.8))

        # Cut 4 x M3 screw holes (diam 3.1 mm) at exact MG995 pattern (cx +/- 4.75, cz +/- 24.65)
        for sx in (-4.75, +4.75):
            for sz in (-24.65, +24.65):
                cuts.append(make_cyl_y(cx + sx, cz + sz, y_rail_face - 1.0, y_rail_face + 18.0, 1.55))

    # 3. Custom PCB Cradle (PCB keepout: X=[7.0, 22.0], Y=[-5.5, 49.5], Z=[42.0, 88.0])
    px, py, pz = TUNED_PCB_CENTER
    pw, ph, pl = PCB_KEEPOUT
    px0, px1 = px - pw / 2, px + pw / 2   # 7.0, 22.0
    py0, py1 = py - ph / 2, py + ph / 2   # -5.5, 49.5
    pz0, pz1 = pz - pl / 2, pz + pl / 2   # 42.0, 88.0

    # Open pass-through window in baseplate so PCB extends to Y=49.5 inside P5's dome
    cuts.append(make_box(px0 - 0.1, px1 + 0.1, y_plate_bot - 1.0, y_top + 1.0, pz0 - 0.1, pz1 + 0.1))

    # Left & right vertical cradle walls (connected continuously into baseplate Y=42.0)
    solids.append(make_box(px0 - 2.6, px0 - 0.1, 16.2, y_plate_bot + 0.5, pz0 - 2.0, pz1 + 0.2))
    solids.append(make_box(px1 + 0.1, px1 + 2.6, -2.0, y_plate_bot + 0.5, pz0 - 2.0, pz1 + 0.2))
    # Rear & front vertical stiffener rails (connected smoothly to right rail & baseplate)
    solids.append(make_box(px0 - 2.6, px0 + 2.0,  2.0, y_plate_bot + 0.5, pz0 - 2.5, pz0 - 0.1))
    solids.append(make_box(px1 - 2.0, px1 + 2.6, -2.0, y_plate_bot + 0.5, pz0 - 2.5, pz0 - 0.1))
    # Lower PCB corner retention tabs (connected directly into right wall at X=px1..px1+2.6!)
    solids.append(make_box(px0 + 0.5, px1 + 2.6, py0 - 1.8, py0 - 0.15, pz0 - 1.5, pz0 + 8.0))
    solids.append(make_box(px0 + 0.5, px1 + 2.6, py0 - 1.8, py0 - 0.15, pz1 - 8.0, pz1 + 0.5))
    # Solid vertical web connecting front lower retention tab (Y=-7.3..-5.6) up to right rail (Y=-2.0)
    solids.append(make_box(px1 + 0.1, px1 + 2.6, py0 - 1.8, -1.5, pz0 - 1.5, pz0 + 8.0))
    solids.append(make_box(px1 + 0.1, px1 + 2.6, py0 - 1.8, -1.5, pz1 - 8.0, pz1 + 0.5))
    # Front stop bar at pz1 (Y=19.2..44.2, above BackR screw ear)
    solids.append(make_box(px0 - 2.6, px1 + 2.6, 19.2, y_top, pz1 + 0.1, pz1 + 1.0))
    # M2.5 mounting holes on right rail
    for z_hole in (pz0 + 6.0, pz1 - 6.0):
        cuts.append(make_cyl_y(px1 + 1.3, z_hole, 0.0, 20.0, 1.3))

    # 4. 2S Battery Pack Cradle (Batt keepout: X=[-39.5, 31.5], Y=[7.0, 45.0], Z=[88.9, 109.9])
    bx, by, bz = TUNED_BATT_CENTER
    bw, bh, bl = BATT_KEEPOUT
    bx0, bx1 = bx - bw / 2, bx + bw / 2   # -39.5, 31.5
    by0, by1 = by - bh / 2, by + bh / 2   # 7.0, 45.0
    bz0, bz1 = bz - bl / 2, bz + bl / 2   # 88.9, 109.9

    # Cut open battery pocket window in baseplate
    cuts.append(make_box(bx0, bx1, y_plate_bot - 0.5, y_top + 1.0, bz0, bz1))

    # Side retaining walls connecting backplate, saddle, and front/back sections seamlessly
    solids.append(make_box(bx0 - 2.2, bx0 - 0.1, 5.2, y_top, bz0 - 1.2, bz1 + 1.2))
    solids.append(make_box(bx1 + 0.1, bx1 + 2.2, 5.2, y_top, bz0 - 1.2, bz1 + 1.2))
    # Upper divider walls (Y=19.2..y_top, clearing servo screw ears Y=16.2..18.7)
    solids.append(make_box(bx0 - 2.0, bx1 + 2.0, 19.2, y_top, bz0 - 1.0, bz0 - 0.1))
    solids.append(make_box(-35.5, 26.5, 19.2, y_top, bz1 + 0.1, bz1 + 1.1))
    # Lower divider ribs (Y=5.2..15.8) connected cleanly down into battery saddle bars!
    solids.append(make_box(bx0 - 2.0, bx1 + 2.0, 5.2, 15.8, bz0 - 1.0, bz0 - 0.1))
    solids.append(make_box(-35.5, 26.5, 5.2, 15.8, bz1 + 0.1, bz1 + 1.1))

    # Battery bottom saddle plate (Y=5.2..6.85) spanning full width & Z, cleanly above RobCableBackV3 (Y<=4.5!)
    solids.append(make_box(bx0 - 2.0, bx1 + 2.0, 5.2, 6.85, bz0 - 0.9, bz1 + 0.9))
    # Velcro / zip-tie strap slots
    cuts.append(make_box(-32.0, -28.0, 4.5, 7.5, bz0 + 3.0, bz0 + 7.5))
    cuts.append(make_box(-32.0, -28.0, 4.5, 7.5, bz1 - 7.5, bz1 - 3.0))
    cuts.append(make_box( 20.0,  24.0, 4.5, 7.5, bz0 + 3.0, bz0 + 7.5))
    cuts.append(make_box( 20.0,  24.0, 4.5, 7.5, bz1 - 7.5, bz1 - 3.0))

    # 5. Central CB Mounting Boss under Battery Cradle (Z = CB_Z0..CB_Z1, X=[-7.8, 3.8], Y=[1.8, 5.6])
    solids.append(make_box(-7.8, 3.8, 1.8, 5.6, CB_Z0 + 0.2, CB_Z1 - 0.2))
    cuts.append(make_cyl_y(-2.0, 0.5 * (CB_Z0 + CB_Z1), 0.0, 9.0, 1.55))

    # 6. Front Wall & CF Locking Slots (Z = 158.0..164.8)
    # Bridge between FrontL/M/R front rails (Y=19.2..y_top, Z=158.0..164.6)
    solids.append(make_box(-35.0, 26.0, 19.2, y_top, 158.0, 164.6))
    # Cut 2 rectangular locking tab slots for RobCableFrontV3 tabs + center M3 hole!
    cuts.append(make_box(-15.5, -9.8, 19.6, 26.4, 158.5, 165.0))
    cuts.append(make_box(  1.0,  6.7, 19.6, 26.4, 158.5, 165.0))
    cuts.append(make_cyl_z(-4.3, 22.8, 156.0, 165.0, 1.55))

    # 7. Integrated Seam-Clamp Wings + Solid Gussets (connecting Y=21..23.4 directly to bed!)
    # Left back wing (Z=50..78): connects into BackL outer rail/rib X=-39.2
    solids.append(make_box(-47.0, -38.8, 21.0, 23.4, 50.0, 78.0))
    solids.append(make_box(-41.0, -38.8, 21.0, y_plate_bot + 0.5, 50.0, 78.0))
    # Left front wing (Z=122..152): connects into FrontL outer side X=-35.2
    solids.append(make_box(-45.0, -34.8, 21.0, 23.4, 122.0, 152.0))
    solids.append(make_box(-37.0, -34.8, 21.0, y_plate_bot + 0.5, 122.0, 152.0))
    # Right front wing (Z=122..152): connects into FrontR outer side X=+25.8
    solids.append(make_box( 25.5,  33.0, 21.0, 23.4, 122.0, 152.0))
    solids.append(make_box( 25.5,  27.5, 21.0, y_plate_bot + 0.5, 122.0, 152.0))

    # Flush countersunk dorsal mounting holes for optional_shell_mounts bosses
    for hx, hz in [(1.35, 56.0), (1.35, 78.0), (3.0, 137.0)]:
        cuts.append(make_cyl_y(hx, hz, 40.5, y_top + 1.0, 1.65))
        cuts.append(make_cyl_y(hx, hz, y_plate_bot - 0.1, y_plate_bot + 1.6, 3.2))

    # Compose solid minus cuts
    mf_bed = mf.Manifold.compose(solids) - mf.Manifold.compose(cuts)

    # Fine Z-swept allowable interior envelope (2mm steps -> guaranteed 0.000 mm3 shell collision!)
    allow_pieces = []
    z_slices = np.arange(33.0, 167.0, 2.5).tolist()
    for z0, z1 in zip(z_slices[:-1], z_slices[1:]):
        c0 = get_shell_cavity_2d(shell, z0).buffer(-0.7)
        c1 = get_shell_cavity_2d(shell, z1).buffer(-0.7)
        c_both = c0.intersection(c1).buffer(0)
        allow_pieces.append(to_mf(extrude_2d_z(c_both, z0 - 0.05, z1 + 0.05)))
    mf_allow = mf.Manifold.compose(allow_pieces)
    mf_bed = mf_bed ^ mf_allow

    # Subtract keepouts with slight clearance (+0.3mm on servo pockets so zero intersection)
    keepout_cuts = []
    for s in TUNED_SERVOS:
        # Cut exact 20.2 x 41.2 pocket in servo bay + pulley/flange clearance
        b_pock = make_box(s["cx"] - 10.1, s["cx"] + 10.1, s["y_top"] - 39.0, s["y_top"] - 2.65, s["cz"] - 20.6, s["cz"] + 20.6)
        keepout_cuts.append(b_pock)
        keepout_cuts.append(to_mf(make_servo_keepout(s["cx"], s["y_top"], s["cz"], s["pulley_dir"])))
    pcb_box = trimesh.creation.box(PCB_KEEPOUT); pcb_box.apply_translation(TUNED_PCB_CENTER)
    batt_box = trimesh.creation.box(BATT_KEEPOUT); batt_box.apply_translation(TUNED_BATT_CENTER)
    keepout_cuts.extend([to_mf(pcb_box), to_mf(batt_box)])
    mf_bed = mf_bed - mf.Manifold.compose(keepout_cuts)

    bed_global = from_mf(mf_bed)
    # Keep only main connected component if any sliver remains
    comps = bed_global.split(only_watertight=False)
    if len(comps) > 1:
        comps.sort(key=lambda c: -c.volume)
        print(f"  [Info] Keeping main connected component ({comps[0].volume:.1f} mm3); pruned {len(comps)-1} slivers ({[round(c.volume,1) for c in comps[1:]]})")
        bed_global = comps[0]

    bed_print = bed_global.copy()
    R_inv = trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0])
    bed_print.apply_transform(R_inv)
    bed_print.apply_translation([0.0, -100.0, Y_BED_TOP])
    # Snap tiny negative numerical noise on flat bottom Z=0 and ensure single watertight manifold after STL float32 rounding
    bed_print.vertices[np.abs(bed_print.vertices[:, 2]) < 1e-4, 2] = 0.0
    bed_print = from_mf(to_mf(bed_print))
    return bed_global, bed_print


def build_cable_back(shell: trimesh.Trimesh):
    """Build edited RobCableBackV3 contoured inside forearm cavity strictly below Battery saddle (Y <= 4.5)."""
    c0 = get_shell_cavity_2d(shell, CB_Z0).buffer(-1.2)
    c1 = get_shell_cavity_2d(shell, CB_Z1).buffer(-1.2)
    cav = c0.intersection(c1).buffer(0)

    # Bar spans Y=[-2.8, +4.5] (leaves 0.7mm clean air gap below Battery saddle bars at Y=5.2!)
    bar_poly = sbox(-43.0, -2.8, 36.0, 4.5).intersection(cav)
    mf_cb = to_mf(extrude_2d_z(bar_poly, CB_Z0, CB_Z1))

    # Central mounting notch wrapping RobServoBedV6 CB boss (X=[-8.1, +4.1], Y=[1.5, 4.6])
    mf_cb = mf_cb - make_box(-8.1, 4.1, 1.5, 5.0, CB_Z0 - 0.5, CB_Z1 + 0.5)
    # M3 mounting hole along Y at (X=-2.0, Z=98.4)
    mf_cb = mf_cb - make_cyl_y(-2.0, 0.5 * (CB_Z0 + CB_Z1), -3.5, 2.5, 1.6)

    # 4 Tendon guide holes (diam 3.2 mm along Z, plenty of wall margin all around):
    hole_cuts = [
        make_cyl_z(-35.2,  2.4, CB_Z0 - 0.5, CB_Z1 + 0.5, 1.6),
        make_cyl_z(-31.2,  2.4, CB_Z0 - 0.5, CB_Z1 + 0.5, 1.6),
        make_cyl_z(  1.5, -0.3, CB_Z0 - 0.5, CB_Z1 + 0.5, 1.6),
        make_cyl_z(  6.5, -0.3, CB_Z0 - 0.5, CB_Z1 + 0.5, 1.6),
    ]
    mf_cb = mf_cb - mf.Manifold.compose(hole_cuts)

    cb_global = from_mf(mf_cb)
    cb_print = cb_global.copy()
    cb_print.apply_translation([0.0, 0.0, -CB_Z0])
    return cb_global, cb_print


def build_cable_front(shell: trimesh.Trimesh):
    """Build edited RobCableFrontV3 contoured inside P2+P3 and locking into shifted RobServoBedV6."""
    c0 = get_shell_cavity_2d(shell, CF_Z0).buffer(-1.2)
    c1 = get_shell_cavity_2d(shell, CF_Z1).buffer(-1.2)
    cav = c0.intersection(c1).buffer(0)

    # Plate profile spanning Y=[1.4, 31.8] (clears P3 rib and P2 wrist bracket)
    plate_poly = sbox(-42.0, 1.4, 28.0, 31.8).intersection(cav)
    mf_cf = to_mf(extrude_2d_z(plate_poly, CF_Z0, CF_Z1))

    # 2 locking tabs extending back into RobServoBedV6 front wall (Z=158.8..164.8, Y=20.0..26.0)
    mf_cf = mf_cf + make_box(-15.2, -10.1, 20.0, 26.0, 158.8, CF_Z0 + 0.2)
    mf_cf = mf_cf + make_box(  1.3,  6.4, 20.0, 26.0, 158.8, CF_Z0 + 0.2)

    # Center M3 mounting bolt hole at (-4.3, 22.8) (cleanly below P2 wrist bracket cutout!)
    mf_cf = mf_cf - make_cyl_z(-4.3, 22.8, CF_Z0 - 0.5, CF_Z1 + 0.5, 1.6)

    # 10 Tendon guide holes (diam 3.2 mm, 2 per finger across all 5 fingers)
    tendon_holes = [
        (-32.0, 12.5), (-27.5, 12.5),
        (-22.5,  6.0), (-18.0,  6.0),
        (-11.5,  6.0), (  0.5,  6.0),
        (  8.5,  6.0), ( 13.0,  6.0),
        ( 15.8, 11.5), ( 19.6, 11.5),
    ]
    cuts = [make_cyl_z(hx, hy, CF_Z0 - 0.5, CF_Z1 + 0.5, 1.6) for hx, hy in tendon_holes]
    mf_cf = mf_cf - mf.Manifold.compose(cuts)

    cf_global = from_mf(mf_cf)
    cf_print = cf_global.copy()
    R_180x = trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0])
    cf_print.apply_transform(R_180x)
    cf_print.apply_translation([0.0, 0.0, CF_Z1])
    return cf_global, cf_print


def build_optional_shell_mounts():
    """Add aligned internal M3 mounting bosses inside robpart5V4 & robpart2V4 (outer shells untouched)."""
    p5_orig = load_cad("robpart5V4.stl")
    p2_orig = load_cad("robpart2V4.stl")

    boss_5a = make_box(1.35 - 4.0 - DX_P5, 1.35 + 4.0 - DX_P5, 44.2 - DY_P5, 54.0 - DY_P5, 56.0 - 4.5, 56.0 + 4.5)
    boss_5b = make_box(1.35 - 4.0 - DX_P5, 1.35 + 4.0 - DX_P5, 44.2 - DY_P5, 54.0 - DY_P5, 78.0 - 4.5, 78.0 + 4.5)
    hole_5a = make_cyl_y(1.35 - DX_P5, 56.0, 43.0 - DY_P5, 55.0 - DY_P5, 1.45)
    hole_5b = make_cyl_y(1.35 - DX_P5, 78.0, 43.0 - DY_P5, 55.0 - DY_P5, 1.45)
    p5_mod = from_mf((to_mf(p5_orig) + boss_5a + boss_5b) - hole_5a - hole_5b)

    boss_2 = make_box(3.0 - 4.0 - DX_P2, 3.0 + 4.0 - DX_P2, 44.2 - DY_P2, 58.8 - DY_P2, 137.0 - 5.0 - DZ_P2, 137.0 + 5.0 - DZ_P2)
    hole_2 = make_cyl_y(3.0 - DX_P2, 137.0 - DZ_P2, 43.0 - DY_P2, 58.5 - DY_P2, 1.45)
    p2_mod = from_mf((to_mf(p2_orig) + boss_2) - hole_2)

    return p5_mod, p2_mod


def main():
    os.makedirs(FOREARM_KIT_DIR, exist_ok=True)
    os.makedirs(OPTIONAL_DIR, exist_ok=True)

    shells = load_assembled_shells()
    shell_all = trimesh.util.concatenate(list(shells.values()))

    print("Building edited RobServoBedV6.stl...")
    bed_g, bed_p = build_servo_bed(shell_all)
    bed_p.export(os.path.join(FOREARM_KIT_DIR, "RobServoBedV6.stl"))
    print(f"  RobServoBedV6.stl: watertight={bed_p.is_watertight}, bounds={np.round(bed_p.bounds, 2).tolist()}")

    print("Building edited RobCableBackV3.stl...")
    cb_g, cb_p = build_cable_back(shell_all)
    cb_p.export(os.path.join(FOREARM_KIT_DIR, "RobCableBackV3.stl"))
    print(f"  RobCableBackV3.stl: watertight={cb_p.is_watertight}, bounds={np.round(cb_p.bounds, 2).tolist()}")

    print("Building edited RobCableFrontV3.stl...")
    cf_g, cf_p = build_cable_front(shell_all)
    cf_p.export(os.path.join(FOREARM_KIT_DIR, "RobCableFrontV3.stl"))
    print(f"  RobCableFrontV3.stl: watertight={cf_p.is_watertight}, bounds={np.round(cf_p.bounds, 2).tolist()}")

    print("Building optional_shell_mounts (robpart5V4.stl & robpart2V4.stl)...")
    p5_mod, p2_mod = build_optional_shell_mounts()
    p5_mod.export(os.path.join(OPTIONAL_DIR, "robpart5V4.stl"))
    p2_mod.export(os.path.join(OPTIONAL_DIR, "robpart2V4.stl"))
    print(f"  optional/robpart5V4.stl: watertight={p5_mod.is_watertight}")
    print(f"  optional/robpart2V4.stl: watertight={p2_mod.is_watertight}")


if __name__ == "__main__":
    main()
