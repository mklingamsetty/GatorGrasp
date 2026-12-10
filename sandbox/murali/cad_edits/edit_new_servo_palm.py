"""Generate complete Servo-in-Palm + Shortened Flared Forearm CAD kit in newCadFiles/newServoPalm/."""

import os
import numpy as np
import trimesh
import manifold3d as mf
from shapely.geometry import Polygon

from assembly_config import (
    NEW_PALM_DIR, new_palm_path, BATT_KEEPOUT,
    DX_P5, DY_P5, DZ_P5, DX_P2, DY_P2, DZ_P2, DX_P3, DY_P3, DZ_P3,
    load_cad, load_assembled_shells, to_mf, from_mf,
)
from edit_forearm_internals import get_shell_cavity_2d, extrude_2d_z, make_box
from edit_topsurface import (
    FONT_PATH, TEAM_FONT_PATH, TEXT_STR, TEAM_NAMES,
    text_to_polygons, load_uf_monogram_poly, load_uf_gator_poly,
)

# Shortened (198 -> 140 mm) & flared (+14 mm proximal rim) forearm layout in Z'=[0..140] global frame:
SHORT_BATT_CENTER  = (-2.5, 24.5, 68.3)     # 71 x 38 x 21 transverse 2S pack (Z'=[57.8, 78.8])
SHORT_PCB_DIMS     = (56.0, 15.0, 46.0)     # 55 x 45 x 14 mm PCB + tolerance
SHORT_PCB_CENTER   = (-9.8, 16.8, 101.9)    # Z'=[78.9, 124.9], Y=[9.3, 24.3]
SHORT_WRIST_DIMS   = (39.0, 21.0, 41.5)     # 6th JX PDI-6225MG (38 x 20.2 x 40.5 + tol)
SHORT_WRIST_CENTER = (-12.0, 34.9, 99.65)   # Z'=[78.9, 120.4], Y=[24.4, 45.4] -> 0.000 mm3 collision!

# Circumferential angles around socket centerline at Z'=36.5 (2 top in P5, 2 bottom in P4):
MYOWARE_STATIONS = [
    {"name": "TopR", "shell": "robpart5V4", "deg":  +46.0, "z": 36.5},
    {"name": "TopL", "shell": "robpart5V4", "deg": +134.0, "z": 36.5},
    {"name": "BotR", "shell": "robpart4V4", "deg":  -46.0, "z": 36.5},
    {"name": "BotL", "shell": "robpart4V4", "deg": -134.0, "z": 36.5},
]
# MyoWare 2.0 + Link Shield pocket sizes (37.57 x 35.90 mm + margin; snaps 25.40 x 23.62 mm):
MYOWARE_W, MYOWARE_H = 38.6, 37.0
SNAP_TRIANGLE = [(-12.7, -11.81), (+12.7, -11.81), (0.0, +11.81)]  # (u, w) in mm

# Closed-Palm Dorsal Shift: lifts 5x JX PDI-6225MG (+5.0mm dorsally -> Z_wl = -10.5..+27.5, tabs inside WL)
# paired with compact Ø13.4 x 6.0mm 25T-splined dual-groove pulleys (Z_wl = 22.8..28.8) under +3.5mm slim dorsal cover.
# Format: (name, [cx_wl, cy_wl], [dir_x, dir_y], knuckle_spline_sign)
PALM_DORSAL_SHIFT = 3.5
PALM_SERVO_DEFS = [
    ("Pinky",  [-43.05, 34.50], [ 0.163,  0.987], -1),
    ("Ring",   [-22.45, 16.00], [-0.085, -0.996], +1),
    ("Middle", [  0.00,  5.50], [ 0.000,  1.000], -1),
    ("Index",  [ 21.95, 15.50], [-0.060,  0.998], -1),
    ("Thumb",  [  1.80, 56.40], [ 0.980, -0.197], +1),
]

# Isolated non-crossing wire lane waypoints routed strictly through the palm cover (i2_PalmPDI6225V3, Z<0):
# - 4 finger servos exit into open-topped drop pockets -> 4 walled channels (Z=-14.2..-10.55) passing below Thumb (Y<=71.5)
#   and climbing a smooth wrist exit ramp (Y=70.8..81.2, Z_floor=-14.2 -> -2.5) above the PP wrist lip into the wrist bridge.
# - Thumb exits into an upper-tier palm-cover pocket & channel (Z=-9.2..+0.6, >=1.35mm above Pinky) around Thumb's -X side.
PALM_WIRE_LANES_WL = {
    "Pinky":  [(-39.3, 57.4), (-36.0, 59.8), (-26.5, 59.8), (-18.0, 66.5), (-13.4, 71.5), (-13.4, 79.5)],
    "Ring":   [(-20.4, 38.9), (-17.5, 45.0), (-16.0, 58.0), (-10.5, 66.5), ( -8.8, 71.5), ( -8.8, 79.5)],
    "Middle": [(  0.0, 28.5), ( -3.5, 39.0), ( -5.0, 58.0), ( -4.5, 66.5), ( -4.2, 71.5), ( -4.2, 79.5)],
    "Index":  [( 20.6, 38.5), ( 12.0, 44.0), (  6.0, 58.0), (  0.8, 66.5), (  0.4, 71.5), (  0.4, 79.5)],
}
PALM_THUMB_WIRE_LANE_WL = [(-20.6, 60.4), (-20.4, 65.0), (-18.8, 70.8), (-17.6, 75.5), (-17.6, 79.5)]

PALM_TENDON_BORES_WL = {
    "Pinky":  (-48.5,   2.2),
    "Ring":   (-25.3, -14.2),
    "Middle": (  0.0, -26.1),
    "Index":  ( 24.5, -16.7),
    "Thumb":  ( 32.3,  52.8),
}

PALM_TENDON_EXITS_WL = [
    ("Pinky",  [-47.1, 11.0, -2.0], [-49.5,  -6.0, -2.0]),
    ("Ring",   [-24.6, -5.3, -2.0], [-25.5, -24.0, -2.0]),
    ("Middle", [ -0.1,-17.1, -2.0], [  0.0, -35.0, -2.0]),
    ("Index",  [ 23.8, -7.7, -2.0], [ 24.8, -26.0, -2.0]),
    ("Thumb",  [ 23.4, 52.0, -2.2], [ 38.0,  48.0, -2.2]),
]


def _make_palm_box(dims, ctr, dir_xy, zc: float) -> trimesh.Trimesh:
    dl = np.array([dir_xy[0], dir_xy[1], 0.0], dtype=float)
    dl /= np.linalg.norm(dl)
    ds = np.array([-dl[1], dl[0], 0.0], dtype=float)
    T = np.eye(4)
    T[:3, 0] = dl; T[:3, 1] = ds; T[:3, 2] = [0.0, 0.0, 1.0]
    T[:3, 3] = [ctr[0], ctr[1], zc]
    m = trimesh.creation.box(dims)
    m.apply_transform(T)
    return m


def _sec_polys_xy(mesh: trimesh.Trimesh, zval: float):
    """Extract clean World-XY Shapely union of cross-section at horizontal Z=zval."""
    from shapely.ops import unary_union
    sec = mesh.section(plane_origin=[0.0, 0.0, zval], plane_normal=[0.0, 0.0, 1.0])
    if not sec:
        return Polygon()
    p2d, to3d = sec.to_2D()
    ps = []
    for po in p2d.polygons_full:
        c_e = np.array(po.exterior.coords)
        ext = (to3d @ np.column_stack([c_e, np.zeros(len(c_e)), np.ones(len(c_e))]).T).T[:, :2]
        ints = []
        for ir in po.interiors:
            ci = np.array(ir.coords)
            ints.append((to3d @ np.column_stack([ci, np.zeros(len(ci)), np.ones(len(ci))]).T).T[:, :2])
        ps.append(Polygon(ext, ints).buffer(0))
    return unary_union(ps).buffer(0)


def build_palm_servo_models():
    """Nominal 5x JX PDI-6225MG bodies (40.5x20.2x38mm), tabs (inside WL) & compact Ø13.4x6.0mm 25T pulleys in WL coords."""
    models = []
    for nm, ctr, dl_xy, kn_s in PALM_SERVO_DEFS:
        dl = np.array([dl_xy[0], dl_xy[1], 0.0], dtype=float)
        dl /= np.linalg.norm(dl)
        sp = np.array([ctr[0], ctr[1], 0.0]) + kn_s * 10.0 * dl
        body = _make_palm_box([40.5, 20.2, 38.0], ctr, dl_xy, 8.5)    # Z_wl = [-10.5 .. +27.5]
        tab  = _make_palm_box([52.4, 20.2, 2.5],  ctr, dl_xy, 17.25)  # Z_wl = [16.0 .. 18.5] (bolted onto WL bosses)
        pul  = trimesh.creation.cylinder(radius=6.7, height=6.0, sections=32)
        pul.apply_translation([sp[0], sp[1], 25.8])                     # Z_wl = [22.8 .. 28.8]
        models.append((nm, ctr, dl_xy, kn_s, sp, body, tab, pul))
    return models


def build_low_profile_pulleys() -> trimesh.Trimesh:
    """Build 5 compact dual-groove 25T-splined pulleys (Ø13.4 x 6.0mm) that attach directly to JX PDI-6225MG 25T servo heads."""
    pts = [
        (3.1, 0.0), (6.7, 0.0), (6.7, 0.8),
        (4.95, 1.15), (4.95, 2.25), (6.7, 2.6),
        (6.7, 3.4), (4.95, 3.75), (4.95, 4.85),
        (6.7, 5.2), (6.7, 5.8), (6.3, 6.0), (3.1, 6.0), (3.1, 0.0),
    ]
    rev = trimesh.creation.revolve(pts, sections=64)
    core = trimesh.creation.cylinder(radius=3.45, height=6.0, sections=64)
    core.apply_translation([0.0, 0.0, 3.0])

    # True 25-tooth Futaba/JX 25T internal spline socket (r_tip=2.66mm, r_val=3.04mm, Z=0.0..3.45mm) + 0.40mm lead-in
    n_teeth = 25
    sp_pts = []
    for i in range(n_teeth):
        a0 = 2.0 * np.pi * i / n_teeth
        da = 2.0 * np.pi / n_teeth
        for frac, rad in [(0.0, 2.66), (0.30, 2.66), (0.45, 3.04), (0.85, 3.04)]:
            ang = a0 + frac * da
            sp_pts.append((rad * np.cos(ang), rad * np.sin(ang)))
    spline_mesh = extrude_2d_z(Polygon(sp_pts), -0.2, 3.45)
    lead_in = trimesh.creation.cone(radius=3.20, height=1.20, sections=48)
    lead_in.apply_translation([0.0, 0.0, -0.10])

    # 1.30mm solid M3 thrust flange (Z=3.45..4.75) + M3 screw bore + top Ø6.10mm screw head counterbore
    screw = trimesh.creation.cylinder(radius=1.625, height=7.0, sections=32)
    screw.apply_translation([0.0, 0.0, 3.0])
    csink = trimesh.creation.cylinder(radius=3.05, height=2.0, sections=32)
    csink.apply_translation([0.0, 0.0, 5.75])
    tie1 = trimesh.creation.cylinder(radius=0.88, height=7.0, sections=20)
    tie1.apply_translation([5.05, 0.0, 3.0])
    tie2 = trimesh.creation.cylinder(radius=0.88, height=7.0, sections=20)
    tie2.apply_translation([-5.05, 0.0, 3.0])
    single = _drop_zero_vol_slivers(
        from_mf((to_mf(rev) + to_mf(core)) - mf.Manifold.compose([to_mf(x) for x in (spline_mesh, lead_in, screw, csink, tie1, tie2)])),
        positive_only=True,
    )
    offsets = [(-17.0, 16.0), (0.0, 16.0), (17.0, 16.0), (-8.5, 0.0), (8.5, 0.0)]
    parts = []
    for ox, oy in offsets:
        c = single.copy()
        c.apply_translation([ox, oy, 0.0])
        parts.append(c)
    return trimesh.util.concatenate(parts)


def z_warp_map(z: np.ndarray) -> np.ndarray:
    """Monotonic map compressing original Z=[0..198] to Z'=[0..140] while preserving seam & wrist 1:1."""
    z = np.asarray(z, dtype=float)
    out = np.empty_like(z)
    m0 = z <= 22.0
    m1 = (z > 22.0) & (z <= 96.0)
    m2 = (z > 96.0) & (z <= 108.0)     # P4/P5 <-> P2/P3 interlocking seam [100.5..105.6] -> [72.5..77.6]
    m3 = (z > 108.0) & (z <= 160.0)
    m4 = z > 160.0                     # Distal wrist collar [160..198] -> [102..140] 1:1
    out[m0] = z[m0]
    out[m1] = 22.0 + (z[m1] - 22.0) * (46.0 / 74.0)
    out[m2] = z[m2] - 28.0
    out[m3] = 80.0 + (z[m3] - 108.0) * (22.0 / 52.0)
    out[m4] = z[m4] - 58.0
    return out


def flare_warp_vertices(verts: np.ndarray, r_flare: float = 14.0, z_fade: float = 66.0, cy_seam: float = 23.4) -> np.ndarray:
    """Shorten axially and apply smooth +14mm proximal opening flare centered on seam plane Y=23.4."""
    pts = verts.copy()
    pts[:, 2] = z_warp_map(pts[:, 2])
    z = pts[:, 2]
    t = np.clip((z_fade - z) / z_fade, 0.0, 1.0)
    w = t ** 1.4
    cx = 1.8 - 0.04 * z
    dx = pts[:, 0] - cx
    dy = pts[:, 1] - cy_seam
    r = np.hypot(dx, dy)
    mask = r > 1e-3
    ux = np.zeros_like(dx)
    uy = np.zeros_like(dy)
    ux[mask] = dx[mask] / r[mask]
    uy[mask] = dy[mask] / r[mask]
    pts[:, 0] += r_flare * w * ux
    pts[:, 1] += r_flare * w * uy
    return pts


def build_smooth_cavity_loft(shell: trimesh.Trimesh, z_vals, buffer_mm: float = 0.0, n_pts: int = 96) -> mf.Manifold:
    """Build one smooth watertight lofted 3D envelope from 2D shell cavity contours (no stair steps)."""
    angs_ref = np.linspace(-np.pi, np.pi, n_pts, endpoint=False)
    rings = []
    cx_ref, cy_ref = -2.0, 23.4
    for z in z_vals:
        poly = get_shell_cavity_2d(shell, float(z)).buffer(buffer_mm)
        if poly.geom_type == "MultiPolygon":
            poly = max(poly.geoms, key=lambda g: g.area)
        pts = np.array(poly.exterior.coords)[:-1]
        a = np.arctan2(pts[:, 1] - cy_ref, pts[:, 0] - cx_ref)
        order = np.argsort(a)
        a_s = a[order]
        p_s = pts[order]
        a_ext = np.concatenate([a_s - 2 * np.pi, a_s, a_s + 2 * np.pi])
        px_ext = np.concatenate([p_s[:, 0], p_s[:, 0], p_s[:, 0]])
        py_ext = np.concatenate([p_s[:, 1], p_s[:, 1], p_s[:, 1]])
        rx = np.interp(angs_ref, a_ext, px_ext)
        ry = np.interp(angs_ref, a_ext, py_ext)
        rings.append(np.column_stack([rx, ry, np.full(n_pts, float(z))]))

    n_rings = len(rings)
    verts = np.vstack(rings)
    c_bot = np.array([[rings[0][:, 0].mean(), rings[0][:, 1].mean(), float(z_vals[0])]])
    c_top = np.array([[rings[-1][:, 0].mean(), rings[-1][:, 1].mean(), float(z_vals[-1])]])
    idx_cb = n_rings * n_pts
    idx_ct = idx_cb + 1
    verts = np.vstack([verts, c_bot, c_top])

    faces = []
    for r in range(n_rings - 1):
        b0, b1 = r * n_pts, (r + 1) * n_pts
        for i in range(n_pts):
            j = (i + 1) % n_pts
            faces.append([b0 + i, b0 + j, b1 + j])
            faces.append([b0 + i, b1 + j, b1 + i])
    last = (n_rings - 1) * n_pts
    for i in range(n_pts):
        j = (i + 1) % n_pts
        faces.append([idx_cb, j, i])
        faces.append([idx_ct, last + i, last + j])

    m = trimesh.Trimesh(vertices=verts, faces=np.array(faces, dtype=np.int64), process=True)
    m.fix_normals()
    assert m.is_watertight, "Lofted cavity envelope must be watertight!"
    return to_mf(m)


def oriented_box_in_pod(ux, uy, px, py, pz, u0, u1, n0, n1, w0, w1) -> mf.Manifold:
    """Create box aligned to local (tangent=(-uy,ux), outward_normal=(ux,uy), Z) frame."""
    tx, ty = -uy, ux
    du, dn, dw = u1 - u0, n1 - n0, w1 - w0
    cu, cn, cw = 0.5 * (u0 + u1), 0.5 * (n0 + n1), 0.5 * (w0 + w1)
    bx = trimesh.creation.box([du, dn, dw])
    R = np.eye(4)
    R[:3, 0] = [tx, ty, 0.0]
    R[:3, 1] = [ux, uy, 0.0]
    R[:3, 2] = [0.0, 0.0, 1.0]
    R[:3, 3] = [px + cu * tx + cn * ux, py + cu * ty + cn * uy, pz + cw]
    bx.apply_transform(R)
    return to_mf(bx)


def oriented_cyl_in_pod(ux, uy, px, py, pz, cu, cw, n0, n1, radius, segs=24) -> mf.Manifold:
    """Create cylinder along outward radial normal n = (ux, uy) at offset (cu, cw)."""
    tx, ty = -uy, ux
    cyl = trimesh.creation.cylinder(radius=radius, height=float(n1 - n0), sections=segs)
    R = np.eye(4)
    R[:3, 0] = [tx, ty, 0.0]
    R[:3, 1] = [0.0, 0.0, 1.0]
    R[:3, 2] = [ux, uy, 0.0]
    if np.linalg.det(R[:3, :3]) < 0:
        R[:3, 1] *= -1.0
    cn = 0.5 * (n0 + n1)
    R[:3, 3] = [px + cu * tx + cn * ux, py + cu * ty + cn * uy, pz + cw]
    cyl.apply_transform(R)
    return to_mf(cyl)


def build_short_flared_forearm():
    """Return shortened & flared (robpart4, robpart5, robpart2, robpart3) meshes in global assembly coords."""
    shells = load_assembled_shells()
    warped = {}
    for nm in ("robpart4V4", "robpart5V4", "robpart2V4", "robpart3V4"):
        m = shells[nm].copy()
        v, f = trimesh.remesh.subdivide_to_size(m.vertices, m.faces, max_edge=3.8)
        mw = trimesh.Trimesh(vertices=flare_warp_vertices(v), faces=f, process=True)
        mw.fix_normals()
        warped[nm] = mw

    mf_sh = {k: to_mf(v) for k, v in warped.items()}

    # 1. Trim legacy unused v1 RobServoBed ribs inside robpart2V4 (Z'=98..134) strictly within inner wall margin:
    p23_sub = trimesh.util.concatenate([warped["robpart2V4"], warped["robpart3V4"]])
    trim_pieces = []
    for z0, z1 in [(98.0, 108.0), (108.0, 120.0), (120.0, 134.0)]:
        s0 = p23_sub.section(plane_origin=[0, 0, z0], plane_normal=[0, 0, 1])
        s1 = p23_sub.section(plane_origin=[0, 0, z1], plane_normal=[0, 0, 1])
        p0 = Polygon(s0.vertices[:, :2]).convex_hull.buffer(-3.5)
        p1 = Polygon(s1.vertices[:, :2]).convex_hull.buffer(-3.5)
        trim_pieces.append(to_mf(extrude_2d_z(p0.intersection(p1).buffer(0), z0, z1)))
    mf_inner_clear = mf.Manifold.compose(trim_pieces)
    rib_cut = to_mf(trimesh.creation.box([42.0, 24.0, 36.0], transform=trimesh.transformations.translation_matrix([-2.0, 35.0, 116.0]))) ^ mf_inner_clear
    mf_sh["robpart2V4"] = mf_sh["robpart2V4"] - rib_cut

    # 2. Add 4 embedded MyoWare 2.0 + Link Shield pods & B07X81PRK7 pad recesses + snap windows (2 top P5, 2 bottom P4):
    all_p45 = trimesh.util.concatenate([warped["robpart4V4"], warped["robpart5V4"]])
    cav36 = get_shell_cavity_2d(all_p45, 36.5)
    pts36 = np.array(cav36.exterior.coords)
    cx0, cy0 = 0.4, 23.4
    angs = np.degrees(np.arctan2(pts36[:, 1] - cy0, pts36[:, 0] - cx0))

    # Build ONE smooth lofted socket air cavity (+0.5mm buried weld inside curved shell wall!)
    mf_sock_cav = build_smooth_cavity_loft(all_p45, np.arange(8.0, 70.0, 4.0), buffer_mm=+0.5, n_pts=96)

    station_frames = []
    for st in MYOWARE_STATIONS:
        snm = st["shell"]
        idx = np.argmin(np.abs(((angs - st["deg"] + 180.0) % 360.0) - 180.0))
        px, py = float(pts36[idx, 0]), float(pts36[idx, 1])
        nx, ny = px - cx0, py - cy0
        nl = float(np.hypot(nx, ny))
        nx, ny = nx / nl, ny / nl
        pz = st["z"]
        station_frames.append({**st, "px": px, "py": py, "nx": nx, "ny": ny})

        half_clip = make_box(-85.0, 85.0, 23.42, 105.0, 6.0, 72.0) if snm == "robpart5V4" else make_box(-85.0, 85.0, -55.0, 23.38, 6.0, 72.0)

        blister = (
            oriented_box_in_pod(nx, ny, px, py, pz, -22.5, +22.5, -6.5, +17.0, -22.0, +25.0) +
            oriented_box_in_pod(nx, ny, px, py, pz, -9.5, +9.5, -4.5, +13.5, +22.0, +31.5)
        )
        blister = (blister - mf_sock_cav) ^ half_clip
        mf_sh[snm] = mf_sh[snm] + blister

        pock_main = oriented_box_in_pod(
            nx, ny, px, py, pz,
            -0.5 * MYOWARE_W, +0.5 * MYOWARE_W, -6.0, +13.6, -0.5 * MYOWARE_H, +0.5 * MYOWARE_H
        )
        pad_rim = oriented_box_in_pod(
            nx, ny, px, py, pz,
            -20.5, +20.5, -6.0, +1.2, -20.0, +20.0
        )
        trs_chan = oriented_box_in_pod(
            nx, ny, px, py, pz,
            -6.5, +6.5, +1.5, +11.8, +17.5, +32.5
        )
        cuts = [pock_main, pad_rim, trs_chan]
        for su, sw in SNAP_TRIANGLE:
            cuts.append(oriented_cyl_in_pod(nx, ny, px, py, pz, su, sw, -6.0, +14.2, 5.2))

        mf_sh[snm] = mf_sh[snm] - (mf.Manifold.compose(cuts) ^ half_clip)

    out_meshes = {}
    for nm, mfm in mf_sh.items():
        m = from_mf(mfm)
        comps = m.split(only_watertight=False)
        if len(comps) > 1:
            comps.sort(key=lambda c: -c.volume)
            m = comps[0]
        out_meshes[nm] = m
    return out_meshes, station_frames


def build_forearm_electronics_caddy(shell_meshes: dict, station_frames: list):
    """Build internal Electronics + 2S Battery + 6th Wrist Servo Caddy sitting cleanly inside Z'=55.5..130."""
    all_sh = trimesh.util.concatenate(list(shell_meshes.values()))

    solids = []
    cuts = []

    # 1. Proximal Socket Isolation Bulkhead Wall (Z' = 55.5..58.2) with 4x peripheral MyoWare TRS cable pass-throughs
    c_bulk = (
        get_shell_cavity_2d(all_sh, 55.6)
        .intersection(get_shell_cavity_2d(all_sh, 57.0))
        .intersection(get_shell_cavity_2d(all_sh, 58.2))
        .buffer(-1.1)
    )
    solids.append(to_mf(extrude_2d_z(c_bulk, 55.5, 58.2)))
    for st in station_frames:
        # Rectangular slot along proximal bulkhead perimeter for flat MyoWare 3.5mm/ribbon cables (no round holes)
        cuts.append(oriented_box_in_pod(st["nx"], st["ny"], st["px"], st["py"], 56.85, -6.5, +6.5, -11.0, +0.5, -2.5, +2.5))

    # 2. Transverse 2S Battery Pack Cradle (71 x 38 x 21 at (-2.5, 24.5, 68.5) -> Z'=[58.0, 79.0])
    bx, by, bz = SHORT_BATT_CENTER
    bw, bh, bl = BATT_KEEPOUT
    bx0, bx1 = bx - bw / 2, bx + bw / 2
    by0, by1 = by - bh / 2, by + bh / 2
    bz0, bz1 = bz - bl / 2, bz + bl / 2

    solids.append(make_box(bx0 - 2.2, bx1 + 2.2, by0 - 2.0, by1 + 2.0, bz0 - 0.5, bz1 + 2.0))
    cuts.append(make_box(bx0, bx1, by0, by1 + 4.0, bz0, bz1))
    cuts.append(make_box(-26.0, -21.0, by0 - 2.5, by0 + 0.5, bz0 + 4.0, bz1 - 4.0))
    cuts.append(make_box( 16.0,  21.0, by0 - 2.5, by0 + 0.5, bz0 + 4.0, bz1 - 4.0))

    # 3. Custom PCB Tray (56 x 15 x 46 at (-9.8, 16.2, 102.5) -> Z'=[79.5, 125.5], Y=[8.7, 23.7])
    px, py, pz = SHORT_PCB_CENTER
    pw, ph, pl = SHORT_PCB_DIMS
    px0, px1 = px - pw / 2, px + pw / 2
    py0, py1 = py - ph / 2, py + ph / 2
    pz0, pz1 = pz - pl / 2, pz + pl / 2

    solids.append(make_box(px0 - 2.4, px1 + 2.4, py0 - 2.2, py1 + 0.5, bz1 - 0.5, pz1 + 2.0))
    cuts.append(make_box(px0, px1, py0, py1 + 2.0, pz0, pz1))
    cuts.append(make_box(px0 + 8.0, px1 - 8.0, py0 - 3.0, py0 + 0.5, pz0 + 6.0, pz1 - 6.0))
    cuts.append(make_box(-16.0, +4.0, 14.0, 26.0, bz0 - 0.5, pz0 + 1.0))

    # 4. 6th JX PDI-6225MG Wrist Servo Bay (39 x 21 x 41.5 at (-11.0, 34.4, 100.5) -> Z'=[79.75, 121.25], Y=[23.9, 44.9])
    wx, wy, wz = SHORT_WRIST_CENTER
    ww, wh, wl = SHORT_WRIST_DIMS
    wx0, wx1 = wx - ww / 2, wx + ww / 2
    wy0, wy1 = wy - wh / 2, wy + wh / 2
    wz0, wz1 = wz - wl / 2, wz + wl / 2

    solids.append(make_box(wx0 - 2.6, wx1 + 2.6, wy0 - 0.8, wy1 + 1.5, bz1 - 0.5, wz1 + 4.5))
    cuts.append(make_box(wx0, wx1, wy0, wy1 + 2.0, wz0, wz1))
    cuts.append(make_box(-19.0, -3.0, 22.0, 35.0, wz1 - 0.5, 130.0))
    for sz in (wz0 - 1.5, wz1 + 2.0):
        for sx in (wx - 4.75, wx + 4.75):
            cuts.append(make_box(sx - 1.55, sx + 1.55, wy0 - 0.5, wy1 + 2.0, sz - 1.55, sz + 1.55))

    # 5. Lateral Seam-Clamp Wings locking solidly into P4/P5 and P2/P3 seam shelves (Y=19.8..23.2)
    solids.append(make_box(-52.0, -35.0, 19.8, 23.2, 62.0, 92.0))
    solids.append(make_box( 28.0,  46.0, 19.8, 23.2, 62.0, 92.0))
    solids.append(make_box(-46.0, -28.0, 19.8, 23.2, 92.0, 118.0))
    solids.append(make_box( 17.0,  31.0, 19.8, 23.2, 92.0, 118.0))

    mf_caddy = mf.Manifold.compose(solids) - mf.Manifold.compose(cuts)

    # Clip strictly to swept 2D intersection envelope (1.1 mm shell margin -> guaranteed 0.000 mm3 collision!)
    allow_pieces = []
    z_slices = np.arange(55.5, 130.0, 1.5).tolist()
    for z0, z1 in zip(z_slices[:-1], z_slices[1:]):
        zm = 0.5 * (z0 + z1)
        c_band = (
            get_shell_cavity_2d(all_sh, z0)
            .intersection(get_shell_cavity_2d(all_sh, zm))
            .intersection(get_shell_cavity_2d(all_sh, z1))
            .buffer(-1.05)
        )
        za = max(z0 - 0.05, 55.5)
        allow_pieces.append(to_mf(extrude_2d_z(c_band.buffer(0), za, z1 + 0.05)))
    mf_caddy = mf_caddy ^ mf.Manifold.compose(allow_pieces)

    bx_batt = trimesh.creation.box(BATT_KEEPOUT, transform=trimesh.transformations.translation_matrix(SHORT_BATT_CENTER))
    bx_pcb  = trimesh.creation.box(SHORT_PCB_DIMS, transform=trimesh.transformations.translation_matrix(SHORT_PCB_CENTER))
    bx_wsrv = trimesh.creation.box(SHORT_WRIST_DIMS, transform=trimesh.transformations.translation_matrix(SHORT_WRIST_CENTER))
    mf_caddy = mf_caddy - mf.Manifold.compose([to_mf(bx_batt), to_mf(bx_pcb), to_mf(bx_wsrv)])

    caddy_g = from_mf(mf_caddy)
    comps = caddy_g.split(only_watertight=False)
    if len(comps) > 1:
        comps.sort(key=lambda c: -c.volume)
        caddy_g = comps[0]

    caddy_p = caddy_g.copy()
    caddy_p.apply_translation([0.0, 0.0, -caddy_p.bounds[0, 2]])
    return caddy_g, caddy_p


def build_engraved_i2_hand_covers():
    """Generate conformal GATORGRASP and GATORGRASP + Team Names versions of i2_HandPDI6225V2.stl."""
    hp = load_cad("i2_HandPDI6225V2.stl")

    fx0, fx1 = 39.4, 54.6
    fz0, fz1 = 19.6, 85.0

    xs = np.linspace(18.0, 74.0, 56)
    zs = np.linspace(10.0, 96.0, 86)
    gx, gz = np.meshgrid(xs, zs, indexing="ij")
    pts_xz = np.column_stack([gx.ravel(), gz.ravel()])

    in_fill = (pts_xz[:, 0] >= fx0) & (pts_xz[:, 0] <= fx1) & (pts_xz[:, 1] >= fz0) & (pts_xz[:, 1] <= fz1)
    in_hole = (
        (np.hypot(pts_xz[:, 0] - 30.5, pts_xz[:, 1] - 49.6) < 4.5) |
        (np.hypot(pts_xz[:, 0] - 30.7, pts_xz[:, 1] - 27.2) < 4.5) |
        (np.hypot(pts_xz[:, 0] - 60.7, pts_xz[:, 1] - 60.0) < 4.5)
    )
    cand = pts_xz[(~in_fill) & (~in_hole)]
    origins = np.column_stack([cand[:, 0], np.full(len(cand), 30.0), cand[:, 1]])
    dirs = np.tile([0.0, -1.0, 0.0], (len(cand), 1))
    locs, _, _ = hp.ray.intersects_location(origins, dirs, multiple_hits=False)

    from scipy.interpolate import RBFInterpolator
    pts_b = locs[:, [0, 2]]
    yb = locs[:, 1]
    rbf1 = RBFInterpolator(pts_b, yb, kernel="thin_plate_spline", smoothing=0.35, neighbors=64)

    # 2-pass clean un-engraved island sampling inside INMOOV bounding box to preserve ridge contour seamlessly
    in_pts = pts_xz[in_fill][::2]
    orig_in = np.column_stack([in_pts[:, 0], np.full(len(in_pts), 30.0), in_pts[:, 1]])
    dirs_in = np.tile([0.0, -1.0, 0.0], (len(in_pts), 1))
    locs_in, _, _ = hp.ray.intersects_location(orig_in, dirs_in, multiple_hits=False)
    pred_in = rbf1(locs_in[:, [0, 2]])
    keep_in = np.abs(locs_in[:, 1] - pred_in) < 0.14

    all_xz = np.vstack([pts_b, locs_in[keep_in][:, [0, 2]]])
    all_y = np.concatenate([yb, locs_in[keep_in][:, 1]])
    if len(all_xz) > 1500:
        idx = np.linspace(0, len(all_xz) - 1, 1500, dtype=int)
        all_xz, all_y = all_xz[idx], all_y[idx]
    rbf_full = RBFInterpolator(all_xz, all_y, kernel="thin_plate_spline", smoothing=0.12, neighbors=64)

    nx_p, nz_p = 40, 150
    pxs = np.linspace(fx0, fx1, nx_p)
    pzs = np.linspace(fz0, fz1, nz_p)
    pgx, pgz = np.meshgrid(pxs, pzs, indexing="ij")
    y_out = rbf_full(np.column_stack([pgx.ravel(), pgz.ravel()])).reshape(nx_p, nz_p)
    y_in = y_out - 3.2
    vf = np.column_stack([pgx.ravel(), y_out.ravel(), pgz.ravel()])
    vb = np.column_stack([pgx.ravel(), y_in.ravel(), pgz.ravel()])
    verts = np.vstack([vf, vb])
    ng = nx_p * nz_p
    faces = []
    def vid(i, j): return i * nz_p + j
    for i in range(nx_p - 1):
        for j in range(nz_p - 1):
            a, b, c, d = vid(i, j), vid(i + 1, j), vid(i + 1, j + 1), vid(i, j + 1)
            faces.extend([[a, c, b], [a, d, c]])
            A, B, C, D = a + ng, b + ng, c + ng, d + ng
            faces.extend([[A, B, C], [A, C, D]])
    for j in range(nz_p - 1):
        a, d = vid(0, j), vid(0, j + 1); A, D = a + ng, d + ng
        faces.extend([[a, D, d], [a, A, D]])
        b, c = vid(nx_p - 1, j), vid(nx_p - 1, j + 1); B, C = b + ng, c + ng
        faces.extend([[b, c, C], [b, C, B]])
    for i in range(nx_p - 1):
        a, b = vid(i, 0), vid(i + 1, 0); A, B = a + ng, b + ng
        faces.extend([[a, b, B], [a, B, A]])
        d, c = vid(i, nz_p - 1), vid(i + 1, nz_p - 1); D, C = d + ng, c + ng
        faces.extend([[d, C, c], [d, D, C]])
    patch = trimesh.Trimesh(vertices=verts, faces=np.array(faces, dtype=np.int64), process=True)
    patch.fix_normals()
    assert patch.is_watertight, "Hand fill patch must be watertight!"
    mf_filled = to_mf(hp) + to_mf(patch)

    def _warp_plus_y_poly(poly, uv_to_zx, depth=1.05, max_edge=0.40):
        cutters = []
        geoms = list(poly.geoms) if poly.geom_type == "MultiPolygon" else [poly]
        for g in geoms:
            if g.area <= 1e-6:
                continue
            ext_flat = trimesh.creation.extrude_polygon(g, height=1.0)
            vf2 = ext_flat.vertices.copy()
            u, v = uv_to_zx(vf2[:, :2])
            m = trimesh.Trimesh(vertices=np.column_stack([v, vf2[:, 2], u]), faces=ext_flat.faces, process=True)
            vs, fs = trimesh.remesh.subdivide_to_size(m.vertices, m.faces, max_edge=max_edge)
            ys = rbf_full(vs[:, [0, 2]])
            t = vs[:, 1]
            yw = (ys + 1.2) * (1.0 - t) + (ys - depth) * t
            cm = trimesh.Trimesh(vertices=np.column_stack([vs[:, 0], yw, vs[:, 2]]), faces=fs, process=True)
            cm.fix_normals()
            cutters.append(cm)
        return cutters

    def engrave_plus_y_lines(specs, depth=1.05, max_edge=0.40):
        cutters = []
        for text_str, fpath, z_start, x_base, em_mm, scale_u, scale_v, spacing in specs:
            poly = text_to_polygons(text_str, fpath, letter_spacing_scale=spacing).simplify(0.004, preserve_topology=True).buffer(0)
            minx, miny, maxx, maxy = poly.bounds
            def _map_uv(pts_uv, _mnx=minx, _mny=miny, _mxx=maxx, _mxy=maxy, _zs=z_start, _xb=x_base, _em=em_mm, _su=scale_u, _sv=scale_v):
                if _su is not None:
                    return (pts_uv[:, 0] - _mnx) * (_su / (_mxx - _mnx)) + _zs, (pts_uv[:, 1] - _mny) * (_sv / (_mxy - _mny)) + _xb
                return (pts_uv[:, 0] - _mnx) * _em + _zs, pts_uv[:, 1] * _em + _xb
            cutters.extend(_warp_plus_y_poly(poly, _map_uv, depth=depth, max_edge=max_edge))
        return cutters

    def engrave_plus_y_poly(poly, z_range, x_range, depth=1.00, max_edge=0.35):
        minx, miny, maxx, maxy = poly.bounds
        su = (z_range[1] - z_range[0]) / (maxx - minx)
        sv = (x_range[1] - x_range[0]) / (maxy - miny)
        def _map_uv(pts_uv):
            return (pts_uv[:, 0] - minx) * su + z_range[0], (pts_uv[:, 1] - miny) * sv + x_range[0]
        return _warp_plus_y_poly(poly, _map_uv, depth=depth, max_edge=max_edge)

    c_std = engrave_plus_y_lines(
        [(TEXT_STR, FONT_PATH, 19.5, 41.2, None, 57.5, 11.2, 1.08)],
        depth=1.15, max_edge=0.45
    )
    m_std = from_mf(mf_filled - mf.Manifold.compose([to_mf(c) for c in c_std]))

    c_title = engrave_plus_y_lines(
        [(TEXT_STR, FONT_PATH, 13.0, 49.0, None, 60.5, 7.6, 1.08)],
        depth=1.15, max_edge=0.45
    )
    c_names = engrave_plus_y_lines([
        ("Murali Lingamsetty", TEAM_FONT_PATH, 13.0, 44.3,  3.65, None, None, 1.05),
        ("Trevor Turnquist",   TEAM_FONT_PATH, 13.0, 40.05, 3.65, None, None, 1.05),
        ("Benjamin Smith",     TEAM_FONT_PATH, 13.0, 35.8,  3.65, None, None, 1.05),
        ("Cher Huang",         TEAM_FONT_PATH, 52.0, 44.3,  3.65, None, None, 1.05),
        ("Chase Lucian",       TEAM_FONT_PATH, 52.0, 40.05, 3.65, None, None, 1.05),
    ], depth=1.05, max_edge=0.40)
    c_uf = (
        engrave_plus_y_poly(load_uf_monogram_poly(), z_range=(14.0, 28.8), x_range=(58.0, 68.05), depth=1.00, max_edge=0.35) +
        engrave_plus_y_poly(load_uf_gator_poly(),    z_range=(56.0, 75.5), x_range=(26.5, 38.89), depth=0.95, max_edge=0.30)
    )
    m_team = from_mf(mf_filled - mf.Manifold.compose([to_mf(c) for c in (c_title + c_names + c_uf)]))

    # Shift dorsal hand covers +PALM_DORSAL_SHIFT mm dorsally (+Y_hp / +Z_wl), extend conformal mating skirt
    # down to Z_wl=19.74, carve clean internal servo+pulley pockets, and keep all 3 dorsal M3 bores open.
    def hp_to_wl(m):
        c = m.copy()
        v = c.vertices.copy()
        c.vertices = np.column_stack([v[:, 0] - 55.97, 94.70 - v[:, 2], 19.74 + v[:, 1]])
        return c

    def wl_to_hp(m):
        c = m.copy()
        v = c.vertices.copy()
        c.vertices = np.column_stack([v[:, 0] + 55.97, v[:, 2] - 19.74, 94.70 - v[:, 1]])
        return c

    from shapely.ops import unary_union
    from shapely.geometry import Point as _Pt

    hp_wl0 = hp_to_wl(hp)
    wl0 = load_cad("i2_WristLargeV2.stl").split(only_watertight=False)[0]
    hp_base = _sec_polys_xy(hp_wl0, 19.90)
    hp_ring = unary_union([_sec_polys_xy(hp_wl0, z) for z in [19.90, 21.20, 22.80, 24.50, 26.50]]).buffer(0.25, join_style=1)

    def _fill_holes(geom):
        if geom.is_empty:
            return geom
        gs = [geom] if geom.geom_type == "Polygon" else list(geom.geoms)
        return unary_union([Polygon(p.exterior) for p in gs if p.geom_type == "Polygon"])

    wl_fill = _fill_holes(_sec_polys_xy(wl0, 19.50))
    clip_domain = wl_fill.union(hp_base).buffer(0.5, join_style=1)

    shrouds, pulleys, keep_hp, tend_cuts = [], [], [], []
    for nm, ctr, dl_xy, _ks, sp, _, _, _ in build_palm_servo_models():
        dl = np.array(dl_xy, dtype=float); dl /= np.linalg.norm(dl)
        ds = np.array([-dl[1], dl[0]], dtype=float)
        c = np.array(ctr, dtype=float)
        srv_raw = Polygon([c + sx * 20.5 * dl + sy * 10.4 * ds for sx, sy in [(-1, -1), (1, -1), (1, 1), (-1, 1)]])
        shrouds.append(srv_raw.buffer(1.8, join_style=1, resolution=8))
        pulleys.append(_Pt(sp[0], sp[1]).buffer(8.8, resolution=16))
        keep_hp.append(_make_palm_box([41.4, 21.2, 10.0], ctr, dl_xy, 23.4))  # body [18.4..28.4]
        keep_hp.append(_make_palm_box([53.4, 21.2,  3.8], ctr, dl_xy, 19.6))  # M2.5 tab/screw head relief [17.7..21.5]
        kp = trimesh.creation.cylinder(radius=7.4, height=8.2, sections=32)
        kp.apply_translation([sp[0], sp[1], 25.7])                            # 25T pulley [21.6..29.8]
        keep_hp.append(kp)
        kx, ky = PALM_TENDON_BORES_WL[nm]
        # Keep every dorsal tendon guide bore completely open while tunneling from pulley (Z=20..23.2) under intact HP lip!
        v_t = np.array([kx - sp[0], ky - sp[1]], dtype=float); v_t /= np.linalg.norm(v_t)
        c_t = 0.5 * (np.array([sp[0], sp[1]]) + np.array([kx, ky]))
        l_t = float(np.linalg.norm(np.array([kx - sp[0], ky - sp[1]])))
        tend_cuts.append(_make_palm_box([l_t, 4.2, 3.6], c_t, v_t, 21.6))
        tend_cuts.append(trimesh.creation.cylinder(radius=2.7, height=20.0, sections=24).apply_translation([kx, ky, 24.0]))

    srv_2d = unary_union(shrouds).intersection(clip_domain)
    pul_2d = unary_union(pulleys).intersection(clip_domain)
    skirt_2d = unary_union([hp_base, hp_ring]).intersection(clip_domain)

    collar_mf = (
        to_mf(extrude_2d_z(skirt_2d, 19.74, 27.60)) +
        to_mf(extrude_2d_z(srv_2d, 19.74, 29.40)) +
        to_mf(extrude_2d_z(srv_2d.buffer(-0.6, join_style=1), 29.20, 30.00)) +
        to_mf(extrude_2d_z(pul_2d, 19.74, 30.80)) +
        to_mf(extrude_2d_z(pul_2d.buffer(-0.6, join_style=1), 30.60, 31.40))
    )

    m3_bores = [
        trimesh.creation.cylinder(radius=1.55, height=18.0, sections=24).apply_translation([x, y, 24.0])
        for x, y in [(-25.26, 67.49), (-25.49, 45.10), (4.66, 34.67)]
    ]
    wl_below_cut = to_mf(trimesh.creation.box([200, 200, 22], trimesh.transformations.translation_matrix([0, 0, 8.76])))
    wl_cut = to_mf(wl0) - wl_below_cut
    cut_hp_mf = mf.Manifold.compose([to_mf(m) for m in (keep_hp + tend_cuts + m3_bores)]) + wl_cut

    def apply_dorsal_shift(engraved_hp):
        sh_wl = hp_to_wl(engraved_hp)
        sh_wl.apply_translation([0.0, 0.0, PALM_DORSAL_SHIFT])
        res_wl = _drop_zero_vol_slivers(from_mf((to_mf(sh_wl) + collar_mf) - cut_hp_mf), min_vol=10.0, positive_only=True)
        return wl_to_hp(res_wl)

    return apply_dorsal_shift(m_std), apply_dorsal_shift(m_team)


def build_closed_palmar_cover(wl_main: trimesh.Trimesh) -> trimesh.Trimesh:
    """Seal open servo windows of i2_PalmPDI6225V3 with slim contoured shell & 4 partitioned wire lanes."""
    from shapely.geometry import Point, LineString, box as sh_box
    from shapely.ops import unary_union
    from scipy.interpolate import RBFInterpolator

    pp_raw = load_cad("i2_PalmPDI6225V3.stl")
    pv = pp_raw.vertices.copy()
    pp_wl = trimesh.Trimesh(vertices=np.column_stack([pv[:, 0] - 55.04, 89.30 - pv[:, 2], pv[:, 1] - 16.175]), faces=pp_raw.faces)

    xs_s = np.linspace(-54.0, 36.0, 70)
    ys_s = np.linspace(-28.0, 88.0, 90)
    gxs, gys = np.meshgrid(xs_s, ys_s)
    c_xy = np.column_stack([gxs.ravel(), gys.ravel()])
    orig_pp = np.column_stack([c_xy, np.full(len(c_xy), -30.0)])
    dirs_pp = np.tile([0.0, 0.0, 1.0], (len(c_xy), 1))
    locs_pp, _, _ = pp_wl.ray.intersects_location(orig_pp, dirs_pp, multiple_hits=False)
    keep_mask = (locs_pp[:, 1] > 73.0) | (locs_pp[:, 1] < -14.0)
    anch_xy = locs_pp[keep_mask, :2]
    anch_z  = locs_pp[keep_mask, 2]

    wl0_outer = _sec_polys_xy(wl_main, 0.50)
    pp0_outer = _sec_polys_xy(pp_wl, -0.40)

    def _fill_poly_holes(geom):
        if geom.is_empty:
            return geom
        gs = [geom] if geom.geom_type == "Polygon" else list(geom.geoms)
        return unary_union([Polygon(p.exterior) for p in gs if p.geom_type == "Polygon"])

    pp_hull_region = _fill_poly_holes(pp0_outer).buffer(5.0).buffer(-5.0)

    srv_foot_2d = []
    keep_pp = []
    for _nm, ctr, dl_xy, _ks, _, _, _, _ in build_palm_servo_models():
        dl = np.array(dl_xy, dtype=float); dl /= np.linalg.norm(dl)
        ds = np.array([-dl[1], dl[0]], dtype=float)
        c = np.array(ctr, dtype=float)
        corners = [c + sx * 24.2 * dl + sy * 13.8 * ds for sx, sy in [(-1, -1), (1, -1), (1, 1), (-1, 1)]]
        srv_foot_2d.append(Polygon(corners))
        keep_pp.append(_make_palm_box([41.8, 21.4, 11.8], ctr, dl_xy, -5.30))  # floor Z_wl = -11.2mm (0.7mm clear below -10.5)

    srv_safe_zone = unary_union(srv_foot_2d).buffer(1.2, join_style=1)
    palm_env = wl0_outer.buffer(5.0).union(pp_hull_region).union(srv_safe_zone).intersection(sh_box(-59.5, -29.0, 40.5, 89.30))
    closed_xy_poly = _fill_poly_holes(
        unary_union([pp_hull_region, srv_safe_zone]).buffer(3.5, join_style=1).buffer(-3.0, join_style=1)
    ).intersection(palm_env).buffer(0)

    # All 5 servo wires routed strictly inside open-topped palm cover (PP) trenches/pockets:
    # 1) 4 finger servo drop pockets (Z=-14.2..+0.6) -> 4 walled channels (Z=-14.2..-10.55) past Thumb Y=71.5
    lane_2d_all = []
    pp_wire_cuts = []
    clip_flat_wide = sh_box(-46.0, 25.0, 30.0, 64.0)
    clip_flat_exit = sh_box(-46.0, 63.5, 30.0, 72.5)
    servo_lookup = {nm: (ctr, dl_xy, kn_s) for nm, ctr, dl_xy, kn_s in PALM_SERVO_DEFS}
    for nm_l, pts_l in PALM_WIRE_LANES_WL.items():
        ls = LineString(pts_l)
        p_flat_wide = ls.intersection(clip_flat_wide).buffer(3.9, cap_style=2, join_style=1, resolution=8)
        pp_wire_cuts.append(extrude_2d_z(p_flat_wide, -14.2, -10.55))
        lane_2d_all.append(p_flat_wide)
        p_flat_exit = ls.intersection(clip_flat_exit).buffer(1.95, cap_style=2, join_style=1, resolution=8)
        pp_wire_cuts.append(extrude_2d_z(p_flat_exit, -14.2, -10.55))
        lane_2d_all.append(p_flat_exit)

        ctr_l, dl_xy_l, kn_l = servo_lookup[nm_l]
        dl_v = np.array(dl_xy_l, dtype=float); dl_v /= np.linalg.norm(dl_v)
        c0_pocket = np.array(ctr_l, dtype=float) - kn_l * 23.2 * dl_v
        pp_wire_cuts.append(_make_palm_box([6.2, 8.6, 14.8], c0_pocket, dl_xy_l, -6.8))  # Z=-14.2..+0.6 open top in PP
        lane_2d_all.append(Point(c0_pocket[0], c0_pocket[1]).buffer(7.0))

    # 2) Smooth continuous sloped wrist exit wedge (Y=70.8..81.2, zero staircase ridges, Z_floor=-14.2 -> -2.5 over PP lip)
    _ramp_yz = Polygon([(70.8, -14.2), (72.2, -14.2), (81.2, -2.5), (81.2, 1.2), (70.8, 1.2)])
    _ramp_x = trimesh.creation.extrude_polygon(_ramp_yz, height=23.0)
    _vr = _ramp_x.vertices.copy()
    _ramp_x.vertices = np.column_stack([_vr[:, 2] - 20.0, _vr[:, 0], _vr[:, 1]])
    _ramp_x.fix_normals()
    pp_wire_cuts.append(_ramp_x)
    lane_2d_all.append(sh_box(-21.0, 69.0, 3.5, 81.5))

    # 3) Thumb upper-tier drop pocket & channel strictly inside PP (Z=-9.2..+0.6, >=1.35mm above Pinky Z=-10.55)
    ctr_t, dl_xy_t, kn_t = servo_lookup["Thumb"]
    dl_vt = np.array(dl_xy_t, dtype=float); dl_vt /= np.linalg.norm(dl_vt)
    c0_th_pocket = np.array(ctr_t, dtype=float) - kn_t * 23.2 * dl_vt
    pp_wire_cuts.append(_make_palm_box([6.2, 8.6, 9.8], c0_th_pocket, dl_xy_t, -4.3))
    lane_2d_all.append(Point(c0_th_pocket[0], c0_th_pocket[1]).buffer(6.0))
    th_poly = LineString(PALM_THUMB_WIRE_LANE_WL).buffer(2.5, cap_style=2, join_style=1, resolution=8)
    pp_wire_cuts.append(extrude_2d_z(th_poly, -9.2, +0.6))
    lane_2d_all.append(th_poly)

    rim_pts = np.array(closed_xy_poly.exterior.coords)[::2, :2]
    rim_in = [pt for pt in rim_pts if -20.0 <= pt[1] <= 73.0 and not srv_safe_zone.buffer(3.0).contains(Point(pt))]
    mid_pts = [
        [xm, ym]
        for xm in np.linspace(-54.0, 34.0, 19)
        for ym in np.linspace(-10.0, 68.0, 18)
        if srv_safe_zone.contains(Point(xm, ym)) or closed_xy_poly.buffer(-4.0).contains(Point(xm, ym))
    ]
    mid_in = np.array(mid_pts)
    # Slim -13.6mm outer contour under finger servos, gently cradling to -16.3mm strictly over the 4 under-Thumb cable lanes
    z_mid_tgt = -13.6 - 2.6 * np.exp(-((mid_in[:, 0] + 6.0) / 20.0) ** 2 - ((mid_in[:, 1] - 50.0) / 14.0) ** 2)
    idx_a = np.linspace(0, len(anch_xy) - 1, min(800, len(anch_xy)), dtype=int)
    if len(rim_in) >= 4:
        rim_arr = np.array(rim_in)
        all_xy_p = np.vstack([anch_xy[idx_a], mid_in, rim_arr])
        all_z_p  = np.concatenate([anch_z[idx_a], z_mid_tgt, np.full(len(rim_arr), -1.8)])
    else:
        all_xy_p = np.vstack([anch_xy[idx_a], mid_in])
        all_z_p  = np.concatenate([anch_z[idx_a], z_mid_tgt])

    rbf_palm = RBFInterpolator(all_xy_p, all_z_p, kernel="thin_plate_spline", smoothing=0.25, neighbors=48)
    nx_s, ny_s = 125, 132
    pxs = np.linspace(-59.5, 40.5, nx_s); pys = np.linspace(-26.0, 81.8, ny_s)
    gx2, gy2 = np.meshgrid(pxs, pys, indexing="ij")
    zq = np.clip(rbf_palm(np.column_stack([gx2.ravel(), gy2.ravel()])).reshape(nx_s, ny_s), -16.5, -1.5)
    in_safe = np.array([srv_safe_zone.contains(Point(x, y)) for x, y in zip(gx2.ravel(), gy2.ravel())]).reshape(nx_s, ny_s)
    lane_union = unary_union(lane_2d_all).buffer(5.0, join_style=1)
    in_wire_zone = np.array([lane_union.contains(Point(x, y)) for x, y in zip(gx2.ravel(), gy2.ravel())]).reshape(nx_s, ny_s)
    in_ramp_zone = (gx2 >= -21.5) & (gx2 <= 4.5) & (gy2 >= 72.0) & (gy2 <= 81.8)
    zq[in_safe] = np.minimum(zq[in_safe], -13.6)
    zq[in_wire_zone & (gy2 < 72.4)] = np.minimum(zq[in_wire_zone & (gy2 < 72.4)], -16.45)
    zq[in_ramp_zone] = np.minimum(zq[in_ramp_zone], -16.45 + 11.7 * (np.clip(gy2[in_ramp_zone] - 72.2, 0.0, 9.0) / 9.0))

    ng2 = nx_s * ny_s
    v_slab = np.vstack([
        np.column_stack([gx2.ravel(), gy2.ravel(), np.zeros(ng2)]),
        np.column_stack([gx2.ravel(), gy2.ravel(), zq.ravel()]),
    ])
    f_slab = []
    def vid2(i, j): return i * ny_s + j
    for i in range(nx_s - 1):
        for j in range(ny_s - 1):
            a, b, c, d = vid2(i, j), vid2(i + 1, j), vid2(i + 1, j + 1), vid2(i, j + 1)
            f_slab.extend([[a, b, c], [a, c, d]])
            A, B, C, D = a + ng2, b + ng2, c + ng2, d + ng2
            f_slab.extend([[A, C, B], [A, D, C]])
    for j in range(ny_s - 1):
        a, d = vid2(0, j), vid2(0, j + 1); A, D = a + ng2, d + ng2
        f_slab.extend([[a, d, D], [a, D, A]])
        b, c = vid2(nx_s - 1, j), vid2(nx_s - 1, j + 1); B, C = b + ng2, c + ng2
        f_slab.extend([[b, C, c], [b, B, C]])
    for i in range(nx_s - 1):
        a, b = vid2(i, 0), vid2(i + 1, 0); A, B = a + ng2, b + ng2
        f_slab.extend([[a, B, b], [a, A, B]])
        d, c = vid2(i, ny_s - 1), vid2(i + 1, ny_s - 1); D, C = d + ng2, c + ng2
        f_slab.extend([[d, c, C], [d, C, D]])
    slab_raw = trimesh.Trimesh(vertices=v_slab, faces=np.array(f_slab, dtype=np.int64), process=True)
    slab_raw.fix_normals()

    clip_2d = extrude_2d_z(closed_xy_poly.union(sh_box(-21.0, 68.0, 5.0, 81.8)).buffer(0), -20.0, 0.5)
    pp_cuts = list(keep_pp) + pp_wire_cuts
    # 5 palmar flexor tendon channels (7.0 x 5.2 mm, Z_wl = -4.6..+0.6) opening all 5 WL tendon bores cleanly to finger mouths
    for _nm, p0, p1 in PALM_TENDON_EXITS_WL:
        v_dir = np.array(p1[:2]) - np.array(p0[:2]); v_dir /= np.linalg.norm(v_dir)
        c_mid = 0.5 * (np.array(p0[:2]) + np.array(p1[:2]))
        L = np.linalg.norm(np.array(p1[:2]) - np.array(p0[:2])) + 6.0
        pp_cuts.append(_make_palm_box([L, 7.0, 5.2], c_mid, v_dir, -2.0))

    pp_m3 = mf.Manifold.compose([
        to_mf(trimesh.creation.cylinder(radius=1.6, height=22.0, sections=24).apply_translation([x, y, -8.0]))
        for x, y in [(-25.26, 67.49), (-30.77, -4.99), (14.79, -13.35)]
    ] + [
        to_mf(trimesh.creation.cylinder(radius=3.2, height=10.0, sections=24).apply_translation([x, y, -13.0]))
        for x, y in [(-25.26, 67.49), (-30.77, -4.99), (14.79, -13.35)]
    ])
    pp_closed_wl = _drop_zero_vol_slivers(from_mf(
        (to_mf(pp_wl) + (to_mf(slab_raw) ^ to_mf(clip_2d))) - (mf.Manifold.compose([to_mf(m) for m in pp_cuts]) + pp_m3)
    ), min_vol=10.0, positive_only=True)
    # Map back to native i2_PalmPDI6225V3 frame ([X_wl+55.04, Z_wl+16.175, 89.30-Y_wl])
    v_n = pp_closed_wl.vertices.copy()
    pp_native = trimesh.Trimesh(
        vertices=np.column_stack([v_n[:, 0] + 55.04, v_n[:, 2] + 16.175, 89.30 - v_n[:, 1]]),
        faces=pp_closed_wl.faces,
    )
    return pp_native


def _cyl_between(p0, p1, radius: float, sections: int = 64) -> trimesh.Trimesh:
    """Create a closed right circular cylinder spanning 3D segment p0 -> p1."""
    p0 = np.asarray(p0, dtype=float)
    p1 = np.asarray(p1, dtype=float)
    vec = p1 - p0
    length = float(np.linalg.norm(vec))
    u = vec / length
    cyl = trimesh.creation.cylinder(radius=radius, height=length, sections=sections)
    z_axis = np.array([0.0, 0.0, 1.0])
    if np.allclose(u, z_axis):
        R = np.eye(4)
    elif np.allclose(u, -z_axis):
        R = trimesh.transformations.rotation_matrix(np.pi, [1.0, 0.0, 0.0])
    else:
        ax = np.cross(z_axis, u)
        ang = np.arccos(np.clip(np.dot(z_axis, u), -1.0, 1.0))
        R = trimesh.transformations.rotation_matrix(ang, ax)
    cyl.apply_transform(R)
    cyl.apply_translation(0.5 * (p0 + p1))
    return cyl


def _ear_plug_mf(mesh: trimesh.Trimesh, c0, u, t0: float, t1: float,
                 r_plug: float = 3.9, r_hull: float = 7.8, margin: float = 0.0) -> mf.Manifold:
    """Build a watertight plug manifold covering M3 pockets on one hinge ear while matching its outer contour."""
    c0 = np.asarray(c0, dtype=float)
    u = np.asarray(u, dtype=float)
    u = u / np.linalg.norm(u)
    rel = mesh.vertices - c0
    ts = rel @ u
    perp = np.linalg.norm(rel - np.outer(ts, u), axis=1)
    # Include the full outer ear boss perimeter (r_hull ~ 7.5-8.5mm) so convex hull never shrinks across chords
    lo, hi = min(t0, t1), max(t0, t1)
    v_mask = (ts >= lo - 0.1) & (ts <= hi + 0.1) & (perp <= r_hull)
    pts = mesh.vertices[v_mask]
    if len(pts) < 12:
        pts = mesh.vertices[(ts >= lo - 0.8) & (ts <= hi + 0.8) & (perp <= r_hull + 1.5)]
    hull = trimesh.convex.convex_hull(pts)
    cyl = _cyl_between(c0 + (lo + margin) * u, c0 + (hi - margin) * u, radius=r_plug, sections=64)
    return to_mf(hull) ^ to_mf(cyl)


def _convert_wl_filament_knuckles(wl_full: trimesh.Trimesh, pin_diam: float = 2.05) -> trimesh.Trimesh:
    """Convert all 5 i2_WristLargeV2 knuckle forks from M3 countersunk/hex bores to Ø pin_diam filament bores."""
    pin_r = 0.5 * pin_diam
    comps = wl_full.split(only_watertight=False)
    comps.sort(key=lambda c: -c.volume)
    wl = comps[0]
    wl_support_fin = comps[1] if len(comps) > 1 else None

    # Exact 3D knuckle fork hinge axes & actual outer/inner planar ear boundaries on i2_WristLargeV2.stl
    knuckle_specs = [
        ("Thumb",  [-50.268,  -8.564,  9.0000], [ 0.98660, -0.16314,  0.00000], (-9.60, -3.79), ( 3.78,  9.90), 3.45, 8.0),
        ("Index",  [-26.204, -24.997,  9.0000], [ 0.99638, -0.08506,  0.00000], (-9.60, -3.79), ( 3.78,  9.75), 3.45, 8.0),
        ("Middle", [  0.000, -36.917,  9.0000], [ 1.00000,  0.00000,  0.00000], (-9.62, -3.78), ( 3.78,  9.62), 3.45, 9.5),
        ("Ring",   [ 25.202, -27.501,  9.0000], [ 0.99723,  0.07433,  0.00000], (-9.85, -3.72), ( 3.84,  9.64), 3.45, 8.0),
        ("Pinky",  [ 41.6779, 44.5747, 10.4448], [ 0.13782,  0.68483, -0.71555], (-13.0, -3.78), ( 3.78, 13.00), 3.45, 9.5),
    ]

    plugs = []
    drills = []
    for _name, c0, u, neg_span, pos_span, r_p, r_h in knuckle_specs:
        c0 = np.asarray(c0, dtype=float)
        u = np.asarray(u, dtype=float)
        plugs.append(_ear_plug_mf(wl, c0, u, neg_span[0], neg_span[1], r_plug=r_p, r_hull=r_h))
        plugs.append(_ear_plug_mf(wl, c0, u, pos_span[0], pos_span[1], r_plug=r_p, r_hull=r_h))
        drills.append(to_mf(_cyl_between(c0 - 13.5 * u, c0 + 13.5 * u, radius=pin_r, sections=48)))

    # Add solid tab support bosses + 20 slotted M2.5 screw pilot holes (49.5x10mm), plug 3 unused blind Hall holes,
    # carve 5 dedicated rectangular wire chutes on wrist end, and cut wide unobstructed rectangular wrist opening.
    from shapely.geometry import Point as _ShPt, LineString as _ShLS
    from shapely.ops import unary_union as _sh_uu

    def _fill_h(g):
        if g.is_empty:
            return g
        gs = [g] if g.geom_type == "Polygon" else list(g.geoms)
        return _sh_uu([Polygon(p.exterior) for p in gs if p.geom_type == "Polygon"])

    wl_env = _fill_h(_sh_uu([_sec_polys_xy(wl, z) for z in (2.0, 6.0, 10.0, 14.0)])).buffer(-0.2)
    tend_excl = _sh_uu([_ShPt(kx, ky).buffer(2.5) for _, (kx, ky) in PALM_TENDON_BORES_WL.items()])
    kn_excl = _sh_uu([_ShPt(c0[0], c0[1]).buffer(7.5) for _, c0, _, _, _, _, _ in knuckle_specs])

    boss_adds = [
        to_mf(trimesh.creation.cylinder(radius=2.2, height=12.0, sections=24).apply_translation([hx, hy, 12.5]))
        for hx, hy in [(-37.9, -7.1), (-12.9, -21.3), (13.0, -23.8)]
    ]
    srv_cuts_wl = []
    for _nm, ctr, dl_xy, kn_s, _, _, _, _ in build_palm_servo_models():
        dl = np.array(dl_xy, dtype=float); dl /= np.linalg.norm(dl)
        ds = np.array([-dl[1], dl[0]], dtype=float)
        c = np.array(ctr, dtype=float)
        srv_cuts_wl.append(to_mf(_make_palm_box([41.2, 21.0, 26.0], ctr, dl_xy, 12.0)))
        srv_cuts_wl.append(to_mf(_make_palm_box([52.6, 21.0,  5.65], ctr, dl_xy, 18.68)))   # shelf @ Z=15.855mm (0.145mm clear below 16.00 tab)
        for sl in (-1.0, 1.0):
            for ss in (-1.0, 1.0):
                p_sc = c + sl * 24.5 * dl + ss * 5.0 * ds
                b_poly = _ShPt(p_sc[0], p_sc[1]).buffer(3.6, resolution=16).intersection(wl_env).difference(tend_excl).difference(kn_excl)
                if not b_poly.is_empty:
                    boss_adds.append(to_mf(extrude_2d_z(b_poly, 2.0, 16.0)))
                srv_cuts_wl.append(to_mf(_make_palm_box([2.8, 2.2, 10.0], p_sc, dl_xy, 11.5)))  # Z=6.5..16.5 M2.5 slotted pilot

    # Clean WL keeps ZERO dead-end finger wire chutes; only wide unobstructed rectangular wrist bridge opening above Y=62..78
    # (Lower Y=62..70 keeps X=-18.5..+2.8 clearing Thumb boss (-21.2, 66.1); above Y=70.0 opens X=-20.0..+2.8 for Thumb Lane 5)
    srv_cuts_wl.append(to_mf(trimesh.creation.box([21.3, 16.0, 18.0], trimesh.transformations.translation_matrix([-7.85, 70.0, 8.2]))))
    srv_cuts_wl.append(to_mf(trimesh.creation.box([22.8,  8.5, 18.0], trimesh.transformations.translation_matrix([-8.60, 74.2, 8.2]))))
    # Ensure dorsal tendon entry mouths are crisp Ø3.4mm
    for _nm_t, (kx, ky) in PALM_TENDON_BORES_WL.items():
        srv_cuts_wl.append(to_mf(trimesh.creation.cylinder(radius=1.7, height=18.0, sections=24).apply_translation([kx, ky, 15.0])))
    # Keep 3 dorsal cover M3 bores crisp
    for mx, my in [(-25.26, 67.49), (-25.49, 45.10), (4.66, 34.67)]:
        srv_cuts_wl.append(to_mf(trimesh.creation.cylinder(radius=1.55, height=22.0, sections=24).apply_translation([mx, my, 10.0])))

    m_wl = (to_mf(wl) + mf.Manifold.compose(plugs + boss_adds)) - (mf.Manifold.compose(drills) + mf.Manifold.compose(srv_cuts_wl))
    out_main = _drop_zero_vol_slivers(from_mf(m_wl), min_vol=10.0, positive_only=True)
    if wl_support_fin is not None:
        return trimesh.util.concatenate([out_main, wl_support_fin])
    return out_main


def _drop_zero_vol_slivers(mesh: trimesh.Trimesh, min_vol: float = 1.0, positive_only: bool = False) -> trimesh.Trimesh:
    """Remove any zero-volume coplanar/degenerate triangle slivers left after float32 boolean ops."""
    if positive_only:
        kept = [c for c in mesh.split(only_watertight=False) if len(c.faces) >= 4 and c.volume >= min_vol]
    else:
        kept = [c for c in mesh.split(only_watertight=False) if len(c.faces) >= 4 and abs(c.volume) >= min_vol]
    if not kept:
        return mesh
    return kept[0] if len(kept) == 1 else trimesh.util.concatenate(kept)


def _convert_finger_filament_joints(fx_mesh: trimesh.Trimesh, ft_mesh: trimesh.Trimesh, pin_diam: float = 2.05):
    """Convert all 9 proximal/middle phalanges and 5 distal finger tips to Ø pin_diam filament bores."""
    pin_r = 0.5 * pin_diam

    # Process each phalanx in i2_FingersX5V2 (axis = +X for all 9 components; preserve dorsal Ø1.0 & midline Ø3.1 holes)
    fx_out = []
    for comp in fx_mesh.split(only_watertight=False):
        b = comp.bounds
        w = b[1, 0] - b[0, 0]
        cx = 0.5 * (b[0, 0] + b[1, 0])
        # Exact planar inner/outer fork boundaries from mesh face inspection:
        # Middle (W ~ 16.01): fork inner = ±3.22, outer = ±7.93
        # Proximal (W ~ 19.44): fork inner = ±3.52, outer = ±8.47
        # Thumb (W ~ 19.73): fork inner = -3.49 / +3.56, outer = ±9.76
        if w < 17.5:
            if b[0, 1] < 20.0:   # fx[0], fx[8]
                fork_y, fork_z = 7.49, 7.00
                tong_y, tong_z = 32.47, 8.02
            else:                  # fx[6], fx[7]
                fork_y, fork_z = 80.22, 7.00
                tong_y, tong_z = 55.24, 8.02
            t_in_l, t_in_r = -3.22, 3.22
            t_out = 7.95
            tong_half = 3.22
        else:
            if abs(b[0, 0] - 0.0) < 0.5 and b[1, 1] > 80.0 and w > 19.6:  # fx[5] Thumb
                fork_y, fork_z = 39.91, 8.00
                tong_y, tong_z = 74.89, 9.01
                t_in_l, t_in_r = -3.49, 3.56
                t_out = 9.80
            elif b[0, 1] > 20.0:  # fx[1], fx[4]
                fork_y, fork_z = 79.69, 8.00
                tong_y, tong_z = 44.71, 9.01
                t_in_l, t_in_r = -3.52, 3.52
                t_out = 8.48
            else:                  # fx[2], fx[3]
                fork_y, fork_z = 8.00, 8.00
                tong_y, tong_z = 42.98, 9.01
                t_in_l, t_in_r = -3.52, 3.52
                t_out = 8.48
            tong_half = 3.15

        u = np.array([1.0, 0.0, 0.0])
        c_fork = np.array([cx, fork_y, fork_z])
        c_tong = np.array([cx, tong_y, tong_z])

        plug_l = _ear_plug_mf(comp, c_fork, u, -t_out, t_in_l, r_plug=3.62, r_hull=8.6)
        plug_r = _ear_plug_mf(comp, c_fork, u, t_in_r, +t_out, r_plug=3.62, r_hull=8.6)
        # Tongue bore plug: stay strictly inside R_ext >= 2.66 (r_plug=2.15 covers Ø3.59 bore cleanly)
        plug_t = _ear_plug_mf(comp, c_tong, u, -tong_half - 0.3, +tong_half + 0.3, r_plug=2.15, r_hull=4.5)

        drill_fork = to_mf(_cyl_between(c_fork - (0.5 * w + 1.5) * u, c_fork + (0.5 * w + 1.5) * u, radius=pin_r, sections=48))
        drill_tong = to_mf(_cyl_between(c_tong - (tong_half + 1.5) * u, c_tong + (tong_half + 1.5) * u, radius=pin_r, sections=48))

        m_comp = (to_mf(comp) + plug_l + plug_r + plug_t) - (drill_fork + drill_tong)
        fx_out.append(_drop_zero_vol_slivers(from_mf(m_comp)))

    # Process first 5 fingertip components in i2_FingersTipX5V2; leave grip pads [5..9] unchanged
    ft_out = []
    for ci, comp in enumerate(ft_mesh.split(only_watertight=False)):
        b = comp.bounds
        dims = b[1] - b[0]
        cx = 0.5 * (b[0, 0] + b[1, 0])
        if dims[2] < 21.5 or (ci >= 5):
            # Fingertip silicone/grip pad shell (no hinge bore)
            ft_out.append(comp)
            continue
        if dims[0] > 18.0:  # ft[4] Thumb tip
            tong_y, tong_z = 34.19, 23.66
            tong_half = 3.25
        elif b[0, 1] < 0.25:  # ft[0], ft[1]
            tong_y, tong_z = 7.44, 16.05
            tong_half = 2.85
        else:                 # ft[2], ft[3]
            tong_y, tong_z = 8.02, 16.05
            tong_half = 2.85
        u = np.array([1.0, 0.0, 0.0])
        c_tong = np.array([cx, tong_y, tong_z])
        plug_t = _ear_plug_mf(comp, c_tong, u, -tong_half - 0.3, +tong_half + 0.3, r_plug=2.20, r_hull=2.75)
        drill_t = to_mf(_cyl_between(c_tong - (tong_half + 1.5) * u, c_tong + (tong_half + 1.5) * u, radius=pin_r, sections=48))
        ft_out.append(from_mf((to_mf(comp) + plug_t) - drill_t))

    # Build extended 4-joint fingers (Prox 42/39 + Mid1 27/24 + Mid2 23/21 + Tip) & 3-joint Thumb (Prox 40 + Mid 25 + Tip)
    # without distorting circular Ø2.047mm filament-pin hinge bores.
    def _stretch_barrel_y(mesh: trimesh.Trimesh, y0: float, y1: float, delta: float) -> trimesh.Trimesh:
        if abs(delta) < 1e-6:
            return mesh.copy()
        v, f = trimesh.remesh.subdivide_to_size(mesh.vertices, mesh.faces, max_edge=2.5)
        y = v[:, 1]
        in_m = (y > y0) & (y < y1)
        above = y >= y1
        yn = y.copy()
        yn[in_m] = y0 + (y[in_m] - y0) * ((y1 - y0 + delta) / (y1 - y0))
        yn[above] = y[above] + delta
        vn = v.copy(); vn[:, 1] = yn
        out = trimesh.Trimesh(vertices=vn, faces=f, process=True)
        out.fix_normals()
        return out

    def _trim_tongue_x(mesh: trimesh.Trimesh, half_w: float, y_lo: float, y_hi: float) -> trimesh.Trimesh:
        cx_m = 0.5 * (mesh.bounds[0, 0] + mesh.bounds[1, 0])
        yc = 0.5 * (y_lo + y_hi); yh = y_hi - y_lo + 4.0
        cl = trimesh.creation.box([10.0, yh, 40.0]).apply_translation([cx_m - half_w - 5.0, yc, 10.0])
        cr = trimesh.creation.box([10.0, yh, 40.0]).apply_translation([cx_m + half_w + 5.0, yc, 10.0])
        return _drop_zero_vol_slivers(from_mf(to_mf(mesh) - (to_mf(cl) + to_mf(cr))))

    # Normalize each canonical part onto local X>=0, Y>=0, Z>=0 then pack 14 parts neatly flat on print bed!
    # Original fx_out order matches source split: 0,8=Mid(y<20), 6,7=Mid(y>40), 1,4=Prox(y>20), 2,3=Prox(y<20), 5=ThumbProx
    mid_base = fx_out[0]   # fork_y=7.49, tong_y=32.47, cross-hole Y=[21.7..22.7] -> hole-free barrel [15.5..20.5]
    prx_base = fx_out[2]   # fork_y=8.00, tong_y=42.98, cross-hole Y=[31.0..32.0] -> hole-free barrel [18.0..29.0]
    thb_base = fx_out[5]   # fork_y=39.91, tong_y=74.89, cross-hole Y=[62.9..64.0] -> hole-free barrel [50.0..60.5]

    # Finger 0,1,2 (Index, Middle, Ring): Prox=42mm (+7), Mid1=27mm (+2), Mid2=23mm (-2, tongue ±2.95)
    # Finger 3 (Pinky):                  Prox=39mm (+4), Mid1=24mm (-1), Mid2=21mm (-4, tongue ±2.95)
    # Thumb:                             Prox=40mm (+5), Mid=25mm (scale X 1.095, tongue ±3.15, re-bored Ø2.05)
    def _norm(m, px, py):
        c = m.copy()
        c.apply_translation([px - c.bounds[0, 0], py - c.bounds[0, 1], -c.bounds[0, 2]])
        return c

    # Thumb Mid (bridges ThumbProx ±3.50 fork -> ThumbTip ±3.20 tongue cleanly)
    thb_mid_raw = fx_out[0].copy()
    tm_cx = 0.5 * (thb_mid_raw.bounds[0, 0] + thb_mid_raw.bounds[1, 0])
    v_tm = thb_mid_raw.vertices.copy()
    v_tm[:, 0] = tm_cx + (v_tm[:, 0] - tm_cx) * 1.095
    thb_mid_raw.vertices = v_tm
    thb_mid_raw = _trim_tongue_x(thb_mid_raw, 3.15, 29.5, 41.0)
    u_tm = np.array([1.0, 0.0, 0.0])
    for cy_t, cz_t, is_f in [(7.49, 7.00, True), (32.47, 8.02, False)]:
        c_t = np.array([tm_cx, cy_t, cz_t])
        if is_f:
            pl_t = _ear_plug_mf(thb_mid_raw, c_t, u_tm, -8.8, -3.50, r_plug=3.62, r_hull=9.5)
            pr_t = _ear_plug_mf(thb_mid_raw, c_t, u_tm,  3.50,  8.8, r_plug=3.62, r_hull=9.5)
            dr_t = to_mf(_cyl_between(c_t - 10.0 * u_tm, c_t + 10.0 * u_tm, radius=pin_r, sections=48))
            thb_mid_raw = from_mf((to_mf(thb_mid_raw) + pl_t + pr_t) - dr_t)
        else:
            pt_t = _ear_plug_mf(thb_mid_raw, c_t, u_tm, -3.4, 3.4, r_plug=2.15, r_hull=4.5)
            dr_t = to_mf(_cyl_between(c_t - 5.0 * u_tm, c_t + 5.0 * u_tm, radius=pin_r, sections=48))
            thb_mid_raw = from_mf((to_mf(thb_mid_raw) + pt_t) - dr_t)

    # Order 0..13 deterministic:
    # [0..3]: Prox (Index, Middle, Ring @42mm; Pinky @39mm); [4]: ThumbProx (@40mm)
    # [5..8]: Mid1 (Index, Middle, Ring @27mm; Pinky @24mm); [9]: ThumbMid (@25mm)
    # [10..13]: Mid2 (Index, Middle, Ring @23mm; Pinky @21mm) — all 4th-joint links!
    row0 = [
        _norm(_stretch_barrel_y(prx_base, 18.0, 29.0, +7.0), 0.0, 0.0),
        _norm(_stretch_barrel_y(prx_base, 18.0, 29.0, +7.0), 24.0, 0.0),
        _norm(_stretch_barrel_y(prx_base, 18.0, 29.0, +7.0), 48.0, 0.0),
        _norm(_stretch_barrel_y(prx_base, 18.0, 29.0, +4.0), 72.0, 0.0),
        _norm(_stretch_barrel_y(thb_base, 50.0, 60.5, +5.0), 96.0, 0.0),
    ]
    row1 = [
        _norm(_stretch_barrel_y(mid_base, 15.5, 20.5, +2.0), 0.0, 64.0),
        _norm(_stretch_barrel_y(mid_base, 15.5, 20.5, +2.0), 22.0, 64.0),
        _norm(_stretch_barrel_y(mid_base, 15.5, 20.5, +2.0), 44.0, 64.0),
        _norm(_stretch_barrel_y(mid_base, 15.5, 20.5, -1.0), 66.0, 64.0),
        _norm(thb_mid_raw, 88.0, 64.0),
    ]
    row2 = [
        _norm(_trim_tongue_x(_stretch_barrel_y(mid_base, 15.5, 20.5, -2.0), 2.95, 27.5, 38.0), 0.0, 112.0),
        _norm(_trim_tongue_x(_stretch_barrel_y(mid_base, 15.5, 20.5, -2.0), 2.95, 27.5, 38.0), 22.0, 112.0),
        _norm(_trim_tongue_x(_stretch_barrel_y(mid_base, 15.5, 20.5, -2.0), 2.95, 27.5, 38.0), 44.0, 112.0),
        _norm(_trim_tongue_x(_stretch_barrel_y(mid_base, 15.5, 20.5, -4.0), 2.95, 25.5, 36.0), 66.0, 112.0),
    ]

    return trimesh.util.concatenate(row0 + row1 + row2), trimesh.util.concatenate(ft_out)


def export_part_flat(mesh: trimesh.Trimesh, path: str, keep_largest: bool = False):
    m = mesh.copy()
    m.apply_translation([0.0, 0.0, -m.bounds[0, 2]])
    m.vertices[np.abs(m.vertices[:, 2]) < 1e-4, 2] = 0.0
    m.export(path)
    re = trimesh.load(path, force="mesh")
    if keep_largest:
        comps = re.split(only_watertight=False)
        if len(comps) > 1:
            comps.sort(key=lambda c: -c.volume)
            if abs(comps[1].volume) < 0.05:
                re = comps[0]
                re.export(path)
                re = trimesh.load(path, force="mesh")
    else:
        comps = re.split(only_watertight=False)
        clean = [c for c in comps if len(c.faces) >= 4 and abs(c.volume) >= 1.0]
        if 0 < len(clean) < len(comps):
            re = clean[0] if len(clean) == 1 else trimesh.util.concatenate(clean)
            re.export(path)
            re = trimesh.load(path, force="mesh")
    return re


def main():
    os.makedirs(NEW_PALM_DIR, exist_ok=True)

    print("1. Building shortened & flared forearm shells with 4x MyoWare 2.0 + Link Shield pods...")
    sh_meshes, stations = build_short_flared_forearm()
    native_offsets = {
        "robpart4V4": [0.0, 0.0, 0.0],
        "robpart5V4": [-DX_P5, -DY_P5, -DZ_P5],
        "robpart2V4": [-DX_P2, -DY_P2, -DZ_P2],
        "robpart3V4": [-DX_P3, -DY_P3, -DZ_P3],
    }
    for nm, m_glob in sh_meshes.items():
        m_nat = m_glob.copy()
        m_nat.apply_translation(native_offsets[nm])
        outp = new_palm_path(f"{nm}.stl", ensure_dir=True)
        re = export_part_flat(m_nat, outp, keep_largest=True)
        print(f"  {nm}.stl: wt={re.is_watertight}, ext={np.round(re.extents, 2).tolist()}")

    print("2. Building ForearmElectronicsCaddy.stl (Battery + PCB + 6th Wrist Servo + Bulkhead)...")
    _, caddy_p = build_forearm_electronics_caddy(sh_meshes, stations)
    re_caddy = export_part_flat(caddy_p, new_palm_path("ForearmElectronicsCaddy.stl", ensure_dir=True), keep_largest=True)
    print(f"  ForearmElectronicsCaddy.stl: wt={re_caddy.is_watertight}, ext={np.round(re_caddy.extents, 2).tolist()}")

    print(f"3. Building slim dorsal-shifted (+{PALM_DORSAL_SHIFT:.1f}mm) & engraved i2_HandPDI6225V2.stl / _team.stl...")
    hp_std, hp_team = build_engraved_i2_hand_covers()
    for nm, mesh in [("i2_HandPDI6225V2.stl", hp_std), ("i2_HandPDI6225V2_team.stl", hp_team)]:
        re = export_part_flat(mesh, new_palm_path(nm, ensure_dir=True))
        print(f"  {nm}: wt={re.is_watertight}, faces={len(re.faces)}, vol={re.volume:.1f}")

    print("4. Converting all 14 hinge joints to 1.75 mm filament pins (Ø 2.05 mm) & sealing i2_PalmPDI6225V3...")
    wl_fil = _convert_wl_filament_knuckles(load_cad("i2_WristLargeV2.stl"), pin_diam=2.05)
    wl_main = wl_fil.split(only_watertight=False)[0]
    pp_closed = build_closed_palmar_cover(wl_main)
    fx_fil, ft_fil = _convert_finger_filament_joints(load_cad("i2_FingersX5V2.stl"), load_cad("i2_FingersTipX5V2.stl"), pin_diam=2.05)
    for fn, mesh in [
        ("i2_WristLargeV2.stl", wl_fil),
        ("i2_PalmPDI6225V3.stl", pp_closed),
        ("i2_FingersX5V2.stl", fx_fil),
        ("i2_FingersTipX5V2.stl", ft_fil),
    ]:
        re = export_part_flat(mesh, new_palm_path(fn, ensure_dir=True))
        print(f"  {fn:24s}: wt={re.is_watertight}, comps={len(re.split(only_watertight=False))}, z_min={re.bounds[0,2]:.3f}")

    print("5. Exporting shrunk low-profile i2_PulleyX5V1.stl & remaining compatible cover/wrist STLs...")
    pulleys_lp = build_low_profile_pulleys()
    re_pul = export_part_flat(pulleys_lp, new_palm_path("i2_PulleyX5V1.stl", ensure_dir=True))
    print(f"  i2_PulleyX5V1.stl       : wt={re_pul.is_watertight}, comps={len(re_pul.split(only_watertight=False))}, ext={np.round(re_pul.extents, 2).tolist()}")
    kit_files = [
        "i2_CoverFingerV3.stl",
        "i2_FingersMoldX5V3.stl", "i2_WristGearV1.stl",
        "RotaWrist1V4.stl", "RotaWrist2V3.stl", "RotaWrist3V3.stl", "WristGearsV5.stl",
    ]
    for fn in kit_files:
        m = load_cad(fn)
        re = export_part_flat(m, new_palm_path(fn, ensure_dir=True))
        print(f"  {fn:24s}: wt={re.is_watertight}, comps={len(re.split(only_watertight=False))}, z_min={re.bounds[0,2]:.3f}")


if __name__ == "__main__":
    main()
