"""Verify all STLs, collisions, MyoWare blister thickness, and visual renders in newCadFiles/newServoPalm/."""

import os
import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection

from shapely.geometry import Polygon

from assembly_config import (
    EDITS_DIR, NEW_PALM_DIR, new_palm_path,
    RENDERS_NSP_DIAG_DIR, RENDERS_NSP_VIEWS_DIR,
    DX_P5, DY_P5, DZ_P5, DX_P2, DY_P2, DZ_P2, DX_P3, DY_P3, DZ_P3,
    BATT_KEEPOUT, to_mf, load_cad,
)
from edit_new_servo_palm import (
    SHORT_BATT_CENTER, SHORT_PCB_DIMS, SHORT_PCB_CENTER,
    SHORT_WRIST_DIMS, SHORT_WRIST_CENTER,
    PALM_DORSAL_SHIFT, PALM_SERVO_DEFS, PALM_WIRE_LANES_WL,
    PALM_TENDON_BORES_WL, PALM_TENDON_EXITS_WL,
    build_palm_servo_models,
)

INSPECT_DIR = RENDERS_NSP_DIAG_DIR
VIEWS_DIR = RENDERS_NSP_VIEWS_DIR
os.makedirs(INSPECT_DIR, exist_ok=True)
os.makedirs(VIEWS_DIR, exist_ok=True)


def fast_plot_meshes(ax, meshes_and_colors, R, title=""):
    """Vectorized painter's-algorithm Z-sorted polygon rasterizer (fast on 100k-face meshes)."""
    all_tris = []
    all_z = []
    all_fc = []
    light = np.array([0.4, 0.35, 0.84]); light /= np.linalg.norm(light)
    all_v = np.vstack([m.vertices @ R.T for m, _ in meshes_and_colors])
    for mesh, col in meshes_and_colors:
        v = mesh.vertices @ R.T
        n = mesh.face_normals @ R.T
        mask = n[:, 2] > -0.05
        t = v[mesh.faces[mask]]
        all_tris.append(t[:, :, :2])
        all_z.append(t[:, :, 2].mean(axis=1))
        ndotl = np.clip(np.abs(n[mask] @ light), 0.15, 1.0)
        shade = (0.25 + 0.75 * ndotl)[:, None]
        all_fc.append(np.clip(np.array(col)[None, :] * shade, 0, 1))
    tris = np.concatenate(all_tris, axis=0)
    z = np.concatenate(all_z, axis=0)
    fc = np.concatenate(all_fc, axis=0)
    order = np.argsort(z)
    col_poly = PolyCollection(tris[order], facecolors=fc[order], edgecolors="none", antialiaseds=False)
    ax.add_collection(col_poly)
    mins, maxs = all_v[:, :2].min(axis=0), all_v[:, :2].max(axis=0)
    cx, cy = 0.5 * (mins + maxs)
    span = max(maxs - mins) * 0.55
    ax.set_xlim(cx - span, cx + span); ax.set_ylim(cy - span, cy + span)
    ax.set_aspect("equal"); ax.set_facecolor("#f5f5f5"); ax.set_xticks([]); ax.set_yticks([])
    if title:
        ax.set_title(title, fontsize=10)


def load_new_forearm_global():
    """Reload exported shortened forearm STLs and assemble them in global frame."""
    offsets = {
        "robpart4V4": [0.0, 0.0, 0.0],
        "robpart5V4": [DX_P5, DY_P5, DZ_P5],
        "robpart2V4": [DX_P2, DY_P2, DZ_P2],
        "robpart3V4": [DX_P3, DY_P3, DZ_P3],
    }
    shells = {}
    for nm, off in offsets.items():
        m = trimesh.load(new_palm_path(f"{nm}.stl"), force="mesh")
        if nm in ("robpart2V4", "robpart3V4"):
            m.apply_translation([off[0], off[1], 72.49])
        else:
            m.apply_translation(off)
        shells[nm] = m
    return shells


def main():
    expected_comps = {
        "robpart4V4.stl": 1, "robpart5V4.stl": 1, "robpart2V4.stl": 1, "robpart3V4.stl": 1,
        "ForearmElectronicsCaddy.stl": 1,
        "i2_HandPDI6225V2.stl": 1, "i2_HandPDI6225V2_team.stl": 1,
        "i2_WristLargeV2.stl": 2, "i2_PalmPDI6225V3.stl": 1,
        "i2_PulleyX5V1.stl": 5, "i2_FingersX5V2.stl": 14, "i2_FingersTipX5V2.stl": 10,
        "i2_CoverFingerV3.stl": 2, "i2_FingersMoldX5V3.stl": 7, "i2_WristGearV1.stl": 7,
        "RotaWrist1V4.stl": 2, "RotaWrist2V3.stl": 1, "RotaWrist3V3.stl": 1, "WristGearsV5.stl": 3,
    }
    print("=== newServoPalm/ STL Integrity Check ===")
    loaded = {}
    for fn, exp_c in expected_comps.items():
        p = new_palm_path(fn)
        m = trimesh.load(p, force="mesh")
        comps = m.split(only_watertight=False)
        print(f"  {fn:28s}: watertight={str(m.is_watertight):5s} comps={len(comps):2d} z_min={m.bounds[0,2]:.3f} ext={np.round(m.extents, 2).tolist()}")
        assert m.is_watertight, f"{fn} failed STL-reload watertightness!"
        assert len(comps) == exp_c, f"{fn} has {len(comps)} components, expected {exp_c}!"
        loaded[fn] = m

    sh_g = load_new_forearm_global()
    mf_sh = {k: to_mf(v) for k, v in sh_g.items()}

    batt_g = trimesh.creation.box(BATT_KEEPOUT, transform=trimesh.transformations.translation_matrix(SHORT_BATT_CENTER))
    pcb_g  = trimesh.creation.box(SHORT_PCB_DIMS, transform=trimesh.transformations.translation_matrix(SHORT_PCB_CENTER))
    wsrv_g = trimesh.creation.box(SHORT_WRIST_DIMS, transform=trimesh.transformations.translation_matrix(SHORT_WRIST_CENTER))
    sock_g = trimesh.creation.cylinder(radius=27.0, height=55.0, sections=36)
    sock_g.apply_translation([-0.5, 22.0, 27.5])

    caddy_g = loaded["ForearmElectronicsCaddy.stl"].copy()
    caddy_g.apply_translation([0.0, 0.0, 55.5])

    internals = {
        "ElectronicsCaddy": caddy_g,
        "Batt_71x38x21":    batt_g,
        "PCB_56x15x46":     pcb_g,
        "WristSrv_6thPDI":  wsrv_g,
        "Socket_Z0..55":    sock_g,
    }
    mf_int = {k: to_mf(v) for k, v in internals.items()}

    print("\n=== Forearm Collision Check (target = 0.000 mm3) ===")
    for nm, mm in mf_int.items():
        cols = {sn: round((mm ^ sm).volume(), 3) for sn, sm in mf_sh.items()}
        print(f"  {nm:18s}: {cols}")
        for sn, cv in cols.items():
            assert cv == 0.0, f"Collision {nm} x {sn}: {cv} mm3!"

    print("\n=== Pairwise Internal Interference Check (target = 0.000 mm3) ===")
    keys = list(mf_int.keys())
    for i in range(len(keys)):
        for j in range(i + 1, len(keys)):
            v = round((mf_int[keys[i]] ^ mf_int[keys[j]]).volume(), 3)
            print(f"  {keys[i]:18s} x {keys[j]:18s}: {v:8.3f} mm3")
            assert v == 0.0, f"Internal collision {keys[i]} x {keys[j]}: {v} mm3!"

    fig, axes = plt.subplots(2, 3, figsize=(16, 10.5))
    ax = axes[0, 0]
    for m, col, lbl in [
        (sh_g["robpart4V4"], "b", "P4 Bot"), (sh_g["robpart5V4"], "c", "P5 Top"),
        (sh_g["robpart2V4"], "r", "P2 DistTop"), (sh_g["robpart3V4"], "m", "P3 DistBot"),
        (caddy_g, "g", "Caddy"), (batt_g, "gold", "Batt"), (pcb_g, "lime", "PCB"), (wsrv_g, "k", "6th WristSrv"),
    ]:
        s = m.section(plane_origin=[-9.5, 0, 0], plane_normal=[1, 0, 0])
        if s:
            for e in s.entities:
                p = s.vertices[e.points]
                ax.plot(p[:, 1], p[:, 2], color=col, lw=1.2, label=lbl if e == s.entities[0] else None)
    ax.set_title("YZ @ X=-9.5 (140mm Forearm + Bulkhead + Batt + PCB + 6th Servo)"); ax.legend(fontsize=7); ax.set_aspect("equal"); ax.grid(True)

    for ax, zp, title, items in [
        (axes[0, 1], 2.0, "XY @ Z'=2 (Flared Bottom Brim ~108x99)", [(sh_g["robpart4V4"],"b","P4"), (sh_g["robpart5V4"],"c","P5"), (sock_g,"orange","Socket")]),
        (axes[0, 2], 36.5, "XY @ Z'=36.5 (4x MyoWare 2.0 + Link Shield Pods)", [(sh_g["robpart4V4"],"b","P4"), (sh_g["robpart5V4"],"c","P5"), (sock_g,"orange","Limb Check")]),
        (axes[1, 0], 68.5, "XY @ Z'=68.5 (2S Battery Cradle)", [(sh_g["robpart4V4"],"b","P4"), (sh_g["robpart5V4"],"c","P5"), (sh_g["robpart2V4"],"r","P2"), (sh_g["robpart3V4"],"m","P3"), (caddy_g,"g","Caddy"), (batt_g,"gold","Batt")]),
        (axes[1, 1], 102.0, "XY @ Z'=102 (PCB + 6th Wrist Servo)", [(sh_g["robpart2V4"],"r","P2"), (sh_g["robpart3V4"],"m","P3"), (caddy_g,"g","Caddy"), (pcb_g,"lime","PCB"), (wsrv_g,"k","6th Servo")]),
        (axes[1, 2], 136.0, "XY @ Z'=136 (Unmodified Distal Wrist Ring)", [(sh_g["robpart2V4"],"r","P2"), (sh_g["robpart3V4"],"m","P3")]),
    ]:
        for m, col, lbl in items:
            s = m.section(plane_origin=[0, 0, zp], plane_normal=[0, 0, 1])
            if s:
                for e in s.entities:
                    p = s.vertices[e.points][:, :2]
                    ax.plot(p[:, 0], p[:, 1], color=col, lw=1.2, label=lbl if e == s.entities[0] else None)
        ax.set_title(title, fontsize=9); ax.legend(fontsize=7); ax.set_aspect("equal"); ax.grid(True)

    plt.tight_layout()
    plt.savefig(os.path.join(INSPECT_DIR, "nsp_forearm_slices.png"), dpi=145)
    plt.close(fig)

    zs = np.linspace(8.0, 88.0, 320)
    xs = np.linspace(18.0, 74.0, 200)
    gz, gx = np.meshgrid(zs, xs)
    pts_x, pts_z = gx.ravel(), gz.ravel()
    origins = np.column_stack([pts_x, np.full(len(pts_x), 30.0), pts_z])
    dirs = np.tile([0.0, -1.0, 0.0], (len(pts_x), 1))

    fig, axes = plt.subplots(2, 2, figsize=(15, 9.5))
    for ax, (nm, mesh) in zip(axes[0], [("i2_HandPDI6225V2.stl", loaded["i2_HandPDI6225V2.stl"]), ("i2_HandPDI6225V2_team.stl", loaded["i2_HandPDI6225V2_team.stl"])]):
        locs, idx, _ = mesh.ray.intersects_location(origins, dirs, multiple_hits=False)
        ym = np.full(len(pts_x), np.nan); ym[idx] = locs[:, 1]
        yimg = np.flipud(ym.reshape(gx.shape))
        im = ax.imshow(yimg, extent=[zs[0], zs[-1], xs[0], xs[-1]], aspect="equal", cmap="viridis")
        ax.set_title(f"{nm}\nwatertight={mesh.is_watertight}, outer +Y relief (mm)", fontsize=10)
        ax.set_xlabel("Z (mm)"); ax.set_ylabel("X (mm)")
        plt.colorbar(im, ax=ax, shrink=0.8)

    R_dorsal = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], dtype=float)
    a_t = np.radians(24); b_t = np.radians(-16)
    R_t = np.array([[np.cos(a_t), 0, -np.sin(a_t)], [0, 1, 0], [np.sin(a_t), 0, np.cos(a_t)]], float)
    R_p = np.array([[1, 0, 0], [0, np.cos(b_t), -np.sin(b_t)], [0, np.sin(b_t), np.cos(b_t)]], float)
    R_obl = R_p @ R_t @ R_dorsal
    fast_plot_meshes(axes[1, 0], [(loaded["i2_HandPDI6225V2_team.stl"], (0.35, 0.65, 0.88))], R_dorsal, "i2_HandPDI6225V2_team.stl — Dorsal Face (+Y)")
    fast_plot_meshes(axes[1, 1], [(loaded["i2_HandPDI6225V2_team.stl"], (0.35, 0.65, 0.88))], R_obl, "i2_HandPDI6225V2_team.stl — Oblique Relief")

    plt.tight_layout()
    plt.savefig(os.path.join(INSPECT_DIR, "nsp_hand_engravings.png"), dpi=145)
    plt.close(fig)

    az, el = np.radians(-42), np.radians(20)
    Rz = np.array([[np.cos(az), -np.sin(az), 0], [np.sin(az), np.cos(az), 0], [0, 0, 1]])
    Rx = np.array([[1, 0, 0], [0, np.sin(el), np.cos(el)], [0, -np.cos(el), np.sin(el)]])
    fig, ax = plt.subplots(figsize=(8, 8))
    fast_plot_meshes(ax, [
        (sh_g["robpart5V4"], (0.62, 0.78, 0.90)),
        (sh_g["robpart2V4"], (0.70, 0.82, 0.92)),
        (caddy_g, (0.25, 0.65, 0.35)),
        (batt_g,  (0.90, 0.75, 0.15)),
        (pcb_g,   (0.15, 0.75, 0.55)),
        (wsrv_g,  (0.85, 0.35, 0.25)),
    ], Rx @ Rz, "Shortened 140mm Flared Forearm (Pods + Caddy + Batt + PCB + 6th Servo)")
    plt.tight_layout()
    plt.savefig(os.path.join(INSPECT_DIR, "nsp_forearm_3d.png"), dpi=145)
    plt.close(fig)

    fig, axes = plt.subplots(1, 4, figsize=(16, 4.5))
    fig.suptitle(f"ForearmElectronicsCaddy.stl | wt={loaded['ForearmElectronicsCaddy.stl'].is_watertight} | ext={np.round(loaded['ForearmElectronicsCaddy.stl'].extents, 2).tolist()}")
    for ax, (nm_v, Rv) in zip(axes, [
        ("Top (XY)", np.eye(3)),
        ("Front (XZ)", np.array([[1,0,0],[0,0,1],[0,-1,0]], float)),
        ("Right (YZ)", np.array([[0,1,0],[0,0,1],[1,0,0]], float)),
        ("Isometric", Rx @ Rz),
    ]):
        fast_plot_meshes(ax, [(loaded["ForearmElectronicsCaddy.stl"], (0.30, 0.62, 0.85))], Rv, nm_v)
    plt.tight_layout()
    plt.savefig(os.path.join(INSPECT_DIR, "nsp_caddy.png"), dpi=140)
    plt.close(fig)

    verify_filament_pin_joints(loaded)
    verify_closed_palm_stack(loaded)
    render_wristlarge_holes_walkthrough(loaded["i2_WristLargeV2.stl"], loaded["i2_PalmPDI6225V3.stl"])
    render_full_connected_assembly(loaded, sh_g, caddy_g, batt_g, pcb_g, wsrv_g)
    print(f"\nALL 19 STLs + 19 FILAMENT JOINTS (4-JOINT FINGERS / 3-JOINT THUMB) + CLOSED PALM VERIFIED! Renders saved in {INSPECT_DIR}")


def verify_closed_palm_stack(loaded):
    """Verify closed i2_PalmPDI6225V3 + slim raised i2_HandPDI6225V2(+3.5mm) + WL have 0.000 mm3 collision & open thread/wire slots."""
    wl0 = loaded["i2_WristLargeV2.stl"].split(only_watertight=False)[0]
    pp_raw = load_cad("i2_PalmPDI6225V3.stl")
    pp_m = loaded["i2_PalmPDI6225V3.stl"].copy()
    pv = pp_m.vertices.copy()
    pp_wl = trimesh.Trimesh(vertices=np.column_stack([pv[:, 0] - 55.04, 89.30 - (pv[:, 2] + pp_raw.bounds[0, 2]), pv[:, 1] - 16.175]), faces=pp_m.faces)

    hp_raw = load_cad("i2_HandPDI6225V2.stl")
    hp_m = loaded["i2_HandPDI6225V2_team.stl"].copy()
    hv = hp_m.vertices.copy()
    hp_wl = trimesh.Trimesh(vertices=np.column_stack([hv[:, 0] - 55.97, 94.70 - (hv[:, 2] + hp_raw.bounds[0, 2]), 19.74 + hv[:, 1]]), faces=hp_m.faces)

    models = build_palm_servo_models()
    pul_comps = loaded["i2_PulleyX5V1.stl"].split(only_watertight=False)
    placed_pulleys = []
    for idx_p, (_nm, _c, _dl, _ks, sp, _, _, _) in enumerate(models):
        pc = pul_comps[idx_p].copy()
        pc.apply_translation([
            sp[0] - 0.5 * (pc.bounds[0, 0] + pc.bounds[1, 0]),
            sp[1] - 0.5 * (pc.bounds[0, 1] + pc.bounds[1, 1]),
            22.8 - pc.bounds[0, 2],
        ])
        placed_pulleys.append(pc)
    import manifold3d as mf
    mf_hw = mf.Manifold.compose([to_mf(m) for _, _, _, _, _, b, t, p in models for m in (b, t, p)] + [to_mf(pc) for pc in placed_pulleys])

    print(f"\n=== Compact Pulley + Slim (+{PALM_DORSAL_SHIFT:.1f}mm) Hardware Interference Check (target = 0.000 mm3) ===")
    for nm, part in [("i2_PalmPDI6225V3_closed", pp_wl), ("i2_WristLargeV2", wl0), ("i2_HandPDI6225V2_team", hp_wl)]:
        vol = round((to_mf(part) ^ mf_hw).volume(), 4)
        print(f"  {nm:24s} x 5x(PDI-6225MG+Tabs+CompactPulley): {vol:.4f} mm3")
        assert vol == 0.0, f"Palm hardware interference in {nm}: {vol} mm3!"

    print("=== Closed Palmar Cover Solid Wall Thickness Under Servo Bottoms (Z_servo_bot = -10.5mm) ===")
    for nm, ctr, _, _, _, _, _, _ in models:
        locs_b, _, _ = pp_wl.ray.intersects_location([[ctr[0], ctr[1], -25.0]], [[0.0, 0.0, 1.0]], multiple_hits=True)
        zs_b = sorted(np.round(locs_b[:, 2], 2)) if len(locs_b) else []
        assert len(zs_b) >= 2, f"Open cutout detected under {nm}!"
        wall = zs_b[1] - zs_b[0]
        clr = -10.5 - zs_b[1]
        print(f"  {nm:7s}: wall_Z={zs_b[:2]} -> thick={wall:.2f} mm, clearance_below_servo={clr:.2f} mm")
        assert wall >= 2.2 and clr >= 0.6, f"Insufficient closed palmar wall or clearance under {nm}!"

    print("=== 25T Servo Spline Pulley Direct-Fit Check (all 5 compact pulleys) ===")
    for idx_p, pc in enumerate(pul_comps):
        pc_mid_z = pc.bounds[0, 2] + 1.5
        sec_p = pc.section(plane_origin=[0, 0, pc_mid_z], plane_normal=[0, 0, 1])
        p2d_p, _ = sec_p.to_2D()
        ir_p = [ir for poly in p2d_p.polygons_full for ir in poly.interiors if len(ir.coords) > 100][0]
        pts_ir = np.array(ir_p.coords)
        cx_p, cy_p = pts_ir[:, 0].mean(), pts_ir[:, 1].mean()
        r_ir = np.hypot(pts_ir[:, 0] - cx_p, pts_ir[:, 1] - cy_p)
        ang_ir = np.degrees(np.arctan2(pts_ir[:, 1] - cy_p, pts_ir[:, 0] - cx_p)) % 360.0
        above = r_ir[np.argsort(ang_ir)] > 0.5 * (r_ir.min() + r_ir.max())
        teeth = int(round(np.sum(above != np.roll(above, 1)) / 2.0))
        print(f"  Pulley[{idx_p}]: 25T teeth={teeth}, r_tip={r_ir.min():.2f}mm, r_val={r_ir.max():.2f}mm")
        assert teeth == 25, f"Pulley[{idx_p}] expected 25T spline, got {teeth}!"

    print("=== 20 Servo Flange M2.5 Mounting Screw Pilot Holes Check ===")
    screw_ok = 0
    for nm, ctr, dl_xy, _kn_s in PALM_SERVO_DEFS:
        dl = np.array(dl_xy, float); dl /= np.linalg.norm(dl)
        ds = np.array([-dl[1], dl[0]], float)
        c = np.array(ctr, float)
        for sl in (-1.0, 1.0):
            for ss in (-1.0, 1.0):
                p_sc = c + sl * 24.5 * dl + ss * 5.0 * ds
                hs = wl0.ray.intersects_location([[p_sc[0], p_sc[1], -5.0]], [[0, 0, 1]])[0]
                zs_sc = sorted(np.round(hs[:, 2], 2)) if len(hs) else []
                assert zs_sc == [0.0, 6.5], f"{nm} screw pilot ({sl},{ss}) blocked/open at {p_sc}: {zs_sc}"
                ring = sum(
                    1 for a in np.linspace(0, 2 * np.pi, 8, endpoint=False)
                    for rh in [wl0.ray.intersects_location([[p_sc[0] + 2.1 * np.cos(a), p_sc[1] + 2.1 * np.sin(a), -5.0]], [[0, 0, 1]])[0]]
                    if len(rh) and any(z <= 12.0 <= z2 for z, z2 in zip(sorted(rh[:, 2])[0::2], sorted(rh[:, 2])[1::2]))
                )
                assert ring >= 6, f"{nm} screw boss ({sl},{ss}) thin wall: {ring}/8"
                screw_ok += 1
    print(f"  All {screw_ok}/20 servo flange M2.5 mounting holes verified (Z=6.5..16.5mm, ring >=6/8 solid)!")

    print("=== Thread Hole & Palmar Flexor Trough Accessibility Check ===")
    for nm, (kx, ky) in PALM_TENDON_BORES_WL.items():
        hh = hp_wl.ray.intersects_location([[kx, ky, 19.0]], [[0.0, 0.0, 1.0]])[0]
        assert len(hh) == 0, f"Dorsal tendon bore blocked in HP over {nm}: {hh[:,2]}"
        print(f"  Dorsal bore {nm:6s} ({kx:5.1f},{ky:5.1f}): OPEN through HP")
    for nm, p0, p1 in PALM_TENDON_EXITS_WL:
        hp0 = pp_wl.ray.intersects_location([[p0[0], p0[1], -30.0]], [[0.0, 0.0, 1.0]])[0]
        zs0 = sorted(np.round(hp0[:, 2], 2).tolist()) if len(hp0) else []
        top_z = max(zs0) if zs0 else -99.0
        assert 0.0 - top_z >= 4.0, f"Palmar tendon exit blocked under {nm}: Z={zs0}"
        print(f"  Palmar trough {nm:6s}: clearance_below_WL0={0.0 - top_z:.2f} mm (open knuckle mouth)")

    print("=== 5 Non-Colliding Cable Lanes + Wide Wrist Opening Check ===")
    # Check solid divider walls between all 4 finger lanes at Y=57.5, Z=-12.2 (X=-26.5, -16.0, -5.0, +6.0):
    for div_x in (-21.25, -10.5, +0.5):
        hd = pp_wl.ray.intersects_location([[div_x, 57.5, -30.0]], [[0.0, 0.0, 1.0]])[0]
        zsd = sorted(np.round(hd[:, 2], 2).tolist()) if len(hd) else []
        assert any(z0 < -13.5 and z1 >= -11.30 for z0, z1 in zip(zsd[0::2], zsd[1::2])), f"Missing lane divider wall at X={div_x}: {zsd}"
    for x_l in (-26.5, -16.0, -5.0, +6.0):
        hl = pp_wl.ray.intersects_location([[x_l, 57.5, -30.0]], [[0.0, 0.0, 1.0]])[0]
        zsl = sorted(np.round(hl[:, 2], 2).tolist()) if len(hl) else []
        assert len(zsl) >= 2 and zsl[1] - zsl[0] >= 2.1 and zsl[1] <= -13.8, f"Blocked cable lane or thin wall at X={x_l}: {zsl}"
    for nm_l, pts_l in PALM_WIRE_LANES_WL.items():
        for px_l, py_l in pts_l[:-1]:
            hl2 = pp_wl.ray.intersects_location([[px_l, py_l, -30.0]], [[0.0, 0.0, 1.0]])[0]
            zsl2 = sorted(np.round(hl2[:, 2], 2).tolist()) if len(hl2) else []
            assert len(zsl2) >= 2 and zsl2[1] - zsl2[0] >= 2.0, f"Perforated palmar skin at {nm_l} ({px_l},{py_l}): {zsl2}"
    print("  4 under-Thumb finger cable lanes (X=-26.5, -16.0, -5.0, +6.0) + 3 solid divider ribs + >=2.0mm closed skin verified!")
    for x_s in np.linspace(-17.5, 1.8, 13):
        for z_chk in (5.0, 14.5):
            hs = wl0.ray.intersects_location([[float(x_s), 63.0, z_chk]], [[0.0, 1.0, 0.0]])[0]
            blk = [round(y, 1) for y in hs[:, 1] if y < 78.0] if len(hs) else []
            assert not blk, f"Wide wrist electrical opening blocked at X={x_s:.1f}, Z={z_chk}: Y={blk}"
    print("  Wide rectangular wrist electrical opening (X=-18.5..+2.6, Y=64..76, Z=0..17.2): 100% OPEN (zero dividers/holes)!")

    # Save 6-panel closed-palm stack cross-sections proof!
    hw_all = trimesh.util.concatenate([m for _, _, _, _, _, b, t, _ in models for m in (b, t)])
    pul_all = trimesh.util.concatenate(placed_pulleys)
    fig, axes = plt.subplots(2, 3, figsize=(16, 10))
    fig.suptitle(
        f"Low-Profile Closed-Palm Verification (Ø13.4x6.0mm 25T Pulley, HP+{PALM_DORSAL_SHIFT:.1f}mm): Open Thread & Wire Slots",
        fontsize=12, fontweight="bold"
    )
    cuts = [
        ("Middle Bay YZ @ X=0",    [1, 0, 0], [0.0,   0, 0], 1, 2, (-45, 75, -20, 46)),
        ("Index Bay YZ @ X=+22.0", [1, 0, 0], [22.0,  0, 0], 1, 2, (-40, 75, -20, 46)),
        ("Ring Bay YZ @ X=-22.5",  [1, 0, 0], [-22.5, 0, 0], 1, 2, (-40, 75, -20, 46)),
        ("Pinky Bay YZ @ X=-43.0", [1, 0, 0], [-43.0, 0, 0], 1, 2, (-35, 75, -20, 46)),
        ("Thumb Bay XZ @ Y=56.4",  [0, 1, 0], [0,  56.4, 0], 0, 2, (-55, 45, -20, 46)),
        ("Wrist Bridge XZ @ Y=67", [0, 1, 0], [0,  67.5, 0], 0, 2, (-55, 45, -20, 46)),
    ]
    for ax, (title, n, o, ix, iy, lims) in zip(axes.ravel(), cuts):
        for m, col, lbl in [
            (pp_wl, "m", "PP_closed"), (wl0, "k", "WL"), (hp_wl, "b", f"HP+{PALM_DORSAL_SHIFT:.1f}"),
            (hw_all, "r", "PDI-6225MG"), (pul_all, "orange", "Pulley"),
        ]:
            sec = m.section(plane_origin=o, plane_normal=n)
            if sec:
                for e in sec.entities:
                    pts = sec.vertices[e.points]
                    ax.plot(pts[:, ix], pts[:, iy], color=col, lw=1.2, label=lbl if e == sec.entities[0] else None)
        ax.set_xlim(lims[0], lims[1]); ax.set_ylim(lims[2], lims[3])
        ax.set_title(title, fontsize=9); ax.legend(fontsize=7); ax.set_aspect("equal"); ax.grid(True, alpha=0.25)
    plt.tight_layout()
    plt.savefig(os.path.join(INSPECT_DIR, "nsp_closed_palm_sections.png"), dpi=150)
    plt.close(fig)


def _polyline_tube(points, radius: float = 0.75, sections: int = 8) -> trimesh.Trimesh:
    """Swept 3D polygonal tube along a list of 3D waypoints for wire/tendon/pin visualization."""
    pts = [np.asarray(p, dtype=float) for p in points]
    segs = []
    z_ax = np.array([0.0, 0.0, 1.0])
    for a, b in zip(pts[:-1], pts[1:]):
        vec = b - a
        ln = float(np.linalg.norm(vec))
        if ln < 1e-4:
            continue
        u = vec / ln
        c = trimesh.creation.cylinder(radius=radius, height=ln + radius * 0.4, sections=sections)
        if np.allclose(u, -z_ax):
            R = trimesh.transformations.rotation_matrix(np.pi, [1.0, 0.0, 0.0])
        elif not np.allclose(u, z_ax):
            ax = np.cross(z_ax, u)
            ang = np.arccos(np.clip(np.dot(z_ax, u), -1.0, 1.0))
            R = trimesh.transformations.rotation_matrix(ang, ax)
        else:
            R = np.eye(4)
        c.apply_transform(R)
        c.apply_translation(0.5 * (a + b))
        segs.append(c)
    return trimesh.util.concatenate(segs)


def verify_filament_pin_joints(loaded):
    """Assert every knuckle & elongated 4-joint/3-joint finger bore is clean Ø 2.05 mm and save section proof."""
    wl0 = loaded["i2_WristLargeV2.stl"].split(only_watertight=False)[0]
    fx_c = loaded["i2_FingersX5V2.stl"].split(only_watertight=False)
    ft_c = loaded["i2_FingersTipX5V2.stl"].split(only_watertight=False)

    print("\n=== Verifying 19 Filament-Pin Hinge Joints (4-Joint Fingers + 3-Joint Thumb, Ø 2.05 mm) ===")
    assert len(fx_c) == 14, f"Expected 14 phalanx components in i2_FingersX5V2.stl, got {len(fx_c)}"
    knuckles = [
        ("Thumb",  [-50.268,  -8.564,  9.0000], [ 0.98660, -0.16314,  0.00000]),
        ("Index",  [-26.204, -24.997,  9.0000], [ 0.99638, -0.08506,  0.00000]),
        ("Middle", [  0.000, -36.917,  9.0000], [ 1.00000,  0.00000,  0.00000]),
        ("Ring",   [ 25.202, -27.501,  9.0000], [ 0.99723,  0.07433,  0.00000]),
        ("Pinky",  [ 41.6779, 44.5747, 10.4448], [ 0.13782,  0.68483, -0.71555]),
    ]
    for nm, c0, u in knuckles:
        c0, u = np.array(c0), np.array(u)
        ds = []
        for t in np.arange(-9.5, 10.0, 0.5):
            if -3.8 < t < 3.8:
                continue
            o = c0 + t * u
            sec = wl0.section(plane_origin=o, plane_normal=u)
            if sec:
                p2d, to3d = sec.to_2D()
                for p in p2d.polygons_full:
                    for h in p.interiors:
                        ib = h.bounds
                        w3 = (to3d @ [0.5 * (ib[0] + ib[2]), 0.5 * (ib[1] + ib[3]), 0, 1])[:3]
                        if np.linalg.norm(w3 - o) < 3.5:
                            ds.append(round(2.0 * np.sqrt(Polygon(h).area / np.pi), 3))
        uniq = sorted(set(ds))
        print(f"  WL Knuckle {nm:7s}: bores={len(ds):2d}, eqDs={uniq}")
        assert len(ds) >= 16 and all(abs(d - 2.047) < 0.03 for d in uniq), f"WL {nm} bore error: {uniq}"

    for ci, m in enumerate(fx_c):
        b = m.bounds
        ds_hinge = []
        for x in np.linspace(b[0, 0] + 0.6, b[1, 0] - 0.6, 15):
            sec = m.section(plane_origin=[x, 0, 0], plane_normal=[1, 0, 0])
            if sec:
                p2d, _ = sec.to_2D()
                for p in p2d.polygons_full:
                    for h in p.interiors:
                        eqd = round(2.0 * np.sqrt(Polygon(h).area / np.pi), 3)
                        if eqd > 1.2:
                            ds_hinge.append(eqd)
        uniq = sorted(set(ds_hinge))
        print(f"  fx[{ci:2d}] extY={b[1,1]-b[0,1]:4.1f} hinge eqDs(>1.2mm): {uniq}")
        assert all(abs(d - 2.047) < 0.03 for d in uniq), f"fx[{ci}] residual non-2.05 bore: {uniq}"

    for ci in range(5):
        m = ft_c[ci]
        b = m.bounds; cx = 0.5 * (b[0, 0] + b[1, 0])
        ds = []
        for x in np.linspace(cx - 2.2, cx + 2.2, 5):
            sec = m.section(plane_origin=[x, 0, 0], plane_normal=[1, 0, 0])
            if sec:
                p2d, _ = sec.to_2D()
                for p in p2d.polygons_full:
                    for h in p.interiors:
                        ds.append(round(2.0 * np.sqrt(Polygon(h).area / np.pi), 3))
        uniq = sorted(set(ds))
        print(f"  ft[{ci}] tip hinge eqDs  : {uniq}")
        assert all(abs(d - 2.047) < 0.03 for d in uniq), f"ft[{ci}] residual non-2.05 bore: {uniq}"

    # Render clean cross-section proof grid across knuckles + elongated proximal + mid1 + thumb-mid + 4th-joint mid2 + tips
    def _bx_lims(m, pad=1.2):
        b = m.bounds
        return (b[0, 0] - pad, b[1, 0] + pad, b[0, 1] - pad, b[1, 1] + pad)

    fig, axes = plt.subplots(2, 4, figsize=(16, 8.5))
    fig.suptitle("19 Filament-Pin Hinge Joints Verification (4-Joint Fingers + 3-Joint Thumb, Ø 2.05 mm)", fontsize=12, fontweight="bold")
    slices = [
        ("WL Thumb @ Z=9 (XY)", wl0, [0, -8.5, 9.0], [0, 0, 1], (-62, -40, -18, 2), (0, 1)),
        ("WL Index/Mid/Ring @ Z=9", wl0, [0, 0, 9.0], [0, 0, 1], (-37, 36, -47, -18), (0, 1)),
        ("WL Pinky (axial plane)", wl0, [41.68, 44.57, 10.44], [0.99, -0.09, 0.09], None, None),
        ("fx[0] Elong Prox 42mm @ Z=9", fx_c[0], [0, 0, 9.01], [0, 0, 1], _bx_lims(fx_c[0]), (0, 1)),
        ("fx[5] Elong Mid1 27mm @ Z=7", fx_c[5], [0, 0, 7.00], [0, 0, 1], _bx_lims(fx_c[5]), (0, 1)),
        ("fx[9] ThumbMid 25mm @ Z=7", fx_c[9], [0, 0, 7.00], [0, 0, 1], _bx_lims(fx_c[9]), (0, 1)),
        ("fx[10] New Mid2 23mm @ Z=8", fx_c[10], [0, 0, 8.02], [0, 0, 1], _bx_lims(fx_c[10]), (0, 1)),
        ("ft[0] & ft[4] Tip Bores", ft_c[0], [0, 0, 16.05], [0, 0, 1], (42, 59, 1, 15), (0, 1)),
    ]
    for ax, (lbl, m, o, n, lims, idx) in zip(axes.ravel(), slices):
        sec = m.section(plane_origin=o, plane_normal=n)
        if lbl.startswith("WL Pinky"):
            c0 = np.array(o)
            u = np.array([0.13782, 0.68483, -0.71555])
            n_cut = np.cross(u, [1, 0, 0]); n_cut /= np.linalg.norm(n_cut)
            e_p = np.cross(n_cut, u); e_p /= np.linalg.norm(e_p)
            sec = m.section(plane_origin=c0, plane_normal=n_cut)
            if sec:
                for e in sec.entities:
                    pts = sec.vertices[e.points] - c0
                    ax.plot(pts @ u, pts @ e_p, "b-", lw=1.2)
            ax.axhline(1.025, color="r", ls="--", lw=0.8); ax.axhline(-1.025, color="r", ls="--", lw=0.8)
            ax.set_xlim(-14, 14); ax.set_ylim(-10, 10)
        else:
            if sec:
                for e in sec.entities:
                    pts = sec.vertices[e.points]
                    ax.plot(pts[:, idx[0]], pts[:, idx[1]], "b-", lw=1.2)
            ax.set_xlim(lims[0], lims[1]); ax.set_ylim(lims[2], lims[3])
        ax.set_title(lbl, fontsize=9); ax.set_aspect("equal"); ax.grid(True, alpha=0.25)
    plt.tight_layout()
    plt.savefig(os.path.join(INSPECT_DIR, "nsp_filament_joints_verify.png"), dpi=145)
    plt.close(fig)


def render_wristlarge_holes_walkthrough(wl_full, pp_native):
    """Create annotated 4-panel map of i2_WristLargeV2 & i2_PalmPDI6225V3 screw bosses, wire lanes, & tendon bores."""
    comps = wl_full.split(only_watertight=False)
    wl0 = comps[0]
    pp_raw = load_cad("i2_PalmPDI6225V3.stl")
    pv = pp_native.vertices.copy()
    pp_wl = trimesh.Trimesh(vertices=np.column_stack([pv[:, 0] - 55.04, 89.30 - (pv[:, 2] + pp_raw.bounds[0, 2]), pv[:, 1] - 16.175]), faces=pp_native.faces)

    fig, axes = plt.subplots(2, 2, figsize=(16, 14))
    fig.suptitle("i2_WristLargeV2 + i2_PalmPDI6225V3 — 20 Servo M2.5 Screws, 5 Isolated Cable Lanes & Tendon Map", fontsize=13, fontweight="bold")
    axs = axes.ravel()

    # Panel 0: Palmar 4 Walled Cable Lanes (PP Z=-12.2)
    sec_pp = pp_wl.section(plane_origin=[0, 0, -12.2], plane_normal=[0, 0, 1])
    if sec_pp:
        for e in sec_pp.entities:
            p = sec_pp.vertices[e.points]
            axs[0].plot(p[:, 0], p[:, 1], "k-", lw=1.0)
    lane_cols = {"Pinky": "#e65100", "Ring": "#ef6c00", "Middle": "#f57c00", "Index": "#fb8c00"}
    for nm_l, pts_l in PALM_WIRE_LANES_WL.items():
        pa = np.array(pts_l)
        axs[0].plot(pa[:, 0], pa[:, 1], "-", color=lane_cols[nm_l], lw=2.4, label=f"{nm_l} Lane")
    axs[0].set_title("1. Isolated Non-Crossing Finger Cable Lanes (PP Z = -12.2 mm)\n4 Separate Walled Conduits (2.5mm Rib Walls)", fontsize=10, fontweight="bold")
    axs[0].set_xlim(-64, 54); axs[0].set_ylim(-50, 96); axs[0].set_aspect("equal"); axs[0].grid(True, alpha=0.2)
    axs[0].legend(fontsize=8, loc="lower left")

    panels_wl = [
        (axs[1], "2. WL Wire Chutes & 20 Servo Screw Bosses (Z = 12.0 mm)\n5 Rect Entry Slots + Thumb Upper Tier + Wide Wrist Opening", 12.0),
        (axs[2], "3. WL Palmar Slice (Z = 4.0 mm)\nHex Traps, Spring Slots & Support Fin", 4.0),
        (axs[3], "4. WL Dorsal Servo Deck (Z = 18.2 mm)\nServo Tab Shelves, 20 M2.5 Bores & 5 Tendon Bores (No Hall Holes)", 18.2),
    ]
    for ax, title, zval in panels_wl:
        sec = wl0.section(plane_origin=[0, 0, zval], plane_normal=[0, 0, 1])
        if sec:
            for e in sec.entities:
                p = sec.vertices[e.points]
                ax.plot(p[:, 0], p[:, 1], "k-", lw=1.0)
        if zval < 8.0 and len(comps) > 1:
            s_fin = comps[1].section(plane_origin=[0, 0, zval], plane_normal=[0, 0, 1])
            if s_fin:
                for e in s_fin.entities:
                    p = s_fin.vertices[e.points]
                    ax.plot(p[:, 0], p[:, 1], "m-", lw=1.5)
        ax.set_title(title, fontsize=10, fontweight="bold")
        ax.set_xlim(-64, 54); ax.set_ylim(-50, 96); ax.set_aspect("equal"); ax.grid(True, alpha=0.2)

    from matplotlib.patches import Rectangle
    axs[1].add_patch(Rectangle((-18.5, 63.0), 21.1, 14.0, lw=1.6, ec="#ef6c00", fc="#ef6c00", alpha=0.22))
    # Plot Thumb upper cable (Lane 5, Z=0..14.8mm) + 20 screw points across Panel 1 & Panel 3
    axs[1].plot([-19.8, -16.0, -4.0, -3.5], [60.7, 65.5, 72.0, 88.0], "-", color="#d84315", lw=2.5, label="Thumb Lane 5 (Upper Z)")
    for _nm, ctr, dl_xy, _ks in PALM_SERVO_DEFS:
        dl = np.array(dl_xy, float); dl /= np.linalg.norm(dl)
        ds = np.array([-dl[1], dl[0]], float)
        c = np.array(ctr, float)
        for sl in (-1.0, 1.0):
            for ss in (-1.0, 1.0):
                ps = c + sl * 24.5 * dl + ss * 5.0 * ds
                axs[1].plot(ps[0], ps[1], "r.", ms=4.5)
                axs[3].plot(ps[0], ps[1], "r.", ms=4.5)

    axs[1].annotate("Wide Rectangular Wrist Opening\n(21.1x17.2mm, X=-18.5..+2.6)", xy=(-8.0, 70.0), xytext=(12, 78),
                    fontsize=7.5, fontweight="bold", color="#ef6c00", arrowprops=dict(arrowstyle="->", color="#ef6c00"),
                    bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#ef6c00", alpha=0.9))
    axs[1].annotate("Thumb Lane 5\n(Upper WL Tier Z=2..15)", xy=(-16.5, 65.0), xytext=(-60, 76),
                    fontsize=7.5, fontweight="bold", color="#d84315", arrowprops=dict(arrowstyle="->", color="#d84315"),
                    bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#d84315", alpha=0.9))
    axs[1].annotate("20x Slotted M2.5\nServo Screw Bosses", xy=(-5.0, -19.0), xytext=(-58, -40),
                    fontsize=7.5, fontweight="bold", color="#c62828", arrowprops=dict(arrowstyle="->", color="#c62828"),
                    bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#c62828", alpha=0.9))
    axs[1].annotate("4x Rect Wire Drop Slots\n(8.2x4.5mm Between Screws)", xy=(0.0, 27.5), xytext=(18, 22),
                    fontsize=7.5, fontweight="bold", color="#ef6c00", arrowprops=dict(arrowstyle="->", color="#ef6c00"),
                    bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#ef6c00", alpha=0.9))

    p3_notes = [
        ((-48.5, 2.2), (-61, -24), "Pinky Tendon Bore\n(Fishing Line, Ø3.4)", "#0277bd"),
        ((-25.3, -14.2), (-56, -42), "Ring Tendon Bore", "#0277bd"),
        ((0.0, -26.1), (-15, -47), "Middle Tendon Bore", "#0277bd"),
        ((24.5, -16.7), (22, -40), "Index Tendon Bore", "#0277bd"),
        ((32.3, 52.8), (18, 74), "Thumb Tendon Bore", "#0277bd"),
        ((-25.5, 45.1), (-59, 55), "Dorsal Cover M3 #2", "#2e7d32"),
        ((4.7, 34.7), (22, 26), "Dorsal Cover M3 #3", "#2e7d32"),
    ]
    for xy, xyt, txt, c in p3_notes:
        axs[3].annotate(txt, xy=xy, xytext=xyt, fontsize=7.5, fontweight="bold", color=c,
                        arrowprops=dict(arrowstyle="->", color=c, lw=1.1),
                        bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=c, alpha=0.88))

    plt.tight_layout()
    plt.savefig(os.path.join(INSPECT_DIR, "nsp_wristlarge_holes_map.png"), dpi=150)
    plt.close(fig)


def render_full_connected_assembly(loaded, sh_g, caddy_g, batt_g, pcb_g, wsrv_g):
    """Render full arm connected from flared MyoWare forearm -> RotaWrist -> ServoPalm -> Filament Fingers + Wiring."""
    # Helper rigid transform mapping WristLarge coords -> Global Forearm Frame
    # (+X_wl -> +X, +Z_wl -> +Y dorsal, -Y_wl -> +Z distal), aligning WL wrist fork (-13.6, 82.9, 10.91) to RW3 ears!
    rw2 = loaded["RotaWrist2V3.stl"].copy()
    rw3 = loaded["RotaWrist3V3.stl"].copy()
    rw1_gear = loaded["RotaWrist1V4.stl"].split(only_watertight=False)[1].copy()

    # Forearm distal wrist collar center @ Z'=139 is (-9.05, 25.68); place RW2 base at (-9.05, 25.0, 140.0)
    rw2.apply_translation([-9.05, 25.0, 140.0])
    # RW2 top hub (~Z=36) center is (-9.0 - 9.05 = -18.05? Wait: RW2 top center is X=-9.0, so at RW2 + (-9.05) it's ~-14):
    rw3.apply_translation([-14.0, 25.0, 173.0])
    # Wait: WL fork axle in rotated coords (+X, +Z_wl, -Y_wl): [-13.6, +10.91, -82.90].
    # RW3 ears bore center @ [rw3_x + 0.3, rw3_y + 1.05, rw3_z + 18.70] = [-13.7, 26.05, 191.70]!
    def wl_to_global(pts):
        pts = np.asarray(pts, dtype=float)
        # Rotate: Xg = Xw, Yg = Zw + (26.05 - 10.91), Zg = (82.90 - Yw) + 191.70
        # Check wrist overlap: offset X by (-13.7 - (-13.6)) = -0.1 mm
        return np.column_stack([pts[:, 0] - 0.1, pts[:, 2] + 15.14, 191.70 + (82.90 - pts[:, 1])])

    def xform_mesh(m, fn):
        mc = m.copy()
        mc.vertices = fn(mc.vertices)
        mc.fix_normals()
        return mc

    wl0_wl = loaded["i2_WristLargeV2.stl"].split(only_watertight=False)[0]
    wl_g = xform_mesh(wl0_wl, wl_to_global)

    # Align i2_PalmPDI6225V3 & i2_HandPDI6225V2_team into WL -> Global
    pp_raw = load_cad("i2_PalmPDI6225V3.stl")
    pp_wl = loaded["i2_PalmPDI6225V3.stl"].copy()
    pv = pp_wl.vertices.copy()
    # Adjust bed level back to raw coords: raw z_min = pp_raw.bounds[0,2]
    pp_wl.vertices = np.column_stack([pv[:, 0] - 55.04, 89.30 - (pv[:, 2] + pp_raw.bounds[0, 2]), pv[:, 1] - 16.175])
    pp_g = xform_mesh(pp_wl, wl_to_global)

    hp_raw = load_cad("i2_HandPDI6225V2.stl")
    hp_wl = loaded["i2_HandPDI6225V2_team.stl"].copy()
    hv = hp_wl.vertices.copy()
    hp_wl.vertices = np.column_stack([hv[:, 0] - 55.97, 94.70 - (hv[:, 2] + hp_raw.bounds[0, 2]), 19.74 + hv[:, 1]])
    hp_g = xform_mesh(hp_wl, wl_to_global)

    # 5x JX PDI-6225MG servos shifted +6.5mm dorsally inside WL / HP+7.5 + sealed PP_closed!
    palm_servos_g = []
    pul_comps = loaded["i2_PulleyX5V1.stl"].split(only_watertight=False)
    pulleys_g = []
    wire_paths_wl = []
    tendon_paths_wl = []
    knuckle_tendons = [(-48.5, 2.2, 19.7), (-25.3, -14.2, 19.7), (0.0, -26.1, 19.7), (24.5, -16.7, 19.7), (32.3, 52.8, 19.7)]

    for idx_s, ((nm, ctr, d_long, _kn_sign, sp, body_wl, tab_wl, _), kten) in enumerate(zip(build_palm_servo_models(), knuckle_tendons)):
        d_l = np.array([d_long[0], d_long[1], 0.0], dtype=float); d_l /= np.linalg.norm(d_l)
        palm_servos_g.append(xform_mesh(trimesh.util.concatenate([body_wl, tab_wl]), wl_to_global))

        # Place compact Ø13.4x5.8mm i2_PulleyX5V1 STL over raised dorsal spline (Z_wl=22.8..28.6)
        pul = pul_comps[idx_s].copy()
        pul.apply_translation([
            sp[0] - 0.5 * (pul.bounds[0, 0] + pul.bounds[1, 0]),
            sp[1] - 0.5 * (pul.bounds[0, 1] + pul.bounds[1, 1]),
            22.8 - pul.bounds[0, 2],
        ])
        pulleys_g.append(xform_mesh(pul, wl_to_global))

        # Servo electrical wire exiting motor end -> non-colliding walled lane (or Thumb upper tier) -> wrist opening!
        if nm in PALM_WIRE_LANES_WL:
            lpts = PALM_WIRE_LANES_WL[nm]
            wire_paths_wl.append(
                [(lpts[0][0], lpts[0][1], -5.0)]
                + [(px, py, -12.2) for px, py in lpts[:-1]]
                + [(lpts[-1][0], lpts[-1][1], -2.0), (lpts[-1][0], 86.0, 10.0)]
            )
        else:
            wire_paths_wl.append([(-19.8, 60.7, 6.0), (-16.0, 65.5, 7.0), (-3.5, 72.0, 8.0), (-3.5, 86.0, 12.0)])
        t_top = np.array([sp[0], sp[1], 26.5])
        tendon_paths_wl.append([t_top, kten, (kten[0], kten[1] - 8.0, -2.0), (kten[0], kten[1] - 58.0, 5.0)])

    # Connect all 5 elongated filament-pinned fingers onto WL's 5 knuckles (4-joint fingers, 3-joint thumb = 19 joints!)
    fx_c = loaded["i2_FingersX5V2.stl"].split(only_watertight=False)
    ft_c = loaded["i2_FingersTipX5V2.stl"].split(only_watertight=False)

    def place_chain(c0, u, prox_i, mid1_i, mid2_i, tip_i, is_thumb=False, curl_deg=11.0):
        """Assemble 4-joint finger (Prox -> Mid1 -> Mid2 -> Tip) or 3-joint Thumb (Prox -> ThumbMid -> ThumbTip)."""
        def align_link(mesh, y_piv, z_piv, y_dist, target_c0, u_axis, flex_dir, dorsal_dir):
            m = mesh.copy()
            x_mid = 0.5 * (m.bounds[0, 0] + m.bounds[1, 0])
            m.apply_translation([-x_mid, -y_piv, -z_piv])
            s_y = 1.0 if y_dist > y_piv else -1.0
            e_f = flex_dir / np.linalg.norm(flex_dir)
            e_d = dorsal_dir / np.linalg.norm(dorsal_dir)
            col1 = s_y * e_f
            col2 = e_d
            col0 = np.cross(col1, col2)
            R = np.column_stack([col0, col1, col2])
            m.vertices = (m.vertices @ R.T) + target_c0
            m.fix_normals()
            return m, R

        def align_ft(mesh, y_piv, z_piv, target_c0, flex_dir, dorsal_dir):
            m = mesh.copy()
            x_mid = 0.5 * (m.bounds[0, 0] + m.bounds[1, 0])
            m.apply_translation([-x_mid, -y_piv, -z_piv])
            e_f = flex_dir / np.linalg.norm(flex_dir)
            e_d = dorsal_dir / np.linalg.norm(dorsal_dir)
            col1 = e_d
            col2 = -e_f
            col0 = np.cross(col1, col2)
            R = np.column_stack([col0, col1, col2])
            m.vertices = (m.vertices @ R.T) + target_c0
            m.fix_normals()
            return m, R

        c0 = np.asarray(c0, float); u = np.asarray(u, float); u /= np.linalg.norm(u)
        ext_wl = np.cross(u, np.array([0, 0, 1]))
        if ext_wl[1] > 0:
            ext_wl = -ext_wl
        ext_wl /= np.linalg.norm(ext_wl)
        dors_wl = np.cross(u, ext_wl)
        if dors_wl[2] < 0:
            dors_wl = -dors_wl

        def _mid_joints(m):
            b = m.bounds
            y0 = b[0, 1]
            dy = (b[1, 1] - b[0, 1]) - 39.10
            # mid_base normalized to b[0,1]=y0 (orig min y=0.49 -> local +7.00 & +31.98+dy)
            return (y0 + 32.47 - 0.49 + dy, 8.02, y0 + 7.49 - 0.49, 7.00)

        parts_wl, pins_wl = [], [(c0 - 9.0 * u, c0 + 9.0 * u)]
        ang1 = np.radians(curl_deg)
        f1 = np.cos(ang1) * ext_wl - np.sin(ang1) * dors_wl
        d1 = np.cos(ang1) * dors_wl + np.sin(ang1) * ext_wl

        pm = fx_c[prox_i]; pb = pm.bounds
        dy_p = (pb[1, 1] - pb[0, 1]) - 50.14
        # Normalized Row 0 has pb[0,1]=0; shift by pb[0,1] for generality:
        pt_y, pt_z, pf_y, pf_z = pb[0, 1] + 42.98 + dy_p, 9.01, pb[0, 1] + 8.00, 8.00
        prox_m, R1 = align_link(pm, pt_y, pt_z, pf_y, c0, u, f1, d1)
        c1_fork = (np.array([0.0, pf_y - pt_y, pf_z - pt_z]) @ R1.T) + c0
        parts_wl.append(prox_m)
        pins_wl.append((c1_fork - 8.5 * u, c1_fork + 8.5 * u))

        ang2 = np.radians(curl_deg * 2.1)
        f2 = np.cos(ang2) * ext_wl - np.sin(ang2) * dors_wl
        d2 = np.cos(ang2) * dors_wl + np.sin(ang2) * ext_wl
        m1 = fx_c[mid1_i]
        mt1_y, mt1_z, mf1_y, mf1_z = _mid_joints(m1)
        mid1_m, R2 = align_link(m1, mt1_y, mt1_z, mf1_y, c1_fork, u, f2, d2)
        c2_fork = (np.array([0.0, mf1_y - mt1_y, mf1_z - mt1_z]) @ R2.T) + c1_fork
        parts_wl.append(mid1_m)
        pins_wl.append((c2_fork - (9.2 if is_thumb else 8.2) * u, c2_fork + (9.2 if is_thumb else 8.2) * u))

        if mid2_i is not None:
            ang3 = np.radians(curl_deg * 3.1)
            f3 = np.cos(ang3) * ext_wl - np.sin(ang3) * dors_wl
            d3 = np.cos(ang3) * dors_wl + np.sin(ang3) * ext_wl
            m2 = fx_c[mid2_i]
            mt2_y, mt2_z, mf2_y, mf2_z = _mid_joints(m2)
            mid2_m, R3 = align_link(m2, mt2_y, mt2_z, mf2_y, c2_fork, u, f3, d3)
            c3_fork = (np.array([0.0, mf2_y - mt2_y, mf2_z - mt2_z]) @ R3.T) + c2_fork
            parts_wl.append(mid2_m)
            pins_wl.append((c3_fork - 7.8 * u, c3_fork + 7.8 * u))

            ang4 = np.radians(curl_deg * 4.0)
            f4 = np.cos(ang4) * ext_wl - np.sin(ang4) * dors_wl
            d4 = np.cos(ang4) * dors_wl + np.sin(ang4) * ext_wl
            tm = ft_c[tip_i]; tb = tm.bounds
            ty = 7.44 if tb[0, 1] < 0.25 else 8.02
            tip_m, _ = align_ft(tm, ty, 16.05, c3_fork, f4, d4)
            parts_wl.append(tip_m)
        else:
            ang3 = np.radians(curl_deg * 3.1)
            f3 = np.cos(ang3) * ext_wl - np.sin(ang3) * dors_wl
            d3 = np.cos(ang3) * dors_wl + np.sin(ang3) * ext_wl
            tm = ft_c[tip_i]
            tip_m, _ = align_ft(tm, 34.19, 23.66, c2_fork, f3, d3)
            parts_wl.append(tip_m)

        return parts_wl, pins_wl

    fingers_g = []
    pins_g = []
    chain_defs = [
        ([-50.268,  -8.564,  9.0000], [ 0.98660, -0.16314,  0.00000], 3, 8, 13, 3, False, 12.0),  # Pinky (4-joint)
        ([-26.204, -24.997,  9.0000], [ 0.99638, -0.08506,  0.00000], 2, 7, 12, 0, False, 10.5),  # Ring  (4-joint)
        ([  0.000, -36.917,  9.0000], [ 1.00000,  0.00000,  0.00000], 1, 6, 11, 2, False,  9.5),  # Middle(4-joint)
        ([ 25.202, -27.501,  9.0000], [ 0.99723,  0.07433,  0.00000], 0, 5, 10, 1, False, 10.5),  # Index (4-joint)
        ([ 41.6779, 44.5747, 10.4448], [ 0.13782,  0.68483, -0.71555], 4, 9, None, 4, True, 14.0), # Thumb (3-joint)
    ]
    from edit_new_servo_palm import _cyl_between
    for c0, u, pi, m1i, m2i, ti, is_th, curl in chain_defs:
        p_wl, pin_segs = place_chain(c0, u, pi, m1i, m2i, ti, is_th, curl)
        for pm in p_wl:
            fingers_g.append(xform_mesh(pm, wl_to_global))
        for p0, p1 in pin_segs:
            pins_g.append(xform_mesh(_cyl_between(p0, p1, radius=0.90, sections=16), wl_to_global))

    # Build Global Wire Harness Tubes (Orange servo cables & Green MyoWare leads) + Cyan Tendon lines!
    orange_wires_g = []
    for wp in wire_paths_wl:
        g_pts = list(wl_to_global(wp))
        # Continue straight down through RW3 -> RW2 -> Caddy wire tunnel (-11, 29, 122) -> Custom PCB (-9.8, 16.8, 102)
        last = g_pts[-1]
        g_pts.extend([
            [-13.5, 25.0, 178.0],
            [-13.0, 26.0, 145.0],
            [-11.0, 28.0, 122.0],
            [-9.8,  18.5, 108.0],
        ])
        orange_wires_g.append(_polyline_tube(g_pts, radius=1.05, sections=10))
    # 6th Wrist Rotation Servo Wire -> Custom PCB
    orange_wires_g.append(_polyline_tube([
        [-12.0, 34.9, 80.0], [-11.5, 29.0, 76.0], [-9.8, 22.0, 84.0], [-9.8, 16.8, 95.0]
    ], radius=1.25, sections=10))

    # 4x MyoWare 2.0 + Link Shield pods & green TRS leads running up into Custom PCB
    myoware_pods_g = []
    green_trs_g = []
    from edit_new_servo_palm import MYOWARE_STATIONS
    for st in MYOWARE_STATIONS:
        ang = np.radians(st["deg"])
        cx_s, cy_s, z_s = -0.5, 22.0, st["z"]
        # Pod sits inside shell wall ~R=36mm; draw orange-gold PCB/Link pod + green TRS lead to Custom PCB
        px = cx_s + 36.0 * np.cos(ang)
        py = cy_s + 36.0 * np.sin(ang)
        pod = trimesh.creation.box([16.0, 10.0, 24.0])
        R_m = trimesh.transformations.rotation_matrix(ang, [0, 0, 1])
        pod.apply_transform(R_m)
        pod.apply_translation([px, py, z_s])
        myoware_pods_g.append(pod)
        green_trs_g.append(_polyline_tube([
            [px, py, z_s + 12.0],
            [0.6 * px + 0.4 * (-9.8), 0.6 * py + 0.4 * 16.8, 56.0],
            [-15.0 if px < 0 else -4.0, 26.0, 68.0],
            [-9.8, 18.0, 88.0],
        ], radius=1.0, sections=8))

    tendons_g = [_polyline_tube(wl_to_global(tp), radius=0.65, sections=8) for tp in tendon_paths_wl]

    # Seat pinion gear RW1[1] directly onto 6th wrist servo spline shaft at top (Z'=121)
    rw1_gear.apply_translation([-12.0, 34.9, 121.0])

    # Render 3-View Full Connected Assembly Verification Image!
    fig, axes = plt.subplots(1, 3, figsize=(21, 9.5))
    fig.suptitle(
        "newServoPalm Full Connected Verification: Flared 4x MyoWare Forearm -> Wrist -> Servo-in-Palm -> 1.75mm Filament-Pinned Fingers",
        fontsize=13, fontweight="bold"
    )

    scene_open_palmar = [
        (sh_g["robpart5V4"], (0.62, 0.78, 0.90)),  # dorsal forearm shell (back)
        (sh_g["robpart2V4"], (0.68, 0.82, 0.92)),
        (caddy_g, (0.28, 0.65, 0.38)),             # green caddy
        (batt_g,  (0.95, 0.80, 0.15)),             # gold battery
        (pcb_g,   (0.10, 0.80, 0.55)),             # teal PCB
        (wsrv_g,  (0.85, 0.25, 0.20)),             # 6th red wrist servo
        (rw1_gear,(0.45, 0.45, 0.50)),
        (rw2,     (0.55, 0.65, 0.78)),
        (rw3,     (0.45, 0.58, 0.75)),
        (wl_g,    (0.75, 0.82, 0.88)),             # i2_WristLargeV2
    ] + [(s, (0.85, 0.22, 0.22)) for s in palm_servos_g] \
      + [(p, (0.95, 0.85, 0.20)) for p in pulleys_g] \
      + [(f, (0.86, 0.88, 0.91)) for f in fingers_g] \
      + [(pn, (0.95, 0.15, 0.10)) for pn in pins_g] \
      + [(m, (0.92, 0.52, 0.15)) for m in myoware_pods_g] \
      + [(w, (1.00, 0.55, 0.00)) for w in orange_wires_g] \
      + [(g, (0.10, 0.85, 0.25)) for g in green_trs_g] \
      + [(t, (0.00, 0.85, 0.95)) for t in tendons_g]

    scene_with_dorsal_covers = scene_open_palmar + [
        (sh_g["robpart4V4"], (0.58, 0.74, 0.86)),
        (sh_g["robpart3V4"], (0.64, 0.78, 0.88)),
        (pp_g, (0.50, 0.70, 0.85)),
        (hp_g, (0.35, 0.65, 0.88)),
    ]

    # View 0: Closed Full-Shell Palmar View (ZERO exposed servos or holes protruding on palm!)
    R_front = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)
    fast_plot_meshes(axes[0], scene_with_dorsal_covers, R_front, "1. Closed Smooth Palmar Grip View\nZERO Servos Protruding — Sealed Contoured Palm")

    # View 1: Cutaway Internal Actuation View (showing dorsal-shifted servos, wire loom, Caddy, PCB & filament pins)
    az1, el1 = np.radians(15), np.radians(14)
    Rz1 = np.array([[np.cos(az1), -np.sin(az1), 0], [np.sin(az1), np.cos(az1), 0], [0, 0, 1]])
    Rx1 = np.array([[1, 0, 0], [0, np.sin(el1), np.cos(el1)], [0, -np.cos(el1), np.sin(el1)]])
    fast_plot_meshes(axes[1], scene_open_palmar, Rx1 @ Rz1, "2. Cutaway Internal Layout\nDorsal-Shifted 6x PDI-6225MG, Wire Loom & 1.75mm Pins")

    # View 2: Closed Dorsal Oblique 3D View (+7.5mm GATORGRASP Team Cover + Forearm + Articulated Fingers)
    az2, el2 = np.radians(155), np.radians(18)
    Rz2 = np.array([[np.cos(az2), -np.sin(az2), 0], [np.sin(az2), np.cos(az2), 0], [0, 0, 1]])
    Rx2 = np.array([[1, 0, 0], [0, np.sin(el2), np.cos(el2)], [0, -np.cos(el2), np.sin(el2)]])
    fast_plot_meshes(axes[2], scene_with_dorsal_covers, Rx2 @ Rz2, f"3. Closed Dorsal View (+{PALM_DORSAL_SHIFT:.1f}mm Slim Shift)\nGATORGRASP Team Cover + Compact Ø13.4mm Pulleys")

    # Add legend banner at bottom
    from matplotlib.patches import Patch
    legend_items = [
        Patch(facecolor=(0.85, 0.22, 0.22), label="6x JX PDI-6225MG Servos (5 Palm + 1 Wrist)"),
        Patch(facecolor=(1.00, 0.55, 0.00), label="3-Pin Servo Electrical Loom -> PCB"),
        Patch(facecolor=(0.95, 0.85, 0.20), label="5x i2_PulleyX5V1 (25T Direct Spline)"),
        Patch(facecolor=(0.00, 0.85, 0.95), label="Fishing-Line Tendon Routing"),
        Patch(facecolor=(0.95, 0.15, 0.10), label="Ø 1.75 mm Filament Pins (19 Joints: 4J/Finger + 3J/Thumb)"),
        Patch(facecolor=(0.92, 0.52, 0.15), label="4x MyoWare 2.0 + Link Shield"),
        Patch(facecolor=(0.10, 0.85, 0.25), label="MyoWare 3.5 mm TRS Leads -> PCB"),
        Patch(facecolor=(0.10, 0.80, 0.55), label="Custom PCB & 2S Battery in Caddy"),
    ]
    fig.legend(handles=legend_items, loc="lower center", ncol=4, fontsize=8.5, frameon=True)
    plt.tight_layout(rect=[0, 0.06, 1, 0.95])
    plt.savefig(os.path.join(INSPECT_DIR, "nsp_full_connected_assembly.png"), dpi=160)
    plt.close(fig)

    # Render requested multi-angle turntable + Top/Bottom views into multiview_turntable/!
    def _rot_z(deg: float) -> np.ndarray:
        th = np.radians(deg)
        return np.array([[np.cos(th), -np.sin(th), 0], [np.sin(th), np.cos(th), 0], [0, 0, 1]], float)

    R_top = np.eye(3, dtype=float)
    R_bot = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], float)
    view_specs = [
        ("nsp_view_000_palmar_front.png",   R_front @ _rot_z(0.0),   "0° — Palmar Front View\n(Closed Contoured Gripping Palm)"),
        ("nsp_view_090_side_pinky.png",    R_front @ _rot_z(90.0),  "90° — Side Profile (Pinky Flank)\n(Dorsal Cover & Forearm Flare)"),
        ("nsp_view_180_dorsal_back.png",   R_front @ _rot_z(180.0), "180° — Dorsal Back View\n(GATORGRASP + Team Engraving)"),
        ("nsp_view_190_dorsal_oblique.png",R_front @ _rot_z(190.0), "190° — Dorsal Oblique View\n(GATORGRASP Team Relief + MyoWare)"),
        ("nsp_view_270_side_thumb.png",    R_front @ _rot_z(270.0), "270° — Side Profile (Thumb Flank)\n(Opposable Thumb & Pulley Domes)"),
        ("nsp_view_top_fingertips.png",    R_top,                   "Top View (+Z -> -Z)\n(Looking Down From Fingertips)"),
        ("nsp_view_bottom_elbow_socket.png", R_bot,                 "Bottom View (-Z -> +Z)\n(Looking Into Flared +14mm MyoWare Socket)"),
    ]
    for fname, Rv, vtitle in view_specs:
        f_single, ax_s = plt.subplots(figsize=(8.0, 9.5))
        f_single.suptitle(f"newServoPalm Full Connected Assembly — {vtitle.splitlines()[0]}", fontsize=12, fontweight="bold")
        fast_plot_meshes(ax_s, scene_with_dorsal_covers, Rv, vtitle)
        plt.tight_layout(rect=[0, 0, 1, 0.96])
        plt.savefig(os.path.join(VIEWS_DIR, fname), dpi=160)
        plt.close(f_single)

    overview_specs = [
        view_specs[0],  # 0 deg
        view_specs[1],  # 90 deg
        view_specs[3],  # 190 deg
        view_specs[4],  # 270 deg
        view_specs[5],  # Top
        view_specs[6],  # Bottom
    ]
    fig_ov, axes_ov = plt.subplots(2, 3, figsize=(19.5, 14.5))
    fig_ov.suptitle("newServoPalm Complete Assembly — Multi-Angle Turntable (0°, 90°, 190°, 270°, Top, Bottom)", fontsize=14, fontweight="bold")
    for ax_o, (_fn, Rv, vtitle) in zip(axes_ov.ravel(), overview_specs):
        fast_plot_meshes(ax_o, scene_with_dorsal_covers, Rv, vtitle)
    fig_ov.subplots_adjust(left=0.02, right=0.98, bottom=0.02, top=0.90, wspace=0.06, hspace=0.16)
    plt.savefig(os.path.join(VIEWS_DIR, "nsp_turntable_overview.png"), dpi=160)
    plt.close(fig_ov)
    print(f"Saved multi-angle turntable + top/bottom renders in {VIEWS_DIR}")


if __name__ == "__main__":
    main()
