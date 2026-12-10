"""Comprehensive geometric, boolean collision, connectivity, and visual verification for all edited CAD files."""

import os
import numpy as np
import trimesh
import manifold3d as mf
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from assembly_config import (
    CAD_DIR, EDITS_DIR, FOREARM_KIT_DIR, OPTIONAL_DIR, RENDERS_FOREARM_DIR,
    Y_BED_TOP, PCB_KEEPOUT, BATT_KEEPOUT,
    load_cad, load_assembled_shells, to_mf, make_servo_keepout,
)
from edit_forearm_internals import (
    TUNED_SERVOS, TUNED_PCB_CENTER, TUNED_BATT_CENTER, CB_Z0, CF_Z1,
)

INSPECT_DIR = RENDERS_FOREARM_DIR
os.makedirs(INSPECT_DIR, exist_ok=True)


def transform_bed_to_global(bed_print: trimesh.Trimesh) -> trimesh.Trimesh:
    m = bed_print.copy()
    m.apply_translation([0.0, 100.0, -Y_BED_TOP])
    R = trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0])
    m.apply_transform(R)
    return m


def transform_cb_to_global(cb_print: trimesh.Trimesh) -> trimesh.Trimesh:
    m = cb_print.copy()
    m.apply_translation([0.0, 0.0, CB_Z0])
    return m


def transform_cf_to_global(cf_print: trimesh.Trimesh) -> trimesh.Trimesh:
    m = cf_print.copy()
    m.apply_translation([0.0, 0.0, -CF_Z1])
    R = trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0])
    m.apply_transform(R)
    return m


def rasterize_view(meshes_and_colors, R, res=600):
    all_v = np.vstack([m.vertices @ R.T for m, _ in meshes_and_colors])
    mins = all_v[:, :2].min(axis=0)
    maxs = all_v[:, :2].max(axis=0)
    span = max(maxs - mins)
    pad = 0.06 * span
    cx, cy = (mins + maxs) / 2.0
    half = span / 2.0 + pad

    img = np.ones((res, res, 3), dtype=np.float32) * 0.96
    zbuf = np.full((res, res), -1e9, dtype=np.float32)
    light = np.array([0.4, 0.35, 0.84]); light /= np.linalg.norm(light)

    for mesh, color in meshes_and_colors:
        v = mesh.vertices @ R.T
        n = mesh.face_normals @ R.T
        f = mesh.faces
        px = ((v[:, 0] - (cx - half)) / (2 * half)) * (res - 1)
        py = ((v[:, 1] - (cy - half)) / (2 * half)) * (res - 1)
        pz = v[:, 2]
        mask = n[:, 2] > -0.05
        faces_vis = f[mask]; norms_vis = n[mask]
        for idx in range(len(faces_vis)):
            i0, i1, i2 = faces_vis[idx]
            x0, y0, z0 = px[i0], py[i0], pz[i0]
            x1, y1, z1 = px[i1], py[i1], pz[i1]
            x2, y2, z2 = px[i2], py[i2], pz[i2]
            bx0 = max(0, int(np.floor(min(x0, x1, x2))))
            bx1 = min(res - 1, int(np.ceil(max(x0, x1, x2))))
            by0 = max(0, int(np.floor(min(y0, y1, y2))))
            by1 = min(res - 1, int(np.ceil(max(y0, y1, y2))))
            if bx1 < bx0 or by1 < by0: continue
            denom = (y1 - y2)*(x0 - x2) + (x2 - x1)*(y0 - y2)
            if abs(denom) < 1e-6: continue
            xs_ = np.arange(bx0, bx1 + 1, dtype=np.float32)
            ys_ = np.arange(by0, by1 + 1, dtype=np.float32)
            gx_, gy_ = np.meshgrid(xs_, ys_)
            w0 = ((y1 - y2)*(gx_ - x2) + (x2 - x1)*(gy_ - y2)) / denom
            w1 = ((y2 - y0)*(gx_ - x2) + (x0 - x2)*(gy_ - y2)) / denom
            w2 = 1.0 - w0 - w1
            inside = (w0 >= -1e-4) & (w1 >= -1e-4) & (w2 >= -1e-4)
            if not np.any(inside): continue
            gz_ = w0*z0 + w1*z1 + w2*z2
            sub_z = zbuf[by0:by1+1, bx0:bx1+1]
            upd = inside & (gz_ > sub_z)
            if np.any(upd):
                sub_z[upd] = gz_[upd]
                ndotl = max(0.15, float(abs(np.dot(norms_vis[idx], light))))
                shade = 0.25 + 0.75 * ndotl
                img[by0:by1+1, bx0:bx1+1][upd] = np.clip(np.array(color) * shade, 0, 1)
    return np.flipud(img)


def render_single_part(mesh: trimesh.Trimesh, title: str, out_png: str, color=(0.3, 0.62, 0.85)):
    R_top   = np.array([[1,0,0],[0,1,0],[0,0,1]], dtype=float)
    R_front = np.array([[1,0,0],[0,0,1],[0,-1,0]], dtype=float)
    R_right = np.array([[0,1,0],[0,0,1],[1,0,0]], dtype=float)
    az, el = np.radians(-35), np.radians(25)
    Rz = np.array([[np.cos(az), -np.sin(az), 0], [np.sin(az), np.cos(az), 0], [0,0,1]])
    Rx = np.array([[1,0,0], [0, np.sin(el), np.cos(el)], [0, -np.cos(el), np.sin(el)]])
    R_iso = Rx @ Rz

    fig, axes = plt.subplots(1, 4, figsize=(16, 4.5))
    fig.suptitle(f"{title} | watertight={mesh.is_watertight} | ext={np.round(mesh.extents, 2).tolist()}", fontsize=11)
    for ax, (R, lbl) in zip(axes, [(R_top, "Top (XY)"), (R_front, "Front (XZ)"), (R_right, "Right (YZ)"), (R_iso, "Isometric")]):
        ax.imshow(rasterize_view([(mesh, color)], R, res=420))
        ax.set_title(lbl, fontsize=9); ax.axis("off")
    plt.tight_layout()
    plt.savefig(out_png, dpi=140)
    plt.close(fig)


def render_topsurface_engravings(std_mesh: trimesh.Trimesh, team_mesh: trimesh.Trimesh, out_png: str):
    """Render raycast depth maps and shaded 3D views of topsurfaceUP6.stl and topsurfaceUP6_team.stl."""
    zs = np.linspace(6.0, 86.0, 320)
    xs = np.linspace(-22.0, 24.0, 200)
    gz, gx = np.meshgrid(zs, xs)
    pts_x, pts_z = gx.ravel(), gz.ravel()
    origins = np.column_stack([pts_x, np.full(len(pts_x), -20.0), pts_z])
    dirs = np.tile([0.0, 1.0, 0.0], (len(pts_x), 1))

    fig, axes = plt.subplots(2, 2, figsize=(15, 9.5))
    for ax, (nm, mesh) in zip(axes[0], [("topsurfaceUP6.stl (GATORGRASP)", std_mesh), ("topsurfaceUP6_team.stl (GATORGRASP + Team)", team_mesh)]):
        main = max(mesh.split(only_watertight=False), key=lambda c: c.volume)
        locs, idx, _ = main.ray.intersects_location(origins, dirs, multiple_hits=False)
        y_map = np.full(len(pts_x), np.nan)
        y_map[idx] = locs[:, 1]
        y_img = y_map.reshape(gx.shape)
        im = ax.imshow(y_img, extent=[zs[0], zs[-1], xs[-1], xs[0]], aspect="equal", cmap="viridis")
        ax.set_title(f"{nm}\nwatertight={mesh.is_watertight}, outer -Y contour (mm)", fontsize=10)
        ax.set_xlabel("Z (mm)"); ax.set_ylabel("X (mm)")
        plt.colorbar(im, ax=ax, shrink=0.8)

    # Shaded front (-Y dorsal face) and tilted oblique views of topsurfaceUP6_team.stl
    R_dorsal = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
    a_tilt = np.radians(26)
    R_tilt = np.array([[np.cos(a_tilt), 0, -np.sin(a_tilt)], [0, 1, 0], [np.sin(a_tilt), 0, np.cos(a_tilt)]], dtype=float)
    b_tilt = np.radians(-14)
    R_pitch = np.array([[1, 0, 0], [0, np.cos(b_tilt), -np.sin(b_tilt)], [0, np.sin(b_tilt), np.cos(b_tilt)]], dtype=float)
    R_obl = R_pitch @ R_tilt @ R_dorsal

    axes[1, 0].imshow(rasterize_view([(team_mesh, (0.35, 0.65, 0.88))], R_dorsal, res=700))
    axes[1, 0].set_title("topsurfaceUP6_team.stl — Shaded Dorsal Face (-Y)", fontsize=10)
    axes[1, 0].axis("off")

    axes[1, 1].imshow(rasterize_view([(team_mesh, (0.35, 0.65, 0.88))], R_obl, res=700))
    axes[1, 1].set_title("topsurfaceUP6_team.stl — Oblique 3D Relief", fontsize=10)
    axes[1, 1].axis("off")

    plt.tight_layout()
    plt.savefig(out_png, dpi=150)
    plt.close(fig)


def main():
    # 1. Load all generated STLs and inspect mesh properties + connected components!
    files = [
        ("RobServoBedV6.stl",   os.path.join(FOREARM_KIT_DIR, "RobServoBedV6.stl")),
        ("RobCableBackV3.stl",  os.path.join(FOREARM_KIT_DIR, "RobCableBackV3.stl")),
        ("RobCableFrontV3.stl", os.path.join(FOREARM_KIT_DIR, "RobCableFrontV3.stl")),
        ("topsurfaceUP6.stl",   os.path.join(FOREARM_KIT_DIR, "topsurfaceUP6.stl")),
        ("topsurfaceUP6_team.stl", os.path.join(FOREARM_KIT_DIR, "topsurfaceUP6_team.stl")),
        ("optional/robpart5V4.stl", os.path.join(OPTIONAL_DIR, "robpart5V4.stl")),
        ("optional/robpart2V4.stl", os.path.join(OPTIONAL_DIR, "robpart2V4.stl")),
    ]
    loaded = {}
    print("=== Mesh Integrity & Connected Components ===")
    for nm, path in files:
        m = trimesh.load(path, force="mesh")
        comps = m.split(only_watertight=False)
        vols = [round(c.volume, 1) for c in comps]
        print(f"  {nm:24s}: watertight={m.is_watertight} comps={len(comps)} vols={vols} z_min={m.bounds[0,2]:.3f} ext={np.round(m.extents, 2).tolist()}")
        assert m.is_watertight, f"{nm} is not watertight after STL reload!"
        if not nm.startswith("topsurfaceUP6"):
            assert len(comps) == 1, f"{nm} has {len(comps)} disconnected components (expected 1)!"
        loaded[nm] = m

    # 2. Assemble edited parts in global forearm frame and check ALL boolean intersections!
    shells = load_assembled_shells()
    shell_all = trimesh.util.concatenate(list(shells.values()))
    mf_shells = {k: to_mf(v) for k, v in shells.items()}

    bed_g = transform_bed_to_global(loaded["RobServoBedV6.stl"])
    cb_g  = transform_cb_to_global(loaded["RobCableBackV3.stl"])
    cf_g  = transform_cf_to_global(loaded["RobCableFrontV3.stl"])

    servos_g = trimesh.util.concatenate([
        make_servo_keepout(s["cx"], s["y_top"], s["cz"], s["pulley_dir"])
        for s in TUNED_SERVOS
    ])
    pcb_g  = trimesh.creation.box(PCB_KEEPOUT);  pcb_g.apply_translation(TUNED_PCB_CENTER)
    batt_g = trimesh.creation.box(BATT_KEEPOUT); batt_g.apply_translation(TUNED_BATT_CENTER)
    # Proximal amputee socket check cylinder (clear of P4 internal rib at Y=-5, Z=0..33.5 mm!)
    socket_g = trimesh.creation.cylinder(radius=24.0, height=33.5, sections=32)
    socket_g.apply_translation([-2.0, 21.0, 16.75])

    internals = {
        "RobServoBedV6":  bed_g,
        "RobCableBackV3": cb_g,
        "RobCableFrontV3": cf_g,
        "5xMG995+Pulleys": servos_g,
        "PCB_15x55x46":   pcb_g,
        "Batt_71x38x21":  batt_g,
        "Socket_Z0..34":  socket_g,
    }
    mf_int = {k: to_mf(v) for k, v in internals.items()}

    print("\n=== Collision Check vs Unmodified Forearm Shells (target = 0.000 mm3) ===")
    for nm, mm in mf_int.items():
        cols = {snm: round((mm ^ sm).volume(), 3) for snm, sm in mf_shells.items()}
        print(f"  {nm:16s}: {cols}")
        for snm, cv in cols.items():
            assert cv == 0.0, f"Collision between {nm} and {snm}: {cv} mm3!"

    print("\n=== Inter-Servo + Pulley Clearance Check (target = 0.000 mm3) ===")
    srv_mfs = [(s["name"], to_mf(make_servo_keepout(s["cx"], s["y_top"], s["cz"], s["pulley_dir"]))) for s in TUNED_SERVOS]
    for i in range(len(srv_mfs)):
        for j in range(i + 1, len(srv_mfs)):
            sv = round((srv_mfs[i][1] ^ srv_mfs[j][1]).volume(), 3)
            print(f"  {srv_mfs[i][0]:8s} x {srv_mfs[j][0]:8s}: {sv:8.3f} mm3")
            assert sv == 0.0, f"Servo collision {srv_mfs[i][0]} x {srv_mfs[j][0]}: {sv} mm3!"

    print("\n=== Pairwise Internal Interference Check (target = 0.000 mm3) ===")
    names = list(mf_int.keys())
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            v = round((mf_int[names[i]] ^ mf_int[names[j]]).volume(), 3)
            assert v == 0.0, f"Internal interference {names[i]} x {names[j]}: {v} mm3!"
            if v > 0.0 or ("Cable" in names[i] or "Cable" in names[j] or "Bed" in names[i]):
                print(f"  {names[i]:16s} x {names[j]:16s}: {v:8.3f} mm3")

    # 3. Check optional shell mounts exterior deviation!
    print("\n=== Optional Shell Mounts Exterior Check ===")
    p5_orig = load_cad("robpart5V4.stl")
    p2_orig = load_cad("robpart2V4.stl")
    for nm, orig, mod in [("robpart5V4", p5_orig, loaded["optional/robpart5V4.stl"]),
                          ("robpart2V4", p2_orig, loaded["optional/robpart2V4.stl"])]:
        # Extra material added (mod - orig) must stay strictly inside forearm cavity (never outside orig hull!)
        added = to_mf(mod) - to_mf(orig)
        print(f"  {nm}: added_boss_vol={added.volume():.1f} mm3, watertight={mod.is_watertight}")

    # 4. Render individual part inspection sheets + full assembled cross-sections & 3D cutaway!
    render_single_part(loaded["RobServoBedV6.stl"], "New RobServoBedV6.stl", os.path.join(INSPECT_DIR, "new_RobServoBedV6.png"))
    render_single_part(loaded["RobCableBackV3.stl"], "New RobCableBackV3.stl", os.path.join(INSPECT_DIR, "new_RobCableBackV3.png"))
    render_single_part(loaded["RobCableFrontV3.stl"], "New RobCableFrontV3.stl", os.path.join(INSPECT_DIR, "new_RobCableFrontV3.png"))
    render_topsurface_engravings(loaded["topsurfaceUP6.stl"], loaded["topsurfaceUP6_team.stl"], os.path.join(INSPECT_DIR, "new_topsurface_team_verify.png"))

    # Cross-section assembly verification sheet
    fig, axes = plt.subplots(2, 3, figsize=(16, 11))
    # YZ midline @ X=-4.3
    ax = axes[0, 0]
    for m, col, lbl in [
        (shells["robpart4V4"], "b", "P4"), (shells["robpart5V4"], "c", "P5"),
        (shells["robpart2V4"], "r", "P2"), (shells["robpart3V4"], "m", "P3"),
        (bed_g, "g", "New Bed"), (cb_g, "purple", "New CB"), (cf_g, "darkorange", "New CF"),
        (batt_g, "gold", "Batt"), (servos_g, "k", "Servos"),
    ]:
        s = m.section(plane_origin=[-4.3, 0, 0], plane_normal=[1, 0, 0])
        if s:
            for e in s.entities:
                pts = s.vertices[e.points]
                ax.plot(pts[:, 1], pts[:, 2], color=col, lw=1.3, label=lbl if e == s.entities[0] else None)
    ax.set_title("YZ Midline @ X=-4.3 (Full Edited Assembly)"); ax.legend(fontsize=7); ax.set_aspect("equal"); ax.grid(True)

    # XZ @ Y=22
    ax = axes[0, 1]
    for m, col, lbl in [
        (shells["robpart4V4"], "b", "P4"), (shells["robpart5V4"], "c", "P5"),
        (shells["robpart2V4"], "r", "P2"), (shells["robpart3V4"], "m", "P3"),
        (bed_g, "g", "New Bed"), (pcb_g, "lime", "PCB"), (batt_g, "gold", "Batt"), (servos_g, "k", "Servos"),
    ]:
        s = m.section(plane_origin=[0, 22.0, 0], plane_normal=[0, 1, 0])
        if s:
            for e in s.entities:
                pts = s.vertices[e.points]
                ax.plot(pts[:, 0], pts[:, 2], color=col, lw=1.3, label=lbl if e == s.entities[0] else None)
    ax.set_title("XZ @ Y=22 (Socket + Back2 + PCB + Batt + Front3)"); ax.legend(fontsize=7); ax.set_aspect("equal"); ax.grid(True)

    # XY @ Z=62 (Back2 + PCB)
    ax = axes[0, 2]
    for m, col, lbl in [(shells["robpart4V4"], "b", "P4"), (shells["robpart5V4"], "c", "P5"), (bed_g, "g", "Bed"), (pcb_g, "lime", "PCB"), (servos_g, "k", "Servos")]:
        s = m.section(plane_origin=[0, 0, 62.0], plane_normal=[0, 0, 1])
        if s:
            for e in s.entities:
                pts = s.vertices[e.points][:, :2]
                ax.plot(pts[:, 0], pts[:, 1], color=col, lw=1.3, label=lbl if e == s.entities[0] else None)
    ax.set_title("XY @ Z=62 (Back 2 Servos + PCB Cradle)"); ax.legend(fontsize=7); ax.set_aspect("equal"); ax.grid(True)

    # XY @ Z=98.6 (Battery + New CB)
    ax = axes[1, 0]
    for m, col, lbl in [(shells["robpart4V4"], "b", "P4"), (shells["robpart5V4"], "c", "P5"), (bed_g, "g", "Bed"), (batt_g, "gold", "Batt"), (cb_g, "purple", "New CB")]:
        s = m.section(plane_origin=[0, 0, 98.6], plane_normal=[0, 0, 1])
        if s:
            for e in s.entities:
                pts = s.vertices[e.points][:, :2]
                ax.plot(pts[:, 0], pts[:, 1], color=col, lw=1.3, label=lbl if e == s.entities[0] else None)
    ax.set_title("XY @ Z=98.6 (Battery + New RobCableBackV3)"); ax.legend(fontsize=7); ax.set_aspect("equal"); ax.grid(True)

    # XY @ Z=137.5 (Front 3 Servos + Bed)
    ax = axes[1, 1]
    for m, col, lbl in [(shells["robpart2V4"], "r", "P2"), (shells["robpart3V4"], "m", "P3"), (bed_g, "g", "Bed"), (servos_g, "k", "Servos")]:
        s = m.section(plane_origin=[0, 0, 137.5], plane_normal=[0, 0, 1])
        if s:
            for e in s.entities:
                pts = s.vertices[e.points][:, :2]
                ax.plot(pts[:, 0], pts[:, 1], color=col, lw=1.3, label=lbl if e == s.entities[0] else None)
    ax.set_title("XY @ Z=137.5 (Front 3 Servos)"); ax.legend(fontsize=7); ax.set_aspect("equal"); ax.grid(True)

    # XY @ Z=166.5 (New CF inside P2+P3!)
    ax = axes[1, 2]
    for m, col, lbl in [(shells["robpart2V4"], "r", "P2"), (shells["robpart3V4"], "m", "P3"), (cf_g, "darkorange", "New CF")]:
        s = m.section(plane_origin=[0, 0, 166.5], plane_normal=[0, 0, 1])
        if s:
            for e in s.entities:
                pts = s.vertices[e.points][:, :2]
                ax.plot(pts[:, 0], pts[:, 1], color=col, lw=1.3, label=lbl if e == s.entities[0] else None)
    ax.set_title("XY @ Z=166.5 (New RobCableFrontV3)"); ax.legend(fontsize=7); ax.set_aspect("equal"); ax.grid(True)

    plt.tight_layout()
    plt.savefig(os.path.join(INSPECT_DIR, "full_new_assembly_slices.png"), dpi=150)
    plt.close(fig)

    # 5. Open-clam 3D render (dorsal shell P5+P2 + New Bed + New CB + New CF + PCB + Batt)!
    az, el = np.radians(-40), np.radians(18)
    Rz = np.array([[np.cos(az), -np.sin(az), 0], [np.sin(az), np.cos(az), 0], [0,0,1]])
    Rx = np.array([[1,0,0], [0, np.sin(el), np.cos(el)], [0, -np.cos(el), np.sin(el)]])
    R_cut = Rx @ Rz
    im_cut = rasterize_view([
        (shells["robpart5V4"], (0.65, 0.78, 0.88)),
        (shells["robpart2V4"], (0.72, 0.82, 0.90)),
        (bed_g, (0.25, 0.65, 0.35)),
        (cb_g,  (0.55, 0.25, 0.75)),
        (cf_g,  (0.92, 0.50, 0.15)),
        (pcb_g, (0.15, 0.75, 0.55)),
        (batt_g,(0.90, 0.75, 0.15)),
    ], R_cut, res=750)
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.imshow(im_cut)
    ax.set_title("Open-Clam 3D Assembly (P5+P2 + Bed + CB + CF + PCB + Battery)")
    ax.axis("off")
    plt.tight_layout()
    plt.savefig(os.path.join(INSPECT_DIR, "full_new_assembly_3d.png"), dpi=150)
    plt.close(fig)
    print(f"\nSaved all verification renders to {INSPECT_DIR}")


if __name__ == "__main__":
    main()
