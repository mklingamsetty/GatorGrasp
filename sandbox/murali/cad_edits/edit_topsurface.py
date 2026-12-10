"""Replace the ingrained 'INMOOV' text on topsurfaceUP6.stl with 'GATORGRASP'."""

import os
import re
import xml.etree.ElementTree as ET
import numpy as np
import trimesh
import manifold3d as mf
from fontTools.ttLib import TTFont
from fontTools.pens.recordingPen import DecomposingRecordingPen
from scipy.interpolate import RBFInterpolator
from shapely.affinity import scale as sh_scale, translate as sh_translate
from shapely.geometry import Polygon
from shapely.ops import unary_union

from assembly_config import CAD_DIR, EDITS_DIR, FOREARM_KIT_DIR, load_cad, to_mf, from_mf

ASSETS_DIR = os.path.join(EDITS_DIR, "assets")
UF_MONOGRAM_SVG = os.path.join(ASSETS_DIR, "uf_monogram.svg")
UF_GATOR_SVG = os.path.join(ASSETS_DIR, "uf_gator_head.svg")

FONT_PATH = r"C:\Windows\Fonts\segoeuib.ttf"
TEAM_FONT_PATH = r"C:\Windows\Fonts\seguibl.ttf"
TEXT_STR = "GATORGRASP"
TEAM_NAMES = [
    "Murali Lingamsetty",
    "Chase Lucian",
    "Cher Huang",
    "Trevor Turnquist",
    "Benjamin Smith",
]

# Bounding box of original INMOOV engraving in topsurfaceUP6 native frame:
FILL_X0, FILL_X1 = -12.6, 1.8
FILL_Z0, FILL_Z1 = 12.2, 73.6


def sample_clean_outer_surface(
    top_mesh: trimesh.Trimesh,
    x_bounds=(-16.0, 4.5),
    z_bounds=(9.0, 77.0),
    grid_shape=(42, 105),
    require_thick: float = 0.0,
):
    """Raycast -Y outer skin around INMOOV (and optionally full dorsal plate) and fit a smooth RBF surface."""
    xs = np.linspace(x_bounds[0], x_bounds[1], grid_shape[0])
    zs = np.linspace(z_bounds[0], z_bounds[1], grid_shape[1])
    gx, gz = np.meshgrid(xs, zs, indexing="ij")
    pts_xz = np.column_stack([gx.ravel(), gz.ravel()])

    in_fill = (
        (pts_xz[:, 0] >= FILL_X0) & (pts_xz[:, 0] <= FILL_X1) &
        (pts_xz[:, 1] >= FILL_Z0) & (pts_xz[:, 1] <= FILL_Z1)
    )
    in_hole = (
        ((pts_xz[:, 0] < -14.0) & (pts_xz[:, 1] > 21.0) & (pts_xz[:, 1] < 32.0)) |
        (np.hypot(pts_xz[:, 0] - (-18.5), pts_xz[:, 1] - 26.0) < 4.5) |
        (np.hypot(pts_xz[:, 0] - (-21.5), pts_xz[:, 1] - 94.5) < 4.5) |
        (np.hypot(pts_xz[:, 0] - 22.5, pts_xz[:, 1] - 29.0) < 4.5)
    )
    in_slot = (pts_xz[:, 0] > 2.2) & (pts_xz[:, 1] > 69.0) if require_thick <= 0.0 else np.zeros(len(pts_xz), dtype=bool)
    clean_mask = (~in_fill) & (~in_hole) & (~in_slot)
    sample_xz = pts_xz[clean_mask]

    ray_mesh = max(top_mesh.split(only_watertight=False), key=lambda c: c.volume) if require_thick > 0.0 else top_mesh
    origins = np.column_stack([sample_xz[:, 0], np.full(len(sample_xz), -20.0), sample_xz[:, 1]])
    dirs = np.tile([0.0, 1.0, 0.0], (len(sample_xz), 1))
    locs, _, _ = ray_mesh.ray.intersects_location(origins, dirs, multiple_hits=False)

    if require_thick > 0.0:
        orig_b = np.column_stack([locs[:, 0], np.full(len(locs), 30.0), locs[:, 2]])
        dirs_b = np.tile([0.0, -1.0, 0.0], (len(locs), 1))
        locs_b, idx_b, _ = ray_mesh.ray.intersects_location(orig_b, dirs_b, multiple_hits=False)
        thick = np.zeros(len(locs))
        thick[idx_b] = locs_b[:, 1] - locs[idx_b, 1]
        locs = locs[thick >= require_thick]

    # First-pass smooth surface from border, then add clean un-engraved interior islands
    rbf1 = RBFInterpolator(locs[:, [0, 2]], locs[:, 1], kernel="thin_plate_spline", smoothing=1.5, neighbors=64)

    in_pts = pts_xz[in_fill][::2]
    orig_in = np.column_stack([in_pts[:, 0], np.full(len(in_pts), -20.0), in_pts[:, 1]])
    dirs_in = np.tile([0.0, 1.0, 0.0], (len(in_pts), 1))
    locs_in, _, _ = top_mesh.ray.intersects_location(orig_in, dirs_in, multiple_hits=False)
    pred_in = rbf1(locs_in[:, [0, 2]])
    keep_in = np.abs(locs_in[:, 1] - pred_in) < 0.18

    all_xz = np.vstack([locs[:, [0, 2]], locs_in[keep_in][:, [0, 2]]])
    all_y = np.concatenate([locs[:, 1], locs_in[keep_in][:, 1]])
    # Subsample if > 1500 pts for instant evaluation
    if len(all_xz) > 1500:
        idx = np.linspace(0, len(all_xz) - 1, 1500, dtype=int)
        all_xz, all_y = all_xz[idx], all_y[idx]
    smoothing = 0.05 if require_thick > 0.0 else 0.8
    rbf_final = RBFInterpolator(all_xz, all_y, kernel="thin_plate_spline", smoothing=smoothing, neighbors=64)
    return rbf_final


def build_smooth_fill_patch(rbf_surf) -> trimesh.Trimesh:
    """Create a watertight curved solid block matching the outer surface over INMOOV."""
    nx, nz = 45, 160
    xs = np.linspace(FILL_X0, FILL_X1, nx)
    zs = np.linspace(FILL_Z0, FILL_Z1, nz)
    gx, gz = np.meshgrid(xs, zs, indexing="ij")
    xz = np.column_stack([gx.ravel(), gz.ravel()])
    y_front = rbf_surf(xz).reshape(nx, nz)
    # Extrude +4.0 mm into the 9.2 mm solid shell so it merges cleanly inside
    y_back = y_front + 4.0

    # Build top (front -Y) and bottom (back +Y) grid vertices + closed side skirt
    v_front = np.column_stack([gx.ravel(), y_front.ravel(), gz.ravel()])
    v_back = np.column_stack([gx.ravel(), y_back.ravel(), gz.ravel()])
    verts = np.vstack([v_front, v_back])
    n_grid = nx * nz
    faces = []

    def idx(i, j):
        return i * nz + j

    # Front (-Y normal) & Back (+Y normal)
    for i in range(nx - 1):
        for j in range(nz - 1):
            a, b, c, d = idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1)
            # Front (-Y): (a, c, b) and (a, d, c)? Wait: dx=(1,0,0), dz=(0,0,1), dx x dz = (0,-1,0)!
            faces.append([a, b, c])
            faces.append([a, c, d])
            # Back (+Y): reverse winding
            A, B, C, D = a + n_grid, b + n_grid, c + n_grid, d + n_grid
            faces.append([A, C, B])
            faces.append([A, D, C])

    # Boundary skirts
    # i = 0 (-X) and i = nx-1 (+X)
    for j in range(nz - 1):
        # i = 0
        a, d = idx(0, j), idx(0, j + 1)
        A, D = a + n_grid, d + n_grid
        faces.append([a, d, D])
        faces.append([a, D, A])
        # i = nx-1
        b, c = idx(nx - 1, j), idx(nx - 1, j + 1)
        B, C = b + n_grid, c + n_grid
        faces.append([b, C, c])
        faces.append([b, B, C])

    # j = 0 (-Z) and j = nz-1 (+Z)
    for i in range(nx - 1):
        a, b = idx(i, 0), idx(i + 1, 0)
        A, B = a + n_grid, b + n_grid
        faces.append([a, B, b])
        faces.append([a, A, B])
        d, c = idx(i, nz - 1), idx(i + 1, nz - 1)
        D, C = d + n_grid, c + n_grid
        faces.append([d, c, C])
        faces.append([d, C, D])

    patch = trimesh.Trimesh(vertices=verts, faces=np.array(faces, dtype=np.int64), process=True)
    patch.fix_normals()
    assert patch.is_watertight, "Fill patch must be watertight!"
    return patch


def _eval_quad_bezier(p0, p1, p2, n=8):
    t = np.linspace(0, 1, n)[:, None]
    return (1 - t) ** 2 * p0 + 2 * (1 - t) * t * p1 + t ** 2 * p2


def _eval_cubic_bezier(p0, p1, p2, p3, n=10):
    t = np.linspace(0, 1, n)[:, None]
    return (1 - t) ** 3 * p0 + 3 * (1 - t) ** 2 * t * p1 + 3 * (1 - t) * t ** 2 * p2 + t ** 3 * p3


def text_to_polygons(text: str, font_path: str, letter_spacing_scale: float = 1.06):
    """Extract clean 2D Shapely polygons (including holes) for a string."""
    font = TTFont(font_path)
    glyph_set = font.getGlyphSet()
    cmap = font.getBestCmap()
    hmtx = font["hmtx"]
    upm = font["head"].unitsPerEm

    cursor_x = 0.0
    all_polys = []

    for ch in text:
        gname = cmap[ord(ch)]
        pen = DecomposingRecordingPen(glyph_set)
        glyph_set[gname].draw(pen)

        contours = []
        cur = []
        cur_pt = None
        for op, args in pen.value:
            if op == "moveTo":
                if cur:
                    contours.append(np.array(cur))
                cur = [np.array(args[0], dtype=float)]
                cur_pt = cur[-1]
            elif op == "lineTo":
                pt = np.array(args[0], dtype=float)
                cur.append(pt)
                cur_pt = pt
            elif op == "qCurveTo":
                # TrueType quadratic spline with possible implied on-curve midpoints
                pts = [np.array(a, dtype=float) for a in args]
                for i in range(len(pts) - 1):
                    ctrl = pts[i]
                    if i < len(pts) - 2:
                        nxt = 0.5 * (pts[i] + pts[i + 1])
                    else:
                        nxt = pts[-1]
                    seg = _eval_quad_bezier(cur_pt, ctrl, nxt, n=8)
                    cur.extend(seg[1:])
                    cur_pt = nxt
            elif op == "curveTo":
                p1, p2, p3 = [np.array(a, dtype=float) for a in args]
                seg = _eval_cubic_bezier(cur_pt, p1, p2, p3, n=10)
                cur.extend(seg[1:])
                cur_pt = p3
            elif op in ("closePath", "endPath"):
                if cur:
                    contours.append(np.array(cur))
                    cur = []
        if cur:
            contours.append(np.array(cur))

        # Convert contours to Shapely polygons with parity XOR (even-odd / winding handles holes!)
        char_polys = []
        for c in contours:
            if len(c) >= 3:
                p = Polygon((c + np.array([cursor_x, 0.0])) / upm).buffer(0)
                if p.is_valid and p.area > 1e-6:
                    char_polys.append(p)
        if char_polys:
            # Sort outer contours largest-first and XOR interior holes
            char_polys.sort(key=lambda g: -g.area)
            combined = char_polys[0]
            for g in char_polys[1:]:
                combined = combined.symmetric_difference(g)
            all_polys.append(combined)

        adv, _ = hmtx[gname]
        cursor_x += adv * letter_spacing_scale

    return unary_union(all_polys)


def _warp_poly_to_cutters(poly_2d, rbf_surf, uv_to_xz, depth: float, max_edge: float = 0.55) -> list:
    """Extrude 2D glyph polygons into watertight conformal cutters along rbf_surf."""
    geoms = list(poly_2d.geoms) if poly_2d.geom_type == "MultiPolygon" else [poly_2d]
    cutters = []
    for g in geoms:
        ext_flat = trimesh.creation.extrude_polygon(g, height=1.0)
        v_flat = ext_flat.vertices.copy()
        xz = uv_to_xz(v_flat[:, :2])
        v_mapped = np.column_stack([xz[:, 0], v_flat[:, 2], xz[:, 1]])  # Y_temp in [0, 1]
        m = trimesh.Trimesh(vertices=v_mapped, faces=ext_flat.faces, process=True)
        v_sub, f_sub = trimesh.remesh.subdivide_to_size(m.vertices, m.faces, max_edge=max_edge)
        y_surf = rbf_surf(v_sub[:, [0, 2]])
        t = v_sub[:, 1]
        y_warped = (y_surf - 1.2) * (1.0 - t) + (y_surf + depth) * t
        v_final = np.column_stack([v_sub[:, 0], y_warped, v_sub[:, 2]])
        cmesh = trimesh.Trimesh(vertices=v_final, faces=f_sub, process=True)
        cmesh.fix_normals()
        cutters.append(cmesh)
    return cutters


def _parse_svg_transform(s: str) -> np.ndarray:
    """Parse chained SVG transform attributes into a 3x3 homogeneous affine matrix."""
    M = np.eye(3, dtype=float)
    if not s:
        return M
    for fn, args_s in re.findall(r"(matrix|translate|scale|rotate)\s*\(([^)]*)\)", s):
        vals = [float(x) for x in re.findall(r"[-+]?(?:\d*\.\d+|\d+)(?:[eE][-+]?\d+)?", args_s)]
        T = np.eye(3, dtype=float)
        if fn == "matrix" and len(vals) == 6:
            a, b, c, d, e, f = vals
            T = np.array([[a, c, e], [b, d, f], [0.0, 0.0, 1.0]], float)
        elif fn == "translate":
            T[0, 2] = vals[0]
            T[1, 2] = vals[1] if len(vals) > 1 else 0.0
        elif fn == "scale":
            T[0, 0] = vals[0]
            T[1, 1] = vals[1] if len(vals) > 1 else vals[0]
        elif fn == "rotate":
            th = np.radians(vals[0])
            c, sn = np.cos(th), np.sin(th)
            T[:2, :2] = [[c, -sn], [sn, c]]
        M = M @ T
    return M


def _svg_path_to_polys(d_str: str, M: np.ndarray, cubic_steps: int = 10):
    """Parse an SVG path `d` string (M,L,H,V,C,S,Q,Z) into a Shapely polygon/multipolygon."""
    tokens = re.findall(r"[MmLlHhVvCcSsQqZz]|[-+]?(?:\d*\.\d+|\d+)(?:[eE][-+]?\d+)?", d_str)
    i = 0
    cmd = ""
    cur = np.array([0.0, 0.0])
    start = np.array([0.0, 0.0])
    prev_ctrl = None
    rings, pts = [], []

    def is_num(tok):
        return tok[0] in "0123456789+-."

    def nxt():
        nonlocal i
        v = float(tokens[i])
        i += 1
        return v

    def close_ring():
        nonlocal pts
        if len(pts) >= 3:
            rings.append(np.array(pts))
        pts = []

    while i < len(tokens):
        if not is_num(tokens[i]):
            cmd = tokens[i]
            i += 1
            if cmd in ("Z", "z"):
                cur = start.copy()
                close_ring()
                prev_ctrl = None
                continue
        rel = cmd.islower()
        C = cmd.upper()
        if C == "M":
            close_ring()
            x, y = nxt(), nxt()
            cur = cur + [x, y] if rel else np.array([x, y])
            start = cur.copy()
            pts.append(cur.copy())
            prev_ctrl = None
            cmd = "l" if rel else "L"
        elif C == "L":
            x, y = nxt(), nxt()
            cur = cur + [x, y] if rel else np.array([x, y])
            pts.append(cur.copy())
            prev_ctrl = None
        elif C == "H":
            x = nxt()
            cur = np.array([cur[0] + x if rel else x, cur[1]])
            pts.append(cur.copy())
            prev_ctrl = None
        elif C == "V":
            y = nxt()
            cur = np.array([cur[0], cur[1] + y if rel else y])
            pts.append(cur.copy())
            prev_ctrl = None
        elif C == "C":
            x1, y1, x2, y2, x3, y3 = nxt(), nxt(), nxt(), nxt(), nxt(), nxt()
            p0 = cur
            p1 = p0 + [x1, y1] if rel else np.array([x1, y1])
            p2 = p0 + [x2, y2] if rel else np.array([x2, y2])
            p3 = p0 + [x3, y3] if rel else np.array([x3, y3])
            for k in range(1, cubic_steps + 1):
                t = k / cubic_steps
                pts.append(((1 - t) ** 3) * p0 + 3 * ((1 - t) ** 2) * t * p1 + 3 * (1 - t) * (t ** 2) * p2 + (t ** 3) * p3)
            cur = p3.copy()
            prev_ctrl = p2.copy()
        elif C == "S":
            x2, y2, x3, y3 = nxt(), nxt(), nxt(), nxt()
            p0 = cur
            p1 = 2 * p0 - prev_ctrl if prev_ctrl is not None else p0
            p2 = p0 + [x2, y2] if rel else np.array([x2, y2])
            p3 = p0 + [x3, y3] if rel else np.array([x3, y3])
            for k in range(1, cubic_steps + 1):
                t = k / cubic_steps
                pts.append(((1 - t) ** 3) * p0 + 3 * ((1 - t) ** 2) * t * p1 + 3 * (1 - t) * (t ** 2) * p2 + (t ** 3) * p3)
            cur = p3.copy()
            prev_ctrl = p2.copy()
        elif C == "Q":
            x1, y1, x2, y2 = nxt(), nxt(), nxt(), nxt()
            p0 = cur
            p1 = p0 + [x1, y1] if rel else np.array([x1, y1])
            p2 = p0 + [x2, y2] if rel else np.array([x2, y2])
            for k in range(1, cubic_steps + 1):
                t = k / cubic_steps
                pts.append(((1 - t) ** 2) * p0 + 2 * (1 - t) * t * p1 + (t ** 2) * p2)
            cur = p2.copy()
            prev_ctrl = p1.copy()
        else:
            raise ValueError(f"Unsupported SVG command: {cmd}")
    close_ring()

    res = Polygon()
    for r in rings:
        rw = (M[:2, :2] @ r.T).T + M[:2, 2]
        p = Polygon(rw).buffer(0)
        if not p.is_empty and p.area > 1e-3:
            res = res.symmetric_difference(p).buffer(0)
    return res


def _load_svg_layers(svg_path: str) -> list:
    """Return ordered list of (fill, Shapely polygon) layers from an SVG file."""
    tree = ET.parse(svg_path)
    root = tree.getroot()
    out = []

    def walk(el, M):
        tag = el.tag.split("}")[-1]
        M2 = M @ _parse_svg_transform(el.attrib.get("transform", ""))
        if tag == "path" and "d" in el.attrib:
            fill = el.attrib.get("fill")
            if not fill and "style" in el.attrib:
                m = re.search(r"fill\s*:\s*([^;]+)", el.attrib["style"])
                if m:
                    fill = m.group(1)
            out.append((fill, _svg_path_to_polys(el.attrib["d"], M2)))
        for ch in el:
            walk(ch, M2)

    walk(root, np.eye(3, dtype=float))
    return out


def _flip_svg_upright(poly, min_area: float = 0.8):
    """Flip SVG +Y-down coordinates into upright +Y-up typography coordinates and drop tiny slivers."""
    maxy = poly.bounds[3]
    flipped = sh_translate(sh_scale(poly, xfact=1.0, yfact=-1.0, origin=(0.0, 0.0)), yoff=maxy).simplify(0.05, preserve_topology=True).buffer(0)
    geoms = list(flipped.geoms) if flipped.geom_type == "MultiPolygon" else [flipped]
    kept = [g for g in geoms if g.area >= min_area]
    return unary_union(kept).buffer(0) if kept else flipped


def load_uf_monogram_poly():
    """Return upright 2D Shapely polygon for the official block UF monogram."""
    layers = _load_svg_layers(UF_MONOGRAM_SVG)
    return _flip_svg_upright(unary_union([p for _, p in layers]).buffer(0), min_area=1.0)


def load_uf_gator_poly():
    """Return upright 2D Shapely polygon for the UF Gator head logo cleanly formatted for 3D engraving."""
    layers = _load_svg_layers(UF_GATOR_SVG)
    _l0_w, _l1_b, l2_o, l3_g, l4_b, l5_b, l6_w = [p for _, p in layers]
    gator_relief = unary_union([l2_o, l3_g]).difference(l4_b).difference(l5_b).union(l6_w).buffer(0)
    return _flip_svg_upright(gator_relief, min_area=1.2)


def build_conformal_poly_cutter(
    rbf_surf,
    poly_2d,
    z_range=(39.5, 50.5),
    x_range=(-21.7, -14.23),
    depth: float = 1.00,
    max_edge: float = 0.35,
) -> list:
    """Map an upright 2D polygon into conformal curved cutters along topsurfaceUP6."""
    minx, miny, maxx, maxy = poly_2d.bounds
    scale_u = (z_range[1] - z_range[0]) / (maxx - minx)
    scale_v = (x_range[1] - x_range[0]) / (maxy - miny)

    def uv_to_xz(pts_uv):
        u = (pts_uv[:, 0] - minx) * scale_u + z_range[0]
        v = x_range[1] - (pts_uv[:, 1] - miny) * scale_v
        return np.column_stack([v, u])

    return _warp_poly_to_cutters(poly_2d, rbf_surf, uv_to_xz, depth=depth, max_edge=max_edge)


def build_conformal_text_cutter(
    rbf_surf,
    text: str = TEXT_STR,
    font_path: str = FONT_PATH,
    letter_spacing_scale: float = 1.08,
    z_range=(13.2, 72.8),
    x_range=(-10.8, -0.6),
    depth: float = 1.15,
    max_edge: float = 0.55,
) -> list:
    """Build a curved 3D solid engraving cutter fitting a text string inside (z_range, x_range)."""
    poly_2d = text_to_polygons(text, font_path, letter_spacing_scale=letter_spacing_scale)
    minx, miny, maxx, maxy = poly_2d.bounds
    scale_u = (z_range[1] - z_range[0]) / (maxx - minx)
    scale_v = (x_range[1] - x_range[0]) / (maxy - miny)

    # u goes along +Z (left->right), v goes toward -X (x_range[1] baseline -> x_range[0] top)
    def uv_to_xz(pts_uv):
        u = (pts_uv[:, 0] - minx) * scale_u + z_range[0]
        v = x_range[1] - (pts_uv[:, 1] - miny) * scale_v
        return np.column_stack([v, u])

    return _warp_poly_to_cutters(poly_2d, rbf_surf, uv_to_xz, depth=depth, max_edge=max_edge)


def build_conformal_lines_cutter(
    rbf_surf,
    lines: list,
    font_path: str,
    z_start: float,
    x_first_baseline: float,
    em_mm: float,
    line_pitch_mm: float,
    letter_spacing_scale: float = 1.05,
    depth: float = 1.05,
    max_edge: float = 0.40,
) -> list:
    """Build conformal 3D cutters for multiple uniformly-scaled lines aligned by typographic baseline."""
    cutters = []
    for row_idx, line_text in enumerate(lines):
        poly_2d = text_to_polygons(line_text, font_path, letter_spacing_scale=letter_spacing_scale)
        minx = poly_2d.bounds[0]
        baseline_x = x_first_baseline + row_idx * line_pitch_mm

        def uv_to_xz(pts_uv, _minx=minx, _bx=baseline_x):
            u = (pts_uv[:, 0] - _minx) * em_mm + z_start
            v = _bx - pts_uv[:, 1] * em_mm
            return np.column_stack([v, u])

        cutters.extend(_warp_poly_to_cutters(poly_2d, rbf_surf, uv_to_xz, depth=depth, max_edge=max_edge))
    return cutters


def _export_engraved_variant(mf_filled, cutters: list, out_path: str):
    """Subtract conformal glyph cutters from smooth filled shell and export watertight STL."""
    mf_cut = mf.Manifold.compose([to_mf(c) for c in cutters])
    mf_result = mf_filled - mf_cut
    res_mesh = from_mf(mf_result)
    res_mesh.export(out_path)
    reloaded = trimesh.load(out_path, force="mesh")
    assert reloaded.is_watertight, f"{out_path} is not watertight after STL reload!"
    print(f"Saved {out_path} | watertight={reloaded.is_watertight} | faces={len(res_mesh.faces)} | vol={res_mesh.volume:.1f}")
    return reloaded


def main():
    os.makedirs(FOREARM_KIT_DIR, exist_ok=True)
    top = load_cad("topsurfaceUP6.stl")
    print(f"Loaded topsurfaceUP6.stl: watertight={top.is_watertight}, faces={len(top.faces)}")

    # 1. Standard GATORGRASP-only edition (topsurfaceUP6.stl)
    rbf_main = sample_clean_outer_surface(top)
    patch_main = build_smooth_fill_patch(rbf_main)
    print(f"Smooth fill patch watertight={patch_main.is_watertight}, bounds={np.round(patch_main.bounds, 2).tolist()}")
    mf_filled_main = to_mf(top) + to_mf(patch_main)

    cutters_std = build_conformal_text_cutter(rbf_main, TEXT_STR)
    print(f"Built {len(cutters_std)} conformal glyph cutters for '{TEXT_STR}'")
    _export_engraved_variant(mf_filled_main, cutters_std, os.path.join(FOREARM_KIT_DIR, "topsurfaceUP6.stl"))

    # 2. Team Edition with GATORGRASP + all 5 member names (topsurfaceUP6_team.stl)
    # Reuse mf_filled_main so INMOOV is filled with the exact seamless tight-fit patch;
    # use rbf_full (low smoothing) to conform every glyph cutter across the wider dorsal region.
    rbf_full = sample_clean_outer_surface(
        top, x_bounds=(-24.0, 24.0), z_bounds=(8.0, 86.0), grid_shape=(48, 78), require_thick=3.5
    )

    cutters_title = build_conformal_text_cutter(
        rbf_full,
        TEXT_STR,
        font_path=FONT_PATH,
        letter_spacing_scale=1.08,
        z_range=(12.0, 70.0),
        x_range=(-14.2, -5.6),
        depth=1.15,
        max_edge=0.45,
    )
    cutters_names = build_conformal_lines_cutter(
        rbf_full,
        TEAM_NAMES,
        font_path=TEAM_FONT_PATH,
        z_start=12.2,
        x_first_baseline=-0.7,
        em_mm=4.2,
        line_pitch_mm=4.60,
        letter_spacing_scale=1.05,
        depth=1.05,
        max_edge=0.32,
    )
    uf_mono_poly = load_uf_monogram_poly()
    uf_gator_poly = load_uf_gator_poly()
    cutters_uf = build_conformal_poly_cutter(
        rbf_full, uf_mono_poly, z_range=(39.5, 50.5), x_range=(-21.7, -14.23), depth=1.00, max_edge=0.35
    ) + build_conformal_poly_cutter(
        rbf_full, uf_gator_poly, z_range=(55.2, 72.2), x_range=(-3.2, 7.60), depth=0.95, max_edge=0.30
    )
    print(f"Built {len(cutters_title) + len(cutters_names)} text + {len(cutters_uf)} UF emblem cutters")
    _export_engraved_variant(
        mf_filled_main,
        cutters_title + cutters_names + cutters_uf,
        os.path.join(FOREARM_KIT_DIR, "topsurfaceUP6_team.stl"),
    )


if __name__ == "__main__":
    main()
