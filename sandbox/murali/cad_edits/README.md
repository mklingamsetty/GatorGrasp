# GatorGrasp Forearm & Hand CAD Modifications

All original InMoov CAD files in `../../cad/` remain **unmodified**. All reproducible Python edit scripts live in this directory (`cad_edits/`), and all print-ready binary STL outputs are saved in `newCadFiles/`.

## Edited Output Files (`newCadFiles/`)

| Output File | Summary of Changes | Print Orientation / Bounds (mm) | Watertight / Components |
| --- | --- | --- | --- |
| `newCadFiles/forearm_servo_bed/RobServoBedV6.stl` | Shifted distally (`Z = 33.8..164.0 mm` global) to open a proximal amputee socket (`Z = 0..34.0 mm`); regrouped 5 MG995 bays with alternating pulley orientations (`+1`/`-1`) to eliminate pulley interference; integrated a `15 × 55 × 46 mm` PCB cradle beside the back 2 servos, a `71 × 38 × 21 mm` 2S battery cradle + strap slots centrally, lower `RobCableBackV3` mounting boss, distal `RobCableFrontV3` locking slots, 3 seam-clamp wings, and 3 countersunk dorsal M3 holes. | `80.7 × 130.8 × 51.5`, flat base at `Z = 0.000` | `watertight=True`, `comps=1` |
| `newCadFiles/forearm_servo_bed/RobCableBackV3.stl` | Contoured inside the distal/mid forearm shell (`Z = 94.8..102.0 mm`, `Y = -2.8..+4.5 mm`) directly beneath the battery saddle (`0.7 mm` clearance), with central mounting notch + M3 cross-bolt hole and 4 tendon guide holes (`3.2 mm` Ø). | `71.66 × 7.3 × 7.2`, flat base at `Z = 0.000` | `watertight=True`, `comps=1` |
| `newCadFiles/forearm_servo_bed/RobCableFrontV3.stl` | Shifted forward (`Z = 164.8..170.5 mm`) and contoured inside `robpart2V4` + `robpart3V4` with `1.2 mm` wall clearance, 2 bed-locking tabs (`Z = 158.8..165.0 mm`), center M3 hole clearing the wrist bracket, and 10 tendon guide holes (`3.2 mm` Ø). | `70.0 × 30.4 × 11.7`, flat base at `Z = 0.000` | `watertight=True`, `comps=1` |
| `newCadFiles/forearm_servo_bed/topsurfaceUP6.stl` | Smoothly filled the original `INMOOV` dorsal engraving using an RBF surface patch (`X ∈ [-12.6, 1.8]`, `Z ∈ [12.2, 73.6]`) and boolean-subtracted conformal `GATORGRASP` text (`1.15 mm` depth, `X ∈ [-10.8, -0.6]`, `Z ∈ [13.2, 72.8]`). | `94.69 × 16.99 × 111.16`, `Z_min = 0.000` | `watertight=True`, `comps=4` (matches original 4 shell subparts) |
| `newCadFiles/forearm_servo_bed/topsurfaceUP6_team.stl` | Team edition keeping conformal `GATORGRASP` (`1.15 mm` depth, `X ∈ [-14.2, -5.6]`, `Z ∈ [12.0, 70.0]`) with the **UF Monogram** (`uf_monogram.svg`, centered above `GATORGRASP`, `1.00 mm` depth), all 5 team member names (`Murali Lingamsetty`, `Chase Lucian`, `Cher Huang`, `Trevor Turnquist`, `Benjamin Smith`, `1.05 mm` depth, `Segoe UI Black`, `4.2 mm` em-height, `4.60 mm` baseline pitch starting at `Z = 12.2 mm`), and the **UF Gator Head** symbol (`uf_gator_head.svg`, beside the team names, `0.95 mm` depth), clearing all mounting holes and cutouts. | `94.69 × 16.99 × 111.16`, `Z_min = 0.000` | `watertight=True`, `comps=4` (matches original 4 shell subparts) |
| `newCadFiles/forearm_servo_bed/optional_shell_mounts/` | Optional `robpart5V4.stl` and `robpart2V4.stl` with aligned internal dorsal M3 mounting bosses (external shell geometry untouched). See `forearm_servo_bed/optional_shell_mounts/README.md`. | Same exterior bounds as originals | `watertight=True`, `comps=1` each |
| `newCadFiles/newServoPalm/` | Complete 19-part **Servo-in-Palm + Shortened Flared Forearm + MyoWare 2.0** kit featuring **`25T`-splined `Ø 13.4 × 6.0 mm` pulleys**, **`20 × M2.5` servo mounting screw holes**, **`5` isolated non-crossing rectangular wire lanes**, and **elongated 4-joint fingers + 3-joint thumb (`19` filament joints)** (organized into `01..04_*`). See `newCadFiles/newServoPalm/README.md`. | `140 mm` forearm (`120.6 × 62.7 × 77.6` max shell) | `watertight=True` across all 19 STLs |

## Internal Forearm Layout (Global `robpart4V4` Frame)

- **Origin convention**: `Z = 0` at the proximal elbow opening, `Z = 198` at the wrist cap, `+Y` dorsal, `-Y` palmar.
- **Proximal Amputee Socket**: Clear proximal interior from `Z = 0` to `Z = 34.0 mm` ahead of the rear bed/flanges (verified `0.000 mm³` collision with a `radius = 24.0 mm`, `Z = 0..33.5 mm` cylinder at `X = -2.0, Y = 21.0`).
- **Back 2 MG995 Servos (`BackL`, `BackR`)**: Centered at `cz = 61.0 mm`, `cx = -29.0` (`pulley_dir = +1`, pulley at `Z = 71.0`) and `cx = -7.0` (`pulley_dir = -1`, pulley at `Z = 51.0`), grouped left so the right-hand bay stays open.
- **Custom PCB Cradle (`55 × 45 × 14 mm` board; `15 × 55 × 46 mm` keepout)**: Centered at `(14.5, 22.0, 65.0)` (`X = [7.0, 22.0]`, `Y = [-5.5, 49.5]`, `Z = [42.0, 88.0]`) alongside `BackL`/`BackR`, with open dorsal dome pass-through, lower retention tabs, stiffener rails, and M2.5 right-rail holes.
- **2S Battery Pack Cradle (`70 × 37 × 20 mm` pack; `71 × 38 × 21 mm` keepout)**: Centered at `(-4.0, 26.0, 99.4)` (`X = [-39.5, 31.5]`, `Y = [7.0, 45.0]`, `Z = [88.9, 109.9]`), with saddle support at `Y = 5.2..6.85`, retention walls, and 4 velcro/zip-tie slots above `RobCableBackV3`.
- **Front 3 MG995 Servos (`FrontL`, `FrontM`, `FrontR`)**: Centered at `cz = 137.3 mm`, `cx = -24.8` (`pulley_dir = -1`), `-4.5` (`pulley_dir = +1`), and `+15.6` (`pulley_dir = -1`).

## Reproducing the Edits & Verification

```powershell
# From d:\My_Projects\GitHub_Projects\GatorGrasp\sandbox\murali\cad_edits
.\.venv\Scripts\python.exe edit_topsurface.py
.\.venv\Scripts\python.exe edit_forearm_internals.py
.\.venv\Scripts\python.exe verify_all.py
.\.venv\Scripts\python.exe edit_new_servo_palm.py
.\.venv\Scripts\python.exe verify_new_servo_palm.py
```

Scripts:
- [`assembly_config.py`](./assembly_config.py) — Shared shell transforms (across `cad/`, `cad/original_hand_model/`, `cad/new_hand_model/`), servo/PCB/battery dimensions, and `manifold3d` helpers.
- [`edit_topsurface.py`](./edit_topsurface.py) — Generates both `topsurfaceUP6.stl` (`GATORGRASP` only) and `topsurfaceUP6_team.stl` (`GATORGRASP` + all 5 team names + UF Monogram & Gator Head SVG emblems).
- [`edit_forearm_internals.py`](./edit_forearm_internals.py) — Generates `newCadFiles/forearm_servo_bed/` (`RobServoBedV6.stl`, `RobCableBackV3.stl`, `RobCableFrontV3.stl`, and `optional_shell_mounts/`).
- [`verify_all.py`](./verify_all.py) — Reloads every original-forearm STL from disk, asserts `is_watertight == True` and component counts, runs exact 3D boolean interference checks, and saves diagnostic plots into `verification_renders/forearm_servo_bed/`.
- [`edit_new_servo_palm.py`](./edit_new_servo_palm.py) — Generates the full `newCadFiles/newServoPalm/` Servo-in-Palm + shortened flared forearm + MyoWare 2.0 + `ForearmElectronicsCaddy` + closed contoured palm + engraved `i2_HandPDI6225V2` / `_team` kit.
- [`verify_new_servo_palm.py`](./verify_new_servo_palm.py) — Verifies all 19 STLs in `newServoPalm/`, runs `0.000 mm³` boolean collision checks against shortened flared shells & internal components, and saves diagnostic plots + multi-angle turntable renders into `verification_renders/newServoPalm/`.
