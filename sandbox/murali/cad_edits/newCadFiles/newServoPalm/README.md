# GatorGrasp `newServoPalm/` — Servo-in-Palm Hand + Shortened Flared MyoWare Forearm Kit

Complete 3D-printable STL kit moving finger actuation into the palm (**5 × JX PDI-6225MG** bolted onto **20 slotted `M2.5` screw bosses** at `+5.0 mm` dorsal shift with compact **`Ø 13.4 × 6.0 mm` direct `25T`-splined pulleys** + **`+3.5 mm` slim `i2_HandPDI6225V2`** cover + **sealed contoured gripping `i2_PalmPDI6225V3`** with **5 isolated non-colliding rectangular cable channels** + **elongated 4-joint fingers & 3-joint thumb (`19` filament-pin joints)** + **1 × JX PDI-6225MG** wrist rotation), shortening the forearm to **140.0 mm**, flaring the elbow cuff **+14 mm**, embedding **4 × MyoWare 2.0 + Link Shield** pods, and adding `GATORGRASP` + Team + UF emblems.

> **Important Note on B07X81PRK7 Conductive Silicone Pads vs. EMG Conductivity**:
> Amazon **B07X81PRK7** (*A Adwits / Aventis Thermal Conductive Silicone Pad Pack*, `67 × 20 mm`, `0.5 / 1.0 / 1.5 mm`) is **thermally** conductive (`6.0 W/mK`) and **electrically insulating** silicone silica gel. Putting an unbroken thermal pad directly *over* the MyoWare metal snaps would block surface EMG electrical conduction. For that reason, each of the 4 MyoWare pods includes:
> 1. A **`1.2 mm` deep recessed pad ledge** on the inner socket face to trim & seat the `1.0` or `1.5 mm` silicone pad flush against the residual limb, **AND**
> 2. **Three open `Ø 10.4 mm` snap-contact windows** (`25.40 mm` MID–END spacing, `23.62 mm` REF apex) punch-aligned directly over MyoWare 2.0's electrode studs so the amputee residual limb (or optional conductive hydrogel / carbon-silicone dry dots) makes direct electrical contact with the snaps inside the cushioned frame.

---

## Complete Part Inventory (`newCadFiles/newServoPalm/`, all 19 STLs verified `watertight=True`, `z_min = 0.000`)

### 1. Redesigned Shortened & Flared Forearm + Electronics Caddy (`01_forearm_and_myoware/`)
| File | Role & Modifications | Extents (mm) | Integrity |
| --- | --- | --- | --- |
| `01_forearm_and_myoware/robpart4V4.stl` | **Palmar / Bottom Proximal Forearm (`Z' = 0..77.6 mm`)**: Flared `+14 mm` radially at bottom opening (`~108 × 99 mm`), factory seam preserved at `Z' = 72.5..77.6 mm`; embeds **2 circumferential MyoWare 2.0 + Link Shield pods** (`BotL` `-134°`, `BotR` `-46°` at `Z' = 36.5 mm`) with `38.6 × 37.0 × 12.2 mm` pockets, `1.2 mm` silicone pad steps, 3 open snap windows, distal 3.5 mm TRS cable channels, and outer protective blisters. | `120.64 × 62.74 × 77.64` | `watertight=True`, `comps=1` |
| `01_forearm_and_myoware/robpart5V4.stl` | **Dorsal / Top Proximal Forearm (`Z' = 0..77.6 mm`)**: Matched `+14 mm` proximal flare & seam to `robpart4V4`; embeds **2 circumferential MyoWare 2.0 + Link Shield pods** (`TopL` `+134°`, `TopR` `+46°` at `Z' = 36.5 mm`) + TRS channels + outer blisters. | `115.33 × 74.37 × 77.56` | `watertight=True`, `comps=1` |
| `01_forearm_and_myoware/robpart2V4.stl` | **Distal Dorsal Forearm (`Z' = 72.5..140.0 mm`)**: Seam-matched proximally to `robpart4/5`, shortened cleanly to bring total forearm length to **`140.0 mm`**, internal v1 servo-bed fins trimmed (`Z' = 98..134 mm`) inside shell wall, and factory `Z' = 102..140 mm` (`RotaWrist1V4`) wrist ring geometry preserved 1:1. | `106.41 × 48.09 × 67.50` | `watertight=True`, `comps=1` |
| `01_forearm_and_myoware/robpart3V4.stl` | **Distal Palmar Forearm (`Z' = 72.5..140.0 mm`)**: Seam-matched to `robpart2V4` & `robpart4/5` with exact wrist mating collar preserved. | `106.40 × 40.59 × 67.50` | `watertight=True`, `comps=1` |
| `01_forearm_and_myoware/ForearmElectronicsCaddy.stl` | **Internal Forearm Bulkhead & Caddy (`Z' = 55.5..127.0 mm` global)**: Separates proximal amputee socket (`Z' = 0..55 mm`) with peripheral MyoWare TRS notches and **`13.0 × 5.0 mm` rectangular bulkhead wire slots** (no circular wire holes); holds transverse **2S Battery (`70 × 37 × 20 mm`)** + strap slots (`Z' = 57.8..78.8`), **Custom PCB (`55 × 45 × 14 mm`)** tray (`Z' = 78.9..124.9`), **6th `JX PDI-6225MG` Wrist Servo bay** (`Z' = 78.9..120.4`), and lateral seam-clamp wings (`0.000 mm³` collision everywhere). | `102.61 × 87.85 × 71.40` | `watertight=True`, `comps=1` |

### 2. Low-Profile Closed Palm, Compact `25T` Pulleys (`Ø 13.4 × 6.0 mm`), `20×` Servo Screws & Slim Covers
Shifting all **5 × `JX PDI-6225MG`** palm servos **`+5.0 mm` dorsally** (`Z_wl = -10.5 .. +27.5 mm`, bolted onto `20` slotted `M2.5` screw bosses at `Z_tab = 16.0 mm` inside `i2_WristLargeV2`) and pairing them with **compact `25T`-splined dual-groove pulleys (`Ø 13.4 × 6.0 mm`, `Z_wl = 22.8 .. 28.8 mm`)** reduces dorsal cover bulge while providing direct spline attachment, isolated non-crossing rectangular cable lanes, and open dorsal/palmar tendon slots:

| File | Description & Modifications | Extents (mm) | Integrity |
| --- | --- | --- | --- |
| `02_palm_and_wrist_core/i2_PulleyX5V1.stl` | **Direct-Fit `25T` Dual-Groove Low-Profile Pulleys (`5×`)**: **`Ø 13.4 × 6.0 mm`** (`Ø 9.9 mm` dual grooves) with true **25-tooth (`25T`) internal radial spline** (`r_tip = 2.66 mm`, `r_val = 3.04 mm`, `Z = 0..3.45 mm` + `0.40 mm` lead-in) for `JX PDI-6225MG` heads, `1.30 mm` solid thrust flange + `Ø 3.25 mm` M3 screw bore + `Ø 6.10 mm` top countersink, and **`2 × Ø 1.76 mm` open vertical thread tie-off bores**. | `47.40 × 29.40 × 6.00` (array) | `watertight=True`, `comps=5` |
| `02_palm_and_wrist_core/i2_PalmPDI6225V3.stl` | **Slim Closed Gripping Palm + 4 Isolated Walled Finger Cable Lanes + Tendon Channels**: Seals open servo windows cleanly (`2.40–2.42 mm` wall at `-13.60 mm` over finger bays, `>= 2.30 mm` skin at `-16.30 mm` under wire zone). Carves **`7.0 × 5.2 mm` (`4.60 mm` open drop)** palmar flexor tendon troughs, and routes all 4 finger servo wires through **`4` separate `8.0 × 3.45 mm` flat walled horizontal lanes (`Z = -14.0..-10.55 mm`) separated by `2.5+ mm` solid divider ribs** beneath `Thumb` -> `3.8 × 14.6 mm` ramped exit portals into the wide wrist opening. | `98.38 × 16.30 × 117.61` | `watertight=True`, `comps=1` |
| `03_dorsal_covers_pick_one/i2_HandPDI6225V2.stl` | **Standard Slim Dorsal Hand Cover (`GATORGRASP`, Print One Variant)**: Shifted `+3.5 mm` dorsally with flush contoured skirt, M2.5 servo screw-head relief (`53.4 × 21.2 mm` up to `Z = 21.5 mm`), pulley domes (`..31.40 mm`), **`Ø 5.4 mm` open dorsal tendon access bores** + pulley->tendon tunnels, `3 × M3` holes, and conformal **`GATORGRASP`**. | `93.81 × 19.06 × 111.50` | `watertight=True`, `comps=1` |
| `03_dorsal_covers_pick_one/i2_HandPDI6225V2_team.stl` | **Team + UF Engraved Slim Dorsal Hand Cover (Print One Variant)**: Identical `+3.5 mm` slim dorsal shift, M2.5 screw-head clearance, and open dorsal tendon wells, with conformal **`GATORGRASP`**, **UF Monogram** (`uf_monogram.svg`), 2-column team plaque (`Murali Lingamsetty`, `Trevor Turnquist`, `Benjamin Smith`, `Cher Huang`, `Chase Lucian`), and **UF Gator Head** symbol (`uf_gator_head.svg`). | `93.81 × 19.06 × 111.50` | `watertight=True`, `comps=1` |

### 3. Elongated 4-Joint Fingers + 3-Joint Thumb (`19` Filament-Pin Joints at `Ø 2.05 mm`)
All **19** articulated finger, middle, and knuckle joints (`i2_WristLargeV2.stl`, `i2_FingersX5V2.stl`, and `i2_FingersTipX5V2.stl`) use push-fit **`Ø 2.05 mm`** filament-pin bores sized for **`1.75 mm` 3D-printer filament pins**, elongated to wrap cleanly over the closed palm protrusion:
- **`02_palm_and_wrist_core/i2_WristLargeV2.stl`** (`ext = 112.57 × 137.65 × 24.53 mm`, `watertight=True`, `comps=2`): Solid support bosses (`Z = 2..16 mm`) + **20 slotted `M2.5` servo mounting screw pilot holes (`2.8 × 2.2 mm`, `Z = 6.5..16.5 mm`, `49.5 × 10.0 mm` pitch)**, **4 dedicated `8.2 × 4.5 mm` rectangular finger wire chutes** (`Z = -2.5..+15.0 mm`, centered between wrist-end screws), **Thumb upper-tier corridor (`Z = 0..14.8 mm`, `> 10 mm` dorsally above finger lanes)**, **single wide rectangular wrist opening (`21.1 × 17.2 mm`, `X = -18.5..+2.6, Y = 63..77, Z = 0..17.2`)**, **3 unused blind Hall pockets plugged**, `Ø 3.4 mm` dorsal tendon guide bores, `5` `Ø 2.05 mm` knuckle fork ears, and component `[1]` breakaway support fin.
- **`04_fingers_and_molds/i2_FingersX5V2.stl`** (`ext = 115.73 × 149.10 × 20.03 mm`, `watertight=True`, `comps=14`): Expanded from `9` to **14 phalanges** via hole-free straight-barrel elongation + added 4th-joint / 3rd-thumb-joint links:
  - **Index, Middle, Ring (`4` joints each: `MCP -> Prox 42 mm -> PIP1 -> Mid1 27 mm -> PIP2 -> Mid2 23 mm -> DIP -> Tip ~21 mm` = `~113 mm`)**
  - **Pinky (`4` joints: `Prox 39 mm -> Mid1 24 mm -> Mid2 21 mm -> Tip ~21 mm` = `~105 mm`)**
  - **Opposable Thumb (`3` joints: `CMC -> ThumbProx 40 mm -> MCP2 -> ThumbMid 25 mm -> IP -> ThumbTip ~23 mm` = `~88 mm`)**
  Every proximal, middle, and tip bore preserves circular `Ø 2.047 mm` filament fit and `Ø 1.0 mm` dorsal return channels with `0.27–0.35 mm/side` tongue/fork hinge clearance.
- **`04_fingers_and_molds/i2_FingersTipX5V2.stl`** (`watertight=True`, `comps=10`): All 5 distal fingertip tongues (`ft[0..4]`) converted to `Ø 2.05 mm`; all 5 grip pads (`ft[5..9]`) preserved.

### 4. `i2_WristLargeV2.stl` Hole, Pocket & Servo Wire Conduit Reference
| Feature Group | Coordinates / Specs (STL Frame) | Purpose |
| --- | --- | --- |
| **5 × Servo Through-Bays & `20× M2.5` Screw Bosses** | Thumb `(1.8, 56.4)` horizontal; Index `(22.0, 15.5)`; Middle `(0.0, 5.5)`; Ring `(-22.5, 16.0)`; Pinky `(-43.1, 34.5)` | Houses 5 × `JX PDI-6225MG` servos bolted via `20 × slotted 2.8 × 2.2 mm M2.5` holes (`49.5 × 10 mm` pitch, `Z = 6.5..16.5 mm` on solid support bosses) with `Ø 13.4 × 6.0 mm` **`25T`** pulleys |
| **5 × Filament Knuckle Forks** (`7.5 mm` slot) | Thumb `(+41.7, +44.6, 10.4)`, Index `(+25.2, -27.5, 9.0)`, Middle `(0, -36.9, 9.0)`, Ring `(-26.2, -25.0, 9.0)`, Pinky `(-50.3, -8.6, 9.0)` | Mates elongated `4`-joint fingers (`42/39 mm` Prox) and `3`-joint thumb (`40 mm` Prox) via `Ø 2.05 mm` filament pins |
| **5 × Tendon Guide Bores + Channels** | Dorsal mouths `Ø 3.4 mm` (`Thumb (32.3,52.8)`, `Index (24.5,-16.7)`, `Middle (0,-26.1)`, `Ring (-25.3,-14.2)`, `Pinky (-48.5,2.2)`) | Fishing-line tendon routing only (unused Hall holes removed so knuckle deck is unambiguous): open through `HP` -> `WL` bores -> `4.60 mm` palmar flexor troughs |
| **3 × Dorsal Cover M3 Screws** (`Ø 3.0 mm`) | `(-25.3, 67.5)` [shared wrist bolt], `(-25.5, 45.1)`, `(+4.7, 34.7)` | Fastens `i2_HandPDI6225V2` / `i2_HandPDI6225V2_team` dorsal cover onto palm |
| **3 × Palmar Cover M3 Hex Traps** (`Z=4 mm`) | `(-25.3, 67.5)` [shared], `(-30.8, -5.0)`, `(+14.8, -13.4)` | Traps M3 nuts for palmar `i2_PalmPDI6225V3` lower cover |
| **3 × Relief / Elastic Anchor Slots** | `(-42.3, -9.9)`, `(-18.2, -25.7)`, `(+17.2, -28.1)` (`~4 × 6.4 mm`, `Z=0..10`) | Inter-finger dorsal return elastic / spring tensioner anchor pockets |
| **5 × Isolated Non-Colliding Cable Lanes + Wide Wrist Opening** | 4 finger `8.2 × 4.5 mm` rect drop chutes (centered between wrist-end screws) -> `4 × walled 8.0 × 3.45 mm` `PP` conduits (`X = -26.5, -16.0, -5.0, +6.0`, `2.5+ mm` barrier walls) -> ramps (`Y = 62..74`); Thumb exits `(-19.8, 60.7)` upper tier (`Z = 0..14.8 mm`); **single wide rectangular wrist opening (`21.1 × 17.2 mm`, `X = -18.5..+2.6`)** | Routes all 5 × rectangular JR 3-pin servo leads cleanly into the wrist without crossing any servo body or colliding with any other cable |
| **2 × Wrist Pivot Fork Ears** (`8.96 × 8.00 mm`) | Left `X=-36..-30` & Right `X=+3..+9` at `Y=82.9, Z=10.9` | Pins palm onto `RotaWrist3V3` while leaving a `~33 mm` central wire passthrough gap |
| **`wl[1]` Breakaway Support Fin** (`202 mm³`) | `X=34.3..47.5, Y=34.5..38.1, Z=0..10.26` | Built-in removable print support beneath the 45° opposable thumb knuckle |

### 5. Remaining Compatible Hand, Pulley & Wrist Parts (`newServoPalm/`, `watertight=True`, `z_min = 0.000`)
- **`02_palm_and_wrist_core/`**: `i2_WristGearV1.stl` (`comps=7`), `RotaWrist1V4.stl` (`comps=2`), `RotaWrist2V3.stl` (`comps=1`), `RotaWrist3V3.stl` (`comps=1`), `WristGearsV5.stl` (`comps=3`).
- **`04_fingers_and_molds/`**: `i2_CoverFingerV3.stl` (`comps=2`), `i2_FingersMoldX5V3.stl` (`comps=7`).

## Reproducing & Verifying

```powershell
# From d:\My_Projects\GitHub_Projects\GatorGrasp\sandbox\murali\cad_edits
.\.venv\Scripts\python.exe edit_new_servo_palm.py
.\.venv\Scripts\python.exe verify_new_servo_palm.py
```
