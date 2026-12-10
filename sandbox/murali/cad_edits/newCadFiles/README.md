# GatorGrasp `newCadFiles/` — Print-Ready STL Kits

All original InMoov files in [`../../cad/`](../../cad/) remain untouched. Output STLs are organized by hand/forearm configuration:

1. **[`forearm_servo_bed/`](./forearm_servo_bed/)** — **Original Cable-Driven Forearm Kit** (hand servos mounted on `RobServoBedV6` inside the standard-length forearm)
   - `RobServoBedV6.stl`, `RobCableBackV3.stl`, `RobCableFrontV3.stl`
   - `topsurfaceUP6.stl` (`GATORGRASP`) & `topsurfaceUP6_team.stl` (`GATORGRASP` + 5 Team Names)
   - [`optional_shell_mounts/`](./forearm_servo_bed/optional_shell_mounts/) (`robpart2V4.stl`, `robpart5V4.stl` with internal M3 dorsal bosses)

2. **[`newServoPalm/`](./newServoPalm/)** — **Servo-in-Palm + Shortened Flared Forearm Kit** (5 × `JX PDI-6225MG` in palm with closed contoured gripping palm, 6th `JX PDI-6225MG` in forearm wrist caddy, `140.0 mm` flared `+14 mm` socket with `4 × MyoWare 2.0 + Link Shield` pods, `Ø 1.75 mm` filament-pin hinges)
   - [`01_forearm_and_myoware/`](./newServoPalm/01_forearm_and_myoware/) — Flared forearm shells (`robpart2V4..5V4`) + `ForearmElectronicsCaddy.stl`
   - [`02_palm_and_wrist_core/`](./newServoPalm/02_palm_and_wrist_core/) — `i2_WristLargeV2.stl`, closed contoured `i2_PalmPDI6225V3.stl`, pulleys, & `RotaWrist1..3` / gears
   - [`03_dorsal_covers_pick_one/`](./newServoPalm/03_dorsal_covers_pick_one/) — Choose **one** dorsal hand cover: `i2_HandPDI6225V2.stl` or `i2_HandPDI6225V2_team.stl`
   - [`04_fingers_and_molds/`](./newServoPalm/04_fingers_and_molds/) — Filament-pinned `i2_FingersX5V2.stl` & `i2_FingersTipX5V2.stl`, finger covers, & grip molds
   - See [`newServoPalm/README.md`](./newServoPalm/README.md) for full part extents, clearances, wiring, and joint maps.
