# Optional Forearm Shell Mounts (`robpart5V4.stl` & `robpart2V4.stl`)

These two optional forearm dorsal shells mirror the unmodified InMoov shells from `../../../../cad/` (`robpart5V4.stl` and `robpart2V4.stl`) with **zero external surface modification**, while adding internal dorsal M3 mounting bosses aligned directly to the 3 countersunk holes on the shifted `../RobServoBedV6.stl`:

- **`robpart5V4.stl`**: Adds two internal M3 bosses (`added_boss_vol = 918.6 mm³`) at global `(X = 1.35, Z = 56.0)` and `(X = 1.35, Z = 78.0)` (`1.45 mm` tap pilot radius for M3 self-tapping / heat-set).
- **`robpart2V4.stl`**: Adds one internal M3 boss (`added_boss_vol = 945.2 mm³`) at global `(X = 3.0, Z = 137.0)` (`1.45 mm` tap pilot radius).

## Do I Need to Print These?

- **If keeping unmodified original forearm shells (`cad/robpart5V4.stl`, `cad/robpart2V4.stl`)**: The edited `../RobServoBedV6.stl` already includes **3 lateral seam-clamp wings** (`Z = 50..78` left, `Z = 122..152` left & right) that capture the `robpart4V4`/`robpart5V4` and `robpart2V4`/`robpart3V4` seam shelves so the shifted bed holds securely without modifying any outer forearm shells.
- **If printing a fresh forearm or wanting hard M3 screw fixation to the dorsal shell spine**: Use these two files instead of the originals in `cad/` for rigid 3-point dorsal M3 bolting in addition to the seam-clamp wings.
