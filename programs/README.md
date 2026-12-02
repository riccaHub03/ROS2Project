# Programs for the mirror window

Load them in the window's **Program** tab, or run them with `ros2 run medrob_lab_demos twin_program <file>`.

- All offsets are relative to the pose where the program starts.
- Cartesian directions are in the robot base frame `lbr_link_0`.
- Every program ends at its start pose.
- Before running, the whole path is planned with the twin's own planner. It is refused if any joint would move more
  than 17° from the armed pose (the mirror's box is 20°). For lines, the largest amplitude that fits is reported.

| Type | Fields | Motion |
| --- | --- | --- |
| `cartesian_line` | `axis`: `x`, `y`, `z` or `[dx, dy, dz]`; `amplitude_mm`; `cycles` | start → +a → −a → … → start, straight lines at 0.04 m/s |
| `cartesian_waypoints` | `offsets_mm`: `[[dx, dy, dz], …]`; `repeat` | straight lines through the points, then back to the start |
| `joint_sequence` | `offsets_deg`: `[[A1 … A7], …]`; `repeat` | one joint goal per row (about 4 s each), then back to the start |

Every file also has `name` and `description`. To make a new program, copy a file and change the numbers.

| File | Motion |
| --- | --- |
| `line_x_30mm.json`, `line_y_30mm.json`, `line_z_30mm.json` | ±30 mm along x, y or z, 3 cycles |
| `square_xy_40mm.json` | a 40 mm square in the horizontal plane, twice |
| `joint_wave.json` | A1 ±8°, A4 ±6°, A6 ±10°, one joint at a time |
