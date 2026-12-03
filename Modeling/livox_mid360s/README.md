# Livox Mid-360S: digital twin for Isaac Lab

A simulated copy of the **Livox Mid-360S** LiDAR we own, for finding where to mount it on the Staxi. This is
the **Mid-360S** (SDK device type 35, released April 2026), not the older Mid-360 (type 9) or the newer
Mid-360L (type 41). Livox says the S changed only "non-critical" parts of the Mid-360 (enclosure, locking ring,
internal frame, wiring harness), so its optics and scan are the Mid-360's.

What you get:
- **An Isaac Lab 3.0 sensor** (`livox_mid360s.isaac`, Newton backend, no Isaac Sim needed). It replays the
  scan pattern **recorded from our own unit** at 200,000 rays/s, has the 0.1 m blind zone, the datasheet's range
  and angle noise, false returns and range limits. It reports which body stopped every ray, so the chair, the
  occupant and an attendant blocking the view can be measured.
- **Every number, with its source** (`livox_mid360s/specs.py`): official Mid-360S value, Mid-360 stand-in,
  derived by us, measured on our unit, or estimate.
- **The scan pattern** (`livox_mid360s/pattern.py` + `data/mid360s_recorded_pattern.npz`), usable without the
  simulator. Livox's Mid-360 table, the earlier stand-in, stays as `data/mid360_pattern.npz`.
- **The housing and its FOV** as meshes in the sensor frame, from Livox's official STEP files, for bracket design
  and keep-out checks.
- **Recording tools** for the real sensor, no ROS or SDK needed (`tools/recording/`).

Status (2026-12-02): 14/14 Isaac Lab checks and 25/25 unit tests pass. The twin now replays 4 s recorded from
our Mid-360S instead of Livox's Mid-360 table: the two fill the view at the same rate, but the table runs the
other way round, has a slightly smaller FOV and doesn't match the real ray sequence (see **Our unit, measured**).

## Quick start

```bash
cd Modeling/livox_mid360s
uv run --project ../../Simulations pytest                        # unit tests, no simulator (~1 s)
uv run --project ../../Simulations python check_sensor.py        # Isaac Lab checks + review images (~1 min)
uv run --project ../../Simulations python check_sensor.py --viz newton_gl   # same, with a viewer window
```

In a scene (Isaac Lab 3.0.0, Newton physics):

```python
import sys; sys.path.insert(0, ".../Modeling/livox_mid360s")    # the folder holding the livox_mid360s package
from livox_mid360s.isaac import LivoxMid360SCfg

scene_cfg.lidar = LivoxMid360SCfg(
    prim_path="{ENV_REGEX_NS}/Robot/base_link",                  # the rigid body it's bolted to
    offset=LivoxMid360SCfg.OffsetCfg(pos=(-0.27, 0.0, 1.10),     # sensor origin in that body's frame
                                     rot=(1.0, 0.0, 0.0, 0.0)),   # x, y, z, w: here upside down
)
# every 0.1 s:
d = scene["lidar"].data
d.points_sensor          # (N, 20000, 3) points in the sensor frame, inf = no return
d.ray_hits_w             # (N, 20000, 3) the same points in the world frame
d.hit_shape_ids          # (N, 20000) Newton shape that stopped each ray (-1 = nothing within 100 m)
scene["lidar"].shape_body_labels()   # shape index -> body name ("/World/envs/env_0/Robot/base_link", ...)
```

## What is modelled

Tags as in `specs.py`: **[S]** official Mid-360S document, **[360]** Mid-360 only (stand-in), **[derived]** computed
by us from an official file, **[ours]** measured on our unit, **[est]** our estimate.

| Behaviour | Value | Tag | In the twin |
|---|---|---|---|
| Field of view | datasheet 360° × −7° to +52°; ours −7.9° to +53.3° (0.1/99.9 % of rays), tilted ~1.3° so the lower edge runs from −8.1° (front) to −4.3° (right) | [S] / [ours] | the recorded pattern |
| Scan pattern | non-repetitive, 4 beams; 800,000 rays recorded from our unit, played at 5 µs per ray (4 s, then it wraps) | [ours] | streamed chunk by chunk; a random azimuth turn at each wrap so it never repeats exactly |
| Point rate, frame | 200,000 points/s (ours: exactly, 0 packets lost in 3 min); 10 Hz = 20,000 points | [S] / [ours] | 20,000 rays per 0.1 s update (or 1,000 per 5 ms step in streaming mode) |
| Blind zone | 0.1 m; 0.1–0.2 m "reference only" | [S] | a hit closer than 0.1 m returns nothing but still blocks the ray |
| Range | 40 m at 10 % reflectivity; 100 m cut-off; 70 m at 80 % | [S] / [360] | max range 40 m × (ρ/0.1)^0.27 per shape; default ρ = 10 % |
| Range noise (1σ) | ≤ 4 cm at 0.2 m, ≤ 2 cm at 10 m | [S] | Gaussian; linear between the two, flat outside |
| Angular noise (1σ) | < 0.15° | [S] | 0.15° per axis, on the cast ray (moves occlusion edges) and on the reported angle |
| False returns | < 0.01 % | [S] | 1 in 10,000 rays returns a point between 0.1 m and the real hit (≤ 10 m: a guess) |
| Returns | single, first return | [S] | nearest hit |
| Point timing | 5 µs apart; one timestamp per 96-point packet | [S] | `data.ray_time_offsets`; true per-step timing in streaming mode |
| Origin | 47.0 mm above the mounting face, +X away from the connector, +Z up | [S] | the sensor frame; `OffsetCfg` places it |
| Body | 65 × 65 × 60 mm, 265 g, 4 × M3 on 48 × 36 mm | [S] | `data/mid360s_body.stl` (not in the ray-cast scene) |

Not modelled: reflectivity/intensity output and the `tag` flags; range shrinking toward the top of the FOV
(Livox shows it only as a picture); missed dark, shiny or thin objects closer than 1 m: on our unit a 3 cm dark
pole returned only 70 % of the rays aimed at it, and a glossy phone screen vanished when turned away, while the
twin returns every ray; mixed points at depth edges; beam width; the IMU (ICM40609 at (11.0, 23.29, −44.12) mm,
values in `specs.py`); the S-only "motor low-speed mode", which probably changes the pattern and is
undocumented. Keep the real unit in normal mode.

## Using it

- **Mounting.** `prim_path` must be the rigid body the sensor is bolted to (a link of the chair). Isaac Lab
  registers a Newton site on that body, and a child path fails. `offset` is the sensor frame's pose in that
  body's frame, quaternion **x, y, z, w** (Isaac Lab 3.0). Upside down: `rot=(1, 0, 0, 0)`; pitched θ nose-down:
  `rot=(0, sin(θ/2), 0, cos(θ/2))`. Unlike Isaac Lab's stock ray caster, `data.pos_w` / `data.quat_w` are the
  sensor's own pose, offset included.
- **What blocks rays.** Every shape in the Newton scene, visual or collider, moving or not: the chair, its
  occupant, an attendant, the sensor's own bracket. There is no way to exclude a body (Isaac Lab issue #8796).
  That's what a mounting study needs, but **don't add the housing mesh to the scene**: the rays start inside it.
  Keep brackets out of the FOV, as on the real sensor (`data/mid360s_fov.stl` is Livox's keep-out volume).
- **Frame vs streaming mode.** The default casts one 20,000-ray frame every 0.1 s at a single instant, which
  is right for placement studies. `LivoxMid360SCfg(...).streaming(physics_dt)` casts 200,000 × dt rays every
  physics step instead, which gives the real skew when the chair moves during a scan. Isaac Lab sensors only
  cast when `.data` is read, so in streaming mode read it every step, or chunks are skipped.
  `data.pattern_index` changes on every update, so polling it tells you when new data has arrived.
- **Noise.** `noise=False` turns off range noise, angular noise and false returns. The blind zone and range
  limits stay. Use it for geometry metrics, where noise only adds scatter.
- **Reflectivity.** `sensor.set_reflectivity(r"/Robot/.*tyre", 0.05)` sets the reflectivity of matching shapes,
  which sets their max range. Nothing indoors is affected at the default 10 % (40 m).
- **Several sensors or mounts.** Each environment can carry the sensor at its own mount:
  `sensor.set_mounts(pos, quat)` after the simulation has started, (N, 3) and (N, 4) x, y, z, w in the link's
  frame. One scene can then try N candidate mounts at once (`Simulations/experiments/lidar_placement/`).
  Several sensors in one environment don't see each other.
- **Isaac Lab version.** Pinned to **3.0.0**. The twin relies on the ray caster's internal buffers and the
  captured query graph, which Isaac Lab's `main` branch already changes (PR #8886). After an upgrade, run
  `check_sensor.py` first.

## Validation

`check_sensor.py` scans a closed 10 × 8 × 3 m room containing a box (moved mid-test), a standing person (a
cylinder) and a 3 cm cube 6 cm from the sensor. Five copies of the sensor share one mount 1.05 m above the
floor. Results on the RTX 4060 laptop GPU, 2026-12-01, with the recorded pattern:

| Check | Result |
|---|---|
| Pattern replay | 10 frames of 20,000 rays per second, consecutive pattern chunks, identical to the file (0 error) |
| Vertical FOV | −8.12 to +53.73° in 1 s (pattern file −8.12 to +53.74°) |
| Streaming mode | 1,000 rays per 5 ms step; 20 chunks are identical to one frame |
| Range, noise off | hits on the far wall land within 0.01 mm of its face |
| Blind zone | 13,730 rays stop on the cube (4–7 cm away) and return nothing; no point anywhere closer than 0.1 m |
| Range noise | (measured − true) / σ(d) over 181,790 hits: mean +0.003, standard deviation 1.003 |
| Angular noise | 0.150° per axis |
| False returns | 23 in 200,000 rays (expected 20) |
| Moving bodies | box front face seen at x = 2.250 m, then 3.250 m after moving it 1 m |
| Which body | box hits trace back to the box's body |
| Floor, upright | none in the room: geometry says it starts 7.36 m away, beyond the walls |
| Floor, upside down | nearest floor point 0.77 m (geometry: 0.77 m) |
| Floor, tilted 30° | nearest floor point 1.34 m (geometry: 1.34 m) |
| Per-environment mount | `set_mounts` raised the sensor 0.250 m; its 20,000 hits are cast from there |
| Speed | 0.06–0.08 ms per 20,000-ray frame, 0.07 ms per 1,000-ray streaming step (11-shape scene; the Staxi will cost more) |

The pattern itself (`tests/`): played at 200,000 rays/s, the recorded pattern covers 20 / 48 / 65 / 84 % of the FOV
after 0.1 / 0.3 / 0.5 / 1 s on a 0.5° grid, Livox's Mid-360 table 21 / 51 / 66 / 83 %. The Mid-360S manual's plot
reads about 22 / 50 / 68 / 85 %. Livox's own Gazebo plugin defaults to 24,000 rays per frame, 20 % too many.

Review images in `review/`:

| Image | Shows |
|---|---|
| `00_body_and_frame.png` | the housing from Livox's STEP in the sensor frame: origin, axes, FOV edges, IMU, mounting holes |
| `01_scan_pattern.png` | one frame and one second of the recorded pattern with its FOV edges per direction, coverage vs time against Livox's plot and table, density vs elevation |
| `02_room_check.png` | 1 s of points from above, upright vs upside down vs tilted: where the floor first shows up |
| `03_what_blocks_each_ray.png` | every ray in sensor angles, coloured by what stopped it: the map the mounting study scores |

## What this means for the mounting study

- **Upright, the sensor can't see the floor near the chair, and how far depends on the direction.** Our unit's
  view is tilted ~1.3°, so its lowest ray (0.1 % edge, ±15° around each direction) and the distance at which the
  floor first appears are:

  | Direction (sensor frame) | Lowest ray | Floor from | at 1.05 m | at 1.5 m |
  |---|---|---|---|---|
  | front (+X, away from the connector) | −8.1° | 7.0 × height | 7.4 m | 10.5 m |
  | back (−X, connector side) | −6.1° | 9.4 × | 9.8 m | 14.0 m |
  | left (+Y) | −5.7° | 10.1 × | 10.6 m | 15.2 m |
  | right (−Y) | −4.3° | 13.3 × | 14.0 m | 20.0 m |

  Mounted upright, point the connector to the back of the chair so the best side faces the direction of travel.
  The corridor demo's LiDAR (an Ouster-like ±45° grid) sees the floor from 1 × its height, so results from it
  overstate what the Mid-360S sees close in.
- **Upside down** brings the floor in to about 0.75 × the height (0.77 m from 1.05 m) but gives up the view upward.
  Livox requires at least 0.5 m between an inverted sensor's mounting surface and the ground. **Tilting** is in
  between: 30° nose-down sees the floor from 1.34 m at 1.05 m.
- **The FOV's lower edge fills in slowly.** After 1 s, much of the bottom 3° still has gaps (see
  `01_scan_pattern.png`). Score floor coverage at several integration times.
- `specs.floor_visible_from(height, pitch_deg, inverted, fov_deg)` gives these distances; pass
  `fov_deg=(pattern.lowest_toward(p, azimuth), ...)` for our unit's edge in a given direction.

## Our unit, measured (2026-12-01)

Recorded with `tools/recording/` on a desk indoors: 3 min of spherical points (`recordings/mid360s_table.*`) and
20 s of a pole beside the sensor (`recordings/shinai_right_1.02.*`). `.pcap` files are not in git.

- **Identity:** Mid-360S (device type 35), SN ARMCP8L0030814, firmware 35.1.1.8 (built 2025-06-09; Livox has
  published 35.1.1.13, but don't update mid-study: firmware can change the pattern). Core temperature 63–64 °C
  on the desk, diagnostics all normal. Its one stored health code, 0x0401, means the network link went down and
  recovered (the cable being plugged in).
- **Rate:** 200,000 points/s exactly; 0 packets lost in 3 min; IMU at 200 Hz. Rays with no return keep their
  angles in spherical mode (100 %), so the whole firing sequence is recorded.
- **Coverage vs time** matches Livox's plot and table within 2–3 points: what matters most for placement holds.
- **Azimuth runs counter-clockwise** (+X toward +Y), as in the manual: a pole placed to the sensor's right showed
  up at 267.5°. Livox's Mid-360 table runs the other way (each beam −1.32° per ray; ours +1.31°).
- **The ray sequence isn't the table's**, even mirrored (match score 0.98 but 10° median direction error; the
  0.76 % slower azimuth step makes any replay drift). It nearly repeats every 13–30 s, never at exactly the same
  azimuth, so 4 s of it, wrapped with a random turn, stands for the whole.
- **FOV:** −7.9° to +53.3° (0.1/99.9 % of 36 million rays; extremes −8.12° / +53.74°), ~1° more than the
  datasheet at each end, tilted ~1.3° (lowest toward +X): `pattern.elevation_edges()`, table above.
- **Range:** a pole measured at 1.02 m read 1.022 m (median), sd 2.4 cm.
- **Thin objects:** a 3 cm dark pole (a shinai, reflectivity ~8) at 1.03 m was seen in every 0.1 s frame (median
  19 points, never fewer than 14), but only 70 % of the rays that geometrically hit it came back, and it looked
  2.5 cm wide: rays grazing its edges miss. A cluster that persists for a few frames is a real object; a lone
  point can be one of the ~20 false points per second.
- **Glossy surfaces:** a phone with a privacy-screen film disappeared from the cloud when turned away from the
  sensor (by eye in Livox Viewer). Expect glass walls and doors to vanish at steep angles; the twin can't model
  that, so cover them with another sensor.
- **Livox Viewer:** use 2.5.9 from the Mid-360S page; the 2.6.x Mid-360L build drops an S after ~3 s.

## Recording our own sensor

How the recordings above were made, to repeat them (another unit, a firmware update, the sensor on the chair).

1. **Set up.**
   - Power: 9–27 V, 12 V recommended. On a bench supply set the current limit (and OCP, if on) to at least
     2 A: it draws ~1.5 A for the first 8 s, then ~0.55 A.
   - Network: connect the sensor straight to the PC's wired port (no PoE anywhere). Give that port the static IP
     `192.168.1.50/24` (Livox's quick-start address; any free 192.168.1.x works). The sensor is at
     `192.168.1.1xx`, where xx are the last two digits of its serial number. Ours: `192.168.1.114`,
     SN ARMCP8L0030814.
   - To look at it, use **Livox Viewer 2.5.9 from the Mid-360S downloads page**. Viewer 2.6.x is the Mid-360L
     build: it connects to an S, then drops it after ~3 s with "the device is removed". Its log shows why: every
     status inquiry fails with return code 0x20 ("parameter not supported"), which it counts as lost contact.
2. **WSL only:** WSL must use mirrored networking (`networkingMode=mirrored` in `.wslconfig`; ours does). Its
   Hyper-V firewall blocks incoming UDP by default; let the sensor's in, once, from an administrator PowerShell:
   ```powershell
   New-NetFirewallHyperVRule -Name "Livox-LiDAR-WSL" -DisplayName "Livox LiDAR to WSL" -Direction Inbound -VMCreatorId "{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}" -Protocol UDP -RemoteAddresses 192.168.1.114 -Action Allow
   ```
3. **Close Livox Viewer** (it holds the same UDP ports), then check the connection; this changes nothing:
   `cd Modeling/livox_mid360s && python3 -I tools/recording/record.py --info`
   It prints the model, serial number, firmware, state, core temperature and current settings.
4. **Record** with the sensor on a table indoors, upright, walls and objects 1–10 m away, untouched:
   `python3 -I tools/recording/record.py mid360s_table --seconds 180 --warmup 60`
   `record.py` talks to the sensor directly (standard-library Python, no ROS or SDK; it runs on the Jetson
   too). It switches it to spherical points (data type 3), sends its point, IMU and status streams here, and
   saves every packet to `recordings/mid360s_table.pcap` (~130 MB per minute, not in git). Next to it,
   `mid360s_table.json` holds the sensor's details, the settings and a once-a-second status log (state,
   temperature, diagnostics). On exit it restores the point type, detection mode and IMU setting.
   `--note "..."` records what the sensor was looking at; `--detect-mode sensitive` tries Livox's mode for very
   dark or bright surfaces.
5. **Parse:**
   `python3 -I tools/recording/parse_capture.py recordings/mid360s_table.pcap --save-pattern`
   It prints the point rate, packet loss, FOV, azimuth step, coverage vs time, and where in the Mid-360 table
   the recording fits and how well. With `--save-pattern` it writes the first 4 s as `mid360s_table_pattern.npz`
   (copied to `livox_mid360s/data/mid360s_recorded_pattern.npz` for the twin's default), which drops
   into the twin: `LivoxPatternCfg(pattern_file=".../mid360s_table_pattern.npz")`. Any other capture of the
   spherical point packets (e.g. `tcpdump ... 'udp and src port 56300'`) works too.

The recorder's protocol layer and pcap output are tested against a fake sensor (`tests/test_recorder.py`), the
parser on synthetic captures (`tests/test_recording.py`).

## Layout

| Path | What |
|---|---|
| `livox_mid360s/specs.py` | every number, tagged by source; `range_sigma()`, `max_range()`, `floor_visible_from()` |
| `livox_mid360s/pattern.py` | load and save patterns, ray directions, coverage vs time, FOV edges per direction (numpy only) |
| `livox_mid360s/isaac.py` | the Isaac Lab sensor: `LivoxMid360SCfg`, `LivoxMid360S`, `LivoxMid360SData` |
| `livox_mid360s/data/mid360s_recorded_pattern.npz` | **default pattern**: 4 s (800,000 rays) recorded from our unit, sensor spherical units (0.01°), 2.8 MB |
| `livox_mid360s/data/mid360_pattern.npz` | Livox's Mid-360 table, the earlier stand-in, same format, 2.8 MB; MIT licence alongside |
| `livox_mid360s/data/mid360s_body.stl`, `mid360s_fov.stl` | housing and FOV volume, sensor frame, metres |
| `check_sensor.py` | Isaac Lab checks, timing and review images |
| `tests/` | unit tests: specs, both patterns, capture parser, recorder (against a fake sensor), object measurement |
| `tools/fetch_sources.py` | downloads Livox's files into `source/` (not in git) and checks their SHA-256 |
| `tools/build_pattern.py` | `mid360.csv` → `data/mid360_pattern.npz` |
| `tools/build_cad.py` | STEP → meshes in the sensor frame, and a check of the frame against the manual (CAD venv) |
| `tools/plot_review.py` | `review/00_*` and `review/01_*` |
| `tools/recording/record.py` | records the real sensor (no ROS/SDK): spherical points + IMU + status → `recordings/*.pcap` + `.json` |
| `tools/recording/parse_capture.py` | real-sensor capture → points file, pattern file (`--save-pattern`, first `--pattern-seconds`, default 4) + comparison with Livox's table |
| `tools/recording/object_points.py` | one object in front of the real sensor: its points (background subtracted), how many of the rays aimed at it came back |
| `recordings/` | our captures: `.json` metadata in git; `.pcap`, `_points.npz` and `_pattern.npz` not (large, or copied to `data/`) |
| `docs/research/report.md` | the research behind every value: specs, pattern, Isaac Lab internals, validation plan |
| `docs/research/notes/` | the detailed, sourced notes the report was written from |

Rebuilding everything from Livox's files:

```bash
cd Modeling/livox_mid360s
python3 tools/fetch_sources.py                                  # downloads + SHA-256 check
~/.venvs/wheelchair/bin/python -I tools/build_pattern.py        # pattern table
~/.venvs/wheelchair/bin/python -I tools/build_cad.py            # meshes + frame check (needs build123d)
~/.venvs/wheelchair/bin/python tools/plot_review.py             # review images 00 and 01
```

## The sensor frame and the official CAD

Livox's STEP model uses a different frame from the point cloud, and Livox doesn't publish the transform. The
STEP is in mm with +Y up, the body centred on X = Z = 0, the mounting face at Y = −25.917 and the connector on
+X. The sensor frame has its origin 47.0 mm above the mounting face, +X away from the connector and +Z up, so:
**x = −X, y = +Z, z = Y − 21.083 mm.** This is a proper rotation; the sign of y follows from both frames being
right-handed. `tools/build_cad.py` checks the result against the manual's drawing: the M3 holes land at (±24, ±18) mm,
the locating hole at (0, −16), the slot at (0, +23), the base at z = −47.0, the top at z = +13.0 and the connector
on −X. Livox's FOV model puts the −7° cone's apex 4.2 mm below the origin and the +52° cone's apex 0.6 mm below
it. The twin casts every ray from the origin, which is accurate to a few millimetres.
