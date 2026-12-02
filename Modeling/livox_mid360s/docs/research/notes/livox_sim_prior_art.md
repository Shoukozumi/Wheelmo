# Prior art for a Livox Mid-360S digital twin: Livox simulators, LiDAR realism models, placement metrics and validation

Scope note: "Mid-360" and "Mid-360S" are different Livox products. Every item below is labelled **[Mid-360]**, **[Mid-360S]** or **[generic]**. Research date: 2026-11-28. GitHub metadata (last push, licence, stars) was read from the GitHub API on that date.

## Q1. Which Livox simulators exist, and what does each one reproduce?

### Takeaway
I found only **one** public simulator that claims to model the **Mid-360S**: `gn10.mid360s`, an Isaac Sim 6.0.1 extension. It loads a file named `mid360.npy`, so it is really a Mid-360 pattern under a Mid-360S label. Every other simulator targets the **Mid-360**. Almost all of them replay Livox's recorded `mid360.csv` direction table from the official Gazebo plugin. The most complete realism models are `mathaimp/livox_gz_sim` (Gazebo Harmonic) and `hxyulin/mid360-sim` (Rust core with an Isaac Sim Warp adapter). For Isaac Sim / Isaac Lab, the closest things to drop-in options are `123tthh/Livox_MID360_IsaacSim` (native RTX `OmniLidar` emitter states, Isaac Sim 6.2/5.1) and OmniPerception's `LidarSensor` (a Warp ray caster with Isaac Lab examples). NVIDIA ships no official Livox RTX profile.

### Cited Findings

**Mid-360S vs Mid-360: what is known about the product difference**
- [Mid-360S] Livox's product page describes the Mid-360S as "rotating mirror hybrid-solid" with these figures: FOV 360° × 59°; minimum detection range 0.1 m; points at 0.1–0.2 m are output "for reference only" because accuracy is not guaranteed; 40 m typical range at 10 % reflectivity (25 °C); 100 m cut-off; 200,000 pts/s; 65 × 65 × 60 mm; 265 g; "active anti-interference design". The page also states that effective range varies with vertical FOV: shorter near the top, longer near the bottom. — [Livox Mid-360S page](https://www.livoxtech.com/mid-360s)
- [Mid-360S] A secondary source (reseller blog, not Livox) lists: vertical FOV −7° to +52°, a built-in ICM40609 IMU, 100BASE-TX, PTPv2/GPS sync, IP67, −20 to 55 °C, 6.5 W typical. It says Livox ROS Driver 2 release 1.2.6 added Mid-360S support, and it advises a migration test rather than assuming the Mid-360S is a drop-in replacement for the Mid-360. — [OpenELAB Mid-360S review](https://openelab.io/blogs/learn/livox-mid-360s-review-amr-ros2-slam)
- [Mid-360S] Retailer listings agree on 0.1 m blind zone, 200k pts/s, 10 Hz typical and 360° × 59°. One retailer lists 38 m at 10 % instead of 40 m. — [web search summary of tpi-livox.eu, sonnyrobotics, owlrobotics listings](https://tpi-livox.eu/products/mid360s.html)
- [Mid-360] The Mid-360 user manual (v1.0, 2023-01) gives:
  - FOV 360° × 59°, and both **repetitive and non-repetitive** scanning modes are selectable.
  - "Normal" and "Sensitive" detection modes. Sensitive improves detection of dark or bright targets, but "the noise rate may increase slightly".
  - Effective range falls toward the upper edge of the vertical FOV. A 10 % target is detectable to 40 m only near the lowest FOV border.
  - Reflectivity 0–150 maps to 0–100 % Lambertian and 151–255 means retro-reflective. Reflectivity has "large error" when the target is < 2 m away.
  - Points with no return are output as (0,0,0) in Cartesian mode or (0,θ,φ) in spherical mode.
  - Per-point 8-bit "tag" confidence flags cover "dragging noise between objects" and "rain, fog, dust".
  - IMU at 200 Hz by default.
  - Sync via IEEE 1588-2008 or GPS/PPS.

  — [Livox Mid-360 User Manual EN](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid360/Livox_Mid-360_User_Manual_EN.pdf)
- [Mid-360] Datasheet figures: range precision (1σ) ≤ 2 cm at 10 m and ≤ 3 cm at 0.2 m; angular precision (1σ) < 0.15°; 40 m at 10 % and 70 m at 80 % reflectivity (100 klx). — [Livox Mid-360 specs](https://www.livoxtech.com/mid-360/specs); conditions (80 % target, 25 °C) restated in [hxyulin/mid-360-sim realism.md](https://github.com/hxyulin/mid360-sim/blob/main/docs/realism.md)

**Official Livox simulator**
- [Mid-360 + older models] `Livox-SDK/livox_laser_simulation`:
  - MIT licence, last push 2023-11-20, ~352 stars. It targets ROS Melodic and Gazebo 9.
  - You pick the model by choosing a CSV in `scan_mode/`. Files include `HAP.csv`, `mid360.csv`, `avia.csv`, `horizon.csv`, `mid40.csv`, `mid70.csv` and `tele.csv`.
  - Parameters include `samples` (points per scan loop) and `downsample`.

  — [livox_laser_simulation](https://github.com/Livox-SDK/livox_laser_simulation)
- [Mid-360] According to an independent audit, the official `mid360.csv` is an 800,000-row table (4 nominal seconds at 200k/s) replayed modulo its size. It has "no analytical optics model or per-ray calibrated clock", and the xacro defaults to 24,000 samples at 10 Hz. — [hxyulin realism.md](https://github.com/hxyulin/mid360-sim/blob/main/docs/realism.md)
- [Mid-360] The official plugin's point clouds show a distortion that the community fork `fratopa/Mid360_simulation_plugin` "corrected". That fork is ROS Noetic / Gazebo 11, standalone (no Livox SDK or driver needed), supports custom message formats, and uses Gazebo `<noise type="gaussian">`. Last push 2024-01-29, ~213 stars, no licence file. — [fratopa/Mid360_simulation_plugin](https://github.com/fratopa/Mid360_simulation_plugin)
- [Mid-360] Other ROS 2 / Gazebo Classic ports exist:
  - [LihanChen2004/livox_laser_simulation_ros2](https://github.com/LihanChen2004/livox_laser_simulation_ros2): MIT, 2023-10.
  - [kotakondo/livox_laser_simulation_ros2](https://github.com/kotakondo/livox_laser_simulation_ros2): MIT, last push 2026-04-09.
  - [mit-acl/livox_laser_simulation_ros2](https://github.com/mit-acl/livox_laser_simulation_ros2): MIT, copy of kotakondo, 2026-10-20.
  - LCAS/livox_laser_simulation_ros2, credited in mathaimp's README.

  — GitHub API metadata

**Gazebo Harmonic (gz-sim 8)**
- [Mid-360, HAP] `mathaimp/livox_gz_sim`: MIT; created 2026-10-26, last push 2026-11-06; ROS 2 Jazzy + Gazebo Harmonic.
  - Pattern: Livox's recorded patterns from the official CSVs. Each frame takes the next rays, so coverage builds up over frames.
  - Output: driver-identical `PointCloud2` in the 26-byte `x y z intensity tag line timestamp` layout, or `livox_ros_driver2/CustomMsg`.
  - Per-point time: each frame is rendered as 5 time slices with offsets 0, 20 … 80 ms, so motion skew is reproduced.
  - Noise: datasheet range and angular noise. Range σ is 3 cm at 0.2 m, falling linearly to 2 cm at 10 m; angular error is 0.15°. Nearest-pixel quantisation (step/√12) is counted inside the angular budget.
  - False alarms: 1 ray in 10,000 returns a spurious near point with low reflectivity.
  - Reflectivity: taken from `<laser_retro>` on Livox's 0–255 scale.
  - Range drop-out vs reflectivity: a return is kept only within `40 m × (reflectivity/10)^0.27`, which gives 40 m at 10 % and 70 m at 80 %.
  - IMU: 200 Hz with ICM-40609 datasheet noise, at the manual's IMU position.
  - Performance: 2.7× real time for the Mid-360 on an RTX 3050 laptop.
  - Validation: FAST-LIO on a 47 m drive (HAP) stayed within 0.2 m of ground truth.
  - Limitations: single return, `tag` always 0, moving objects frozen within a slice.

  — [mathaimp/livox_gz_sim README](https://github.com/mathaimp/livox_gz_sim); [Open Robotics Discourse announcement](https://discourse.openrobotics.org/t/livox-gz-sim-livox-mid-360-and-hap-simulation-for-gazebo-harmonic/59418)
- [Mid-360] `ashduwihch/mid360_gazebo_harmonic`: MIT, ~19 stars; v0.1.0 2026-09-25, v0.2.0 2026-10-13; ROS 2 Humble + Gazebo Harmonic. Non-repetitive trajectory at 200k pts/s, 10 Hz, 20,000 rays/frame. It keeps `line`, `offset_time`, `tag` and `reflectivity`, and publishes PointCloud2, CustomMsg and IMU. Intersection is done with Embree in batches against Gazebo *collision* geometry. It supports static and dynamic models and **self-exclusion** of the robot's own body. — [ashduwihch/mid360_gazebo_harmonic](https://github.com/ashduwihch/mid360_gazebo_harmonic)
- [Mid-360] Many robot or competition stacks embed these plugins without adding a new sensor model, for example:
  - [Tfly6/Mid360_px4_sim_plugin](https://github.com/Tfly6/Mid360_px4_sim_plugin): ROS1/ROS2 Gazebo, 2026.
  - [KartikKrishnan05/livox-mid-360-simulation](https://github.com/KartikKrishnan05/livox-mid-360-simulation)
  - [LHRE docs](https://docs.lhre.org/autonomy/ros2/src/lhr_lidar_sim/)
  - [PickNik MoveIt Pro PR #1179](https://github.com/PickNikRobotics/moveit_pro_example_ws/pull/1179)

  — web search

**Isaac Sim / Isaac Lab**
- [Mid-360S, but uses the Mid-360 pattern] `tmcit-ararobo-2026a/gn10.mid360s`: "Isaac Sim Python Extension for Livox Mid-360S LiDAR".
  - Licence: Apache-2.0 per GitHub; the README says original code is MIT and NVIDIA-template parts are Apache-2.0. Created 2026-08-06, last push 2026-08-11, 0 stars.
  - Requires Isaac Sim 6.0.1 and ROS 2 Humble. It provides `usd/mid360s.usd` and an OmniGraph node that publishes PointCloud2 on `/livox/lidar`.
  - It uses an OmniPerception fork (Warp ray casting) as a submodule. `pattern_loader.py` loads `data/patterns/mid360.npy` and docstrings say "Load Livox Mid-360 scan pattern", so no Mid-360S-specific pattern is used.

  — [gn10.mid360s README and source](https://github.com/tmcit-ararobo-2026a/gn10.mid360s)
- [Mid-360] `123tthh/Livox_MID360_IsaacSim`: MIT; last push 2026-11-06. `main` targets Isaac Sim 6.2 and a branch targets 5.1.
  - "Petal" profile: native RTX `OmniLidar` with `scanType SOLID_STATE`, 40 emitter states × 20,000 emitters, `patternFiringRateHz` 10. It replays the "official 800,000 ordered Livox directions; four-second replay".
  - "Rotary approximation" profile: 40 fixed channels.
  - Both profiles use "ideal single returns, 0.1–70 m clipping, and no calibrated angle/range noise or reflectivity detection model".
  - Per-point time is `timestamp_ns + time_offset_ns` in 5 µs firing slots. `line = emitter_id % 4` is synthetic.
  - PointCloud2 uses the 26-byte driver layout. A 200 Hz IMU is included.
  - Validation is structural and runtime only: on an RTX 5090, 244/244 clouds and 4,880/4,880 IMU messages were delivered.

  — [123tthh/Livox_MID360_IsaacSim](https://github.com/123tthh/Livox_MID360_IsaacSim)
- [Mid-360] `hxyulin/mid360-sim`: Rust core; Apache-2.0 per GitHub ("MIT OR Apache-2.0" in the README); created 2026-10-21, last push 2026-10-23, 0 stars.
  - Adapters: Isaac Sim (Warp GPU extension), MuJoCo (Python) and Gazebo Harmonic (C++).
  - Output: Livox CustomMsg / timed PointCloud2 via rclrs.
  - Rays: 200,000 rays/s in 4 interleaved lanes, each with its own emission time ("rolling" acquisition). Consumers own deskewing.
  - Effects: seeded Gaussian range noise, bias and independent drop-out; optional angular perturbation applied *before* intersection, so it affects edge occlusion; optional uncalibrated "diffuse dropout" with survival probability = reflectance × incidence term.
  - Motion test: rolling acquisition cut MuJoCo range RMS from 5.666 mm to 0.294 mm against an analytic room reference.
  - Speed: the Warp loop runs at 18.07× real time on an RTX 5090 (static room, headless).
  - The author states it is "an empirical approximation, not a calibrated Livox hardware emulator".

  — [hxyulin/mid360-sim README](https://github.com/hxyulin/mid360-sim); [realism.md](https://github.com/hxyulin/mid360-sim/blob/main/docs/realism.md); [status.md](https://github.com/hxyulin/mid360-sim/blob/main/docs/guide/status.md)
- [Mid-360 + Avia, Horizon, HAP, Mid-40/70, Tele] OmniPerception `LidarSensor` (CoRL 2025, "Omnidirectional Collision Avoidance for Legged Locomotion"):
  - GPU (Warp) lidar supporting IsaacGym, Genesis, MuJoCo, Isaac Sim and **Isaac Lab**. The repo has `example/isaaclab/...` with custom `ray_caster/patterns`.
  - Claims "self-occlusion support" and "noise simulation".
  - Speed: "250 ms per step for 4,096 environments with 20,000 rays each (RTX 4090)".
  - Last push 2025-11-05, ~542 stars.
  - Licence conflict: the GitHub API shows no licence, but the README badge and gn10.mid360s's notices say MIT.

  — [aCodeDog/OmniPerception](https://github.com/aCodeDog/OmniPerception)
- [generic] Isaac Lab's built-in `RayCaster` offers a regular-grid `LidarPatternCfg` (channels, FOV ranges, horizontal resolution) and accepts custom pattern functions that return `(ray_starts, ray_directions)` tensors. It has no Livox pattern. — [Isaac Lab Ray Caster docs](https://isaac-sim.github.io/IsaacLab/main/source/concepts/sensors/ray_caster.html); [isaaclab.sensors.patterns API](https://isaac-sim.github.io/IsaacLab/main/source/api/lab/isaaclab.sensors.patterns.html)
- [Mid-360] Isaac Sim RTX lidar, GitHub Discussion #685 (June–August 2026):
  - A user had replicated the Mid-360 with the **PhysX** LiDAR template and recorded azimuth/zenith data, but struggled with RTX.
  - NVIDIA staff said: "The RTX LiDAR API does support non-repetitive firing patterns" via `emitterStateArrays` with `stateResolutionStep=1`, recommended extracting per-frame patterns from real recordings and averaging across cycles, and noted that Isaac Sim 5.1 does not enable multi-tick rendering by default (fixed in 6.0+).
  - There is a 5 MiB per-prim emitter-state budget (about 65 states). The user hit a CUDA crash with ROS 2 helpers.
  - The discussion closed without official Livox support.

  — [isaac-sim/IsaacSim Discussion #685](https://github.com/isaac-sim/IsaacSim/discussions/685)
- [Mid-360] NVIDIA forum threads report there is no official Mid-360 profile. One user "managed to create a config that mimics the non repetitive scan in Isaac Sim 5.0". Another thread requesting non-repetitive scanning support was closed for inactivity. — [NVIDIA forum: Livox MID360](https://forums.developer.nvidia.com/t/livox-mid360/283074); [NVIDIA forum: Support for Non-repetitive Scanning LiDARs](https://forums.developer.nvidia.com/t/support-for-non-repetitive-scanning-lidars/353535); also [Project-Kratos-28/Auto_Isaac_Sim](https://github.com/Project-Kratos-28/Auto_Isaac_Sim), which approximates the Mid-360 with a re-specified generic RTX lidar.

**MuJoCo, Unity, Choreonoid and others**
- [Mid-360, Avia, HAP, etc.] `MuJoCo-LiDAR` (now `discoverse-dev/MuJoCo-LiDAR`, formerly TATP-233): MIT; ~189 stars; last push 2026-09-16.
  - Backends: CPU (`mj_multiRay`), Taichi, JAX/MJX and Warp; "1M+ rays/sec on GPU".
  - Livox patterns are shipped as pattern files (`scan_mode/mid360.npy`, `avia.npy`, `HAP.npy`, …) plus `scan_gen_livox_ti.py`. ROS1/ROS2 examples are included.

  — [MuJoCo-LiDAR](https://github.com/discoverse-dev/MuJoCo-LiDAR)
- [Mid-360 + others] `Field-Robotics-Japan/UnitySensors` (Apache-2.0, ~334 stars) lists Livox Avia, Horizon, Mid40, Mid70, Tele, HAP and Mid360. — [UnitySensors](https://github.com/Field-Robotics-Japan/UnitySensors)
- [Mid-360] Choreonoid has a `LivoxMid360` plugin built on its GL vision simulator. Its docs do not say how the pattern is generated or whether noise is modelled. — [Choreonoid LivoxMid360 Plugin](https://www.choreonoid.org/en/documents/latest/plugins/livox-mid360-plugin.html)
- [Mid-360, Avia] MARSIM ("light-weight point-realistic simulator for LiDAR-based UAVs", HKU MaRS): GPL-2.0; last push 2025-10-25. Ships launch files for Mid-360 and Avia, has an optional GPU mode and a ROS 2 branch. Paper: arXiv 2211.10716. — [hku-mars/MARSIM](https://github.com/hku-mars/MARSIM)
- [Mid-360] `livox_ros_driver2` (last push 2026-09-21) and `Livox-SDK2` define the `CustomMsg` and PointCloud2 formats that sim plugins imitate. hxyulin vendors the CustomMsg definitions from the driver under MIT. — [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2); [hxyulin NOTICE.md](https://github.com/hxyulin/mid360-sim/blob/main/NOTICE.md)

### Inferences
- **Nothing on the public record models the Mid-360S as distinct from the Mid-360.** The only Mid-360S-labelled simulator reuses `mid360.npy`. If the Mid-360S scan pattern or optics differ (unknown, see Gaps), every existing pattern file is at best a proxy. A Mid-360S twin will have to be checked against a real Mid-360S capture.
- **Best parts to reuse for an Isaac Lab twin:**
  1. Ray directions. Start from Livox's MIT-licensed `mid360.csv` (via OmniPerception, MuJoCo-LiDAR or the official repo). Replace it later with a pattern recorded from our own Mid-360S, as NVIDIA staff suggested.
  2. Ray casting. Use the OmniPerception Isaac Lab `LidarSensor` / custom RayCaster pattern, or hxyulin's Warp adapter, which is per-ray timed and does self-occlusion with dynamic partitions.
  3. Noise and drop-out. Port mathaimp's simple, datasheet-anchored model: range σ 3 cm at 0.2 m falling to 2 cm at 10 m, 0.15° angular error, false-alarm rate 1e-4, and range limit `40·(ρ/10)^0.27`.
  4. Output format. Copy the 26-byte PointCloud2 and CustomMsg layout used by mathaimp and 123tthh so that FAST-LIO / Point-LIO runs unchanged.
- **Self-exclusion is the wrong default for a mounting study.** Some plugins exclude the robot's own body from ray hits (for example ashduwihch). For a wheelchair placement study, the wheelchair, occupant and attendant must be **in** the hit set.
- **RTX `OmniLidar` vs Warp ray casting.** 123tthh shows native RTX `OmniLidar` emitter states work in Isaac Sim 6.2. For batch placement sweeps, though, a Warp ray caster (OmniPerception or hxyulin) is likely easier: it is deterministic, needs no renderer, and parallelises many candidate poses.

### Gaps
- I found **no published Mid-360S scan-pattern file, analytic model, or simulator built on Mid-360S measurements**, and no Livox statement on whether the Mid-360S pattern is identical to the Mid-360's. Not checked: the Mid-360S user manual and Livox-SDK2 release notes. They should be read to see whether the point rate, line count, frame timing or tag semantics changed.
- I found no Livox-specific implementations in CARLA, AirSim, Webots or Genesis core (GitHub code search for "livox" in the Genesis and IsaacLab repos returned nothing). Genesis and MuJoCo coverage comes only through OmniPerception and MuJoCo-LiDAR.
- Not verified: whether Isaac Lab's stock `RayCaster` can hit dynamic or articulated meshes (wheelchair, humans) in the version we use. Historically it was documented as limited to static meshes. Check this before relying on it.
- Not verified: MARSIM's noise model and how it generates its Mid-360 pattern. I did not read the code or paper.

## Q2. Is there an analytic model of the Mid-360 non-repetitive pattern, or does everyone replay pattern files?

### Takeaway
Almost everyone replays Livox's recorded `mid360.csv` (800,000 directions, about 4 s at 200k/s) or a NumPy copy of it. The one analytic model I found is community work in `hxyulin/mid360-sim`, not peer-reviewed. It is a **4-lane Fourier model**: per lane, azimuth = spin + Fourier correction and elevation = a Fourier series in two carrier phases. It was fitted to the official CSV (lane RMS 0.013–0.056°) and to a 300 s stationary capture of a real Mid-360 (held-out median 0.083°, RMS 0.128°, p95 0.251°), with carriers of about 181.004 Hz (azimuth) and 9.808 Hz (elevation). It also found that the real sensor does **not** repeat on the official table's cycle.

### Cited Findings
- [Mid-360] Pattern-file replay is the norm. The official plugin uses `scan_mode/mid360.csv` ([livox_laser_simulation](https://github.com/Livox-SDK/livox_laser_simulation)), and so do:
  - mathaimp ("Livox's recorded scan patterns … The idea of sampling a recorded pattern is theirs") — [livox_gz_sim](https://github.com/mathaimp/livox_gz_sim)
  - 123tthh ("Official 800,000 ordered Livox directions; four-second replay") — [Livox_MID360_IsaacSim](https://github.com/123tthh/Livox_MID360_IsaacSim)
  - MuJoCo-LiDAR (`scan_mode/mid360.npy`) — [MuJoCo-LiDAR](https://github.com/discoverse-dev/MuJoCo-LiDAR)
  - gn10.mid360s (`mid360.npy`) — [gn10.mid360s](https://github.com/tmcit-ararobo-2026a/gn10.mid360s)
- [Mid-360] The official table "provides no analytical optics model or per-ray calibrated clock". — [hxyulin realism.md](https://github.com/hxyulin/mid360-sim/blob/main/docs/realism.md)
- [Mid-360] The fit to the official table used four interleaved lanes, rational clocks of 2189/12 Hz and 10 Hz, and 22 Fourier pairs per lane and angle (2,880 bytes of coefficients). It was trained on 10,812 points from the first 2 s and validated on the remaining 400,000 points. Lane RMS was 0.05594, 0.01312, 0.01312 and 0.05595°, max 0.15549°. — [hxyulin realism.md](https://github.com/hxyulin/mid360-sim/blob/main/docs/realism.md)
- [Mid-360] Hardware fit: a 300 s stationary capture of one real Mid-360, with returns ≥ 2 m and tag = 0, and disjoint training, phase-calibration and validation packets. Results:
  - 30–300 s held-out: 410,741 rays, median 0.0831°, RMS 0.1282°, p95 0.2512°.
  - Measured carriers were ~+181.004 Hz azimuth and 9.80787 Hz elevation, with "no exact 12-second recurrence".
  - The author warns that this is "conditional reconstruction … not blind prediction", that it covers one device and one session, and that a constant clock loses phase over time.

  — [hxyulin hardware-fit.md](https://github.com/hxyulin/mid360-sim/blob/main/docs/hardware-fit.md); [realism.md](https://github.com/hxyulin/mid360-sim/blob/main/docs/realism.md)
- [Mid-360] The default "nominal" runtime profile uses a 181 Hz spin and a 642697/65521 Hz sweep, with an 18.2-hour common cycle and integer modular phase to avoid float drift. — [hxyulin patterns.md](https://github.com/hxyulin/mid360-sim/blob/main/docs/guide/patterns.md)
- [Mid-360] The Mid-360 point format has a `line` field of 0–3 (four lines). 123tthh notes that "the official table lacks physical laser IDs", so `line = emitter_id % 4` is synthetic. — [123tthh README](https://github.com/123tthh/Livox_MID360_IsaacSim); [mathaimp README](https://github.com/mathaimp/livox_gz_sim) (line = point index % 4)
- [Mid-360] Livox says the Mid-360 "works normally without rotating internal electronic devices such as the transmitter and receiver" and has both repetitive and non-repetitive modes. — [Mid-360 User Manual](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid360/Livox_Mid-360_User_Manual_EN.pdf). [Mid-360S] Livox calls the Mid-360S "rotating mirror hybrid-solid". — [Livox Mid-360S page](https://www.livoxtech.com/mid-360s)
- [Mid-360] NVIDIA recommends extracting per-frame patterns from real recordings and averaging across cycles when building RTX emitter states. — [Discussion #685](https://github.com/isaac-sim/IsaacSim/discussions/685)
- [Mid-360] Livox publishes the Mid-360's FOV coverage over integration time (similar to a 32-line spinning lidar at 0.1 s; about 70 % at 0.5 s) and an "average angular gap" curve. Coverage is defined as C = illuminated area / total FOV area. — [Mid-360 User Manual](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid360/Livox_Mid-360_User_Manual_EN.pdf)

### Inferences
- For a **mounting-position study**, ray-direction fidelity of about 0.1–0.2° is far below what affects coverage or blind-spot metrics. Replaying `mid360.csv` is adequate, provided the twin respects the 10 Hz frame slicing and accumulates frames when studying integration time.
- For a **one-to-one Mid-360S twin**, the most defensible route is to record our own Mid-360S stationary capture in spherical mode (so no-return rays keep their θ,φ; see Q5) and either:
  - (a) replay it as a pattern table, or
  - (b) fit hxyulin's 4-lane Fourier structure to it. Their open-source fitter takes a CSV of directions.

  The Livox coverage-vs-integration-time and angular-gap curves are cheap acceptance checks for any pattern.
- Clock and phase matter only if we compare the sim to a real recording point by point. For statistical comparison (density, coverage), any phase is fine.

### Gaps
- I found no peer-reviewed paper deriving the Mid-360 (or Mid-360S) optics analytically: mirror geometry, emitter elevation angles, motor rates. The Risley-prism models published for older Livox units (Mid-40/Avia) do not apply directly; I did not verify their equations in this session.
- Unknown: whether the Mid-360S uses the same carrier frequencies, four lanes and pattern as the Mid-360.

## Q3. Which LiDAR realism models apply to a ray-cast simulator, and which matter for a mounting study vs SLAM?

### Takeaway
Simple datasheet-anchored models are well established and cheap. These are: Gaussian range noise that varies with distance, angular jitter, a reflectivity- and range-dependent detection limit, false alarms, and per-point timestamps for motion distortion. Learned raydrop and intensity models (LiDARsim, RINet) give better sim-to-real transfer for perception training, but need real data. Measured Mid-360 behaviour (35 units vs a Leica P40) stays within ±2 cm at 10 m. It does show an incidence-angle-related, step-like Z error at about 10–12 m and direction-dependent bias. For a mounting study, the effects that matter are geometry: FOV limits, blind zone, self- and body-occlusion, effective range vs elevation and reflectivity, and drop-out on dark or specular surfaces. Range noise and motion distortion matter mainly for SLAM.

### Cited Findings
**Mid-360-specific measured behaviour**
- [Mid-360] Mitka & Klapa (ISPRS Archives XLVIII-1/W6-2025, GEOBENCH 2025, peer-reviewed) tested **35 Mid-360 heads**:
  - Setup: six angular poses per head, 3 × 2M points per pose. Each cloud was registered to a Leica P40 TLS reference, compared cloud-to-cloud (C2C) with X/Y/Z decomposition, and rasterised on a 0.25 m grid on walls and ceiling.
  - All units were "within the manufacturer-declared range" (±2 cm at 10 m).
  - A step-like Z error appeared "most often at a distance of 10–12 m" for all heads. Its likely cause is "the dependence of error magnitude on the incidence angle of the beam". The authors warn it could produce a "banana" error in mobile mapping.
  - Error characteristics differed by horizontal scan direction.
  - The authors recommend directional error analysis and including incidence angle in calibration.

  — [Mitka & Klapa 2025, ISPRS Archives](https://isprs-archives.copernicus.org/articles/XLVIII-1-W6-2025/147/2025/isprs-archives-XLVIII-1-W6-2025-147-2025.pdf)
- [Mid-360] The manual notes:
  - Reflectivity is unreliable below 2 m.
  - Effective range shrinks toward the top of the vertical FOV.
  - Points carry tags for "dragging noise between objects" (mixed or edge points) and atmospheric particles.
  - "Sensitive" mode raises detection of dark targets at the cost of a slightly higher noise rate.
  - Dust and stains on the optical window degrade performance.

  — [Mid-360 User Manual](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid360/Livox_Mid-360_User_Manual_EN.pdf)
- [Mid-360S] 0.1–0.2 m points are "for reference only", and low-reflectivity, thin or small targets at 0.1–1 m "may not perform well". — [Livox Mid-360S page](https://www.livoxtech.com/mid-360s); [OpenELAB review](https://openelab.io/blogs/learn/livox-mid-360s-review-amr-ros2-slam)
- [Mid-360] The 0.15° angular precision and 2 cm range precision are "test conditions/bounds, not a complete probability distribution". The detection-range spec "does not uniquely identify an inverse-square detection law, incidence curve or stochastic dropout model". — [hxyulin realism.md](https://github.com/hxyulin/mid360-sim/blob/main/docs/realism.md)
- [Livox Mid-40, older] For Livox sensors, very strong returns saturate the receiver and very weak returns lower SNR, and both degrade ranging. Loam_livox filters points by incidence angle. — [Loam_livox, Lin & Zhang, arXiv 1909.06700](https://arxiv.org/pdf/1909.06700)

**Generic realism models**
- [generic] LiDARsim (Manivasagam et al.):
  - Models raydrop as binary classification on a 2D polar grid. Raydrop is a function of "material reflectance, incidence angle, range, beam bias".
  - Splits it into *random* raydrop (sensor noise) and *physical* raydrop (e.g. glass gives no return).

  — [LiDARsim, arXiv 2006.09348](https://arxiv.org/pdf/2006.09348)
- [generic] RINet ("Learning to Simulate Realistic LiDARs") predicts raydrop masks and per-point intensity from RGB. It captures dropped points on glass and strong returns on licence plates. Segmentation models trained on its output transferred better to real Waymo data than plain CARLA ray casting or random drop-out. — [arXiv 2209.10986](https://arxiv.org/pdf/2209.10986)
- [generic] Standard lidar models often omit rolling shutter, distance-dependent intensity fall-off, incidence-angle attenuation and laser-power variation. A 2025 paper models these to improve intensity accuracy. — [web search summary of arXiv 2507.12489](https://web3.arxiv.org/pdf/2507.12489)
- [generic] An analytic time-of-flight model (late-2025 preprint) covers blooming, echo pulse width and ambient light, with parameters from optical lab measurements. — [web search summary of arXiv 2512.05932](https://arxiv.org/html/2512.05932v1)
- [generic] Haider et al. (Sensors 2022) conclude that the full signal-processing chain and real-sensor imperfections must be modelled to get simulation results close to the real device. — [Haider et al. 2022, doi:10.3390/s22197556](https://doi.org/10.3390/s22197556)
- [generic] Motion distortion of scanning lidars: in frame-by-frame validation, a deterministic (per-point time) approach matched real measurements better than an analytical correction when the ego yaw rate changed quickly. — [IEEE 10401922, "Modeling of Motion Distortion Effect of Scanning LiDAR Sensors for Simulation-Based Testing"](https://ieeexplore.ieee.org/document/10401922/)

**Livox-sim implementations of these effects**
- [Mid-360] mathaimp uses:
  - range σ 3 cm @0.2 m falling linearly to 2 cm @10 m;
  - angular 0.15° (1σ, including pixel quantisation);
  - false alarm 1e-4 per ray (a spurious near point of low reflectivity);
  - reflectivity-dependent max range `40·(ρ/10)^0.27`;
  - per-point time from 5 slices per frame.

  — [livox_gz_sim](https://github.com/mathaimp/livox_gz_sim)
- [Mid-360] hxyulin implements:
  - seeded Gaussian range noise, bias and independent drop-out (invariant to batching);
  - "below-minimum surfaces occlude farther surfaces", i.e. blind-zone occlusion is kept;
  - angular perturbation applied *before* intersection, so noise affects edge occlusion;
  - optional reflectance × incidence survival-probability drop-out (uncalibrated);
  - deterministic packet delay, jitter and loss.

  Not yet implemented, pending measurements: calibrated material response, beam footprint, correlated noise, temperature variation. — [hxyulin realism.md](https://github.com/hxyulin/mid360-sim/blob/main/docs/realism.md); [status.md](https://github.com/hxyulin/mid360-sim/blob/main/docs/guide/status.md)
- [Mid-360] 123tthh: no noise, no reflectivity model, single return, 0.1–70 m clipping. — [Livox_MID360_IsaacSim](https://github.com/123tthh/Livox_MID360_IsaacSim)

**Wheelchair-specific occlusion evidence**
- [generic] A review of smart wheelchairs notes that the user's feet, which sit in front of the chair, occlude "one of the most critical regions for navigation". It suggests mounting sensors above or outside those areas, at the cost of a larger chair. — [arXiv 1809.00291](https://arxiv.org/pdf/1809.00291)
- [generic] An autonomous wheelchair study used a software filter on LiDAR data to hide the user's legs from the scan. — [Sci. Rep. 2024, s41598-024-56357-y](https://www.nature.com/articles/s41598-024-56357-y)
- [generic] A WPI wheelchair design study mounted its LiDAR between the handles. Its collision results were worse than the sonar-only design, which the authors attributed to mounting height. — [WPI LightSight design study](https://users.wpi.edu/~gpageviolette/DOC/STEM/DesignStudy.pdf)

### Inferences
Priority of realism effects.

**For a mounting-position study** (coverage, blind spots, occlusion by wheelchair, occupant and attendant), in order:
1. Exact FOV limits (−7° / +52° and the 360° azimuth), the sensor pose, and housing / mounting-bracket geometry.
2. Self-occlusion by articulated, posed bodies: wheelchair frame, wheels, footrests, occupant's legs and feet, attendant.
3. The 0.1 m minimum range, with near surfaces still occluding far ones (as hxyulin does).
4. Effective range vs elevation angle and target reflectivity. Use mathaimp's `40·(ρ/10)^0.27` as a placeholder and assign low reflectivity to dark clothing and black frames.
5. Physical drop-out on glass, chrome and black surfaces.
6. Pattern density over the integration window used by the downstream obstacle detector.

2 cm range noise, 0.15° jitter and motion distortion barely change coverage or blind-spot volumes. They can be off, or set to datasheet values, for the study.

**For SLAM / localisation realism**, these move to the top:
- per-point timestamps (5 µs slots) and rolling acquisition, so deskew is exercised;
- IMU noise and the LiDAR–IMU extrinsic;
- range noise and its incidence-angle dependence (Mitka & Klapa's step-like error);
- mixed / dragging points at edges;
- false alarms and the `tag` field.

**Ground blind zone (inference).** The −7° lower FOV edge gives a ground blind radius of about h / tan 7° ≈ 8.1 × h for a level, upright mount at height h. For example, about 8 m at 1 m height. This uses the r = h / tan|θ_min| relation from the roadside benchmark under Q4. It is the main reason robots tilt or invert the Mid-360. Inverted mounts appear in [123tthh](https://github.com/123tthh/Livox_MID360_IsaacSim) (180° roll on Unitree G1) and Mid-360S navigation repos found on GitHub. The twin must therefore model mount roll and pitch exactly.

**Mixed pixels.** Livox flags "dragging noise between objects" in the tag. Mixed pixels are therefore a real Mid-360 artefact worth an optional model: interpolate the range between foreground and background when a beam footprint straddles an edge. Thin wheelchair parts (spokes, footrest tubes) are where it would show.

### Gaps
- I found no measured Mid-360 or Mid-360S data on:
  - drop-out probability vs incidence angle or reflectivity;
  - beam divergence or footprint (hxyulin explicitly warns against using the safety-footnote emission angle as the footprint);
  - multi-return behaviour (all sims are single-return);
  - near-range (< 0.2 m) noise statistics;
  - ego-housing or window returns.

  These need bench measurement.
- I could not confirm the LiDARsim / RINet quantitative results from the full papers in this session; only their methods are cited.
- Not found: any wheelchair-specific LiDAR mounting study comparing positions quantitatively.

## Q4. What methods and metrics do published LiDAR placement / mounting-optimisation studies use?

### Takeaway
Published studies optimise placement with surrogate metrics computed in simulation:
- volumetric coverage of a region of interest (ROI) and the volume of the largest non-detectable subspace;
- voxel-level unique coverage, overlap and angular diversity;
- information-theoretic metrics: entropy reduction over probabilistic occupancy (S-MIG), semantic occupancy (M-SOG) and perception entropy;
- point density on targets at given distances;
- blind-spot radius or volume around the vehicle.

Optimisers include genetic algorithms, artificial bee colony, CMA-ES, Bayesian optimisation and PSO. Almost all are automotive or roadside. No wheelchair-specific optimisation study was found.

### Cited Findings
- [generic] Hu et al., CVPR 2022, "Investigating the Impact of Multi-LiDAR Placement on Object Detection for Autonomous Driving": an "easy-to-compute information-theoretic surrogate metric" evaluated in CARLA. Placement causes "up to 10% performance discrepancy in terms of average precision". Code: github.com/HanjiangHu/Multi-LiDAR-Placement-for-3D-Detection. — [arXiv 2105.00373](https://arxiv.org/abs/2105.00373); [CVF open access](https://openaccess.thecvf.com/content/CVPR2022/html/Hu_Investigating_the_Impact_of_Multi-LiDAR_Placement_on_Object_Detection_for_CVPR_2022_paper.html)
- [generic] Place3D (Li, Kong, Hu, Xu, Huang; NeurIPS 2024 spotlight): introduces the Surrogate Metric of Semantic Occupancy Grids (M-SOG). It describes Hu et al.'s metric as S-MIG ("reduction of the entropy") and optimises placements with CMA-ES. Full pipeline code at github.com/ywyeli/Place3D. — [arXiv 2403.17009](https://arxiv.org/abs/2403.17009v1); [Place3D GitHub](https://github.com/ywyeli/Place3D)
- [generic] Perception Entropy (Ma, Liu, Li 2021): a conditional-entropy metric for camera and LiDAR configurations. — [arXiv 2104.06615](https://arxiv.org/abs/2104.06615)
- [generic] A LiDAR perception-entropy metric based on vehicle-grid occupancy probability reported correlation > 0.98 with detection ground truth and +25 % recall for an RS-32 after optimisation. — [arXiv 2407.17942](https://arxiv.org/abs/2407.17942v1)
- [generic] A unified camera–LiDAR information-theoretic surrogate, validated in CARLA. — [arXiv 2310.05245](https://arxiv.org/pdf/2310.05245.pdf)
- [generic] Liu, Arief & Zhao, "Where Should We Place LiDARs on the Autonomous Vehicle? An Optimal Design Approach":
  - cost is a volume-to-surface-area ratio;
  - min-max formulation that minimises the largest non-detectable subspace;
  - solved with an Artificial Bee Colony algorithm.

  — [arXiv 1809.05845](https://arxiv.org/abs/1809.05845v2)
- [generic] Roadside multi-LiDAR placement (Sensors 2023, 23(21):8808): a voxel grid, genetic-algorithm chromosomes for positions and directions, and 2-opt local refinement. The objective is "minimizing blind spots while maximizing point density". — [PMC10648245](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC10648245/)
- [generic] Multi-LiDAR mount configuration as mixed discrete–continuous constrained optimisation (Symmetry 2026, 18(5):876): scores voxel-level unique coverage, overlap and angular diversity, compared across Bayesian optimisation, GA and PSO, in a physics-based simulation. — [MDPI Symmetry](https://www.mdpi.com/2073-8994/18/5/876)
- [generic] Blind-spot estimation with scenario-based simulation and random reference sensors: a roof-mounted LiDAR had a mean near-field blind-spot radius of 1.41 m vs 1.93 m when grille-mounted. The lower mount was also occluded more often by traffic. — [arXiv 2402.00467](https://arxiv.org/pdf/2402.00467)
- [generic] Roadside benchmark (MR-LiDAR): near-field blind-zone radius r = h / tan(|θmax|). Raising the sensor enlarges the blind zone but shortens ground-return occlusion shadows. Far-field point counts barely changed between 1.5 and 2.5 m heights. — [arXiv 2605.24777](https://arxiv.org/pdf/2605.24777)
- [generic] An orchard UGV negative-obstacle study found that tilting the LiDAR 40° cut the ground blind spot from 3 m to 0.21 m. — [PMC11679008](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC11679008/)
- [generic] Occlusion-aware visibility coverage for stop-and-scan LiDAR mapping (Sensors 2026, 26(17):5430): a line-of-sight model beat a proximity-disk model, raising coverage from ~77 % to ~84–85 % with one or two extra scans. — [MDPI Sensors](https://www.mdpi.com/1424-8220/26/17/5430)
- [generic] 2-D sensory coverage with obstacle occlusion is NP-hard; polynomial-time approximations with bounds exist. — [arXiv 2405.15100](https://arxiv.org/abs/2405.15100)
- [Mid-360] Livox's own coverage metric is C = illuminated area / total FOV area, plotted against integration time, plus the average angular gap. — [Mid-360 User Manual](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid360/Livox_Mid-360_User_Manual_EN.pdf)

### Inferences
A metric set for the wheelchair study, adapted from the above:
1. **Near-field blind-zone volume or footprint.** The ground-plane area, and the volume up to obstacle height, within an ROI around the chair (e.g. 0–3 m) that receives no return within T seconds of integration (T = 0.1, 0.5, 1 s). Compute it with and without occupant and attendant.
2. **ROI coverage fraction** over voxels (e.g. 5–10 cm), following the voxel-coverage idea of the roadside, Symmetry and Liu et al. studies.
3. **Point density on standard obstacles** at set distances and bearings (curb, step-down, door frame, pedestrian legs, 10 % and 80 % targets). This is the "point density over distance" idea.
4. **Self-occlusion fraction**: the share of emitted rays hitting wheelchair, occupant or attendant, split by body. Also report the angular sectors lost.
5. **Largest undetectable connected subspace**, following Liu et al.'s min-max.
6. Optionally an **occupancy-entropy metric** (S-MIG / M-SOG style) if a learned perception stack is used later.

Run the metrics over occupant postures and attendant positions (a scenario distribution, as in the blind-spot paper) rather than a single static pose. Optimise with CMA-ES or Bayesian optimisation over a small set of feasible mounting locations.

### Gaps
- No placement study for wheelchairs or other personal mobility devices was found, and none that models an occupant or attendant as occluders.
- No published placement study specific to the Mid-360 or other non-repetitive Livox sensors was found. All the metrics above were developed for spinning, repetitive lidars. The dependence on integration time is unique to non-repetitive patterns and is not addressed by those papers.

## Q5. How are simulated LiDARs validated against real ones, and what would a bench protocol for a Mid-360S twin look like?

### Takeaway
Published validation compares real and simulated sensors at several levels:
- signal / time domain;
- point-cloud level: point positions, range-error histograms, cloud-to-cloud or Chamfer distance, point density over distance, often scored with MAPE;
- downstream / object level: detection or SLAM metrics.

Tests are usually done under standard target set-ups (e.g. ASTM E3125-17) or in a measured lab referenced to a TLS. Point density over distance (DSS score) is a recent lightweight method. Chamfer distance is only moderately sensitive to density changes. For a Mid-360S twin, a practical bench protocol combines four parts:
- a TLS- or tape-measured room twin;
- static captures in spherical mode, so drop-outs keep their directions;
- per-ray range-error and drop-out statistics vs distance, incidence and reflectivity, using matte reference boards;
- pattern-coverage-vs-integration-time checks, and one motion run for timestamps and deskew.

### Cited Findings
- [generic] Haider et al. 2022 validated against real data in the time domain and at point-cloud level, in the lab and on a proving ground, using defined KPIs. They noted that intensity units differ between model and tools. — [Sensors 22(19):7556](https://doi.org/10.3390/s22197556)
- [generic] Haider et al. 2023 used the ASTM E3125-17 standard procedure on a MEMS automotive lidar and its model. Agreement was good at point-cloud and object level, with object-level MAPE of about 2.0 % and 1.0 %. — [Sensors 23(6):3113](https://doi.org/10.3390/s23063113)
- [generic] Parallel-raycasting lidar simulators were validated by checking the primary signal against the real sensor or measuring error between real and synthetic point positions, with a calibration procedure against a commercial lidar. — [Sensors 20(24):7186](https://mdpi.com/1424-8220/20/24/7186/html)
- [generic] A rain and fog lidar model used MAPE at time-domain and point-cloud levels. — [Sensors 23(15):6891](https://doi.org/10.3390/s23156891)
- [generic] Warwick (Khastgir et al. 2022) proposes histogram comparison of real vs simulated point clouds and notes that Chamfer distance is a common point-by-point approach. — [WRAP](https://wrap.warwick.ac.uk/id/eprint/164741/1/WRAP-Validating-simulation-environments-for-automated-driving-systems-Khastgir-2022.pdf)
- [generic] Degenstein et al., ITSC 2026, "A Lightweight Method for Validating Simulated LiDAR Configurations Based on Point Density over Distance":
  - Method: count points inside the 3D boxes of a pedestrian and a car moving away from the sensor, in 1 m range bins; compute a Density Similarity Score (DSS) = 1 − MAPE, clipped to [0, 1].
  - Comparison: CARLA vs a real RoboSense Ruby Plus. A uniform-beam config scored 0.21 / 0.27; datasheet vertical angles scored 0.56 / 0.71.
  - The paper cites Ali et al.: Chamfer distance is only moderately sensitive to density changes.
  - Limitations: geometry only, with no intensity, noise or multi-echo.

  — [arXiv 2611.27379](https://arxiv.org/html/2611.27379)
- [generic] A motion-distortion model was validated frame by frame against real clouds under yaw manoeuvres. — [IEEE 10401922](https://ieeexplore.ieee.org/document/10401922/)
- [Mid-360] Mitka & Klapa's protocol:
  - Fixed tripod and photogrammetric turntable; six head orientations; 3 × 2M points per pose.
  - Reference spheres and targets; registration to a Leica P40 TLS cloud (ICP with a 0.04 m search distance, 70 % overlap, 500 iterations).
  - C2C distance split into X/Y/Z; walls and ceiling rasterised at 0.25 m; error plotted vs distance.
  - Sphere fitting was weak on Livox data (0.10 m spheres).

  — [ISPRS Archives 2025](https://isprs-archives.copernicus.org/articles/XLVIII-1-W6-2025/147/2025/isprs-archives-XLVIII-1-W6-2025-147-2025.pdf)
- [Mid-360] hxyulin separates three questions:
  - "Does the scan resemble hardware?": angular fit, clocks and coverage against a stationary capture.
  - Motion fidelity: MoCap replay in an exact room.
  - Consumer compatibility: LIO and ROS message delivery.

  It warns that each accuracy number answers a different question. — [hxyulin validation.md](https://github.com/hxyulin/mid360-sim/blob/main/docs/guide/validation.md)
- [Mid-360] mathaimp validated downstream: FAST-LIO odometry within 0.2 m of ground truth over 47 m (HAP). — [livox_gz_sim](https://github.com/mathaimp/livox_gz_sim)
- [Mid-360] The real sensor reports no-return rays as (0,0,0) in Cartesian mode or (0,θ,φ) in spherical mode. — [Mid-360 User Manual](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid360/Livox_Mid-360_User_Manual_EN.pdf). hxyulin notes that with Cartesian data "zero returns have no direction; coverage behind missing returns cannot be validated". — [hxyulin hardware-fit.md](https://github.com/hxyulin/mid360-sim/blob/main/docs/hardware-fit.md)

### Inferences
Proposed bench validation protocol for the Mid-360S twin. This is synthesised from the sources above and has not been tested.

1. **Measured room twin.** Pick a plain room or corridor and measure it with a TLS if one is available, otherwise tape and laser distance meter. Build the matching USD with the same walls, doors and a few known objects. Mount the Mid-360S on a rigid tripod at the candidate wheelchair heights and tilts. Record the mount pose to the mm and the degree.
2. **Static captures.** Record 60–300 s per pose in *spherical* coordinate mode so drop-outs keep their (θ,φ). Use Normal detection mode, and optionally a second run in Sensitive mode. Log tag, reflectivity and timestamps. Warm the sensor up first and record its internal temperature.
3. **Pattern checks** (sensor at rest):
   - (a) Angular coverage C(T) and average angular gap vs integration time T = 0.1 … 1.5 s, real vs sim. Compare with Livox's published curves.
   - (b) Per-frame point count and drop-out fraction.
   - (c) Optionally, fit or replay our own Mid-360S pattern (as in Q2) and report held-out angular residuals.
4. **Range-error statistics.** For each wall and plane:
   - range residual histograms vs a fitted plane or the reference model, binned by range (0.1–0.2, 0.2–1, 1–2, 2–5, 5–10, 10–15 m) and by incidence angle;
   - mean (bias) and σ per bin; compare with datasheet σ (≤ 3 cm at 0.2 m, ≤ 2 cm at 10 m);
   - check for Mitka & Klapa's 10–12 m step.

   Report the KL divergence or Wasserstein distance between real and sim histograms, plus a MAPE-style score.
5. **Drop-out and reflectivity.** Place calibrated matte boards (about 10 %, 50 %, 80 %) and difficult materials actually found on the chair (black powder-coated tube, chrome, black fabric, glass) at 0.5, 1, 2, 5, 10 m and incidence angles of 0, 30, 60, 75°. Measure the return probability and the reported reflectivity. Use the results to fit a ρ·cos(θ_inc)-type survival model to replace mathaimp's placeholder `40·(ρ/10)^0.27`.
6. **Edges and near range.** Thin rods and an edge in front of a far wall give the mixed-pixel ("dragging") rate and tag behaviour. Targets at 0.1–1 m test near-range behaviour. Check for housing or window self-returns.
7. **Whole-scene similarity.**
   - Chamfer distance plus a density-aware comparison: point density over distance, or DSS on a person-sized box at 1 m range steps.
   - Ray-level comparison of hit/miss maps on a shared (θ,φ) grid, i.e. a drop-out map IoU.
8. **Wheelchair-specific occlusion check.** Put the real wheelchair (and a seated person, if allowed) in the measured room. Compare real vs sim *shadow masks* in sensor angle space: the fraction of rays blocked by chair or body, and the sectors lost. This is the metric the mounting study depends on.
9. **Dynamic run (for SLAM realism only).** Push the chair along a measured path, or under MoCap or a total station, with the IMU logged. Compare FAST-LIO / Point-LIO trajectory error on real vs sim data, and check per-point timestamp spacing (5 µs slots) and deskew.

Acceptance thresholds have to be use-case driven, as the DSS paper notes. For the placement study, shadow-mask agreement and coverage-vs-T agreement are the key pass criteria. Range-σ agreement within about 1 cm is a secondary one.

### Gaps
- I found no published validation of any Livox Mid-360 or Mid-360S *simulator* against real point clouds in a measured scene. hxyulin validates its pattern geometry and motion handling, and mathaimp validates downstream SLAM, but neither compares range noise or drop-out with real data.
- Specifics of the ASTM E3125-17 test geometry were not retrieved. Its applicability to a 360° non-repetitive sensor is unverified.
- I did not find standard numeric pass/fail thresholds for lidar sim-to-real agreement in the literature reviewed.
