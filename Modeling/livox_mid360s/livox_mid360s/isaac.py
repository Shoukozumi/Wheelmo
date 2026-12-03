"""Isaac Lab 3.0 sensor for the Livox Mid-360S (Newton backend; no Isaac Sim / Kit needed).

Built on Isaac Lab's ``NewtonRaycastSensor``, which casts rays against every shape in the Newton scene,
moving bodies included, so the chair, its occupant and an attendant block rays with no extra setup. On top of
that, :class:`LivoxMid360S`:

- replays the scan pattern (:mod:`livox_mid360s.pattern`) chunk by chunk: each update casts the next
  ``rays_per_update`` rays of the table, so the cloud fills in over time like the real non-repetitive scan;
- has the 0.1 m blind zone: a surface closer than that still blocks the ray but returns nothing;
- adds range noise, angular noise (applied to the cast, so it also moves occlusion edges, and to the
  reported angle), rare false returns, and a max range that depends on each shape's reflectivity;
- reports which Newton shape stopped each ray, so blocked rays can be put down to the chair, a person, etc.;
- reports points in the sensor frame (what the real sensor sends) and every ray's direction, returned or not.

Two ways to run it:

- **Frame mode** (default): ``update_period`` 0.1 s and 20,000 rays per update, i.e. one 10 Hz frame cast at
  a single instant. Right for placement studies.
- **Streaming mode** (:meth:`LivoxMid360SCfg.streaming`): an update every physics step with 200,000 x dt rays.
  Read ``.data`` every step (sensors only cast when read); 0.1 s of updates then make a frame with the real
  per-point timing, including the skew from the chair moving during the scan.

Pinned to Isaac Lab 3.0.0: it relies on the ray caster's internals (its ray buffers and the captured query
graph), which change after 3.0.0. ``check_sensor.py`` catches breakage after an upgrade.

Frames: the sensor frame is Livox's point-cloud frame (see :mod:`livox_mid360s.specs`). Mount it with
``prim_path`` = the link it is bolted to and ``offset`` = the sensor frame's pose in that link's frame
(quaternions x, y, z, w). Unlike the stock ray caster, ``data.pos_w`` / ``data.quat_w`` are the sensor's own
pose, offset included.

Don't put the sensor's housing (``data/mid360s_body.stl``) in the scene: the rays start inside it.
"""

from __future__ import annotations

import dataclasses
import re
from collections.abc import Callable
from pathlib import Path

import newton
import numpy as np
import torch
import warp as wp
from isaaclab.sensors.ray_caster.patterns import PatternBaseCfg
from isaaclab.utils import configclass
from isaaclab.utils.warp import ProxyArray
from isaaclab_newton.sensors import NewtonRaycastSensor, NewtonRaycastSensorCfg
from isaaclab_newton.sensors.ray_caster.newton_raycast_sensor_data import NewtonRaycastSensorData

from . import pattern as pattern_mod
from . import specs

# ------------------------------------------------------------------------------------------------------
# Warp kernels (all launched inside the sensor's captured query graph)
# ------------------------------------------------------------------------------------------------------

_STREAM_RNG, _RESOLVE_RNG, _ADVANCE_RNG = 1, 2, 3


@wp.func
def _rng(seed: int, counter: int, stream: int, offset: int) -> wp.uint32:
    return wp.rand_init(seed + counter * 7 + stream, offset)


@wp.kernel(enable_backward=False)
def _stream_rays_kernel(
    env_mask: wp.array(dtype=wp.bool),
    table: wp.array(dtype=wp.vec3f),
    cursor: wp.array(dtype=wp.int32),
    yaw: wp.array(dtype=wp.float32),
    counter: wp.array(dtype=wp.int32),
    angular_sigma: float,
    seed: int,
    # outputs
    nominal_dirs: wp.array2d(dtype=wp.vec3f),
    cast_dirs: wp.array2d(dtype=wp.vec3f),
):
    """Next chunk of the table -> nominal (reported) and jittered (cast) ray directions, sensor frame."""
    env, ray = wp.tid()
    if not env_mask[env]:
        return
    d = table[(cursor[env] + ray) % table.shape[0]]
    c = wp.cos(yaw[env])
    s = wp.sin(yaw[env])
    d = wp.vec3f(c * d[0] - s * d[1], s * d[0] + c * d[1], d[2])
    nominal_dirs[env, ray] = d
    if angular_sigma > 0.0:
        rng = _rng(seed, counter[env], _STREAM_RNG, env * nominal_dirs.shape[1] + ray)
        d = wp.normalize(d + angular_sigma * wp.vec3f(wp.randn(rng), wp.randn(rng), wp.randn(rng)))
    cast_dirs[env, ray] = d


@wp.kernel(enable_backward=False)
def _resolve_hits_kernel(
    env_mask: wp.array(dtype=wp.bool),
    sensor_pos_w: wp.array(dtype=wp.vec3f),
    sensor_quat_w: wp.array(dtype=wp.quatf),
    nominal_dirs: wp.array2d(dtype=wp.vec3f),
    hit_dist: wp.array(dtype=wp.float32),
    hit_normal: wp.array(dtype=wp.vec3f),
    hit_shape: wp.array(dtype=wp.int32),
    shape_reflectivity: wp.array(dtype=wp.float32),
    counter: wp.array(dtype=wp.int32),
    blind_zone: float,
    cutoff: float,
    range_10pct: float,
    range_exponent: float,
    sigma_d0: float,
    sigma_s0: float,
    sigma_d1: float,
    sigma_s1: float,
    false_alarm_rate: float,
    false_alarm_max: float,
    noise: int,
    seed: int,
    # outputs
    ray_hits_w: wp.array2d(dtype=wp.vec3f),
    ray_distances: wp.array2d(dtype=wp.float32),
    ray_normals_w: wp.array2d(dtype=wp.vec3f),
    points_sensor: wp.array2d(dtype=wp.vec3f),
    hit_shape_ids: wp.array2d(dtype=wp.int32),
    true_distances: wp.array2d(dtype=wp.float32),
):
    """BVH hits -> what the Mid-360S would report: blind zone, reflectivity range, noise, false alarms."""
    env, ray = wp.tid()
    if not env_mask[env]:
        return
    idx = env * nominal_dirs.shape[1] + ray
    t = hit_dist[idx]
    shape = hit_shape[idx]
    inf_vec = wp.vec3f(wp.inf, wp.inf, wp.inf)

    blocked = t >= 0.0 and t <= cutoff
    returned = False
    d = float(wp.inf)
    if blocked:
        true_distances[env, ray] = t
        hit_shape_ids[env, ray] = shape
        ray_normals_w[env, ray] = hit_normal[idx]
        rho = float(0.1)
        if shape >= 0:
            rho = shape_reflectivity[shape]
        r_max = float(0.0)
        if rho > 0.0:
            r_max = wp.min(range_10pct * wp.pow(rho / 0.1, range_exponent), cutoff)
        if t >= blind_zone and t <= r_max:
            returned = True
            d = t
    else:
        true_distances[env, ray] = wp.inf
        hit_shape_ids[env, ray] = -1
        ray_normals_w[env, ray] = inf_vec

    if noise != 0:
        rng = _rng(seed, counter[env], _RESOLVE_RNG, idx)
        if returned:
            u = wp.clamp((d - sigma_d0) / (sigma_d1 - sigma_d0), 0.0, 1.0)
            d = d + (sigma_s0 + u * (sigma_s1 - sigma_s0)) * wp.randn(rng)
            if d < blind_zone:
                returned = False
        if wp.randf(rng) < false_alarm_rate:
            # a spurious point somewhere in front of whatever the ray would have hit
            far = false_alarm_max
            if blocked:
                far = wp.min(t, false_alarm_max)
            if far > blind_zone:
                returned = True
                d = blind_zone + wp.randf(rng) * (far - blind_zone)

    if returned:
        p = d * nominal_dirs[env, ray]
        points_sensor[env, ray] = p
        ray_distances[env, ray] = d
        ray_hits_w[env, ray] = sensor_pos_w[env] + wp.quat_rotate(sensor_quat_w[env], p)
    else:
        points_sensor[env, ray] = inf_vec
        ray_distances[env, ray] = wp.inf
        ray_hits_w[env, ray] = inf_vec


@wp.kernel(enable_backward=False)
def _advance_kernel(
    env_mask: wp.array(dtype=wp.bool),
    rays_per_update: int,
    table_len: int,
    wrap_yaw: int,
    seed: int,
    # outputs
    cursor: wp.array(dtype=wp.int32),
    yaw: wp.array(dtype=wp.float32),
    counter: wp.array(dtype=wp.int32),
    pattern_index: wp.array(dtype=wp.int32),
):
    """Move each updated sensor on to the next chunk of the table."""
    env = wp.tid()
    if not env_mask[env]:
        return
    pattern_index[env] = cursor[env]
    c = cursor[env] + rays_per_update
    if c >= table_len:
        c = c - table_len
        if wrap_yaw != 0:
            # The pattern file repeats every 4 s; the real sensor never repeats exactly (it nearly does after
            # 13-30 s, always at a slightly different azimuth). Turn the next pass by a random azimuth.
            rng = _rng(seed, counter[env], _ADVANCE_RNG, env)
            yaw[env] = wp.randf(rng) * 2.0 * wp.pi
    cursor[env] = c
    counter[env] = counter[env] + 1


# ------------------------------------------------------------------------------------------------------
# Data
# ------------------------------------------------------------------------------------------------------


class LivoxMid360SData(NewtonRaycastSensorData):
    """Mid-360S output. ``.torch`` gives a zero-copy tensor; N sensors (one per env), B rays per update.

    Inherited: ``pos_w``/``quat_w`` (the sensor's world pose, offset included), ``ray_hits_w`` (N, B, 3) and
    ``ray_distances`` (N, B): measured, with noise, ``inf`` where nothing came back; ``ray_normals_w``.
    """

    @property
    def points_sensor(self) -> ProxyArray:
        """Measured points in the sensor frame [m], (N, B, 3); ``inf`` where nothing came back.

        The real sensor reports those as (0, 0, 0) in Cartesian mode.
        """
        return self._points_sensor_ta

    @property
    def ray_directions_sensor(self) -> ProxyArray:
        """Each ray's reported direction in the sensor frame (unit), (N, B, 3), returned or not.

        Like the sensor's spherical mode, which keeps the angles of rays with no return.
        """
        return self._ray_directions_sensor_ta

    @property
    def hit_shape_ids(self) -> ProxyArray:
        """Newton shape index that stopped each ray, (N, B) int32; -1 if nothing within the 100 m cut-off.

        Includes surfaces inside the blind zone, which block the ray without returning a point. Map indices to
        names with :meth:`LivoxMid360S.shape_labels` / :meth:`LivoxMid360S.shape_body_labels`.
        """
        return self._hit_shape_ids_ta

    @property
    def true_distances(self) -> ProxyArray:
        """Noise-free distance [m] to the surface that stopped each ray, (N, B); ``inf`` if none.

        Counts every surface, including ones in the blind zone or too dark to return.
        """
        return self._true_distances_ta

    @property
    def pattern_index(self) -> ProxyArray:
        """Table index of this update's first ray, (N,) int32; -1 before the first update.

        It changes on every update, so polling it tells you when a new frame (or chunk) has arrived.
        """
        return self._pattern_index_ta

    @property
    def ray_time_offsets(self) -> torch.Tensor:
        """Firing time of each ray after this update's first ray [s], (B,): ``i * 5 us``."""
        return self._ray_time_offsets

    def create_buffers(self, num_envs: int, num_rays: int, device: str) -> None:
        super().create_buffers(num_envs, num_rays, device)
        self._points_sensor = wp.zeros((num_envs, num_rays), dtype=wp.vec3f, device=device)
        self._ray_directions_sensor = wp.zeros((num_envs, num_rays), dtype=wp.vec3f, device=device)
        self._hit_shape_ids = wp.full((num_envs, num_rays), -1, dtype=wp.int32, device=device)
        self._true_distances = wp.zeros((num_envs, num_rays), dtype=wp.float32, device=device)
        self._pattern_index = wp.full(num_envs, -1, dtype=wp.int32, device=device)  # -1 until the first update
        self._points_sensor_ta = ProxyArray(self._points_sensor)
        self._ray_directions_sensor_ta = ProxyArray(self._ray_directions_sensor)
        self._hit_shape_ids_ta = ProxyArray(self._hit_shape_ids)
        self._true_distances_ta = ProxyArray(self._true_distances)
        self._pattern_index_ta = ProxyArray(self._pattern_index)
        self._ray_time_offsets = torch.arange(num_rays, device=device, dtype=torch.float32) * specs.RAY_PERIOD_S


# ------------------------------------------------------------------------------------------------------
# Sensor
# ------------------------------------------------------------------------------------------------------


class LivoxMid360S(NewtonRaycastSensor):
    """Livox Mid-360S on the Newton ray caster. Configure with :class:`LivoxMid360SCfg`."""

    cfg: LivoxMid360SCfg

    def __init__(self, cfg: LivoxMid360SCfg):
        if cfg.ray_alignment != "base":
            raise ValueError("LivoxMid360S rides on its link: use ray_alignment='base'.")
        if cfg.pattern_cfg.rays_per_update < 1:
            raise ValueError("rays_per_update must be >= 1")
        super().__init__(cfg)
        self._data = LivoxMid360SData()

    @property
    def data(self) -> LivoxMid360SData:
        self._update_outdated_buffers()
        return self._data

    # -------------------------------------------------------------------- shape names
    def shape_labels(self) -> list[str]:
        """Newton shape labels (USD paths), indexed like ``data.hit_shape_ids``."""
        return list(self.backend.model.shape_label)

    def shape_body_labels(self) -> list[str]:
        """For each Newton shape, the label of the body it belongs to ("" for static shapes)."""
        model = self.backend.model
        body = model.shape_body.numpy()
        return [model.body_label[b] if b >= 0 else "" for b in body]

    def set_reflectivity(self, label_regex: str, reflectivity: float) -> int:
        """Set the Lambertian reflectivity (0..1) of every shape whose label matches; returns how many matched.

        Max range is 40 m * (reflectivity / 0.1) ** 0.27 (40 m at 10 %, ~70 m at 80 %, 100 m cut-off).
        """
        rx = re.compile(label_regex)
        values = self._shape_reflectivity.numpy()
        hits = [i for i, label in enumerate(self.backend.model.shape_label) if rx.search(label)]
        values[hits] = reflectivity
        wp.copy(self._shape_reflectivity, wp.array(values, dtype=wp.float32, device=self._device))
        return len(hits)

    def set_mounts(self, pos, quat, env_ids=None) -> None:
        """Give each environment its own mount, so one scene can try N candidate mounts at once.

        ``pos`` (M, 3) [m] and ``quat`` (M, 4) x, y, z, w: the sensor frame's pose in the link's frame, like
        ``cfg.offset``; for ``env_ids`` (default: all N environments). Call after the simulation has started; it
        takes effect at the next update (the offsets are written in place, so captured graphs pick them up).
        """
        pos_t = wp.to_torch(self._offset_pos_wp)
        quat_t = wp.to_torch(self._offset_quat_wp)
        ids = slice(None) if env_ids is None else torch.as_tensor(env_ids, dtype=torch.long, device=pos_t.device)
        p = torch.as_tensor(pos, dtype=torch.float32, device=pos_t.device).reshape(-1, 3)
        q = torch.as_tensor(quat, dtype=torch.float32, device=quat_t.device).reshape(-1, 4)
        pos_t[ids] = p
        quat_t[ids] = q / q.norm(dim=-1, keepdim=True)

    # -------------------------------------------------------------------- initialisation
    def _initialize_pose_tracking(self) -> None:
        super()._initialize_pose_tracking()
        # Keep the rays in the sensor frame and put the mount offset in the pose instead (the stock sensor bakes
        # the offset into the rays and reports the link's pose), so pos_w/quat_w are the sensor's own pose.
        n = self._view_count
        self._offset_pos_wp = wp.array(np.tile(np.asarray(self.cfg.offset.pos, np.float32), (n, 1)),
                                       dtype=wp.vec3f, device=self._device)
        self._offset_quat_wp = wp.array(np.tile(np.asarray(self.cfg.offset.rot, np.float32), (n, 1)),
                                        dtype=wp.quatf, device=self._device)

    def _initialize_rays_impl(self) -> None:
        cfg = self.cfg
        table = pattern_mod.load(Path(cfg.pattern_cfg.pattern_file)).directions(cfg.azimuth_offset_deg)
        n, b = self._view_count, cfg.pattern_cfg.rays_per_update
        if b > len(table):
            raise ValueError(f"rays_per_update ({b}) is longer than the pattern table ({len(table)})")
        self.num_rays = b
        self._table = wp.array(table, dtype=wp.vec3f, device=self._device)
        first = np.ascontiguousarray(np.broadcast_to(table[:b], (n, b, 3)))
        self.ray_starts = ProxyArray(wp.zeros((n, b), dtype=wp.vec3f, device=self._device))
        self.ray_directions = ProxyArray(wp.array(first, dtype=wp.vec3f, device=self._device))
        self.drift = ProxyArray(wp.zeros(n, dtype=wp.vec3f, device=self._device))
        self.ray_cast_drift = ProxyArray(wp.zeros(n, dtype=wp.vec3f, device=self._device))
        self._ray_starts_w = wp.empty((n, b), dtype=wp.vec3f, device=self._device)
        self._ray_directions_w = wp.empty((n, b), dtype=wp.vec3f, device=self._device)
        self._data.create_buffers(n, b, self._device)
        # Streaming state, advanced on the GPU inside the captured graph (host-side counters would not advance
        # when the graph is replayed).
        rng = np.random.default_rng(cfg.seed)
        start = rng.integers(0, len(table), n) if cfg.random_start else np.zeros(n)
        self._cursor = wp.array(start.astype(np.int32), dtype=wp.int32, device=self._device)
        self._yaw = wp.zeros(n, dtype=wp.float32, device=self._device)
        self._counter = wp.zeros(n, dtype=wp.int32, device=self._device)

    def _initialize_impl(self) -> None:
        super()._initialize_impl()
        self._hit_shape = wp.empty(self._num_envs * self.num_rays, dtype=wp.int32, device=self._device)
        self._shape_reflectivity = wp.full(max(self.backend.model.shape_count, 1), self.cfg.reflectivity,
                                           dtype=wp.float32, device=self._device)

    # -------------------------------------------------------------------- the query (graph-captured)
    def _launch_raycast(self) -> None:
        cfg, n, b = self.cfg, self._num_envs, self.num_rays
        noise = cfg.noise
        wp.launch(
            _stream_rays_kernel, dim=(n, b),
            inputs=[self._is_outdated, self._table, self._cursor, self._yaw, self._counter,
                    float(np.radians(cfg.angular_sigma_deg)) if noise else 0.0, int(cfg.seed)],
            outputs=[self._data._ray_directions_sensor, self.ray_directions.warp],
            device=self._device,
        )
        self._update_ray_infos(self._is_outdated)
        newton.intersect_ray(
            self.backend.model,
            ray_origins=self._ray_starts_w_flat,
            ray_directions=self._ray_directions_w_flat,
            ray_worlds=self._ray_worlds,
            enable_global_world=not bool(cfg.global_world_only),
            out_dist=self._hit_dist,
            out_shape_id=self._hit_shape,
            out_normal=self._hit_normal,
        )
        (d0, s0), (d1, s1) = cfg.range_sigma
        wp.launch(
            _resolve_hits_kernel, dim=(n, b),
            inputs=[self._is_outdated, self._data._pos_w, self._data._quat_w, self._data._ray_directions_sensor,
                    self._hit_dist, self._hit_normal, self._hit_shape, self._shape_reflectivity, self._counter,
                    float(cfg.blind_zone), float(cfg.max_distance), float(cfg.range_at_10pct),
                    float(cfg.range_reflectivity_exponent), float(d0), float(s0), float(d1), float(s1),
                    float(cfg.false_alarm_rate), float(cfg.false_alarm_max_range), int(noise), int(cfg.seed)],
            outputs=[self._data._ray_hits_w, self._data._ray_distances, self._data._ray_normals_w,
                     self._data._points_sensor, self._data._hit_shape_ids, self._data._true_distances],
            device=self._device,
        )
        wp.launch(
            _advance_kernel, dim=n,
            inputs=[self._is_outdated, b, self._table.shape[0], int(cfg.wrap_yaw_jitter), int(cfg.seed)],
            outputs=[self._cursor, self._yaw, self._counter, self._data._pattern_index],
            device=self._device,
        )


# ------------------------------------------------------------------------------------------------------
# Config
# ------------------------------------------------------------------------------------------------------


def _first_chunk(cfg: LivoxPatternCfg, device: str) -> tuple[torch.Tensor, torch.Tensor]:
    """Pattern hook for Isaac Lab: the table's first chunk. The sensor streams the rest itself."""
    dirs = torch.from_numpy(pattern_mod.load(Path(cfg.pattern_file)).directions()[: cfg.rays_per_update]).to(device)
    return torch.zeros_like(dirs), dirs


@configclass
class LivoxPatternCfg(PatternBaseCfg):
    """Which table to replay and how many of its rays to cast per update."""

    func: Callable = _first_chunk
    pattern_file: str = str(pattern_mod.PATTERN_FILE)
    """Pattern file (pattern.save format). Default: 4 s recorded from our Mid-360S; Livox's Mid-360 table, the
    earlier stand-in, is ``pattern.TABLE_FILE``."""
    rays_per_update: int = specs.POINTS_PER_FRAME
    """Rays cast per update: 20,000 = one 10 Hz frame. Keep ``rays_per_update / update_period`` = 200,000/s."""


@configclass
class LivoxMid360SCfg(NewtonRaycastSensorCfg):
    """Livox Mid-360S. Defaults follow the datasheet (``specs.py``); see the field notes for what is a guess."""

    class_type: type = LivoxMid360S
    pattern_cfg: LivoxPatternCfg = LivoxPatternCfg()
    update_period: float = 1.0 / specs.FRAME_RATE_HZ
    ray_alignment: str = "base"
    max_distance: float = specs.RANGE_CUTOFF_M
    """Hard cut-off [m]: nothing beyond it blocks or returns."""

    noise: bool = True
    """Range noise, angular noise and false returns. Turn off for noise-free geometry (blind zone and range
    limits still apply)."""
    blind_zone: float = specs.BLIND_ZONE_M
    range_sigma: tuple = specs.RANGE_SIGMA_M
    """((d0, sigma0), (d1, sigma1)) [m]: 1-sigma range noise, linear between the two, flat outside."""
    angular_sigma_deg: float = specs.ANGULAR_SIGMA_DEG
    false_alarm_rate: float = specs.FALSE_ALARM_RATE
    false_alarm_max_range: float = 10.0
    """False returns land uniformly between the blind zone and min(this, the real hit) [m] (a guess)."""
    reflectivity: float = 0.10
    """Default Lambertian reflectivity of every shape (0..1); 10 % gives the datasheet's 40 m. Override per
    shape with :meth:`LivoxMid360S.set_reflectivity`."""
    range_at_10pct: float = specs.RANGE_10PCT_M
    range_reflectivity_exponent: float = specs.RANGE_REFLECTIVITY_EXPONENT
    azimuth_offset_deg: float = 0.0
    """Turn the whole pattern about z. Whether the table's azimuth 0 is the sensor's +X is unverified (some
    community ports turn it by 180 deg); only matters for ray-by-ray comparison with a recording."""
    random_start: bool = True
    """Start each environment's sensor at a random point of the table."""
    wrap_yaw_jitter: bool = True
    """Turn the pattern by a random azimuth each time the 4 s table wraps, so it never repeats exactly."""
    seed: int = 0

    def streaming(self, physics_dt: float) -> LivoxMid360SCfg:
        """This config switched to streaming: an update every physics step with 200,000 x ``physics_dt`` rays."""
        rays = round(specs.POINT_RATE_HZ * physics_dt)
        if rays < 1 or abs(rays - specs.POINT_RATE_HZ * physics_dt) > 1e-6 * rays:
            raise ValueError(f"200,000 x dt must be a whole number of rays (dt = {physics_dt})")
        return dataclasses.replace(self, update_period=0.0,
                                   pattern_cfg=dataclasses.replace(self.pattern_cfg, rays_per_update=rays))
