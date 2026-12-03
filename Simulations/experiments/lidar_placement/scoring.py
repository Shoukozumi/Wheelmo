"""Score candidate mounts from the Livox twin's rays, on the GPU (Warp).

Per frame, for every environment (one candidate mount each) and every ray:
- **What stopped it:** the twin's noise-free hit (``true_distances``, ``hit_shape_ids``: chair, occupant, floor or
  nothing) or the candidate's own bracket (pole, arm, heat-sink plate), tested here because it differs per
  candidate. The nearer one wins.
- **Floor:** a floor hit the bracket didn't block, beyond the 0.1 m blind zone, counts in its 10 cm raster cell.
- **Test pieces:** every piece type, standing on every raster cell, tested against the ray up to where the ray
  stopped. They are *virtual*: each (piece, cell) is its own scene, so pieces never hide each other. The ray's
  path is walked cell by cell (2-D DDA); a piece is counted in the cell where the ray first enters it, so a ray
  counts once per piece.
- **All-round view:** rays still unblocked 1 m out (horizontally) at 0.3-2.0 m high, per 10 deg sector.

Counts are per window (0.2 s = 2 frames); :class:`Scorer` turns them into "seen in this window" fractions.
"""

from __future__ import annotations

import math

import numpy as np
import torch
import warp as wp

import placement as pl

BLIND = 0.1               # [m] nothing returns closer than this
RING_R = 1.0              # all-round view: rays unblocked this far out horizontally ...
RING_Z = (0.3, 2.0)       # ... at this height
RING_SECTORS = 36
CHAIR_Z = 0.004           # chair and occupant spawn 4 mm up
STOP_NONE, STOP_FLOOR, STOP_CHAIR, STOP_OCCUPANT, STOP_BRACKET, STOP_OTHER = range(6)
STOP_NAMES = ("nothing", "floor", "chair", "occupant", "bracket", "other")

_NP = len(pl.PIECES)
_KIND = {"vcyl": 0, "ycyl": 1, "box": 2}


@wp.func
def ray_capsule(o: wp.vec3, d: wp.vec3, a: wp.vec3, b: wp.vec3, r: float) -> float:
    """Nearest t > 0 where the ray meets the capsule a-b of radius r, or inf."""
    ba = b - a
    oa = o - a
    baba = wp.dot(ba, ba)
    if baba < 1.0e-12:
        return float(wp.inf)
    bard = wp.dot(ba, d)
    baoa = wp.dot(ba, oa)
    rdoa = wp.dot(d, oa)
    oaoa = wp.dot(oa, oa)
    qa = baba - bard * bard
    qb = baba * rdoa - baoa * bard
    qc = baba * oaoa - baoa * baoa - r * r * baba
    if qa > 1.0e-12:
        h = qb * qb - qa * qc
        if h >= 0.0:
            t = (-qb - wp.sqrt(h)) / qa
            y = baoa + t * bard
            if y > 0.0 and y < baba:
                if t > 0.0:
                    return t
                return float(wp.inf)
    # the rounded ends
    best = float(wp.inf)
    for end in range(2):
        c = a
        if end == 1:
            c = b
        oc = o - c
        hb = wp.dot(d, oc)
        hc = wp.dot(oc, oc) - r * r
        h2 = hb * hb - hc
        if h2 > 0.0:
            t2 = -hb - wp.sqrt(h2)
            if t2 > 0.0 and t2 < best:
                best = t2
    return best


@wp.func
def ray_obb(o: wp.vec3, d: wp.vec3, c: wp.vec3, ax: wp.mat33, half: wp.vec3) -> float:
    """Nearest t > 0 where the ray meets the box (centre c, rows of ax = its axes, half sizes), or inf."""
    p = o - c
    lo = float(-wp.inf)
    hi = float(wp.inf)
    for k in range(3):
        e = wp.vec3(ax[k, 0], ax[k, 1], ax[k, 2])
        po = wp.dot(p, e)
        dk = wp.dot(d, e)
        if wp.abs(dk) < 1.0e-12:
            if wp.abs(po) > half[k]:
                return float(wp.inf)
        else:
            t1 = (-half[k] - po) / dk
            t2 = (half[k] - po) / dk
            lo = wp.max(lo, wp.min(t1, t2))
            hi = wp.min(hi, wp.max(t1, t2))
    if hi < lo or hi <= 0.0:
        return float(wp.inf)
    if lo > 0.0:
        return lo
    return float(wp.inf)  # starts inside


@wp.func
def ray_piece(o: wp.vec3, d: wp.vec3, kind: int, cx: float, cy: float, hx: float, hy: float, z0: float,
              z1: float) -> float:
    """Nearest t > 0 where the ray meets a test piece (footprint centred on cx, cy), or inf."""
    t = float(wp.inf)
    if kind == 0:  # upright cylinder, radius hx, z0..z1: side, then the top
        dx = o[0] - cx
        dy = o[1] - cy
        qa = d[0] * d[0] + d[1] * d[1]
        if qa > 1.0e-12:
            qb = dx * d[0] + dy * d[1]
            qc = dx * dx + dy * dy - hx * hx
            h = qb * qb - qa * qc
            if h >= 0.0:
                ts = (-qb - wp.sqrt(h)) / qa
                z = o[2] + ts * d[2]
                if ts > 0.0 and z >= z0 and z <= z1:
                    t = ts
        if wp.abs(d[2]) > 1.0e-12:
            tc = (z1 - o[2]) / d[2]
            if tc > 0.0 and tc < t:
                px = o[0] + tc * d[0] - cx
                py = o[1] + tc * d[1] - cy
                if px * px + py * py <= hx * hx:
                    t = tc
    elif kind == 1:  # lying cylinder along Y: radius hx, half-length hy, axis at z = z0 + hx
        zc = z0 + hx
        dx = o[0] - cx
        dz = o[2] - zc
        qa = d[0] * d[0] + d[2] * d[2]
        if qa > 1.0e-12:
            qb = dx * d[0] + dz * d[2]
            qc = dx * dx + dz * dz - hx * hx
            h = qb * qb - qa * qc
            if h >= 0.0:
                ts = (-qb - wp.sqrt(h)) / qa
                y = o[1] + ts * d[1]
                if ts > 0.0 and y >= cy - hy and y <= cy + hy:
                    t = ts
        if wp.abs(d[1]) > 1.0e-12:
            for end in range(2):
                ye = cy - hy
                if end == 1:
                    ye = cy + hy
                te = (ye - o[1]) / d[1]
                if te > 0.0 and te < t:
                    px = o[0] + te * d[0] - cx
                    pz = o[2] + te * d[2] - zc
                    if px * px + pz * pz <= hx * hx:
                        t = te
    else:  # axis-aligned box
        lo = float(-wp.inf)
        hi = float(wp.inf)
        mins = wp.vec3(cx - hx, cy - hy, z0)
        maxs = wp.vec3(cx + hx, cy + hy, z1)
        for k in range(3):
            if wp.abs(d[k]) < 1.0e-12:
                if o[k] < mins[k] or o[k] > maxs[k]:
                    return float(wp.inf)
            else:
                t1 = (mins[k] - o[k]) / d[k]
                t2 = (maxs[k] - o[k]) / d[k]
                lo = wp.max(lo, wp.min(t1, t2))
                hi = wp.min(hi, wp.max(t1, t2))
        if hi >= lo and lo > 0.0:
            t = lo
    return t


@wp.kernel
def score_rays_kernel(
    pos_w: wp.array(dtype=wp.vec3f),
    quat_w: wp.array(dtype=wp.quatf),
    env_origin: wp.array(dtype=wp.vec3f),
    dirs_s: wp.array2d(dtype=wp.vec3f),
    t_scene: wp.array2d(dtype=wp.float32),
    shape: wp.array2d(dtype=wp.int32),
    shape_class: wp.array(dtype=wp.int32),
    pole_a: wp.array(dtype=wp.vec3f),
    pole_b: wp.array(dtype=wp.vec3f),
    arm_a: wp.array(dtype=wp.vec3f),
    arm_b: wp.array(dtype=wp.vec3f),
    plate_c: wp.array(dtype=wp.vec3f),
    plate_ax: wp.array(dtype=wp.mat33f),
    plate_half: wp.array(dtype=wp.vec3f),
    pole_r: float,
    piece_kind: wp.array(dtype=wp.int32),
    piece_dim: wp.array(dtype=wp.vec4f),   # hx, hy, z0, z1
    piece_reach: wp.array(dtype=wp.vec2i),  # neighbour cells (x, y) a piece centred there can reach into
    x0: float,
    y0: float,
    cell: float,
    nx: int,
    ny: int,
    # outputs
    floor_counts: wp.array3d(dtype=wp.int32),       # (env, i, j)
    piece_counts: wp.array4d(dtype=wp.int32),       # (env, piece, i, j)
    stop_counts: wp.array2d(dtype=wp.int32),        # (env, stop class)
    ring: wp.array2d(dtype=wp.int32),               # (env, sector)
):
    env, ray = wp.tid()
    o = wp.vec3(pos_w[env] - env_origin[env])
    d = wp.quat_rotate(quat_w[env], dirs_s[env, ray])

    # what stopped the ray: the scene (twin) or the bracket
    ts = t_scene[env, ray]
    sid = shape[env, ray]
    tb = wp.min(ray_capsule(o, d, pole_a[env], pole_b[env], pole_r),
                ray_capsule(o, d, arm_a[env], arm_b[env], pole_r))
    tb = wp.min(tb, ray_obb(o, d, plate_c[env], plate_ax[env], plate_half[env]))
    t_eff = wp.min(ts, tb)
    stop = int(0)
    if tb < ts:
        stop = 4
    elif sid >= 0:
        stop = shape_class[sid]
    wp.atomic_add(stop_counts, env, stop, 1)

    # floor
    if stop == 1 and ts >= 0.1:
        px = o[0] + ts * d[0]
        py = o[1] + ts * d[1]
        fi = int(wp.floor((px - x0) / cell))
        fj = int(wp.floor((py - y0) / cell))
        if fi >= 0 and fi < nx and fj >= 0 and fj < ny:
            wp.atomic_add(floor_counts, env, fi, fj, 1)

    # all-round view
    dh = wp.sqrt(d[0] * d[0] + d[1] * d[1])
    if dh > 1.0e-6:
        t1 = 1.0 / dh
        z1 = o[2] + t1 * d[2]
        if t_eff > t1 and z1 >= 0.3 and z1 <= 2.0:
            a = wp.atan2(d[1], d[0])
            sector = int(wp.floor((a + 3.14159265) / 6.2831853 * 36.0))
            sector = wp.clamp(sector, 0, 35)
            wp.atomic_add(ring, env, sector, 1)

    # test pieces: walk the ray's footprint over the raster from the blind zone to where it stopped
    t_start = float(0.1)
    t_end = t_eff
    if t_end > 30.0:
        t_end = 30.0
    if t_end <= t_start:
        return
    # clip to the raster rectangle
    xmax = x0 + float(nx) * cell
    ymax = y0 + float(ny) * cell
    for k in range(2):
        lo = x0
        hi = xmax
        ok = o[0]
        dk = d[0]
        if k == 1:
            lo = y0
            hi = ymax
            ok = o[1]
            dk = d[1]
        if wp.abs(dk) < 1.0e-12:
            if ok < lo or ok >= hi:
                return
        else:
            ta = (lo - ok) / dk
            tz = (hi - ok) / dk
            t_start = wp.max(t_start, wp.min(ta, tz))
            t_end = wp.min(t_end, wp.max(ta, tz))
    if t_end <= t_start:
        return
    sx = o[0] + t_start * d[0]
    sy = o[1] + t_start * d[1]
    i = wp.clamp(int(wp.floor((sx - x0) / cell)), 0, nx - 1)
    j = wp.clamp(int(wp.floor((sy - y0) / cell)), 0, ny - 1)
    step_i = int(1)
    if d[0] < 0.0:
        step_i = -1
    step_j = int(1)
    if d[1] < 0.0:
        step_j = -1
    t_max_x = float(wp.inf)
    t_dx = float(wp.inf)
    if wp.abs(d[0]) > 1.0e-12:
        bx = x0 + float(i + wp.max(step_i, 0)) * cell
        t_max_x = (bx - o[0]) / d[0]
        t_dx = cell / wp.abs(d[0])
    t_max_y = float(wp.inf)
    t_dy = float(wp.inf)
    if wp.abs(d[1]) > 1.0e-12:
        by = y0 + float(j + wp.max(step_j, 0)) * cell
        t_max_y = (by - o[1]) / d[1]
        t_dy = cell / wp.abs(d[1])
    ta = t_start
    for _guard in range(400):
        tb2 = wp.min(wp.min(t_max_x, t_max_y), t_end)
        za = o[2] + ta * d[2]
        zb = o[2] + tb2 * d[2]
        zlo = wp.min(za, zb)
        zhi = wp.max(za, zb)
        for p in range(piece_kind.shape[0]):
            dim = piece_dim[p]
            if zhi < dim[2] or zlo > dim[3]:
                continue
            reach = piece_reach[p]
            for ii in range(i - reach[0], i + reach[0] + 1):
                if ii < 0 or ii >= nx:
                    continue
                cx = x0 + (float(ii) + 0.5) * cell
                for jj in range(j - reach[1], j + reach[1] + 1):
                    if jj < 0 or jj >= ny:
                        continue
                    cy = y0 + (float(jj) + 0.5) * cell
                    th = ray_piece(o, d, piece_kind[p], cx, cy, dim[0], dim[1], dim[2], dim[3])
                    if th >= ta and th < tb2:
                        wp.atomic_add(piece_counts, env, p, ii, jj, 1)
        if tb2 >= t_end:
            return
        ta = tb2
        if t_max_x < t_max_y:
            i += step_i
            t_max_x += t_dx
            if i < 0 or i >= nx:
                return
        else:
            j += step_j
            t_max_y += t_dy
            if j < 0 or j >= ny:
                return


def piece_arrays(device: str):
    kinds = np.array([_KIND[p.kind] for p in pl.PIECES], np.int32)
    dims = np.array([[p.half[0], p.half[1], p.z[0], p.z[1]] for p in pl.PIECES], np.float32)
    # neighbour cells a piece can reach into, counting a piece whose face lies exactly on a cell edge (its hits
    # there can land in the next cell)
    reach = np.array([[int(math.floor((p.half[0] + pl.CELL / 2) / pl.CELL + 1e-6)),
                       int(math.floor((p.half[1] + pl.CELL / 2) / pl.CELL + 1e-6))] for p in pl.PIECES], np.int32)
    return (wp.array(kinds, dtype=wp.int32, device=device), wp.array(dims, dtype=wp.vec4f, device=device),
            wp.array(reach, dtype=wp.vec2i, device=device))


def bracket_arrays(cands: list[pl.Candidate], device: str) -> dict[str, wp.array]:
    bs = [pl.bracket(c) for c in cands]
    up = np.array([0.0, 0.0, CHAIR_Z])

    def v(rows):
        return wp.array(np.asarray(rows, np.float32), dtype=wp.vec3f, device=device)

    return {"pole_a": v([b.pole[0] + up for b in bs]), "pole_b": v([b.pole[1] + up for b in bs]),
            "arm_a": v([b.arm[0] + up for b in bs]), "arm_b": v([b.arm[1] + up for b in bs]),
            "plate_c": v([b.plate_centre + up for b in bs]),
            "plate_ax": wp.array(np.asarray([b.plate_axes for b in bs], np.float32), dtype=wp.mat33f, device=device),
            "plate_half": v([b.plate_half for b in bs])}


class Scorer:
    """Accumulates one round of candidates (one per environment) over several frames."""

    def __init__(self, n_env: int, shape_class: np.ndarray, device: str):
        self.n, self.device = n_env, device
        self.shape_class = wp.array(shape_class.astype(np.int32), dtype=wp.int32, device=device)
        self.kinds, self.dims, self.reach = piece_arrays(device)
        z = dict(dtype=wp.int32, device=device)
        self.floor_counts = wp.zeros((n_env, pl.NX, pl.NY), **z)
        self.floor_counts_1s = torch.zeros((n_env, pl.NX, pl.NY), dtype=torch.int32, device=device)
        self.piece_counts = wp.zeros((n_env, _NP, pl.NX, pl.NY), **z)
        self.stop_counts = wp.zeros((n_env, len(STOP_NAMES)), **z)
        self.ring = wp.zeros((n_env, RING_SECTORS), **z)
        self.reset_round([])

    def reset_round(self, cands: list[pl.Candidate]) -> None:
        tz = dict(device=self.device)
        self.cands = cands
        self.brackets = bracket_arrays(cands, self.device) if cands else None
        self.windows = 0
        self.seconds = 0
        self.floor_seen = torch.zeros((self.n, pl.NX, pl.NY), **tz)       # windows with >= 1 floor point
        self.floor_seen_1s = torch.zeros((self.n, pl.NX, pl.NY), **tz)
        self.detected3 = torch.zeros((self.n, _NP, pl.NX, pl.NY), **tz)   # windows with >= 3 points on the piece
        self.detected5 = torch.zeros((self.n, _NP, pl.NX, pl.NY), **tz)   # ... >= 5 (thin dark objects return ~70 %)
        for a in (self.floor_counts, self.piece_counts, self.stop_counts, self.ring):
            a.zero_()
        self.floor_counts_1s.zero_()
        self.frames = 0

    def add_frame(self, data, env_origins: torch.Tensor) -> None:
        """One frame of the twin's ``data`` (noise off) for this round's candidates."""
        b = self.brackets
        n_rays = data.true_distances.torch.shape[1]
        wp.launch(score_rays_kernel, dim=(self.n, n_rays), device=self.device, inputs=[
            data.pos_w.warp, data.quat_w.warp, wp.from_torch(env_origins.contiguous().float(), dtype=wp.vec3f),
            data.ray_directions_sensor.warp, data.true_distances.warp, data.hit_shape_ids.warp, self.shape_class,
            b["pole_a"], b["pole_b"], b["arm_a"], b["arm_b"], b["plate_c"], b["plate_ax"], b["plate_half"],
            float(pl.POLE_R), self.kinds, self.dims, self.reach,
            float(pl.RASTER_X[0]), float(pl.RASTER_Y[0]), float(pl.CELL), pl.NX, pl.NY,
            self.floor_counts, self.piece_counts, self.stop_counts, self.ring])
        self.frames += 1
        if self.frames % 2 == 0:  # a 0.2 s window: two 10 Hz frames
            fc = wp.to_torch(self.floor_counts)
            pc = wp.to_torch(self.piece_counts)
            self.floor_seen += (fc >= 1).float()
            self.detected3 += (pc >= 3).float()
            self.detected5 += (pc >= 5).float()
            self.floor_counts_1s += fc
            self.windows += 1
            self.floor_counts.zero_()
            self.piece_counts.zero_()
        if self.frames % 10 == 0:  # 1 s
            self.floor_seen_1s += (self.floor_counts_1s >= 1).float()
            self.floor_counts_1s.zero_()
            self.seconds += 1

    def maps(self) -> dict[str, np.ndarray]:
        """Per candidate: fraction of 0.2 s windows / 1 s windows in which each cell (floor) or piece was seen."""
        w = max(self.windows, 1)
        s = max(self.seconds, 1)
        return {"floor_0.2s": (self.floor_seen / w).cpu().numpy(), "floor_1s": (self.floor_seen_1s / s).cpu().numpy(),
                "pieces_3": (self.detected3 / w).cpu().numpy(), "pieces_5": (self.detected5 / w).cpu().numpy(),
                "stops": wp.to_torch(self.stop_counts).cpu().numpy(), "ring": wp.to_torch(self.ring).cpu().numpy(),
                "frames": self.frames}
