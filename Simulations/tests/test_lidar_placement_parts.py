"""The LiDAR-placement search's parts that run without Isaac Lab: candidate mounts, brackets, zones, and the
GPU scoring kernel checked against a brute-force numpy version."""

import math
import sys
from pathlib import Path

import numpy as np
import pytest
import torch
import warp as wp

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "experiments" / "lidar_placement"))
import placement as pl  # noqa: E402
import scoring as sc  # noqa: E402

DEVICE = "cuda:0" if torch.cuda.is_available() else "cpu"


# ---------------------------------------------------------------- mounts and brackets


def test_mount_orientations():
    up = pl.Candidate("right", 1.5, False, 0.0, 0.0, 0)
    assert np.allclose(pl.rotate(pl.mount_quat(up), [0, 0, 1]), [0, 0, 1])
    inv = pl.Candidate("right", 1.5, True, 0.0, 0.0, 0)
    q = pl.mount_quat(inv)
    assert np.allclose(pl.rotate(q, [0, 0, 1]), [0, 0, -1], atol=1e-9)    # upside down
    assert np.allclose(pl.rotate(q, [1, 0, 0]), [1, 0, 0], atol=1e-9)     # still facing forward
    back = pl.Candidate("right", 1.5, False, 0.0, 0.0, 180)
    assert np.allclose(pl.rotate(pl.mount_quat(back), [1, 0, 0]), [-1, 0, 0], atol=1e-9)  # cable to the front
    pitched = pl.rotate(pl.mount_quat(pl.Candidate("right", 1.5, False, 30.0, 0.0, 0)), [1, 0, 0])
    assert pitched[2] == pytest.approx(-math.sin(math.radians(30)))      # forward view tipped down
    rolled = pl.rotate(pl.mount_quat(pl.Candidate("right", 1.5, False, 0.0, 20.0, 0)), [0, 1, 0])
    assert rolled[2] == pytest.approx(-math.sin(math.radians(20)))       # left (centre) side tipped down
    centre = pl.rotate(pl.mount_quat(pl.Candidate("centre", 1.5, False, 0.0, 20.0, 0)), [0, 1, 0])
    assert np.allclose(centre, [0, 1, 0])                                 # no roll on the centre line


def test_brackets():
    up = pl.Candidate("right", 1.5, False, 0.0, 0.0, 0)
    b = pl.bracket(up)
    assert np.allclose(b.pole[0], [*pl.SITES["right"], pl.POLE_BASE_Z])
    assert b.pole[1][2] == pytest.approx(1.5 + pl.BASE_Z_S - pl.PLATE_HALF[2])  # ends in the plate's middle
    assert np.allclose(pl.mount_pos(up)[:2], pl.SITES["right"])              # sensor on the pole
    inv = pl.Candidate("right", 1.5, True, 0.0, 0.0, 0)
    b = pl.bracket(inv)
    o = pl.mount_pos(inv)
    assert o[0] == pytest.approx(pl.SITES["right"][0] + pl.ARM)              # hangs ahead of the pole
    assert b.plate_centre[2] > o[2]                                          # plate on top
    assert b.pole[1][2] == pytest.approx(b.plate_centre[2]) and np.allclose(b.arm[1], b.plate_centre)
    assert pl.top_height(inv) == pytest.approx(1.5 - pl.BASE_Z_S + 2 * pl.PLATE_HALF[2], abs=1e-6)


def test_candidate_grid():
    c = pl.candidates()
    assert len(c) == 18 * 2 * (5 + 1) * (11 + 9)             # right: 5 sideways tilts; centre: none
    assert {x.roll for x in c if x.site == "right"} == {-20.0, -10.0, 0.0, 10.0, 20.0}
    assert {x.inverted for x in c} == {False, True}


def test_zones():
    z = pl.zones()
    ext = pl.chair_extent()
    xs, ys = pl.cell_centres()
    assert ext["front"] == pytest.approx(0.85, abs=0.01)      # the occupant's toes, past the footrests (0.72)
    front = z["front 6 km/h"]
    assert xs[np.where(front.any(1))[0].min()] > ext["front"]
    assert z["front 1.0 m/s"].sum() < front.sum() and not (z["front 1.0 m/s"] & ~front).any()
    assert abs(int(z["left"].sum()) - int(z["right"].sum())) <= 4
    assert not (z["left"] & z["right"]).any()


# ---------------------------------------------------------------- the scoring kernel vs brute force


def np_piece(o, d, kind, cx, cy, hx, hy, z0, z1):
    """numpy twin of scoring.ray_piece for one ray and many centres (cx, cy arrays): nearest t > 0 or inf."""
    t = np.full(cx.shape, np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        if kind == 0:
            dx, dy = o[0] - cx, o[1] - cy
            qa = d[0] ** 2 + d[1] ** 2
            qb = dx * d[0] + dy * d[1]
            qc = dx ** 2 + dy ** 2 - hx ** 2
            h = qb ** 2 - qa * qc
            ts = (-qb - np.sqrt(np.maximum(h, 0))) / qa
            z = o[2] + ts * d[2]
            ok = (h >= 0) & (ts > 0) & (z >= z0) & (z <= z1)
            t = np.where(ok, ts, t)
            tc = (z1 - o[2]) / d[2]
            px, py = o[0] + tc * d[0] - cx, o[1] + tc * d[1] - cy
            ok = (tc > 0) & (tc < t) & (px ** 2 + py ** 2 <= hx ** 2)
            t = np.where(ok, tc, t)
        elif kind == 1:
            zc = z0 + hx
            dx, dz = o[0] - cx, o[2] - zc
            qa = d[0] ** 2 + d[2] ** 2
            qb = dx * d[0] + dz * d[2]
            qc = dx ** 2 + dz ** 2 - hx ** 2
            h = qb ** 2 - qa * qc
            ts = (-qb - np.sqrt(np.maximum(h, 0))) / qa
            y = o[1] + ts * d[1]
            ok = (h >= 0) & (ts > 0) & (y >= cy - hy) & (y <= cy + hy)
            t = np.where(ok, ts, t)
            for ye in (cy - hy, cy + hy):
                te = (ye - o[1]) / d[1]
                px, pz = o[0] + te * d[0] - cx, o[2] + te * d[2] - zc
                ok = (te > 0) & (te < t) & (px ** 2 + pz ** 2 <= hx ** 2)
                t = np.where(ok, te, t)
        else:
            mins = np.stack([cx - hx, cy - hy, np.full_like(cx, z0)], -1)
            maxs = np.stack([cx + hx, cy + hy, np.full_like(cx, z1)], -1)
            t1, t2 = (mins - o) / d, (maxs - o) / d
            lo, hi = np.minimum(t1, t2).max(-1), np.maximum(t1, t2).min(-1)
            t = np.where((hi >= lo) & (lo > 0), lo, t)
    return t


class FakeData:
    """The parts of the twin's data the scorer reads."""

    def __init__(self, pos, quat, dirs, t, shape):
        def arr(x, dtype):
            return SimpleProxy(wp.array(x, dtype=dtype, device=DEVICE))
        self.pos_w = arr(pos.astype(np.float32), wp.vec3f)
        self.quat_w = arr(quat.astype(np.float32), wp.quatf)
        self.ray_directions_sensor = arr(dirs.astype(np.float32), wp.vec3f)
        self.true_distances = arr(t.astype(np.float32), wp.float32)
        self.hit_shape_ids = arr(shape.astype(np.int32), wp.int32)


class SimpleProxy:
    def __init__(self, a):
        self.warp = a
        self.torch = wp.to_torch(a)


def test_kernel_matches_brute_force():
    rng = np.random.default_rng(1)
    o = np.array([-0.18, -0.253, 1.6])
    # rays from the sensor to random floor points around the chair (inverted-mount-like), plus some upward ones
    tgt = np.column_stack([rng.uniform(-1.2, 3.4, 3000), rng.uniform(-1.2, 1.2, 3000), np.zeros(3000)])
    d = tgt - o
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    up = rng.normal(size=(200, 3))
    up[:, 2] = np.abs(up[:, 2])
    up /= np.linalg.norm(up, axis=1, keepdims=True)
    d = np.vstack([d, up])
    with np.errstate(divide="ignore"):
        t_floor = np.where(d[:, 2] < 0, -o[2] / d[:, 2], np.inf)
    shape = np.where(np.isfinite(t_floor), 0, -1)
    cand = pl.Candidate("right", 1.6, True, 0.0, 0.0, 0)
    far = pl.Candidate("right", 1.6, True, 0.0, 0.0, 0)
    scorer = sc.Scorer(1, np.array([sc.STOP_FLOOR]), DEVICE)
    scorer.reset_round([far])
    # move the bracket out of the way for this check: it is tested separately
    for k in ("pole_a", "pole_b", "arm_a", "arm_b", "plate_c"):
        scorer.brackets[k] = wp.array(np.array([[50.0, 50.0, 50.0]], np.float32), dtype=wp.vec3f, device=DEVICE)
    data = FakeData(o[None], np.array([[0, 0, 0, 1.0]]), d[None], t_floor[None], shape[None])
    scorer.add_frame(data, torch.zeros(1, 3, device=DEVICE))
    got = wp.to_torch(scorer.piece_counts).cpu().numpy()[0]
    xs, ys = pl.cell_centres()
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    want = np.zeros_like(got)
    for r in range(len(d)):
        t_eff = min(t_floor[r], 30.0)
        for p, piece in enumerate(pl.PIECES):
            th = np_piece(o, d[r], sc._KIND[piece.kind], X, Y, piece.half[0], piece.half[1], *piece.z)
            hit = (th >= 0.1) & (th < t_eff)
            # the kernel only walks the raster rectangle: a hit outside it isn't counted
            px, py = o[0] + th * d[r][0], o[1] + th * d[r][1]
            inside = (px >= pl.RASTER_X[0]) & (px < pl.RASTER_X[1]) & (py >= pl.RASTER_Y[0]) & (py < pl.RASTER_Y[1])
            want[p] += hit & inside
    assert got.sum() > 1000
    assert np.abs(got - want).sum() <= 0.002 * want.sum()   # float32 vs float64 at cell edges
    floor = wp.to_torch(scorer.floor_counts).cpu().numpy()[0]
    inside_floor = ((tgt[:, 0] >= pl.RASTER_X[0]) & (tgt[:, 0] < pl.RASTER_X[1]) & (tgt[:, 1] >= pl.RASTER_Y[0])
                    & (tgt[:, 1] < pl.RASTER_Y[1]))
    assert floor.sum() == pytest.approx(inside_floor.sum(), abs=3)
    stops = wp.to_torch(scorer.stop_counts).cpu().numpy()[0]
    assert stops[sc.STOP_FLOOR] == 3000 and stops[sc.STOP_NONE] == 200


def test_bracket_blocks_and_ring_counts():
    cand = pl.Candidate("right", 1.6, True, 0.0, 0.0, 0)
    o = pl.mount_pos(cand) + [0, 0, sc.CHAIR_Z]
    b = pl.bracket(cand)
    pole_mid = (b.pole[0] + b.pole[1]) / 2 + [0, 0, sc.CHAIR_Z]
    to_pole = pole_mid - o
    to_pole /= np.linalg.norm(to_pole)
    level = np.array([[0, 1.0, 0], [1.0, 0, 0]])              # horizontal: count in the all-round view
    d = np.vstack([to_pole, level])
    t_scene = np.array([5.0, np.inf, np.inf])                  # the pole ray would hit the floor at 5 m
    shape = np.array([0, -1, -1])
    scorer = sc.Scorer(1, np.array([sc.STOP_FLOOR]), DEVICE)
    scorer.reset_round([cand])
    scorer.add_frame(FakeData(o[None], np.array([[0, 0, 0, 1.0]]), d[None], t_scene[None], shape[None]),
                     torch.zeros(1, 3, device=DEVICE))
    stops = wp.to_torch(scorer.stop_counts).cpu().numpy()[0]
    assert stops[sc.STOP_BRACKET] == 1 and stops[sc.STOP_NONE] == 2
    assert wp.to_torch(scorer.floor_counts).sum().item() == 0           # blocked before the floor
    ring = wp.to_torch(scorer.ring).cpu().numpy()[0]
    assert ring.sum() == 2 and ring[27] == 1 and ring[18] == 1          # +Y is sector 27, +X sector 18
