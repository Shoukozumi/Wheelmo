"""Livox Mid-360S: every number the digital twin uses, in one place.

This is the Mid-360S (SDK device type 35, released April 2026), NOT the older Mid-360 (type 9) or the newer
Mid-360L (type 41). Livox says the S only changed "non-critical" parts of the Mid-360 (enclosure, locking ring,
internal frame, wiring harness), so a few Mid-360 values stand in where Livox publishes nothing for the S;
those are tagged [360].

Sensor frame = Livox point-cloud frame (user manual section 3.4): origin O on the body's vertical axis,
47.0 mm above the bottom mounting face; +X points away from the M12 connector; +Z points up out of the dome;
right-handed, so +Y = Z x X. Units: metres, seconds, degrees.

Source tags:
    [S]        official Mid-360S document: specs page livoxtech.com/mid-360s/specs, user manual v1.0
               (2026.04), FAQ, Livox-SDK2 / livox_ros_driver2
    [360]      published for the Mid-360 only; used as a stand-in for the S
    [derived]  computed by us from an official file (the STEP model or the scan-pattern table)
    [ours]     measured on our own unit (SN ARMCP8L0030814, firmware 35.1.1.8) with tools/recording/, 2026-12-01
    [est]      our estimate; replace it with a measurement

Full sources and the reasoning behind every value: docs/research/report.md.
"""

from __future__ import annotations

import math

# ---------------------------------------------------------------- identity
MODEL = "Livox Mid-360S"
SDK_DEVICE_TYPE = 35            # [S] kLivoxLidarTypeMid360s in Livox-SDK2 livox_lidar_def.h (Mid-360 = 9)
DRIVER_CONFIG_KEY = "Mid360s"   # [S] livox_ros_driver2 MID360s_config.json

# ---------------------------------------------------------------- optics and scanning
WAVELENGTH_NM = 905             # [S] Class 1 eye-safe (IEC 60825-1:2014)
HFOV_DEG = (0.0, 360.0)         # [S]
VFOV_DEG = (-7.0, 52.0)         # [S] "typical value"; Livox's Mid-360 table spans -7.21..+52.16
# Our unit sees further: 0.1 / 99.9 % of its rays lie within -7.86..+53.33 (extremes -8.12 / +53.74), and the
# edges vary with azimuth (lowest toward +X, -8.1; highest toward -Y, -4.4): pattern.elevation_edges() [ours]
VFOV_MEASURED_DEG = (-7.86, 53.33)
NUM_BEAMS = 4                   # [derived] 4 interleaved beams in the pattern table; the ROS driver also uses
                                #           4 lines for the 360/360S (Livox never states a channel count)
POINT_RATE_HZ = 200_000         # [S] first return; [ours] 200,000 exactly over 180 s, no packets lost
RAY_PERIOD_S = 1.0 / POINT_RATE_HZ  # [derived] 5 us between consecutive points
FRAME_RATE_HZ = 10.0            # [S] typical; a "frame" is a time slice cut by the driver, not a hardware frame
POINTS_PER_FRAME = int(POINT_RATE_HZ / FRAME_RATE_HZ)  # 20,000
RETURNS = 1                     # [S] single echo, first return
NON_REPETITIVE = True           # [S] the only scan mode the S supports
# Average angular resolution of the accumulated cloud (the pattern fills in over time) [S] FAQ #14
ANGULAR_RES_DEG_AT_S = {0.1: 1.3, 0.5: 0.5}
ANGULAR_RES_BEST_DEG = 0.1      # [S]
# FOV coverage vs integration time, read by eye from the manual's plot (section 2.2) [S]; on a 0.5 deg grid
# (pattern.coverage) Livox's Mid-360 table gives 21.0 / 50.8 / 66.3 / 82.8 / 91.0 % and our recorded pattern
# 19.8 / 48.1 / 64.8 / 84.4 / 89.9 % [ours]
LIVOX_COVERAGE_CURVE = {0.1: 0.22, 0.3: 0.50, 0.5: 0.675, 1.0: 0.85, 1.5: 0.95}

# ---------------------------------------------------------------- range
BLIND_ZONE_M = 0.1              # [S] no points closer than this
REFERENCE_ONLY_M = 0.2          # [S] points at 0.1-0.2 m are "for reference only"
RANGE_10PCT_M = 40.0            # [S] at 10 % reflectivity, 100 klx sunlight; typical, near the bottom of the FOV
RANGE_80PCT_M = 70.0            # [360] not published for the S (its sheet lists a 100 m cut-off instead)
RANGE_CUTOFF_M = 100.0          # [S] no points beyond this
# Max range vs Lambertian reflectivity rho (0..1): 40 m * (rho / 0.10) ** 0.27, which passes through 40 m at
# 10 % and 70 m at 80 % (the fit used by mathaimp/livox_gz_sim) [derived from S + 360]. Range also shrinks
# toward the top of the FOV; Livox shows that only qualitatively, so it isn't modelled.
RANGE_REFLECTIVITY_EXPONENT = 0.27
# Dark, polished or thin objects closer than 1 m may be missed ("cannot be guaranteed") [S] specs footnote
UNRELIABLE_CLOSE_M = 1.0
# A 3 cm dark pole (a shinai, reflectivity ~8) at 1.03 m: seen in every 0.1 s frame (median 19 points, min 14),
# but only 70 % of the rays that geometrically hit it came back, and it looks 2.5 cm wide (rays grazing its
# edges miss). Range 1.022 m vs 1.02 m measured, sd 2.4 cm. Not modelled: the twin returns every ray. [ours]
THIN_POLE_RETURN_FRACTION = 0.70

# ---------------------------------------------------------------- noise (1 sigma, 80 % target, 25 C)
RANGE_SIGMA_M = ((0.2, 0.04), (10.0, 0.02))  # [S] <= 4 cm at 0.2 m, <= 2 cm at 10 m (Mid-360: 3 cm at 0.2 m).
                                             #     Livox gives upper bounds at two ranges only; the twin
                                             #     interpolates linearly between them and holds them outside.
ANGULAR_SIGMA_DEG = 0.15        # [S] "< 0.15 deg"; applied per axis in the twin
FALSE_ALARM_RATE = 1e-4         # [S] < 0.01 % at 100 klx

# ---------------------------------------------------------------- point data (what the real sensor sends)
POINTS_PER_PACKET = 96          # [S] protocol; one ns timestamp per packet, points equally spaced in time
SPHERICAL_ANGLE_UNIT_DEG = 0.01  # [S] spherical mode: zenith theta and azimuth phi in 0.01 deg, depth in mm
REFLECTIVITY_RANGE = (0, 255)   # [S] 0-150: 0-100 % Lambertian; 151-255: retro-reflectors
NO_RETURN_XYZ = (0.0, 0.0, 0.0)  # [S] Cartesian mode reports a ray with no return as (0, 0, 0)

# ---------------------------------------------------------------- IMU (not simulated yet)
IMU_CHIP = "TDK ICM40609"       # [S]
IMU_RATE_HZ = 200.0             # [S] default; 50/100/200/500 Hz settable from firmware 0112
IMU_ACCEL_RANGE_G = 4.0         # [S] default (+-4 .. +-32 g settable)
IMU_GYRO_RANGE_DPS = 2000.0     # [S] default (+-15.625 .. +-2000 dps settable)
IMU_POS_M = (0.011, 0.02329, -0.04412)  # [S] in the sensor frame, axes aligned with it (same as the Mid-360)

# ---------------------------------------------------------------- body and mounting (sensor frame, metres)
BODY_SIZE_M = (0.065, 0.065, 0.060)   # [S] 65 x 65 x 60 mm (height +-0.8 mm)
LENGTH_WITH_CONNECTOR_M = 0.071       # [S] (Mid-360: 73 mm)
MASS_KG = 0.265                       # [S]
ORIGIN_ABOVE_BASE_M = 0.047           # [S] O is 47.0 mm above the mounting face
BASE_Z_M = -ORIGIN_ABOVE_BASE_M       # the mounting face is the plane z = -0.047
TOP_Z_M = 0.060 - ORIGIN_ABOVE_BASE_M  # [derived] flat top of the dome, z = +0.013
WINDOW_RADIUS_M = 0.022               # [derived] spherical optical window, centred at z = -0.0077
WINDOW_CENTRE_Z_M = -0.0077           # [derived]
# Mounting face: 4 x M3, 5 mm deep, on a 48 x 36 mm pattern [S]; positions [derived] from the STEP
M3_HOLES_XY_M = ((0.024, 0.018), (0.024, -0.018), (-0.024, 0.018), (-0.024, -0.018))
M3_HOLE_DEPTH_M = 0.005
LOCATING_HOLE_XY_M = (0.0, -0.016)    # [derived] dia 3.0 (+0.1/0) mm, 1.8 mm deep [S]
LOCATING_SLOT_XY_M = (0.0, 0.023)     # [derived] 3.0 mm wide, 5 mm long along y, 1.8 mm deep [S]
CONNECTOR = "M12 A-coded 12-pin male, IP67"  # [S] exits toward -X
CONNECTOR_AXIS_Z_M = 0.0173 - ORIGIN_ABOVE_BASE_M  # [S] axis 17.3 mm above the base (Mid-360: 14.3 mm)
CONNECTOR_TIP_X_M = -0.0383           # [derived] connector end, 5.9 mm proud of the body
# The real FOV boundary cones don't start exactly at O [derived from the official FOV STEP]: the +52 deg cone's
# apex is 0.6 mm below O and the -7 deg cone's 4.2 mm below. The twin casts every ray from O.
FOV_APEX_BELOW_O_M = {52.0: 0.0006, -7.0: 0.0042}
# Mass properties: not published. Centre of mass guessed low in the body (base plate, motor); inertia of a
# uniform 65 x 65 x 60 mm box. Only matters if the sensor rides on a light, moving part.
COM_M = (0.0, 0.0, -0.022)            # [est]
INERTIA_KG_M2 = tuple(MASS_KG / 12.0 * (a * a + b * b) for a, b in ((0.065, 0.060), (0.065, 0.060), (0.065, 0.065)))

# ---------------------------------------------------------------- mounting rules [S] user manual 2.1, 3.1
MIN_CLEARANCE_AROUND_M = 0.010        # keep 10 mm free around the body
UPSIDE_DOWN_MIN_HEIGHT_M = 0.5        # mounting surface at least 0.5 m above the ground when inverted
HEAT_SINK_PLATE = "metal, >= 3 mm thick, >= 10,000 mm^2 exposed to air"
# Nothing may block the FOV, not even glass; no hood; don't point two LiDARs straight at each other.

# ---------------------------------------------------------------- power and environment [S]
SUPPLY_V = (9.0, 27.0)                # 12 V recommended; no PoE
POWER_W = 6.5                         # typical; 18 W for ~8 s at start-up, 14 W self-heating below 0 C
OPERATING_TEMP_C = (-20.0, 55.0)
IP_RATING = "IP67"


def range_sigma(distance_m: float) -> float:
    """1-sigma range noise [m] at ``distance_m``: linear between the two published points, flat outside."""
    (d0, s0), (d1, s1) = RANGE_SIGMA_M
    t = min(max((distance_m - d0) / (d1 - d0), 0.0), 1.0)
    return s0 + t * (s1 - s0)


def max_range(reflectivity: float) -> float:
    """Max detection range [m] for a Lambertian target of ``reflectivity`` (0..1), capped at the cut-off."""
    if reflectivity <= 0.0:
        return 0.0
    return min(RANGE_10PCT_M * (reflectivity / 0.10) ** RANGE_REFLECTIVITY_EXPONENT, RANGE_CUTOFF_M)


def floor_visible_from(height_m: float, pitch_deg: float = 0.0, inverted: bool = False,
                       fov_deg: tuple[float, float] = VFOV_DEG) -> float:
    """Distance [m] at which the lowest ray first reaches a flat floor, for a sensor at ``height_m``.

    ``pitch_deg`` tilts the sensor nose-down (positive) about its y-axis; only the steepest ray in the vertical
    plane of the tilt is considered. ``inverted`` mounts it upside down (the FOV becomes -52..+7 deg).
    ``fov_deg`` is the (lowest, highest) elevation in the sensor frame: the datasheet's by default; on our unit
    it depends on the direction, e.g. ``(pattern.lowest_toward(p, 0.0), ...)`` for the floor straight ahead.
    Returns ``inf`` if no ray points below the horizon.
    """
    lowest = -fov_deg[1] if inverted else fov_deg[0]
    depression = -(lowest - pitch_deg)
    if depression <= 0.0:
        return math.inf
    return height_m / math.tan(math.radians(depression))
