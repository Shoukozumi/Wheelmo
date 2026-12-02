"""Digital twin of the Livox Mid-360S LiDAR.

- :mod:`livox_mid360s.specs`: every number, tagged by source (pure Python).
- :mod:`livox_mid360s.pattern`: the scan pattern, its timing and coverage (numpy).
- :mod:`livox_mid360s.isaac`: the Isaac Lab 3.0 sensor (needs Isaac Lab with the Newton backend).

The Isaac Lab module is not imported here, so the first two work without the simulator.
"""

from . import specs

__all__ = ["specs"]
