"""Seated wheelchair-occupant mannequins: body measurements, geometry on a seat, mass properties, USD.

- :mod:`occupant.anthropometry`: body measurements per preset, tagged by source.
- :mod:`occupant.seat`: the Staxi seat the body is posed on (read from the Staxi model).
- :mod:`occupant.mannequin`: builds the seated body (visual segments, contact colliders, mass properties).
- :mod:`occupant.usd`: writes it as one USD rigid body for Isaac Lab.
"""
