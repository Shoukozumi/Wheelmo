# Wheelmo

Autonomy kit that bolts onto standard Staxi wheelchairs: drive kit, Livox Mid-360S LiDAR, two cameras.

| Folder / file | What |
|---|---|
| `Modeling/` | Digital twins of the real parts, one folder each: the Staxi wheelchair (`staxi/`, CAD + URDF / USD / STEP from a phone scan) and the Livox Mid-360S LiDAR (`livox_mid360s/`, Isaac Lab sensor), and a seated 400 lb occupant (`occupant/`). See `Modeling/README.md` |
| `Simulations/` | Isaac Lab 3.0 simulation (`wheelmo_sim`): corridor scenes, sensors, baseline planner. Will import the Staxi from `Modeling/` |
| `sensor_placement_strategy.md` | How we'll choose LiDAR and camera mounts on the Staxi using simulation |
