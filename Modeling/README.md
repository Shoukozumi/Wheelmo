# Modeling: digital twins of the real parts

One folder per real-world component we simulate. Each one is self-contained: a README (what the part is,
how the model was built, how accurate it is, how to use it), the scripts that build it from its source data,
and outputs ready for other work (`../Simulations`, CAD, bracket design).

| Folder | Real part | Outputs | Status |
|---|---|---|---|
| [`staxi/`](staxi/README.md) | Standard Staxi medical wheelchair, rebuilt from a phone scan | URDF + USD (Isaac Lab, PyBullet), STEP, STL | 93.9 % of the scan within 12 mm; physics checks pass |
| [`livox_mid360s/`](livox_mid360s/README.md) | Livox **Mid-360S** LiDAR (not the Mid-360) | Isaac Lab 3.0 sensor (Newton), specs, scan pattern, housing + FOV meshes, recorder for the real unit | 14/14 Isaac Lab checks pass; replays the pattern recorded from our unit |
| [`occupant/`](occupant/README.md) | Seated occupant: a 400 lb, 180 cm man (BMI 56) on the Staxi | USD rigid body (outline + mass distribution), mesh | the Staxi holds him without a seatbelt in every realistic scenario |
| [`staxi_kit/`](staxi_kit/README.md) | The Staxi with the Wheelmo kit: for now the LiDAR mount (pole on the right push handle, Mid-360S upside down at 1.60 m) | STEP (named parts), STL, renders | 8/8 fit checks pass (brake bar, occupant, stacking, height) |

Shared by all folders:
- `requirements.txt`: the CAD environment (`~/.venvs/wheelchair`, Python 3.10) for the build tools:
  `python3 -m venv ~/.venvs/wheelchair && ~/.venvs/wheelchair/bin/pip install -r requirements.txt`
- Isaac Lab code runs in `../Simulations`' environment (`uv run --project ../../Simulations ...` from a folder).
- `docs/`: tool cheat sheets. `.vscode/`: interpreter and OCP CAD Viewer settings.

Adding a component: a new folder named after the part's model (e.g. `arducam_xxx/`) with:
- a README covering what the part is, a quick start, what's modelled, validation and known gaps;
- every number in one file, tagged by source (`[spec]`, `[S]`, `[derived]`, `[est]`, ...);
- scripts that rebuild every output from the source files (downloads stay out of git);
- review images in `review/`.
