# Foot-Ground Contact Sensitivity Study
### Ankle-only walking simulation — Hammer2010 model, OpenSim Moco

This pipeline investigates how the number and placement of foot-ground contact spheres affect the accuracy of a 3D walking simulation. The model uses an ankle joint only (subtalar locked), and we run a torque-driven tracking study over a range of sphere configurations (N = 6, 8, 10, 12 spheres per foot) and wedge angles (0–3°) to see which setup best reproduces experimental ground reaction forces and joint moments.

Contact parameters follow the method in van Bijlert (2025), which derives Hertz stiffness and Hunt-Crossley dissipation analytically from body mass and sphere radius.

---

## Repository layout

```
ankle_sin_subtalar/
│
├── patas/                        # Contact sphere configuration generator
│   ├── patasv12.py               # Main script — places N spheres on foot geometry
│   ├── 1_scaledH_hammer2010_UL.osim
│   ├── coordinates.mot           # IK data used to verify sphere placement
│   ├── Geometry/                 # VTP surface meshes (foot.vtp, bofoot.vtp, ...)
│   └── N{n}_{angle}/             # Pre-generated configs (one folder per variant)
│       ├── contactGeometrySet_{n}_{angle}.xml   # Sphere positions (calcn/toes frame)
│       └── contactForceSet_{n}_{angle}.xml      # Hertz stiffness, dissipation, friction
│
├── main/                         # Tracking study and supporting scripts
│   ├── sweep_N.py                # Runs MocoTrack for N = 6, 8, 10, 12 (one angle each)
│   ├── swee_n_grados.py          # Runs MocoTrack across angle variants for a fixed N
│   ├── banjilvert.py             # Standalone: computes contact params (van Bijlert 2025)
│   ├── esferas.py                # Utility: rotates sphere positions between body frames
│   ├── traking_moment.py         # Variant: adds joint moment tracking to the Moco goal
│   └── input/
│       ├── 1_scaledH_hammer2010_UL.osim
│       ├── coordinates.mot                              # Experimental IK (one gait cycle)
│       ├── grf_walk.xml                                 # External loads file (OpenSim format)
│       ├── grf_original.mot / grf_combined.mot          # Raw GRF data
│       ├── id_original.sto                              # Inverse dynamics reference
│       ├── nick_ExpressionBasedCoordinateForceSet.xml   # Joint damping / stiffness
│       ├── minMaxValues.py                              # Helper: prints coordinate ranges
│       └── Geometry/                                    # VTP meshes for the main model
│
└── plots/                        # Post-processing and visualization
    ├── GRFs.py                   # Simulated vs. experimental ground reaction forces
    ├── Torques.py / Torque_0.py  # Joint moment comparisons across configurations
    ├── Joints.py / joints_0.py   # Kinematic comparisons
    ├── CoP.py / cop_0.py         # Center of pressure trajectories
    └── grf_0.py                  # Single-configuration GRF plot
```

---

## Requirements

- **OpenSim 4.x** with Python bindings (`import opensim`)
- Python 3.9+
- `numpy`, `scipy`, `matplotlib`, `scikit-learn`, `vtk`

If you installed OpenSim via conda, the Python environment is typically activated with:

```bash
conda activate opensim
```

---

## Running the pipeline

The pre-generated configs in `patas/N*/` are ready to use, so in most cases you can start directly at step 2.

### Step 1 — Generate contact sphere configurations (optional)

`patasv12.py` places N spheres on the plantar surface of the foot using K-means clustering on the VTP geometry. It sweeps over wedge angles and writes the XML configs to `patas/N{n}_{angle}/`.

```bash
cd patas
python patasv12.py 8              # 8 spheres, angles 1–8°
python patasv12.py 12 --angles 0 1 2 3
```

Output per variant:
- `contactGeometrySet_{n}_{angle}.xml` — sphere locations in `calcn` / `toes` body frames
- `contactForceSet_{n}_{angle}.xml` — Hertz stiffness E*, dissipation α, friction coefficients

### Step 2 — Run the tracking study

`sweep_N.py` runs MocoTrack (torque-driven) for N = 6, 8, 10, 12 using the default angle-0 config. Results land in `main/results/N{n}/`.

```bash
cd main
python sweep_N.py                           # runs N=6, 8, 12 (pre-generated configs)
python sweep_N.py --n_values 8 12          # subset
python sweep_N.py --skip_existing          # resume interrupted runs
```

> **N=10** is not included by default — run `python patasv12.py 10` from the `patas/` directory first to generate those configs.

To sweep over angle variants for a fixed N, edit `cond` / `condi` at the top of `swee_n_grados.py` and run:

```bash
python swee_n_grados.py --variants 0 1 2 3
```

Each run writes three files:
- `example3DWalking_torque_driven_tracking_solution.sto` — optimal joint states and controls
- `example3DWalking_torque_driven_tracking_model.osim` — model used in that run
- `example3DWalking_torque_driven_tracking_ground_reactions.sto` — computed GRF from contact spheres

### Step 3 — Plot results

All plot scripts read from `main/results/` and compare against the experimental data in `main/input/`. Run them from the `plots/` directory:

```bash
cd plots
python GRFs.py        # overlay all configurations
python Torques.py
python CoP.py
```

---

## Contact model parameters

Contact mechanics follow **van Bijlert (2025)**. The key parameters are:

| Parameter | Value | Notes |
|-----------|-------|-------|
| Body mass | 72.6 kg | Subject-specific |
| GRF peak multiplier | 1.5 × BW | Used to set E* |
| Static/dynamic friction | 0.8 | |
| Viscous friction | 0.5 | |
| Hertz smoothing | 9.6 / R | R = sphere radius |
| Hunt-Crossley smoothing | 8.94 / √R | |

Sphere radius scales with N: from ~0.032 m (N=6) down to ~0.020 m (N=12). `banjilvert.py` prints the computed values for any configuration — edit the constants at the top of the file and run it standalone.

---

## Moco tracking setup

- **Time window:** 0.27 s – 1.32 s (single gait cycle)
- **Mesh interval:** 0.02 s → ~52 collocation nodes
- **Transcription:** Hermite-Simpson
- **Goals:**
  - State tracking weight: 0.05 (weak — lets contact forces do the work)
  - Control effort weight: 0.1
  - GRF tracking weight: 5 × 10⁻³
- **Initial guess:** built from experimental IK trajectories; reserves initialized at 0.1

The subtalar joint is effectively locked (`speed` bounds ±0.01 rad/s) to isolate ankle mechanics.

---

## Notes

- `esferas.py` is a one-off utility to rotate sphere positions from the Rajagopal body frame to the Hammer2010 frame. Only needed if you are adapting contact configs originally defined in a different model.
- The `Geometry/` folders contain the same set of VTP meshes in both `patas/` and `main/input/`. OpenSim resolves geometry relative to the `.osim` file location, so both copies are needed.
- Simulation times vary: roughly 30–90 minutes per run depending on N and solver tolerances.
