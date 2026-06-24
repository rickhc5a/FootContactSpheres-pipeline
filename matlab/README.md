# Foot-Ground Contact Spheres Pipeline — MATLAB Translation

This folder contains MATLAB translations of every Python script in the
**FootContactSpheres-pipeline** repository. The physics, model structure, and
workflow are identical to the Python originals; only the language and API
idioms differ.

> **Parent project:** [FootContactSpheres-pipeline](../README.md) — foot-ground
> contact sensitivity study using OpenSim Moco on the Hammer2010 model
> (ankle-only, torque-driven tracking).

---

## Requirements

| Requirement | Version / Notes |
|---|---|
| **OpenSim** | 4.x with MATLAB bindings installed and on the MATLAB path |
| **MATLAB** | R2016b or newer (local functions in scripts require R2016b+) |
| **Statistics and Machine Learning Toolbox** | Required by `patasv12.m` (`kmeans`, `alphaShape`) |
| **VTP geometry** | `.vtp` files must be in **ASCII** format — run `vtpbinary2ascii.m` if they are binary |

### Adding OpenSim to the MATLAB path

After installing OpenSim, run the setup script once per MATLAB session (or add
it to `startup.m`):

```matlab
% Typical path — adjust to match your OpenSim installation
addpath('C:/OpenSim 4.5/bin');
addpath('C:/OpenSim 4.5/sdk/Matlab');
opensimRoot = 'C:/OpenSim 4.5';
setupOpenSimMatlab(opensimRoot);
```

Then verify with:

```matlab
import org.opensim.modeling.*;
m = Model();   % should not error
```

---

## File overview

### Shared utilities

| File | Description |
|---|---|
| `read_sto.m` | Reads any OpenSim `.sto` / `.mot` file into a `time` vector and a struct of column arrays. Used by all plot scripts. |
| `load_vtp.m` | Reads ASCII VTK PolyData (`.vtp`) files and returns an Nx3 point array scaled by the model's scale factors. Required by `patasv12.m`. |

### Contact sphere generation (`patas/`)

| File | Python original | Description |
|---|---|---|
| `patasv12.m` | `patas/patasv12.py` | Generates sphere configurations for N = 6, 8, 10, 12 over wedge angles 0–8°. Writes `contactGeometrySet_*.xml`, `contactForceSet_*.xml`, a plantar-view PNG, and an `.osim` model per variant. |
| `banjilvert.m` | `main/banjilvert.py` | Standalone: computes Hertz stiffness E\* and Hunt-Crossley dissipation α from body mass / sphere radius (van Bijlert 2025). Writes `contact_force_set.xml`. |
| `vtpbinary2ascii.m` | `*/vtpbinary2ascii.py` | Converts binary VTP files to ASCII format so `load_vtp.m` can parse them. Delegates to Python+VTK if available; otherwise prints ParaView instructions. |

### Frame conversion utility (`main/`)

| File | Python original | Description |
|---|---|---|
| `esferas.m` | `main/esferas.py` | One-off utility: rotates sphere positions from the Rajagopal body frame into the Hammer2010 frame using the rotation matrix at midstance (t = 0.65 s). |

### Tracking studies (`main/`)

| File | Python original | Description |
|---|---|---|
| `sweep_N.m` | `main/sweep_N.py` | Runs a torque-driven MocoTrack for N = 6, 8, 12 (angle 0). Results in `main/results/N{n}/`. |
| `swee_n_grados.m` | `main/swee_n_grados.py` | Sweeps wedge-angle variants for a fixed N. Uses **Legendre-Gauss-Radau 3** transcription + **Bordalba2023** kinematic constraints. Computes and saves joint moments via `calcGeneralizedForces`. |
| `traking_moment.m` | `main/traking_moment.py` | Like `swee_n_grados.m` but adds a `MocoGeneralizedForceTrackingGoal` with 100× weight on ankle joints. Falls back to GRF-only if the ID file is not found. |

### Helper (input preprocessing)

| File | Python original | Description |
|---|---|---|
| `minMaxValues.m` | `main/input/minMaxValues.py` | Prints min/max of any coordinate in `coordinates.mot` in both degrees and radians. Useful for setting state bounds. |

### Post-processing and plots (`plots/`)

| File | Python original | Description |
|---|---|---|
| `GRFs.m` | `plots/GRFs.py` | 3×2 grid comparing simulated vs. experimental GRF for all angle variants of one N. |
| `grf_0.m` | `plots/grf_0.py` | Cross-N GRF comparison (N=6, 8, 12 at angle 0) normalized by bodyweight. 1×2 layout. |
| `Joints.m` | `plots/Joints.py` | Joint kinematics vs. IK reference for all angle variants of one N. |
| `joints_0.m` | `plots/joints_0.py` | Cross-N joint kinematics at angle 0. Gait-cycle normalized X-axis with toe-off at 63%. |
| `Torques.m` | `plots/Torques.py` | Joint moments from the Moco solution (`reserve × optimal_force`) vs. inverse dynamics. |
| `Torque_0.m` | `plots/Torque_0.py` | Cross-N joint moments from `*_joint_moments.sto` vs. inverse dynamics. |
| `CoP.m` | `plots/CoP.py` | Simulated vs. experimental center of pressure relative to the calcaneus (AP and ML), per angle variant. |
| `cop_0.m` | `plots/cop_0.py` | Cross-N CoP comparison at angle 0. AP in cm, ML in mm. |

---

## Running the pipeline

Every script contains a `% ─── CONFIG ───` block near the top with variables
that replace the command-line arguments of the Python originals. Edit those
variables and then run the script from the directory shown in its header
comment.

### Step 1 — (Optional) Generate contact sphere configurations

```matlab
% From MATLAB, with the working directory set to patas/
cd('path/to/patas')

% Edit these variables at the top of patasv12.m before running:
%   N_SPHERES = 8;
%   METHOD    = 'falisse';   % or 'matematica'
%   ANGLES    = 1:8;

run('../translated/patasv12.m')
```

Pre-generated configs in `patas/N*/` are ready to use, so this step is
optional unless you want a new N or angle set.

> **Note:** `patasv12.m` requires the `.vtp` geometry files in `patas/Geometry/`
> to be in ASCII format. Run `vtpbinary2ascii.m` from that directory first if
> they are binary (binary files contain `format="appended"` in their header).

### Step 2 — Run the tracking study

```matlab
% From MATLAB, with the working directory set to main/
cd('path/to/main')

% To run the cross-N sweep (N = 6, 8, 12 at angle 0):
%   Edit N_VALUES and SKIP_EXISTING in sweep_N.m, then:
run('../translated/sweep_N.m')

% To sweep wedge angles for a fixed N (e.g. N=12):
%   Edit COND = 'N12', CONDI = 12, VARIANTS = [0 1 2 3] in swee_n_grados.m
run('../translated/swee_n_grados.m')

% To add joint moment tracking:
%   Edit COND, CONDI, VARIANTS, and ID_FILE in traking_moment.m
run('../translated/traking_moment.m')
```

Each run writes to `main/results/{COND}_{variant}/`:

```
example3DWalking_torque_driven_tracking_solution.sto
example3DWalking_torque_driven_tracking_model.osim
example3DWalking_torque_driven_tracking_ground_reactions.sto
example3DWalking_torque_driven_tracking_joint_moments.sto  ← (swee_n_grados, traking_moment only)
```

### Step 3 — Plot results

```matlab
% From MATLAB, with the working directory set to plots/
cd('path/to/plots')

% Add the translated folder to the path so read_sto.m is found
addpath('../translated')

% Edit COND / MODELS / VARIANTS at the top of each script, then run:
run('../translated/GRFs.m')
run('../translated/Joints.m')
run('../translated/CoP.m')

% Cross-N comparisons (N=6, N=8, N=12 at angle 0):
run('../translated/grf_0.m')
run('../translated/joints_0.m')
run('../translated/Torque_0.m')
```

Figures are saved as high-resolution PNGs in the `plots/` directory.

---

## Key differences from the Python version

| Python | MATLAB |
|---|---|
| `import opensim as osim` | `import org.opensim.modeling.*` (inside each function/script) |
| `osim.Model(path)` | `Model(path)` |
| `for i in range(n):` | `for i = 0:n-1` (OpenSim objects use 0-based indexing) |
| `np.zeros(n)` | `zeros(n, 1)` |
| `np.deg2rad(x)` | `deg2rad(x)` |
| `os.path.join(a, b)` | `fullfile(a, b)` |
| `os.path.exists(p)` | `exist(p, 'file')` or `exist(p, 'dir')` |
| `os.makedirs(d)` | `mkdir(d)` |
| `os.path.dirname(__file__)` | `fileparts(mfilename('fullpath'))` |
| `argparse` arguments | Variables in the `CONFIG` block at the top of each script |
| `interp1d(...)(x)` | `interp1(xp, fp, x, 'linear', 'extrap')` |
| `plt.subplots(m, n)` | `figure; subplot(m, n, k)` |
| `fig.savefig(path, dpi=300)` | `exportgraphics(fig, path, 'Resolution', 300)` |
| `pd.read_csv(path, sep='\t', skiprows=n)` | `readtable(path, detectImportOptions(...))` |
| `xml.etree.ElementTree` | `xmlread` / `xmlwrite` (DOM-based) |
| `sklearn.cluster.KMeans` | `kmeans` (Statistics and Machine Learning Toolbox) |
| `scipy.spatial.Delaunay` + manual alpha-shape | `alphaShape` (built-in since R2014b) |
| `MocoWeight(path, val)` | `MocoWeight(path, val)` — same |
| `Vector` / `StdVectorString` | Same class names, identical API |

---

## Contact model parameters (reference)

These are the values used across the pipeline for the 72.6 kg subject:

| Parameter | N=6 | N=8 | N=12 |
|---|---|---|---|
| Sphere radius | 0.032 m | 0.028 m | 0.020 m |
| Stiffness E\*₁ | ~1 000 000 N/m | scaled | scaled |
| Dissipation α | ~2.0 s/m | scaled | scaled |
| Static friction | 0.8 | 0.8 | 0.8 |
| Dynamic friction | 0.8 | 0.8 | 0.8 |
| Viscous friction | 0.5 | 0.5 | 0.5 |
| Transition velocity | 0.2 m/s | 0.2 m/s | 0.2 m/s |

Parameters scale with sphere radius following **van Bijlert (2025)** (analytical
derivation) or **Falisse (2022)** (reference-subject scaling). Select the method
via the `METHOD` variable in `patasv12.m` and `banjilvert.m`.

---

## Moco tracking setup

| Setting | `sweep_N.m` | `swee_n_grados.m` / `traking_moment.m` |
|---|---|---|
| Time window | 0.27–1.32 s | 0.20–1.66 s |
| Mesh interval | 0.02 s | 0.02 s |
| Transcription | Hermite-Simpson | Legendre-Gauss-Radau 3 |
| Kinematic constraints | default | Bordalba2023 |
| State tracking weight | 0.05 | 0.05 |
| Control effort weight | 0.1 | 1.0 |
| GRF tracking weight | 5×10⁻³ | 5×10⁻³ |
| Moment tracking weight | — | 1×10⁻² (`traking_moment.m` only) |
| Convergence tolerance | 1×10⁻² | 1×10⁻³ |
| Constraint tolerance | 1×10⁻³ | 1×10⁻⁴ |

The subtalar joint is effectively locked (`speed` bounds ±0.01 rad/s) and
`pelvis_ty/value` tracking weight is set to 0 so vertical pelvis position is
driven by contact forces rather than the IK reference.

---

## References

- **van Bijlert, P.A.** (2025). Analytical derivation of foot-ground contact
  parameters for musculoskeletal simulations.
- **Falisse, A. et al.** (2022). Rapid predictive simulations with complex
  musculoskeletal models suggest that diverse healthy and pathological human
  gaits can emerge from similar control strategies. *Journal of the Royal
  Society Interface.*
- **Bordalba, M. et al.** (2023). Direct collocation methods for trajectory
  optimization in constrained robotic systems. *IEEE Transactions on Robotics.*
- **Seth, A. et al.** (2018). OpenSim: Simulating musculoskeletal dynamics and
  neuromuscular control to study human and animal movement. *PLOS Computational
  Biology.*
