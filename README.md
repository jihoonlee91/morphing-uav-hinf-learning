<div align="center">

# Learning-Ready H∞ Control for a Morphing Aircraft

**Mixed-sensitivity H∞ controllers synthesized across the morphing envelope — a data generator for learning to tune controllers.**

![MATLAB](https://img.shields.io/badge/MATLAB-0076A8?style=flat-square&logo=mathworks&logoColor=white)
![GNU Octave](https://img.shields.io/badge/GNU%20Octave-0790C0?style=flat-square&logo=octave&logoColor=white)
![Simulink](https://img.shields.io/badge/Simulink-0076A8?style=flat-square)
![LPVTools](https://img.shields.io/badge/LPVTools-H%E2%88%9E%20synthesis-555?style=flat-square)
[![MATLAB CI](https://github.com/jihoonlee91/morphing-uav-hinf-learning/actions/workflows/matlab.yml/badge.svg)](https://github.com/jihoonlee91/morphing-uav-hinf-learning/actions/workflows/matlab.yml)
[![Octave CI](https://github.com/jihoonlee91/morphing-uav-hinf-learning/actions/workflows/octave.yml/badge.svg)](https://github.com/jihoonlee91/morphing-uav-hinf-learning/actions/workflows/octave.yml)
[![Open in MATLAB Online](https://www.mathworks.com/images/responsive/global/open-in-matlab-online.svg)](https://matlab.mathworks.com/open/github/v1?repo=jihoonlee91/morphing-uav-hinf-learning&file=quickstart.m)
![Status](https://img.shields.io/badge/status-research%20prototype-orange?style=flat-square)

</div>

## Highlights

- Mixed-sensitivity H∞ controllers synthesized automatically at every flight and morphing condition of a span-and-sweep morphing UAV.
- The output is (condition, tuned controller) pairs: training data for a neural network that replaces a hand-built gain schedule.
- The same pipeline with PID gains was published in *JKSAS* 2024; this is its H∞ counterpart (research prototype).
- No MATLAB license needed for the core pipeline: trim, linearization, H∞ synthesis and the closed-loop checks also run on GNU Octave. The [quickstart](#quickstart) takes under a minute on one CPU core.
- Tested in CI on MATLAB R2024b, the latest MATLAB release and GNU Octave 8.4.

## Why

Hand-tuning a robust controller at every flight and morphing condition does not scale. If tuned controllers can be generated automatically across the envelope, a neural network can learn the mapping **flight condition → controller parameters** and replace the hand-built schedule. This repository is the H∞ side of that idea; the PID version was published as [Gain Scheduling Using Deep Neural Network for Morphing Aircraft](https://jihoonlee91.github.io/papers/2024-dnn-gain-scheduling-morphing-ko.html) (*JKSAS 2024*).

## How it works

```mermaid
flowchart LR
    A["Span-sweep morphing UAV<br/>(XFLR5 aero data)"] --> B["Trim & linearize<br/>per condition"]
    B --> C["Mixed-sensitivity H∞<br/>synthesis (mixsyn / hinfsyn)"]
    C --> D[("(condition, tuned controller)<br/>pairs")]
    D -.-> E["Neural-network tuner<br/>(next step)"]
```

- Aircraft: a span-and-sweep morphing UAV (span 3 → 4.5 m, sweep 0 → 40°), aerodynamic coefficients from XFLR5 — the same airframe as the AIAA 2019 and JKSAS 2024 papers below. The morphing state is η = [η₁ η₂] = [span sweep], each from 0 (retracted, unswept) to 1 (extended, fully swept).
- Aerodynamic database, nonlinear and linearized aircraft models, mass/inertia distribution
- Baseline **LQR** and **mixed-sensitivity H∞** designs, with trim and eigenvalue/mode analysis across morphing configurations
- **Nonlinear closed-loop checks**: `nonlinear_aoa_step.m` integrates the longitudinal equations of motion with the controller in the loop (MATLAB or Octave, no Simulink); the Simulink models are in the root and in `nonlinearSIM/` (see [Known limitations](#known-limitations))

## Install

```bash
git clone https://github.com/jihoonlee91/morphing-uav-hinf-learning.git
cd morphing-uav-hinf-learning
```

`quickstart.m`, `main.m`, `morphing_eig.m`, `plot_step.m` and the tests call `setup_paths.m`, which puts the repository on the path, plus the bundled LPVTools in MATLAB or the stand-ins below in Octave. Before running any other script on its own, run `setup_paths` once per session.

**MATLAB**

- MATLAB R2021b or later; CI tests R2024b and the latest release
- Control System Toolbox, Robust Control Toolbox (`mixsyn`), Optimization Toolbox (`fmincon` for trim), Aerospace Toolbox (`atmosisa`)
- For the Simulink models only: Simulink and Aerospace Blockset (`model.slx` was saved in R2021b; `model.slx.r2014b` is an older-format copy). For `plot_aero.m` only: Curve Fitting Toolbox (`fit`)
- LPVTools v1.0 is bundled (`LPVToolsV1.0/`, and a copy inside `nonlinearSIM/`)

**GNU Octave** (free)

- GNU Octave with the `control` and `optim` packages. Tested with the Ubuntu 24.04 packages that CI uses: Octave 8.4.0, control 4.0.1, optim 1.6.2:

  ```bash
  sudo apt-get install octave octave-control octave-optim
  ```

  On other systems, install Octave from [octave.org](https://octave.org) and the packages from Octave Forge (`pkg install -forge control`, and `optim` with its dependencies `struct` and `statistics`).
- Octave has no Aerospace Toolbox, so `setup_paths` adds `compat/octave/`: small stand-ins for `atmosisa`, `angle2quat`, `quat2dcm`, `quat2angle`, `quatnormalize`, `makeweight` and `optimoptions` with the MATLAB conventions. `tests/test_toolbox_conventions.m` holds the MATLAB functions and the stand-ins to the same reference values.

| | MATLAB | GNU Octave |
|---|:-:|:-:|
| Trim, linearization, LQR, H∞ dataset, quickstart, `tests/test_*.m` | ✓ | ✓ |
| LPV model with the bundled LPVTools (`main.m`, `morphing_eig.m`, `plot_step.m`) | ✓ | — |
| Simulink models (`model.slx`, `gtm_design.slx`, `nonlinearSIM/`) | with Simulink | — |

## Quickstart

```matlab
quickstart                                    % MATLAB, from the repository root
```

```bash
octave --no-gui --eval quickstart             # GNU Octave (headless: xvfb-run -a octave --no-gui --eval quickstart)
```

`quickstart.m` takes about 27 s in GNU Octave 8.4 on one CPU core and 17–33 s in MATLAB R2024b / R2026b on GitHub-hosted runners. It

1. trims straight and level flight at 20 m/s and 300 m on a 5 × 5 grid of span and sweep, linearizes, and extracts the short-period model (the way `main.m` does);
2. designs one mixed-sensitivity H∞ angle-of-attack controller per condition with the same weights everywhere (`hinf_design.m`);
3. checks every loop: closed-loop stability and γ < 1 on the linear model, and a 1° AoA step on the nonlinear longitudinal model at the corners and center of the envelope;
4. writes `results/hinf_dataset.csv` (one row per condition: η, trim, short-period derivatives, γ, and the controller's transfer-function coefficients) and the two figures below.

Nothing in the pipeline is random, so every run gives the same numbers. The dataset generator is a function you can call on any grid:

```matlab
setup_paths; spec_data; aero_data                 % paths and model data (globals)
data = hinf_dataset(0:0.1:1, 0:0.1:1);            % 121 conditions at 20 m/s, 300 m
data(1)                                           % eta1, eta2, trim, Zalpha, ..., gamma, K, Knum, Kden
```

The H∞ design (`hinf_design.m`) shapes S = 1/(1 + GK), KS and T = 1 − S for the elevator-to-AoA channel with W₁ = `makeweight(1000, [4 1], 0.5)` (0.1 % steady-state error, ~4 rad/s bandwidth, |S| ≤ 2), W₂ = 0.1 and W₃ = `makeweight(0.5, [20 1], 10)` (roll-off above the 20 rad/s actuator bandwidth). It returns the central controller for γ = 0.8 rather than the optimum (γ ≈ 0.68): near the optimum the central controller has a fast pole that jumps between 700 and 2900 rad/s from one condition to the next. These weights are an illustrative design for this repository, not the controllers of the related publications.

## Results

Generated by `quickstart.m` with GNU Octave 8.4.0 (control 4.0.1); [`results/hinf_dataset.csv`](results/hinf_dataset.csv) holds all 25 conditions. MATLAB R2024b and R2026b give the same numbers at the precision shown here: over all 25 conditions their trims differ from Octave's by at most 0.0006° in AoA and elevator and 2 × 10⁻⁵ in throttle, because MATLAB's `fmincon` stops at a looser trim tolerance, and the short-period derivatives, γ and the controller coefficients agree to 3 × 10⁻⁶ of each column's largest value. CI regenerates `results/` on both platforms on every push and fails if any column of the dataset drifts from the committed file by more than 0.1 % of that column's largest value (`tests/check_results.m`).

<p align="center"><img src="results/short_period_poles.png" width="520" alt="Short-period poles over the span-sweep grid"></p>

Open-loop short-period poles over the 5 × 5 grid (the two-state model of `main.m`). Sweeping the wing back raises the frequency and lowers the damping; extending the span raises the damping.

<p align="center"><img src="results/aoa_step.png" alt="AoA step responses"></p>

Left: elevator-to-AoA step responses at the nine table nodes, open loop (dotted, scaled to unit steady state) and with the H∞ controllers (solid) — the controllers make the response nearly identical across the envelope. Middle and right: the same controllers on the nonlinear longitudinal model for a 1° AoA command with the throttle held at trim.

Trim, short-period mode and achieved γ at the nine table nodes (20 m/s, 300 m):

| span η₁ | sweep η₂ | AoA [deg] | throttle | elevator [deg] | short-period ω<sub>n</sub> [rad/s] | ζ | γ |
|:-:|:-:|--:|--:|--:|--:|--:|--:|
| 0 | 0 | 3.36 | 0.189 | -0.22 | 4.93 | 0.61 | 0.780 |
| 0.5 | 0 | 2.42 | 0.179 | 0.26 | 4.88 | 0.73 | 0.781 |
| 1 | 0 | 1.78 | 0.175 | 0.61 | 4.78 | 0.87 | 0.781 |
| 0 | 0.5 | 4.15 | 0.199 | -2.19 | 6.00 | 0.46 | 0.781 |
| 0.5 | 0.5 | 3.19 | 0.189 | -2.42 | 6.65 | 0.50 | 0.781 |
| 1 | 0.5 | 2.55 | 0.183 | -2.85 | 7.35 | 0.52 | 0.782 |
| 0 | 1 | 5.94 | 0.220 | -4.94 | 6.54 | 0.35 | 0.781 |
| 0.5 | 1 | 4.90 | 0.206 | -6.00 | 7.44 | 0.37 | 0.781 |
| 1 | 1 | 4.27 | 0.200 | -7.45 | 8.36 | 0.38 | 0.782 |

All 25 loops are stable with γ between 0.780 and 0.782 (γ < 1 means all three weighted specifications are met), and the worst nonlinear AoA error from 1 to 3 s after the step is 2.9 % of the step.

## Tests

```matlab
results = runtests("tests")                   % MATLAB, from the repository root
```

```bash
octave --no-gui --eval "addpath tests; run_tests"    # GNU Octave
```

The `tests/test_*.m` files are script-based tests (each `%%` section is one test) that run on both platforms; `SmokeTest.m` and `LPVModelTest.m` are MATLAB-only. They check:

- **toolbox conventions**: ISA values, ZYX / NED-to-body quaternions, `makeweight` gains;
- **data**: table grids, shapes and types, interpolation at the nodes, clamping outside the tables, the wind-to-body rotation, and a symmetric, positive-definite inertia tensor that satisfies the triangle inequality;
- **equations of motion**: the body-axis/quaternion model (`state_eq`), the wind-axis/Euler model (`state_eq_lin`) and the Simulink S-function (`model_lon`) agree at random states (fixed seeds);
- **trim and linearization**: equilibrium inside the control limits at every table node; `lin_mod` equals an independent central-difference Jacobian; `lqr_design` returns the LQR gains of the linear model;
- **regression**: the trims and short-period derivatives archived in `matlab.mat` (MATLAB, 2018) are reproduced to 3 × 10⁻⁵ and 10⁻⁵;
- **H∞**: stable loops with γ < 1 at every table node, stable also on the full longitudinal model (phugoid included), weighted sensitivities below γ on a frequency grid, a reference controller, a deterministic dataset, and a nonlinear closed-loop AoA step;
- **LPV model** (MATLAB): `main.m` builds the gridded LPV model with the bundled LPVTools.

## Corrections in this version

The commit messages give the details of each fix.

- **Fuselage drag** (`aero_data.m`): the fuselage drag term was added before the XFLR5 coefficients were rescaled to the nominal wing area, so it grew with each configuration's wing area (up to +34 % at full span). The fix leaves η = [0 0] unchanged and lowers trim throttle at 20 m/s from 0.230 to 0.175 at η = [1 0]; required thrust now falls with span instead of rising. Results computed with earlier versions, including the archived `matlab.mat`, used the old drag table.
- **θ → γ state change** (`lqr_design.m`, `plot_mode.m`): only the rows of A were transformed, not the columns, so the mode analysis and the LQR gains used a matrix that was not similar to the linearization.
- **`plot_trimx.m`** reset its arrays inside the airspeed loop and plotted only the last airspeed of each panel.
- **Units**: the normal acceleration output of `model_lon.m` is in g, not m/s² as the plots said.
- **Paths**: `main.m`, `morphing_eig.m` and `plot_step.m` use LPVTools but never put it on the path, so they failed in a fresh MATLAB session; they now call `setup_paths`.

## Known limitations

- `nonlinearSIM/main.m` does not run from a fresh MATLAB session: `nonlinearSIM/model.slx` takes its LPV controller from a workspace variable `K` that `nonlinearSIM/matlab.mat` does not contain (it holds `Knr`, the controller the root `model.slx` uses), and `matlab.mat` does not restore `SPEC` as the global variable the `model_lon` S-function reads (run `spec_data` first). Use `nonlinear_aoa_step.m` for a nonlinear closed-loop check without Simulink.
- The aerodynamic model is static (XFLR5): no rate derivatives (C<sub>mq</sub> = C<sub>Lq</sub> = 0), zero lateral-directional coefficients, CG offsets switched off in `mass_dist.m`, and J<sub>xx</sub>, J<sub>zz</sub> fixed at their η = 0 values. The designs are longitudinal only.
- MATLAB's `fmincon` stops at a looser tolerance than Octave's SQP solver here (the trims archived in `matlab.mat` leave residual accelerations up to 6 × 10⁻⁴ m/s²; Octave's stay below 10⁻⁷), so MATLAB and Octave trims differ slightly; see [Results](#results).

<details>
<summary><b>Repository layout</b></summary>

**Quickstart and dataset** — `quickstart.m`; `hinf_dataset.m` ((condition, controller) pairs); `hinf_design.m` (mixed-sensitivity H∞ design); `shortperiod_model.m`; `nonlinear_aoa_step.m` (nonlinear closed-loop AoA step); `setup_paths.m`; `results/` (quickstart output)

**Aircraft model** — `aero_data.m`, `aero_model.m`, `aerodyn.m`, `aero_coeff.mat` (aero database and model); `lti_model.m`, `lin_mod.m`, `model_lon.m`, `state_eq.m`, `state_eq_lin.m`, `rigiddyn.m` (nonlinear and linearized models); `mass_dist.m`; `spec_data.m` (mass, geometry, control limits)

**Controller design** — `lqr_design.m` (baseline LQR); `mixsyndesign.m` (mixed-sensitivity H∞ via LPVTools); `trim_calc.m`, `trim_cost.m`, `morphing_eig.m` (trim and mode analysis)

**Simulation** — `model.slx`, `gtm_design.slx`; `main.m` (LPV model), `mixsyn_example.m` (MATLAB's mixsyn documentation example); `nonlinearSIM/` (Simulink closed-loop simulation)

**Plotting** — `plot_aero.m`, `plot_mode.m`, `plot_result.m`, `plot_result_2.m`, `plot_step.m`, `plot_trim_lpv.m`, `plot_trimx.m`, `polezeromap.*`

**Tests and CI** — `tests/`, `.github/workflows/` (MATLAB and Octave); `compat/octave/` (Octave stand-ins for MATLAB toolbox functions)

`LPVToolsV1.0/` is vendored in the root and in `nonlinearSIM/`, since each is self-contained. `matlab.mat` is the MATLAB workspace archived in 2018.

</details>

## Related publications

| | Publication |
|---|---|
| Same aircraft — LPV control | [Linear Parameter-Varying Control of Variable Span-Sweep Morphing Aircraft](https://jihoonlee91.github.io/papers/2019-lpv-variable-span-sweep-morphing.html) — *AIAA SciTech 2019* |
| Same aircraft — same idea with PID | [Gain Scheduling Using Deep Neural Network for Morphing Aircraft](https://jihoonlee91.github.io/papers/2024-dnn-gain-scheduling-morphing-ko.html) — *JKSAS 2024* |

## Citation

If you use this code, please cite it and the related publications. GitHub's **Cite this repository** button uses [`CITATION.cff`](CITATION.cff); the same entries in BibTeX:

```bibtex
@software{lee_morphing_uav_hinf_learning,
  author = {Lee, Jihoon},
  title  = {morphing-uav-hinf-learning: H-infinity controllers across the morphing envelope as training data for a learned controller tuner},
  url    = {https://github.com/jihoonlee91/morphing-uav-hinf-learning}
}

@inproceedings{lee2019lpv,
  author    = {Lee, Jihoon and Kim, Seong-hun and Jung, Seungyun and Lee, Hanna and Kim, Youdan},
  title     = {Linear Parameter-Varying Control of Variable Span-Sweep Morphing Aircraft},
  booktitle = {AIAA SciTech 2019 Forum},
  year      = {2019},
  doi       = {10.2514/6.2019-0106}
}

@article{lee2024dnn,
  author  = {Lee, Jihoon and Lee, Suwon and Yoon, Euichan},
  title   = {Gain Scheduling Using Deep Neural Network for Morphing Aircraft},
  journal = {Journal of the Korean Society for Aeronautical \& Space Sciences},
  volume  = {52},
  number  = {4},
  pages   = {297--306},
  year    = {2024},
  doi     = {10.5139/jksas.2024.52.4.297}
}
```

## License

Original code: MIT. Bundled parts keep their own licenses: LPVTools v1.0 (MUSYN Inc. / University of Minnesota) is GNU AGPL-3.0 (`LPVToolsV1.0/agpl-3.0.txt`), `gtm_design.slx` comes from NASA GTM_DesignSim (NASA Open Source Agreement 1.3), and two plotting helpers are MATLAB File Exchange utilities. See [`LICENSE.md`](LICENSE.md).

<sub>Part of my morphing-aircraft control research at the Seoul National University Flight Dynamics and Control Lab — more at <a href="https://jihoonlee91.github.io/">jihoonlee91.github.io</a>.</sub>
